/*
 * dxlAPRS toolchain
 *
 * bafc.c - burst-aware automatic frequency control (AFC) for sdrtst FM
 * channels (sdrtst -b). Fork addition, see doc/BURST-AFC.md.
 *
 * SPDX-License-Identifier:	GPL-2.0+
 */

/*
 * Why: today's AFC (sdr.c) integrates the FM discriminator output and moves
 * the DDS one grid step whenever the sum overflows. With 1 s sonde bursts it
 * integrates only half the time, it sees nothing outside the narrow IF, it
 * can step in the middle of a frame and a CW spur pulls it via its alias.
 *
 * How (per channel, all in the IF, independent of squelch and audio):
 *  - sdr.c samples the IF IIR output m times per output sample ("analysis
 *    tap", f_a = m*r). Per-bin SNR is position-invariant there, so a sonde
 *    anywhere in +-0.45 f_a is measured from one burst, without a sweep.
 *  - Blocks of N samples (Hann, FFT, ~4-6 ms). Noise N0 from a percentile of
 *    an EMA spectrum normalised by the analytic IIR noise shape (aliases
 *    included). Stationary narrow lines are learned only in blocks with no
 *    burst in progress and masked everywhere.
 *  - A burst is a run of blocks whose line-robust (trimmed) mean SNR over the
 *    window is high. Its accumulated spectrum gives one estimate: the
 *    centroid of the strongest FSK-shaped hump. Gates: duration, SNR,
 *    occupied bandwidth and 3-bin share (rejects CW), window, blacklist.
 *  - The NCO moves only at an evaluation point (25 ms after the burst ended,
 *    or at a 0.5 s segment boundary of a continuous signal), never on noise,
 *    never inside a frame. States IDLE/ACQUIRE/LOCKED/HOLD; one-burst jump
 *    plus one confirming burst; blacklist of unconfirmed jump targets
 *    (analysis-tap images); static-emitter release; hold through silence.
 *
 * Design: AFC-DESIGN.md (2026-12-16). Constants changed by the bench tuning
 * pass are marked where they are defined (centroid window, despike, merge
 * wait, segment start, deadlock guard, ACQUIRE re-jump, mirror centre,
 * static guard smoothing and masking).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include <stdint.h>
#include "bafc.h"

int bafc_mode = 0;
int bafc_verbose = 0;

#define POOLSZ 64
#define MINN 64
#define MAXN 1024
#define MAXM 10
#define MAXLINES 16
#define MAXBL 8
#define MAXSTATIC 4
#define RINGSZ 64
#define NHIST 5

/* ---- constants (design appendix A) ---- */
#define FA_K 2.25f              /* f_a >= FA_K*(2W+FA_HUMP) */
#define FA_HUMP 6000.0f
#define IMG_DB (-50.0)          /* |H(f_a)|^2 <= -50 dB: images die after a jump */
#define BIN_HZ 250.0f           /* N = next power of 2 >= f_a/BIN_HZ */
#define BAND 0.45f              /* analysis band |f| <= BAND*f_a */
#define AEMA 64.0f              /* noise spectrum EMA, blocks */
#define GEMA 16.0f              /* line-map EMA (OFF blocks only), blocks */
#define WARMBLK 24              /* blocks before detection starts */
#define TRIM 0.03f              /* q: top 3 % of bins dropped */
#define ONK 5.0f                /* ON:  q > q0 + ONK/sqrt(M)  for NON blocks */
#define OFFK 2.5f               /* OFF: q < q0 + OFFK/sqrt(M) for NOFF blocks */
#define NON 2
#define NOFF 3
/* OFF->ON within MERGE_S (after the NOFF confirmation blocks) = same burst;
   the evaluation waits that long. The design's 40 ms left only ~10 ms before
   the next RS41 extended frame (70 ms gap): bench A18 saw moves at the start
   of the next frame and merged frames. 25 ms still bridges in-frame fades up
   to ~40 ms (NOFF blocks + MERGE_S) */
#define MERGE_S 0.025
#define SEG1_S 1.2              /* unknown class: first segment after 1.2 s ON
                                   (longer than any burst: RS41 ext. 0.93 s) */
#define SEGB_S 2.5              /* class L/S (bursty): only a burst this long
                                   is treated as continuous (merged frames are
                                   never evaluated mid-frame) */
#define SEG_S 0.5               /* class C (or hint C): every 0.5 s */
#define LINE_K 4.0f             /* line bin: G > 4 N0 H (+6 dB) */
#define LINE_PERSIST 0.7f       /* hot in >= 70 % of OFF updates ... */
#define LINE_TAU_S 2.0f         /* ... over ~2 s of OFF time */
#define LINE_FORGET_S 60.0
#define LINE_CORE 5             /* -20 dB core <= 5 bins (Hann CW: 3-4) */
#define LINE_MAXHW 8
#define MIN_DUR 0.025f          /* G2 */
#define SH_ACQ 1.0f             /* G3 acquire (0 dB) */
#define SH_TRACK 0.5f           /* G3 track / confirm near the NCO (-3 dB) */
/* G5 margin beyond +-W: a sonde right at the window edge gives estimates
   on both sides of W (bench A1b, W 20 / sonde +20 kHz: every second one was
   rejected). Acquisition tolerates 0.5 kHz, confirming/tracking the lock
   band; the jump target and the NCO are clamped to +-W */
#define G5_ACQ_HZ 500.0f
#define OBW_MIN 2000.0f         /* G4 */
#define OBW_MAX 30000.0f
#define SHARE3_MAX 0.8f
#define OBWC_DEF 12000.0f       /* centroid window until OBW80 is measured */
/* centroid window = OBWC_MUL x OBW80, at least 9 kHz: the whole hump. Bench
   (2026-12-16, real RS41 frames, CNR 9-40): the design's 1.25 x OBW80 (6 kHz
   for the RS41) cut the GFSK hump and, iterated, wandered toward one of the
   +-2.4 kHz tones: +-150 Hz data-dependent scatter per burst even at CNR 40.
   With the whole hump the scatter is 37-52 Hz around the -16..-36 Hz bias the
   frames' bit balance predicts (design 4.3) */
#define OBWC_MUL 2.0f
#define OBWC_MIN 9000.0f
/* despike only CW-like lines (> 30 x the local median): the sondes' own
   discrete tones (RS41 +-2.4 kHz) stay below it; clipping them (design: 3 x)
   removed frame-dependent energy and biased the centroid */
#define DESPIKE_K 30.0f
/* deadlock guard: the 3 % trim of q does not cover a strong unmapped spur
   (a +60 dB CW keeps ~10 Hann skirt bins above the noise), which would hold
   the segmentation ON for ever, so it could never be learned in OFF blocks.
   After STUCK_S of ON without an accepted evaluation the line map also learns
   from ON blocks (still never inside an ACQUIRE/LOCKED hump) */
#define STUCK_S 5.0
#define OBWC_MAX 24000.0f
#define BOX_HZ 3000.0f          /* hump pick smoothing */
#define BL_HZ 1500.0f           /* G6 blacklist +-1.5 kHz for 120 s */
#define BL_S 120.0
#define CONF_S 3.0              /* ACQUIRE: revert if not confirmed in 3 s */
#define MAXJUMPS 3              /* jumps per 10 s */
/* ACQUIRE: an accepted burst far from the jump target re-jumps only if it is
   not clearly weaker (s_h >= target's s_h - JUMP_DB). Otherwise a weak
   analysis-tap image or second source interleaved with the real sonde makes
   the NCO ping-pong until the jump limit (bench A5c) */
#define JUMP_DB 3.0f
#define JUMPWIN_S 10.0
#define OUTL_HZ 1000.0f         /* LOCKED: 2 outliers agreeing within 1 kHz */
#define LOCK2HOLD_S 5.0
#define HOME_S 1200.0           /* HOLD: after 20 min silence slew home */
#define HOME_SLEW 100.0f        /* Hz per second */
#define STATIC_S 1200.0         /* class C static-emitter guard */
#define STATIC_DB 1.0f
#define STATIC_HZ 100.0f
#define STATIC_REL_DB 3.0f
#define STATIC_EMA (1.0f/60.0f)  /* 30 s at 0.5 s segments */
#define ADAPT_TAU_S 60.0f       /* noise shape adaptation (quiet only) */
#define ADAPT_QUIET_S 5.0
#define ADAPT_CLAMP 1.5849f     /* +-2 dB around the analytic shape */
#define UNUSED_S 600.0          /* unbound pool entries kept 10 min */
#define RATE_S 60.0             /* drift-rate window (report only) */
#define RATE_CLAMP 30.0f        /* Hz/s */

enum { ST_I, ST_A, ST_L, ST_H };
enum { CL_U, CL_S, CL_L, CL_C };
enum { SG_OFF, SG_ON, SG_WAIT };

struct bline { float f; int hw; double seen; };
struct bbl { float f; double until; };
struct bstat { float f; float hw; float shdb; int used; };
struct bacc { double t; float abs; };

struct bafc_CH {
   uint32_t hz;
   int used;
   unsigned gen;
   uint64_t lastbound;
   /* configuration */
   int cfgok;
   int32_t W;
   float home;
   char hint;
   uint32_t iqrate, outrate;
   float g;
   int m, N, k0, k1;
   float fa, binhz, tblk;
   /* buffers (one allocation) */
   float *mem;
   float *xr, *xi, *wr, *wi, *win, *hsh, *hsh0, *hsig, *radp;
   float *A, *G, *ind, *S, *P, *Q, *Qd, *Qr, *tmp, *pend, *inv;
   unsigned char *mask;
   int fill;
   /* noise */
   float n0;
   long blk;
   long goff;                  /* OFF blocks seen by the line map */
   long adaptn;
   /* segmentation */
   int seg, oncnt, offcnt, npend, nacc, nseg, waitblk;
   double t_on, t_off, t_seg;
   /* loop */
   float afc, pre, jabs, outl, jsh;
   int state, prevstate, cls, confirm, noutl;
   double t_conf, t_acc, t_burst, t_home, t_outl;
   double jt[MAXJUMPS];
   int jn;
   struct bline ln[MAXLINES];
   int nln;
   int maskdirty;
   struct bbl bl[MAXBL];
   struct bstat st[MAXSTATIC];
   int sref_ok;
   long blkmove;               /* block count at the last NCO move */
   double sref_t;
   float sref_sh, sref_abs, shema, afcema;
   int segjust;
   double t_eacc;              /* last accepted evaluation */
   struct bacc ring[RINGSZ];
   int nring, wring;
   float dur[NHIST];
   int ndur, wdur, nburst;
   float obw[NHIST];
   int nobw, wobw;
   float obwc, rate, lastdur;
   /* clock */
   uint64_t n;
   double now;
};

static struct bafc_CH pool[POOLSZ];

static unsigned curgen;

/* ------------------------------------------------------------------ util */

static void ev(const struct bafc_CH *b, const char *fmt, ...)
{
   va_list ap;
   if (!bafc_verbose) return;
   fprintf(stderr, "BAFC %u n=%llu ", (unsigned)b->hz, (unsigned long long)b->n);
   va_start(ap, fmt);
   vfprintf(stderr, fmt, ap);
   va_end(ap);
   fputc('\n', stderr);
}

static float clampf(float x, float lo, float hi)
{
   return x<lo ? lo : (x>hi ? hi : x);
}

/* k-th smallest of a[0..n-1] (a is reordered) */
static float kth(float *a, int n, int k)
{
   int l = 0, r = n-1;
   while (l<r) {
      float piv = a[(l+r)>>1];
      int i = l, j = r;
      while (i<=j) {
         while (a[i]<piv) i++;
         while (a[j]>piv) j--;
         if (i<=j) {
            float t = a[i]; a[i] = a[j]; a[j] = t;
            i++; j--;
         }
      }
      if (k<=j) r = j;
      else if (k>=i) l = i;
      else break;
   }
   return a[k];
}

static float median(float *a, int n)
{
   if (n<=0) return 0.0f;
   return kth(a, n, n/2);
}

/* ------------------------------------------------------------------- FFT */

static float fcos[11][MAXN/2], fsin[11][MAXN/2];
static uint16_t frev[11][MAXN];
static char fok[11];

static int ilog2(int n)
{
   int l = 0;
   while ((1<<l)<n) l++;
   return l;
}

static void fftprep(int L)
{
   int N = 1<<L, i, j, k;
   if (fok[L]) return;
   for (i = 0; i<N/2; i++) {
      fcos[L][i] = (float)cos(2.0*M_PI*i/N);
      fsin[L][i] = (float)sin(2.0*M_PI*i/N);
   }
   for (i = 0; i<N; i++) {
      j = 0;
      for (k = 0; k<L; k++) if (i&(1<<k)) j |= 1<<(L-1-k);
      frev[L][i] = (uint16_t)j;
   }
   fok[L] = 1;
}

/* windowed forward complex FFT, X[k] = sum w[n] x[n] exp(-j 2pi k n / N),
   N >= 4 (power of 2); the window product is scattered to the bit-reversed
   positions, stages 1-2 need no multiplications */
static void fftw(const float *xr, const float *xi, const float *w, float *re,
                float *im, int N)
{
   int L = ilog2(N), i, len, half, step, k;
   const float *c, *s;
   const uint16_t *rv;
   fftprep(L);
   c = fcos[L];
   s = fsin[L];
   rv = frev[L];
   for (i = 0; i<N; i++) {
      int j = rv[i];
      re[j] = xr[i]*w[i];
      im[j] = xi[i]*w[i];
   }
   for (i = 0; i<N; i += 2) {
      float ar = re[i], ai = im[i], br = re[i+1], bi = im[i+1];
      re[i] = ar+br; im[i] = ai+bi;
      re[i+1] = ar-br; im[i+1] = ai-bi;
   }
   for (i = 0; i<N; i += 4) {
      float ar = re[i], ai = im[i], br = re[i+2], bi = im[i+2];
      re[i] = ar+br; im[i] = ai+bi;
      re[i+2] = ar-br; im[i+2] = ai-bi;
      ar = re[i+1]; ai = im[i+1]; br = re[i+3]; bi = im[i+3];   /* x (-j) */
      re[i+1] = ar+bi; im[i+1] = ai-br;
      re[i+3] = ar-bi; im[i+3] = ai+br;
   }
   for (len = 8; len<=N; len <<= 1) {
      half = len>>1;
      step = N/len;
      for (k = 0; k<half; k++) {
         float wr = c[k*step], wi = -s[k*step];
         for (i = k; i<N; i += len) {
            int bb = i+half;
            float tr = re[bb]*wr-im[bb]*wi, ti = re[bb]*wi+im[bb]*wr;
            re[bb] = re[i]-tr; im[bb] = im[i]-ti;
            re[i] += tr; im[i] += ti;
         }
      }
   }
}

/* ------------------------------------------------- analytic IIR response */

/* |H(f)|^2/|H(0)|^2 of sdr.c's 3-state IF IIR (r1,r2: g; r3: 2g; output r2):
   H = 2 g^3 d / (D ((1-d) D + 4 g^2 d)),  D = 1-(1-g) d,  d = exp(-j w) */
static double iirh2(double g, double f, double fs)
{
   double w = 2.0*M_PI*f/fs, dr = cos(w), di = -sin(w);
   double Dr = 1.0-(1.0-g)*dr, Di = -(1.0-g)*di;
   double ar = 1.0-dr, ai = -di;
   double Tr = ar*Dr-ai*Di+4.0*g*g*dr, Ti = ar*Di+ai*Dr+4.0*g*g*di;
   double dd = (Dr*Dr+Di*Di)*(Tr*Tr+Ti*Ti);
   double g3 = g*g*g;
   if (dd<1e-300) dd = 1e-300;
   return 16.0*g3*g3/dd;
}

/* expected trimmed mean offset of M exponential(1) values with the top
   ceil(TRIM*M) dropped: (M - E[sum of top k])/(M-k) - 1 */
static float q0tab[MAXN+1];
static float q0(int M)
{
   if (M<1) return 0.0f;
   if (M>MAXN) M = MAXN;
   if (q0tab[M]==0.0f) {
      int k = (int)ceil(TRIM*M), i;
      double HM = 0.0, Hi = 0.0, top;
      if (k>=M) k = M-1;
      for (i = 1; i<=M; i++) HM += 1.0/i;
      top = 0.0;
      for (i = 1; i<=k; i++) {      /* E[i-th largest] = H_M - H_{i-1} */
         top += HM-Hi;
         Hi += 1.0/i;
      }
      q0tab[M] = (float)((M-top)/(double)(M-k)-1.0);
      if (q0tab[M]==0.0f) q0tab[M] = -1e-9f;
   }
   return q0tab[M];
}

/* bias of the 30th percentile of an average of nef exponentials
   (Wilson-Hilferty), N0 = kappa * p30 */
static float kappa(double nef)
{
   double v = 1.0/(9.0*nef), p;
   p = 1.0-v-0.5244*sqrt(v);
   return (float)(1.0/(p*p*p));
}

/* ----------------------------------------------------------- class params */

static float lockband(const struct bafc_CH *b)
{
   return b->cls==CL_L ? 800.0f : (b->cls==CL_C ? 1000.0f : 1500.0f);
}

static float alpha(const struct bafc_CH *b)
{
   return b->cls==CL_C ? 0.3f : 0.5f;
}

static float capf(const struct bafc_CH *b)
{
   return b->cls==CL_L ? 500.0f : (b->cls==CL_C ? 150.0f : 1000.0f);
}

static char stc(int s)
{
   return "IALH"[s&3];
}

static char clc(int c)
{
   return "USLC"[c&3];
}

static float binf(const struct bafc_CH *b, int j)
{
   return (float)(j-b->N/2)*b->binhz;
}

static int fbin(const struct bafc_CH *b, float f)
{
   return b->N/2+(int)lrintf(f/b->binhz);
}

/* --------------------------------------------------------------- pool API */

void bafc_newgen(void)
{
   ++curgen;
}

struct bafc_CH * bafc_bind(uint32_t hz)
{
   int i;
   for (i = 0; i<POOLSZ; i++) {
      if (pool[i].used && pool[i].hz==hz && pool[i].gen!=curgen) {
         pool[i].gen = curgen;
         return &pool[i];
      }
   }
   for (i = 0; i<POOLSZ; i++) {
      if (!pool[i].used) {
         memset(&pool[i], 0, sizeof(pool[i]));
         pool[i].used = 1;
         pool[i].hz = hz;
         pool[i].gen = curgen;
         pool[i].obwc = OBWC_DEF;
         return &pool[i];
      }
   }
   return 0;
}

void bafc_endgen(uint64_t nout, uint32_t outrate)
{
   int i;
   for (i = 0; i<POOLSZ; i++) {
      struct bafc_CH *b = &pool[i];
      if (!b->used) continue;
      if (b->gen==curgen) b->lastbound = nout;
      else if (outrate>0 && (double)(nout-b->lastbound)>UNUSED_S*outrate) {
         free(b->mem);
         memset(b, 0, sizeof(*b));
      }
   }
}

float bafc_afchz(const struct bafc_CH *b)
{
   return b ? b->afc : 0.0f;
}

int bafc_m(const struct bafc_CH *b)
{
   return (b && b->cfgok) ? b->m : 0;
}

char bafc_state(const struct bafc_CH *b)
{
   return b ? stc(b->state) : 'I';
}

static void rebuild_mask(struct bafc_CH *b)
{
   int i, s, j, jj;
   memset(b->mask, 0, (size_t)b->N);
   for (i = 0; i<b->nln; i++) {
      for (s = -1; s<=1; s++) {     /* the line and its tap images +-f_a */
         float rel = b->ln[i].f-b->afc+(float)s*b->fa;
         if (fabsf(rel)>0.5f*b->fa) continue;
         j = fbin(b, rel);
         for (jj = j-b->ln[i].hw; jj<=j+b->ln[i].hw; jj++) {
            if (jj>=0 && jj<b->N) b->mask[jj] = 1;
         }
      }
   }
   for (i = 0; i<MAXSTATIC; i++) {
      if (!b->st[i].used) continue;
      for (jj = fbin(b, b->st[i].f-b->st[i].hw-b->afc); jj<=fbin(b, b->st[i].f+b->st[i].hw-b->afc); jj++) {
         if (jj>=0 && jj<b->N) b->mask[jj] = 1;
      }
   }
   b->maskdirty = 0;
}

void bafc_setup(struct bafc_CH *b, const struct bafc_CFG *c)
{
   int m, N, j, k, K;
   float fa, need;
   if (!b) return;
   b->home = (float)c->homeHz;
   b->hint = c->hint;
   if (b->hint && b->nburst<NHIST) {   /* class hint until 5 bursts are seen */
      b->cls = b->hint=='L' ? CL_L : (b->hint=='C' ? CL_C : CL_S);
   }
   if (b->cfgok && c->iqrate==b->iqrate && c->outrate==b->outrate
       && c->g==b->g && c->wHz==b->W) return;
   /* f_a: see the far window edge with the NCO at the opposite edge, and
      an image source must be >= 50 dB down after a jump onto its image */
   need = FA_K*(2.0f*(float)c->wHz+FA_HUMP);
   for (m = 1;; m++) {
      fa = (float)m*(float)c->outrate;
      if (m>=MAXM || (double)fa*4.0>(double)c->iqrate) break;
      if (fa>=need && 10.0*log10(iirh2(c->g, fa, c->iqrate))<=IMG_DB) break;
   }
   N = MINN;
   while ((float)N<fa/BIN_HZ && N<MAXN) N *= 2;
   if (!b->mem || N!=b->N || m!=b->m || fa!=b->fa || c->iqrate!=b->iqrate
       || c->g!=b->g) {
      size_t nf = (size_t)N*23;
      float *mem = (float *)calloc(nf*sizeof(float)+(size_t)N, 1);
      if (!mem) return;
      free(b->mem);
      b->mem = mem;
      b->xr = mem; b->xi = mem+N; b->wr = mem+2*N; b->wi = mem+3*N;
      b->win = mem+4*N; b->hsh = mem+5*N; b->hsh0 = mem+6*N;
      b->hsig = mem+7*N; b->radp = mem+8*N; b->A = mem+9*N;
      b->G = mem+10*N; b->ind = mem+11*N; b->S = mem+12*N;
      b->P = mem+13*N; b->Q = mem+14*N; b->Qd = mem+15*N;
      b->Qr = mem+16*N; b->tmp = mem+17*N; b->pend = mem+18*N; /* 3N */
      b->inv = mem+22*N;   /* 1/(N0 Hshape), refreshed with N0 */
      /* mem+21N: bench shape dump; mem+22N: inv */
      b->mask = (unsigned char *)(mem+nf);
      b->N = N; b->m = m; b->fa = fa;
      b->binhz = fa/(float)N;
      b->tblk = (float)N/fa;
      b->k0 = N/2-(int)floorf(BAND*(float)N);
      b->k1 = N/2+(int)floorf(BAND*(float)N);
      for (j = 0; j<N; j++) {
         b->win[j] = (float)(0.5-0.5*cos(2.0*M_PI*j/N));
         b->radp[j] = 1.0f;
      }
      /* noise shape: |H|^2 summed over the tap aliases; signal shape: |H|^2.
         Both smoothed by the Hann power kernel (1/6, 2/3, 1/6). */
      K = (int)ceil(0.5*(double)c->iqrate/fa)+1;
      for (j = 0; j<N; j++) {
         double f = (double)(j-N/2)*b->binhz, sum = 0.0;
         for (k = -K; k<=K; k++) {
            double fk = f+(double)k*fa;
            if (fabs(fk)<0.5*(double)c->iqrate) sum += iirh2(c->g, fk, c->iqrate);
         }
         b->tmp[j] = (float)sum;
         b->Q[j] = (float)iirh2(c->g, f, c->iqrate);
      }
      for (j = 0; j<N; j++) {
         int jl = j>0 ? j-1 : j, jr = j<N-1 ? j+1 : j;
         b->hsh0[j] = (b->tmp[jl]+4.0f*b->tmp[j]+b->tmp[jr])/6.0f;
         b->hsig[j] = (b->Q[jl]+4.0f*b->Q[j]+b->Q[jr])/6.0f;
         if (b->hsig[j]<1e-12f) b->hsig[j] = 1e-12f;
         if (b->hsh0[j]<1e-12f) b->hsh0[j] = 1e-12f;
         b->hsh[j] = b->hsh0[j];
      }
      /* spectral state restarts; loop state, lines, blacklist are kept */
      b->fill = 0; b->blk = 0; b->goff = 0; b->adaptn = 0; b->n0 = 0.0f;
      b->seg = SG_OFF; b->oncnt = b->offcnt = b->npend = b->nacc = 0;
   }
   b->iqrate = c->iqrate;
   b->outrate = c->outrate;
   b->g = c->g;
   if (!b->cfgok) {
      b->afc = clampf(b->home, -(float)c->wHz, (float)c->wHz);
      b->pre = b->afc;
      b->state = ST_I;
      b->prevstate = ST_I;
   }
   b->W = c->wHz;
   b->afc = clampf(b->afc, -(float)b->W, (float)b->W);
   b->cfgok = 1;
   b->maskdirty = 1;
   ev(b, "cfg W=%d m=%d fa=%.0f N=%d bin=%.1f blk=%.2fms g=%.6g Hfa=%.1f home=%.0f",
      (int)b->W, b->m, b->fa, b->N, b->binhz, 1000.0f*b->tblk, b->g,
      10.0*log10(iirh2(b->g, b->fa, b->iqrate)), b->home);
}

/* ------------------------------------------------------------- NCO moves */

static void shiftarr(float *a, int N, int d, float fillv)
{
   int j;
   if (d>0) {
      for (j = 0; j<N; j++) a[j] = (j+d<N) ? a[j+d] : fillv;
   }
   else if (d<0) {
      for (j = N-1; j>=0; j--) a[j] = (j+d>=0) ? a[j+d] : fillv;
   }
}

/* the only place the AFC changes */
static void move(struct bafc_CH *b, float x, const char *why)
{
   int d;
   x = clampf(x, -(float)b->W, (float)b->W);
   if (x==b->afc) return;
   /* line-map arrays are in NCO-relative bins: keep them aligned */
   d = (int)lrintf((x-b->afc)/b->binhz);
   if (d) {
      int j;
      shiftarr(b->ind, b->N, d, 0.0f);
      shiftarr(b->G, b->N, d, 0.0f);
      for (j = 0; j<b->N; j++) {
         if (b->G[j]==0.0f) b->G[j] = b->n0*b->hsh[j];
      }
   }
   b->afc = x;
   b->maskdirty = 1;
   b->blkmove = b->blk;
   ev(b, "nco afc=%+.0f st=%c why=%s", b->afc, stc(b->state), why);
}

void bafc_ncomoved(struct bafc_CH *b)
{
   if (!b) return;
   b->fill = 0;   /* drop the partial block: it straddles the change */
}

static int jumpsok(struct bafc_CH *b)
{
   int i, n = 0;
   for (i = 0; i<MAXJUMPS; i++) {
      if (b->jt[i]>0.0 && b->now-b->jt[i]<JUMPWIN_S) n++;
   }
   return n<MAXJUMPS;
}

static void classify(struct bafc_CH *b, float dur);

static void jump(struct bafc_CH *b, float target, float shdb, const char *why)
{
   if (!jumpsok(b)) return;
   b->jsh = shdb;
   if (b->state!=ST_A) {
      /* a new signal: its class is learned afresh from this burst on (a
         released continuous emitter must not leave class C behind) */
      b->ndur = b->wdur = b->nburst = 0;
      classify(b, b->lastdur);
   }
   if (b->state!=ST_A) {
      b->pre = b->afc;
      b->prevstate = (b->state==ST_L) ? ST_H : b->state;
   }
   b->jt[b->jn] = b->now;
   b->jn = (b->jn+1)%MAXJUMPS;
   b->jabs = target;
   b->state = ST_A;
   b->confirm = 1;
   b->t_conf = b->now;
   move(b, target, why);
}

static int blacklisted(struct bafc_CH *b, float f)
{
   int i;
   for (i = 0; i<MAXBL; i++) {
      if (b->bl[i].until>b->now && fabsf(b->bl[i].f-f)<=BL_HZ) return 1;
   }
   return 0;
}

static void blacklist(struct bafc_CH *b, float f)
{
   int i, k = 0;
   for (i = 0; i<MAXBL; i++) {
      if (b->bl[i].until<b->bl[k].until) k = i;
   }
   b->bl[k].f = f;
   b->bl[k].until = b->now+BL_S;
   ev(b, "blacklist f=%+.0f s=%.0f", f, BL_S);
}

/* mean per-bin SNR (dB) of the EMA spectrum over abs f +- hw */
static float humplevel(const struct bafc_CH *b, float f, float hw)
{
   int j, j0 = fbin(b, f-hw-b->afc), j1 = fbin(b, f+hw-b->afc), n = 0;
   float sum = 0.0f;
   if (j0<b->k0) j0 = b->k0;
   if (j1>b->k1) j1 = b->k1;
   if (b->n0<=0.0f) return 0.0f;
   for (j = j0; j<=j1; j++) {
      sum += b->A[j]/(b->n0*b->hsh[j])-1.0f;
      n++;
   }
   if (n<1 || sum<=0.0f) return -20.0f;
   return 10.0f*log10f(sum/(float)n);
}

/* static humps (released class-C emitters, R4) are masked like lines, so they
   neither hold the segmentation ON nor win the hump pick; one is forgotten
   when its level in the EMA spectrum moves by more than STATIC_REL_DB */
static void static_check(struct bafc_CH *b)
{
   int i;
   for (i = 0; i<MAXSTATIC; i++) {
      float lv;
      if (!b->st[i].used) continue;
      if (fabsf(b->st[i].f-b->afc)+b->st[i].hw>BAND*b->fa) continue;   /* not visible */
      if (b->blk-b->blkmove<(long)(3.0f*AEMA)) continue;   /* A not settled after a move */
      lv = humplevel(b, b->st[i].f, b->st[i].hw);
      if (fabsf(lv-b->st[i].shdb)>STATIC_REL_DB) {
         b->st[i].used = 0;
         b->maskdirty = 1;
         ev(b, "static- f=%+.0f lvl=%.1f was=%.1f", b->st[i].f, lv, b->st[i].shdb);
      }
   }
}

/* ---------------------------------------------------------------- the loop */

static void classify(struct bafc_CH *b, float dur)
{
   float t[NHIST], md;
   int i;
   b->dur[b->wdur] = dur;
   b->wdur = (b->wdur+1)%NHIST;
   if (b->ndur<NHIST) b->ndur++;
   b->nburst++;
   for (i = 0; i<b->ndur; i++) t[i] = b->dur[i];
   md = median(t, b->ndur);
   if (b->hint && b->nburst<NHIST) {
      b->cls = b->hint=='L' ? CL_L : (b->hint=='C' ? CL_C : CL_S);
   }
   else b->cls = md<0.35f ? CL_S : (md<1.2f ? CL_L : CL_C);
}

static void rate_update(struct bafc_CH *b, float abs)
{
   float sl[RINGSZ*(RINGSZ-1)/2];
   int i, j, n = 0;
   b->ring[b->wring].t = b->now;
   b->ring[b->wring].abs = abs;
   b->wring = (b->wring+1)%RINGSZ;
   if (b->nring<RINGSZ) b->nring++;
   for (i = 0; i<b->nring; i++) {
      if (b->now-b->ring[i].t>RATE_S) continue;
      for (j = 0; j<b->nring; j++) {
         double dt = b->ring[j].t-b->ring[i].t;
         if (dt<2.0 || b->now-b->ring[j].t>RATE_S) continue;
         sl[n++] = (float)((b->ring[j].abs-b->ring[i].abs)/dt);
      }
   }
   b->rate = n>0 ? clampf(median(sl, n), -RATE_CLAMP, RATE_CLAMP) : 0.0f;
}

static void loop(struct bafc_CH *b, float e, float abs, float sh, float obw)
{
   float lb = lockband(b), x, shdb = 10.0f*log10f(sh);
   if (obw>0.0f) {
      float t[NHIST];
      int i;
      b->obw[b->wobw] = obw;
      b->wobw = (b->wobw+1)%NHIST;
      if (b->nobw<NHIST) b->nobw++;
      for (i = 0; i<b->nobw; i++) t[i] = b->obw[i];
      b->obwc = clampf(OBWC_MUL*median(t, b->nobw), OBWC_MIN, OBWC_MAX);
   }
   switch (b->state) {
   case ST_I:
      b->t_acc = b->now;
      jump(b, abs, shdb, "acquire");
      break;
   case ST_H:
      b->t_acc = b->now;
      if (fabsf(e)<=lb) {
         b->state = ST_L;
         move(b, b->afc+alpha(b)*clampf(e, -capf(b), capf(b)), "relock");
      }
      else jump(b, abs, shdb, "acquire");
      break;
   case ST_A:
      b->t_acc = b->now;
      if (fabsf(e)<=lb) {
         b->confirm++;
         b->t_conf = b->now;
         if (b->confirm>=2) b->state = ST_L;
         move(b, b->afc+0.5f*e, "confirm");
      }
      else if (shdb>=b->jsh-JUMP_DB) jump(b, abs, shdb, "rejump");
      else ev(b, "ignore abs=%+.0f snr=%.1f target=%+.0f/%.1f", abs, shdb, b->jabs, b->jsh);
      break;
   case ST_L:
      if (fabsf(e)<=lb) {
         b->t_acc = b->now;
         b->noutl = 0;
         move(b, b->afc+alpha(b)*clampf(e, -capf(b), capf(b)), "track");
         /* static-emitter guard: a continuous lock that never changes */
         if (b->cls==CL_C) {
            /* compare 30 s EMAs of the level and of the applied NCO with the
               values at the start of the static period: single segments
               scatter (bench: +-90 Hz around a fixed emitter), a reference
               taken from one of them was reset within minutes */
            if (!b->sref_ok) {
               b->shema = shdb;
               b->afcema = b->afc;
            }
            else {
               b->shema += (shdb-b->shema)*STATIC_EMA;
               b->afcema += (b->afc-b->afcema)*STATIC_EMA;
            }
            if (!b->sref_ok || fabsf(b->shema-b->sref_sh)>STATIC_DB
                || fabsf(b->afcema-b->sref_abs)>STATIC_HZ) {
               b->sref_ok = 1;
               b->sref_t = b->now;
               b->sref_sh = b->shema;
               b->sref_abs = b->afcema;
            }
            else if (b->now-b->sref_t>=STATIC_S) {
               int i, k = 0;
               for (i = 0; i<MAXSTATIC; i++) if (!b->st[i].used) { k = i; break; }
               b->st[k].used = 1;
               b->st[k].f = b->afcema;
               b->st[k].hw = 0.5f*b->obwc;
               b->st[k].shdb = humplevel(b, b->st[k].f, b->st[k].hw);
               b->sref_ok = 0;
               b->state = ST_H;
               b->maskdirty = 1;
               ev(b, "static f=%+.0f snr=%.1f lvl=%.1f -> H", b->st[k].f, shdb, b->st[k].shdb);
            }
         }
      }
      else {
         if (b->noutl && fabsf(abs-b->outl)<=OUTL_HZ) {
            x = 0.5f*(abs+b->outl);
            b->noutl = 0;
            jump(b, x, shdb, "outliers");
         }
         else {
            b->outl = abs;
            b->t_outl = b->now;
            b->noutl = 1;
         }
      }
      break;
   }
   rate_update(b, abs);
}

/* -------------------------------------------------------------- estimator */

/* value of bin j for the centroid: masked bins take their mirror about the
   fixed centre c: the NCO when the picked hump overlaps it, else the hump
   pick. Mirroring about the iterated estimate (or about the noisy 3 kHz
   boxcar pick, which scatters +-1 kHz on the flat-topped GFSK hump) is a
   positive feedback: a masked line 3-4 kHz off the sonde then pulls the
   estimate 0.7-1 kHz toward or away from it, stable from burst to burst
   (bench: CW at +3 and +4 kHz) */
static float cval(const struct bafc_CH *b, int j, float e)
{
   int jm;
   if (!b->mask[j]) return b->Qd[j];
   jm = fbin(b, 2.0f*e-binf(b, j));
   if (jm>=b->k0 && jm<=b->k1 && !b->mask[jm]) return b->Qd[jm];
   return b->Qd[j];   /* interpolated already */
}

static void evaluate(struct bafc_CH *b, int segm)
{
   int k0 = b->k0, k1 = b->k1, n = b->nacc, j, i, nb, kpk, it;
   int c0, c1, w0, w1, jl, jr;
   float inv, n0 = b->n0, dur, best, lb, e, sh, obw, share3, absf, sum, s1;
   float win[9], hw, shthr, cum, tot, f10, f90, fc;
   char rej = 0;
   if (segm) dur = (float)(b->now-b->t_on);
   else dur = (float)(b->t_off-b->t_on);
   if (n<1 || n0<=0.0f) {
      ev(b, "eval st=%c cls=%c dur=%.3f n=%d acc=0 rej=G2", stc(b->state), clc(b->cls), dur, n);
      return;
   }
   inv = 1.0f/(float)n;
   for (j = k0; j<=k1; j++) {
      b->Q[j] = (b->S[j]*inv-n0*b->hsh[j])/(n0*b->hsig[j]);
      b->Qr[j] = b->mask[j] ? 0.0f : b->Q[j];
   }
   /* masked bins: linear interpolation between the nearest unmasked bins */
   for (j = k0; j<=k1; j++) b->Qd[j] = b->Q[j];
   for (j = k0; j<=k1; j++) {
      if (!b->mask[j]) continue;
      jl = j; while (jl>=k0 && b->mask[jl]) jl--;
      jr = j; while (jr<=k1 && b->mask[jr]) jr++;
      if (jl<k0 && jr>k1) b->Qd[j] = 0.0f;
      else if (jl<k0) b->Qd[j] = b->Q[jr];
      else if (jr>k1) b->Qd[j] = b->Q[jl];
      else b->Qd[j] = b->Q[jl]+(b->Q[jr]-b->Q[jl])*(float)(j-jl)/(float)(jr-jl);
   }
   /* despike: lines not (yet) in the map, CW on the hump, the sondes' own
      discrete lines (symmetric, so the centroid is not biased) */
   for (j = k0; j<=k1; j++) b->tmp[j] = b->Qd[j];
   for (j = k0+4; j<=k1-4; j++) {
      float md, sg;
      for (i = 0; i<9; i++) win[i] = b->tmp[j-4+i];
      md = median(win, 9);
      if (md<0.0f) md = 0.0f;
      sg = (b->hsh[j]/b->hsig[j]+md)/sqrtf((float)n);
      if (b->tmp[j]>DESPIKE_K*md+3.0f*sg) b->Qd[j] = md;
   }
   /* candidate band */
   lb = lockband(b);
   if (b->state==ST_L) {
      c0 = fbin(b, -(lb+0.5f*b->obwc));
      c1 = fbin(b, lb+0.5f*b->obwc);
   }
   else {
      c0 = fbin(b, -(float)b->W-b->afc);
      c1 = fbin(b, (float)b->W-b->afc);
   }
   if (c0<k0) c0 = k0;
   if (c1>k1) c1 = k1;
   /* hump pick: argmax of the 3 kHz boxcar */
   nb = (int)lrintf(BOX_HZ/b->binhz);
   if (nb<1) nb = 1;
   nb |= 1;
   kpk = -1;
   best = -1e30f;
   for (j = c0; j<=c1; j++) {
      int a0 = j-nb/2, a1 = j+nb/2;
      if (a0<k0) a0 = k0;
      if (a1>k1) a1 = k1;
      sum = 0.0f;
      for (i = a0; i<=a1; i++) sum += b->Qd[i];
      sum /= (float)(a1-a0+1);
      if (sum>best) {
         best = sum;
         kpk = j;
      }
   }
   if (kpk<0) {
      ev(b, "eval st=%c cls=%c dur=%.3f n=%d acc=0 rej=G5", stc(b->state), clc(b->cls), dur, n);
      return;
   }
   /* centroid over +-OBW_c/2, twice re-centred; Q not clamped */
   e = binf(b, kpk);
   fc = fabsf(e)<=0.5f*b->obwc ? 0.0f : e;
   hw = 0.5f*b->obwc;
   w0 = w1 = kpk;
   for (it = 0; it<2; it++) {
      float sv = 0.0f, sf = 0.0f;
      w0 = fbin(b, e-hw);
      w1 = fbin(b, e+hw);
      if (w0<k0) w0 = k0;
      if (w1>k1) w1 = k1;
      for (j = w0; j<=w1; j++) {
         float v = cval(b, j, fc);
         sv += v;
         sf += v*binf(b, j);
      }
      if (sv>0.0f) e = clampf(sf/sv, e-hw, e+hw);
   }
   w0 = fbin(b, e-hw);
   w1 = fbin(b, e+hw);
   if (w0<k0) w0 = k0;
   if (w1>k1) w1 = k1;
   /* metrics: hump SNR, 3-bin share (before despiking, lines masked) */
   sum = 0.0f;
   s1 = 0.0f;
   share3 = 0.0f;
   for (j = w0; j<=w1; j++) {
      sum += cval(b, j, fc);
      s1 += b->Qr[j]>0.0f ? b->Qr[j] : 0.0f;
   }
   sh = sum/(float)(w1-w0+1);
   for (j = w0+1; j<w1; j++) {
      float t3 = 0.0f;
      for (i = j-1; i<=j+1; i++) t3 += b->Qr[i]>0.0f ? b->Qr[i] : 0.0f;
      if (t3>share3) share3 = t3;
   }
   share3 = s1>0.0f ? share3/s1 : 1.0f;
   /* OBW80 (after despiking) in +-max(9 kHz, OBW_c/2+3 kHz) */
   {
      float ow = 0.5f*b->obwc+3000.0f;
      int o0, o1;
      if (ow<9000.0f) ow = 9000.0f;
      o0 = fbin(b, e-ow);
      o1 = fbin(b, e+ow);
      if (o0<k0) o0 = k0;
      if (o1>k1) o1 = k1;
      tot = 0.0f;
      for (j = o0; j<=o1; j++) tot += cval(b, j, fc);
      obw = 0.0f;
      if (tot>0.0f) {
         cum = 0.0f;
         f10 = f90 = binf(b, o0);
         for (j = o0; j<=o1; j++) {
            float v = cval(b, j, fc), nc = cum+v;
            if (cum<0.1f*tot && nc>=0.1f*tot && v>0.0f) {
               f10 = binf(b, j)-0.5f*b->binhz+b->binhz*(0.1f*tot-cum)/v;
            }
            if (cum<0.9f*tot && nc>=0.9f*tot && v>0.0f) {
               f90 = binf(b, j)-0.5f*b->binhz+b->binhz*(0.9f*tot-cum)/v;
            }
            cum = nc;
         }
         obw = f90-f10;
      }
   }
   absf = b->afc+e;
   /* gates */
   shthr = SH_ACQ;
   if (b->state==ST_L || ((b->state==ST_A || b->state==ST_H) && fabsf(e)<=lb)) {
      shthr = SH_TRACK;
   }
   if (dur<MIN_DUR) rej = '2';
   else if (sh<shthr) rej = '3';
   else if (obw<OBW_MIN || obw>OBW_MAX || share3>SHARE3_MAX) rej = '4';
   else if (fabsf(absf)>(float)b->W+((b->state==ST_L || b->state==ST_A) ? lb : G5_ACQ_HZ)) {
      rej = '5';   /* the NCO itself stays within +-W (move() clamps) */
   }
   else if (b->state!=ST_L && !(b->state==ST_A && fabsf(e)<=lb)) {
      if (blacklisted(b, absf)) rej = '6';
   }
   if (bafc_verbose) {
      float shdb = sh>0.0f ? 10.0f*log10f(sh) : -99.0f;
      if (rej) ev(b, "eval st=%c cls=%c dur=%.3f snr=%.1f obw=%.1fk pk=%.2f e=%+.0f abs=%+.0f acc=0 rej=G%c afc=%+.0f",
            stc(b->state), clc(b->cls), dur, shdb, obw/1000.0f, share3, e, absf, rej, b->afc);
      else ev(b, "eval st=%c cls=%c dur=%.3f snr=%.1f obw=%.1fk pk=%.2f e=%+.0f abs=%+.0f acc=1 afc=%+.0f rate=%+.2f",
            stc(b->state), clc(b->cls), dur, shdb, obw/1000.0f, share3, e, absf, b->afc, b->rate*60.0f/1000.0f);
   }
   if (rej) return;
   b->t_eacc = b->now;
   b->lastdur = dur;
   classify(b, dur);
   loop(b, e, absf, sh, obw);
}

/* ----------------------------------------------------------- segmentation */

static void pushpend(struct bafc_CH *b)
{
   int j;
   float *slot;
   if (b->npend==NOFF) {    /* oldest pending block joins the burst */
      for (j = b->k0; j<=b->k1; j++) b->S[j] += b->pend[j];
      b->nacc++;
      memmove(b->pend, b->pend+b->N, sizeof(float)*(size_t)b->N*(NOFF-1));
      b->npend--;
   }
   slot = b->pend+(size_t)b->npend*b->N;
   for (j = b->k0; j<=b->k1; j++) slot[j] = b->P[j];
   b->npend++;
}

static void flushpend(struct bafc_CH *b)
{
   int i, j;
   for (i = 0; i<b->npend; i++) {
      for (j = b->k0; j<=b->k1; j++) b->S[j] += b->pend[(size_t)i*b->N+j];
      b->nacc++;
   }
   b->npend = 0;
}

static void startacc(struct bafc_CH *b)
{
   memset(b->S, 0, sizeof(float)*(size_t)b->N);
   b->nacc = 0;
   b->npend = 0;
}

/* ON time before the first segment evaluation of a long ON run */
static double seg1(const struct bafc_CH *b)
{
   if (b->hint=='C' && b->nburst<NHIST) return SEG_S;
   /* IDLE/HOLD: whatever comes next may be another sonde (e.g. a burst sonde
      after a released continuous emitter): never evaluate before the
      longest burst could have ended */
   if (b->state==ST_I || b->state==ST_H) return SEG1_S;
   if (b->cls==CL_C) return SEG_S;
   if (b->cls==CL_L || b->cls==CL_S) return SEGB_S;
   return SEG1_S;
}

static void segment(struct bafc_CH *b, float q, float thon, float thoff)
{
   switch (b->seg) {
   case SG_OFF:
      if (q>thon) {
         if (++b->oncnt>=NON) {         /* burst start; first ON block dropped */
            b->seg = SG_ON;
            b->oncnt = b->offcnt = 0;
            b->t_on = b->now-(double)NON*b->tblk;
            b->t_seg = b->t_on;
            b->nseg = 0;
            b->t_burst = b->now;
            startacc(b);
            pushpend(b);
         }
      }
      else b->oncnt = 0;
      break;
   case SG_ON:
      b->t_burst = b->now;
      pushpend(b);
      if (q<thoff) {
         if (++b->offcnt>=NOFF) {       /* the NOFF confirmation blocks are dropped */
            b->seg = SG_WAIT;
            b->offcnt = b->oncnt = 0;
            b->npend = 0;
            b->waitblk = 0;
            b->t_off = b->now-(double)NOFF*b->tblk;
         }
      }
      else b->offcnt = 0;
      if (b->seg==SG_ON && b->now-b->t_seg>=(b->nseg ? SEG_S : seg1(b))) {
         /* continuous signal: evaluate a segment, start the next one */
         flushpend(b);
         evaluate(b, 1);
         b->segjust = 1;
         startacc(b);
         b->t_seg = b->now;
         b->nseg++;
         b->offcnt = 0;
      }
      break;
   case SG_WAIT:
      b->waitblk++;
      if (q>thon) {
         if (++b->oncnt>=NON) {         /* fragment: same burst continues */
            b->seg = SG_ON;
            b->oncnt = b->offcnt = 0;
            b->t_burst = b->now;
            pushpend(b);
            break;
         }
      }
      else b->oncnt = 0;
      if ((double)b->waitblk*b->tblk>=MERGE_S) {
         b->seg = SG_OFF;
         b->oncnt = 0;
         evaluate(b, 0);
      }
      break;
   }
}

/* ------------------------------------------------- line map (OFF blocks) */

static void lines_block(struct bafc_CH *b)
{
   int j, i, k0 = b->k0, k1 = b->k1, protect;
   float ag, ai, n0 = b->n0, ph = 0.5f*b->obwc;
   b->goff++;
   ag = b->goff<(long)GEMA ? 1.0f/(float)b->goff : 1.0f/GEMA;
   ai = b->tblk/LINE_TAU_S;
   for (j = k0; j<=k1; j++) {
      int hot;
      b->G[j] += (b->P[j]-b->G[j])*ag;
      hot = b->G[j]>LINE_K*n0*b->hsh[j];
      b->ind[j] += ((float)hot-b->ind[j])*ai;
   }
   if (b->goff%16) return;
   /* lines still there? forget after 60 s unseen */
   for (i = 0; i<b->nln; i++) {
      int jj = fbin(b, b->ln[i].f-b->afc);
      if (jj>=k0 && jj<=k1 && b->G[jj]>LINE_K*n0*b->hsh[jj]) b->ln[i].seen = b->now;
      if (b->now-b->ln[i].seen>LINE_FORGET_S) {
         ev(b, "line- f=%+.0f", b->ln[i].f);
         b->ln[i] = b->ln[--b->nln];
         i--;
         b->maskdirty = 1;
      }
   }
   /* new lines: persistent, narrow, not on the tracked sonde */
   protect = (b->state==ST_A || b->state==ST_L);
   for (j = k0+1; j<k1; j++) {
      float pk, thr, d, lg0, lgl, lgr, den, f;
      int a, c, hw;
      if (b->ind[j]<LINE_PERSIST || b->mask[j]) continue;
      if (!(b->G[j]>=b->G[j-1] && b->G[j]>b->G[j+1])) continue;
      if (protect && fabsf(binf(b, j))<=ph) continue;
      pk = b->G[j];
      /* core: bins above max(-20 dB of the peak, the +6 dB line level);
         a narrow line (CW, Hann main lobe) has <= LINE_CORE of them */
      thr = 0.01f*pk;
      a = j;
      while (a>k0 && b->G[a-1]>thr && b->G[a-1]>LINE_K*n0*b->hsh[a-1]) a--;
      c = j;
      while (c<k1 && b->G[c+1]>thr && b->G[c+1]>LINE_K*n0*b->hsh[c+1]) c++;
      if (c-a+1>LINE_CORE) continue;
      a = j; while (a>k0 && b->G[a-1]>LINE_K*n0*b->hsh[a-1] && j-a<LINE_MAXHW) a--;
      c = j; while (c<k1 && b->G[c+1]>LINE_K*n0*b->hsh[c+1] && c-j<LINE_MAXHW) c++;
      hw = (j-a>c-j ? j-a : c-j)+1;
      if (hw>LINE_MAXHW) hw = LINE_MAXHW;
      lg0 = logf(pk);
      lgl = logf(b->G[j-1]>1e-30f ? b->G[j-1] : 1e-30f);
      lgr = logf(b->G[j+1]>1e-30f ? b->G[j+1] : 1e-30f);
      den = lgl-2.0f*lg0+lgr;
      d = den<0.0f ? 0.5f*(lgl-lgr)/den : 0.0f;
      d = clampf(d, -0.5f, 0.5f);
      f = b->afc+((float)(j-b->N/2)+d)*b->binhz;
      if (b->nln<MAXLINES) i = b->nln++;
      else {
         int k;
         i = 0;
         for (k = 1; k<MAXLINES; k++) if (b->ln[k].seen<b->ln[i].seen) i = k;
      }
      b->ln[i].f = f;
      b->ln[i].hw = hw;
      b->ln[i].seen = b->now;
      b->maskdirty = 1;
      ev(b, "line f=%+.0f hw=%d snr=%.1f", f, hw, 10.0f*log10f(pk/(n0*b->hsh[j])));
      rebuild_mask(b);
   }
}

/* ----------------------------------------------- noise-shape adaptation */

/* slow (60 s) per-bin correction of the analytic noise shape from quiet
   blocks, clamped to +-2 dB (real-world tilt, e.g. sub-band filter ripple) */
static void adapt_block(struct bafc_CH *b)
{
   int j, cnt = 0;
   float a = b->tblk/ADAPT_TAU_S, md;
   for (j = b->k0; j<=b->k1; j++) {
      if (b->mask[j]) continue;
      b->radp[j] += (b->P[j]/(b->n0*b->hsh0[j])-b->radp[j])*a;
   }
   if (++b->adaptn%256) return;
   for (j = b->k0; j<=b->k1; j++) if (!b->mask[j]) b->tmp[cnt++] = b->radp[j];
   md = median(b->tmp, cnt);
   if (md<=0.0f) return;
   for (j = b->k0; j<=b->k1; j++) {
      b->hsh[j] = b->hsh0[j]*clampf(b->radp[j]/md, 1.0f/ADAPT_CLAMP, ADAPT_CLAMP);
   }
}

/* -------------------------------------------------------- time-outs etc. */

static void housekeeping(struct bafc_CH *b)
{
   /* never move inside a burst; a continuous signal (no gap) only at a
      segment boundary */
   if (b->seg!=SG_OFF && !b->segjust) return;
   b->segjust = 0;
   if (b->state==ST_A && b->now-b->t_conf>CONF_S) {
      /* G6: the jump was not confirmed (single false burst or a tap image) */
      blacklist(b, b->jabs);
      b->state = b->prevstate;
      move(b, b->pre, "revert");
   }
   if (b->state==ST_L && b->now-b->t_acc>LOCK2HOLD_S) {
      b->state = ST_H;
      b->noutl = 0;
      ev(b, "hold afc=%+.0f", b->afc);
   }
   if ((b->state==ST_H || b->state==ST_I) && b->t_acc>0.0
       && b->now-b->t_acc>HOME_S && b->now-b->t_home>=1.0) {
      b->t_home = b->now;
      if (b->afc!=b->home) {
         float d = clampf(b->home-b->afc, -HOME_SLEW, HOME_SLEW);
         move(b, b->afc+d, "home");
      }
      if (b->afc==b->home && b->state==ST_H) {
         b->state = ST_I;
         ev(b, "idle afc=%+.0f", b->afc);
      }
   }
}

/* ------------------------------------------------------------ one block */

/* bench/debug (env BAFC_SHAPE=<blocks>, with -b ..v): long-term mean of the
   block spectra over <blocks> blocks after a 256-block warm-up, printed once
   as measured/analytic noise shape in dB (pure-noise input expected) */
static long shapeblk = -1;

static void shapedump(struct bafc_CH *b)
{
   float *lt = b->mem+(size_t)21*b->N;
   int j;
   if (b->blk<=256 || b->blk>256+shapeblk) return;
   for (j = b->k0; j<=b->k1; j++) lt[j] += b->P[j];
   if (b->blk==256+shapeblk) {
      for (j = b->k0; j<=b->k1; j++) {
         ev(b, "shape f=%+.0f meas/model=%+.2f hsh0=%.2f n0=%.4g", binf(b, j),
            10.0*log10(lt[j]/(double)shapeblk/(b->n0*b->hsh0[j])),
            10.0*log10(b->hsh0[j]), b->n0);
      }
   }
}

static void block(struct bafc_CH *b)
{
   int N = b->N, k0 = b->k0, k1 = b->k1, j, M, k, i;
   float a, q, sum, thon, thoff, lo, hi, n0;
   float topv[MAXN/32+2];
   b->now = (double)b->n/(double)b->outrate;
   if (b->maskdirty) rebuild_mask(b);
   fftw(b->xr, b->xi, b->win, b->wr, b->wi, N);
   for (j = k0; j<=k1; j++) {
      int s = (j+N/2)&(N-1);
      b->P[j] = b->wr[s]*b->wr[s]+b->wi[s]*b->wi[s];
   }
   b->blk++;
   /* noise: EMA spectrum, kappa x 30th percentile of A/H */
   a = b->blk<(long)AEMA ? 1.0f/(float)b->blk : 1.0f/AEMA;
   for (j = k0; j<=k1; j++) b->A[j] += (b->P[j]-b->A[j])*a;
   if (b->blk<=8 || (b->blk&7)==0) {
      double nef = b->blk<(long)AEMA ? (double)b->blk : (2.0*AEMA-1.0);
      int cnt = 0;
      for (j = k0; j<=k1; j++) if (!b->mask[j]) b->tmp[cnt++] = b->A[j]/b->hsh[j];
      if (cnt>8) {
         b->n0 = kappa(nef)*kth(b->tmp, cnt, (int)(0.3f*(float)cnt));
         for (j = k0; j<=k1; j++) b->inv[j] = 1.0f/(b->n0*b->hsh[j]);
      }
   }
   n0 = b->n0;
   if (shapeblk>0) shapedump(b);
   if ((b->blk&255)==0) static_check(b);
   if (b->blk<WARMBLK || n0<=0.0f) return;
   /* detection band: the window (IDLE/ACQUIRE/HOLD) or the locked hump */
   if (b->state==ST_L) {
      hi = 0.5f*b->obwc+lockband(b);
      lo = -hi;
   }
   else {
      hi = (float)b->W+0.5f*b->obwc-b->afc;
      lo = -(float)b->W-0.5f*b->obwc-b->afc;
   }
   {
      int d0 = fbin(b, lo), d1 = fbin(b, hi), ntop;
      if (d0<k0) d0 = k0;
      if (d1>k1) d1 = k1;
      M = 0;
      for (j = d0; j<=d1; j++) if (!b->mask[j]) M++;
      if (M<8) {
         housekeeping(b);
         return;
      }
      /* line-robust trimmed mean of the per-bin SNR (top 3 % dropped) */
      ntop = (int)ceilf(TRIM*(float)M);
      if (ntop>MAXN/32+1) ntop = MAXN/32+1;
      for (i = 0; i<ntop; i++) topv[i] = -1e30f;
      sum = 0.0f;
      for (j = d0; j<=d1; j++) {
         float v;
         if (b->mask[j]) continue;
         v = b->P[j]*b->inv[j]-1.0f;
         sum += v;
         if (v>topv[ntop-1]) {          /* keep the ntop largest, sorted */
            k = ntop-1;
            while (k>0 && topv[k-1]<v) {
               topv[k] = topv[k-1];
               k--;
            }
            topv[k] = v;
         }
      }
      for (i = 0; i<ntop; i++) sum -= topv[i];
      q = sum/(float)(M-ntop);
      thon = q0(M)+ONK/sqrtf((float)M);
      thoff = q0(M)+OFFK/sqrtf((float)M);
   }
   segment(b, q, thon, thoff);
   if (b->seg!=SG_OFF && b->now-b->t_on>STUCK_S && b->now-b->t_eacc>STUCK_S) {
      lines_block(b);                  /* deadlock guard (see STUCK_S) */
   }
   if (b->seg==SG_OFF) {
      lines_block(b);
      if ((b->state==ST_I || b->state==ST_H) && b->now-b->t_burst>ADAPT_QUIET_S
          && b->blk>(long)AEMA) adapt_block(b);
   }
   housekeeping(b);
}

void bafc_tapn(struct bafc_CH *b, const float re[], const float im[], int m,
                uint64_t n)
{
   int i;
   if (!b || !b->cfgok) return;
   if (shapeblk<0) {
      const char *e = getenv("BAFC_SHAPE");
      shapeblk = e ? atol(e) : 0;
   }
   for (i = 0; i<m; i++) {
      b->xr[b->fill] = re[i];
      b->xi[b->fill] = im[i];
      if (++b->fill>=b->N) {
         b->fill = 0;
         b->n = n;
         block(b);
      }
   }
}
