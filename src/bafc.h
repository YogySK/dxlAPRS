/*
 * dxlAPRS toolchain
 *
 * Burst-aware automatic frequency control for sdrtst FM channels.
 *
 * SPDX-License-Identifier:	GPL-2.0+
 */

#ifndef bafc_H_
#define bafc_H_
#include <stdint.h>

/* One burst-AFC state per channel frequency (pool keyed by Hz, survives
   config reloads and channel reordering). sdr.c feeds it the IF IIR output
   sampled at m x the output rate (the "analysis tap"); it estimates the
   sonde frequency once per burst and moves the channel NCO only between
   bursts. See bafc.c for the algorithm. */
struct bafc_CH;

extern int bafc_mode;      /* 0 legacy (no -b), 1 all f lines, 2 only b1 lines */
extern int bafc_verbose;   /* 1: BAFC event lines on stderr (-b 1v / -b 2v) */
extern int bafc_deadin;    /* set by sdr.c per IQ block: 1 = constant (dead) input */

struct bafc_CFG {
   uint32_t hz;            /* channel frequency, Hz (pool key, printed) */
   int32_t wHz;            /* AFC window +-Hz around the nominal, > 0 */
   int32_t homeHz;         /* learned home offset (sdrcfg h token), Hz */
   char hint;              /* class hint 'L','S','C' or 0 (sdrcfg t token) */
   uint32_t iqrate;        /* IQ sample rate, Hz */
   uint32_t outrate;       /* channel output (audio) rate, Hz */
   float g;                /* IF IIR coefficient (sdr_iirgain) */
};

/* start a config pass: every entry not bound again is considered unused */
extern void bafc_newgen(void);
/* entry for channel hz (created at home offset if new) */
extern struct bafc_CH * bafc_bind(uint32_t hz);
/* end a config pass: free entries unused for 10 min of stream time */
extern void bafc_endgen(uint64_t nout, uint32_t outrate);
/* (re)configure an entry; cheap when nothing changed */
extern void bafc_setup(struct bafc_CH *, const struct bafc_CFG *);

/* current NCO correction relative to the channel nominal, Hz */
extern float bafc_afchz(const struct bafc_CH *);
/* analysis tap decimation m (tap rate = m x output rate), 0 = no tap */
extern int bafc_m(const struct bafc_CH *);
/* cnt analysis samples (interleaved re, im), m per output sample, the first
   one belonging to output sample n0 (stream clock) */
extern void bafc_tapn(struct bafc_CH *, const float iq[], int cnt, int m,
                uint64_t n0);
/* the NCO increment actually changed (called by sdr.c) */
extern void bafc_ncomoved(struct bafc_CH *);
/* state letter for -v: I idle, A acquire, L locked, H hold */
extern char bafc_state(const struct bafc_CH *);

#endif /* bafc_H_ */
