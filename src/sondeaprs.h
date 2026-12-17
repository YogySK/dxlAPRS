/*
 * dxlAPRS toolchain
 *
 * Copyright (C) Christian Rabler <oe5dxl@oevsv.at>
 *
 * SPDX-License-Identifier:	GPL-2.0+
 */


#ifndef sondeaprs_H_
#define sondeaprs_H_
#ifndef X2C_H_
#include "X2C.h"
#endif
#ifndef aprsstr_H_
#include "aprsstr.h"
#endif

typedef uint32_t sondeaprs_TIME;

struct sondeaprs_SDRBLOCK;


struct sondeaprs_SDRBLOCK {
   uint32_t freq;
   uint32_t maxafc;
   uint32_t db;
   int32_t afc;
   char name[4];
   char valid;
};

struct sondeaprs_EXTDATA;


struct sondeaprs_EXTDATA {
   int32_t fstate;    /* -1=unknown; RS41: raw low byte of the 0x79 status
                         flags (bit0 flight, bit1 descent: 1 ascent, 3 descent) */
   int32_t bk;        /* burst-kill armed: 0 or 1 */
   double tmphum;     /* humidity sensor temperature (X2C_max_real if N/A) */
   double ozonExtV;   /* ozone external voltage (0 if N/A) */
   int32_t mesok;     /* RS92: -1=unknown, 0=sensors cold, 1=sensors warm */
   int32_t ozonInstType; /* iMET: ozone instrument type, -1=unknown */
   int32_t ozonInstNum;  /* iMET: ozone instrument number, -1=unknown */
   double imetTi;     /* iMET: internal temp (X2C_max_real if N/A) */
   double imetTp;     /* iMET: probe temp (X2C_max_real if N/A) */
   double imetTu;     /* iMET: unknown temp (X2C_max_real if N/A) */
   double dewp;       /* C34: dew point (X2C_max_real if N/A) */
};

/* Multi-GNSS RS41 (fw 0x50DD) raw block contents for the JSON "gnss" object
   and the "auth"/"gnssmode" keys. Only decoders41() sets sondeaprs_pgnssx,
   and only for the senddata() call of a frame that carried a CRC-good 0x82
   or 0x83 block; it is NULL otherwise, so no other output changes. */
struct sondeaprs_GNSSX {
   char has82;          /* 0x82 (exact length 0x26) seen in this frame */
   char has83;          /* 0x83 (exact length 0x29) seen in this frame */
   char auth;           /* CRC-good 0x96 (authentication tag) in this frame */
   char hasmode;        /* calibration subframe 0x31 known: mode valid */
   uint16_t vdop;       /* 0x82 +26 u16 LE, x0.01 */
   uint16_t hdop;       /* 0x82 +28 u16 LE, x0.01 */
   uint16_t tdop;       /* 0x82 +30 u16 LE, x0.01 */
   uint8_t q32;         /* 0x82 +32 raw (accuracy-like, meaning unknown) */
   uint8_t q33;         /* 0x82 +33 raw (NOT confirmed as speed accuracy) */
   uint8_t mux[3];      /* 0x82 +35..+37 raw multiplexed slot */
   uint8_t cno[4];      /* 0x83 +0..+3 per system GPS,GAL,GLO,BDS; 0xFF=off */
   uint8_t mask[21];    /* 0x83 +4..+24 used-SV bits, flat index 1..168 */
   uint8_t nib[16];     /* 0x83 +25..+40 4-bit value per used SV, low first */
   uint8_t mode[2];     /* calibration 0x318/0x319 (07 01 = multi-GNSS) */
};

extern struct sondeaprs_GNSSX * sondeaprs_pgnssx;

/* RS41 humidity with the default RH2 model: decoders41() passes it to
   senddata() already limited to 0..100 and sets these two only around that
   call (reset afterwards, so other sonde types and -H are unaffected).
   hyglim: the JSON "h" is also written for 0 <= h <= 0.1 (otherwise only
   0.1 < h <= 100, as before); hygraw: the value before limiting when it
   was outside 0..100 (X2C_max_real otherwise), written as "hraw" if it is
   still outside 0..100 after rounding to 0.1. */
extern char sondeaprs_hyglim;

extern double sondeaprs_hygraw;

extern struct sondeaprs_EXTDATA sondeaprs_extdata;

#define sondeaprs_VERSION "sondemod 1.37b"

#define sondeaprs_minusG "G"

#define sondeaprs_minusE "E"

#define sondeaprs_minusP "P"

#define sondeaprs_minusa "a"

#define sondeaprs_LASTSECONDS 3600

#define sondeaprs_BEFOREBURST 100000

struct sondeaprs__D0;


struct sondeaprs__D0 {
   uint32_t num;
   uint32_t level;
};

typedef struct sondeaprs__D0 sondeaprs_SATSIG[12];

typedef struct sondeaprs__D0 * sondeaprs_pSATSIG;

struct sondeaprs_UDPDESTS;

typedef struct sondeaprs_UDPDESTS * sondeaprs_pUDPDESTS;


struct sondeaprs_UDPDESTS {
   sondeaprs_pUDPDESTS next;
   uint32_t ipnum;
   uint32_t port;
};

struct sondeaprs_XDATA;

struct sondeaprs__D1;


struct sondeaprs__D1 {
   uint32_t len;
   char frame[256];
};


struct sondeaprs_XDATA {
   uint32_t cnt;
   struct sondeaprs__D1 xdata[10];
};

extern void sondeaprs_senddata(double, double, double,
                double, double, double, double,
                double, double, double, double,
                double, double, double, double,
                double, uint32_t, uint32_t, char [],
                uint32_t, uint32_t, uint32_t, uint32_t, double,
                 char [], uint32_t, uint32_t, double,
                char, char, int32_t, char [], uint32_t,
                 char [], uint32_t, sondeaprs_pSATSIG,
                struct sondeaprs_SDRBLOCK, int32_t,
                struct sondeaprs_XDATA);

extern int32_t sondeaprs_GetIp(char [], uint32_t, uint32_t *,
                uint32_t *, uint32_t *);

extern char sondeaprs_via[100];

extern char sondeaprs_destcall[100];

extern char sondeaprs_objname[100];

extern char sondeaprs_commentfn[1025];

extern char sondeaprs_csvfilename[1025];

extern char sondeaprs_sym[2];

extern uint32_t sondeaprs_toport;

extern uint32_t sondeaprs_maxsenddistance;

extern uint32_t sondeaprs_expire;

extern uint32_t sondeaprs_ipnum;

extern char sondeaprs_verb;

extern char sondeaprs_verb2;

extern char sondeaprs_nofilter;

extern char sondeaprs_json;

extern int32_t sondeaprs_comptyp;

extern int32_t sondeaprs_udpsock;

extern char sondeaprs_anyip;

extern char sondeaprs_sendmon;

extern char sondeaprs_dao;

extern struct aprsstr_POSITION sondeaprs_mypos;

extern float sondeaprs_myalt;

struct sondeaprs__D2;


struct sondeaprs__D2 {
   uint32_t beacontime;
   uint32_t below;
};

extern struct sondeaprs__D2 sondeaprs_beacontimes[20];

struct sondeaprs__D3;


struct sondeaprs__D3 {
   struct aprsstr_POSITION leftdown;
   struct aprsstr_POSITION rightup;
};

extern struct sondeaprs__D3 sondeaprs_rectfence;

extern sondeaprs_pUDPDESTS sondeaprs_axudpdests;

extern sondeaprs_pUDPDESTS sondeaprs_jsondests;


extern void sondeaprs_BEGIN(void);


#endif /* sondeaprs_H_ */
