#pragma once
#include <stdint.h>
#include <rtl-sdr.h>
#include <windows.h>

/* ---------------------------------------------------------------
   Katman 1 – Donanım ve Veri Toplama
   RTL-SDR'yi async modda çalıştırır.
   Gelen ham uint8_t IQ bloklarını ring buffer'a yazar;
   decode thread bloğu ring buffer'dan okur.
   --------------------------------------------------------------- */

#define SDR_FREQ_HZ      1090000000u  /* 1090 MHz – ADS-B */
#define SDR_SAMPLE_RATE  2000000u     /* 2 MSPS  → 0.5 µs/sample */
#define SDR_GAIN_DB      49.6f        /* RTL-SDR için maksimum; zayıf antenle gerekli */

/* Ring buffer: 64 slot × 16384 byte/slot  (~1 MB)
   librtlsdr varsayılan callback boyutu 16384'tür;
   eşleştirerek blok-sınırı kesmesini sıfıra indiriyoruz.           */
#define SDR_BLOCK_LEN    16384u       /* bytes (librtlsdr default) */
#define SDR_RING_SLOTS      64u

typedef struct {
    rtlsdr_dev_t    *dev;

    /* --- ring buffer -------------------------------------------*/
    uint8_t          ring[SDR_RING_SLOTS][SDR_BLOCK_LEN];
    volatile uint32_t write_idx;        /* üretici (SDR callback) */
    volatile uint32_t read_idx;         /* tüketici (decode loop) */
    CRITICAL_SECTION ring_cs;

    /* --- async thread ------------------------------------------*/
    HANDLE           async_thread;
    volatile int     running;
} SdrDevice;

/* Dönen değer: 0 başarı, <0 hata */
int  sdr_open(SdrDevice *s);
void sdr_close(SdrDevice *s);
void sdr_start_async(SdrDevice *s);
void sdr_stop_async(SdrDevice *s);

/* Blok varsa out'a kopyalar ve 1 döner; boşsa 0 döner.
   out: SDR_BLOCK_LEN byte'lık alan olmalıdır.           */
int  sdr_pop_block(SdrDevice *s, uint8_t *out);
