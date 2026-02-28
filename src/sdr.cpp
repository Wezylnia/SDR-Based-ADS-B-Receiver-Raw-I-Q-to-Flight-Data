#include "sdr.h"
#include <stdio.h>
#include <string.h>

/* ---------------------------------------------------------------
   Katman 1 – Donanım ve Veri Toplama
   librtlsdr async callback → ring buffer → decode thread
   --------------------------------------------------------------- */

/* Async callback: librtlsdr iç thread'inden çağrılır */
static void rtlsdr_cb(unsigned char *buf, uint32_t len, void *ctx)
{
    SdrDevice *s = (SdrDevice *)ctx;

    if (!s->running) {
        rtlsdr_cancel_async(s->dev);
        return;
    }

    /* librtlsdr len her zaman SDR_BLOCK_LEN dönmelidir;
       kısa gelirse (başlangıç boflüğu) at. */
    if (len < SDR_BLOCK_LEN) return;

    uint32_t next_write = (s->write_idx + 1) & (SDR_RING_SLOTS - 1);

    EnterCriticalSection(&s->ring_cs);
    if (next_write == s->read_idx) {
        /* Buffer dolu: en eski bloğu eze */
        s->read_idx = (s->read_idx + 1) & (SDR_RING_SLOTS - 1);
    }
    memcpy(s->ring[s->write_idx], buf, SDR_BLOCK_LEN);
    s->write_idx = next_write;
    LeaveCriticalSection(&s->ring_cs);
}

static DWORD WINAPI sdr_thread_fn(LPVOID arg)
{
    SdrDevice *s = (SdrDevice *)arg;
    /* buf_num=0 → kütüphane varsayılanı (15 buffer)
       buf_len = SDR_BLOCK_LEN → callback'i tam bu boyuta sabitle */
    rtlsdr_read_async(s->dev, rtlsdr_cb, s, 0, SDR_BLOCK_LEN);
    return 0;
}

int sdr_open(SdrDevice *s)
{
    memset(s, 0, sizeof(*s));

    int count = rtlsdr_get_device_count();
    if (count <= 0) {
        fprintf(stderr, "[SDR] Cihaz bulunamadı!\n");
        return -1;
    }
    fprintf(stderr, "[SDR] Bulunan cihaz: %s\n", rtlsdr_get_device_name(0));

    if (rtlsdr_open(&s->dev, 0) < 0) {
        fprintf(stderr, "[SDR] rtlsdr_open başarısız!\n");
        return -1;
    }

    rtlsdr_set_sample_rate(s->dev, SDR_SAMPLE_RATE);
    rtlsdr_set_center_freq(s->dev, SDR_FREQ_HZ);

    /* Manuel kazanç, maksimuma yakın */
    rtlsdr_set_tuner_gain_mode(s->dev, 1);           /* 1 = manual */
    rtlsdr_set_tuner_gain(s->dev, (int)(SDR_GAIN_DB * 10.0f));

    /* AGC kapalı (manuel mod) */
    rtlsdr_set_agc_mode(s->dev, 0);

    rtlsdr_reset_buffer(s->dev);

    uint32_t actual_sr = rtlsdr_get_sample_rate(s->dev);
    uint32_t actual_fc = rtlsdr_get_center_freq(s->dev);
    fprintf(stderr, "[SDR] FC=%u Hz  SR=%u SPS  Gain=%.1f dB\n",
            actual_fc, actual_sr, SDR_GAIN_DB);

    InitializeCriticalSection(&s->ring_cs);
    s->write_idx = 0;
    s->read_idx  = 0;
    return 0;
}

void sdr_close(SdrDevice *s)
{
    if (s->dev) {
        rtlsdr_close(s->dev);
        s->dev = NULL;
    }
    DeleteCriticalSection(&s->ring_cs);
}

void sdr_start_async(SdrDevice *s)
{
    s->running = 1;
    s->async_thread = CreateThread(NULL, 0, sdr_thread_fn, s, 0, NULL);
    if (!s->async_thread) {
        fprintf(stderr, "[SDR] Async thread başlatılamadı!\n");
    }
}

void sdr_stop_async(SdrDevice *s)
{
    s->running = 0;
    rtlsdr_cancel_async(s->dev);
    if (s->async_thread) {
        WaitForSingleObject(s->async_thread, 5000);
        CloseHandle(s->async_thread);
        s->async_thread = NULL;
    }
}

int sdr_pop_block(SdrDevice *s, uint8_t *out)
{
    int got = 0;
    EnterCriticalSection(&s->ring_cs);
    if (s->read_idx != s->write_idx) {
        memcpy(out, s->ring[s->read_idx], SDR_BLOCK_LEN);
        s->read_idx = (s->read_idx + 1) & (SDR_RING_SLOTS - 1);
        got = 1;
    }
    LeaveCriticalSection(&s->ring_cs);
    return got;
}
