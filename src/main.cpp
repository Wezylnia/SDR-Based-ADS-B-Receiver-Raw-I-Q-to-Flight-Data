#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <windows.h>

#include "sdr.h"
#include "dsp.h"
#include "adsb.h"
#include "aircraft.h"
#include "api_server.h"

/* ---------------------------------------------------------------
   FlightRadar – ADS-B Decoder
   7-katmanlı sinyal işleme pipeline.

   Mimari:
     [librtlsdr iç thread] → ring buffer
     [Decode thread/main]  → magnitude → preamble → demodulate
                           → parse → aircraft_update
     [API thread]          → HTTP GET /aircraft  /stats
   --------------------------------------------------------------- */

/* Normalize preamble oranı ve mutlak zemin.
   RATIO : HI pulse'ların LO ortalamasına oranı. 2.0 = 6dB SNR.
   FLOOR : HI pulse'lar bu mutlak değerin altındaysa atla (pure DC).  */
#define PREAMBLE_RATIO  2.0f
#define PREAMBLE_FLOOR  3
#define MAX_AIRCRAFT_DISPLAY 256

/* Blok sınırında kesilen mesajlar için örtme tamponütamponu.
   Son MSG_SAMPLES-1 magnitude değerini bir sonraki bloğa taşır.  */
#define CARRY_LEN  (MSG_SAMPLES - 1)

/* Bir blokta maksimum kaç preamble hit'i işlenecek */
#define MAX_HITS_PER_BLOCK  64

/* Prune periyodu (ms) */
#define PRUNE_INTERVAL_MS   10000

/* ---------------------------------------------------------------
   İstatistik çıktısı
   --------------------------------------------------------------- */
static volatile int  s_quit = 0;

static BOOL WINAPI console_ctrl_handler(DWORD ctrl_type)
{
    if (ctrl_type == CTRL_C_EVENT || ctrl_type == CTRL_CLOSE_EVENT) {
        fprintf(stderr, "\n[MAIN] Kapatılıyor...\n");
        s_quit = 1;
        return TRUE;
    }
    return FALSE;
}

/* ---------------------------------------------------------------
   main
   --------------------------------------------------------------- */
int main(void)
{
    /* Ctrl+C işleyicisi */
    SetConsoleCtrlHandler(console_ctrl_handler, TRUE);

    fprintf(stderr, "=== FlightRadar ADS-B Decoder ===\n");
    fprintf(stderr, "Frekans : %u MHz\n", SDR_FREQ_HZ / 1000000u);
    fprintf(stderr, "SR      : %u MSPS\n", SDR_SAMPLE_RATE / 1000000u);
    fprintf(stderr, "=================================\n\n");

    /* Katman 2: LUT ön-hesaplama */
    mag_lut_init();
    fprintf(stderr, "[MAIN] Magnitude LUT hazır (65536 girdi).\n");

    /* Uçak tablosu başlatma */
    aircraft_table_init();

    /* Katman 7: API sunucu başlatma */
    if (api_server_start(8080) < 0) {
        fprintf(stderr, "[MAIN] API sunucu başlatılamadı, devam edilir...\n");
    }

    /* Katman 1: SDR cihazını aç */
    SdrDevice sdr;
    if (sdr_open(&sdr) < 0) {
        fprintf(stderr, "[MAIN] SDR cihazı açılamadı!\n");
        api_server_stop();
        return 1;
    }

    /* Async SDR başlat */
    sdr_start_async(&sdr);
    fprintf(stderr, "[MAIN] SDR asenkron alım başladı. Ctrl+C ile durdurun.\n\n");

    /* Çalışma arabellekleri */
    uint8_t *iq_block  = (uint8_t *)malloc(SDR_BLOCK_LEN);
    int     *hits      = (int *)malloc(MAX_HITS_PER_BLOCK * sizeof(int));

    if (!iq_block || !hits) {
        fprintf(stderr, "[MAIN] Bellek ayırma hatası!\n");
        sdr_stop_async(&sdr);
        sdr_close(&sdr);
        return 1;
    }

    long  total_msgs      = 0;
    long  crc_ok           = 0;
    long  blocks_read      = 0;
    long  diag_raw_hits    = 0;
    uint8_t diag_max_mag   = 0;
    float diag_avg_mag_acc = 0.0f;
    long  diag_avg_mag_cnt = 0;
    DWORD last_prune       = GetTickCount();
    DWORD last_stats       = GetTickCount();

    /* Blok sınırı örtme tamponü: önceki bloğun son CARRY_LEN sample'ı */
    int   n_samples  = SDR_BLOCK_LEN / 2;   /* bir blokta kaç sample */
    uint8_t *carry_mag = (uint8_t *)calloc(CARRY_LEN + n_samples, 1);
    if (!carry_mag) {
        fprintf(stderr, "[MAIN] carry_mag bellek hatası!\n");
        goto cleanup;
    }

    /* -------------------------------------------------------
       Ana decode döngüsü
       ------------------------------------------------------- */
    while (!s_quit) {
        /* Ring buffer'dan blok al */
        if (!sdr_pop_block(&sdr, iq_block)) {
            /* Blok yok; kısa bekle (CPU'yu boşalt) */
            Sleep(1);
            continue;
        }
        blocks_read++;

        /* Carry tamponü + yeni blok birleştirilerek pipeline'a ver.
           carry_mag: [CARRY_LEN önceki sample | n_samples yeni sample]
           Toplam uzunluk: CARRY_LEN + n_samples                       */

        /* 1. Yeni bloğun magnitude değerlerini carry bitmesinin hemen arkasına yaz */
        block_to_mag(iq_block, carry_mag + CARRY_LEN, n_samples);

        /* Tanı: bu bloktaki max + ortalama magnitude */
        long blk_sum = 0;
        for (int k = CARRY_LEN; k < CARRY_LEN + n_samples; k++) {
            if (carry_mag[k] > diag_max_mag) diag_max_mag = carry_mag[k];
            blk_sum += carry_mag[k];
        }
        diag_avg_mag_acc += (float)blk_sum / n_samples;
        diag_avg_mag_cnt++;

        /* 2. Tüm pencereleri tara: normalize edilmiş ratio-bazlı tespiti */
        int total_len = CARRY_LEN + n_samples;

        /* Tanı: eşitsiz ratio ile ham hit sayısı */
        diag_raw_hits += preamble_scan(carry_mag, total_len,
                                       hits, MAX_HITS_PER_BLOCK, 1.5f, 2);

        int n_hits = preamble_scan(carry_mag, total_len,
                                   hits, MAX_HITS_PER_BLOCK,
                                   PREAMBLE_RATIO, PREAMBLE_FLOOR);

        for (int h = 0; h < n_hits; h++) {
            int offset = hits[h];
            if (offset + MSG_SAMPLES > total_len) continue;

            uint8_t raw_msg[ADS_B_BYTES];
            if (!demodulate_frame(carry_mag + offset, raw_msg)) continue;

            total_msgs++;
            api_stats_inc_messages();

            ParsedMsg pmsg;
            if (!adsb_parse(raw_msg, &pmsg)) {
                api_stats_inc_crc_errors();
                continue;
            }
            crc_ok++;
            aircraft_update(&pmsg);

            fprintf(stderr, "[MSG] ICAO:%06X DF:%2d TC:%2d",
                    pmsg.icao, pmsg.df, pmsg.tc);
            if (pmsg.callsign[0])
                fprintf(stderr, " CS:%-8s", pmsg.callsign);
            if (pmsg.altitude_ft >= 0)
                fprintf(stderr, " ALT:%d m", (int)(pmsg.altitude_ft * 0.3048f));
            if (pmsg.speed_kt >= 0)
                fprintf(stderr, " SPD:%d km/h", (int)(pmsg.speed_kt * 1.852f));
            if (pmsg.heading_deg >= 0)
                fprintf(stderr, " HDG:%d°", pmsg.heading_deg);
            fprintf(stderr, "\n");
        }

        /* 3. Carry tamponünü güncelle: yeni bloğun son CARRY_LEN sample'ını sakla */
        memmove(carry_mag, carry_mag + n_samples, CARRY_LEN);

        /* Periyodik temizlik */
        DWORD now = GetTickCount();
        if (now - last_prune > PRUNE_INTERVAL_MS) {
            aircraft_prune();
            last_prune = now;
        }

        /* Her 2 saniyede istatistik */
        if (now - last_stats > 2000) {
            Aircraft ac_buf[MAX_AIRCRAFT_DISPLAY];
            int n_ac = aircraft_snapshot(ac_buf, MAX_AIRCRAFT_DISPLAY);
            float avg_mag = (diag_avg_mag_cnt > 0)
                            ? diag_avg_mag_acc / diag_avg_mag_cnt : 0.0f;
            fprintf(stderr,
                "[STATS] Blok:%ld  Mesaj:%ld  CRC-OK:%ld  Uçak:%d  "
                "MaxMag:%d  AvgMag:%.1f  RawHit:%ld\n",
                blocks_read, total_msgs, crc_ok, n_ac,
                (int)diag_max_mag, avg_mag, diag_raw_hits);
            diag_max_mag    = 0;
            diag_raw_hits   = 0;
            diag_avg_mag_acc = 0.0f;
            diag_avg_mag_cnt = 0;

            /* İzlenen uçakları listele */
            for (int i = 0; i < n_ac; i++) {
                const Aircraft *a = &ac_buf[i];
                char alt_s[16], spd_s[16], hdg_s[16];
                if (a->altitude_ft >= 0)
                    snprintf(alt_s, sizeof(alt_s), "%d", (int)(a->altitude_ft * 0.3048f));
                else snprintf(alt_s, sizeof(alt_s), "-");
                if (a->speed_kt >= 0)
                    snprintf(spd_s, sizeof(spd_s), "%d", (int)(a->speed_kt * 1.852f));
                else snprintf(spd_s, sizeof(spd_s), "-");
                if (a->heading_deg  >= 0) snprintf(hdg_s, sizeof(hdg_s), "%d", a->heading_deg);
                else snprintf(hdg_s, sizeof(hdg_s), "-");

                fprintf(stderr,
                    "  %06X %-8s  ALT:%-6s m  SPD:%-5s km/h  HDG:%-3s",
                    a->icao,
                    a->callsign[0] ? a->callsign : "?",
                    alt_s, spd_s, hdg_s);

                if (a->lat_valid)
                    fprintf(stderr, "  POS:(%.4f,%.4f)", a->lat, a->lon);
                fprintf(stderr, "\n");
            }
            last_stats = now;
        }
    }

    /* -------------------------------------------------------
       Temizlik
       ------------------------------------------------------- */
cleanup:
    fprintf(stderr, "[MAIN] SDR durduruluyor...\n");
    sdr_stop_async(&sdr);
    sdr_close(&sdr);

    fprintf(stderr, "[MAIN] API sunucu durduruluyor...\n");
    api_server_stop();

    free(iq_block);
    free(carry_mag);
    free(hits);

    fprintf(stderr, "[MAIN] Toplam blok: %ld  Mesaj: %ld  CRC-OK: %ld\n",
            blocks_read, total_msgs, crc_ok);
    fprintf(stderr, "[MAIN] Çıkış.\n");
    return 0;
}