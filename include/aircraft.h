#pragma once
#include <stdint.h>
#include "adsb.h"

/* ---------------------------------------------------------------
   Katman 6 – Uçak Tablosu
   ICAO adresine göre hash map; son görülme zamanı + pozisyon vb.
   Thread-safe: her fonksiyon içte mutex kullanır.
   --------------------------------------------------------------- */

/* Saniye cinsinden görülmeme süresi; bu süre geçen kayıtlar silinir */
#define AIRCRAFT_TTL_S  60

typedef struct {
    uint32_t icao;
    char     callsign[9];
    int      altitude_ft;    /* -1 = bilinmiyor */
    int      speed_kt;       /* -1 = bilinmiyor */
    int      heading_deg;    /* -1 = bilinmiyor */
    int      vert_rate_fpm;  /* -1 = bilinmiyor */
    double   lat;            /* 0.0 = geçersiz (flag: lat_valid bakılır) */
    double   lon;
    int      lat_valid;

    /* CPR state – global decode için */
    int      cpr_even_valid;
    uint32_t cpr_even_lat;
    uint32_t cpr_even_lon;
    int64_t  cpr_even_ts;    /* GetTickCount64 */

    int      cpr_odd_valid;
    uint32_t cpr_odd_lat;
    uint32_t cpr_odd_lon;
    int64_t  cpr_odd_ts;

    int64_t  last_seen_ms;   /* GetTickCount64 */
} Aircraft;

/* Tabloyu başlatır (bir kez çağrılır). */
void aircraft_table_init(void);

/* ParsedMsg ile tabloyu günceller; yeni uçaksa oluşturulur.   */
void aircraft_update(const ParsedMsg *msg);

/* Tablodaki tüm uçakları out[] dizisine kopyalar.
   max_count: out dizisinin kapasitesi
   Dönen değer: kopyalanan kayıt sayısı.                       */
int aircraft_snapshot(Aircraft *out, int max_count);

/* Son AIRCRAFT_TTL_S saniyede görülmeyen kayıtları siler.     */
void aircraft_prune(void);
