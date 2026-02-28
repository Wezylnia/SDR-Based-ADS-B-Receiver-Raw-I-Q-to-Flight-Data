#include "aircraft.h"
#include "adsb.h"
#include <windows.h>
#include <string.h>
#include <stdio.h>
#include <unordered_map>
#include <mutex>

/* ---------------------------------------------------------------
   Katman 6 – Uçak Tablosu
   std::unordered_map<uint32_t, Aircraft> + std::mutex
   Thread-safe get/update/snapshot/prune
   --------------------------------------------------------------- */

static std::unordered_map<uint32_t, Aircraft> s_table;
static std::mutex s_mutex;

void aircraft_table_init(void)
{
    std::lock_guard<std::mutex> lock(s_mutex);
    s_table.clear();
}

void aircraft_update(const ParsedMsg *msg)
{
    if (!msg->valid) return;

    std::lock_guard<std::mutex> lock(s_mutex);

    Aircraft &ac = s_table[msg->icao];

    /* İlk kez ekleniyorsa varsayılanları doldur */
    if (ac.icao == 0) {
        memset(&ac, 0, sizeof(ac));
        ac.icao        = msg->icao;
        ac.altitude_ft = -1;
        ac.speed_kt    = -1;
        ac.heading_deg = -1;
        ac.vert_rate_fpm = -1;
    }

    ac.last_seen_ms = (int64_t)GetTickCount64();

    /* Callsign */
    if (msg->callsign[0] != '\0') {
        strncpy(ac.callsign, msg->callsign, 8);
        ac.callsign[8] = '\0';
    }

    /* İrtifa */
    if (msg->altitude_ft >= 0)
        ac.altitude_ft = msg->altitude_ft;

    /* Hız & yön */
    if (msg->speed_kt >= 0)
        ac.speed_kt = msg->speed_kt;
    if (msg->heading_deg >= 0)
        ac.heading_deg = msg->heading_deg;
    if (msg->vert_rate_fpm != -1)
        ac.vert_rate_fpm = msg->vert_rate_fpm;

    /* CPR konum güncelleme */
    if (msg->cpr_valid) {
        int64_t now = (int64_t)GetTickCount64();

        if (msg->cpr_odd == 0) {
            ac.cpr_even_valid = 1;
            ac.cpr_even_lat   = msg->cpr_lat;
            ac.cpr_even_lon   = msg->cpr_lon;
            ac.cpr_even_ts    = now;
        } else {
            ac.cpr_odd_valid  = 1;
            ac.cpr_odd_lat    = msg->cpr_lat;
            ac.cpr_odd_lon    = msg->cpr_lon;
            ac.cpr_odd_ts     = now;
        }

        /* Global decode: her iki mesaj da varsa ve 10 saniye içindeyse */
        if (ac.cpr_even_valid && ac.cpr_odd_valid) {
            int64_t age_even = now - ac.cpr_even_ts;
            int64_t age_odd  = now - ac.cpr_odd_ts;
            if (age_even < 10000 && age_odd < 10000) {
                double lat, lon;
                if (cpr_decode_global(ac.cpr_even_lat, ac.cpr_even_lon,
                                      ac.cpr_odd_lat,  ac.cpr_odd_lon,
                                      &lat, &lon)) {
                    ac.lat = lat;
                    ac.lon = lon;
                    ac.lat_valid = 1;
                }
            }
        }

        /* Local decode: zaten bir pozisyon biliyorsak hızlı güncelle */
        if (!ac.lat_valid && ac.lat_valid == 0) {
            /* İlk positif konum henüz yok, local decode yapamayız */
        } else if (ac.lat_valid) {
            double lat, lon;
            if (cpr_decode_local(msg->cpr_lat, msg->cpr_lon,
                                 msg->cpr_odd,
                                 ac.lat, ac.lon,
                                 &lat, &lon)) {
                ac.lat = lat;
                ac.lon = lon;
            }
        }
    }
}

int aircraft_snapshot(Aircraft *out, int max_count)
{
    std::lock_guard<std::mutex> lock(s_mutex);
    int n = 0;
    for (auto &kv : s_table) {
        if (n >= max_count) break;
        out[n++] = kv.second;
    }
    return n;
}

void aircraft_prune(void)
{
    std::lock_guard<std::mutex> lock(s_mutex);
    int64_t now = (int64_t)GetTickCount64();
    int64_t ttl_ms = (int64_t)AIRCRAFT_TTL_S * 1000;

    for (auto it = s_table.begin(); it != s_table.end(); ) {
        if (now - it->second.last_seen_ms > ttl_ms)
            it = s_table.erase(it);
        else
            ++it;
    }
}
