#pragma once
#include <stdint.h>

/* =================================================================
   ADS-B – Protokol Çözümleme
   Mode-S parse + CRC-24 (Katman 5)
   CPR konum çözümü (Katman 6)
   ================================================================= */

/* -----------------------------------------------------------------
   Mode-S / ADS-B Type Code aralıkları
   ----------------------------------------------------------------- */
#define TC_ID_MIN        1
#define TC_ID_MAX        4    /* callsign       */
#define TC_SURFACE_MIN   5
#define TC_SURFACE_MAX   8    /* yüzey konumu   */
#define TC_AIR_POS_MIN   9
#define TC_AIR_POS_MAX  18    /* hava konumu    */
#define TC_VELOCITY     19    /* hız / yön      */
#define TC_AIR_POS2_MIN 20
#define TC_AIR_POS2_MAX 22    /* GNSS konumu    */

typedef struct {
    uint32_t icao;
    int      df;
    int      tc;

    char     callsign[9];
    int      altitude_ft;      /* -1: bilinmiyor */
    int      speed_kt;         /* -1: bilinmiyor */
    int      heading_deg;      /* -1: bilinmiyor */
    int      vert_rate_fpm;    /* -1: bilinmiyor */

    int      cpr_valid;
    int      cpr_odd;          /* 0=çift, 1=tek  */
    uint32_t cpr_lat;          /* 17-bit raw     */
    uint32_t cpr_lon;          /* 17-bit raw     */

    int      valid;            /* CRC OK + DF==17 */
} ParsedMsg;

/* CRC-24 hesaplaması; son 3 byte ile XOR → 0 ise temiz. */
uint32_t adsb_crc(const uint8_t *msg, int len);

/* 14 byte ham mesajı çözümler.
   Dönen değer: 1 başarı (CRC OK + DF==17), 0 reddedildi. */
int adsb_parse(const uint8_t *msg, ParsedMsg *result);

/* -----------------------------------------------------------------
   CPR Konum Çözümü
   ----------------------------------------------------------------- */

/* Global decode (çift + tek mesaj çifti).
   Dönen değer: 1 başarı, 0 zone uyuşmazlığı.             */
int cpr_decode_global(unsigned cpr_lat_even, unsigned cpr_lon_even,
                      unsigned cpr_lat_odd,  unsigned cpr_lon_odd,
                      double *lat_out, double *lon_out);

/* Local decode (tek mesaj + yakın referans koordinat).
   Dönen değer: 1 başarı, 0 makul aralık dışı.            */
int cpr_decode_local(unsigned cpr_lat, unsigned cpr_lon,
                     int odd,
                     double ref_lat, double ref_lon,
                     double *lat_out, double *lon_out);
