#include "adsb.h"
#include <string.h>
#include <math.h>

/* =================================================================
   ADS-B – Protokol Çözümleme
   Mode-S parse + CRC-24  +  CPR konum çözümü
   ================================================================= */

/* -----------------------------------------------------------------
   CRC-24
   Polinom: x^24 + x^23 + x^10 + x^3 + x + 1  (0xFFF409)
   ----------------------------------------------------------------- */
#define CRC_POLY  0xFFF409u

uint32_t adsb_crc(const uint8_t *msg, int len)
{
    uint32_t crc = 0;
    for (int i = 0; i < len - 3; i++) {
        uint8_t byte = msg[i];
        for (int bit = 7; bit >= 0; bit--) {
            uint32_t msb = (crc >> 23) & 1u;
            uint32_t b   = ((uint32_t)byte >> bit) & 1u;
            crc = (crc << 1) & 0xFFFFFFu;
            if (msb ^ b) crc ^= CRC_POLY;
        }
    }
    uint32_t residual = ((uint32_t)msg[len - 3] << 16) |
                        ((uint32_t)msg[len - 2] <<  8) |
                         (uint32_t)msg[len - 1];
    return crc ^ residual;
}

/* -----------------------------------------------------------------
   Yardımcı: callsign
   ----------------------------------------------------------------- */
static char callsign_char(uint8_t v)
{
    static const char t[] =
        "@ABCDEFGHIJKLMNOPQRSTUVWXYZ[\\]^_ !\"#$%&'()*+,-./0123456789:;<=>?";
    return t[v & 0x3F];
}

static void parse_callsign(const uint8_t *me, char *out)
{
    uint8_t c[8];
    c[0] =  (me[1] >> 2) & 0x3F;
    c[1] = ((me[1] & 0x03) << 4) | ((me[2] >> 4) & 0x0F);
    c[2] = ((me[2] & 0x0F) << 2) | ((me[3] >> 6) & 0x03);
    c[3] =   me[3] & 0x3F;
    c[4] =  (me[4] >> 2) & 0x3F;
    c[5] = ((me[4] & 0x03) << 4) | ((me[5] >> 4) & 0x0F);
    c[6] = ((me[5] & 0x0F) << 2) | ((me[6] >> 6) & 0x03);
    c[7] =   me[6] & 0x3F;
    int n = 0;
    for (int i = 0; i < 8; i++) {
        char ch = callsign_char(c[i]);
        if (ch != ' ' && ch != '@') out[n++] = ch;
    }
    out[n] = '\0';
}

/* -----------------------------------------------------------------
   Yardımcı: Gray → binary dönüşümü (Gillham için)
   ----------------------------------------------------------------- */
static int gray2bin(int g, int bits)
{
    int out = 0, prev = 0;
    for (int i = bits - 1; i >= 0; i--) {
        int d = ((g >> i) & 1) ^ prev;
        out |= (d << i);
        prev = d;
    }
    return out;
}

/* -----------------------------------------------------------------
   Yardımcı: irtifa
   ADS-B havada konum mesajı (TC 9-18): irtifa 12 bit.
     me[1] = irtifa bitleri 11..4
     me[2] bit 7..4 = irtifa bitleri 3..0
     bit 4 (Q): 1 → 25 ft çözünürlük, 0 → Gillham Gray kodu
   ----------------------------------------------------------------- */
static int parse_altitude(const uint8_t *me)
{
    /* 12-bit irtifa kodu: me[1] tam byte + me[2] üst 4 bit */
    int ac = (me[1] << 4) | (me[2] >> 4);

    if ((ac >> 4) & 1) {          /* Q=1: 25 ft çözünürlük */
        /* Q bitini çıkar: üst 7 bit + alt 4 bit */
        int n = ((ac & 0xFE0) >> 1) | (ac & 0x0F);
        int alt = n * 25 - 1000;
        return (alt >= -1300 && alt <= 85000) ? alt : -1;
    }

    /* Q=0: Gillham / Mode-C Gray kodu
       12 bitlik sıralama (MSB→LSB): C1 A1 C2 A2 C4 A4 B1 [Q=0] B2 D2 B4 D4 */
    int C1=(ac>>11)&1, A1=(ac>>10)&1, C2=(ac>>9)&1, A2=(ac>>8)&1;
    int C4=(ac>> 7)&1, A4=(ac>> 6)&1, B1=(ac>> 5)&1;
    /* bit 4 = Q = 0 */
    int B2=(ac>>3)&1, D2=(ac>>2)&1, B4=(ac>>1)&1, D4=(ac>>0)&1;

    int c = gray2bin(C1*4 + C2*2 + C4, 3);
    int a = gray2bin(A1*4 + A2*2 + A4, 3);
    int b = gray2bin(B1*4 + B2*2 + B4, 3);
    int d = gray2bin(D2*2 + D4,         2);

    int alt = c*500 + a*100 + b*20 + d*5 - 1300;
    return (alt >= -1300 && alt <= 85000) ? alt : -1;
}

/* -----------------------------------------------------------------
   Yardımcı: hız ve yön (TC 19)
   ----------------------------------------------------------------- */
static void parse_velocity(const uint8_t *me, int *spd, int *hdg, int *vr)
{
    *spd = *hdg = *vr = -1;

    /* me[0] bits 2-0 = subtype */
    int sub = me[0] & 0x07;

    if (sub == 1 || sub == 2) {
        /* Ground speed (E-W / N-S components)
           me[1]: ICF(1) IFR(1) NAC(3) Dew(1) Vew[9..9](1) Vew[8..8] -- wait,
           Exact layout (ICAO Annex 10 / RTCA DO-260B):
             me[1] bits 7-5 : ICF, IFR, IFR copy  (3 bits)
             me[1] bits 4-2 : NUCr/NACv            (3 bits)
             me[1] bit  1   : Direction EW (0=East, 1=West)
             me[1] bit  0   : Vew bit 9 (MSB)
             me[2] bits 7-0 : Vew bits 8-1
             -- combined Vew = (me[1]&1)<<9 | me[2]<<1 | (me[3]>>7)  NO --
           Simpler standard view (per dump1090 / mode-s.org):
             byte me[1]: [ICF][IFR][NACV x3][DEW][VEW 9..9]
             byte me[2]: [VEW 8..1]
             byte me[3]: [VEW 0][DNS][VNS 9..9][VNS 8..2]
             byte me[4]: [VNS 1..0][VRT sign][VRT 8..1]
             byte me[5]: [VRT 0][0][SVDIFF sign][VDIFF 6..1]
             byte me[6]: [VDIFF 0] ... */
        int dew = (me[1] >> 2) & 1;             /* Direction bit for E-W */
        int vew = ((me[1] & 0x03) << 8) | me[2]; /* 10-bit E-W speed */
        int dns = (me[3] >> 7) & 1;
        int vns = ((me[3] & 0x7F) << 3) | (me[4] >> 5); /* 10-bit N-S */
        if (vew > 0 && vns > 0) {
            vew--; vns--;          /* subtract 1 per spec */
            if (dew) vew = -vew;
            if (dns) vns = -vns;
            *spd = (int)sqrtf((float)(vew*vew + vns*vns));
            float h = atan2f((float)vew, (float)vns) * 57.29578f;
            if (h < 0) h += 360.0f;
            *hdg = (int)h;
        }
    } else if (sub == 3 || sub == 4) {
        /* Airspeed */
        if ((me[1] >> 2) & 1) {                   /* heading status bit */
            int r = ((me[1] & 0x03) << 8) | me[2];
            *hdg = (int)(r * 360.0f / 1024.0f);
        }
        int s = ((me[3] & 0x7F) << 3) | (me[4] >> 5);
        if (s > 0) { *spd = s - 1; if (sub == 4) *spd *= 4; }
    }

    /* Vertical rate: me[4] bits 4-0 + me[5] bits 7-6 */
    int vrs = (me[4] >> 3) & 1;
    int vrr = ((me[4] & 0x07) << 6) | (me[5] >> 2);
    if (vrr > 0) {
        *vr = (vrr - 1) * 64;
        if (vrs) *vr = -(*vr);
    }
}

/* -----------------------------------------------------------------
   adsb_parse
   ----------------------------------------------------------------- */
int adsb_parse(const uint8_t *msg, ParsedMsg *result)
{
    memset(result, 0, sizeof(*result));
    result->altitude_ft   = -1;
    result->speed_kt      = -1;
    result->heading_deg   = -1;
    result->vert_rate_fpm = -1;

    if (adsb_crc(msg, 14) != 0) return 0;   /* 14 = ADS_B_BYTES */

    int df = (msg[0] >> 3) & 0x1F;
    result->df = df;
    if (df != 17) return 0;

    result->valid = 1;
    result->icao  = ((uint32_t)msg[1] << 16) |
                    ((uint32_t)msg[2] <<  8) |
                     (uint32_t)msg[3];

    const uint8_t *me = msg + 4;
    int tc = (me[0] >> 3) & 0x1F;
    result->tc = tc;

    if (tc >= TC_ID_MIN && tc <= TC_ID_MAX) {
        parse_callsign(me, result->callsign);

    } else if ((tc >= TC_AIR_POS_MIN && tc <= TC_AIR_POS_MAX) ||
               (tc >= TC_AIR_POS2_MIN && tc <= TC_AIR_POS2_MAX)) {
        result->altitude_ft = parse_altitude(me);
        result->cpr_valid   = 1;
        result->cpr_odd     = (me[2] >> 2) & 1;
        result->cpr_lat = ((uint32_t)(me[2] & 0x03) << 15) |
                          ((uint32_t) me[3]          <<  7) |
                          ((uint32_t) me[4]          >>  1);
        result->cpr_lon = ((uint32_t)(me[4] & 0x01) << 16) |
                          ((uint32_t) me[5]          <<  8) |
                           (uint32_t) me[6];

    } else if (tc == TC_VELOCITY) {
        parse_velocity(me, &result->speed_kt,
                           &result->heading_deg,
                           &result->vert_rate_fpm);

    } else if (tc >= TC_SURFACE_MIN && tc <= TC_SURFACE_MAX) {
        result->cpr_valid = 1;
        result->cpr_odd   = (me[2] >> 2) & 1;
        result->cpr_lat   = ((uint32_t)(me[2] & 0x03) << 15) |
                            ((uint32_t) me[3]          <<  7) |
                            ((uint32_t) me[4]          >>  1);
        result->cpr_lon   = ((uint32_t)(me[4] & 0x01) << 16) |
                            ((uint32_t) me[5]          <<  8) |
                             (uint32_t) me[6];
    }

    return 1;
}

/* =================================================================
   CPR Konum Çözümü
   ================================================================= */

#define CPR_DENOM  131072.0
#define NZ         15

static int cpr_nl(double lat)
{
    if (lat < 0) lat = -lat;
    if (lat < 10.51767) return 59;
    if (lat < 14.82818) return 58;
    if (lat < 18.18627) return 57;
    if (lat < 21.02939) return 56;
    if (lat < 23.54580) return 55;
    if (lat < 25.82953) return 54;
    if (lat < 27.93898) return 53;
    if (lat < 29.91135) return 52;
    if (lat < 31.77261) return 51;
    if (lat < 33.53993) return 50;
    if (lat < 35.22899) return 49;
    if (lat < 36.85025) return 48;
    if (lat < 38.41241) return 47;
    if (lat < 39.92315) return 46;
    if (lat < 41.38651) return 45;
    if (lat < 42.80450) return 44;
    if (lat < 44.19415) return 43;
    if (lat < 45.54626) return 42;
    if (lat < 46.86723) return 41;
    if (lat < 48.16030) return 40;
    if (lat < 49.42818) return 39;
    if (lat < 50.67527) return 38;
    if (lat < 51.90662) return 37;
    if (lat < 53.12144) return 36;
    if (lat < 54.31957) return 35;
    if (lat < 55.50178) return 34;
    if (lat < 56.68516) return 33;
    if (lat < 57.86124) return 32;
    if (lat < 59.03776) return 31;
    if (lat < 60.21177) return 30;
    if (lat < 61.38090) return 29;
    if (lat < 62.54767) return 28;
    if (lat < 63.71090) return 27;
    if (lat < 64.87169) return 26;
    if (lat < 66.03177) return 25;
    if (lat < 67.18978) return 24;
    if (lat < 68.35007) return 23;
    if (lat < 69.51081) return 22;
    if (lat < 70.67188) return 21;
    if (lat < 71.83455) return 20;
    if (lat < 72.99619) return 19;
    if (lat < 74.16428) return 18;
    if (lat < 75.33765) return 17;
    if (lat < 76.52024) return 16;
    if (lat < 77.72023) return 15;
    if (lat < 78.93553) return 14;
    if (lat < 80.18382) return 13;
    if (lat < 81.46232) return 12;
    if (lat < 82.77614) return 11;
    if (lat < 84.13685) return 10;
    if (lat < 85.54597) return  9;
    if (lat < 87.00000) return  8;
    if (lat < 88.00000) return  7;
    if (lat < 89.00000) return  6;
    if (lat < 89.99999) return  5;
    return 1;
}

static double fmod_pos(double a, double b)
{
    double r = fmod(a, b);
    return (r < 0) ? r + b : r;
}

int cpr_decode_global(unsigned cpr_lat_even, unsigned cpr_lon_even,
                      unsigned cpr_lat_odd,  unsigned cpr_lon_odd,
                      double *lat_out, double *lon_out)
{
    double lat_e = cpr_lat_even / CPR_DENOM;
    double lat_o = cpr_lat_odd  / CPR_DENOM;
    double lon_e = cpr_lon_even / CPR_DENOM;
    double lon_o = cpr_lon_odd  / CPR_DENOM;

    double dlat_e = 360.0 / (4.0 * NZ);
    double dlat_o = 360.0 / (4.0 * NZ - 1);

    int j = (int)floor(59.0 * lat_e - 60.0 * lat_o + 0.5);

    double lat_even = dlat_e * (fmod_pos((double)j, 60.0) + lat_e);
    double lat_odd  = dlat_o * (fmod_pos((double)j, 59.0) + lat_o);

    if (lat_even >= 270.0) lat_even -= 360.0;
    if (lat_odd  >= 270.0) lat_odd  -= 360.0;

    int nl_e = cpr_nl(lat_even);
    int nl_o = cpr_nl(lat_odd);
    if (nl_e != nl_o) return 0;

    double lat = lat_even;
    int    nl  = nl_e;

    double dlon_e = (nl > 1) ? 360.0 / nl       : 360.0;
    double dlon_o = (nl > 1) ? 360.0 / (nl - 1) : 360.0;
    (void)dlon_o;

    int m = (int)floor(lon_e * (nl - 1) - lon_o * nl + 0.5);
    double lon = dlon_e * (fmod_pos((double)m, (double)(nl > 0 ? nl : 1)) + lon_e);

    if (lon >= 180.0) lon -= 360.0;

    if (lat < -90.0  || lat > 90.0)  return 0;
    if (lon < -180.0 || lon > 180.0) return 0;

    *lat_out = lat;
    *lon_out = lon;
    return 1;
}

int cpr_decode_local(unsigned cpr_lat, unsigned cpr_lon,
                     int odd,
                     double ref_lat, double ref_lon,
                     double *lat_out, double *lon_out)
{
    double dlat    = odd ? 360.0 / (4.0 * NZ - 1) : 360.0 / (4.0 * NZ);
    double lat_cpr = cpr_lat / CPR_DENOM;
    double lon_cpr = cpr_lon / CPR_DENOM;

    int j = (int)floor(ref_lat / dlat) +
            (int)floor(0.5 + fmod_pos(ref_lat, dlat) / dlat - lat_cpr);
    double lat = dlat * (j + lat_cpr);
    if (lat < -90.0 || lat > 90.0) return 0;

    int    nl   = cpr_nl(lat);
    int    ni   = (odd && nl > 1) ? nl - 1 : nl;
    double dlon = (ni > 0) ? 360.0 / ni : 360.0;

    int m = (int)floor(ref_lon / dlon) +
            (int)floor(0.5 + fmod_pos(ref_lon, dlon) / dlon - lon_cpr);
    double lon = dlon * (m + lon_cpr);

    if (lon >=  180.0) lon -= 360.0;
    if (lon < -180.0)  lon += 360.0;

    /* ~200 km makul uzaklık kontrolü */
    if (lat - ref_lat < -2.0 || lat - ref_lat > 2.0) return 0;
    if (lon - ref_lon < -4.0 || lon - ref_lon > 4.0) return 0;

    *lat_out = lat;
    *lon_out = lon;
    return 1;
}
