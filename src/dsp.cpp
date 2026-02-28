#include "dsp.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

/* =================================================================
   DSP – Ham Sinyal İşleme
   Magnitude LUT + Preamble tespiti + PPM demodülasyon
   ================================================================= */

/* -----------------------------------------------------------------
   Magnitude LUT
   ----------------------------------------------------------------- */
uint8_t mag_lut[256][256];

void mag_lut_init(void)
{
    for (int i = 0; i < 256; i++) {
        for (int q = 0; q < 256; q++) {
            float fi  = (float)i - 127.4f;
            float fq  = (float)q - 127.4f;
            float mag = sqrtf(fi * fi + fq * fq);
            if (mag > 255.0f) mag = 255.0f;
            mag_lut[i][q] = (uint8_t)(mag + 0.5f);
        }
    }
}

void block_to_mag(const uint8_t *iq, uint8_t *mag, int n_samples)
{
    for (int k = 0; k < n_samples; k++)
        mag[k] = mag_lut[iq[2 * k]][iq[2 * k + 1]];
}

/* -----------------------------------------------------------------
   Preamble Tespiti
   HI indeksleri: 0, 2, 7, 9
   LO indeksleri: 1, 3, 4, 5, 6, 8
   ----------------------------------------------------------------- */
int preamble_score(const uint8_t *mag)
{
    int high = (int)mag[0] + (int)mag[2] + (int)mag[7] + (int)mag[9];
    int low  = (int)mag[1] + (int)mag[3] + (int)mag[4] +
               (int)mag[5] + (int)mag[6] + (int)mag[8];
    return high - low;
}

int preamble_scan(const uint8_t *mag, int mag_len,
                  int *hits, int max_hits, float ratio, int abs_floor)
{
    int count = 0;
    int limit = mag_len - MSG_SAMPLES;

    for (int i = 0; i < limit && count < max_hits; i++) {
        /* HI konumlar: 0, 2, 7, 9  (ADS-B preamble pulse'ları) */
        int hi = (int)mag[i+0] + (int)mag[i+2] +
                 (int)mag[i+7] + (int)mag[i+9];

        /* Mutlak zemin: sinyal yok ise saf DC gürültüyü atla */
        if (hi < abs_floor * 4) continue;

        /* LO konumlar: 1,3,4,5,6,8  (pulse arası boşluklar) */
        int lo = (int)mag[i+1] + (int)mag[i+3] + (int)mag[i+4] +
                 (int)mag[i+5] + (int)mag[i+6] + (int)mag[i+8];

        /* Normalize kontrol: hi_avg > ratio × lo_avg
           Açılımı:  hi/4  >  ratio × lo/6
           Tamsayı:  hi*6  >  ratio × lo*4               */
        if ((float)hi * 6.0f < ratio * (float)lo * 4.0f) continue;

        hits[count++] = i;
    }
    return count;
}

/* -----------------------------------------------------------------
   PPM Demodülasyon
   ----------------------------------------------------------------- */
int demodulate_frame(const uint8_t *mag, uint8_t *bits_out)
{
    const uint8_t *data = mag + PREAMBLE_LEN;
    int ambiguous = 0;

    memset(bits_out, 0, ADS_B_BYTES);

    for (int bit = 0; bit < ADS_B_BITS; bit++) {
        uint8_t s0 = data[bit * 2];
        uint8_t s1 = data[bit * 2 + 1];

        if (s0 > s1) {
            bits_out[bit / 8] |= (1u << (7 - (bit % 8)));
        } else if (s0 == s1) {
            ambiguous++;
        }
    }

    return (ambiguous <= 10) ? 1 : 0;
}
