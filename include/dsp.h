#pragma once
#include <stdint.h>

/* =================================================================
   DSP – Ham Sinyal İşleme
   Magnitude LUT  (Katman 2)
   Preamble tespiti (Katman 3)
   PPM demodülasyon (Katman 4)
   ================================================================= */

/* -----------------------------------------------------------------
   Magnitude LUT
   256×256 arama tablosu: mag_lut[i][q] = round(sqrt((i-127.4)²+(q-127.4)²))
   Program başlarken bir kez çağrılmalıdır.
   ----------------------------------------------------------------- */
void mag_lut_init(void);

extern uint8_t mag_lut[256][256];

static inline uint8_t magnitude(uint8_t i, uint8_t q)
{
    return mag_lut[i][q];
}

/* Ham IQ bloğunu magnitude dizisine çevirir.
   n_samples = SDR_BLOCK_LEN / 2                                    */
void block_to_mag(const uint8_t *iq, uint8_t *mag, int n_samples);

/* -----------------------------------------------------------------
   Preamble Tespiti
   ADS-B preamble = 16 sample @ 2 MSPS
   HI sample'lar: 0, 2, 7, 9
   ----------------------------------------------------------------- */
#define PREAMBLE_LEN  16   /* sample cinsinden */
#define MSG_SAMPLES  240   /* preamble(16) + 112 bit × 2 sample */

/* HI konumlar toplamı – LO konumlar toplamı. */
int preamble_score(const uint8_t *mag);

/* Tampon içinde tüm preamble adaylarını bulur.
   ratio: HI ortalama / LO ortalama için gereken alt sınır.
     2.0 → HI pulse'lar LO'nun 2 katı olmak zorunda.
   abs_floor: bu mutlak değerin (0-255) altındaki HI adayları atılır.
   Dönen değer: bulunan hit sayısı.                                 */
int preamble_scan(const uint8_t *mag, int mag_len,
                  int *hits, int max_hits, float ratio, int abs_floor);

/* -----------------------------------------------------------------
   PPM Demodülasyon
   ADS-B Extended Squitter: 112 bit
   Her bit = 2 sample; ilk > ikinci → 1, ilk < ikinci → 0
   ----------------------------------------------------------------- */
#define ADS_B_BITS   112
#define ADS_B_BYTES   14

/* mag: preamble başından itibaren. bits_out: 14 byte bit-packed MSB first.
   Dönen değer: 1 başarı, 0 kalite düşük.                          */
int demodulate_frame(const uint8_t *mag, uint8_t *bits_out);
