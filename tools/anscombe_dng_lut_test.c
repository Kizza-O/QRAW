/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 David Clift-Reaves
 *
 * Standalone self-test for tools/anscombe_dng_lut.h.
 * Build & run:
 *   cc -O2 -Wall -Wextra tools/anscombe_dng_lut_test.c -lm -o /tmp/anscombe_dng_lut_test
 *   /tmp/anscombe_dng_lut_test
 */
#include "anscombe_dng_lut.h"

#include <stdio.h>
#include <stdlib.h>

static int verify_sensor(const qraw_anscombe_sensor_t *sensor, float gain)
{
    qraw_anscombe_params_t p = qraw_anscombe_params_for_gain(sensor, gain);
    uint8_t  fwd_u8[4096];
    uint16_t tag50712[256];
    uint16_t fwd_u12[4096];

    if (qraw_anscombe_build_fwd_u8(&p, fwd_u8, 4096) != 0) return 1;
    if (qraw_anscombe_build_dng_tag50712(&p, tag50712, 256) != 0) return 2;
    if (qraw_anscombe_build_fwd_u16(&p, fwd_u12, 4096, 4095) != 0) return 3;

    /* 1. Check exact endpoints and non-decreasing monotonicity. */
    if (fwd_u8[p.black_level] != 0 || fwd_u8[p.white_level] != 255) return 4;
    if (tag50712[0] != p.black_level || tag50712[255] != p.white_level) return 5;
    for (size_t i = 1; i < 4096; ++i) {
        if (fwd_u8[i] < fwd_u8[i - 1]) return 6;
        if (fwd_u12[i] < fwd_u12[i - 1]) return 7;
    }
    for (size_t q = 1; q < 256; ++q) {
        if (tag50712[q] < tag50712[q - 1]) return 8;
    }

    /* 2. Check normalized round-trip error in units of local sensor noise sigma(y). */
    double max_err_sigma = 0.0;
    double sum_sq_sigma  = 0.0;
    size_t count = 0;
    for (uint32_t y = p.black_level; y <= p.white_level; ++y) {
        uint8_t  code = fwd_u8[y];
        uint16_t rec  = tag50712[code];
        double   sig  = sqrt((double)p.gain_alpha * (double)(y - p.black_level) +
                             (double)p.read_sigma * (double)p.read_sigma);
        double   err_sig = fabs((double)rec - (double)y) / sig;
        if (err_sig > max_err_sigma) max_err_sigma = err_sig;
        sum_sq_sigma += err_sig * err_sig;
        count++;
    }
    double rms_err_sigma = sqrt(sum_sq_sigma / (double)count);
    double sigma_span = qraw_anscombe_sigma_span(&p);
    double step_per_code = sigma_span / 255.0;

    printf("%-46s | gain=%4.1fx | alpha=%.4f rsig=%.2f | span=%5.1f sigma | 8b step=%.2f sigma | RT rms=%.2f sigma (max=%.2f)\n",
           sensor->name, gain, p.gain_alpha, p.read_sigma,
           sigma_span, step_per_code, rms_err_sigma, max_err_sigma);

    /* Theoretical uniform quantizer max error is ~0.5 * step_per_code (+ rounding). */
    if (max_err_sigma > 0.75 * step_per_code + 0.5) return 9;
    return 0;
}

int main(void)
{
    const qraw_anscombe_sensor_t *sensors[] = {
        &QRAW_SENSOR_IMX477_BIN2_12BIT,
        &QRAW_SENSOR_IMX477_FULL_12BIT,
        &QRAW_SENSOR_IMX585_LCG_12BIT,
        &QRAW_SENSOR_IMX585_HCG_12BIT,
    };
    const float gains[] = {1.0f, 4.0f, 8.0f, 16.0f};

    for (size_t s = 0; s < sizeof(sensors) / sizeof(sensors[0]); ++s) {
        for (size_t g = 0; g < sizeof(gains) / sizeof(gains[0]); ++g) {
            int rc = verify_sensor(sensors[s], gains[g]);
            if (rc != 0) {
                fprintf(stderr, "FAIL: %s gain=%.1f rc=%d\n", sensors[s]->name, gains[g], rc);
                return rc;
            }
        }
    }
    printf("PASS: all 16 sensor/gain Anscombe + DNG Tag 50712 LUT checks passed.\n");
    return 0;
}
