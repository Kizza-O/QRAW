/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 David Clift-Reaves
 *
 * anscombe_dng_lut.h — Single-header Generalized Anscombe companding &
 * DNG 1.4 Tag 50712 (LinearizationTable) LUT generator for QRAW / Lossy DNG.
 *
 * Why Generalized Anscombe?
 * -------------------------
 * As documented in tools/qraw_noise_profile.py, pure log curves (e.g. GP-Log2
 * with k=599) have a huge derivative near black (~98 LUT units per sensor code),
 * amplifying shadow read noise by 34x-54x before the transform.
 *
 * Real CMOS sensor noise follows a Poisson-Gaussian Photon Transfer Curve (PTC):
 *
 *     Var(y) = gain_alpha * max(y - black_level, 0) + read_sigma^2
 *
 * The Generalized Anscombe Transform (GAT):
 *
 *     f(y) = (2 / gain_alpha) * sqrt(gain_alpha * x + 3/8 * gain_alpha^2 + read_sigma^2)
 *
 * has derivative f'(y) = 1 / sqrt(Var(y)), mapping sensor codes into a domain
 * where total noise standard deviation is flat (~1.0 sigma) at every stop from
 * black to white. In 8-bit Lossy DCT DNG (or 4:2:0 Bayer DNG), storing the
 * exact 256-entry inverse LUT in standard DNG 1.4 Tag 50712 (LinearizationTable)
 * lets DaVinci Resolve, ACR, and LibRaw decode the file natively with zero
 * plugins and ~2x lower shadow RMSE than linear 8-bit DCT.
 *
 * Usage:
 *   #include "anscombe_dng_lut.h"
 *   qraw_anscombe_params_t p = qraw_anscombe_params_for_gain(
 *       &QRAW_SENSOR_IMX585_LCG_12BIT, 4.0f); // ISO 400
 *   uint8_t  fwd_u8[4096];
 *   uint16_t tag50712[256];
 *   qraw_anscombe_build_fwd_u8(&p, fwd_u8, 4096);
 *   qraw_anscombe_build_dng_tag50712(&p, tag50712, 256);
 */
#ifndef QRAW_ANSCOMBE_DNG_LUT_H
#define QRAW_ANSCOMBE_DNG_LUT_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const char *name;
    uint32_t    sample_bits;
    uint32_t    black_level;
    uint32_t    white_level;
    float       alpha_per_unit_gain;   /* ADU / e- at analogue_gain = 1.0 */
    float       read_sigma_slope;      /* d(read_sigma)/d(analogue_gain)  */
    float       read_sigma_intercept;  /* ADC floor read noise in ADU     */
} qraw_anscombe_sensor_t;

typedef struct {
    uint32_t black_level;   /* Sensor black level in ADU (e.g. 256 for 12-bit) */
    uint32_t white_level;   /* Sensor white level in ADU (e.g. 4095 for 12-bit) */
    float    gain_alpha;    /* Shot-noise gain in ADU / electron (> 0) */
    float    read_sigma;    /* Electronic read noise std in ADU (> 0) */
} qraw_anscombe_params_t;

/* Empirically measured on Raspberry Pi 5 + Sony IMX477 (HQ Camera), 12-bit. */
static const qraw_anscombe_sensor_t QRAW_SENSOR_IMX477_BIN2_12BIT = {
    "Sony IMX477 2x2-binned 12-bit (Pi 5 measured)",
    12u, 256u, 4095u,
    0.0947f, 0.2600f, 0.8200f
};

static const qraw_anscombe_sensor_t QRAW_SENSOR_IMX477_FULL_12BIT = {
    "Sony IMX477 Full 12.3MP 12-bit (Pi 5 measured)",
    12u, 256u, 4095u,
    0.4180f, 0.7000f, 0.8500f
};

/* Reference 12-bit PTC presets for Sony IMX585 (LCG base / HCG dual-gain).
 * Values are in 12-bit ADU (black=240..256, white=4095); override black_level
 * to match your sensor driver's configured OB clamp. */
static const qraw_anscombe_sensor_t QRAW_SENSOR_IMX585_LCG_12BIT = {
    "Sony IMX585 12-bit LCG (reference)",
    12u, 240u, 4095u,
    0.1050f, 0.3200f, 0.9000f
};

static const qraw_anscombe_sensor_t QRAW_SENSOR_IMX585_HCG_12BIT = {
    "Sony IMX585 12-bit HCG (reference)",
    12u, 240u, 4095u,
    0.3400f, 0.3500f, 0.7500f
};

static inline qraw_anscombe_params_t qraw_anscombe_params_for_gain(
    const qraw_anscombe_sensor_t *sensor, float analogue_gain)
{
    qraw_anscombe_params_t p;
    float g = (analogue_gain > 0.01f) ? analogue_gain : 1.0f;
    p.black_level = sensor->black_level;
    p.white_level = sensor->white_level;
    p.gain_alpha  = sensor->alpha_per_unit_gain * g;
    p.read_sigma  = sensor->read_sigma_slope * g + sensor->read_sigma_intercept;
    if (p.gain_alpha < 1e-4f) p.gain_alpha = 1e-4f;
    if (p.read_sigma < 0.25f) p.read_sigma = 0.25f;
    return p;
}

/* Forward continuous Generalized Anscombe value for signal x = max(y - black, 0). */
static inline double qraw_anscombe_fwd_continuous(double x, double alpha, double read_sigma)
{
    if (x < 0.0) x = 0.0;
    const double c = 0.375 * alpha * alpha + read_sigma * read_sigma;
    return (2.0 / alpha) * sqrt(alpha * x + c);
}

/* Analytical inverse of qraw_anscombe_fwd_continuous (unbiased to first order). */
static inline double qraw_anscombe_inv_continuous(double z, double alpha, double read_sigma)
{
    const double c = 0.375 * alpha * alpha + read_sigma * read_sigma;
    const double t = 0.5 * alpha * z;
    double x = (t * t - c) / alpha;
    return (x > 0.0) ? x : 0.0;
}

/* Total noise-sigma span from black_level to white_level (number of distinct
 * 1-sigma steps supported by the sensor at this ISO). */
static inline double qraw_anscombe_sigma_span(const qraw_anscombe_params_t *p)
{
    const double alpha = (double)p->gain_alpha;
    const double rsig  = (double)p->read_sigma;
    const double x_max = (p->white_level > p->black_level)
                             ? (double)(p->white_level - p->black_level)
                             : 1.0;
    return qraw_anscombe_fwd_continuous(x_max, alpha, rsig)
         - qraw_anscombe_fwd_continuous(0.0,   alpha, rsig);
}

/* Build a forward companding LUT mapping linear sensor ADU [0 .. lut_len-1]
 * into 8-bit codes [0 .. 255] with uniform variance across all stops. */
static inline int qraw_anscombe_build_fwd_u8(const qraw_anscombe_params_t *p,
                                             uint8_t *fwd_lut, size_t lut_len)
{
    if (!p || !fwd_lut || lut_len == 0 || p->white_level <= p->black_level ||
        p->gain_alpha <= 0.0f || p->read_sigma <= 0.0f) {
        return -1;
    }
    const double alpha = (double)p->gain_alpha;
    const double rsig  = (double)p->read_sigma;
    const double x_max = (double)(p->white_level - p->black_level);
    const double z_min = qraw_anscombe_fwd_continuous(0.0,   alpha, rsig);
    const double z_max = qraw_anscombe_fwd_continuous(x_max, alpha, rsig);
    const double inv_span = 255.0 / (z_max - z_min);

    for (size_t i = 0; i < lut_len; ++i) {
        if (i <= p->black_level) {
            fwd_lut[i] = 0u;
        } else if (i >= p->white_level) {
            fwd_lut[i] = 255u;
        } else {
            double z = qraw_anscombe_fwd_continuous((double)(i - p->black_level), alpha, rsig);
            double u = (z - z_min) * inv_span;
            long q = lrint(u);
            if (q < 0) q = 0;
            if (q > 255) q = 255;
            fwd_lut[i] = (uint8_t)q;
        }
    }
    return 0;
}

/* Build the exact inverse LUT for DNG 1.4 Tag 50712 (LinearizationTable).
 * For 8-bit Lossy DCT DNG, pass table_len = 256. Each entry maps an 8-bit
 * decoded code [0 .. table_len-1] back to linear sensor ADU [black .. white]. */
static inline int qraw_anscombe_build_dng_tag50712(const qraw_anscombe_params_t *p,
                                                   uint16_t *inv_lut, size_t table_len)
{
    if (!p || !inv_lut || table_len < 2 || p->white_level <= p->black_level ||
        p->gain_alpha <= 0.0f || p->read_sigma <= 0.0f) {
        return -1;
    }
    const double alpha = (double)p->gain_alpha;
    const double rsig  = (double)p->read_sigma;
    const double x_max = (double)(p->white_level - p->black_level);
    const double z_min = qraw_anscombe_fwd_continuous(0.0,   alpha, rsig);
    const double z_max = qraw_anscombe_fwd_continuous(x_max, alpha, rsig);
    const double step  = (z_max - z_min) / (double)(table_len - 1);

    for (size_t q = 0; q < table_len; ++q) {
        if (q == 0) {
            inv_lut[q] = (uint16_t)p->black_level;
        } else if (q == table_len - 1) {
            inv_lut[q] = (uint16_t)p->white_level;
        } else {
            double z = z_min + (double)q * step;
            double x = qraw_anscombe_inv_continuous(z, alpha, rsig);
            long adu = (long)p->black_level + lrint(x);
            if (adu < (long)p->black_level) adu = (long)p->black_level;
            if (adu > (long)p->white_level) adu = (long)p->white_level;
            inv_lut[q] = (uint16_t)adu;
        }
    }
    return 0;
}

/* Build an arbitrary-bit-depth forward companding LUT (e.g. out_max = 4095 for
 * 12-bit wavelet/QRAW encoders as a noise-flat alternative to GP-Log2). */
static inline int qraw_anscombe_build_fwd_u16(const qraw_anscombe_params_t *p,
                                              uint16_t *fwd_lut, size_t lut_len,
                                              uint16_t out_max)
{
    if (!p || !fwd_lut || lut_len == 0 || out_max == 0 ||
        p->white_level <= p->black_level || p->gain_alpha <= 0.0f || p->read_sigma <= 0.0f) {
        return -1;
    }
    const double alpha = (double)p->gain_alpha;
    const double rsig  = (double)p->read_sigma;
    const double x_max = (double)(p->white_level - p->black_level);
    const double z_min = qraw_anscombe_fwd_continuous(0.0,   alpha, rsig);
    const double z_max = qraw_anscombe_fwd_continuous(x_max, alpha, rsig);
    const double inv_span = (double)out_max / (z_max - z_min);

    for (size_t i = 0; i < lut_len; ++i) {
        if (i <= p->black_level) {
            fwd_lut[i] = 0u;
        } else if (i >= p->white_level) {
            fwd_lut[i] = out_max;
        } else {
            double z = qraw_anscombe_fwd_continuous((double)(i - p->black_level), alpha, rsig);
            long q = lrint((z - z_min) * inv_span);
            if (q < 0) q = 0;
            if (q > (long)out_max) q = (long)out_max;
            fwd_lut[i] = (uint16_t)q;
        }
    }
    return 0;
}

#ifdef __cplusplus
}
#endif
#endif /* QRAW_ANSCOMBE_DNG_LUT_H */
