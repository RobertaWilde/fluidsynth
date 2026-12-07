/* FluidSynth - A Software Synthesizer
 *
 * Copyright (C) 2026  Peter Hanappe and others.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public License
 * as published by the Free Software Foundation; either version 2.1
 * of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, see
 * <https://www.gnu.org/licenses/>.
 */

#ifndef _FLUID_NORM_H
#define _FLUID_NORM_H

#include "fluidsynth_priv.h"

struct _fluid_defsfont_t;

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Per-SoundFont loudness normalization.
 *
 * Every built-in SoundFont owns a preset/peak/gain/state table with one row
 * per preset.  The table is built while the SoundFont is loaded.  For each
 * preset, the largest sample peak across all referenced zones is measured in
 * the same integer domain used by the DSP (16 bit samples shifted left by 8,
 * 24 bit samples reconstructed from the smpl/sm24 chunks), then combined with
 * the preset's own attenuation gain.
 *
 * When a channel changes preset, its normalization gain is ramped from the
 * current value to the new row's gain.  The synth-only enabled path keeps
 * existing FluidSynth output unchanged unless explicitly requested.
 */

#define FLUID_NORM_DEFAULT_ENABLED          0
#define FLUID_NORM_DEFAULT_TARGET_DB        (-1.0f)
#define FLUID_NORM_DEFAULT_MAX_BOOST_DB     24.0f
#define FLUID_NORM_DEFAULT_TRANSITION_MS    30.0f
#define FLUID_NORM_MIN_TRANSITION_MS        0.0f
#define FLUID_NORM_MAX_TRANSITION_MS        500.0f

/* Full scale of the internal 24 bit sample domain used by the DSP. */
#define FLUID_NORM_FULL_SCALE               8388608.0f

/* Reconstructed 24 bit peaks can be 1.0 for -2^23, while 16 bit data is just
 * below unity.  Keep a small tolerance before treating a peak as invalid. */
#define FLUID_NORM_PEAK_VALID_MAX           1.0001f

/* Absolute floor for the derived normalization multiplier (-80 dB). */
#define FLUID_NORM_MIN_GAIN                  0.0001f

typedef enum
{
    FLUID_NORM_STATE_PENDING = 0,       /**< Sample data not available yet */
    FLUID_NORM_STATE_OK,                /**< Peak valid and gain computed */
    FLUID_NORM_STATE_SILENT,            /**< Preset has no audible samples */
    FLUID_NORM_STATE_PEAK_OUT_OF_RANGE, /**< Peak non-finite or above full scale */
    FLUID_NORM_STATE_GAIN_CLAMPED       /**< Gain hit the boost/floor limit */
} fluid_norm_state_t;

/**
 * One row of the preset/peak/gain/state table.
 */
typedef struct _fluid_norm_entry_t
{
    void *preset;                  /**< Back-pointer to fluid_defpreset_t */
    int bank;
    int prog;
    const char *name;              /**< Points into the defpreset */

    float peak;                    /**< Peak normalized to [0, 1] full scale */
    int32_t peak_raw;              /**< Largest reconstructed integer magnitude */
    unsigned int frames_scanned;   /**< Frames examined (including cached samples) */
    int sample_count;              /**< Distinct samples referenced by preset */

    float preset_attenuation_cB;   /**< Preset global-zone GEN_ATTENUATION */
    float preset_gain;             /**< Linear gain from preset attenuation */

    float target_peak;             /**< Target used to derive gain */
    float gain;                    /**< Final per-preset normalization multiplier */
    fluid_norm_state_t state;
    int clamped;                   /**< Non-zero if gain was clamped */
} fluid_norm_entry_t;

/**
 * Per-SoundFont table with one entry per preset.
 */
typedef struct _fluid_norm_table_t
{
    fluid_norm_entry_t *entries;
    int count;
    int capacity;

    float target_peak;
    float max_gain;
    float min_gain;

    double build_time_ms;          /**< Load-time computation time */
    int complete;                  /**< Non-zero once the table is usable */
} fluid_norm_table_t;

fluid_norm_table_t *fluid_norm_table_new(float target_db, float max_boost_db);
void fluid_norm_table_free(fluid_norm_table_t *table);

/**
 * Build the complete preset/peak/gain/state table for a loaded defsfont.
 */
fluid_norm_table_t *
fluid_norm_table_build_for_defsfont(struct _fluid_defsfont_t *defsfont,
                                    float target_db, float max_boost_db);

/**
 * Recompute gains and states from stored peaks after changing parameters.
 */
void fluid_norm_table_recompute(fluid_norm_table_t *table,
                                float target_db, float max_boost_db);

/**
 * Recompute one row by examining the preset's referenced samples.
 */
int fluid_norm_entry_compute(fluid_norm_entry_t *entry,
                             struct _fluid_defsfont_t *defsfont,
                             float target_db, float max_boost_db);

fluid_norm_entry_t *fluid_norm_table_find_preset(fluid_norm_table_t *table,
                                                 const void *defpreset);
fluid_norm_entry_t *fluid_norm_table_find_bank_prog(fluid_norm_table_t *table,
                                                    int bank, int prog);

/**
 * Resolve the normalization multiplier from measured peak and preset gain.
 */
float fluid_norm_resolve_gain(float peak, float preset_gain, float target_peak,
                              float max_gain, float min_gain,
                              fluid_norm_state_t *state_out);

/**
 * Scan one sample and return its normalized peak.  Results are cached on the
 * sample because many presets commonly reference the same sample.
 */
float fluid_norm_scan_sample_peak(const void *sample, int32_t *raw_peak_out,
                                  unsigned int *frames_out);

/**
 * Linear per-channel gain ramp used for preset switching.  The API thread
 * publishes a new target through an atomic; the synthesis thread owns and
 * advances this object.
 */
typedef struct
{
    float current;
    float target;
    float from;
    float step;
    int blocks_left;
    int blocks_total;
    int active;
} fluid_norm_smoother_t;

void fluid_norm_smoother_init(fluid_norm_smoother_t *smoother, float gain);

void fluid_norm_smoother_set_target(fluid_norm_smoother_t *smoother,
                                    float target, double sample_rate,
                                    float transition_ms);

float fluid_norm_smoother_advance(fluid_norm_smoother_t *smoother, int nblocks);

#ifdef __cplusplus
}
#endif

#endif /* _FLUID_NORM_H */
