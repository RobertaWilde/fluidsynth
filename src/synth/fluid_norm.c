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

#include "fluid_norm.h"
#include "fluid_defsfont.h"
#include "fluid_sys.h"

#include <math.h>

/*
 * Loudness normalization table and preset-switch smoother.
 *
 * The peak scanner mirrors fluid_rvoice_get_sample16/24 so that measurements
 * use the same domain as the rendered signal.
 */

static float
fluid_norm_db_to_linear(float db)
{
    return powf(10.0f, db / 20.0f);
}

static void
fluid_norm_clamp_params(float target_db, float max_boost_db,
                        float *target_peak, float *max_gain, float *min_gain)
{
    float db = target_db;
    float boost = max_boost_db;

    if(!isfinite(db))
    {
        db = FLUID_NORM_DEFAULT_TARGET_DB;
    }
    fluid_clip(db, -24.0f, 0.0f);

    if(!isfinite(boost))
    {
        boost = FLUID_NORM_DEFAULT_MAX_BOOST_DB;
    }
    fluid_clip(boost, 0.0f, 40.0f);

    *target_peak = fluid_norm_db_to_linear(db);
    *max_gain = fluid_norm_db_to_linear(boost);
    *min_gain = FLUID_NORM_MIN_GAIN;
}

fluid_norm_table_t *
fluid_norm_table_new(float target_db, float max_boost_db)
{
    fluid_norm_table_t *table = FLUID_NEW(fluid_norm_table_t);

    if(table == NULL)
    {
        FLUID_LOG(FLUID_ERR, "Out of memory");
        return NULL;
    }

    FLUID_MEMSET(table, 0, sizeof(*table));
    fluid_norm_clamp_params(target_db, max_boost_db,
                            &table->target_peak, &table->max_gain, &table->min_gain);

    table->capacity = 64;
    table->entries = FLUID_MALLOC(sizeof(fluid_norm_entry_t) * (size_t)table->capacity);
    if(table->entries == NULL)
    {
        FLUID_LOG(FLUID_ERR, "Out of memory");
        FLUID_FREE(table);
        return NULL;
    }

    return table;
}

void
fluid_norm_table_free(fluid_norm_table_t *table)
{
    if(table == NULL)
    {
        return;
    }

    FLUID_FREE(table->entries);
    FLUID_FREE(table);
}

fluid_norm_entry_t *
fluid_norm_table_find_preset(fluid_norm_table_t *table, const void *defpreset)
{
    int i;

    if(table == NULL || defpreset == NULL)
    {
        return NULL;
    }

    for(i = 0; i < table->count; i++)
    {
        if(table->entries[i].preset == defpreset)
        {
            return &table->entries[i];
        }
    }

    return NULL;
}

fluid_norm_entry_t *
fluid_norm_table_find_bank_prog(fluid_norm_table_t *table, int bank, int prog)
{
    int i;

    if(table == NULL)
    {
        return NULL;
    }

    for(i = 0; i < table->count; i++)
    {
        if(table->entries[i].bank == bank && table->entries[i].prog == prog)
        {
            return &table->entries[i];
        }
    }

    return NULL;
}

float
fluid_norm_resolve_gain(float peak, float preset_gain, float target_peak,
                        float max_gain, float min_gain,
                        fluid_norm_state_t *state_out)
{
    fluid_norm_state_t state = FLUID_NORM_STATE_OK;
    float raw_gain;
    int peak_out_of_range = FALSE;
    int gain_clamped = FALSE;

    if(state_out != NULL)
    {
        *state_out = FLUID_NORM_STATE_OK;
    }

    /* Corrupt measurements must not be divided by.  Keep the preset audible
     * and report the bad row instead of accidentally silencing it. */
    if(!isfinite(peak) || peak < 0.0f)
    {
        if(state_out != NULL)
        {
            *state_out = FLUID_NORM_STATE_PEAK_OUT_OF_RANGE;
        }
        return 1.0f;
    }

    /* Nothing to normalize and no meaningful peak; avoid division by zero. */
    if(peak == 0.0f)
    {
        if(state_out != NULL)
        {
            *state_out = FLUID_NORM_STATE_SILENT;
        }
        return 1.0f;
    }

    if(peak > FLUID_NORM_PEAK_VALID_MAX)
    {
        peak_out_of_range = TRUE;
        peak = 1.0f;
    }

    if(!isfinite(preset_gain) || preset_gain <= 0.0f || preset_gain > 1.0f)
    {
        preset_gain = 1.0f;
    }

    if(!isfinite(target_peak) || target_peak <= 0.0f)
    {
        target_peak = fluid_norm_db_to_linear(FLUID_NORM_DEFAULT_TARGET_DB);
    }

    raw_gain = target_peak / (peak * preset_gain);
    if(!isfinite(raw_gain) || raw_gain <= 0.0f)
    {
        if(state_out != NULL)
        {
            *state_out = FLUID_NORM_STATE_PEAK_OUT_OF_RANGE;
        }
        return 1.0f;
    }

    if(raw_gain > max_gain)
    {
        raw_gain = max_gain;
        gain_clamped = TRUE;
    }
    else if(raw_gain < min_gain)
    {
        raw_gain = min_gain;
        gain_clamped = TRUE;
    }

    if(peak_out_of_range)
    {
        state = FLUID_NORM_STATE_PEAK_OUT_OF_RANGE;
    }
    else if(gain_clamped)
    {
        state = FLUID_NORM_STATE_GAIN_CLAMPED;
    }

    if(state_out != NULL)
    {
        /* A bad measured peak is the primary diagnosis even if the requested
         * gain also happens to need clamping. */
        *state_out = state;
    }

    return raw_gain;
}

float
fluid_norm_scan_sample_peak(const void *sample_ptr, int32_t *raw_peak_out,
                            unsigned int *frames_out)
{
    const fluid_sample_t *sample = (const fluid_sample_t *)sample_ptr;
    fluid_sample_t *mutable_sample =
        (fluid_sample_t *)(uintptr_t)sample_ptr;
    const short *data;
    const char *data24;
    unsigned int start, end, i, frames = 0;
    uint32_t peak_magnitude = 0;

    if(raw_peak_out != NULL)
    {
        *raw_peak_out = 0;
    }
    if(frames_out != NULL)
    {
        *frames_out = 0;
    }

    if(sample == NULL)
    {
        return 0.0f;
    }

    data = sample->data;
    data24 = sample->data24;
    start = sample->start;
    end = sample->end;

    if(data == NULL || end < start)
    {
        return 0.0f;
    }

    /* Reuse a previous scan if it was made over exactly the same sample view.
     * This is important when many presets reference the same samples. */
    if(sample->peak_cache_valid
       && sample->peak_cache_data == data
       && sample->peak_cache_data24 == data24
       && sample->peak_cache_start == start
       && sample->peak_cache_end == end)
    {
        if(raw_peak_out != NULL)
        {
            *raw_peak_out = sample->peak_cache_raw;
        }
        if(frames_out != NULL)
        {
            *frames_out = sample->peak_cache_frames;
        }
        return sample->peak_cache_value;
    }

    for(i = start;; i++)
    {
        uint32_t msb = (uint32_t)data[i];
        int32_t reconstructed;
        uint32_t magnitude;

        if(data24 != NULL)
        {
            uint8_t lsb = (uint8_t)data24[i];
            reconstructed = (int32_t)((msb << 8) | (uint32_t)lsb);
        }
        else
        {
            reconstructed = (int32_t)(msb << 8);
        }

        magnitude = (reconstructed == INT32_MIN)
                    ? 0x80000000u
                    : (uint32_t)(reconstructed < 0 ? -reconstructed : reconstructed);
        if(magnitude > peak_magnitude)
        {
            peak_magnitude = magnitude;
        }

        frames++;
        if(i == end)
        {
            break;
        }
    }

    if(raw_peak_out != NULL)
    {
        *raw_peak_out = (peak_magnitude > (uint32_t)INT32_MAX)
                        ? INT32_MAX : (int32_t)peak_magnitude;
    }
    if(frames_out != NULL)
    {
        *frames_out = frames;
    }

    mutable_sample->peak_cache_valid = TRUE;
    mutable_sample->peak_cache_data = data;
    mutable_sample->peak_cache_data24 = data24;
    mutable_sample->peak_cache_start = start;
    mutable_sample->peak_cache_end = end;
    mutable_sample->peak_cache_raw = (peak_magnitude > (uint32_t)INT32_MAX)
                                     ? INT32_MAX : (int32_t)peak_magnitude;
    mutable_sample->peak_cache_frames = frames;
    mutable_sample->peak_cache_value =
        (float)peak_magnitude / FLUID_NORM_FULL_SCALE;
    return mutable_sample->peak_cache_value;
}

/* Per-preset set of referenced samples and accumulated peak statistics. */
typedef struct
{
    fluid_sample_t **samples;
    int count;
    int capacity;
    float peak;
    uint32_t peak_raw;
    unsigned int frames_scanned;
    int data_samples;
} fluid_norm_sample_set_t;

static void
fluid_norm_sample_set_init(fluid_norm_sample_set_t *set)
{
    FLUID_MEMSET(set, 0, sizeof(*set));
}

static void
fluid_norm_sample_set_free(fluid_norm_sample_set_t *set)
{
    FLUID_FREE(set->samples);
}

static void
fluid_norm_sample_set_add(fluid_norm_sample_set_t *set, fluid_sample_t *sample)
{
    int i;
    int32_t raw_peak = 0;
    unsigned int scanned = 0;
    float sample_peak;

    if(sample == NULL)
    {
        return;
    }

    for(i = 0; i < set->count; i++)
    {
        if(set->samples[i] == sample)
        {
            return;
        }
    }

    if(set->count >= set->capacity)
    {
        int new_capacity = (set->capacity > 0) ? set->capacity * 2 : 16;
        fluid_sample_t **grown = FLUID_REALLOC(
            set->samples, sizeof(fluid_sample_t *) * (size_t)new_capacity);

        if(grown == NULL)
        {
            FLUID_LOG(FLUID_ERR, "Out of memory while building normalization table");
            return;
        }

        set->samples = grown;
        set->capacity = new_capacity;
    }

    set->samples[set->count++] = sample;

    sample_peak = fluid_norm_scan_sample_peak(sample, &raw_peak, &scanned);
    if(sample->data != NULL)
    {
        set->data_samples++;
    }

    if((uint32_t)raw_peak > set->peak_raw)
    {
        set->peak_raw = (uint32_t)raw_peak;
    }
    if(sample_peak > set->peak)
    {
        set->peak = sample_peak;
    }

    set->frames_scanned += scanned;
}

static void
fluid_norm_collect_zone_samples(fluid_preset_zone_t *preset_zone,
                                fluid_norm_sample_set_t *set)
{
    fluid_list_t *list;
    fluid_inst_t *inst;
    fluid_inst_zone_t *inst_zone;

    if(preset_zone == NULL)
    {
        return;
    }

    for(list = preset_zone->voice_zone; list != NULL; list = fluid_list_next(list))
    {
        fluid_voice_zone_t *voice_zone = (fluid_voice_zone_t *)fluid_list_get(list);

        if(voice_zone != NULL && voice_zone->inst_zone != NULL)
        {
            fluid_norm_sample_set_add(set, voice_zone->inst_zone->sample);
        }
    }

    /* Also cover zones constructed directly by custom loaders/tests, which
     * may not have populated the derived voice-zone list. */
    inst = preset_zone->inst;
    if(inst != NULL)
    {
        inst_zone = fluid_inst_get_global_zone(inst);
        while(inst_zone != NULL)
        {
            fluid_norm_sample_set_add(set, fluid_inst_zone_get_sample(inst_zone));
            inst_zone = fluid_inst_zone_next(inst_zone);
        }

        inst_zone = fluid_inst_get_zone(inst);
        while(inst_zone != NULL)
        {
            fluid_norm_sample_set_add(set, fluid_inst_zone_get_sample(inst_zone));
            inst_zone = fluid_inst_zone_next(inst_zone);
        }
    }
}

int
fluid_norm_entry_compute(fluid_norm_entry_t *entry,
                         fluid_defsfont_t *defsfont,
                         float target_db, float max_boost_db)
{
    fluid_defpreset_t *defpreset;
    fluid_preset_zone_t *zone;
    fluid_preset_zone_t *global_zone;
    fluid_norm_sample_set_t sample_set;
    float target_peak, max_gain, min_gain;
    float preset_attenuation = 0.0f;
    fluid_norm_state_t state;

    if(entry == NULL)
    {
        return FLUID_FAILED;
    }

    fluid_norm_clamp_params(target_db, max_boost_db,
                            &target_peak, &max_gain, &min_gain);
    entry->target_peak = target_peak;

    defpreset = (fluid_defpreset_t *)entry->preset;
    if(defpreset == NULL || defsfont == NULL)
    {
        entry->state = FLUID_NORM_STATE_PENDING;
        entry->gain = 1.0f;
        return FLUID_OK;
    }

    entry->bank = fluid_defpreset_get_banknum(defpreset);
    entry->prog = fluid_defpreset_get_num(defpreset);
    entry->name = fluid_defpreset_get_name(defpreset);

    global_zone = fluid_defpreset_get_global_zone(defpreset);
    if(global_zone != NULL && global_zone->gen[GEN_ATTENUATION].flags)
    {
        preset_attenuation = global_zone->gen[GEN_ATTENUATION].val;
        fluid_clip(preset_attenuation, 0.0f, 1440.0f);
    }

    entry->preset_attenuation_cB = preset_attenuation;
    entry->preset_gain = powf(10.0f, -preset_attenuation / 200.0f);

    fluid_norm_sample_set_init(&sample_set);

    fluid_norm_collect_zone_samples(global_zone, &sample_set);
    zone = fluid_defpreset_get_zone(defpreset);
    while(zone != NULL)
    {
        fluid_norm_collect_zone_samples(zone, &sample_set);
        zone = fluid_preset_zone_next(zone);
    }

    entry->peak = sample_set.peak;
    entry->peak_raw = (sample_set.peak_raw > (uint32_t)INT32_MAX)
                      ? INT32_MAX : (int32_t)sample_set.peak_raw;
    entry->frames_scanned = sample_set.frames_scanned;
    entry->sample_count = sample_set.count;
    entry->clamped = 0;

    if(sample_set.count == 0)
    {
        entry->state = FLUID_NORM_STATE_SILENT;
        entry->gain = 1.0f;
        fluid_norm_sample_set_free(&sample_set);
        return FLUID_OK;
    }

    if(sample_set.data_samples == 0)
    {
        /* Dynamic loading: rows are finalized after the samples are loaded
         * and the preset is first selected. */
        entry->state = FLUID_NORM_STATE_PENDING;
        entry->gain = 1.0f;
        fluid_norm_sample_set_free(&sample_set);
        return FLUID_OK;
    }

    entry->gain = fluid_norm_resolve_gain(entry->peak, entry->preset_gain,
                                          target_peak, max_gain, min_gain, &state);
    entry->state = state;
    entry->clamped = (state == FLUID_NORM_STATE_GAIN_CLAMPED);

    fluid_norm_sample_set_free(&sample_set);
    return FLUID_OK;
}

fluid_norm_table_t *
fluid_norm_table_build_for_defsfont(fluid_defsfont_t *defsfont,
                                    float target_db, float max_boost_db)
{
    fluid_norm_table_t *table;
    fluid_list_t *list;
    double start_time;

    if(defsfont == NULL)
    {
        return NULL;
    }

    table = fluid_norm_table_new(target_db, max_boost_db);
    if(table == NULL)
    {
        return NULL;
    }

    start_time = fluid_utime();

    for(list = defsfont->preset; list != NULL; list = fluid_list_next(list))
    {
        fluid_preset_t *virtual_preset = (fluid_preset_t *)fluid_list_get(list);
        fluid_defpreset_t *defpreset;
        fluid_norm_entry_t *entry;

        if(virtual_preset == NULL)
        {
            continue;
        }

        defpreset = (fluid_defpreset_t *)fluid_preset_get_data(virtual_preset);
        if(defpreset == NULL)
        {
            continue;
        }

        if(table->count >= table->capacity)
        {
            int new_capacity = table->capacity * 2;
            fluid_norm_entry_t *grown = FLUID_REALLOC(
                table->entries, sizeof(fluid_norm_entry_t) * (size_t)new_capacity);

            if(grown == NULL)
            {
                FLUID_LOG(FLUID_ERR, "Out of memory while building normalization table");
                fluid_norm_table_free(table);
                return NULL;
            }

            table->entries = grown;
            table->capacity = new_capacity;
        }

        entry = &table->entries[table->count++];
        FLUID_MEMSET(entry, 0, sizeof(*entry));
        entry->preset = defpreset;

        if(fluid_norm_entry_compute(entry, defsfont, target_db, max_boost_db) == FLUID_FAILED)
        {
            fluid_norm_table_free(table);
            return NULL;
        }
    }

    table->build_time_ms = (fluid_utime() - start_time) / 1000.0;
    table->complete = 1;

    FLUID_LOG(FLUID_DBG,
              "Loudness normalization table: %d presets computed in %.3f ms (target %.1f dB)",
              table->count, table->build_time_ms, (double)target_db);

    return table;
}

void
fluid_norm_table_recompute(fluid_norm_table_t *table,
                           float target_db, float max_boost_db)
{
    float target_peak, max_gain, min_gain;
    int i;

    if(table == NULL)
    {
        return;
    }

    fluid_norm_clamp_params(target_db, max_boost_db,
                            &target_peak, &max_gain, &min_gain);
    table->target_peak = target_peak;
    table->max_gain = max_gain;
    table->min_gain = min_gain;

    for(i = 0; i < table->count; i++)
    {
        fluid_norm_entry_t *entry = &table->entries[i];
        fluid_norm_state_t state;

        if(entry->state == FLUID_NORM_STATE_PENDING)
        {
            continue;
        }

        entry->target_peak = target_peak;
        entry->gain = fluid_norm_resolve_gain(entry->peak, entry->preset_gain,
                                              target_peak, max_gain, min_gain, &state);
        entry->state = state;
        entry->clamped = (state == FLUID_NORM_STATE_GAIN_CLAMPED);
    }
}

void
fluid_norm_smoother_init(fluid_norm_smoother_t *smoother, float gain)
{
    if(smoother == NULL)
    {
        return;
    }

    if(!isfinite(gain) || gain < 0.0f)
    {
        gain = 1.0f;
    }

    smoother->current = gain;
    smoother->target = gain;
    smoother->from = gain;
    smoother->step = 0.0f;
    smoother->blocks_left = 0;
    smoother->blocks_total = 0;
    smoother->active = 0;
}

void
fluid_norm_smoother_set_target(fluid_norm_smoother_t *smoother,
                               float target, double sample_rate,
                               float transition_ms)
{
    int blocks;

    if(smoother == NULL)
    {
        return;
    }

    if(!isfinite(target) || target < 0.0f)
    {
        target = 1.0f;
    }

    if(transition_ms <= FLUID_NORM_MIN_TRANSITION_MS || sample_rate <= 0.0)
    {
        smoother->current = target;
        smoother->target = target;
        smoother->from = target;
        smoother->step = 0.0f;
        smoother->blocks_left = 0;
        smoother->blocks_total = 0;
        smoother->active = 0;
        return;
    }

    /* A retarget during an existing ramp starts at the current value, so
     * rapid preset changes stay continuous. */
    smoother->from = smoother->current;
    smoother->target = target;

    blocks = (int)(transition_ms * 0.001 * sample_rate / (double)FLUID_BUFSIZE + 0.5);
    if(blocks < 1)
    {
        blocks = 1;
    }
    if(blocks > 4096)
    {
        blocks = 4096;
    }

    smoother->blocks_total = blocks;
    smoother->blocks_left = blocks;
    smoother->step = (target - smoother->from) / (float)blocks;
    smoother->active = 1;
}

float
fluid_norm_smoother_advance(fluid_norm_smoother_t *smoother, int nblocks)
{
    if(smoother == NULL)
    {
        return 1.0f;
    }

    if(!smoother->active || nblocks <= 0)
    {
        return smoother->current;
    }

    if(nblocks >= smoother->blocks_left)
    {
        smoother->current = smoother->target;
        smoother->blocks_left = 0;
        smoother->active = 0;
    }
    else
    {
        smoother->current += smoother->step * (float)nblocks;
        smoother->blocks_left -= nblocks;
    }

    return smoother->current;
}
