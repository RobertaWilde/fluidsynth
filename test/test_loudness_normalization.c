#include "test.h"
#include "fluidsynth.h"
#include "synth/fluid_norm.h"
#include "synth/fluid_chan.h"
#include "synth/fluid_synth.h"
#include "sfloader/fluid_defsfont.h"
#include "sfloader/fluid_sfont.h"
#include "utils/fluid_list.h"
#include "utils/fluid_sys.h"

#include <math.h>
#include <string.h>

#define NORM_SAMPLE_RATE 44100.0

static int
is_finite_float(float value)
{
    return value == value && value < 1.0e30f && value > -1.0e30f;
}

static void
test_resolve_gain_boundaries(void)
{
    const float target = powf(10.0f, -1.0f / 20.0f);
    fluid_norm_state_t state;
    float gain;

    gain = fluid_norm_resolve_gain(0.5f, 0.1f, target, 1000.0f,
                                   FLUID_NORM_MIN_GAIN, &state);
    TEST_ASSERT(state == FLUID_NORM_STATE_OK);
    TEST_ASSERT(is_finite_float(gain) && gain > 0.0f);

    gain = fluid_norm_resolve_gain(0.0f, 1.0f, target, 15.8489f,
                                   FLUID_NORM_MIN_GAIN, &state);
    TEST_ASSERT(state == FLUID_NORM_STATE_SILENT);
    TEST_ASSERT(gain == 1.0f);

    gain = fluid_norm_resolve_gain(NAN, 1.0f, target, 15.8489f,
                                   FLUID_NORM_MIN_GAIN, &state);
    TEST_ASSERT(state == FLUID_NORM_STATE_PEAK_OUT_OF_RANGE);
    TEST_ASSERT(gain == 1.0f);

    gain = fluid_norm_resolve_gain(5.0f, 1.0f, target, 15.8489f,
                                   FLUID_NORM_MIN_GAIN, &state);
    TEST_ASSERT(state == FLUID_NORM_STATE_PEAK_OUT_OF_RANGE);
    TEST_ASSERT(is_finite_float(gain) && gain > 0.0f && gain <= 15.8489f);

    gain = fluid_norm_resolve_gain(1.0e-6f, 1.0f, target, 15.8489f,
                                   FLUID_NORM_MIN_GAIN, &state);
    TEST_ASSERT(state == FLUID_NORM_STATE_GAIN_CLAMPED);
    TEST_ASSERT(gain == 15.8489f);

    {
        float without_att = fluid_norm_resolve_gain(0.5f, 1.0f, target,
                            1000.0f, FLUID_NORM_MIN_GAIN, &state);
        float with_att = fluid_norm_resolve_gain(0.5f, 0.1f, target,
                         1000.0f, FLUID_NORM_MIN_GAIN, &state);

        TEST_ASSERT(state == FLUID_NORM_STATE_OK);
        TEST_ASSERT(fabsf(with_att / without_att - 10.0f) < 1.0e-4f);
    }
}

static void
test_smoother_boundaries(void)
{
    fluid_norm_smoother_t smoother;
    float previous, current;
    int i;

    fluid_norm_smoother_init(&smoother, 1.0f);
    fluid_norm_smoother_set_target(&smoother, 0.5f, NORM_SAMPLE_RATE, 30.0f);
    TEST_ASSERT(smoother.active);
    TEST_ASSERT(smoother.blocks_total == 21);

    previous = smoother.current;
    for(i = 0; i < smoother.blocks_total; i++)
    {
        current = fluid_norm_smoother_advance(&smoother, 1);
        TEST_ASSERT(current <= previous + 1.0e-6f);
        previous = current;
    }
    TEST_ASSERT(!smoother.active);
    TEST_ASSERT(fabsf(smoother.current - 0.5f) < 1.0e-6f);

    fluid_norm_smoother_set_target(&smoother, 0.9f, NORM_SAMPLE_RATE, 30.0f);
    current = smoother.current;
    fluid_norm_smoother_set_target(&smoother, 0.2f, NORM_SAMPLE_RATE, 30.0f);
    TEST_ASSERT(fabsf(smoother.from - current) < 1.0e-6f);

    fluid_norm_smoother_set_target(&smoother, 0.33f, NORM_SAMPLE_RATE, 0.0f);
    TEST_ASSERT(!smoother.active && smoother.current == 0.33f);
    TEST_ASSERT(fluid_norm_smoother_advance(&smoother, 5) == 0.33f);
}

struct norm_fixture
{
    fluid_settings_t *settings;
    fluid_defsfont_t *defsfont;
    fluid_sfont_t *sfont;
    fluid_inst_t **insts;
    int inst_count;
    fluid_sample_t **samples;
    short **sample_data;
    int sample_count;
};

static fluid_sample_t *
fixture_add_sample(struct norm_fixture *fx, unsigned int frames, short peak)
{
    fluid_sample_t *sample = new_fluid_sample();
    short *data;

    TEST_ASSERT(sample != NULL);
    data = (short *)FLUID_MALLOC((size_t)frames * sizeof(short));
    TEST_ASSERT(data != NULL);
    memset(data, 0, (size_t)frames * sizeof(short));
    if(frames > 4 && peak != 0)
    {
        data[frames / 2] = peak;
        data[frames / 2 + 1] = (short)-peak;
    }

    sample->data = data;
    sample->data24 = NULL;
    sample->start = 0;
    sample->end = frames - 1;
    sample->auto_free = 0;

    fx->samples = (fluid_sample_t **)FLUID_REALLOC(
        fx->samples, sizeof(fluid_sample_t *) * (size_t)(fx->sample_count + 1));
    fx->sample_data = (short **)FLUID_REALLOC(
        fx->sample_data, sizeof(short *) * (size_t)(fx->sample_count + 1));
    TEST_ASSERT(fx->samples != NULL && fx->sample_data != NULL);
    fx->samples[fx->sample_count] = sample;
    fx->sample_data[fx->sample_count] = data;
    fx->sample_count++;
    return sample;
}

static fluid_inst_t *
fixture_add_inst(struct norm_fixture *fx, fluid_sample_t *sample)
{
    fluid_inst_t *inst = new_fluid_inst();
    fluid_inst_zone_t *zone = new_fluid_inst_zone("norm-test-iz");

    TEST_ASSERT(inst != NULL && zone != NULL);
    zone->sample = sample;
    TEST_SUCCESS(fluid_inst_add_zone(inst, zone));

    fx->insts = (fluid_inst_t **)FLUID_REALLOC(
        fx->insts, sizeof(fluid_inst_t *) * (size_t)(fx->inst_count + 1));
    TEST_ASSERT(fx->insts != NULL);
    fx->insts[fx->inst_count++] = inst;
    return inst;
}

static fluid_defpreset_t *
fixture_add_preset(struct norm_fixture *fx, int num, fluid_inst_t *inst)
{
    fluid_defpreset_t *preset = new_fluid_defpreset();
    fluid_preset_zone_t *zone = new_fluid_preset_zone("norm-test-pz");

    TEST_ASSERT(preset != NULL && zone != NULL);
    preset->bank = 0;
    preset->num = num;
    zone->inst = inst;
    TEST_SUCCESS(fluid_defpreset_add_zone(preset, zone));
    TEST_SUCCESS(fluid_defsfont_add_preset(fx->defsfont, preset));
    return preset;
}

static struct norm_fixture *
fixture_new(void)
{
    struct norm_fixture *fx = (struct norm_fixture *)FLUID_NEW(struct norm_fixture);

    TEST_ASSERT(fx != NULL);
    memset(fx, 0, sizeof(*fx));
    fx->settings = new_fluid_settings();
    TEST_ASSERT(fx->settings != NULL);
    fx->defsfont = new_fluid_defsfont(fx->settings);
    TEST_ASSERT(fx->defsfont != NULL);
    fx->sfont = new_fluid_sfont_local(NULL, NULL, NULL, NULL, NULL);
    TEST_ASSERT(fx->sfont != NULL);
    fx->defsfont->sfont = fx->sfont;
    return fx;
}

static void
fixture_free(struct norm_fixture *fx, int free_samples)
{
    fluid_list_t *list;
    int i;

    if(fx == NULL)
    {
        return;
    }

    for(list = fx->defsfont->preset; list != NULL; list = fluid_list_next(list))
    {
        fluid_preset_t *preset = (fluid_preset_t *)fluid_list_get(list);
        if(preset != NULL)
        {
            fluid_defpreset_preset_delete(preset);
        }
    }
    delete_fluid_list(fx->defsfont->preset);
    fx->defsfont->preset = NULL;

    for(i = 0; i < fx->inst_count; i++)
    {
        delete_fluid_inst(fx->insts[i]);
    }
    FLUID_FREE(fx->insts);

    if(free_samples)
    {
        for(i = 0; i < fx->sample_count; i++)
        {
            delete_fluid_sample(fx->samples[i]);
            FLUID_FREE(fx->sample_data[i]);
        }
    }
    FLUID_FREE(fx->samples);
    FLUID_FREE(fx->sample_data);

    fluid_norm_table_free(fx->defsfont->norm_table);
    fx->defsfont->norm_table = NULL;
    FLUID_FREE(fx->defsfont);
    delete_fluid_sfont(fx->sfont);
    delete_fluid_settings(fx->settings);
    FLUID_FREE(fx);
}

static void
test_table_structure_and_performance(void)
{
    struct norm_fixture *fx = fixture_new();
    fluid_norm_table_t *table;
    fluid_sample_t *shared1, *shared2;
    short *data1, *data2;
    double elapsed_ms;
    int i;

    data1 = (short *)FLUID_MALLOC(2048 * sizeof(short));
    data2 = (short *)FLUID_MALLOC(2048 * sizeof(short));
    TEST_ASSERT(data1 != NULL && data2 != NULL);
    memset(data1, 0, 2048 * sizeof(short));
    memset(data2, 0, 2048 * sizeof(short));
    data1[1024] = 20000;
    data2[1024] = 12000;

    shared1 = new_fluid_sample();
    shared2 = new_fluid_sample();
    TEST_ASSERT(shared1 != NULL && shared2 != NULL);
    shared1->data = data1;
    shared1->start = 0;
    shared1->end = 2047;
    shared2->data = data2;
    shared2->start = 0;
    shared2->end = 2047;

    for(i = 0; i < 100; i++)
    {
        fluid_defpreset_t *preset;
        fluid_preset_zone_t *second_zone;

        /* One preset, two timbres/layers referencing different samples. */
        preset = fixture_add_preset(fx, i, fixture_add_inst(fx, shared1));
        second_zone = new_fluid_preset_zone("norm-test-pz2");
        TEST_ASSERT(second_zone != NULL);
        second_zone->inst = fixture_add_inst(fx, shared2);
        TEST_SUCCESS(fluid_defpreset_add_zone(preset, second_zone));
    }

    {
        double start = fluid_utime();
        table = fluid_norm_table_build_for_defsfont(fx->defsfont, -1.0f, 24.0f);
        elapsed_ms = (fluid_utime() - start) / 1000.0;
    }

    TEST_ASSERT(table != NULL && table->count == 100 && table->complete);
    TEST_ASSERT(elapsed_ms < 20.0);
    TEST_ASSERT(table->build_time_ms < 20.0);

    for(i = 0; i < table->count; i++)
    {
        fluid_norm_entry_t *entry = &table->entries[i];

        TEST_ASSERT(entry->preset != NULL);
        TEST_ASSERT(entry->bank == 0 && entry->prog == i);
        TEST_ASSERT(entry->name != NULL);
        TEST_ASSERT(entry->sample_count == 2);
        TEST_ASSERT(entry->frames_scanned == 2 * 2048);
        TEST_ASSERT(entry->state == FLUID_NORM_STATE_OK);
        TEST_ASSERT(fabsf(entry->peak - 20000.0f / 32768.0f) < 1.0e-3f);
        TEST_ASSERT(fabsf(entry->peak * entry->preset_gain * entry->gain
                          - table->target_peak) < 1.0e-3f * table->target_peak);
        TEST_ASSERT(fluid_norm_table_find_preset(table, entry->preset) == entry);
        TEST_ASSERT(fluid_norm_table_find_bank_prog(table, 0, i) == entry);
    }

    printf("normalization: 100 presets, %.3f ms\n", elapsed_ms);
    fluid_norm_table_free(table);

    delete_fluid_sample(shared1);
    delete_fluid_sample(shared2);
    FLUID_FREE(data1);
    FLUID_FREE(data2);
    fixture_free(fx, 0);
}

static void
test_table_silent_and_multi_timbre(void)
{
    struct norm_fixture *fx = fixture_new();
    fluid_norm_table_t *table;
    fluid_defpreset_t *empty_preset;
    fluid_sample_t *silent_sample, *loud_sample, *quiet_sample;
    short *loud_data, *quiet_data;
    fluid_norm_entry_t *silent, *empty, *loud, *quiet;

    silent_sample = fixture_add_sample(fx, 256, 0);
    fixture_add_preset(fx, 0, fixture_add_inst(fx, silent_sample));

    empty_preset = new_fluid_defpreset();
    TEST_ASSERT(empty_preset != NULL);
    empty_preset->bank = 0;
    empty_preset->num = 1;
    TEST_SUCCESS(fluid_defsfont_add_preset(fx->defsfont, empty_preset));

    loud_data = (short *)FLUID_MALLOC(512 * sizeof(short));
    quiet_data = (short *)FLUID_MALLOC(512 * sizeof(short));
    TEST_ASSERT(loud_data != NULL && quiet_data != NULL);
    memset(loud_data, 0, 512 * sizeof(short));
    memset(quiet_data, 0, 512 * sizeof(short));
    loud_data[256] = 32767;
    quiet_data[256] = 3277;

    loud_sample = new_fluid_sample();
    quiet_sample = new_fluid_sample();
    TEST_ASSERT(loud_sample != NULL && quiet_sample != NULL);
    loud_sample->data = loud_data;
    loud_sample->start = 0;
    loud_sample->end = 511;
    quiet_sample->data = quiet_data;
    quiet_sample->start = 0;
    quiet_sample->end = 511;

    fixture_add_preset(fx, 2, fixture_add_inst(fx, loud_sample));
    fixture_add_preset(fx, 3, fixture_add_inst(fx, quiet_sample));

    table = fluid_norm_table_build_for_defsfont(fx->defsfont, -1.0f, 24.0f);
    TEST_ASSERT(table != NULL && table->count == 4);

    silent = fluid_norm_table_find_bank_prog(table, 0, 0);
    empty = fluid_norm_table_find_bank_prog(table, 0, 1);
    loud = fluid_norm_table_find_bank_prog(table, 0, 2);
    quiet = fluid_norm_table_find_bank_prog(table, 0, 3);
    TEST_ASSERT(silent != NULL && empty != NULL && loud != NULL && quiet != NULL);

    TEST_ASSERT(silent->state == FLUID_NORM_STATE_SILENT && silent->gain == 1.0f);
    TEST_ASSERT(empty->state == FLUID_NORM_STATE_SILENT && empty->sample_count == 0);
    TEST_ASSERT(empty->gain == 1.0f);
    TEST_ASSERT(loud->state == FLUID_NORM_STATE_OK);
    TEST_ASSERT(quiet->state == FLUID_NORM_STATE_OK);
    TEST_ASSERT(fabsf(quiet->gain / loud->gain - 10.0f) < 0.02f);

    fluid_norm_table_free(table);
    delete_fluid_sample(loud_sample);
    delete_fluid_sample(quiet_sample);
    FLUID_FREE(loud_data);
    FLUID_FREE(quiet_data);
    fixture_free(fx, 1);
}

static float
channel_gain(fluid_channel_t *channel)
{
    return channel->norm_smooth.current;
}

static void
render_silence(fluid_synth_t *synth, int blocks)
{
    float buffer[2 * FLUID_BUFSIZE];
    int i;

    for(i = 0; i < blocks; i++)
    {
        memset(buffer, 0, sizeof(buffer));
        TEST_SUCCESS(fluid_synth_write_float(synth, FLUID_BUFSIZE,
                                            buffer, 0, 2, buffer, 1, 2));
    }
}

static void
test_synth_shared_preset_and_switch(void)
{
    fluid_settings_t *settings = new_fluid_settings();
    fluid_synth_t *synth;
    fluid_sfont_t *sfont;
    fluid_norm_table_t *table;
    fluid_norm_entry_t *first, *second;
    float previous, current, max_step;
    int i;

    TEST_ASSERT(settings != NULL);
    TEST_SUCCESS(fluid_settings_setint(settings, "synth.normalize-loudness", 1));
    TEST_SUCCESS(fluid_settings_setnum(settings, "synth.normalize-transition-ms", 30.0));

    synth = new_fluid_synth(settings);
    TEST_ASSERT(synth != NULL);
    TEST_ASSERT(fluid_synth_get_normalization(synth) == 1);
    TEST_SUCCESS(fluid_synth_sfload(synth, TEST_SOUNDFONT, 1));

    sfont = (fluid_sfont_t *)fluid_list_get(synth->sfont);
    TEST_ASSERT(sfont != NULL && sfont->norm_table != NULL);
    table = sfont->norm_table;
    TEST_ASSERT(table->complete && table->count > 0);
    TEST_ASSERT(table->build_time_ms < 20.0);

    TEST_SUCCESS(fluid_synth_program_change(synth, 0, 0));
    TEST_SUCCESS(fluid_synth_program_change(synth, 1, 0));
    TEST_ASSERT(synth->channel[0]->preset == synth->channel[1]->preset);
    first = fluid_norm_table_find_preset(table,
                                         fluid_preset_get_data(synth->channel[0]->preset));
    TEST_ASSERT(first != NULL);
    TEST_ASSERT(fluid_norm_table_find_preset(
                    table, fluid_preset_get_data(synth->channel[1]->preset)) == first);
    TEST_ASSERT(fluid_atomic_float_get(&synth->channel[0]->norm_requested_gain)
                == first->gain);

    render_silence(synth, 40);
    TEST_ASSERT(fabsf(channel_gain(synth->channel[0]) - first->gain) < 1.0e-3f);

    TEST_SUCCESS(fluid_synth_program_change(synth, 0, 1));
    second = fluid_norm_table_find_preset(table,
                                          fluid_preset_get_data(synth->channel[0]->preset));
    TEST_ASSERT(second != NULL && second != first);

    previous = channel_gain(synth->channel[0]);
    max_step = 0.0f;
    for(i = 0; i < 80; i++)
    {
        render_silence(synth, 1);
        current = channel_gain(synth->channel[0]);
        if(fabsf(current - previous) > max_step)
        {
            max_step = fabsf(current - previous);
        }
        previous = current;
    }
    TEST_ASSERT(fabsf(channel_gain(synth->channel[0]) - second->gain) < 1.0e-3f);
    TEST_ASSERT(max_step <= fabsf(second->gain - first->gain) / 15.0f + 1.0e-4f);

    TEST_SUCCESS(fluid_synth_set_normalization(synth, 0));
    render_silence(synth, 60);
    TEST_ASSERT(fabsf(channel_gain(synth->channel[0]) - 1.0f) < 1.0e-3f);
    TEST_SUCCESS(fluid_synth_set_normalization(synth, 1));
    render_silence(synth, 60);
    TEST_ASSERT(fabsf(channel_gain(synth->channel[0]) - second->gain) < 1.0e-3f);

    TEST_SUCCESS(fluid_synth_set_normalization_transition_ms(synth, 0.0));
    TEST_SUCCESS(fluid_synth_program_change(synth, 0, 0));
    render_silence(synth, 1);
    TEST_ASSERT(fabsf(channel_gain(synth->channel[0]) - first->gain) < 1.0e-3f);

    printf("normalization switch: %.4f -> %.4f, max step %.6f\n",
           first->gain, second->gain, max_step);

    delete_fluid_synth(synth);
    delete_fluid_settings(settings);
}

static double
render_note_rms(int normalize)
{
    fluid_settings_t *settings = new_fluid_settings();
    fluid_synth_t *synth;
    float output[2 * 512];
    double sum = 0.0;
    int i;

    TEST_ASSERT(settings != NULL);
    TEST_SUCCESS(fluid_settings_setint(settings, "synth.normalize-loudness", normalize));
    synth = new_fluid_synth(settings);
    TEST_ASSERT(synth != NULL);
    TEST_SUCCESS(fluid_synth_sfload(synth, TEST_SOUNDFONT, 1));
    render_silence(synth, 40);

    memset(output, 0, sizeof(output));
    TEST_SUCCESS(fluid_synth_noteon(synth, 0, 60, 100));
    TEST_SUCCESS(fluid_synth_write_float(synth, 512, output, 0, 2, output, 1, 2));
    for(i = 0; i < 512; i++)
    {
        sum += (double)output[2 * i] * output[2 * i];
    }

    delete_fluid_synth(synth);
    delete_fluid_settings(settings);
    return sqrt(sum / 512.0);
}

static void
test_new_note_inherits_gain_and_level(void)
{
    fluid_settings_t *settings = new_fluid_settings();
    fluid_synth_t *synth;
    fluid_sfont_t *sfont;
    fluid_norm_entry_t *entry;
    fluid_voice_t *voice = NULL;
    double rms_on = render_note_rms(1);
    double rms_off = render_note_rms(0);
    int i;

    TEST_ASSERT(settings != NULL);
    TEST_SUCCESS(fluid_settings_setint(settings, "synth.normalize-loudness", 1));
    TEST_SUCCESS(fluid_settings_setnum(settings, "synth.normalize-transition-ms", 30.0));
    synth = new_fluid_synth(settings);
    TEST_ASSERT(synth != NULL);
    TEST_SUCCESS(fluid_synth_sfload(synth, TEST_SOUNDFONT, 1));

    sfont = (fluid_sfont_t *)fluid_list_get(synth->sfont);
    entry = fluid_norm_table_find_preset(
                sfont->norm_table,
                fluid_preset_get_data(synth->channel[0]->preset));
    TEST_ASSERT(entry != NULL);
    TEST_ASSERT(rms_off > 1.0e-6);
    TEST_ASSERT(fabs(rms_on / rms_off - (double)entry->gain) < 0.03);

    render_silence(synth, 40);
    TEST_SUCCESS(fluid_synth_noteon(synth, 0, 64, 100));
    render_silence(synth, 3);

    for(i = 0; i < synth->polyphony; i++)
    {
        fluid_voice_t *candidate = synth->voice[i];
        if(candidate != NULL && candidate->chan == 0 && candidate->key == 64
           && (candidate->status == FLUID_VOICE_ON
               || candidate->status == FLUID_VOICE_SUSTAINED))
        {
            voice = candidate;
            break;
        }
    }
    TEST_ASSERT(voice != NULL);
    TEST_ASSERT(fabs((double)voice->rvoice->buffers.norm_target
                     - (double)entry->gain) < 1.0e-4);
    TEST_ASSERT(fabs((double)voice->rvoice->buffers.norm_current
                     - (double)entry->gain) < 1.0e-4);

    printf("normalization level ratio: %.5f (row gain %.5f)\n",
           rms_on / rms_off, (double)entry->gain);

    TEST_SUCCESS(fluid_synth_noteoff(synth, 0, 64));
    delete_fluid_synth(synth);
    delete_fluid_settings(settings);
}

struct norm_thread_data
{
    fluid_synth_t *synth;
    volatile int stop;
    int loads;
    int switches;
};

static fluid_thread_return_t
loading_thread(void *data)
{
    struct norm_thread_data *stress = (struct norm_thread_data *)data;
    int i;

    for(i = 0; i < 8 && !stress->stop; i++)
    {
        if(fluid_synth_sfload(stress->synth, TEST_SOUNDFONT, 0) != FLUID_FAILED)
        {
            stress->loads++;
        }
    }
    return FLUID_THREAD_RETURN_VALUE;
}

static fluid_thread_return_t
switching_thread(void *data)
{
    struct norm_thread_data *stress = (struct norm_thread_data *)data;
    int i = 0;

    while(!stress->stop)
    {
        int chan = i % 16;
        fluid_synth_program_change(stress->synth, chan, (i * 7) % 128);
        if((i & 7) == 0)
        {
            fluid_synth_noteon(stress->synth, chan, 48 + (i % 24), 100);
            fluid_synth_noteoff(stress->synth, chan, 48 + (i % 24));
        }
        stress->switches++;
        i++;
    }
    return FLUID_THREAD_RETURN_VALUE;
}

static void
test_switch_during_load(void)
{
    fluid_settings_t *settings = new_fluid_settings();
    fluid_synth_t *synth;
    fluid_thread_t *loader, *switcher;
    struct norm_thread_data stress;
    float buffer[2 * 256];
    unsigned int start;
    int i;

    TEST_ASSERT(settings != NULL);
    TEST_SUCCESS(fluid_settings_setint(settings, "synth.normalize-loudness", 1));
    TEST_SUCCESS(fluid_settings_setint(settings, "synth.cpu-cores", 1));
    synth = new_fluid_synth(settings);
    TEST_ASSERT(synth != NULL);

    memset(&stress, 0, sizeof(stress));
    stress.synth = synth;
    loader = new_fluid_thread("norm-load", loading_thread, &stress, 0, FALSE);
    switcher = new_fluid_thread("norm-switch", switching_thread, &stress, 0, FALSE);
    TEST_ASSERT(loader != NULL && switcher != NULL);

    start = fluid_curtime();
    while(stress.loads < 8 && fluid_curtime() - start < 15000)
    {
        memset(buffer, 0, sizeof(buffer));
        TEST_SUCCESS(fluid_synth_write_float(synth, 256, buffer, 0, 2,
                                            buffer, 1, 2));
    }
    TEST_ASSERT(stress.loads == 8);

    start = fluid_curtime();
    while(fluid_curtime() - start < 200)
    {
        memset(buffer, 0, sizeof(buffer));
        TEST_SUCCESS(fluid_synth_write_float(synth, 256, buffer, 0, 2,
                                            buffer, 1, 2));
    }

    stress.stop = 1;
    TEST_SUCCESS(fluid_thread_join(loader));
    TEST_SUCCESS(fluid_thread_join(switcher));
    delete_fluid_thread(loader);
    delete_fluid_thread(switcher);

    printf("normalization concurrent load/switch: %d loads, %d switches\n",
           stress.loads, stress.switches);
    TEST_ASSERT(stress.switches > 10);

    for(i = 0; i < 20; i++)
    {
        TEST_SUCCESS(fluid_synth_write_float(synth, 64, buffer, 0, 2,
                                            buffer, 1, 2));
    }

    delete_fluid_synth(synth);
    delete_fluid_settings(settings);
}

int
main(void)
{
    TEST_DISABLE_STDOUT_BUFFERING();

    test_resolve_gain_boundaries();
    test_smoother_boundaries();
    printf("ok: resolve-gain and smoother boundaries\n");

    test_table_structure_and_performance();
    printf("ok: 100-preset table and <20 ms budget\n");

    test_table_silent_and_multi_timbre();
    printf("ok: silent preset and multi-timbre table\n");

    test_synth_shared_preset_and_switch();
    printf("ok: shared preset rows and smooth switch\n");

    test_new_note_inherits_gain_and_level();
    printf("ok: new note inherits settled gain\n");

    test_switch_during_load();
    printf("ok: switch during concurrent loading\n");

    printf("test_loudness_normalization: all tests passed\n");
    return EXIT_SUCCESS;
}
