/*
 * K10D sound: the camera's audible outputs, synthesized from the hardware events that make them.
 *
 * The camera has no sampled audio. What a user hears is mechanical (the mirror and shutter at release, the
 * charge motor after it) and the piezo beeper. This device turns the events the board model sees into short
 * synthesized sounds:
 *
 *   K10D_SND_RELEASE   mirror up + first curtain   (a sharp click with a low thump)
 *   K10D_SND_CLOSE     second curtain + mirror down (a second, softer click)
 *   K10D_SND_MOTOR     the charge motor             (a short whir; len_ms says how long it ran)
 *   K10D_SND_BEEP      the piezo beeper             (a square tone, hz and len_ms)
 *
 * Output goes to the machine's default audio backend (-audio pa / pipewire / alsa ...; with -audio none or no
 * backend it is silent). FRN_SOUND_WAV=<file> also records every sound at its EMULATED time into a mono 16-bit
 * WAV written at exit, so a headless run can be listened to and checked (timing against the [input] steps).
 * FRN_SOUND_LOG=1 prints each event with the emulated time.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/audio.h"
#include "qemu/thread.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "cpu.h"
#include "k10d_sound.h"

#define RATE       22050
#define LIVE_LEN   (RATE * 2)          /* live mix buffer: 2 s */
#define WAV_MAX    (RATE * 60 * 20)    /* a recording holds at most 20 min of emulated time */

static AudioBackend *snd_be;
static SWVoiceOut *snd_voice;
static QemuMutex snd_lock;
static int16_t live[LIVE_LEN];         /* ring: samples still to play, mixed in place */
static unsigned live_head, live_fill;
static int16_t *wav;                   /* the recording, indexed by emulated time */
static size_t wav_len;
static const char *wav_path;
static int snd_log;
static uint32_t rng = 0x2545f491;

static inline float noise(void)
{
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return (float)(int32_t)rng / 2147483648.0f;
}

/* Render one event into buf (n samples max); returns the length. */
static size_t render(int ev, int hz, int len_ms, float *buf, size_t n)
{
    size_t len = 0;
    switch (ev) {
    case K10D_SND_RELEASE: case K10D_SND_CLOSE: {
        float amp = ev == K10D_SND_RELEASE ? 0.9f : 0.6f;
        float t_click = ev == K10D_SND_RELEASE ? 0.006f : 0.004f, t_thump = ev == K10D_SND_RELEASE ? 0.030f : 0.018f;
        len = MIN(n, (size_t)(RATE * 0.06));
        float lp = 0;
        for (size_t i = 0; i < len; i++) {
            float t = (float)i / RATE;
            lp += 0.45f * (noise() - lp);                          /* a little low-pass: a click, not a hiss */
            float click = lp * expf(-t / t_click);
            float thump = sinf(2 * (float)G_PI * 140 * t) * expf(-t / t_thump);
            buf[i] = amp * (0.75f * click + 0.45f * thump);
        }
        break;
    }
    case K10D_SND_MOTOR: {
        if (len_ms <= 0) len_ms = 160;
        len = MIN(n, (size_t)RATE * len_ms / 1000);
        float lp = 0, ph = 0;
        for (size_t i = 0; i < len; i++) {
            float t = (float)i / RATE, d = (float)len / RATE;
            float env = MIN(1.0f, t / 0.015f) * MIN(1.0f, (d - t) / 0.03f);
            float f = 210 + 60 * MIN(1.0f, t / 0.05f);             /* spins up */
            ph += 2 * (float)G_PI * f / RATE;
            lp += 0.2f * (noise() - lp);
            buf[i] = 0.35f * env * (0.6f * sinf(ph) + 0.25f * sinf(3 * ph) + 0.5f * lp);
        }
        break;
    }
    case K10D_SND_BEEP: {
        if (hz <= 0) hz = 4000;
        if (len_ms <= 0) len_ms = 60;
        len = MIN(n, (size_t)RATE * len_ms / 1000);
        for (size_t i = 0; i < len; i++) {
            float t = (float)i / RATE;
            float env = MIN(1.0f, t / 0.002f) * MIN(1.0f, ((float)len / RATE - t) / 0.002f);
            buf[i] = 0.3f * env * (fmodf(t * hz, 1.0f) < 0.5f ? 1.0f : -1.0f);
        }
        break;
    }
    }
    return len;
}

static inline int16_t sat_add(int16_t a, float b)
{
    int32_t v = a + (int32_t)(b * 32767.0f);
    return v > 32767 ? 32767 : v < -32768 ? -32768 : v;
}

static void wav_write(void)
{
    if (!wav || !wav_path) return;
    FILE *f = fopen(wav_path, "wb");
    if (!f) { error_report("k10d sound: cannot write %s", wav_path); return; }
    uint32_t data = wav_len * 2, v32;
    uint16_t v16;
    fwrite("RIFF", 1, 4, f); v32 = cpu_to_le32(36 + data); fwrite(&v32, 4, 1, f);
    fwrite("WAVEfmt ", 1, 8, f); v32 = cpu_to_le32(16); fwrite(&v32, 4, 1, f);
    v16 = cpu_to_le16(1); fwrite(&v16, 2, 1, f); fwrite(&v16, 2, 1, f);   /* PCM, mono */
    v32 = cpu_to_le32(RATE); fwrite(&v32, 4, 1, f); v32 = cpu_to_le32(RATE * 2); fwrite(&v32, 4, 1, f);
    v16 = cpu_to_le16(2); fwrite(&v16, 2, 1, f); v16 = cpu_to_le16(16); fwrite(&v16, 2, 1, f);
    fwrite("data", 1, 4, f); v32 = cpu_to_le32(data); fwrite(&v32, 4, 1, f);
    for (size_t i = 0; i < wav_len; i++) { v16 = cpu_to_le16((uint16_t)wav[i]); fwrite(&v16, 2, 1, f); }
    fclose(f);
    fprintf(stderr, "[sound] wrote %s: %.2f s of emulated time\n", wav_path, (double)wav_len / RATE);
}

static void snd_callback(void *opaque, int free)
{
    int16_t out[1024];
    qemu_mutex_lock(&snd_lock);
    while (free > 0) {
        size_t n = MIN((size_t)free / 2, ARRAY_SIZE(out));
        if (!n) break;
        for (size_t i = 0; i < n; i++) {
            if (live_fill) {
                out[i] = live[live_head]; live[live_head] = 0;
                live_head = (live_head + 1) % LIVE_LEN; live_fill--;
            } else {
                out[i] = 0;
            }
        }
        size_t w = audio_be_write(snd_be, snd_voice, out, n * 2);
        if (!w) break;
        free -= w;
        if (w < n * 2) break;
    }
    qemu_mutex_unlock(&snd_lock);
}

void k10d_sound_init(void)
{
    qemu_mutex_init(&snd_lock);
    snd_log = getenv("FRN_SOUND_LOG") ? 1 : 0;
    wav_path = getenv("FRN_SOUND_WAV");
    if (wav_path && *wav_path) { wav = g_new0(int16_t, WAV_MAX); atexit(wav_write); }
    snd_be = audio_get_default_audio_be(NULL);
    if (snd_be) {
        struct audsettings as = { RATE, 1, AUDIO_FORMAT_S16, 0 };
        snd_voice = audio_be_open_out(snd_be, NULL, "k10d.sound", NULL, snd_callback, &as);
        if (snd_voice) audio_be_set_active_out(snd_be, snd_voice, true);
    }
}

void k10d_sound_event(int ev, int hz, int len_ms)
{
    k10d_sound_event_at(ev, hz, len_ms, frn_clock_ns());
}

void k10d_sound_event_at(int ev, int hz, int len_ms, int64_t t)
{
    static float buf[RATE * 2];
    static const char *const name[] = { "release", "close", "motor", "beep" };
    size_t len = render(ev, hz, len_ms, buf, ARRAY_SIZE(buf));
    if (snd_log)
        fprintf(stderr, "[sound] %s%s at %.3f s emulated (%zu samples)\n", ev >= 0 && ev < 4 ? name[ev] : "?",
                ev == K10D_SND_BEEP ? "" : "", (double)t / 1e9, len);
    if (wav) {
        size_t at = (size_t)(t / (1000000000LL / RATE));
        for (size_t i = 0; i < len && at + i < WAV_MAX; i++) wav[at + i] = sat_add(wav[at + i], buf[i]);
        if (at + len > wav_len) wav_len = MIN(at + len, (size_t)WAV_MAX);
    }
    if (snd_voice) {
        qemu_mutex_lock(&snd_lock);
        for (size_t i = 0; i < len && i < LIVE_LEN; i++) {
            unsigned k = (live_head + i) % LIVE_LEN;
            live[k] = sat_add(live[k], buf[i]);
        }
        if (len > live_fill) live_fill = MIN(len, (size_t)LIVE_LEN);
        qemu_mutex_unlock(&snd_lock);
    }
}
