// Tides of the Wild: the boat's sounds (BOAT_FEEL_SPEC 7: "wind rush, sail flap, hull slap and spray rising with
// speed"). BotW's own, read from the player's RomFS (<data root>/extracted/romfs) as the achievement sound is
// (achievements_bars.c); nothing of the game ships with this code. Without them, silence.
//   the wind: MainFieldEnv's FieldWind_MidPitch, looped (a crossfade over the seam), louder and with the high-pitched
//     one mixed in as the boat goes faster;
//   the spray: WaterObjSound's SplashSmall02 (a sustained churn), looped under the wind from 30% of top speed, louder as
//     the hull drops into a trough (the slap);
//   the sail: Obj_RaftWoodSail's flaps (the sail raft's own) when the sail fills (the wind catch) and now and then at
//     speed; its creaks now and then while the boat moves or rocks.
// Silent in menus, events and talks, at the game's master volume. SAVAGEWIND_NO_AUDIO turns it off, as the rest.
#include <SDL3/SDL.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "framepace.h"
#include "paths.h"
#include "settings.h"
#include "tides_boat.h"

int16_t *ach_bars_sound(const uint8_t *b, size_t n, const char *name, int *rate, size_t *count);

typedef struct { int16_t *pcm; size_t n; int rate; } Clip;
static Clip wind_mid, wind_high, flaps[3], creaks[4], splash, water, splash_big;
static SDL_AudioStream *s_wind, *s_fx;
static bool tried, ready;
static size_t pos_mid, pos_high, pos_spray;
static float g_mid, g_high, g_spray;  // the loops' gains as last fed
static double next_flap, next_creak, now_s;
static uint32_t rnd = 0x9e3779b9u;
static double frand(void) { rnd ^= rnd << 13; rnd ^= rnd >> 17; rnd ^= rnd << 5; return (rnd & 0xffffff) / 16777216.0; }

static uint8_t *read_bank(const char *rel, size_t *n) {
    char p[1024];
    snprintf(p, sizeof p, "%s/extracted/romfs/Sound/Resource/%s", rt_data_root(), rel);
    FILE *f = fopen(p, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = sz > 0 && sz < (64l << 20) ? malloc((size_t)sz) : NULL;
    if (b && fread(b, 1, (size_t)sz, f) != (size_t)sz) { free(b); b = NULL; }
    fclose(f);
    *n = b ? (size_t)sz : 0;
    return b;
}

static bool clip(const uint8_t *bank, size_t n, const char *name, Clip *c) {
    c->pcm = bank ? ach_bars_sound(bank, n, name, &c->rate, &c->n) : NULL;
    return c->pcm && c->n > 0;
}

// a loop made seamless: its last x samples crossfaded into its first, which are then dropped
static void make_loop(Clip *c) {
    size_t x = (size_t)(c->rate * 0.25);
    if (!c->pcm || c->n < 4 * x) return;
    for (size_t j = 0; j < x; j++) {
        float a = (float)j / (float)x;
        int32_t v = (int32_t)lrintf(c->pcm[c->n - x + j] * (1.0f - a) + c->pcm[j] * a);
        c->pcm[c->n - x + j] = (int16_t)(v < -32768 ? -32768 : v > 32767 ? 32767 : v);
    }
    memmove(c->pcm, c->pcm + x, (c->n - x) * sizeof *c->pcm);
    c->n -= x;
}

static void open_once(void) {
    tried = true;
    if (getenv("SAVAGEWIND_NO_AUDIO") && strcmp(getenv("SAVAGEWIND_NO_AUDIO"), "0")) return;
    if (!SDL_InitSubSystem(SDL_INIT_AUDIO)) return;
    size_t n;
    uint8_t *b = read_bank("MainFieldEnv.bars", &n);
    bool w1 = clip(b, n, "FieldWind_MidPitch", &wind_mid), w2 = clip(b, n, "FieldWind_HighPitch", &wind_high), w = w1 && w2;
    free(b);
    b = read_bank("Obj_RaftWoodSail.bars", &n);
    static const char *const fl[3] = {"RaftWoodSail_Flap01", "RaftWoodSail_Flap02", "RaftWoodSail_Flap03"};
    static const char *const cr[4] = {"RaftWoodSail_Creak01", "RaftWoodSail_Creak02", "RaftWoodSail_Creak03", "RaftWoodSail_Creak04"};
    for (int i = 0; i < 3; i++) clip(b, n, fl[i], &flaps[i]);
    for (int i = 0; i < 4; i++) clip(b, n, cr[i], &creaks[i]);
    free(b);
    b = read_bank("WaterObjSound.bars", &n); clip(b, n, "WaterObjSound_SplashSmall02", &splash); clip(b, n, "WaterObjSound_SplashHuge01", &splash_big); free(b);
    b = read_bank("WaterSurface.bars", &n); clip(b, n, "WaterSurface_Move02", &water); free(b);
    if (!w || wind_mid.rate != wind_high.rate) { SDL_Log("[tides] the boat's wind sounds were not found: silent"); return; }
    make_loop(&wind_mid); make_loop(&wind_high);
    if (splash.pcm && splash.rate == wind_mid.rate) make_loop(&splash); else { free(splash.pcm); splash.pcm = NULL; }
    const char *dump = getenv("SAVAGEWIND_TIDES_SOUND_DUMP");  // (testing: the clips as WAV files in that folder; game-derived)
    if (dump && *dump) {
        const Clip *all[] = {&wind_mid, &wind_high, &flaps[0], &flaps[1], &flaps[2], &creaks[0], &creaks[1], &creaks[2], &creaks[3], &splash, &splash_big, &water};
        static const char *const nm[] = {"wind_mid", "wind_high", "flap1", "flap2", "flap3", "creak1", "creak2", "creak3", "creak4", "splash", "splash_big", "water"};
        for (int i = 0; i < 12; i++) {
            if (!all[i]->pcm) continue;
            char p[1024]; snprintf(p, sizeof p, "%s/%s.wav", dump, nm[i]);
            FILE *f = fopen(p, "wb");
            if (!f) continue;
            uint32_t data = (uint32_t)(all[i]->n * 2), rate = (uint32_t)all[i]->rate, br = rate * 2, sz = 36 + data, fmt = 16;
            uint16_t pcm = 1, ch = 1, ba = 2, bits = 16;
            fwrite("RIFF", 1, 4, f); fwrite(&sz, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f); fwrite(&fmt, 4, 1, f);
            fwrite(&pcm, 2, 1, f); fwrite(&ch, 2, 1, f); fwrite(&rate, 4, 1, f); fwrite(&br, 4, 1, f); fwrite(&ba, 2, 1, f); fwrite(&bits, 2, 1, f);
            fwrite("data", 1, 4, f); fwrite(&data, 4, 1, f); fwrite(all[i]->pcm, 2, all[i]->n, f);
            fclose(f);
        }
    }
    SDL_AudioSpec spec = {SDL_AUDIO_S16, 1, wind_mid.rate};
    s_wind = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, NULL, NULL);
    if (s_wind) SDL_ResumeAudioStreamDevice(s_wind);
    int fr = flaps[0].pcm ? flaps[0].rate : creaks[0].pcm ? creaks[0].rate : 0;
    if (fr) {
        SDL_AudioSpec fs = {SDL_AUDIO_S16, 1, fr};
        s_fx = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &fs, NULL, NULL);
        if (s_fx) SDL_ResumeAudioStreamDevice(s_fx);
    }
    ready = s_wind != NULL;
    SDL_Log("[tides] the boat's sounds: wind %s, spray %s, flaps %s, creaks %s", ready ? "on" : "off", splash.pcm ? "on" : "off", flaps[0].pcm ? "on" : "off", creaks[0].pcm ? "on" : "off");
}

// 50 ms more of the loops (wind mid, wind high, spray), each ramped from its last gain to its new one (no zipper noise)
static void feed_wind(float mid, float high, float spray) {
    size_t k = (size_t)(wind_mid.rate * 0.05);
    int16_t out[4096];
    if (k > 4096) k = 4096;
    for (size_t i = 0; i < k; i++) {
        float a = (float)i / (float)k;
        float gm = g_mid + (mid - g_mid) * a, gh = g_high + (high - g_high) * a, gs = g_spray + (spray - g_spray) * a;
        float v = wind_mid.pcm[pos_mid] * gm + wind_high.pcm[pos_high] * gh + (splash.pcm ? splash.pcm[pos_spray] * gs : 0.0f);
        if (splash.pcm && ++pos_spray >= splash.n) pos_spray = 0;
        out[i] = (int16_t)(v < -32768 ? -32768 : v > 32767 ? 32767 : v);
        if (++pos_mid >= wind_mid.n) pos_mid = 0;
        if (++pos_high >= wind_high.n) pos_high = 0;
    }
    g_mid = mid, g_high = high, g_spray = spray;
    SDL_PutAudioStreamData(s_wind, out, (int)(k * sizeof *out));
}

static void play_fx(const Clip *c, float gain) {  // (scaled here: the stream's own gain would change a sound still playing)
    if (!s_fx || !c->pcm || gain <= 0) return;
    int16_t *t = malloc(c->n * sizeof *t);
    if (!t) return;
    for (size_t i = 0; i < c->n; i++) {
        float v = c->pcm[i] * gain;
        t[i] = (int16_t)(v < -32768 ? -32768 : v > 32767 ? 32767 : v);
    }
    SDL_PutAudioStreamData(s_fx, t, (int)(c->n * sizeof *t));
    free(t);
}

void tides_sound_frame(const TidesSoundState *st) {
    if (!tried) open_once();
    if (!ready) return;
    now_s += st->dt;
    bool quiet = !st->active || framepace_menu_ui() || framepace_in_event() || framepace_dialogue_ui() || framepace_loading_ui();
    float vol = g_settings.volume;
    double sp = st->top > 0 ? fmin(1.0, fmax(0.0, fabs(st->speed) / st->top)) : 0.0;
    // the wind: from a whisper at rest to full at top speed, the high pitch coming in over half speed
    float mid = quiet ? 0.0f : (float)(vol * st->wind_gain * (0.08 + 0.92 * pow(sp, 1.3)));
    float high = quiet ? 0.0f : (float)(vol * st->wind_gain * 0.8 * fmax(0.0, (sp - 0.5) / 0.5));
    // the spray: from 30% of top speed, louder as the hull drops (its downward speed up to 1.5 m/s doubles it)
    double drop = fmin(1.0, fmax(0.0, -st->heave / 1.5));
    float spray = quiet ? 0.0f : (float)(vol * st->spray_gain * 0.3 * pow(fmax(0.0, (sp - 0.3) / 0.7), 1.5) * (0.6 + 0.8 * drop));
    int need = (int)(wind_mid.rate * 0.15 * sizeof(int16_t));
    for (int guard = 0; guard < 6 && SDL_GetAudioStreamQueued(s_wind) < need; guard++) feed_wind(mid, high, spray);
    if (quiet) return;
    // the sail: a flap when it fills (the wind catch), and now and then at speed; a creak now and then while moving
    if (st->fill_started) { play_fx(&flaps[(int)(frand() * 3) % 3], (float)(vol * st->sail_gain)); next_flap = now_s + 2.0 + 3.0 * frand(); }
    else if (sp > 0.6 && now_s > next_flap) { play_fx(&flaps[(int)(frand() * 3) % 3], (float)(vol * st->sail_gain * 0.6)); next_flap = now_s + 2.5 + 4.0 * frand(); }
    if ((sp > 0.1 || st->rocking > 0.3) && now_s > next_creak) {
        if (next_creak > 0) play_fx(&creaks[(int)(frand() * 4) % 4], (float)(vol * st->sail_gain * 0.5));
        next_creak = now_s + 3.0 + 5.0 * frand();
    }
}
