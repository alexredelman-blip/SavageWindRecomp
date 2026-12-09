// Tides of the Wild: the helm. Link boards the game's own sail raft and steers it with the left stick.
//
// The raft stays what it is to the game: a floating rigid body in the game's own physics, which Link stands on and is
// carried by. Only its motion is ours. Once per physics step (tides_boat_step, called from rt_phys_tick at the start of
// a world's step, runtime/hle/framepace.c) the raft's body is found in the world's islands by its name, and its
// horizontal velocity and its turn rate about the vertical are set from the helm:
//   - the stick's forward / back is the speed asked for, its left / right the turn rate asked for;
//   - both follow what is asked through a critically damped spring (ease in, ease out; no step in speed or turn rate),
//     with a longer time to coast down than to speed up, so the boat keeps its way when the stick is let go;
//   - sideways slip dies away quickly, so the boat goes where its bow points, with a little drift in a turn;
//   - the velocity set is built from the one set the step before, not from what the body then had, so what the game
//     pushes the raft with between two steps (the wind on its sail, the water's drag) never adds up;
//   - the vertical speed and the roll and pitch rates are left to the game's buoyancy (roll and pitch get a little
//     extra damping), so the raft still rides the water;
//   - a boat held back by something (the shore, a rock) loses the speed it does not have, instead of pushing on.
// With nobody at the helm the same law runs with nothing asked for and the boat coasts to rest. At rest it is moored:
// its velocity is no longer set, only damped, with a pull back to where it came to rest (and to the heading it had), as
// on a short rope. A set velocity would make the raft deaf to everything that pushes it, and Link wading into it would
// walk straight through; moored, it gives way like any floating thing and still does not drift off on the wind.
//
// The helm (tides_boat_input, called where keyboard, mouse, gamepad and scripted input have been combined,
// runtime/hle/input.c, so all of them work): on the deck the action button takes the helm; at the helm the action
// button or the cancel button leaves it. At the helm the left stick and the buttons that would make Link walk, jump,
// crouch or strike are taken out of the game's input. Once per presented frame (tides_boat_frame) Link is held at the
// place on the deck where he took the helm (the player.pos cell, runtime/control_cells.c), only when he has slipped.
//
// The prompt is the game's own. The Tides data mod gives the raft two of the game's action prompts over its deck, "Ride"
// and "Leave", each with a box told apart by its exact numbers (PROMPT_BOX below; the mod's build writes the same). The
// game shows the prompt of a box Link stands in; the helm switches the box that does not apply off in memory (its lower
// corner goes far above its upper one), so the deck offers "Ride" until Link has the helm and "Leave" while he has it.
// The button itself never reaches the game on the deck: the helm answers it. Without the data mod there is no prompt
// and the button works the same.
//
// The body's layout (hkpWorld, hkpSimulationIsland, hkpEntity and its motion) was read from the running game's memory
// with the control endpoint's `mem` commands (1.9.0). Every pointer is read through control_mem_peek and checked.
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "control.h"
#include "control_cells.h"
#include "control_mem.h"
#include "framepace.h"
#include "game_sites.h"
#include "hle.h"
#include "mods.h"
#include "pc_cursor.h"
#include "rt.h"
#include "tides_boat.h"

// ---- the physics world's layout (1.9.0)
#define WORLD_ACTIVE 0x40     // hkpWorld: array of active islands {pointer, u32 count}
#define WORLD_INACTIVE 0x50   // hkpWorld: array of sleeping islands
#define ISLAND_WORLD 0x20     // hkpSimulationIsland: its world
#define ISLAND_ENTITIES 0x60  // hkpSimulationIsland: array of bodies
#define BODY_WORLD 0x10       // hkpEntity: its world
#define BODY_NAME 0xb0        // hkpEntity: its name (bit 0 of the pointer is a flag)
#define BODY_ISLAND 0x128     // hkpEntity: its island
#define BODY_SLEEP_COUNT 0x15d  // hkpEntity's motion + 0xd: steps counted towards sleep (framepace.c, deactivation)
#define BODY_ROT 0x170        // the motion's transform: three columns of 4 floats
#define BODY_POS 0x1a0        // ... and the translation
#define BODY_MASS_INV 0x22c   // 1 / mass (0: not a moving body)
#define BODY_LIN_VEL 0x230
#define BODY_ANG_VEL 0x240
#define MAX_ISLANDS 4096
#define MAX_BODIES 4096

// A body's name is its rigid body's in the actor's physics file, and the raft's is just "Body", as many others'. The sail's
// ("BodySail") is its own, and the sail is fixed to its raft, which puts the two in one island, the mast a step from the
// raft's centre: the raft is the moving "Body" with a "BodySail" of its island within SAIL_REACH (the nearest to Link
// when the world holds more than one). An island alone is not enough: bodies that float share one.
static const char RAFT_NAME[] = "Body", SAIL_NAME[] = "BodySail";
#define SAIL_REACH 3.0f
#define MAX_SAILS 16

// ---- the feel: every number of the helm in one place, each changeable while the game runs (`boat <name> <value>`,
// `boat feel` lists them), so tuning by feel needs no rebuild. The boat is not fast and should not be: about a horse's
// gallop at the top, reached with a quick surge (about 80 % of a change of speed after 1.5 x accel_time, 95 % after
// 2.4 x, 99 % after 3.3 x).
typedef struct {
    double top_speed;     // m/s at full stick forward
    double reverse_speed; // m/s at full stick back
    double accel_time;    // s: spring time speeding up
    double coast_time;    // s: spring time with the stick let go (the drag of a boat left to itself)
    double brake_time;    // s: spring time when the stick asks against the way the boat goes
    double turn_rate;     // degrees per second at full stick
    double turn_time;     // s: spring time of the turn rate
    double turn_at_rest;  // share of the turn rate left when the boat does not move
    double turn_full_at;  // m/s from which the whole turn rate is there
    double slip_time;     // s: sideways slip falls to 1/e in this time
    double level_time;    // s: extra roll and pitch damping, 1/e time (0: none)
    double blocked_slack; // m/s the speed kept may be above the speed the body really has
    double deck_x, deck_z, deck_up, deck_down;  // the deck: half widths, and how far above / below the body's centre
    double bow[3];        // the bow's direction in the body's own axes (the raft's logs lie along x, its sail across it)
    double moor_damp;     // s: moored, the raft's own velocity falls to 1/e in this time
    double moor_pull;     // 1/s^2: moored, the pull back to its place for each metre away
    double moor_max;      // m/s^2: the most that pull gets
    double pin_slack;     // m Link may slip from his helm spot before he is put back
    double helm[3];       // the helm spot in the body's own axes (the King of Red Lions: the stern platform by the tiller)
    double cam_follow;    // share of the boat's turning the camera turns with it (0: the game's camera alone, 1: all of it)
    double fov_kick;      // degrees: the field of view widens by this at top speed (BFS 2 "widen a few degrees as the sail
                          // fills and speed builds, ease back when slowing"; by the speed's share from 2 m/s, squared)
    double fov_fill;      // degrees more while the sail fills (the wind catch's pulse)
    double fov_time;      // s: how fast the field of view follows (it eases in and back)
    double cam_lag;       // s: the camera trails the bow's turning on a critically damped spring (BFS 6 "slight springy
                          // lag"; in a steady turn it trails by about cam_lag x the turn rate, then catches up); 0: exact
    double cam_low;       // degrees (the pitch cell: positive looks down): under way the camera eases toward it (BFS 1:
                          // "close to the waterline ... a little upward tilt": below zero, the eye drops below Link's head)
    double cam_low_time;  // s: how slowly it eases there at top speed (0: off); the right stick still moves it
    double cam_shake;     // degrees: at full sail the low camera's pitch wobbles this much, smoothly (BFS 6: "tiny shake at
                          // full sail, never jittery"; two slow waves, 0.9 and 1.7 Hz, scaled by the speed squared)
    // riding the swell (BOAT_FEEL_SPEC, 5 Dec items 1 and 5): with a wave set loaded (SAVAGEWIND_TIDES_WAVES)
    double ride;          // 0: the game's buoyancy alone (as before), 1: the body follows the waves the screen shows
    double ride_rest;     // m: the body centre's height at rest on still water. Not a number (the default): the sea's
                          // level + RIDE_REST_OVER (measured at the 245 m sea: 245.008); `boat ride_rest <m>` sets it
                          // outright, `boat ride_rest auto` gives it back to the sea's level (ride_rest_now)
    double ride_sink;     // m: sit the boat this much deeper than ride_rest (the Director: "about 8 inches deeper")
    double ride_time_y;   // s: the height follows the water with this time (lag)
    double ride_time_r;   // s: roll and pitch follow the water's tilt with this time
    double ride_span_x;   // m: where the water's height is read, ahead of and behind the centre
    double ride_span_z;   // m: ... and to each side
    double ride_tilt;     // share of the water's tilt the hull takes (1: all; less: the hull bridges the short waves)
    double ride_lean;     // degrees of lean into a turn per m/s2 of the turn's sideways pull (speed x turn rate; BFS 5)
    double ride_lean_max; // degrees: at most
    double ride_lift;     // degrees: the bow lifts this much at top speed (BFS 5: "bow lifting a little at speed")
    double ride_i_time;   // s: the height's steady error (the game's own gravity and buoyancy inside each step: about
                          // 0.13 m low, MEASURED) is trimmed out with this time (0: no trim)
    // the wind our shaders blow the sail, pennant and streamer with (BOAT_FEEL_SPEC 5 Dec item 4). Not the game's own
    // weather wind yet, and it does not push the boat: one steady wind until the wind rune sets it (item 8)
    double wind_deg;      // degrees: the way the wind blows TOWARD, as the heading (0: along +z, 90: along +x)
    double wind_speed;    // m/s
    double wind_world;    // 1: the game's own world wind is set to it every frame (P2 probe: grass, flags, the glider)
    double prompt_deck;   // 1: the Ride prompt only while Link stands on the deck (the data's box reaches 2.2 m out into
                          // the water; a swimmer beside the boat was once shown it); 0 (default): the data's box (W3_NOTES 71:
                          // not seen again at 1.2 to 2.6 m off the middle)
    double wind_turn_time;  // s: a new wind turns in over about three times this (D-204 ruling 3: "builds over about a second")
    double wind_rune;     // 1: a stand-in for the Slate's wind rune (not offered yet, W3_NOTES 54.6): at the helm, D-pad up
                          // turns the wind to where the camera looks (any of 360 degrees), the world's with it, with a gust
    double wind_effect;   // BFS 8, the wind matters: top speed x (1 - wind_effect x (1 - cos of the angle between the
                          // bow and the way the wind blows) / 2): with it behind, all of it; across, less; into it, least
    // the wind catch (BFS 4: "when the sail fills, a short surge, sail snaps taut ... and a slight camera push"): when the
    // stick asks for most of top speed from slow, a pulse falling from 1 to 0 over fill_time
    double fill_time;     // s (0: off)
    double fill_surge;    // share of top speed added to what the stick asks, times the pulse squared (capped at 1.1 x)
    double fill_kick;     // m/s2: the speed's rate at the moment the sail fills (the spring starts at rest otherwise: no punch)
    double swim;          // 1: Link swimming in the sea rides the shaders' swell (BFS 6, the renderer lifts him), 0: off
    double swim_lo, swim_top; // m below and above the sea's level (tides_sea_level) his position may be to count as swimming (the
                              // game keeps a swimmer's about 0.02 m under it, MEASURED at the 245 m sea)
    double swim_tilt;     // share of the swell's slope he tilts with
    double snd_wind;      // the wind rush's level (0: off; BFS 7, runtime/tides_sound.c: BotW's own field wind)
    double snd_sail;      // the sail's flaps and creaks' level (0: off; the sail raft's own sounds)
    double snd_spray;     // the spray's level (0: off; a churn under the wind at speed, louder as the hull drops)
    double cam_push;      // m: the camera eased this far toward Link at the pulse's height (default 0: the game holds its orbit
                          // distance, so the push only flickered a few cm a frame: MEASURED, spike W3_NOTES 57)
    // Link seated at the helm (BOAT_FEEL_SPEC 5 Dec item 3; a stand-in pose made by the renderer, tides_boat.h TidesSeat)
    double seat;          // 1 on, 0 off (he stands, as before)
    double seat_x, seat_y; // m: his Waist joint's place in the body's axes (the stern sheets' top is 0.35 up, the floor
                           // boards' 0.10: at 0.57 with the hips at 100 and the knees at 70 his soles rest on the boards,
                           // worked out on his leg mesh against the hull's, 8 Dec)
    double seat_hip;      // degrees: the thighs swung forward from hanging (90: level)
    double seat_knee;     // degrees: the knees bent back from straight
    double seat_lean;     // degrees: his upper body leans into a turn this much at full rudder (plan AN-N01: the spine, max 18)
    double seat_arm;      // degrees: his upper arms swung forward from where the game's animation has them
    double seat_elbow;    // degrees: his elbows bent further (with seat_arm: the hands rest toward his knees)
    // (the Director's fix list 6 Dec item 5) at the helm Link faces the bow, so his arrow on the minimap and the map
    // screen follows the boat's heading: which of his facing fields are kept on the bow (bits: 1 his yaw, 2 his matrices;
    // 0: none, as before; face_link below)
    double face_bow;
    // (ACCEPTANCE_GATES G08, the PERF unit) the sea haze and the islands' draw-distance cutoff (the haze section below).
    // Both 0 = none: the game's own air and draw distances alone, as before. Set by the mod's romfs/Tides/Haze.txt,
    // SAVAGEWIND_TIDES_HAZE, `set` / `get haze_density | cutoff_m | cutoff_fade_m`, or as feel keys.
    double haze_density;  // 1/m: the share of what is seen through d metres of air that is haze is 1 - e^(-density x d)
    double cutoff_m;      // m from the camera: past it nothing of the world is shown (0: no cutoff of ours)
    double cutoff_fade;   // m: what is shown fades out over this distance before the cutoff
    double haze_tone;     // the haze's colour as a share of the low sky's (1: the sky's own; under 1: nearer the far sea's)
} Feel;
static Feel feel = {
    .top_speed = 12.0, .reverse_speed = 3.0, .accel_time = 1.1, .coast_time = 2.6, .brake_time = 1.2,
    .turn_rate = 36.0, .turn_time = 0.45, .turn_at_rest = 0.4, .turn_full_at = 4.0,
    .slip_time = 0.25, .level_time = 0.6, .blocked_slack = 2.0,
    .deck_x = 1.95, .deck_z = 0.80, .deck_up = 2.0, .deck_down = 0.15,
    .bow = {1, 0, 0}, .moor_damp = 0.5, .moor_pull = 2.0, .moor_max = 1.5, .pin_slack = 0.12, .helm = {-1.30, 0.40, 0.0}, .cam_follow = 1.0, .cam_lag = 0.3, .fov_kick = 6.0, .fov_fill = 2.0, .fov_time = 0.8, .cam_low = -4.0, .cam_low_time = 2.5, .cam_shake = 0.6,
    .ride = 1.0, .ride_rest = NAN, .ride_sink = 0.0, .ride_time_y = 0.25, .ride_time_r = 0.35, .ride_span_x = 1.6,
    .ride_span_z = 0.55, .ride_tilt = 0.8, .ride_i_time = 1.5, .ride_lean = 0.5, .ride_lean_max = 4.5, .ride_lift = 2.5, .wind_deg = 60.0, .wind_speed = 5.0, .wind_world = 0.0, .wind_rune = 1.0, .wind_turn_time = 0.35, .prompt_deck = 0.0, .wind_effect = 0.35, .fill_time = 1.0, .fill_surge = 0.6, .fill_kick = 6.0, .cam_push = 0.0, .swim = 1.0, .swim_lo = 2.5, .swim_top = 0.15, .swim_tilt = 0.6, .snd_wind = 2.0, .snd_sail = 0.8, .snd_spray = 1.0,
    .seat = 1.0, .seat_x = -1.00, .seat_y = 0.57, .seat_hip = 100.0, .seat_knee = 70.0, .seat_lean = 10.0, .seat_arm = 30.0, .seat_elbow = 40.0,
    .face_bow = 3.0,
    .cutoff_fade = 200.0, .haze_tone = 0.65,
};

// ---- the sea's level (m): ONE number for everything here that stands on the sea (the boat's rest height, the swimmer's
// swell, `boat eyewater`). The mod names it in romfs/Tides/SeaLevel.txt (one number, e.g. 93.72: the build's own sea);
// SAVAGEWIND_TIDES_SEA_LEVEL overrides; `set sea_level <m>` changes it while playing (`get sea_level`). Without a file
// it is 245 (D-206: the sea of the first playtest's overlays, which carry no file and behave as before). Read once, at
// the first use after the mods are known (asked before that, e.g. over the socket at the start screen, it answers from
// the environment or the default and reads again later), and again after a reset. The sea the screen shows is the mod's own water data,
// not this number: our sea shaders add their swell to the game's water height and hold no level of their own.
#define SEA_LEVEL_DEFAULT 245.0
#define SEA_LEVEL_MIN (-1000.0)
#define SEA_LEVEL_MAX 10000.0
#define RIDE_REST_OVER 0.008          // m: the raft's body centre over the still sea at rest (MEASURED: 245.008 at 245)
static _Atomic uint64_t g_sea_bits;   // the level as a double's bits
static _Atomic int g_sea_known;       // 0: not read yet
double tides_sea_level(void) {
    double v;
    if (!atomic_load_explicit(&g_sea_known, memory_order_acquire)) {
        char host[1024];
        const char *e = getenv("SAVAGEWIND_TIDES_SEA_LEVEL"), *from = "the default";
        bool got = false;
        v = SEA_LEVEL_DEFAULT;
        bool mods = mods_session_started();
        if (e && *e) { char *end; v = strtod(e, &end); got = end != e; from = "SAVAGEWIND_TIDES_SEA_LEVEL"; }
        else if (mods && mods_find_file("", "Tides/SeaLevel.txt", host, sizeof host, NULL, 0)) {
            FILE *f = fopen(host, "r");
            got = f && fscanf(f, "%lf", &v) == 1;
            if (f) fclose(f);
            from = "the mod's Tides/SeaLevel.txt";
        } else got = true;
        if (!got || !(v >= SEA_LEVEL_MIN && v <= SEA_LEVEL_MAX)) {
            LOG("[boat] sea level: %s holds no level from %g to %g m: %g m is used\n", from, SEA_LEVEL_MIN, SEA_LEVEL_MAX, SEA_LEVEL_DEFAULT);
            v = SEA_LEVEL_DEFAULT;
        }
        if (!mods) return v;   // (no session yet: not kept)
        uint64_t b; memcpy(&b, &v, 8);
        atomic_store_explicit(&g_sea_bits, b, memory_order_relaxed);   // (two threads may get here at once: the same number)
        if (!atomic_exchange_explicit(&g_sea_known, 1, memory_order_release)) LOG("[boat] sea level: %g m (%s)\n", v, from);
        return v;
    }
    uint64_t b = atomic_load_explicit(&g_sea_bits, memory_order_relaxed);
    memcpy(&v, &b, 8);
    return v;
}
static void sea_level_set(double v) {
    uint64_t b; memcpy(&b, &v, 8);
    atomic_store_explicit(&g_sea_bits, b, memory_order_relaxed);
    atomic_store_explicit(&g_sea_known, 1, memory_order_release);
}

// ---- the sea haze and the far cutoff (ACCEPTANCE_GATES G08). The numbers live in `feel` (haze_density, cutoff_m,
// cutoff_fade); the picture is made by the renderer in the game's own distance blur pass (nvn/vulkan/exec.c
// tides_haze_source), and the far models and the distant trees stop at the cutoff by the game's own distances
// (draw_distance.c). The mod sets them in romfs/Tides/Haze.txt: lines `density <1/m>`, `cutoff <m>`, `fade <m>`,
// `tone <share>` (any of them; or two bare numbers, the density and the cutoff).
// SAVAGEWIND_TIDES_HAZE=<density>,<cutoff>[,<fade>[,<tone>]] overrides the file. Without either: none (0, 0), as before. Read once at the first use and again after a reset (a `set` holds
// until then).
#define HAZE_DENSITY_MAX 0.01     // 1/m (at 0.01 the air is opaque at 500 m)
#define HAZE_CUTOFF_MAX 1e6       // m
static bool haze_values_ok(double d, double c, double f, double t) {
    return d >= 0 && d <= HAZE_DENSITY_MAX && c >= 0 && c <= HAZE_CUTOFF_MAX && f >= 1 && f <= 5000 && t >= 0.2 && t <= 1.5;
}
static _Atomic int g_haze_known;
static _Atomic uint32_t g_cam_sin_bits, g_cam_cos_bits = 0x3f800000u;  // the camera's pitch (its sine and cosine, float bits)
bool control_camera_view(float view[12]);  // the world camera's view matrix (the backend; false: none)
static void haze_load(void) {
    if (atomic_load_explicit(&g_haze_known, memory_order_acquire) || !mods_session_started()) return;  // (no session yet: later)
    double d = 0, c = 0, f = 200.0, t = 0.65;
    const char *e = getenv("SAVAGEWIND_TIDES_HAZE"), *from = NULL;
    char host[1024];
    if (e && *e) {
        from = sscanf(e, "%lf,%lf,%lf,%lf", &d, &c, &f, &t) >= 2 ? "SAVAGEWIND_TIDES_HAZE" : NULL;
        if (!from) LOG("[tides haze] SAVAGEWIND_TIDES_HAZE is not <density>,<cutoff>[,<fade>[,<tone>]]: no haze, no cutoff\n");
    } else if (mods_find_file("", "Tides/Haze.txt", host, sizeof host, NULL, 0)) {
        FILE *fp = fopen(host, "r");
        char line[160];
        int bare = 0;
        while (fp && fgets(line, sizeof line, fp)) {
            double v, w;
            if (sscanf(line, " density %lf", &v) == 1) d = v;
            else if (sscanf(line, " cutoff %lf", &v) == 1) c = v;
            else if (sscanf(line, " fade %lf", &v) == 1) f = v;
            else if (sscanf(line, " tone %lf", &v) == 1) t = v;
            else if (!bare && sscanf(line, " %lf %lf", &v, &w) == 2) d = v, c = w, bare = 1;
        }
        if (fp) fclose(fp);
        from = "the mod's Tides/Haze.txt";
    }
    if (from && !haze_values_ok(d, c, f, t)) {
        LOG("[tides haze] %s: density %g, cutoff %g, fade %g, tone %g are not all in range (0 to %g per m, 0 to %g m, 1 to 5000 m, "
            "0.2 to 1.5): no haze, no cutoff\n", from, d, c, f, t, HAZE_DENSITY_MAX, HAZE_CUTOFF_MAX);
        from = NULL;
    }
    if (!atomic_exchange_explicit(&g_haze_known, 1, memory_order_acq_rel) && from) {
        feel.haze_density = d, feel.cutoff_m = c, feel.cutoff_fade = f, feel.haze_tone = t;
        LOG("[tides haze] density %g per m, cutoff %g m, fade %g m, tone %g (%s)\n", d, c, f, t, from);
    }
}
bool tides_haze_on(void) { haze_load(); return feel.haze_density > 0 || feel.cutoff_m > 0; }
double tides_cutoff_m(void) { haze_load(); return feel.cutoff_m; }
// Once a frame: the camera's pitch for the haze's shader (where the horizon is on the screen). The last finished frame's
// view matrix when the renderer has one (its third row is the way the camera looks, reversed), else the stored camera
static void haze_frame(void) {
    if (!tides_haze_on()) return;
    float v[12], s = 0;
    double eye[3], tgt[3];
    bool ok = false;
    if (control_camera_view(v)) s = -v[9], ok = true;
    else if (control_cell_get(&control_cell_camera_eye, eye) && control_cell_get(&control_cell_camera_target, tgt)) {
        double dx = tgt[0] - eye[0], dy = tgt[1] - eye[1], dz = tgt[2] - eye[2], l = sqrt(dx * dx + dy * dy + dz * dz);
        if (l > 1e-6) s = (float)(dy / l), ok = true;
    }
    if (!ok || !isfinite(s)) return;
    s = s > 0.999f ? 0.999f : s < -0.999f ? -0.999f : s;
    float c = sqrtf(1.0f - s * s);
    uint32_t sb, cb; memcpy(&sb, &s, 4); memcpy(&cb, &c, 4);
    atomic_store_explicit(&g_cam_sin_bits, sb, memory_order_relaxed); atomic_store_explicit(&g_cam_cos_bits, cb, memory_order_relaxed);
}

static double ride_rest_now(void) { return isfinite(feel.ride_rest) ? feel.ride_rest : tides_sea_level() + RIDE_REST_OVER; }

// ---- state
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;  // guards everything below that is not atomic
static uint64_t g_body, g_world;        // the raft's body and its world (0: not found)
// the search for the raft (find_raft)
#define SEARCH_BODIES 48
#define SEARCH_PAUSE 30   // steps between two passes
#define SEARCH_WORLDS 8
typedef struct { uint64_t world; int list; uint32_t island; int pause; uint64_t best; double best_d; } Search;
static Search searches[SEARCH_WORLDS];
static double g_speed, g_speed_vel;     // the speed kept (m/s along the bow) and its spring's rate
static double g_fill, g_want_prev;      // the wind catch's pulse (1 .. 0), and what the stick asked last step
static int g_wind_set_n;                // how often the wind rune's stand-in has turned the wind (reported)
static double g_turn, g_turn_vel;       // the turn rate kept (rad/s about +y) and its spring's rate
static double g_set_x, g_set_z;         // the level velocity set in the last step (world axes)
static bool g_moored;                   // at rest with nobody at the helm
static double g_moor[3];                // where it is moored: x, z, heading (rad)
static struct { float pos[3], rot[3][4], vel[3], ang[3]; bool ok; uint64_t steps; } pose;  // the body before our write
static struct { uint64_t n, flips; double max_dv, max_dw, max_tilt, max_w, max_v; float last_w, last_v, last_dw; } stats;
static double g_sail = 1.0;             // the sail: 0 down .. 1 fully up (P1: always up; the stick is the thrust)
static _Atomic bool helm;               // Link is at the helm
static _Atomic int32_t in_x, in_y;      // the left stick at the helm (-32767..32767)
static double helm_local[3];            // Link's helm spot in the body's axes
static bool prev_a, prev_b;
static uint64_t toggled_ns;
static uint64_t pins;
static _Atomic bool helm_paused;        // at the helm, but the game is not in play (a menu, an event, a dialogue): no steering

// ---- for our shaders (tides_shader_block): two copies, the reader takes the one last finished
static float g_block[2][24];           // (floats 0..20 are the boat's; the rest is filled as it is read: the haze, below)
static _Atomic int g_block_cur;
static _Atomic uint32_t g_clock_bits;  // the sea's wave clock as last noted by the renderer (float bits)
#define TRAIL_EVERY 0.5                // s of game time between two samples of the wake's path
#define TRAIL_N 16
static struct { float x, z; } trail[TRAIL_N];
static int trail_n, trail_i;           // samples kept, the next slot
static double trail_t;                 // time since the last sample

static _Atomic uint64_t g_clock_ns;    // when the renderer last noted the clock (riding the swell, below)
void tides_note_clock(float clock) {
    uint32_t b; memcpy(&b, &clock, 4);
    if (atomic_exchange_explicit(&g_clock_bits, b, memory_order_relaxed) != b) atomic_store_explicit(&g_clock_ns, plat_now_ns(), memory_order_relaxed);
}
static float clock_now(void) {
    uint32_t b = atomic_load_explicit(&g_clock_bits, memory_order_relaxed); float c; memcpy(&c, &b, 4); return c;
}
void tides_shader_block(float out[32]) {
    memcpy(out, g_block[atomic_load_explicit(&g_block_cur, memory_order_acquire)], 21 * sizeof(float));
    haze_load();
    uint32_t sb = atomic_load_explicit(&g_cam_sin_bits, memory_order_relaxed), cb = atomic_load_explicit(&g_cam_cos_bits, memory_order_relaxed);
    out[21] = (float)feel.haze_density, out[22] = (float)feel.cutoff_m;
    out[23] = out[24] = out[25] = out[26] = out[27] = 0;   // (the renderer's: tides_boat.h)
    memcpy(&out[28], &sb, 4); memcpy(&out[29], &cb, 4);
    out[30] = (float)feel.cutoff_fade, out[31] = (float)feel.haze_tone;
}
static void publish(const float b[24]) {
    int n = 1 - atomic_load_explicit(&g_block_cur, memory_order_relaxed);
    memcpy(g_block[n], b, 24 * sizeof(float));
    atomic_store_explicit(&g_block_cur, n, memory_order_release);
}
// The wake's path: the body centre every TRAIL_EVERY s; `back` samples ago (the oldest kept, or now, when there are fewer)
static void trail_note(const float pos[3], double dt) {
    trail_t += dt;
    if (trail_n && trail_t < TRAIL_EVERY) return;
    trail_t = 0;
    trail[trail_i].x = pos[0]; trail[trail_i].z = pos[2];
    trail_i = (trail_i + 1) % TRAIL_N; if (trail_n < TRAIL_N) trail_n++;
}
static void trail_at(int back, const float pos[3], float *x, float *z) {
    if (!trail_n) { *x = pos[0]; *z = pos[2]; return; }
    if (back > trail_n) back = trail_n;
    int k = (trail_i - back + TRAIL_N) % TRAIL_N;
    *x = trail[k].x; *z = trail[k].z;
}

// ---- riding the swell (BOAT_FEEL_SPEC 5 Dec, items 1 and 5). The sea's vertex shaders move the water by a sum of
// peaked waves (the spike's w4_swell_glsl.py, vs_lines): for each wave h += a S (e^(K (sin ph - 1)) - E), with
// ph = k (dx x + dz z) - w t + phase, t = the clock (cb4[37][0], noted by the renderer) x ts. The same set, written out
// by the spike's tools (w4_waves.py) into the file SAVAGEWIND_TIDES_WAVES names, gives the water's height under the
// hull here, so the body can follow the waves the screen shows. Without the file the boat rides as before.
//   ts <clock to seconds>
//   sink <m>                (optional: feel.ride_sink, the boat this much deeper; our sea shader keeps the water out of the hull)
//   peak <K> <S> <E>
//   wave <length m> <amplitude m> <direction degrees from +x toward +z> <phase>   (one line per wave, at most 16)
#define MAX_WAVES 16
static struct { int n; double ts, K, S, E, k[MAX_WAVES], w[MAX_WAVES], a[MAX_WAVES], dx[MAX_WAVES], dz[MAX_WAVES], ph[MAX_WAVES]; } waves;
static double g_ride_h;                // the water's height under the hull at the last step (m over still water)
static bool g_riding;                  // the last step followed the waves
static double g_ride_lean_deg;          // the lean into a turn the ride aims at now (degrees; reported)
static double g_ride_i;                // the height's trim (m/s), integrated from its error (feel.ride_i_time)
// The sea's swell fades in shallow water as the shaders draw it (kk = smoothstep(1 m, 8 m, depth)); the same factor
// per 4 m cell of the map, from the terrain's height (the spike's w4_depth.py, from the player's own dump: it stays in
// the build folder), names SAVAGEWIND_TIDES_DEPTH: "TDK1", u32 nx, u32 nz, f32 cell, f32 x0, f32 z0, then nx * nz bytes
// (0..255 = 0..1), row by row along z. Without it the swell counts in full everywhere.
static struct { uint32_t nx, nz; float cell, x0, z0; uint8_t *k; } depthk;
static void depth_load(void) {
    static bool done;
    if (done) return;
    done = true;
    const char *path = getenv("SAVAGEWIND_TIDES_DEPTH");
    FILE *f = path && *path ? fopen(path, "rb") : NULL;
    if (!f) return;
    char magic[4]; uint32_t nx = 0, nz = 0; float h[3];
    if (fread(magic, 1, 4, f) == 4 && !memcmp(magic, "TDK1", 4) && fread(&nx, 4, 1, f) == 1 && fread(&nz, 4, 1, f) == 1 &&
        fread(h, 4, 3, f) == 3 && nx && nz && nx <= 8192 && nz <= 8192 && h[0] > 0) {
        uint8_t *k = malloc((size_t)nx * nz);
        if (k && fread(k, 1, (size_t)nx * nz, f) == (size_t)nx * nz) {
            depthk.nx = nx; depthk.nz = nz; depthk.cell = h[0]; depthk.x0 = h[1]; depthk.z0 = h[2]; depthk.k = k;
            LOG("[boat] depth: %ux%u cells of %.1f m from %s\n", nx, nz, h[0], path);
        } else free(k);
    }
    fclose(f);
}
static double depth_k(double x, double z) {  // bilinear; 1 off the grid or without it
    if (!depthk.k) return 1.0;
    double fx = (x - depthk.x0) / depthk.cell - 0.5, fz = (z - depthk.z0) / depthk.cell - 0.5;
    if (fx < 0 || fz < 0 || fx >= depthk.nx - 1 || fz >= depthk.nz - 1) return 1.0;
    uint32_t i = (uint32_t)fx, j = (uint32_t)fz; double u = fx - i, v = fz - j;
    const uint8_t *r0 = depthk.k + (size_t)j * depthk.nx + i, *r1 = r0 + depthk.nx;
    return ((r0[0] * (1 - u) + r0[1] * u) * (1 - v) + (r1[0] * (1 - u) + r1[1] * u) * v) / 255.0;
}
static void waves_load(void) {
    static bool done;
    if (done) return;
    done = true;
    const char *path = getenv("SAVAGEWIND_TIDES_WAVES");
    FILE *f = path && *path ? fopen(path, "r") : NULL;
    if (!f) { if (path && *path) LOG("[boat] waves: %s could not be read: the boat rides on the game's buoyancy\n", path); return; }
    char line[256];
    waves.ts = 2.0; waves.K = 0; waves.S = 1; waves.E = 0;
    while (fgets(line, sizeof line, f)) {
        double L, A, deg, ph, sink;
        if (sscanf(line, "ts %lf", &waves.ts) == 1) continue;
        if (sscanf(line, "sink %lf", &sink) == 1 && isfinite(sink) && fabs(sink) < 1.0) { feel.ride_sink = sink; continue; }
        if (sscanf(line, "peak %lf %lf %lf", &waves.K, &waves.S, &waves.E) == 3) continue;
        if (waves.n < MAX_WAVES && sscanf(line, "wave %lf %lf %lf %lf", &L, &A, &deg, &ph) == 4 && L > 0.5) {
            int i = waves.n++;
            waves.k[i] = 6.283185307179586 / L; waves.w[i] = sqrt(9.81 * waves.k[i]); waves.a[i] = A;
            waves.dx[i] = cos(deg * 0.017453292519943295); waves.dz[i] = sin(deg * 0.017453292519943295); waves.ph[i] = ph;
        }
    }
    fclose(f);
    LOG("[boat] waves: %d from %s (ts %.3f, peak %.3f)\n", waves.n, path, waves.ts, waves.K);
}
// The waves' time in seconds: the clock as last noted, carried on at its rate (0.5 a second, MEASURED) while the sea is
// out of view; < 0 when there is no clock at all
static double wave_time(void) {
    float c = clock_now();
    uint64_t at = atomic_load_explicit(&g_clock_ns, memory_order_relaxed);
    if (!at || c == 0.0f) return -1;
    double since = (double)(plat_now_ns() - at) * 1e-9;
    if (since > 10.0) since = 10.0;
    return (c + 0.5 * since) * waves.ts;
}
static double wave_h(double x, double z, double t) {
    double h = 0;
    for (int i = 0; i < waves.n; i++) {
        double ph = waves.k[i] * (waves.dx[i] * x + waves.dz[i] * z) - waves.w[i] * t + waves.ph[i];
        h += waves.K > 0 ? waves.a[i] * waves.S * (exp(waves.K * (sin(ph) - 1.0)) - waves.E) : waves.a[i] * sin(ph);
    }
    return h * depth_k(x, z);  // (the shaders' kk: less swell over shallow ground)
}
// The water under the hull: its height averaged over the centre (twice), bow, stern and both sides, and its slope along
// the bow (s_x) and across (s_z, toward the side (bz, -bx))
static double hull_water(double x, double z, double bx, double bz, double t, double *s_x, double *s_z) {
    double sx = feel.ride_span_x, sz = feel.ride_span_z;
    double hc = wave_h(x, z, t), hb = wave_h(x + bx * sx, z + bz * sx, t), hs = wave_h(x - bx * sx, z - bz * sx, t);
    double hp = wave_h(x + bz * sz, z - bx * sz, t), hq = wave_h(x - bz * sz, z + bx * sz, t);
    *s_x = (hb - hs) / (2 * sx); *s_z = (hp - hq) / (2 * sz);
    return (2 * hc + hb + hs + hp + hq) / 6.0;
}

// The prompts' boxes: lower corner, upper corner (the raft's own axes), as the data mod writes them
#define PROMPT_OFF 1000.0f       // a lower corner's height that switches its box off
#define PROMPT_MAX_AT 0x28       // where the game keeps a box's upper corner, from its lower one (read from memory, 1.9.0)
static const float PROMPT_BOX[2][2][3] = {
    {{-2.7031f, -0.5117f, -2.2031f}, {2.7031f, 2.0117f, 2.2031f}},  // Ride
    {{-2.7047f, -0.5133f, -2.2047f}, {2.7047f, 2.0133f, 2.2047f}},  // Leave
};
static struct {
    uint64_t body;        // the raft the boxes were looked for
    int state;            // 0 to look for Ride's box, 1 looking, 2 to look for Leave's, 3 looking, 4 done
    uint64_t at[2];       // where each box's lower corner is (0: not found)
    uint64_t wait_until;  // no new search before this (ns)
    int tries;            // searches that found nothing (no data mod: give up after a few)
} prompt;

#define BIT_A 0
#define BIT_B 1
#define BIT_X 2
#define BIT_Y 3
#define BIT_LSTICK 4
#define BIT_UP 13     // (the D-pad: nn::hid, as runtime/control_input.c names them)

RT_ON_RESET(tides_boat_reset) {
    pthread_mutex_lock(&lock);
    g_body = g_world = 0; memset(searches, 0, sizeof searches); g_speed = g_speed_vel = g_turn = g_turn_vel = g_set_x = g_set_z = 0; g_moored = false;
    memset(&pose, 0, sizeof pose); memset(&stats, 0, sizeof stats);
    pthread_mutex_unlock(&lock);
    memset(&prompt, 0, sizeof prompt);
    atomic_store(&helm, false);
    atomic_store(&g_sea_known, 0);   // (the next session's mods may name another sea: read again)
    atomic_store(&g_haze_known, 0);
}

// A critically damped spring towards target (time: about 95 % of a change after 2.4 x time)
static double spring(double cur, double target, double *rate, double time, double dt) {
    if (time < 1e-3) { *rate = 0; return target; }
    double omega = 2.0 / time, x = omega * dt;
    double e = 1.0 / (1.0 + x + 0.48 * x * x + 0.235 * x * x * x);
    double change = cur - target, t = (*rate + omega * change) * dt;
    *rate = (*rate - omega * t) * e;
    return target + (change + t) * e;
}

static bool peek64(uint64_t a, uint64_t *v) { return control_mem_peek(a, v, 8); }
static bool named(uint64_t body, uint64_t world, const char *want, size_t size) {  // (size counts the closing 0: the whole name)
    uint64_t w = 0, name = 0;
    char s[16] = {0};
    float minv = 0;
    return size <= sizeof s && peek64(body + BODY_WORLD, &w) && w == world && peek64(body + BODY_NAME, &name) &&
           (name &= ~1ull) > 0x10000 && control_mem_peek(name, s, size) && !memcmp(s, want, size) &&
           control_mem_peek(body + BODY_MASS_INV, &minv, 4) && minv > 0;
}
static bool is_raft(uint64_t body, uint64_t world) { return named(body, world, RAFT_NAME, sizeof RAFT_NAME); }
static bool array(uint64_t at, uint64_t *data, uint32_t *count, uint32_t max) {
    return peek64(at, data) && control_mem_peek(at + 8, count, 4) && *count <= max && (*count == 0 || *data > 0x10000);
}
// Is the body kept still one of the world's bodies (its island lists it and the world lists its island)?
static bool still_there(uint64_t body, uint64_t world) {
    uint64_t isl = 0, w = 0, data = 0, e = 0;
    uint32_t n = 0;
    if (!peek64(body + BODY_ISLAND, &isl) || isl < 0x10000 || !peek64(isl + ISLAND_WORLD, &w) || w != world) return false;
    if (!array(isl + ISLAND_ENTITIES, &data, &n, MAX_BODIES)) return false;
    for (uint32_t i = 0; i < n; i++)
        if (peek64(data + 8ull * i, &e) && e == body) return is_raft(body, world);
    return false;
}
// The search for the raft goes through a world's islands a few at a time, SEARCH_BODIES bodies a step at most (a
// town holds thousands of bodies, and a whole pass in one step showed in the frame times there); a pass that found
// nothing is followed by a pause. One search state for each world the game steps.

// One step of the search. Returns the raft's body when a pass has ended and found one, else 0.
static uint64_t find_raft(uint64_t world) {
    static const int lists[] = {WORLD_ACTIVE, WORLD_INACTIVE};
    Search *q = NULL;
    for (int i = 0; i < SEARCH_WORLDS && !q; i++)
        if (searches[i].world == world || !searches[i].world) q = &searches[i];
    if (!q) return 0;
    if (q->world != world) { memset(q, 0, sizeof *q); q->world = world; }
    if (q->pause > 0) { q->pause--; return 0; }
    double link[3];
    bool have_link = control_cell_get(&control_cell_player_pos, link);
    uint32_t seen = 0;
    while (q->list < 2 && seen < SEARCH_BODIES) {
        uint64_t islands = 0, bodies = 0, isl = 0, body = 0;
        uint32_t ni = 0, nb = 0;
        if (!array(world + lists[q->list], &islands, &ni, MAX_ISLANDS) || q->island >= ni) { q->list++; q->island = 0; continue; }
        uint32_t i = q->island++;
        if (!peek64(islands + 8ull * i, &isl) || isl < 0x10000 || !array(isl + ISLAND_ENTITIES, &bodies, &nb, MAX_BODIES)) { seen++; continue; }
        seen += nb ? nb : 1;
        float sails[MAX_SAILS][3];
        int ns = 0;
        for (uint32_t k = 0; k < nb && ns < MAX_SAILS; k++)
            if (peek64(bodies + 8ull * k, &body) && body > 0x10000 && named(body, world, SAIL_NAME, sizeof SAIL_NAME) &&
                control_mem_peek(body + BODY_POS, sails[ns], sizeof sails[ns])) ns++;
        for (uint32_t k = 0; ns && k < nb; k++) {
            float p[3];
            if (!peek64(bodies + 8ull * k, &body) || body < 0x10000 || !is_raft(body, world) ||
                !control_mem_peek(body + BODY_POS, p, sizeof p)) continue;
            bool mast = false;
            for (int j = 0; j < ns && !mast; j++)
                mast = fabsf(p[0] - sails[j][0]) < SAIL_REACH && fabsf(p[1] - sails[j][1]) < SAIL_REACH && fabsf(p[2] - sails[j][2]) < SAIL_REACH;
            if (!mast) continue;
            double d = have_link ? hypot(p[0] - link[0], p[2] - link[2]) : 0;
            if (!q->best || d < q->best_d) q->best = body, q->best_d = d;
        }
    }
    if (q->list < 2) return 0;  // (the pass goes on in the next step)
    uint64_t found = q->best;
    q->list = 0; q->island = 0; q->best = 0; q->pause = SEARCH_PAUSE;
    return found && still_there(found, world) ? found : 0;
}

// The speed the boat is asked to reach (m/s along the bow) from the helm's forward / back (-1..1) and the sail (0..1).
// This is the one place thrust is decided. For now the stick asks for speed directly and the sail only scales going
// ahead; when the wind drives the boat, this becomes sail height x what the wind gives at its angle to the bow.
static double thrust(double stick_y, double sail) {
    return stick_y >= 0 ? stick_y * sail * feel.top_speed : stick_y * feel.reverse_speed;
}

// Once per step of a physics world, before the step. ratio: the step's length in console frames (1/30 s).
// The wind the boat, its sail and the world feel: turning toward feel.wind_deg along the shorter way, over about a
// second (D-204 ruling 3), each physics step
static double g_wind_now = -1;
static double wind_now_deg(void) { double w = g_wind_now; return w < 0 ? feel.wind_deg : w; }
static void wind_turn(double dt) {
    double tgt = fmod(fmod(feel.wind_deg, 360.0) + 360.0, 360.0);
    if (g_wind_now < 0) { g_wind_now = tgt; return; }
    double d = fmod(tgt - g_wind_now + 540.0, 360.0) - 180.0, k = feel.wind_turn_time > 0.01 ? 1.0 - exp(-dt / feel.wind_turn_time) : 1.0;
    g_wind_now = fabs(d) < 0.01 ? tgt : fmod(g_wind_now + d * k + 360.0, 360.0);
}
void tides_boat_step(uint64_t world, float ratio) {
    double dt = (ratio > 0 && ratio <= 1 ? ratio : 1) / 30.0;
    wind_turn(dt);
    pthread_mutex_lock(&lock);
    if (g_body && g_world == world && !still_there(g_body, world)) {
        LOG("[boat] the raft is gone\n");
        g_body = g_world = 0; pose.ok = false; g_speed = g_speed_vel = g_turn = g_turn_vel = g_set_x = g_set_z = 0; g_moored = false;
        atomic_store(&helm, false);
        float none[24] = {0}; publish(none); trail_n = trail_i = 0;  // (our shaders: no boat)
    }
    if (!g_body) {
        uint64_t b = find_raft(world);
        if (!b) goto out;
        g_body = b; g_world = world; g_moored = false;
        LOG("[boat] the raft's body: %#llx in world %#llx\n", (unsigned long long)b, (unsigned long long)world);
    }
    if (g_world != world) goto out;
    float rot[3][4], pos[4], lv[4], av[4];
    if (!control_mem_peek(g_body + BODY_ROT, rot, sizeof rot) || !control_mem_peek(g_body + BODY_POS, pos, sizeof pos) ||
        !control_mem_peek(g_body + BODY_LIN_VEL, lv, sizeof lv) || !control_mem_peek(g_body + BODY_ANG_VEL, av, sizeof av)) goto out;
    // the bow, level: the body's bow axis in the world, its vertical part dropped
    double bx = 0, bz = 0, up = rot[1][1];
    for (int i = 0; i < 3; i++) bx += rot[i][0] * feel.bow[i], bz += rot[i][2] * feel.bow[i];
    double bl = hypot(bx, bz);
    if (!(bl > 0.2) || !isfinite(bl)) goto out;  // (standing on end: leave it to the game)
    bx /= bl; bz /= bl;
    double v_fwd = lv[0] * bx + lv[2] * bz, v_side = lv[0] * bz - lv[2] * bx;

    // what the body did in the last step, for the smoothness figures (`boat stats`)
    if (pose.ok) {
        double dv = fabs(v_fwd - stats.last_v), dw = av[1] - stats.last_w;
        if (dv > stats.max_dv) stats.max_dv = dv;
        if (fabs(dw) > stats.max_dw) stats.max_dw = fabs(dw);
        if (dw * stats.last_dw < 0 && fabs(dw) > 0.02 && fabs(stats.last_dw) > 0.02) stats.flips++;  // (turn rate changes that reverse, above 1 degree / s a step)
        stats.last_dw = (float)dw;
        double tilt = acos(up > 1 ? 1 : up < -1 ? -1 : up) * 57.29577951308232;
        if (tilt > stats.max_tilt) stats.max_tilt = tilt;
        if (fabs(av[1]) > stats.max_w) stats.max_w = fabs(av[1]);
        if (fabs(v_fwd) > stats.max_v) stats.max_v = fabs(v_fwd);
        stats.n++;
    }
    stats.last_v = (float)v_fwd; stats.last_w = av[1];
    memcpy(pose.pos, pos, sizeof pose.pos); memcpy(pose.rot, rot, sizeof pose.rot);
    memcpy(pose.vel, lv, sizeof pose.vel); memcpy(pose.ang, av, sizeof pose.ang);
    pose.ok = true; pose.steps++;

    // for our shaders: where the boat is, where it points, how fast, the sea's clock, and its path (the wake)
    trail_note(pos, dt);
    {
        float b[24] = {pos[0], pos[1], pos[2], 1.0f, (float)bx, (float)bz, (float)v_fwd, clock_now()};
        for (int i = 0; i < 4; i++) trail_at((int)(1.5 * (i + 1) / TRAIL_EVERY + 0.5), pos, &b[8 + 2 * i], &b[9 + 2 * i]);
        double wr = wind_now_deg() * 0.017453292519943295;  // (the wind: the way it blows, its speed, and the sail's height)
        b[16] = (float)sin(wr), b[17] = (float)cos(wr), b[18] = (float)feel.wind_speed, b[19] = (float)g_sail;
        b[20] = (float)g_fill;
        publish(b);
    }

    // riding the swell: the water under the hull (the waves the screen shows), and the body's vertical speed, roll and
    // pitch rates toward it; the helm below sets the level motion and the turn as before
    waves_load(); depth_load();
    bool ride = false;
    double ride_vy = 0, ride_wx = 0, ride_wz = 0;
    double wt = waves.n && feel.ride > 0 ? wave_time() : -1;
    if (wt >= 0) {
        double s_x, s_z, s_x2, s_z2, eps = 0.05;
        double h = hull_water(pos[0], pos[2], bx, bz, wt, &s_x, &s_z);
        double h2 = hull_water(pos[0] + lv[0] * eps, pos[2] + lv[2] * eps, bx, bz, wt + eps, &s_x2, &s_z2);
        double y_t = ride_rest_now() - feel.ride_sink + h * feel.ride;
        double err = y_t - pos[1];
        if (feel.ride_i_time > 0) g_ride_i = fmax(-2.0, fmin(2.0, g_ride_i + err / feel.ride_i_time * dt / fmax(feel.ride_time_y, 0.02)));
        else g_ride_i = 0;
        ride_vy = err / fmax(feel.ride_time_y, 0.02) + (h2 - h) / eps * feel.ride + g_ride_i;
        // the water's normal: up, tipped by its slope along the bow (s_x) and across (s_z, toward (bz, -bx))
        double k = feel.ride_tilt * feel.ride;
        double gx = (s_x * bx + s_z * bz) * k, gz = (s_x * bz - s_z * bx) * k;
        double nl = sqrt(gx * gx + 1.0 + gz * gz), n[3] = {-gx / nl, 1.0 / nl, -gz / nl};
        {   // the lean into a turn (toward its inside: the left, (bz, 0, -bx), for a positive yaw rate) and the bow's lift
            double lmax = feel.ride_lean_max * 0.017453292519943295;
            double lean = fmax(-lmax, fmin(lmax, feel.ride_lean * 0.017453292519943295 * av[1] * v_fwd));
            double lift = feel.ride_lift * 0.017453292519943295 * fmax(0.0, fmin(1.0, v_fwd / fmax(feel.top_speed, 0.1)));
            double tl = tan(lean) * feel.ride, tf = tan(lift) * feel.ride;
            g_ride_lean_deg = lean * 57.29577951308232;
            n[0] += bz * tl - bx * tf; n[2] += -bx * tl - bz * tf;
            double nn = sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            for (int i = 0; i < 3; i++) n[i] /= nn;
        }
        double u[3] = {rot[1][0], rot[1][1], rot[1][2]};  // the body's up axis in the world
        double tr = fmax(feel.ride_time_r, 0.02);
        ride_wx = (u[1] * n[2] - u[2] * n[1]) / tr;
        ride_wz = (u[0] * n[1] - u[1] * n[0]) / tr;
        ride = isfinite(ride_vy) && isfinite(ride_wx) && isfinite(ride_wz);
        g_ride_h = h;
    }
    g_riding = ride;
    if (ride) {  // (a sleeping body ignores its velocity)
        uint8_t zero = 0;
        control_mem_poke(g_body + BODY_SLEEP_COUNT, &zero, 1);
    }

    // the helm's wishes
    bool on = atomic_load(&helm);
    double sx = on ? atomic_load(&in_x) / 32767.0 : 0, sy = on ? atomic_load(&in_y) / 32767.0 : 0;
    // a stick moves in a circle, and full ahead with full rudder should be both in full: stretch the circle to the square
    // (keys, which give both axes in full, are only held to it)
    double m = hypot(sx, sy), big = fmax(fabs(sx), fabs(sy));
    if (big > 1e-6) { double k = fmin(m, 1.0) / big; sx *= k; sy *= k; }
    double want = thrust(sy, g_sail);
    if (want > 0 && feel.wind_effect > 0) {   // (BFS 8: the wind matters)
        double wr = wind_now_deg() * 0.017453292519943295, c = sin(wr) * bx + cos(wr) * bz;
        want *= 1.0 - feel.wind_effect * (1.0 - c) * 0.5;
    }
    if (!on && fabs(g_speed) < 0.05 && fabs(g_turn) < 0.005 && fabs(v_fwd) < 1.0) {
        // moored: damp what the body has, pull it back to its place
        double heading = atan2(bx, bz);
        if (!g_moored) { g_moored = true; g_moor[0] = pos[0]; g_moor[1] = pos[2]; g_moor[2] = heading; }
        double k = exp(-dt / feel.moor_damp), dx = g_moor[0] - pos[0], dz = g_moor[1] - pos[2], d = hypot(dx, dz);
        double a = fmin(d * feel.moor_pull, feel.moor_max), dh = g_moor[2] - heading;
        if (dh > 3.14159265358979) dh -= 6.28318530717959;
        if (dh < -3.14159265358979) dh += 6.28318530717959;
        float mlv[3] = {(float)(lv[0] * k + (d > 1e-6 ? dx / d * a * dt : 0)), ride ? (float)ride_vy : lv[1], (float)(lv[2] * k + (d > 1e-6 ? dz / d * a * dt : 0))};
        float mav[3] = {ride ? (float)ride_wx : av[0], (float)(av[1] * k + fmax(-0.5, fmin(0.5, dh * feel.moor_pull)) * dt), ride ? (float)ride_wz : av[2]};
        g_speed = g_speed_vel = g_turn = g_turn_vel = 0; g_set_x = mlv[0]; g_set_z = mlv[2];
        for (int i = 0; i < 3; i++) if (!isfinite(mlv[i]) || !isfinite(mav[i])) goto out;
        control_mem_poke(g_body + BODY_LIN_VEL, mlv, sizeof mlv);
        control_mem_poke(g_body + BODY_ANG_VEL, mav, sizeof mav);
        goto out;
    }
    g_moored = false;
    // held back by something: keep no more speed than the body has (plus a little)
    if (g_speed > v_fwd + feel.blocked_slack) g_speed = v_fwd + feel.blocked_slack, g_speed_vel = 0;
    if (g_speed < v_fwd - feel.blocked_slack) g_speed = v_fwd - feel.blocked_slack, g_speed_vel = 0;
    {   // the wind catch: the stick asks for most of top speed while the boat is slow: the pulse starts
        double top = feel.top_speed;
        if (feel.fill_time > 0 && want >= 0.6 * top && g_want_prev < 0.6 * top && g_speed < 0.3 * top) {
            g_fill = 1.0;
            if (g_speed_vel < feel.fill_kick) g_speed_vel = feel.fill_kick;
        }
        g_want_prev = want;
        if (g_fill > 0) {
            if (want > 0) want = fmin(want + feel.fill_surge * top * g_fill * g_fill, 1.1 * top);
            g_fill = fmax(0.0, g_fill - dt / fmax(feel.fill_time, 0.05));
        }
    }
    double time = fabs(sy) < 0.05 ? feel.coast_time : want * g_speed < 0 || fabs(want) < fabs(g_speed) ? feel.brake_time : feel.accel_time;
    g_speed = spring(g_speed, want, &g_speed_vel, time, dt);
    double share = feel.turn_at_rest + (1 - feel.turn_at_rest) * fmin(1.0, fabs(g_speed) / feel.turn_full_at);
    double want_turn = -sx * feel.turn_rate / 57.29577951308232 * share;  // (+y turns to port: stick right is a negative rate)
    g_turn = spring(g_turn, want_turn, &g_turn_vel, feel.turn_time, dt);

    // sideways: what was set last step, seen from where the bow points now (a turn leaves some of the way made as
    // slip), unless the body no longer has it (held back sideways); it dies away
    double side = g_set_x * bz - g_set_z * bx;
    if (fabs(side - v_side) > feel.blocked_slack) side = v_side;
    side *= exp(-dt / feel.slip_time);
    g_set_x = bx * g_speed + bz * side; g_set_z = bz * g_speed - bx * side;
    float nlv[3] = {(float)g_set_x, ride ? (float)ride_vy : lv[1], (float)g_set_z};
    double k = feel.level_time > 0 ? exp(-dt / feel.level_time) : 1;
    float nav[3] = {ride ? (float)ride_wx : (float)(av[0] * k), (float)g_turn, ride ? (float)ride_wz : (float)(av[2] * k)};
    for (int i = 0; i < 3; i++) if (!isfinite(nlv[i]) || !isfinite(nav[i])) goto out;
    control_mem_poke(g_body + BODY_LIN_VEL, nlv, sizeof nlv);
    control_mem_poke(g_body + BODY_ANG_VEL, nav, sizeof nav);
    // a body under way or under the helm must not fall asleep (a sleeping body ignores its velocity)
    if (on || fabs(g_speed) > 0.05 || fabs(g_turn) > 0.01) {
        uint8_t zero = 0;
        control_mem_poke(g_body + BODY_SLEEP_COUNT, &zero, 1);
    }
out:
    pthread_mutex_unlock(&lock);
}

// The boat as other code sees it (the sailing camera, effects and sound to come): false when there is no raft
bool tides_boat_state(TidesBoatState *out) {
    memset(out, 0, sizeof *out);
    pthread_mutex_lock(&lock);
    bool ok = pose.ok && g_body;
    if (ok) {
        double bx = 0, bz = 0;
        for (int i = 0; i < 3; i++) bx += pose.rot[i][0] * feel.bow[i], bz += pose.rot[i][2] * feel.bow[i];
        double bl = hypot(bx, bz);
        if (bl < 1e-6) bx = 0, bz = 1, bl = 1;
        out->found = true;
        out->helm = atomic_load(&helm);
        out->moored = g_moored;
        for (int i = 0; i < 3; i++) out->pos[i] = pose.pos[i];
        out->heading = (float)(atan2(bx, bz) * 57.29577951308232);
        out->speed = (float)((pose.vel[0] * bx + pose.vel[2] * bz) / bl);
        out->turn = (float)(pose.ang[1] * 57.29577951308232);
        out->sail = (float)g_sail;
        out->top_speed = (float)feel.top_speed;
    }
    pthread_mutex_unlock(&lock);
    return ok;
}
void tides_boat_sail_set(double sail) {
    pthread_mutex_lock(&lock);
    g_sail = sail < 0 ? 0 : sail > 1 ? 1 : sail;
    pthread_mutex_unlock(&lock);
}

// Link's place in the body's own axes; false when there is no raft or no Link
static bool link_local(double local[3], double link[3]) {
    pthread_mutex_lock(&lock);
    bool ok = pose.ok;
    pthread_mutex_unlock(&lock);
    if (!ok || !control_cell_get(&control_cell_player_pos, link)) return false;  // (no raft: nothing is read)
    pthread_mutex_lock(&lock);
    ok = pose.ok;
    if (ok) {
        double d[3] = {link[0] - pose.pos[0], link[1] - pose.pos[1], link[2] - pose.pos[2]};
        for (int i = 0; i < 3; i++) local[i] = pose.rot[i][0] * d[0] + pose.rot[i][1] * d[1] + pose.rot[i][2] * d[2];
    }
    pthread_mutex_unlock(&lock);
    return ok;
}
static bool on_deck(const double l[3]) {
    return fabs(l[0]) <= feel.deck_x && fabs(l[2]) <= feel.deck_z && l[1] >= -feel.deck_down && l[1] <= feel.deck_up;
}
// On the deck or a step around it: where the game may be showing the deck's prompt, so the button must not reach it
static bool by_deck(const double l[3]) {
    return fabs(l[0]) <= feel.deck_x + 1 && fabs(l[2]) <= feel.deck_z + 1 && l[1] >= -feel.deck_down - 1.5 && l[1] <= feel.deck_up + 1.5;
}

// The prompts' boxes: found once for each raft (a search of memory on a background thread, runtime/control_mem.c), then
// the one that does not apply is kept switched off. Called once per presented frame.
static void prompt_frame(void) {
    pthread_mutex_lock(&lock);
    uint64_t body = g_body;
    pthread_mutex_unlock(&lock);
    uint64_t now = plat_now_ns();
    if (body != prompt.body) {
        // (a raft has just come into the world, often at the end of a warp: let that settle, the search is shared)
        memset(&prompt, 0, sizeof prompt); prompt.body = body; prompt.wait_until = now + 3000000000ull;
    }
    if (!body) return;
    if (prompt.state == 0 || prompt.state == 2) {
        if (now < prompt.wait_until) return;
        if (control_mem_find_vec3_start(PROMPT_BOX[prompt.state / 2][0], 0.0002f)) prompt.state++;
        else prompt.wait_until = now + 500000000ull;  // (another search is running: try again in a moment)
        return;
    }
    if (prompt.state == 1 || prompt.state == 3) {
        uint64_t cand[CONTROL_MEM_VEC_MAX];
        size_t n = 0;
        int st = control_mem_find_vec3_poll(cand, CONTROL_MEM_VEC_MAX, &n);
        if (st == 1) return;
        int which = prompt.state / 2;
        for (size_t i = 0; st == 2 && i < n; i++) {
            float max[3];
            if (!control_mem_peek(cand[i] + PROMPT_MAX_AT, max, sizeof max)) continue;
            if (fabsf(max[0] - PROMPT_BOX[which][1][0]) < 0.0002f && fabsf(max[1] - PROMPT_BOX[which][1][1]) < 0.0002f &&
                fabsf(max[2] - PROMPT_BOX[which][1][2]) < 0.0002f) { prompt.at[which] = cand[i]; break; }
        }
        if (which == 1) LOG("[boat] prompts: Ride %s, Leave %s\n", prompt.at[0] ? "found" : "not found", prompt.at[1] ? "found" : "not found");
        prompt.state++;
        if (which == 1 && (!prompt.at[0] || !prompt.at[1]) && ++prompt.tries < 3) prompt.state = 0, prompt.wait_until = now + 5000000000ull;
        return;
    }
    bool on = atomic_load(&helm);
    double ll[3], lp[3];
    bool deck = feel.prompt_deck < 0.5 || (link_local(ll, lp) && on_deck(ll));
    for (int i = 0; i < 2; i++) {
        float x = 0, y = 0, want = (i == 0) == on || (i == 0 && !deck) ? PROMPT_OFF : PROMPT_BOX[i][0][1];
        if (!prompt.at[i]) continue;
        if (!control_mem_peek(prompt.at[i], &x, 4) || fabsf(x - PROMPT_BOX[i][0][0]) > 0.0002f) {  // (no longer the box: look again)
            prompt.state = 0; prompt.at[0] = prompt.at[1] = 0; prompt.tries = 0; prompt.wait_until = now + 2000000000ull;
            return;
        }
        if (control_mem_peek(prompt.at[i] + 4, &y, 4) && y != want) control_mem_poke(prompt.at[i] + 4, &want, 4);
    }
}

bool tides_boat_helm_set(bool want) {
    if (want == atomic_load(&helm)) return want;
    if (want) {
        double l[3], p[3];
        // Not from the water: a swimming Link stays in the water when moved (his swim keeps him at the surface); he climbs
        // aboard by swimming into the side, BotW's own climb (measured: on the deck in 3.5 s), then takes the helm here.
        if (!link_local(l, p) || !by_deck(l) || l[1] < 0.05) {
            LOG("[boat] helm refused: Link at %.2f %.2f %.2f in the boat's axes (by the deck %d)\n", l[0], l[1], l[2], by_deck(l));
            return false;
        }
        // Mounting from the deck or from the shore beside it: Link goes to the helm spot (D-227)
        double w[3];
        pthread_mutex_lock(&lock);
        for (int i = 0; i < 3; i++)
            w[i] = pose.pos[i] + pose.rot[0][i] * feel.helm[0] + pose.rot[1][i] * feel.helm[1] + pose.rot[2][i] * feel.helm[2];
        pthread_mutex_unlock(&lock);
        if (!control_cell_set(&control_cell_player_pos, w)) { LOG("[boat] helm refused: Link could not be put at the helm spot\n"); return false; }
        memcpy(helm_local, feel.helm, sizeof helm_local);
        atomic_store(&in_x, 0); atomic_store(&in_y, 0);
        atomic_store(&helm_paused, false);
        LOG("[boat] at the helm (deck spot %.2f %.2f %.2f)\n", l[0], l[1], l[2]);
    } else {
        LOG("[boat] left the helm\n");
    }
    atomic_store(&helm, want);
    return want;
}

// Where the game's input has been put together. lx, ly NULL: buttons only. in_play: Link is under the player's control
// (no menu, no event, no dialogue).
void tides_boat_input(uint64_t *b, int32_t *lx, int32_t *ly, bool in_play) {
    bool on = atomic_load_explicit(&helm, memory_order_relaxed);
    double l[3], p[3];
    bool raft = link_local(l, p), near = raft && by_deck(l);
    if (lx) {
        bool a = (*b >> BIT_A) & 1, bb = (*b >> BIT_B) & 1;
        uint64_t now = plat_now_ns();
        if (in_play && now - toggled_ns > 300000000ull) {
            if (!on && a && !prev_a) {
                static int nlog;
                if (nlog++ < 20) LOG("[boat] action pressed: by the deck %d (Link %.2f %.2f %.2f)\n", near, l[0], l[1], l[2]);
                if (near && tides_boat_helm_set(true)) on = true, toggled_ns = now;  // (from the deck, the shore or the water beside it)
            } else if (on && ((a && !prev_a) || (bb && !prev_b))) {
                tides_boat_helm_set(false); on = false; toggled_ns = now;
            }
        }
        prev_a = a; prev_b = bb;
    }
    if (!on) {
        // by the deck the action button is the helm's alone (the game's prompt there is answered here, not by the game);
        // the press that left the helm is not also a sprint
        if (in_play && near) *b &= ~(1ull << BIT_A);
        if (plat_now_ns() - toggled_ns < 300000000ull) *b &= ~((1ull << BIT_A) | (1ull << BIT_B));
        return;
    }
    if (lx && in_play == atomic_load(&helm_paused)) {
        atomic_store(&helm_paused, !in_play);
        LOG("[boat] the helm %s (menu %d, title %d, event %d, dialogue %d, cursor %d)\n", in_play ? "has the stick again" : "waits: the game is not in play",
            framepace_menu_ui(), framepace_title_ui(), framepace_in_event(), framepace_dialogue_ui(), pc_cursor_active());
    }
    if (!in_play) {
        if (lx) { atomic_store(&in_x, 0); atomic_store(&in_y, 0); }
        return;
    }
    *b &= ~((1ull << BIT_A) | (1ull << BIT_B) | (1ull << BIT_X) | (1ull << BIT_Y) | (1ull << BIT_LSTICK));
    {   // (the wind rune's stand-in, OD-32, as D-204 ruling 3 asks of the rune: at the helm a tap of D-pad up turns the
        // wind to where Link faces, the bow, so it blows behind him; held 0.35 s or more and let go, to where the camera
        // looks, any of 360 degrees. With a gust; the wind itself turns in over about a second (wind_turn). The press is
        // the helm's alone.)
        static bool prev_up; static uint64_t down_ns;
        bool up = (*b >> BIT_UP) & 1;
        if (feel.wind_rune > 0.5) {
            uint64_t now = plat_now_ns();
            if (up && !prev_up) down_ns = now;
            if (!up && prev_up && down_ns) {
                double held = (double)(now - down_ns) * 1e-9, deg = -1000, e[3], t[3], yaw, pitch;
                if (held < 0.35) {
                    double bx = 0, bz = 0;
                    pthread_mutex_lock(&lock);
                    for (int i = 0; i < 3; i++) bx += pose.rot[i][0] * feel.bow[i], bz += pose.rot[i][2] * feel.bow[i];
                    bool ok = pose.ok;
                    pthread_mutex_unlock(&lock);
                    if (ok && bx * bx + bz * bz > 1e-6) deg = atan2(bx, bz) * 57.29577951308232;
                } else if (control_cell_camera_angles(e, t, &yaw, &pitch)) deg = yaw;
                if (deg > -1000) {
                    feel.wind_deg = fmod(deg + 720.0, 360.0); feel.wind_world = 1.0;
                    g_fill = 1.0; g_wind_set_n++;   // (a gust: the wind catch's pulse, its flap and the sail's snap)
                    LOG("[boat] the wind turned to %.0f degrees (the wind rune's stand-in: %s)\n", feel.wind_deg,
                        held < 0.35 ? "a tap, where Link faces" : "held, where the camera looks");
                }
                down_ns = 0;
            }
            *b &= ~(1ull << BIT_UP);
        }
        prev_up = up;
    }
    if (lx) {
        atomic_store(&in_x, *lx); atomic_store(&in_y, *ly);
        *lx = 0; *ly = 0;
    }
}

// The game's camera stays where the player left it while Link stands still, so a turning boat would turn away under it.
// At the helm the camera is carried round with the boat: its eye is turned about its target by what the bow turned since
// the last frame (the camera cells, runtime/control_cells.c). The right stick still turns it as ever, on top.
static double cam_heading;
static double cam_lag_v;    // (the spring's rate, rad/s; cam_heading is the lagged heading the camera has turned to)
static double g_cam_lag_deg;  // (reported: how far the camera trails the bow, degrees)
static uint64_t cam_lag_ns;
static bool cam_have;
static uint64_t cam_turns;
static uint64_t cam_low_ns;
static void camera_follow(void) {
    pthread_mutex_lock(&lock);
    double bx = 0, bz = 0, v = stats.last_v;
    for (int i = 0; i < 3; i++) bx += pose.rot[i][0] * feel.bow[i], bz += pose.rot[i][2] * feel.bow[i];
    pthread_mutex_unlock(&lock);
    {   // the wind catch's camera push (BFS 4): the eye moved toward its target by the change of the push this frame (so a
        // camera the game holds where we put it ends where it began; one it sets anew each frame takes only the frame's step)
        static double push_prev;
        double f = g_fill, push = feel.cam_push * sin(3.14159265 * (1.0 - f)) * (f > 0 ? 1.0 : 0.0), dp = push - push_prev;
        push_prev = push;
        double e[3], t[3];
        if (fabs(dp) > 1e-5 && control_cell_get(&control_cell_camera_eye, e) && control_cell_get(&control_cell_camera_target, t)) {
            double d[3] = {t[0] - e[0], t[1] - e[1], t[2] - e[2]}, l = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            if (l > 1.0) { for (int i = 0; i < 3; i++) e[i] += d[i] / l * dp; control_cell_set(&control_cell_camera_eye, e); }
        }
    }
    {   // the low camera under way (BFS 1): the pitch pulled toward cam_low, the harder the faster (from 2 m/s to top speed)
        uint64_t now = plat_now_ns();
        double dt = cam_low_ns ? fmin(0.1, (double)(now - cam_low_ns) * 1e-9) : 0.0, p[1];
        cam_low_ns = now;
        double sp = fmin(1.0, fmax(0.0, (fabs(v) - 2.0) / fmax(feel.top_speed - 2.0, 0.1)));
        static double shake_prev;
        if (sp <= 0) shake_prev = 0;
        if (feel.cam_low_time > 0 && sp > 0 && dt > 0 && control_cell_get(&control_cell_camera_pitch, p)) {
            // (the wobble's change this frame goes straight in: through the slow pull it would all but vanish)
            double ts = (double)now * 1e-9, shake = feel.cam_shake * sp * sp * (0.6 * sin(6.2831853 * 0.9 * ts) + 0.4 * sin(6.2831853 * 1.7 * ts + 1.3));
            double np = p[0] + (feel.cam_low - p[0]) * (1.0 - exp(-dt * sp / feel.cam_low_time)) + (shake - shake_prev);
            shake_prev = shake;
            control_cell_set(&control_cell_camera_pitch, &np);
        }
    }
    double heading = atan2(bx, bz), err = cam_have ? heading - cam_heading : 0;
    uint64_t now_l = plat_now_ns();
    double dt_l = cam_lag_ns ? fmin(0.1, (double)(now_l - cam_lag_ns) * 1e-9) : 0.0;
    cam_lag_ns = now_l;
    if (err > 3.14159265358979) err -= 6.28318530717959;
    if (err < -3.14159265358979) err += 6.28318530717959;
    if (!cam_have || fabs(err) > 0.6) { cam_heading = heading; cam_lag_v = 0; cam_have = true; g_cam_lag_deg = 0; return; }  // (a jump: not a turn)
    double d;
    if (feel.cam_lag > 0.01 && dt_l > 0) {   // (the spring: critically damped, natural rate 2 / cam_lag; stepped in 4 parts)
        double w = 2.0 / feel.cam_lag, h = dt_l / 4, x = -err;
        for (int i = 0; i < 4; i++) { double a = -w * w * x - 2.0 * w * cam_lag_v; cam_lag_v += a * h; x += cam_lag_v * h; }
        d = err + x;   // (the camera's turn this frame: from heading - err to heading + x; x is where it now trails)
    } else d = err, cam_lag_v = 0;
    cam_heading += d;
    if (cam_heading > 3.14159265358979) cam_heading -= 6.28318530717959;
    if (cam_heading < -3.14159265358979) cam_heading += 6.28318530717959;
    g_cam_lag_deg = (err - d) * 57.2957795;
    d *= feel.cam_follow;
    if (fabs(d) < 1e-6 || fabs(d) > 0.2) return;  // (nothing to do)
    double e[3], t[3];
    if (!control_cell_get(&control_cell_camera_eye, e) || !control_cell_get(&control_cell_camera_target, t)) return;
    double dx = e[0] - t[0], dz = e[2] - t[2], c = cos(d), sn = sin(d);
    e[0] = t[0] + dx * c + dz * sn;
    e[2] = t[2] - dx * sn + dz * c;
    if (control_cell_set(&control_cell_camera_eye, e)) cam_turns++;
}

// Link seated (tides_seat): two copies, the reader takes the one last finished; [2] none
static TidesSeat g_seat[2];
static _Atomic int g_seat_cur = -1;
bool tides_seat(TidesSeat *out) {
    int c = atomic_load_explicit(&g_seat_cur, memory_order_acquire);
    if (c < 0) return false;
    *out = g_seat[c];
    return true;
}
static double g_seat_w;          // how far he has sat down (0..1)
static double g_seat_lean;       // radians, eased toward the stick's
static uint64_t g_seat_ns;
static void seat_publish(const double p[3], bool sitting) {
    uint64_t now = plat_now_ns();
    double dt = g_seat_ns ? (double)(now - g_seat_ns) * 1e-9 : 0.0;
    g_seat_ns = now;
    if (dt > 0.1) dt = 0.1;
    {   // the lean follows the stick (full right: toward his right), eased over about 0.3 s
        double want = sitting ? fmax(-1.0, fmin(1.0, atomic_load(&in_x) / 32767.0)) * feel.seat_lean * 0.017453292519943295 : 0.0;
        g_seat_lean += (want - g_seat_lean) * (1.0 - exp(-dt / 0.3));
    }
    if (sitting && feel.seat >= 0.5) g_seat_w = fmin(1.0, g_seat_w + dt / 0.45);
    else g_seat_w = fmax(0.0, g_seat_w - dt / 0.30);
    if (!p || g_seat_w <= 0.0) { atomic_store_explicit(&g_seat_cur, -1, memory_order_release); return; }
    int n = atomic_load_explicit(&g_seat_cur, memory_order_relaxed) == 0 ? 1 : 0;
    TidesSeat *s = &g_seat[n];
    pthread_mutex_lock(&lock);
    for (int i = 0; i < 3; i++) {
        s->link[i] = (float)p[i];
        s->target[i] = (float)(pose.pos[i] + pose.rot[0][i] * feel.seat_x + pose.rot[1][i] * feel.seat_y);
        s->fwd[i] = (float)pose.rot[0][i]; s->up[i] = (float)pose.rot[1][i];
    }
    pthread_mutex_unlock(&lock);
    s->hip = (float)(feel.seat_hip * 0.017453292519943295); s->knee = (float)(feel.seat_knee * 0.017453292519943295);
    s->w = (float)g_seat_w;
    s->lean = (float)g_seat_lean;
    s->arm = (float)(feel.seat_arm * 0.017453292519943295); s->elbow = (float)(feel.seat_elbow * 0.017453292519943295);
    atomic_store_explicit(&g_seat_cur, n, memory_order_release);
}

// (P2 probe) the game's own wind set to ours, as ksys::world::Manager::setManualWind does (the BotW decompilation;
// offsets checked in game against its defaults, spike W3_NOTES 53): a 10-frame manual timer, direction type -1, the
// direction, the speed, automatic wind off. Renewed every frame while the feel key wind_world is on.
static bool g_world_wind_on;
static void world_wind(void) {
    if (!g_site.world_mgr || (feel.wind_world < 0.5 && !g_world_wind_on)) return;
    uint64_t wm = 0;
    if (!control_mem_peek(g_site.world_mgr, &wm, 8) || !wm) return;
    uint32_t up = 0;
    if (!control_mem_peek(wm + 0x5c0, &up, 4) || !up) return;  // (the world isn't up yet: as weather.c)
    if (feel.wind_world < 0.5) {  // (switched off: the game's own wind again, its defaults: automatic, type 0, no timer)
        int32_t zero = 0; uint8_t one = 1;
        control_mem_poke(wm + 0x788, &zero, 4); control_mem_poke(wm + 0x78c, &zero, 4); control_mem_poke(wm + 0x7d3, &one, 1);
        g_world_wind_on = false;
        return;
    }
    g_world_wind_on = true;
    double wr = wind_now_deg() * 0.017453292519943295;
    float dir[3] = {(float)sin(wr), 0.0f, (float)cos(wr)}, speed = (float)feel.wind_speed;
    int32_t timer = 10, type = -1;
    uint8_t aut = 0;
    control_mem_poke(wm + 0x724, dir, sizeof dir);
    control_mem_poke(wm + 0x75c, &speed, 4);
    control_mem_poke(wm + 0x788, &type, 4);
    control_mem_poke(wm + 0x78c, &timer, 4);
    control_mem_poke(wm + 0x7d3, &aut, 1);
}

static bool g_camhold_on; static long g_camhold_off; static float g_camhold_v;  // (boat camhold: debugging)
static struct { uint64_t addr; float v; } g_hold[16]; static int g_nhold;   // (boat hold: debugging, absolute addresses)
// Once per presented frame: Link stays at his helm spot; off the deck (a fall, a warp) the helm is left.
// Link swimming (tides_swim): two copies, the reader takes the one last finished
static TidesSwim g_swim[2];
static _Atomic int g_swim_cur = -1;
static double g_swim_w, g_swim_dy, g_swim_sx, g_swim_sz;  // (eased: in and out of the water, and the height)
static bool g_swim_now;                                   // (reported)
bool tides_swim(TidesSwim *out) {
    int c = atomic_load_explicit(&g_swim_cur, memory_order_acquire);
    if (c < 0) return false;
    *out = g_swim[c];
    return true;
}
static void swim_frame(double dt) {
    double p[3];
    // (the wave set is loaded by the physics step; read only here)
    double t = waves.n ? wave_time() : -1;
    bool ok = t >= 0 && feel.swim > 0.5 && control_cell_get(&control_cell_player_pos, p);
    double l[3], q[3];
    bool deck = link_local(l, q) && by_deck(l);   // (on the boat's deck he is not swimming, even with it low in a trough)
    bool in = ok && !deck && !atomic_load_explicit(&helm, memory_order_relaxed) && p[1] < tides_sea_level() + feel.swim_top && p[1] > tides_sea_level() - feel.swim_lo &&
              depth_k(p[0], p[2]) > 0.15;
    g_swim_now = in;
    g_swim_w = in ? fmin(1.0, g_swim_w + dt / 0.25) : fmax(0.0, g_swim_w - dt / 0.25);
    if (!ok || g_swim_w <= 0.0) { atomic_store_explicit(&g_swim_cur, -1, memory_order_release); return; }
    double e = 0.6, h = wave_h(p[0], p[2], t);
    {   // (his head is about 0.8 m from his root: kept above the highest swell within that reach, whichever way he faces)
        double r = 0.8, hm = fmax(fmax(wave_h(p[0] + r, p[2], t), wave_h(p[0] - r, p[2], t)), fmax(wave_h(p[0], p[2] + r, t), wave_h(p[0], p[2] - r, t)));
        h = fmax(h, hm - 0.05);
    }
    double sx = (wave_h(p[0] + e, p[2], t) - wave_h(p[0] - e, p[2], t)) / (2 * e), sz = (wave_h(p[0], p[2] + e, t) - wave_h(p[0], p[2] - e, t)) / (2 * e);
    double k = 1.0 - exp(-dt / 0.06);   // (a touch of smoothing: no jitter, no visible lag)
    g_swim_dy += (h - g_swim_dy) * k; g_swim_sx += (sx - g_swim_sx) * k; g_swim_sz += (sz - g_swim_sz) * k;
    int n = atomic_load_explicit(&g_swim_cur, memory_order_relaxed) == 0 ? 1 : 0;
    TidesSwim *o = &g_swim[n];
    for (int i = 0; i < 3; i++) o->link[i] = (float)p[i];
    o->dy = (float)(g_swim_dy * g_swim_w);
    o->sx = (float)(g_swim_sx * g_swim_w * feel.swim_tilt); o->sz = (float)(g_swim_sz * g_swim_w * feel.swim_tilt);
    atomic_store_explicit(&g_swim_cur, n, memory_order_release);
}

// The FOV kick (BFS 2): the camera's own angle cell (W3_NOTES 63) eased toward the game's angle + the kick at the helm,
// and back after. The game's angle is what the cell held before the first write, taken anew whenever the game changes
// it (another camera, an event): never fought.
static double g_fov_kick;          // degrees now (eased)
static double g_fov_base = -1;     // the game's own angle, radians (-1: not known)
static double g_fov_written = -1;  // what was written last (-1: nothing written since the base was taken)
static void fov_frame(double dt, double speed, bool at_helm) {
    double f;
    if (!control_cell_get(&control_cell_camera_fovy, &f)) { g_fov_base = g_fov_written = -1; g_fov_kick = 0; return; }
    if (g_fov_written < 0 || fabs(f - g_fov_written) > 1e-4) { g_fov_base = f; g_fov_written = -1; }  // (the game's)
    double sp = fmin(1.0, fmax(0.0, (fabs(speed) - 2.0) / fmax(feel.top_speed - 2.0, 0.1)));
    double want = at_helm ? feel.fov_kick * sp * sp + feel.fov_fill * g_fill : 0.0;
    g_fov_kick += (want - g_fov_kick) * (dt > 0 && feel.fov_time > 0.01 ? 1.0 - exp(-dt / feel.fov_time) : 1.0);
    if (g_fov_kick < 0.02 && want <= 0.0) {   // (eased back: the game's own value, then hands off)
        g_fov_kick = 0;
        if (g_fov_written >= 0) { double v = g_fov_base; control_cell_set(&control_cell_camera_fovy, &v); g_fov_written = -1; }
        return;
    }
    double v = g_fov_base + g_fov_kick * 0.0174532925;
    if (control_cell_set(&control_cell_camera_fovy, &v)) g_fov_written = (float)v;
}
static void sound_frame(void) {
    static uint64_t last; static double prev_fill;
    uint64_t now = plat_now_ns();
    TidesSoundState st = {0};
    st.dt = last ? fmin(0.1, (double)(now - last) * 1e-9) : 0.0; last = now;
    pthread_mutex_lock(&lock);
    st.speed = stats.last_v; st.top = feel.top_speed;
    st.rocking = sqrt(pose.ang[0] * pose.ang[0] + pose.ang[1] * pose.ang[1] + pose.ang[2] * pose.ang[2]);
    st.heave = pose.vel[1];
    pthread_mutex_unlock(&lock);
    st.active = atomic_load_explicit(&helm, memory_order_relaxed) && g_body != 0;
    st.fill_started = g_fill > 0.9 && prev_fill <= 0.9; prev_fill = g_fill;
    st.wind_gain = feel.snd_wind; st.sail_gain = feel.snd_sail; st.spray_gain = feel.snd_spray;
    tides_sound_frame(&st);
    swim_frame(st.dt);
    fov_frame(st.dt, st.speed, st.active);
}

// (the Director's fix list 6 Dec item 5) Link's arrow on the minimap and the map screen. At the helm the game's Link stands
// still (his stick is the helm's), so he keeps the facing he had when he took it while the boat turns under him: the
// arrow pointed that way whatever the bow did (MEASURED: spike pt_seat_probe.py, run "before"). His facing lives in the
// player object (1.9.0; found by dumping it with him walking toward 0 and toward 90 degrees on the shore, the same tool):
//   +0x398 and +0x1b18: two 3 x 4 matrices (rows) with his place as their translation and his facing as their rotation;
//   +0x1fac: his facing in degrees (0 along +z, 90 along +x, as `pos` gives yaw).
// At the helm all three are set to the bow each frame (feel face_bow: bit 1 the angle, bit 2 the matrices), only while
// they agree with each other and his place (the fields checked each time: a game update that moved them, or another
// version's layout, is never written over). Seated, the renderer turns his body from his own facing to the bow anyway,
// so the seat looks the same either way; left at the helm's end, he faces the bow (where he sat).
#define FACE_MTX_A 0x398
#define FACE_MTX_B 0x1b18
#define FACE_YAW 0x1fac
static uint64_t g_face_writes, g_face_refused;
static bool g_face_checked;        // the three agreed when this turn at the helm began (cleared off the helm)
static bool face_player(uint64_t *player) {
    if (!g_site.player_info || !g_game_version || strcmp(g_game_version, "1.9.0")) return false;
    uint64_t pinfo = 0;
    return control_mem_peek(g_site.player_info, &pinfo, 8) && pinfo >= HEAP_BASE && control_mem_peek(pinfo + 0x60, player, 8) &&
           *player >= HEAP_BASE;
}
static bool face_mtx_ok(const float m[12], const double link[3], double *yaw) {
    for (int i = 0; i < 12; i++) if (!isfinite(m[i])) return false;
    if (fabs(m[3] - link[0]) > 1.0 || fabs(m[7] - link[1]) > 2.0 || fabs(m[11] - link[2]) > 1.0) return false;
    if (fabs(m[5] - 1.0f) > 0.02f || fabs(m[1]) > 0.02f || fabs(m[9]) > 0.02f) return false;  // (level: his up is the world's)
    *yaw = atan2(m[2], m[10]) * 57.29577951308232;  // (his front, the third column)
    return true;
}
static void face_link(double heading_deg) {
    uint64_t player = 0;
    double link[3], ya = 0, yb = 0;
    float a[12], b[12], yaw = 0;
    int mode = (int)lround(feel.face_bow);
    if (!face_player(&player) || !control_cell_get(&control_cell_player_pos, link)) return;
    // (the angle and the matrices must agree when a turn at the helm begins, before anything is written; after that each
    // is checked on its own, as a mode may write only one of them)
    if (!control_mem_peek(player + FACE_MTX_A, a, sizeof a) || !control_mem_peek(player + FACE_MTX_B, b, sizeof b) ||
        !control_mem_peek(player + FACE_YAW, &yaw, 4) || !face_mtx_ok(a, link, &ya) || !face_mtx_ok(b, link, &yb) ||
        !isfinite(yaw) || fabs(yaw) > 360.0f ||
        (!g_face_checked && (fabs(remainder(ya - yaw, 360.0)) > 2.0 || fabs(remainder(yb - yaw, 360.0)) > 2.0))) {
        if (g_face_refused++ < 4) LOG("[boat] Link's facing fields do not agree (%.1f %.1f %.1f): not written\n", ya, yb, (double)yaw);
        return;
    }
    g_face_checked = true;
    if (mode <= 0 || fabs(remainder(heading_deg - yaw, 360.0)) < 0.01) return;
    double r = heading_deg * 0.017453292519943295, c = cos(r), s = sin(r);
    // a turn about the vertical: his front (third column) along (sin, 0, cos), his side (first column) along (cos, 0, -sin)
    float rot[3][3] = {{(float)c, 0.0f, (float)s}, {0.0f, 1.0f, 0.0f}, {(float)-s, 0.0f, (float)c}};
    if (mode & 2) {
        for (int k = 0; k < 2; k++) {
            float *m = k ? b : a;
            for (int row = 0; row < 3; row++) for (int col = 0; col < 3; col++) m[4 * row + col] = rot[row][col];
            control_mem_poke(player + (k ? FACE_MTX_B : FACE_MTX_A), m, sizeof a);
        }
    }
    if (mode & 1) { float v = (float)remainder(heading_deg, 360.0); control_mem_poke(player + FACE_YAW, &v, 4); }
    g_face_writes++;
}

// ---- for the acceptance gates: the renderer's capture windows (tides_boat.h), and the swell at a point
static _Atomic uint64_t g_bones_until, g_waterh_until;
static _Atomic uint32_t g_bones_link[3];   // his root as float bits, set once a frame while the window is open
static void bones_link_set(void) {
    double p[3];
    if (!control_cell_get(&control_cell_player_pos, p)) return;
    for (int i = 0; i < 3; i++) { float f = (float)p[i]; uint32_t b; memcpy(&b, &f, 4); atomic_store_explicit(&g_bones_link[i], b, memory_order_relaxed); }
}
bool tides_bones_want(float link[3]) {
    uint64_t u = atomic_load_explicit(&g_bones_until, memory_order_relaxed);
    if (!u || plat_now_ns() > u) return false;
    for (int i = 0; i < 3; i++) { uint32_t b = atomic_load_explicit(&g_bones_link[i], memory_order_relaxed); memcpy(&link[i], &b, 4); }
    return true;
}
bool tides_waterh_want(void) {
    uint64_t u = atomic_load_explicit(&g_waterh_until, memory_order_relaxed);
    return u && plat_now_ns() <= u;
}
double tides_swell_at(double x, double z, bool *have) {
    double t = waves.n ? wave_time() : -1;
    if (have) *have = t >= 0;
    return t >= 0 ? wave_h(x, z, t) : 0.0;
}

void tides_boat_frame(void) {
    {   uint64_t u = atomic_load_explicit(&g_bones_until, memory_order_relaxed);
        if (u && plat_now_ns() <= u) bones_link_set();
    }
    prompt_frame();
    world_wind();
    sound_frame();
    haze_frame();
    if (g_camhold_on) { uint64_t e = control_cell_addr(&control_cell_camera_eye); if (e) control_mem_poke(e + g_camhold_off, &g_camhold_v, 4); }
    for (int i = 0; i < g_nhold; i++) control_mem_poke(g_hold[i].addr, &g_hold[i].v, 4);
    double l[3], p[3];
    if (!atomic_load_explicit(&helm, memory_order_relaxed)) {  // (standing up: the last 0.3 s of the seat, where he is now)
        cam_have = false; g_face_checked = false;
        seat_publish(g_seat_w > 0.0 && link_local(l, p) ? p : NULL, false);
        return;
    }
    if (!link_local(l, p)) { seat_publish(NULL, false); return; }
    if (!by_deck(l)) { seat_publish(p, false); tides_boat_helm_set(false); return; }
    seat_publish(p, true);
    if (feel.face_bow > 0.5) {
        double fx = 0, fz = 0;
        pthread_mutex_lock(&lock);
        bool ok = pose.ok;
        for (int i = 0; i < 3; i++) fx += pose.rot[i][0] * feel.bow[i], fz += pose.rot[i][2] * feel.bow[i];
        pthread_mutex_unlock(&lock);
        if (ok && hypot(fx, fz) > 0.2) face_link(atan2(fx, fz) * 57.29577951308232);
    }
    camera_follow();
    double dx = l[0] - helm_local[0], dz = l[2] - helm_local[2];
    if (feel.pin_slack <= 0 || dx * dx + dz * dz <= feel.pin_slack * feel.pin_slack) return;
    // back onto the spot, sideways only: his height is the deck's, which the game's own physics keeps
    double t[3] = {helm_local[0], l[1], helm_local[2]}, w[3];
    pthread_mutex_lock(&lock);
    for (int i = 0; i < 3; i++) w[i] = pose.pos[i] + pose.rot[0][i] * t[0] + pose.rot[1][i] * t[1] + pose.rot[2][i] * t[2];
    pthread_mutex_unlock(&lock);
    control_cell_set(&control_cell_player_pos, w);
    pins++;
}

// ---- the `boat` command (developer mode): state, helm, tuning, smoothness figures
static const struct { const char *name; size_t off; } feel_keys[] = {
#define K(n) {#n, offsetof(Feel, n)}
    K(top_speed), K(reverse_speed), K(accel_time), K(coast_time), K(brake_time), K(turn_rate), K(turn_time), K(turn_at_rest),
    K(turn_full_at), K(slip_time), K(level_time), K(blocked_slack), K(deck_x), K(deck_z), K(deck_up), K(deck_down), K(pin_slack),
    K(cam_follow), K(cam_lag), K(fov_kick), K(fov_fill), K(fov_time), K(cam_low), K(cam_low_time), K(cam_shake), K(moor_damp), K(moor_pull), K(moor_max),
    K(ride), K(ride_rest), K(ride_sink), K(ride_time_y), K(ride_time_r), K(ride_span_x), K(ride_span_z), K(ride_tilt), K(ride_i_time), K(ride_lean), K(ride_lean_max), K(ride_lift),
    K(wind_deg), K(wind_speed), K(wind_world), K(wind_rune), K(wind_turn_time), K(prompt_deck), K(wind_effect), K(fill_time), K(fill_surge), K(fill_kick), K(cam_push), K(swim), K(swim_lo), K(swim_top), K(swim_tilt), K(snd_wind), K(snd_sail), K(snd_spray), K(seat), K(seat_x), K(seat_y), K(seat_hip), K(seat_knee), K(seat_lean), K(seat_arm), K(seat_elbow), K(face_bow), K(haze_density), K(cutoff_m), K(cutoff_fade), K(haze_tone),
    {"sail", 0},  // (not in Feel: handled apart)
    {"helm_x", offsetof(Feel, helm)}, {"helm_y", offsetof(Feel, helm) + sizeof(double)}, {"helm_z", offsetof(Feel, helm) + 2 * sizeof(double)},
    {"bow_x", offsetof(Feel, bow)}, {"bow_y", offsetof(Feel, bow) + sizeof(double)}, {"bow_z", offsetof(Feel, bow) + 2 * sizeof(double)},
#undef K
};
static _Atomic uint64_t g_pick_until;  // (boat pick) until when the renderer logs the boat's draws
static _Atomic uint64_t g_drawset_until;
uint64_t tides_drawset(void) {
    uint64_t u = atomic_load_explicit(&g_drawset_until, memory_order_relaxed);
    if (!u) return 0;
    if (plat_now_ns() > u) { atomic_store(&g_drawset_until, 0); return 0; }
    return u;
}
static float g_pick_at[3]; static bool g_pick_use_at;  // (boat pickat: round a given point instead of the boat)
float tides_pick_box[6]; int tides_pick_box_on;      // (boat pickbox: every draw standing inside a box)
uint64_t tides_pick(float pos[3]) {
    uint64_t u = atomic_load_explicit(&g_pick_until, memory_order_relaxed);
    if (!u) return 0;
    if (plat_now_ns() > u) { atomic_store(&g_pick_until, 0); return 0; }
    if (g_pick_use_at) { pos[0] = g_pick_at[0], pos[1] = g_pick_at[1], pos[2] = g_pick_at[2]; return u; }
    float b[32];
    tides_shader_block(b);
    if (b[3] < 0.5f) return 0;
    pos[0] = b[0], pos[1] = b[1], pos[2] = b[2];
    return u;
}

static void floats_str(char *buf, size_t size, const float *f, int n) {
    size_t at = 0;
    buf[0] = 0;
    for (int i = 0; i < n && at + 20 < size; i++) at += (size_t)snprintf(buf + at, size - at, "%s%.6g", i ? " " : "", (double)f[i]);
}
// `boat bones` (ACCEPTANCE_GATES G02, tool T6): the skinning palettes the renderer drew on Link in its last whole frame,
// after the seat's move, with the boat's place and axes. Opens the renderer's capture window for a second; until a
// frame is there it answers ready false (ask again after a frame or two).
static void cmd_boat_bones(ControlReply *r) {
    static TidesBones tb;   // (commands run one at a time, on the presenting thread)
    bones_link_set();       // (his root at once, so the window's first frame has it)
    atomic_store(&g_bones_until, plat_now_ns() + 1000000000ull);
    bool ok = tides_bones_latest(&tb);
    control_field_bool(r, "ready", ok);
    if (!ok) return;
    size_t cap = (size_t)TIDES_BONES_MTX * 12 * 20 + 64;
    char *buf = malloc(cap), key[32];
    if (!buf) { control_fail(r, "out of memory"); return; }
    control_field_int(r, "frame", (int64_t)tb.frame);
    control_field_int(r, "npal", tb.npal); control_field_int(r, "dropped", tb.dropped);
    floats_str(buf, cap, tb.link, 3); control_field_str(r, "link", buf);
    control_field_bool(r, "seated", tb.seated != 0);
    if (tb.seated) {   // (the seat as the renderer used it in that frame: the bench's place, the boat's bow and up)
        control_field_num(r, "seat_w", tb.seat.w);
        floats_str(buf, cap, tb.seat.target, 3); control_field_str(r, "seat_target", buf);
        floats_str(buf, cap, tb.seat.fwd, 3); control_field_str(r, "seat_fwd", buf);
        floats_str(buf, cap, tb.seat.up, 3); control_field_str(r, "seat_up", buf);
        control_field_num(r, "seat_x", feel.seat_x); control_field_num(r, "seat_y", feel.seat_y);
    }
    pthread_mutex_lock(&lock);
    control_field_bool(r, "helm", atomic_load(&helm));
    if (pose.ok) {   // (the body's place and axes at the last physics step: rows = its own x (the bow), y (up), z)
        float bp[3] = {(float)pose.pos[0], (float)pose.pos[1], (float)pose.pos[2]}, br[9];
        for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) br[3 * i + k] = (float)pose.rot[i][k];
        floats_str(buf, cap, bp, 3); control_field_str(r, "boat_pos", buf);
        floats_str(buf, cap, br, 9); control_field_str(r, "boat_rot", buf);
    }
    pthread_mutex_unlock(&lock);
    for (int i = 0; i < tb.npal; i++) {
        const TidesBonePal *p = &tb.pal[i];
        int n = p->n < TIDES_BONES_MTX ? (int)p->n : TIDES_BONES_MTX;
        snprintf(key, sizeof key, "pal%d", i);
        snprintf(buf, cap, "%u %d %016llx %llx", p->n, p->moved, (unsigned long long)p->vs, (unsigned long long)p->addr);
        control_field_str(r, key, buf);   // matrices, moved (0 game, 1 seat, 2 swim), vertex shader, address
        snprintf(key, sizeof key, "pal%d_m", i);
        floats_str(buf, cap, &p->m[0][0], n * 12);
        control_field_str(r, key, buf);
    }
    free(buf);
}
// `waterh <x> <z>` (ACCEPTANCE_GATES G01b, tool T3): the still water surface the sea's vertex shaders draw at that
// point, from the water tiles of the renderer's last captured frame (the area must be streamed in round the camera, and
// our sea shaders on: the capture hangs on their draws), and the swell our shaders add there now.
static void cmd_waterh(int argc, char **argv, ControlReply *r) {
    atomic_store(&g_waterh_until, plat_now_ns() + 2000000000ull);
    if (argc == 3 && !strcmp(argv[1], "dump")) {   // (debugging: one captured draw's constants and textures)
        char *buf = malloc(8192);
        if (!buf) { control_fail(r, "out of memory"); return; }
        int n = tides_waterh_dump(atoi(argv[2]), buf, 8192);
        control_field_int(r, "tiles", n); control_field_str(r, "draw", buf);
        free(buf);
        return;
    }
    char *e1 = NULL, *e2 = NULL;
    double x = argc == 3 ? strtod(argv[1], &e1) : 0, z = argc == 3 ? strtod(argv[2], &e2) : 0;
    if (argc != 3 || e1 == argv[1] || *e1 || e2 == argv[2] || *e2 || !isfinite(x) || !isfinite(z)) {
        control_fail(r, "Usage: waterh <x> <z> | waterh dump <draw>"); return;
    }
    TidesWaterH w;
    tides_waterh_query(x, z, &w);
    bool have = false;
    double swell = tides_swell_at(x, z, &have);
    control_field_bool(r, "ready", w.ready);
    if (!w.ready) return;
    control_field_num(r, "x", x); control_field_num(r, "z", z);
    control_field_int(r, "frame", (int64_t)w.frame); control_field_int(r, "tiles", w.tiles);
    control_field_bool(r, "covered", w.covered);
    // has_water: a water tile holds the point, its height was read, and it stands above the ground there (when the
    // ground could be read too; otherwise the first two alone, and ground_ok says so)
    control_field_bool(r, "has_water", w.covered && w.tex_ok && (!w.ground_ok || w.depth > 0));
    control_field_bool(r, "tex_ok", w.tex_ok); control_field_bool(r, "ground_ok", w.ground_ok);
    if (w.why[0]) control_field_str(r, "why", w.why);
    if (w.covered) {
        control_field_num(r, "tile_x", w.tile_x); control_field_num(r, "tile_z", w.tile_z); control_field_num(r, "tile_size", w.tile_size);
        control_field_int(r, "layer", w.layer);
    }
    if (w.tex_ok) {
        control_field_num(r, "still_y", w.still_y); control_field_num(r, "fine_y", w.fine_y);
        control_field_num(r, "parent_y", w.parent_y); control_field_num(r, "morph", w.morph);
        char b[128]; snprintf(b, sizeof b, "%.6g %.6g %.6g %.6g", w.raw[0], w.raw[1], w.raw[2], w.raw[3]);
        control_field_str(r, "raw", b);
    }
    if (w.ground_ok) { control_field_num(r, "ground_y", w.ground_y); control_field_num(r, "depth", w.depth); }
    control_field_bool(r, "swell_on", have); control_field_num(r, "swell_y", swell);
}
static void cmd_boat(int argc, char **argv, ControlReply *r) {
    if (argc == 2 && !strcmp(argv[1], "bones")) { cmd_boat_bones(r); return; }
    if (argc == 2 && !strcmp(argv[1], "eyewater")) {  // (testing: the camera's eye against the shaders' water under it)
        double e[3], t = wave_time();
        if (!control_cell_get(&control_cell_camera_eye, e) || t < 0) { control_fail(r, "no camera or no wave set"); return; }
        double w = tides_sea_level() + wave_h(e[0], e[2], t);  // (the sea's level, plus the swell the shaders draw there)
        control_field_num(r, "eye_y", e[1]); control_field_num(r, "water_y", w); control_field_num(r, "sea_level", tides_sea_level()); control_field_num(r, "above", e[1] - w);
        return;
    }
    if ((argc == 4 || argc == 3) && !strcmp(argv[1], "camhold")) {  // (debugging: a float held at eye + offset every frame; "off")
        if (argc == 3) { g_camhold_on = false; return; }
        g_camhold_off = strtol(argv[2], NULL, 16); g_camhold_v = strtof(argv[3], NULL); g_camhold_on = true;
        return;
    }
    if (argc == 4 && !strcmp(argv[1], "camset")) {  // (debugging: one float at the camera eye's address + a signed hex offset)
        uint64_t e = control_cell_addr(&control_cell_camera_eye);
        long off = strtol(argv[2], NULL, 16); char *end; float v = strtof(argv[3], &end);
        if (!e || off < -0x2000 || off > 0x2000 || *end || !isfinite(v) || !control_mem_poke(e + off, &v, 4)) { control_fail(r, "Usage: boat camset <hex offset> <float>"); return; }
        control_field_num(r, "set", v);
        return;
    }
    if (argc == 4 && !strcmp(argv[1], "cam")) {  // (debugging, the camera: floats at the camera eye's address + a signed hex offset)
        uint64_t e = control_cell_addr(&control_cell_camera_eye);
        long off = strtol(argv[2], NULL, 16); unsigned long n = strtoul(argv[3], NULL, 10);
        float f[64];
        if (!e || n < 1 || n > 64 || off < -0x2000 || off > 0x2000 || !control_mem_peek(e + off, f, n * 4)) { control_fail(r, "Usage: boat cam <hex offset> <count 1..64>"); return; }
        char buf[64 * 18] = {0}; size_t at = 0;
        for (unsigned long i = 0; i < n; i++) at += (size_t)snprintf(buf + at, sizeof buf - at, "%s%.6g", i ? " " : "", f[i]);
        control_field_str(r, "floats", buf);
        control_field_num(r, "eye_addr_low", (double)(e & 0xffffff));
        return;
    }
    if (argc == 4 && !strcmp(argv[1], "wm")) {  // (debugging, the wind: floats of the world manager, ksys::world::Manager)
        uint64_t wm = 0;
        unsigned long off = strtoul(argv[2], NULL, 16), n = strtoul(argv[3], NULL, 10);
        if (!g_site.world_mgr || !control_mem_peek(g_site.world_mgr, &wm, 8) || !wm || n < 1 || n > 64 || off > 0x2000) {
            control_fail(r, "Usage: boat wm <hex offset> <count 1..64> (no world manager yet?)"); return;
        }
        float f[64];
        if (!control_mem_peek(wm + off, f, n * 4)) { control_fail(r, "not readable"); return; }
        char buf[64 * 18] = {0}; size_t at = 0;
        for (unsigned long i = 0; i < n; i++) at += (size_t)snprintf(buf + at, sizeof buf - at, "%s%.6g", i ? " " : "", f[i]);
        control_field_str(r, "floats", buf);
        uint32_t u[64]; memcpy(u, f, n * 4); at = 0; buf[0] = 0;
        for (unsigned long i = 0; i < n; i++) at += (size_t)snprintf(buf + at, sizeof buf - at, "%s%08x", i ? " " : "", u[i]);
        control_field_str(r, "hex", buf);
        return;
    }
    if ((argc == 3 || argc == 4) && !strcmp(argv[1], "hold")) {  // (debugging: a float held at an address every frame; "hold off")
        if (argc == 3) { g_nhold = 0; control_field_num(r, "holds", 0); return; }
        uint64_t a = strtoull(argv[2], NULL, 16); float v = strtof(argv[3], NULL);
        if (g_nhold >= 16 || a < GUEST_LO || a + 4 > GUEST_HI || !isfinite(v)) { control_fail(r, "Usage: boat hold <hex addr> <float> | boat hold off (16 at most)"); return; }
        g_hold[g_nhold].addr = a; g_hold[g_nhold].v = v; g_nhold++;
        control_field_num(r, "holds", g_nhold);
        return;
    }
    if (argc == 2 && !strcmp(argv[1], "fovfind")) {  // (debugging, the field of view: once to start, again for the places)
        static bool started;
        uint64_t out[64]; size_t n = 0;
        int st = control_mem_find_vec3_poll(out, 64, &n);
        if (st == 1) { control_field_str(r, "status", "running"); return; }
        if (st == 2 && started) {
            char buf[64 * 80] = {0}; size_t at = 0;
            for (size_t i = 0; i < n; i++) {
                float f[8] = {0};
                control_mem_peek(out[i] - 8, f, sizeof f);
                at += (size_t)snprintf(buf + at, sizeof buf - at, "%s%llx:%.5g,%.5g|%.6g,%.6g,%.6g,%.6g|%.5g,%.5g", i ? ";" : "",
                                       (unsigned long long)out[i], f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7]);
            }
            control_field_num(r, "found", (double)n); control_field_str(r, "places", buf);
            started = false; return;
        }
        started = control_mem_find_proj_start();
        control_field_str(r, "status", started ? "started" : "busy");
        return;
    }
    if (argc == 2 && !strcmp(argv[1], "drawset")) {  // (debugging: 2 s of the main view's shader pairs, as [boat draws] lines)
        LOG("[boat draws] window\n");
        atomic_store(&g_drawset_until, plat_now_ns() + 2000000000ull);
        control_field_str(r, "status", "listing: 2 s of the main view's shader pairs, as [boat draws] lines in the log");
        return;
    }
    if (argc == 8 && !strcmp(argv[1], "pickbox")) {  // (debugging: every draw whose matrix stands inside x0 x1 y0 y1 z0 z1)
        for (int i = 0; i < 6; i++) tides_pick_box[i] = strtof(argv[2 + i], NULL);
        g_pick_at[0] = 0.5f * (tides_pick_box[0] + tides_pick_box[1]); g_pick_at[1] = 0.5f * (tides_pick_box[2] + tides_pick_box[3]);
        g_pick_at[2] = 0.5f * (tides_pick_box[4] + tides_pick_box[5]);
        g_pick_use_at = true; tides_pick_box_on = 1;
        LOG("[boat pick] box %.1f %.1f  %.1f %.1f  %.1f %.1f\n", tides_pick_box[0], tides_pick_box[1], tides_pick_box[2], tides_pick_box[3], tides_pick_box[4], tides_pick_box[5]);
        atomic_store(&g_pick_until, plat_now_ns() + 2000000000ull);
        control_field_str(r, "status", "picking: 2 s of the draws standing in that box, as [boat pick] lines in the log");
        return;
    }
    if (argc == 5 && !strcmp(argv[1], "pickat")) {  // (debugging: as pick, round the point x y z)
        tides_pick_box_on = 0;
        for (int i = 0; i < 3; i++) g_pick_at[i] = strtof(argv[2 + i], NULL);
        g_pick_use_at = true;
        LOG("[boat pick] round %.2f %.2f %.2f\n", g_pick_at[0], g_pick_at[1], g_pick_at[2]);   // (a mark: where each window starts)
        atomic_store(&g_pick_until, plat_now_ns() + 2000000000ull);
        control_field_str(r, "status", "picking: 2 s of the draws round that point, as [boat pick] lines in the log");
        return;
    }
    if (argc == 2 && !strcmp(argv[1], "pick")) {
        g_pick_use_at = false; tides_pick_box_on = 0;
        atomic_store(&g_pick_until, plat_now_ns() + 2000000000ull);
        control_field_str(r, "status", "picking: 2 s of the boat's draws, as [boat pick] lines in the log");
        return;
    }
    if (argc == 3 && !strcmp(argv[1], "helm") && (!strcmp(argv[2], "on") || !strcmp(argv[2], "off"))) {
        bool want = !strcmp(argv[2], "on");
        if (tides_boat_helm_set(want) != want) { control_fail(r, "Link is not on the raft's deck"); return; }
    } else if ((argc == 4 && !strcmp(argv[1], "set")) || (argc == 3 && strcmp(argv[1], "stats") && strcmp(argv[1], "helm"))) {
        const char *key = argv[argc - 2], *val = argv[argc - 1];
        size_t i = 0, n = sizeof feel_keys / sizeof *feel_keys;
        while (i < n && strcmp(feel_keys[i].name, key)) i++;
        char *end;
        double v = strtod(val, &end);
        if (i < n && !strcmp(key, "ride_rest") && !strcmp(val, "auto")) v = NAN, end = (char *)val + 4;  // (back to the sea's level)
        else if (i == n || end == val || *end || !isfinite(v)) { control_fail(r, "Usage: boat <name> <number> (boat feel lists the names)"); return; }
        pthread_mutex_lock(&lock);
        if (!strcmp(key, "sail")) g_sail = v < 0 ? 0 : v > 1 ? 1 : v;
        else *(double *)((char *)&feel + feel_keys[i].off) = v;
        pthread_mutex_unlock(&lock);
    } else if (argc == 3 && !strcmp(argv[1], "stats") && !strcmp(argv[2], "reset")) {
        pthread_mutex_lock(&lock);
        stats.n = stats.flips = 0; stats.max_dv = stats.max_dw = stats.max_tilt = stats.max_w = stats.max_v = 0;
        pthread_mutex_unlock(&lock);
    } else if (argc == 2 && !strcmp(argv[1], "feel")) {
        for (size_t i = 0; i < sizeof feel_keys / sizeof *feel_keys; i++)
            control_field_num(r, feel_keys[i].name, !strcmp(feel_keys[i].name, "sail") ? g_sail : !strcmp(feel_keys[i].name, "ride_rest") ? ride_rest_now() :
                              *(double *)((char *)&feel + feel_keys[i].off));
        control_field_bool(r, "ride_rest_auto", !isfinite(feel.ride_rest));   // (true: the sea's level + 0.008, not set outright)
        control_field_num(r, "sea_level", tides_sea_level());
        return;
    } else if (argc != 1) {
        control_fail(r, "Usage: boat [helm on|off | <name> <number> | feel | stats reset]");
        return;
    }
    double l[3] = {0}, p[3] = {0};
    bool link = link_local(l, p);
    pthread_mutex_lock(&lock);
    control_field_bool(r, "found", g_body != 0);
    control_field_bool(r, "helm", atomic_load(&helm));
    if (pose.ok) {
        double bx = 0, bz = 0;
        for (int i = 0; i < 3; i++) bx += pose.rot[i][0] * feel.bow[i], bz += pose.rot[i][2] * feel.bow[i];
        control_field_num(r, "x", pose.pos[0]); control_field_num(r, "y", pose.pos[1]); control_field_num(r, "z", pose.pos[2]);
        control_field_num(r, "heading", atan2(bx, bz) * 57.29577951308232);  // (as `pos`: 0 looks along +z, 90 along +x)
        control_field_num(r, "clock", clock_now());  // the sea's wave clock as the renderer last noted it (0: never)
        control_field_bool(r, "riding", g_riding);   // the body follows the waves (a wave set loaded, a clock)
        control_field_num(r, "water", g_ride_h);     // the water's height under the hull, m over still water
        control_field_num(r, "waves", waves.n);
        control_field_num(r, "speed", pose.vel[0] * bx / hypot(bx, bz) + pose.vel[2] * bz / hypot(bx, bz));
        control_field_num(r, "vy", pose.vel[1]);
        control_field_num(r, "turn", pose.ang[1] * 57.29577951308232);
        control_field_num(r, "tilt", acos(fmin(1.0, fmax(-1.0, pose.rot[1][1]))) * 57.29577951308232);
        control_field_num(r, "sail", g_sail);
        control_field_bool(r, "moored", g_moored);
        control_field_num(r, "speed_kept", g_speed);
        control_field_num(r, "turn_kept", g_turn * 57.29577951308232);
        control_field_int(r, "steps", (int64_t)pose.steps);
    }
    if (link) {
        control_field_num(r, "link_x", l[0]); control_field_num(r, "link_y", l[1]); control_field_num(r, "link_z", l[2]);
        control_field_num(r, "ride_lean_now", g_ride_lean_deg);
        control_field_num(r, "fill", g_fill);
        control_field_num(r, "wind_deg", feel.wind_deg); control_field_num(r, "wind_now", wind_now_deg()); control_field_num(r, "wind_set", g_wind_set_n);
        control_field_num(r, "speed_want", g_want_prev);
        control_field_num(r, "cam_lag_deg", g_cam_lag_deg);
        control_field_num(r, "fov_kick", g_fov_kick);
        { double f; if (control_cell_get(&control_cell_camera_fovy, &f)) control_field_num(r, "fov_deg", f * 57.2957795); }
        control_field_bool(r, "swimming", g_swim_now); control_field_num(r, "swim_dy", g_swim_dy * g_swim_w);
        control_field_num(r, "swim_t", waves.n ? wave_time() : -2); control_field_num(r, "swim_waves", waves.n);
        control_field_num(r, "swim_k", depth_k(p[0], p[2])); control_field_num(r, "swim_y", p[1]);  // (what the stick asks, the wind's share in: before the wind catch's surge)
        {   double e[3], t[3];
            if (control_cell_get(&control_cell_camera_eye, e) && control_cell_get(&control_cell_camera_target, t))
                control_field_num(r, "cam_dist", sqrt((t[0] - e[0]) * (t[0] - e[0]) + (t[1] - e[1]) * (t[1] - e[1]) + (t[2] - e[2]) * (t[2] - e[2])));
        }
        control_field_num(r, "seat_w", g_seat_w); control_field_num(r, "seat_lean", g_seat_lean * 57.29577951308232);
        control_field_bool(r, "on_deck", pose.ok && on_deck(l));
    }
    control_field_int(r, "pins", (int64_t)pins);
    {   // (item 5) Link's facing as the game holds it now (degrees, as heading), and the facing writes
        uint64_t pl = 0; float fy = 0, fm[12];
        if (face_player(&pl) && control_mem_peek(pl + FACE_YAW, &fy, 4)) control_field_num(r, "link_face", fy);
        if (pl && control_mem_peek(pl + FACE_MTX_A, fm, sizeof fm)) control_field_num(r, "link_face_mtx", atan2(fm[2], fm[10]) * 57.29577951308232);
        control_field_int(r, "face_writes", (int64_t)g_face_writes); control_field_int(r, "face_refused", (int64_t)g_face_refused);
        uint64_t st[4]; tides_seat_stats(st);   // (item 2) how his other palettes were seated
        control_field_int(r, "seat_exact", (int64_t)st[0]); control_field_int(r, "seat_moved", (int64_t)st[1]);
        control_field_int(r, "seat_upper", (int64_t)st[2]); control_field_int(r, "seat_pal", (int64_t)st[3]);
    }
    control_field_bool(r, "helm_paused", atomic_load(&helm_paused));
    control_field_num(r, "stick_x", atomic_load(&in_x) / 32767.0); control_field_num(r, "stick_y", atomic_load(&in_y) / 32767.0);
    control_field_int(r, "cam_turns", (int64_t)cam_turns);
    control_field_bool(r, "prompt_ride", prompt.at[0] != 0); control_field_bool(r, "prompt_leave", prompt.at[1] != 0);
    control_field_int(r, "stats_steps", (int64_t)stats.n);
    control_field_num(r, "max_speed_step", stats.max_dv);                       // m/s: the largest change of speed in one step
    control_field_num(r, "max_turn_step", stats.max_dw * 57.29577951308232);    // degrees / s: the largest change of turn rate in one step
    control_field_int(r, "turn_flips", (int64_t)stats.flips);
    control_field_num(r, "max_tilt", stats.max_tilt);
    control_field_num(r, "max_turn", stats.max_w * 57.29577951308232);
    control_field_num(r, "max_speed", stats.max_v);
    pthread_mutex_unlock(&lock);
}

// `get` / `set sea_level | haze_density | cutoff_m | cutoff_fade_m | haze_tone` (runtime/control_settings.c asks here first)
bool tides_setting(const char *key, const char *value, double *out) {
    if (!strcmp(key, "sea_level")) {   // (the one sea level, above: from -1000 to 10000 m)
        if (value) {
            char *end; double v = strtod(value, &end);
            if (end == value || *end || !(v >= SEA_LEVEL_MIN && v <= SEA_LEVEL_MAX)) return false;
            sea_level_set(v);
        }
        *out = tides_sea_level();
        return true;
    }
    if (strcmp(key, "haze_density") && strcmp(key, "cutoff_m") && strcmp(key, "cutoff_fade_m") && strcmp(key, "haze_tone")) return false;
    double *p = !strcmp(key, "haze_density") ? &feel.haze_density : !strcmp(key, "cutoff_m") ? &feel.cutoff_m
              : !strcmp(key, "cutoff_fade_m") ? &feel.cutoff_fade : &feel.haze_tone;
    haze_load();   // (the mod's values first: a `set` then holds over them)
    if (value) {
        char *end; double v = strtod(value, &end);
        if (end == value || *end || !isfinite(v)) return false;
        if (!haze_values_ok(p == &feel.haze_density ? v : 0, p == &feel.cutoff_m ? v : 0, p == &feel.cutoff_fade ? v : 200,
                            p == &feel.haze_tone ? v : 1)) return false;
        pthread_mutex_lock(&lock); *p = v; pthread_mutex_unlock(&lock);
    }
    *out = *p;
    return true;
}

void tides_boat_control_init(void) {
    static const ControlCmd cmds[] = {
        {"boat", "[helm on|off | <name> <number> | feel | stats reset | pick]",
         "Tides: the raft's place, heading, speed and turn rate, the helm, its tuning and the smoothness figures", cmd_boat},
        {"waterh", "<x> <z>", "Tides: the still water surface the sea is drawn at there (still_y), the swell on top (swell_y), has_water",
         cmd_waterh},
    };
    control_register(cmds, (int)(sizeof cmds / sizeof *cmds));
}
