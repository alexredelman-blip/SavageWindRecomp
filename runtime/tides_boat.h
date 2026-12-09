// Tides of the Wild: the helm (runtime/tides_boat.c). Link boards the game's own sail raft and steers it.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Once per step of a physics world, before the step (rt_phys_tick). ratio: the step's length in console frames.
void tides_boat_step(uint64_t world, float ratio);
// Where the game's input has been put together (runtime/hle/input.c). lx, ly NULL: buttons only.
void tides_boat_input(uint64_t *buttons, int32_t *lx, int32_t *ly, bool in_play);
// Once per presented frame.
void tides_boat_frame(void);
// Take or leave the helm; returns the new state (taking it fails when Link is not on the deck).
bool tides_boat_helm_set(bool want);
void tides_boat_control_init(void);  // the `boat` command (developer mode)

// The boat's state, for code that follows it (the sailing camera, effects, sound). Safe from any thread.
typedef struct {
    bool found;       // the raft is in the world (the rest is 0 when not)
    bool helm;        // Link is at the helm
    bool moored;      // at rest with nobody at the helm
    float pos[3];     // the raft's place (x, y, z; its body's centre)
    float heading;    // where the bow points, degrees: 0 along +z, 90 along +x (as `pos` gives yaw)
    float speed;      // m/s along the bow (negative astern)
    float turn;       // degrees per second about the vertical (positive to port)
    float sail;       // 0 down .. 1 fully up
    float top_speed;  // m/s at full stick with the sail up (the tuning value), to scale effects by speed / top_speed
} TidesBoatState;
bool tides_boat_state(TidesBoatState *out);
void tides_boat_sail_set(double sail);  // 0..1

// For our own shaders (Tides water W4; the renderer appends these 32 floats to the per-draw tint at binding 19, so a
// shader of ours declaring `vec4 ltint[10]` reads them as ltint[2..9]; one declaring [8] reads the first 24; translated
// shaders declare [2] and never see them):
//   [0..2] the boat's body centre (x, y, z), [3] 1 when the boat is found (0: floats 0..20 are meaningless)
//   [4..5] the bow's level direction (x, z), [6] the speed along the bow (m/s), [7] the sea's wave clock (see below)
//   [8..15] where the body centre was about 1.5, 3, 4.5 and 6 s before (x, z pairs: the wake's path)
//   [16..17] the way the wind blows (level, unit x, z), [18] its speed (m/s), [19] the sail's height (0 down .. 1 up)
//   [20] the wind catch (BFS 4): 1 when the sail fills from slow, falling to 0 over feel.fill_time
// The sea haze and the far cutoff (G08; valid with or without the boat; all 0 = none):
//   [21] the haze's density (1/m), [22] the cutoff (m from the camera), [30] the fade before the cutoff (m),
//   [31] the haze's tone (its colour as a share of the low sky's)
//   [28..29] the sine and cosine of the camera's pitch (positive: looking up)
//   and, filled by the renderer (this function leaves them 0): [23] 1 when the game's own distance blur is kept,
//   [24..25] the view depth in metres of the scene's linear depth d: d x [24] + [25], [26..27] the tangents of half the
//   view's width and height (the second negative where the picture's rows run downward)
// Safe from any thread (the renderer calls it per draw); a copy, never torn worse than one step old.
void tides_shader_block(float out[32]);
bool tides_haze_on(void);       // a haze density or a cutoff is set
double tides_cutoff_m(void);    // the cutoff (m; 0: none), for the game's own draw distances (draw_distance.c)
// The sea's wave clock: cb4[37][0] of a draw whose swapped vertex shader carries the comment "tides:clock" (the water
// vertex shaders that move the swell read their time there), noted by the renderer as it draws.
void tides_note_clock(float clock);
// (debugging) `boat pick`: for 2 s the renderer logs the shaders of every draw whose constants hold a matrix standing at
// the boat (finding the boat's own draws). Nonzero while a pick runs (its stamp), with the boat's place.
uint64_t tides_pick(float pos[3]);
// (debugging) `boat pickbox x0 x1 y0 y1 z0 z1`: as pick, every draw whose matrix stands inside that box (tides_pick_box[6];
// tides_pick_box_on while such a pick runs).
extern float tides_pick_box[6];
extern int tides_pick_box_on;
// Link seated at the helm (BOAT_FEEL_SPEC 5 Dec item 3). A stand-in pose until the authored clip (plan AN-N01): the
// renderer moves the game's own skinning matrices of Link's models (nvn/vulkan/exec.c, tides_seat_patch): his hips onto
// the bench facing the bow, the thighs forward, the knees bent, the feet flat; everything else on him follows his hips.
// Filled while Link is at the helm and the feel key `seat` is on; safe from any thread.
typedef struct {
    float link[3];         // his root: the game's player position (world)
    float target[3];       // where his Waist joint goes (world): the bench
    float fwd[3], up[3];   // the boat's bow and up (world)
    float hip, knee;       // radians: the thighs swung forward from hanging; the knees bent back from straight
    float w;               // 0..1: how far he has sat down (sitting down takes 0.45 s, standing up 0.3 s)
    float lean;            // radians: his upper body leaning into a turn, toward his right when positive (the stick)
    float arm, elbow;      // radians: his upper arms swung forward, his elbows bent further (hands toward his knees)
} TidesSeat;
bool tides_seat(TidesSeat *out);
// (the renderer) how Link's other palettes were seated so far: matrices matched to this frame's body, matched to an
// earlier frame's body, given the upper body's move alone; and palettes (`boat` seat_exact, seat_moved, seat_upper, seat_pal)
void tides_seat_stats(uint64_t out[4]);
// Link swimming in the sea rides the swell our shaders draw (BOAT_FEEL_SPEC 6, 5 Dec): the game's own water is flat, so
// the renderer lifts and tilts all of Link's models (tides_seat_patch, as the seat) by the swell at his place.
typedef struct {
    float link[3];         // his root (the game's player position)
    float dy;              // m: lifted by the swell's height there
    float sx, sz;          // the swell's slope there along x and z (m per m), to tilt him with it
} TidesSwim;
bool tides_swim(TidesSwim *out);
// (debugging) `boat drawset`: while its window is open (a stamp, 0 when shut) the renderer logs each distinct pair of
// shaders drawn in the main view, once
uint64_t tides_drawset(void);
// The boat's sounds (runtime/tides_sound.c; BOAT_FEEL_SPEC 7), fed once per presented frame by tides_boat_frame
typedef struct {
    double dt;            // s since the last frame
    bool active;          // Link at the helm
    double speed, top;    // m/s along the bow; top speed
    bool fill_started;    // the wind catch began this frame
    double rocking;       // rad/s: how fast the hull turns (roll, pitch, yaw)
    double heave;         // m/s: the hull's vertical speed (negative: dropping into a trough)
    double wind_gain, sail_gain, spray_gain;  // the feel keys snd_wind, snd_sail, snd_spray
} TidesSoundState;
void tides_sound_frame(const TidesSoundState *st);

// ---- for the acceptance gates (01 START HERE/ACCEPTANCE_GATES.md): what the renderer drew, read back by commands
// `boat bones` (G02): the skinning palettes drawn on Link in one frame, as the vertex shaders got them (after the seat's
// or the swim's move). The renderer keeps them only while a capture window is open (tides_bones_want; `boat bones` opens
// it for a second), so nothing is copied in normal play.
#define TIDES_BONES_PAL 24
#define TIDES_BONES_MTX 128
typedef struct {
    uint64_t addr, vs;       // the palette's place in the game's memory; the vertex shader's text hash (as `boat pick`)
    uint32_t n;              // matrices bound (m holds the first TIDES_BONES_MTX at most)
    int moved;               // 0: as the game made it, 1: moved by the seat, 2: by the swim
    float m[TIDES_BONES_MTX][12];  // 3 x 4, row by row (world space; a smooth matrix is bone x inverse bind)
} TidesBonePal;
typedef struct {
    uint64_t frame;          // the presented frame's count
    int npal, dropped;       // palettes kept; palettes on him beyond TIDES_BONES_PAL
    float link[3];           // his root (the game's player position) as the renderer used it
    int seated;              // the seat was on in that frame (seat holds it)
    TidesSeat seat;
    TidesBonePal pal[TIDES_BONES_PAL];
} TidesBones;
bool tides_bones_want(float link[3]);    // (tides_boat.c) a capture window is open; his root now
bool tides_bones_latest(TidesBones *out); // (the renderer) the last whole frame captured; false: none yet
// `waterh <x> <z>` (G01b): the still water surface the sea's vertex shaders place their vertices at, worked out from
// the constants and height textures of the water tiles drawn in one frame (the renderer keeps those while a window is
// open: tides_waterh_want). The swell our shaders add on top is reported apart (tides_swell_at).
typedef struct {
    bool ready;              // a captured frame is there (false: ask again in a moment)
    bool covered;            // a water tile drawn in that frame holds the point
    bool tex_ok, ground_ok;  // the water height texel / the ground height texel could be read from the game's memory
    double still_y, fine_y, parent_y, morph;  // the surface as drawn (fine and parent blended by morph), and its parts
    double ground_y, depth;  // the ground under it by the same shader's reading, and still_y - ground_y
    double tile_x, tile_z, tile_size;  // the tile used (the smallest that holds the point)
    double raw[4];           // the water texel's channels as the shader reads them (0..1)
    int layer, tiles;        // its layer of the height texture array; water tiles drawn in the frame
    uint64_t frame;
    char why[96];            // when a texel could not be read: the reason
} TidesWaterH;
bool tides_waterh_want(void);            // (tides_boat.c) a capture window is open
void tides_waterh_query(double x, double z, TidesWaterH *out);  // (the renderer)
int tides_waterh_dump(int index, char *buf, size_t size);       // (debugging) draw `index`'s constants and textures; the count
double tides_swell_at(double x, double z, bool *have);          // (tides_boat.c) the swell's height there now (m over still)
// The sea's level (m): the mod's romfs/Tides/SeaLevel.txt (one number), SAVAGEWIND_TIDES_SEA_LEVEL over it, `set
// sea_level <m>` while playing; 245 without any of them. The boat's rest height, the swimmer's swell and `boat eyewater`
// stand on it. Safe from any thread.
double tides_sea_level(void);
// `get` / `set` of the Tides keys sea_level (above), haze_density, cutoff_m, cutoff_fade_m and haze_tone (G08; tides_boat.c Feel):
// false when key is not one of them, or value (NULL: read) is not a number from 0 up; *out: the value now
bool tides_setting(const char *key, const char *value, double *out);
