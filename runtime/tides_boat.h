// Tides of the Wild: the helm (runtime/tides_boat.c). Link boards the game's own sail raft and steers it.
#pragma once
#include <stdbool.h>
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
