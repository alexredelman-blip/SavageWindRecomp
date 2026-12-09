// Tides of the Wild: the grown world (runtime/tides_world.c; the patches are tools/tides_world.py).
#pragma once
#include <stdint.h>

void tides_world_step(uint64_t world);   // a physics world's step (runtime/hle/framepace.c): the `world bodies` command walks them
void tides_world_control_init(void);     // the `world` command (developer mode)
float tides_world_map_scale(void);  // (the map screen's scale of the world: 1 = the game's own)
