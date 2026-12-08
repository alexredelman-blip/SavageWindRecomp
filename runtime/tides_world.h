// Tides of the Wild: the grown world (runtime/tides_world.c; the patches are tools/tides_world.py).
#pragma once
#include <stdint.h>

void tides_world_step(uint64_t world);   // a physics world's step (runtime/hle/framepace.c): the `world bodies` command walks them
void tides_world_control_init(void);     // the `world` command (developer mode)
