// Tides of the Wild (G08): the sea haze and the far cutoff in the game's distance blur pass (tides_haze.c).
#pragma once
#include <stdbool.h>

// The distance blur's fragment source `s` (the translation, or the copy exec.c's blur fix made of it) with the haze's
// lines added: a new string the caller frees. NULL: not that shader (fragment: a fragment stage; ntex: the textures it
// reads), not a translation these lines fit, or SAVAGEWIND_TIDES_NO_HAZE is set.
char *tides_haze_source(const char *s, bool fragment, int ntex);
