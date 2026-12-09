// Tides of the Wild: the grown world (MainField 16 x 12 sections of 1 km: x -8000..8000, z -6000..6000, where BotW has
// 10 x 8: x -5000..5000, z -4000..4000). The C that tools/tides_world.py's patches call. The frame and every name are
// the mod's contract (its tools/world_frame.py): vanilla sections keep their names, the new columns are X Y Z before
// A and K L M after J, the new rows -1 and 0 before 1, 9 and 10 after 8.
//
// A section's coordinates in the game's own interfaces stay "vanilla origin" (column 0 is A, row index 0 is row 1),
// signed; an array index counts from the grown frame's corner: (column + 3) * 12 + (row index + 2).
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <math.h>
#include <stdio.h>

#include "control.h"
#include "control_mem.h"
#include "cpu.h"
#include "game_sites.h"
#include "hle.h"
#include "mods.h"
#include "rt.h"
#include "tides_world.h"

enum { TW_W = 16, TW_H = 12, TW_OX = 3, TW_OZ = 2 };

// ---- flags of a 32 / 64 bit compare (SUBS), in bits 31..28, and an AArch64 condition on them
uint64_t rt_tides_subs32(uint32_t a, uint32_t b) {
    uint32_t r = a - b;
    return (uint64_t)(r >> 31) << 31 | (uint64_t)(r == 0) << 30 | (uint64_t)(a >= b) << 29 |
           (uint64_t)(((a ^ b) & (a ^ r)) >> 31) << 28;
}

uint64_t rt_tides_subs64(uint64_t a, uint64_t b) {
    uint64_t r = a - b;
    return (r >> 63) << 31 | (uint64_t)(r == 0) << 30 | (uint64_t)(a >= b) << 29 | (((a ^ b) & (a ^ r)) >> 63) << 28;
}

int rt_tides_cond(uint64_t nzcv, int cond) {
    int n = (nzcv >> 31) & 1, z = (nzcv >> 30) & 1, cy = (nzcv >> 29) & 1, v = (nzcv >> 28) & 1, r;
    switch (cond >> 1) {
    case 0: r = z; break;
    case 1: r = cy; break;
    case 2: r = n; break;
    case 3: r = v; break;
    case 4: r = cy && !z; break;
    case 5: r = n == v; break;
    case 6: r = n == v && !z; break;
    default: return 1;
    }
    return (cond & 1) ? !r : r;
}

// ---- section names: the column's letter, and back; the row's number as text (may be negative, or two digits)
static const char k_letters[TW_W + 1] = "XYZABCDEFGHIJKLM";

uint32_t rt_tides_world_letter(int32_t column) {
    int i = column + TW_OX;
    return i >= 0 && i < TW_W ? (uint32_t)k_letters[i] : (uint32_t)('A' + column);
}

uint32_t rt_tides_world_column(uint32_t letter) {
    const char *p = letter && letter < 0x80 ? strchr(k_letters, (int)letter) : NULL;
    return p ? (uint32_t)((int)(p - k_letters) - TW_OX) : letter - 'A';
}

// (the game then subtracts '1' from this for the row's index: "1" -> 0, "-1" -> -2, "10" -> 9; no text -> as before)
uint32_t rt_tides_world_row_char(uint64_t text) {
    const char *s = (const char *)(uintptr_t)text;
    if (!s || !*s) return 0;
    return (uint32_t)(atoi(s) + '0');
}

// ---- does a section have a map unit: the game's own 80 as the game says; a new one when the stage is MainField and a
// mod holds its Static or Dynamic unit file (the game's own copy of them is the add-on content's, or the base's)
#define MAINFIELD_STAGE_VTABLE 0x7001cc80a8ull  // (1.9.0: the MainField stage's map unit interface; its field name at +0x1a8)
#define GRID_STAGE_VTABLE 0x7001d32be8ull       // (1.9.0: the other grid stage interface, the one the map unit manager gets
                                                //  for MainField in play, measured 8 Dec; its field name at +0x70)
static int8_t s_unit_known[TW_W][TW_H];         // 0: not asked yet, 1: there, 2: not there

uint32_t rt_tides_world_unit_exists(uint64_t stage, int32_t column, int32_t row, uint32_t named) {
    if (!(named & 1)) return 0;
    if (column >= 0 && column < 10 && row >= 0 && row < 8) return 1;
    int i = column + TW_OX, j = row + TW_OZ;
    static int said;
    if (i < 0 || i >= TW_W || j < 0 || j >= TW_H) return 0;
    uint64_t vt = LD64(stage);
    const char *field = vt == MAINFIELD_STAGE_VTABLE ? (const char *)(uintptr_t)LD64(stage + 0x1a8)
                      : vt == GRID_STAGE_VTABLE ? (const char *)(uintptr_t)LD64(stage + 0x70) : NULL;
    if (!field || strcmp(field, "MainField")) {
        if (!said++) LOG("[tides world] new sections: none on this stage (interface %llx, field %s)\n", (unsigned long long)LD64(stage), field ? field : "?");
        return 0;
    }
    if (!s_unit_known[i][j]) {
        static const char *const subs[] = {"aoc/0010/", ""}, *const kinds[] = {"Static", "Dynamic"};
        char rel[96], host[1024];
        bool there = false;
        for (int a = 0; a < 2 && !there; a++)
            for (int k = 0; k < 2 && !there; k++) {
                snprintf(rel, sizeof rel, "Map/MainField/%c-%d/%c-%d_%s.smubin", k_letters[i], row + 1, k_letters[i], row + 1, kinds[k]);
                there = mods_find_file(subs[a], rel, host, sizeof host, NULL, 0);
            }
        if (there) {  // (the game loads every unit's TeraTree file at the stage's start and crashes without one: run r5)
            char host2[1024];
            bool tree = false;
            for (int a = 0; a < 2 && !tree; a++) {
                snprintf(rel, sizeof rel, "Map/MainField/%c-%d/%c-%d_TeraTree.sblwp", k_letters[i], row + 1, k_letters[i], row + 1);
                tree = mods_find_file(subs[a], rel, host2, sizeof host2, NULL, 0);
            }
            if (!tree) {
                LOG("[tides world] new section %c-%d has unit files but no %c-%d_TeraTree.sblwp: left without a unit" "\n", k_letters[i], row + 1, k_letters[i], row + 1);
                there = false;
            }
        }
        s_unit_known[i][j] = there ? 1 : 2;
        if (there) LOG("[tides world] new section %c-%d has a unit (%s)\n", k_letters[i], row + 1, host);
    }
    return s_unit_known[i][j] == 1;
}

// ---- "is the ground at this place ready": 1 when a new section's unit has nothing to load there (no unit, or the mod
// has no static compound file for that quarter); 0: the game's own test
static int8_t s_compound_known[TW_W][TW_H][4];  // 0: not asked yet, 1: there, 2: not there

int rt_tides_world_ground_ready(uint64_t unit, uint64_t pos) {
    int col = (int8_t)LD8(unit + 0x350), row = (int8_t)LD8(unit + 0x351);
    if (col >= 0 && col < 10 && row >= 0 && row < 8) return 0;
    int i = col + TW_OX, j = row + TW_OZ;
    if (i < 0 || i >= TW_W || j < 0 || j >= TW_H) return 0;  // (not a grid unit)
    const char *name = (const char *)(uintptr_t)LD64(unit + 0x10);
    if (!name || !*name) return 1;
    float x, z;
    memcpy(&x, (const void *)(uintptr_t)pos, 4);
    memcpy(&z, (const void *)(uintptr_t)(pos + 8), 4);
    int q = (x - (col * 1000.0f - 5000.0f) > 500.0f ? 1 : 0) | (z - (row * 1000.0f - 4000.0f) > 500.0f ? 2 : 0);
    if (!s_compound_known[i][j][q]) {
        char rel[96], host[1024];
        snprintf(rel, sizeof rel, "Physics/StaticCompound/MainField/%c-%d-%d.shksc", k_letters[i], row + 1, q);
        s_compound_known[i][j][q] = mods_find_file("", rel, host, sizeof host, NULL, 0) ? 1 : 2;
    }
    return s_compound_known[i][j][q] == 2;
}

// ---- a new section's unit waits for a quarter's static compound (the stage's start loads the near quarters and waits
// for each): 1 when the mod has no file for that quarter, so there is nothing to wait for (the start of a stage
// past the old grid never ended otherwise: runs pM, pN)
int rt_tides_world_compound_missing(uint64_t unit, uint32_t q) {
    int col = (int8_t)LD8(unit + 0x350), row = (int8_t)LD8(unit + 0x351);
    if (col >= 0 && col < 10 && row >= 0 && row < 8) return 0;
    int i = col + TW_OX, j = row + TW_OZ;
    if (i < 0 || i >= TW_W || j < 0 || j >= TW_H || q > 3) return 0;
    if (!s_compound_known[i][j][q]) {
        char rel[96], host[1024];
        snprintf(rel, sizeof rel, "Physics/StaticCompound/MainField/%c-%d-%d.shksc", k_letters[i], row + 1, (int)q);
        s_compound_known[i][j][q] = mods_find_file("", rel, host, sizeof host, NULL, 0) ? 1 : 2;
    }
    return s_compound_known[i][j][q] == 2;
}

// ---- the map units' distance pass (PlacementMapMgr): every grid unit gets its distance in sections from the centre
// and goes on the list the game then sorts. The game's own loop is unrolled for 10 x 8; it runs its first column,
// then this redoes the whole grid and ends the loop.
static int32_t s_dist_z;  // (the centre's row index, from the function's entry; the same thread reads it back at once)

void rt_tides_world_dist_z(int32_t z) { s_dist_z = z; }

static uint64_t s_map_mgr;  // (the map unit manager last seen, for the `world units` command)

void rt_tides_world_dist(Cpu *c) {
    uint64_t mgr = c->x[19];
    s_map_mgr = mgr;
    int32_t cx = (int32_t)c->x[8] + 1 + TW_OX, cz = s_dist_z + TW_OZ;  // (w8 is the centre's column, counted down once)
    uint32_t count = LD32(mgr), cap = LD32(mgr + 0x24), n = 0;
    uint64_t units = LD64(mgr + 8), list = LD64(mgr + 0x28);
    for (uint32_t i = 0; i < TW_W * TW_H; i++) {
        int32_t dx = cx - (int32_t)(i / TW_H), dz = cz - (int32_t)(i % TW_H);
        if (dx < 0) dx = -dx;
        if (dz < 0) dz = -dz;
        uint64_t unit = units + ((uint64_t)(count > i ? i : 0) << 10);
        ST32(unit + 0x384, dx > dz ? dx : dz);
        if (n < cap) ST64(list + 8ull * n++, unit);
    }
    ST32(mgr + 0x20, n);
    c->nzcv = 0x60000000ull;  // (equal: the game's loop over the columns is over)
}

// ---- the per-section lists' neighbours of an index (the game's table is for rows of 8)
uint32_t rt_tides_world_neighbour(uint64_t i) {
    static const int32_t k[8] = {1, -1, TW_H, -TW_H, TW_H + 1, -(TW_H - 1), TW_H - 1, -(TW_H + 1)};
    return (uint32_t)k[i & 7];
}

// ---- the area maps (.beco): rows of runs (value, length). A vanilla file has rows * divisor == 8000 and is read by
// the game's own code (x from -5000, z from -4000; past the old grid it gives the edge cell). A file with
// rows * divisor >= 12000 is in the grown frame: rows from z -6000, runs from x -8000. Returns 1 when it answered.
// The files seen (for the `world area` command): the lookup's own argument, and what it last answered.
typedef struct { uint64_t file; int32_t rows, div, last; float x, z; uint64_t calls; } BecoSeen;
static BecoSeen s_beco[8];

static int32_t beco_value(uint64_t file, float x, float z, int grown) {
    uint64_t head = LD64(file), offs = LD64(file + 8), data = LD64(file + 0x10);
    int32_t rows = (int32_t)LD32(head + 4), div = (int32_t)LD32(head + 8);
    float x0 = grown ? -8000.0f : -5000.0f, x1 = grown ? 7999.0f : 4999.0f, z0 = grown ? -6000.0f : -4000.0f;
    if (!(x >= x0)) x = x0;
    if (x > x1) x = x1;
    if (!(z >= z0)) z = z0;
    if (z > -z0) z = -z0;
    int32_t xi = (int32_t)(x - x0 + 0.5f), row = (int32_t)(z - z0 + 0.5f) / div;
    if (row > rows - 2) row = rows - 2;
    if (row < 0) row = 0;
    if (div == 10) xi /= 10;
    int64_t a = (int32_t)LD32(offs + 4ll * row), b = (int32_t)LD32(offs + 4ll * row + 4);
    int32_t acc = 0;
    for (uint64_t p = data + 2 * a, e = data + 2 * b; a < b && p < e; p += 4) {
        acc += (int16_t)LD16(p + 2);
        if (xi < acc) return (int16_t)LD16(p);
    }
    return -1;
}

static int beco_grown(uint64_t file) {
    uint64_t head = LD64(file);
    int32_t rows = (int32_t)LD32(head + 4), div = (int32_t)LD32(head + 8);
    return div > 0 && (int64_t)rows * div >= TW_H * 1000;
}

int rt_tides_world_beco(Cpu *c) {
    uint64_t file = c->x[1], head = LD64(file);
    int32_t div = (int32_t)LD32(head + 8);
    if (div <= 0) return 0;
    int grown = beco_grown(file);
    float x = rt_vf32(c, 0), z = rt_vf32(c, 1);
    int32_t value = beco_value(file, x, z, grown);
    BecoSeen *s = NULL;
    for (int i = 0; i < 8 && !s; i++)
        if (s_beco[i].file == file || !s_beco[i].file) s = &s_beco[i];
    if (s) *s = (BecoSeen){file, (int32_t)LD32(head + 4), div, value, x, z, s->file == file ? s->calls + 1 : 1};
    if (!grown) return 0;  // (a vanilla file: the game's own code answers, the same value)
    c->x[0] = (uint32_t)value;
    return 1;
}

// ---- FarModelCullMgr (which far models are hidden from where Link is): its tables are for the old grid's sections and
// the vanilla land. 1: cull as the game does (inside the old grid); 0: cull nothing.
int rt_tides_world_far_cull(uint64_t pos) {
    static int on = -1;
    if (on < 0) {
        const char *e = getenv("SAVAGEWIND_TIDES_FAR_CULL");
        on = !(e && *e == '0');
    }
    if (!on) return 0;
    float x, z;
    memcpy(&x, (const void *)(uintptr_t)pos, 4);
    memcpy(&z, (const void *)(uintptr_t)(pos + 8), 4);
    return x >= -5000.0f && x < 5000.0f && z >= -4000.0f && z < 4000.0f;
}

// ---- a physics world's set-up: its corner, half size and centre from the corner, as the game is about to use them
void rt_tides_world_phys_bounds(Cpu *c) {
    float v[9];
    memcpy(v, (const void *)(uintptr_t)(c->x[29] - 0x20), 12);       // corner
    memcpy(v + 3, (const void *)(uintptr_t)(c->x[29] - 0x2c), 12);   // half size
    memcpy(v + 6, (const void *)(uintptr_t)(c->x[29] - 0x38), 8);    // centre x, (y is set after this)
    v[8] = rt_vf32(c, 3);
    LOG("[tides world] physics world kind %u (stage kind %u, part %u): corner %.0f %.0f, half size %.0f %.0f %.0f, centre from the corner %.0f %.0f" "\n",
        (unsigned)c->x[22], (unsigned)c->x[23], (unsigned)c->x[25], v[0], v[2], v[3], v[4], v[5], v[6], v[8]);
}

// ---- TeraTree, the tree lists: how many trees each record can hold. The game's table (two kinds x 8 rows x 10
// columns, baked from its own trees: 24,066 in all) sizes the lists' buffers when they are made; a tree past its
// record's number is dropped. A mod that moves trees gives its own numbers in romfs/Tides/TreeCapacity.txt: 160
// whole numbers, kind 0 then kind 1, each 8 rows of 10 columns (the record's row, then its column); -1 keeps the
// game's number. Measured: 24,167 in all works, 38,864 crashes at start (a buffer elsewhere is sized for the game's
// total), so the numbers are to be MOVED between records, the total kept at the game's.
#define TREE_CAP_TABLE 0x7001726e9cull  // (1.9.0)
static uint32_t s_tree_cap[2 * 8 * 10 + 80];  // (+ slack: the game's third block is other data, never read by kind)
static int s_tree_cap_done;

uint64_t rt_tides_world_tree_cap(void) {
    if (!s_tree_cap_done) {
        for (int i = 0; i < 2 * 8 * 10 + 80; i++) s_tree_cap[i] = LD32(TREE_CAP_TABLE + 4 * (uint64_t)i);
        char host[1024];
        if (mods_find_file("", "Tides/TreeCapacity.txt", host, sizeof host, NULL, 0)) {
            FILE *f = fopen(host, "r");
            int n = 0, changed = 0;
            unsigned long long own = 0, sum = 0;
            for (int i = 0; i < 160; i++) own += s_tree_cap[i];
            for (int v; f && n < 160 && fscanf(f, "%d", &v) == 1; n++)
                if (v >= 0 && v <= 20000 && (uint32_t)v != s_tree_cap[n]) { s_tree_cap[n] = (uint32_t)v; changed++; }
            if (f) fclose(f);
            for (int i = 0; i < 160; i++) sum += s_tree_cap[i];
            LOG("[tides world] tree capacity from %s: %d numbers read, %d records changed, %llu trees in all (the game's %llu)%s" "\n",
                host, n, changed, sum, own, sum > own + 101 ? ": MORE than measured to work" : "");
        }
        s_tree_cap_done = 1;
    }
    return (uint64_t)(uintptr_t)s_tree_cap;
}

// ---- TeraTree, the tree lists: which section each of the 80 records serves. A tree's place is kept as a 16-bit
// fraction of its record's kilometre square, and the record's corner goes to the shader, so a record serves exactly
// one section. The game's own: record (column, row) of the old 10 x 8 grid serves that section. A mod moves records
// to the sections that need trees in romfs/Tides/TreeRecords.txt, one line each: "<record column 0..9> <record row
// 0..7> <section>" (e.g. "1 3 L-4"); the section the record served before then has no trees drawn from its
// TeraTree file, and neither has any section without a record.
static int8_t s_tree_rec[TW_W][TW_H];   // the section's record (row * 10 + column), -1: none
static int8_t s_tree_sec[80][2];        // the record's section: column, row index (the old grid's A-1 is 0, 0)
static int s_tree_rec_done;

static void tree_records(void) {
    if (s_tree_rec_done) return;
    memset(s_tree_rec, -1, sizeof s_tree_rec);
    for (int iz = 0; iz < 8; iz++)
        for (int ix = 0; ix < 10; ix++) {
            s_tree_rec[ix + TW_OX][iz + TW_OZ] = (int8_t)(iz * 10 + ix);
            s_tree_sec[iz * 10 + ix][0] = (int8_t)ix; s_tree_sec[iz * 10 + ix][1] = (int8_t)iz;
        }
    char host[1024];
    if (mods_find_file("", "Tides/TreeRecords.txt", host, sizeof host, NULL, 0)) {
        FILE *f = fopen(host, "r");
        int moved = 0, ix, iz, num;
        char letter;
        while (f && fscanf(f, " %d %d %c-%d", &ix, &iz, &letter, &num) == 4) {
            const char *at = strchr(k_letters, letter);
            int i = at ? (int)(at - k_letters) : -1, j = num - 1 + TW_OZ;
            if (ix < 0 || ix > 9 || iz < 0 || iz > 7 || i < 0 || i >= TW_W || j < 0 || j >= TW_H) continue;
            int rec = iz * 10 + ix, oi = s_tree_sec[rec][0] + TW_OX, oj = s_tree_sec[rec][1] + TW_OZ;
            if (s_tree_rec[oi][oj] == rec) s_tree_rec[oi][oj] = -1;                 // (the section it served)
            if (s_tree_rec[i][j] >= 0) { int r2 = s_tree_rec[i][j]; s_tree_sec[r2][0] = s_tree_sec[r2][1] = -100; }  // (the section's old record: free)
            s_tree_rec[i][j] = (int8_t)rec;
            s_tree_sec[rec][0] = (int8_t)(i - TW_OX); s_tree_sec[rec][1] = (int8_t)(j - TW_OZ);
            moved++;
        }
        if (f) fclose(f);
        LOG("[tides world] tree records from %s: %d moved" "\n", host, moved);
    }
    s_tree_rec_done = 1;
}

static int tree_section(uint64_t pos, int *i, int *j) {
    union { uint32_t u; float f; } x, z;
    x.u = LD32(pos); z.u = LD32(pos + 8);
    *i = (int)floorf(x.f / 1000.0f) + 5 + TW_OX; *j = (int)floorf(z.f / 1000.0f) + 4 + TW_OZ;
    return *i >= 0 && *i < TW_W && *j >= 0 && *j < TW_H;
}

// Has the place's section a record (a tree elsewhere is left out of the lists)
int rt_tides_world_tree_has(uint64_t pos) {
    int i, j;
    tree_records();
    return tree_section(pos, &i, &j) && s_tree_rec[i][j] >= 0;
}

// The record of the place's section: its column (which 0) or row (which 1); a place without one gets the game's
// own clamped answer (nothing is stored for it: the place does not fit the record's square)
static __thread int s_tree_iz;
uint32_t rt_tides_world_tree_rec(uint64_t pos, int which) {
    int i, j, ix, iz;
    tree_records();
    if (tree_section(pos, &i, &j) && s_tree_rec[i][j] >= 0) { ix = s_tree_rec[i][j] % 10; iz = s_tree_rec[i][j] / 10; }
    else {
        ix = i - TW_OX < 0 ? 0 : i - TW_OX > 9 ? 9 : i - TW_OX;
        iz = j - TW_OZ < 0 ? 0 : j - TW_OZ > 7 ? 7 : j - TW_OZ;
    }
    s_tree_iz = iz;
    return (uint32_t)(which ? iz : ix);
}
uint32_t rt_tides_world_tree_iz(void) { return (uint32_t)s_tree_iz; }

// The section a record serves: its column (which 0) or row index (which 1), the old grid's A-1 being 0, 0
int32_t rt_tides_world_tree_sec(uint32_t ix, uint32_t iz, int which) {
    tree_records();
    if (ix > 9 || iz > 7) return which ? (int32_t)iz : (int32_t)ix;
    return s_tree_sec[iz * 10 + ix][which];
}

// The tree lists' heap (0x4b000 bytes for the game's own numbers): grown in step with the capacity
uint64_t rt_tides_world_tree_heap(void) {
    unsigned long long own = 0, now = 0;
    rt_tides_world_tree_cap();
    for (int i = 0; i < 160; i++) { own += LD32(TREE_CAP_TABLE + 4 * (uint64_t)i); now += s_tree_cap[i]; }
    uint64_t size = 0x4b000;
    if (own && now > own) {
        size = (uint64_t)((double)size * (double)now / (double)own * 1.05) + 0xfff & ~0xfffull;
        LOG("[tides world] tree list heap %#llx bytes (the game's 0x4b000) for %llu trees (the game's %llu)" "\n", (unsigned long long)size, now, own);
    }
    return size;
}

// ---- The terrain scene's heap ("Terrain Scene", made at 0x7000c5f5ec: 0x1900000 bytes for the game's MainField.tscb,
// 9,033 areas). The terrain tree lives in it (a node of 0xc8 bytes per area, made in 0x7001452954, and each area's own
// data); a mod's tscb with many more areas runs it out: operator new returns NULL in the tree's insert and the node's
// constructor (0x7001444da8) writes at 0 while the stage loads (the 15-island world, 15,678 areas: 9 Dec). Grown in
// step with the mod's area count (the tscb header's word at 0x1C, big-endian), with a quarter more as margin; the
// game's own size without a mod tscb or with no more areas than the game's. SAVAGEWIND_TIDES_TERRAIN_HEAP_MB overrides.
#define TERRAIN_HEAP 0x1900000ull
#define TERRAIN_AREAS 9033u
uint64_t rt_tides_world_terrain_heap(void) {
    static int said;
    uint64_t size = TERRAIN_HEAP;
    unsigned n = 0;
    char host[1024];
    if (mods_find_file("", "Terrain/A/MainField.tscb", host, sizeof host, NULL, 0)) {
        FILE *f = fopen(host, "rb");
        unsigned char h[0x20];
        if (f) {
            if (fread(h, 1, sizeof h, f) == sizeof h && !memcmp(h, "TSCB", 4))
                n = (unsigned)h[0x1c] << 24 | (unsigned)h[0x1d] << 16 | (unsigned)h[0x1e] << 8 | (unsigned)h[0x1f];
            fclose(f);
        }
        if (n > TERRAIN_AREAS && n < 1000000u)
            size = ((uint64_t)((double)TERRAIN_HEAP * (double)n / (double)TERRAIN_AREAS * 1.25) + 0xfffff) & ~0xfffffull;
    }
    const char *e = getenv("SAVAGEWIND_TIDES_TERRAIN_HEAP_MB");
    if (e && atoi(e) > 0 && atoi(e) <= 1024) size = (uint64_t)atoi(e) << 20;
    if (said < 4 && (!said || size != TERRAIN_HEAP)) {
        LOG("[tides world] terrain scene heap %#llx bytes (the game's %#llx) for %u areas in the mod's MainField.tscb (the game's %u)%s" "\n",
            (unsigned long long)size, TERRAIN_HEAP, n, TERRAIN_AREAS, e ? " (SAVAGEWIND_TIDES_TERRAIN_HEAP_MB)" : "");
        said++;
    }
    return size;
}

// ---- is the position (three floats) inside the old 10 x 8 km grid
int rt_tides_world_old_grid(uint64_t pos) {
    float x, z;
    memcpy(&x, (const void *)(uintptr_t)pos, 4);
    memcpy(&z, (const void *)(uintptr_t)(pos + 8), 4);
    return x >= -5000.0f && x < 5000.0f && z >= -4000.0f && z < 4000.0f;
}

// ---- Hero's Path: is this point recorded (inside the old grid only: the track's packing holds no more)
int rt_tides_world_track(float x, float z) { return x > -5000.0f && x < 5000.0f && z > -4000.0f && z < 4000.0f; }

// ---- The map screen (AppMap, also the HUD's minimap) draws the grown world scaled about the origin (the contract's
// world_to_map: map = world * MAP_SCALE), so 16 x 12 km fits the game's own 12 x 10 km of map pictures. The game keeps
// ONE scale from world to map units in the map's data object (+0x8b0 / +0x8b4: 2 map units a metre; a picture is 2000
// units) and uses it for everything it places or picks from a world position, both ways; the pictures themselves are
// laid out in map units and do not move. So the transform is that scale times MAP_SCALE. The mod turns it on with
// romfs/Tides/MapScale.txt (one number, e.g. 0.75); SAVAGEWIND_TIDES_MAP_SCALE overrides (1 = off). Vanilla: 1.
#define MAP_UNITS_PER_METRE 2.0f
static float s_map_scale;  // 0: not read yet

float tides_world_map_scale(void) {
    if (s_map_scale == 0) {
        float k = 1;
        char host[1024];
        const char *e = getenv("SAVAGEWIND_TIDES_MAP_SCALE");
        if (e && *e) k = (float)atof(e);
        else if (mods_find_file("", "Tides/MapScale.txt", host, sizeof host, NULL, 0)) {
            FILE *f = fopen(host, "r");
            if (!f || fscanf(f, "%f", &k) != 1) k = 1;
            if (f) fclose(f);
        }
        if (!(k >= 0.25f && k <= 1.0f)) k = 1;
        s_map_scale = k;
        if (k != 1) LOG("[tides world] map screen: the world drawn at %g of its size (map = world * %g)" "\n", k, k);
    }
    return s_map_scale;
}

// The map's data object, each time the game is about to use its scale
void rt_tides_world_map(uint64_t d) {
    float k = tides_world_map_scale(), want = MAP_UNITS_PER_METRE * k;
    if (k == 1 || !d) return;
    volatile float *s = (volatile float *)(uintptr_t)(d + 0x8b0);
    if (s[0] == MAP_UNITS_PER_METRE) s[0] = want;
    if (s[1] == MAP_UNITS_PER_METRE) s[1] = want;
}

// ---- the `world` command (developer mode): what the grown world's streams are doing, for the proofs
static uint64_t s_worlds[4];

void tides_world_step(uint64_t world) {
    for (int i = 0; i < 4; i++) {
        if (s_worlds[i] == world) return;
        if (!s_worlds[i]) { s_worlds[i] = world; return; }
    }
}

RT_ON_RESET(tides_world_reset) {
    s_map_mgr = 0;
    memset(s_unit_known, 0, sizeof s_unit_known);
    memset(s_compound_known, 0, sizeof s_compound_known);
    memset(s_beco, 0, sizeof s_beco);
    memset(s_worlds, 0, sizeof s_worlds);
    s_tree_rec_done = s_tree_cap_done = 0;
    s_map_scale = 0;
}

static bool peek(uint64_t a, void *v, size_t n) { return control_mem_peek(a, v, n); }

// world units: the grid units within `reach` sections of the centre (default 1), and any other that is not idle
static void cmd_units(int reach, ControlReply *r) {
    uint64_t mgr = s_map_mgr, units = 0;
    uint32_t count = 0;
    if (!mgr || !peek(mgr, &count, 4) || !peek(mgr + 8, &units, 8) || count < TW_W * TW_H) {
        control_fail(r, "no map unit manager seen yet");
        return;
    }
    control_field_int(r, "units", count);
    int shown = 0;
    for (uint32_t i = 0; i < TW_W * TW_H; i++) {
        uint64_t u = units + ((uint64_t)i << 10), name = 0;
        int32_t dist = 0, state = 0, first = 0, objs = 0;
        int8_t xz[2] = {0, 0};
        char text[48] = {0}, key[32], val[160];
        if (!peek(u + 0x384, &dist, 4) || !peek(u + 0x34c, &state, 4) || !peek(u + 0x344, &first, 4) || !peek(u + 0x348, &objs, 4) ||
            !peek(u + 0x350, xz, 2)) continue;
        if (dist > reach) continue;
        if (peek(u + 0x10, &name, 8) && name > 0x10000) peek(name, text, sizeof text - 1);
        snprintf(key, sizeof key, "u%03u", i);
        int32_t f340 = 0, kind = 0;
        uint8_t b1 = 0;
        peek(u + 0x340, &f340, 4); peek(u + 0x388, &kind, 4); peek(u + 1, &b1, 1);
        int32_t q[4] = {-1, -1, -1, -1};
        for (int k = 0; k < 4; k++) peek(u + 0x190 + 0x58 * (uint64_t)k, &q[k], 4);
        snprintf(val, sizeof val, "%s col %d row %d dist %d state %d first %d objs %d f340 %d kind %d b1 %d quarters %d %d %d %d",
                 text + (strlen(text) > 14 ? 14 : 0), xz[0], xz[1] + 1, dist, state, first, objs, f340, kind, b1, q[0], q[1], q[2], q[3]);
        control_field_str(r, key, val);
        if (++shown >= 60) break;
    }
}

// world bodies x0 x1 z0 z1 [moving]: the rigid bodies of every physics world inside that rectangle (name, place, 1/mass)
#define HK_ACTIVE 0x40
#define HK_INACTIVE 0x50
#define HK_ISLAND_ENTITIES 0x60
#define HK_FIXED_ISLAND 0x30   // hkpWorld: the island of fixed bodies (checked when listing: may be absent)
#define HK_BODY_NAME 0xb0
#define HK_BODY_POS 0x1a0
#define HK_BODY_MASS_INV 0x22c

static void cmd_bodies(int argc, char **argv, ControlReply *r) {
    float x0 = strtof(argv[2], NULL), x1 = strtof(argv[3], NULL), z0 = strtof(argv[4], NULL), z1 = strtof(argv[5], NULL);
    bool moving_only = argc > 6 && !strcmp(argv[6], "moving");
    int shown = 0, total = 0, moving = 0;
    for (int w = 0; w < 4 && s_worlds[w]; w++) {
        static const int lists[] = {HK_ACTIVE, HK_INACTIVE};
        for (int l = 0; l < 2; l++) {
            uint64_t islands = 0;
            uint32_t ni = 0;
            if (!peek(s_worlds[w] + lists[l], &islands, 8) || !peek(s_worlds[w] + lists[l] + 8, &ni, 4) || ni > 8192) continue;
            for (uint32_t i = 0; i < ni; i++) {
                uint64_t isl = 0, bodies = 0;
                uint32_t nb = 0;
                if (!peek(islands + 8ull * i, &isl, 8) || isl < 0x10000 || !peek(isl + HK_ISLAND_ENTITIES, &bodies, 8) ||
                    !peek(isl + HK_ISLAND_ENTITIES + 8, &nb, 4) || nb > 8192) continue;
                for (uint32_t k = 0; k < nb; k++) {
                    uint64_t body = 0, name = 0;
                    float p[3], minv = 0;
                    char text[40] = {0}, key[32], val[160];
                    if (!peek(bodies + 8ull * k, &body, 8) || body < 0x10000 || !peek(body + HK_BODY_POS, p, sizeof p)) continue;
                    if (!(p[0] >= x0 && p[0] <= x1 && p[2] >= z0 && p[2] <= z1)) continue;
                    peek(body + HK_BODY_MASS_INV, &minv, 4);
                    total++;
                    moving += minv > 0;
                    if ((moving_only && !(minv > 0)) || shown >= 80) continue;
                    if (peek(body + HK_BODY_NAME, &name, 8) && (name &= ~1ull) > 0x10000) peek(name, text, sizeof text - 1);
                    snprintf(key, sizeof key, "b%02d", shown++);
                    snprintf(val, sizeof val, "%s w%d %s %.2f %.2f %.2f minv %.4f at %llx", text, w, l ? "asleep" : "awake", p[0], p[1], p[2],
                             minv, (unsigned long long)body);
                    control_field_str(r, key, val);
                }
            }
        }
    }
    control_field_int(r, "bodies", total);
    control_field_int(r, "moving", moving);
}

// world area [x z]: the area maps seen: their frame, what each last answered, and what each gives at (x, z)
static void cmd_area(int argc, char **argv, ControlReply *r) {
    bool at = argc >= 4;
    float x = at ? strtof(argv[2], NULL) : 0, z = at ? strtof(argv[3], NULL) : 0;
    for (int i = 0; i < 8 && s_beco[i].file; i++) {
        BecoSeen s = s_beco[i];
        uint64_t head = 0;
        int32_t rows = 0;
        char key[16], val[160];
        if (!peek(s.file, &head, 8) || !peek(head + 4, &rows, 4) || rows != s.rows) continue;  // (gone)
        int grown = beco_grown(s.file);
        snprintf(key, sizeof key, "map%d", i);
        int n = snprintf(val, sizeof val, "rows %d divisor %d frame %s calls %llu last %d at %.1f %.1f", s.rows, s.div,
                         grown ? "grown" : "vanilla", (unsigned long long)s.calls, s.last, s.x, s.z);
        if (at) snprintf(val + n, sizeof val - n, " here %d", beco_value(s.file, x, z, grown));
        control_field_str(r, key, val);
    }
}

// world map [scale <f>]: the map screen's data object (AppMap, screen 0x2a): its view, its world-to-map scale, its
// cursor; `scale` multiplies the scale once (an experiment)
static void cmd_map(int argc, char **argv, ControlReply *r) {
    uint64_t mgr = 0, arr = 0, screen = 0, map = 0, d = 0;
    uint32_t n = 0;
    if (!g_site.screen_mgr || !peek(g_site.screen_mgr, &mgr, 8) || !peek(mgr + 0x28, &n, 4) || n <= 0x2a || !peek(mgr + 0x30, &arr, 8) ||
        !peek(arr + 8 * 0x2a, &screen, 8) || !peek(screen + 0x3628, &map, 8) || !peek(map + 0x8d8, &d, 8) || !d) {
        control_fail(r, "no map screen");
        return;
    }
    char val[200];
    snprintf(val, sizeof val, "0x%llx", (unsigned long long)d);
    control_field_str(r, "data", val);
    float f[24] = {0}, cur[2] = {0}, lim[4] = {0};
    peek(d + 0x860, f, sizeof f); peek(d + 0x3868, cur, 8); peek(d + 0x6d0, lim, 16);
    if (argc >= 5 && !strcmp(argv[2], "centre")) {   // (the view centred on a world place: as the mouse pan does it)
        float cx = -(float)atof(argv[3]) * f[20], cy = (float)atof(argv[4]) * f[21];
        *(volatile float *)(uintptr_t)(d + 0x880) = cx; *(volatile float *)(uintptr_t)(d + 0x884) = cy;
        *(volatile float *)(uintptr_t)(d + 0x890) = cx; *(volatile float *)(uintptr_t)(d + 0x894) = cy;
        *(volatile float *)(uintptr_t)(d + 0x870) = cx * f[6]; *(volatile float *)(uintptr_t)(d + 0x874) = cy * f[6];
        peek(d + 0x860, f, sizeof f);
    }
    if (argc >= 4 && !strcmp(argv[2], "scale")) {
        float k = (float)atof(argv[3]);
        *(volatile float *)(uintptr_t)(d + 0x8b0) = f[20] * k; *(volatile float *)(uintptr_t)(d + 0x8b4) = f[21] * k;
        peek(d + 0x860, f, sizeof f);
    }
    snprintf(val, sizeof val, "%g %g", f[4], f[5]); control_field_str(r, "translate", val);
    control_field_num(r, "zoom", f[6]);
    snprintf(val, sizeof val, "%g %g", f[20], f[21]); control_field_str(r, "scale", val);
    snprintf(val, sizeof val, "%g %g", cur[0], cur[1]); control_field_str(r, "cursor", val);
    if (f[20] > 0 && f[21] > 0) { snprintf(val, sizeof val, "%.2f %.2f", cur[0] / f[20], -cur[1] / f[21]); control_field_str(r, "cursor_world", val); }
    snprintf(val, sizeof val, "%g %g %g %g", lim[0], lim[1], lim[2], lim[3]); control_field_str(r, "limits_6d0", val);
    char *o = val; o[0] = 0;
    for (int i = 0; i < 24 && o - val < 180; i++) o += snprintf(o, (size_t)(val + sizeof val - o), "%g ", f[i]);
    control_field_str(r, "f860", val);
}

static void cmd_world(int argc, char **argv, ControlReply *r) {
    if (argc >= 2 && !strcmp(argv[1], "units")) { cmd_units(argc >= 3 ? atoi(argv[2]) : 1, r); return; }
    if (argc >= 6 && !strcmp(argv[1], "bodies")) { cmd_bodies(argc, argv, r); return; }
    if (argc >= 2 && !strcmp(argv[1], "area")) { cmd_area(argc, argv, r); return; }
    if (argc >= 2 && !strcmp(argv[1], "map")) { cmd_map(argc, argv, r); return; }
    control_field_str(r, "frame", "x -8000..8000, z -6000..6000: 16 x 12 sections (X Y Z A..J K L M, rows -1..10)");
    control_field_int(r, "map_unit_manager", (int64_t)s_map_mgr);
    for (int i = 0; i < 4 && s_worlds[i]; i++) {
        char key[16];
        snprintf(key, sizeof key, "physics%d", i);
        control_field_int(r, key, (int64_t)s_worlds[i]);
    }
}

void tides_world_control_init(void) {
    static const ControlCmd cmds[] = {
        {"world", "[units [reach] | bodies <x0> <x1> <z0> <z1> [moving] | area [<x> <z>]]",
         "Tides: the grown world: the map units near Link, the rigid bodies in a rectangle, the area maps' values", cmd_world},
    };
    control_register(cmds, 1);
}
