"""Tides of the Wild: the grown world (MainField 16 x 12 km instead of 10 x 8 km), as per-instruction replacements.

BotW's MainField is a grid of 10 x 8 sections of 1 km, x -5000..5000, z -4000..4000. The mod's world is x -8000..8000,
z -6000..6000: 16 x 12 sections, three more columns to the west and east, two more rows to the north and south. The
vanilla sections keep their names and files; the new ones extend the same formulas (columns X Y Z before A, K L M after
J; rows -1 and 0 before 1, 9 and 10 after 8; 250 m tiles -12..51 by -8..39).

Every entry replaces ONE instruction of the 1.9.0 main module: the address, what the instruction must be (the patch
asserts the decoded instruction and the value it replaces, and stops the generator otherwise), and what it becomes. The
C the patches call is runtime/tides_world.c. The entries carry no game code: an address, the kind of instruction and
the old and new numbers.

How the grid is kept:
- A section's coordinates in the game's interfaces (the stage's name functions, a map unit's own two bytes) stay
  "vanilla origin": column 0 is A, row index 0 is row 1; the new ones are -3..-1 and 10..12, -2..-1 and 8..9. The map
  units read them as signed bytes already.
- An index into an array (the map units, the per-section lists) counts from the grown frame's corner:
  (column + 3) * 12 + (row index + 2).
"""
import struct

BASE = 0x7000000000
W, H = 16, 12                  # sections
OX, OZ = 3, 2                  # the grown frame's corner, in sections before A-1
F = lambda v: struct.unpack('<I', struct.pack('<f', v))[0]


def _word(gen, a):
    return struct.unpack_from('<I', gen.nso.image, a - gen.base)[0]


def _f32(gen, a):
    return struct.unpack_from('<f', gen.nso.image, a - gen.base)[0]


def _chk(cond, a, w, what):
    assert cond, 'tides_world %#x: %08x is not %s' % (a, w, what)


SUBS = 'extern uint64_t rt_tides_subs32(uint32_t, uint32_t); extern uint64_t rt_tides_subs64(uint64_t, uint64_t); '


def movz(old, new):
    """mov wN, #old (MOVZ or MOVN, 32 bit) -> #new."""
    def p(gen, a):
        w = _word(gen, a)
        _chk((w & 0x7f800000) in (0x52800000, 0x12800000) and not w >> 31, a, w, 'mov w, #imm')
        v = ((w >> 5) & 0xffff) << (16 * ((w >> 21) & 3))
        if (w & 0x7f800000) == 0x12800000: v = ~v & 0xffffffff
        _chk(v == old & 0xffffffff, a, w, 'mov w, #%#x' % old)
        return '{ c->x[%d] = %#xu; }' % (w & 31, new & 0xffffffff)
    return p


def F32(v):
    """v as the nearest single float."""
    return struct.unpack('<f', struct.pack('<f', v))[0]


def movf(old, new):
    """mov wN, #<bits of float old> -> the bits of float new."""
    return movz(F(old), F(new))


def cmp(old, new):
    """cmp wN / xN, #old -> #new."""
    def p(gen, a):
        w = _word(gen, a)
        _chk((w & 0x7f80001f) == 0x7100001f, a, w, 'cmp r, #imm')
        v = ((w >> 10) & 0xfff) << (12 * ((w >> 22) & 1))
        _chk(v == old, a, w, 'cmp r, #%#x' % old)
        rn = (w >> 5) & 31
        _chk(rn != 31, a, w, 'cmp of a register')
        if w >> 31:
            return '{ %sc->nzcv = rt_tides_subs64(c->x[%d], %d); }' % (SUBS, rn, new)
        return '{ %sc->nzcv = rt_tides_subs32((uint32_t)c->x[%d], %d); }' % (SUBS, rn, new)
    return p


def ccmp(old, new):
    """ccmp wN, #old, #nzcv, cond -> #new."""
    def p(gen, a):
        w = _word(gen, a)
        _chk((w & 0xffe00c10) == 0x7a400800, a, w, 'ccmp w, #imm')
        _chk((w >> 16) & 31 == old, a, w, 'ccmp w, #%d' % old)
        rn, cond, nzcv = (w >> 5) & 31, (w >> 12) & 15, w & 15
        return ('{ %sextern int rt_tides_cond(uint64_t, int); c->nzcv = rt_tides_cond(c->nzcv, %d) ? '
                'rt_tides_subs32((uint32_t)c->x[%d], %d) : %#xull; }' % (SUBS, cond, rn, new, nzcv << 28))
    return p


def addi(old, new):
    """add / sub wD, wN, #old -> the same with new (old > 0: add, old < 0: sub; new may be any sign)."""
    def p(gen, a):
        w = _word(gen, a)
        op = w & 0x7f800000
        _chk(op in (0x11000000, 0x51000000) and not w >> 31, a, w, 'add/sub w, w, #imm')
        v = ((w >> 10) & 0xfff) << (12 * ((w >> 22) & 1))
        if op == 0x51000000: v = -v
        rd, rn = w & 31, (w >> 5) & 31
        _chk(v == old and rd != 31 and rn != 31, a, w, 'add w, w, #%d' % old)
        return '{ c->x[%d] = (uint32_t)((uint32_t)c->x[%d] + (uint32_t)(%d)); }' % (rd, rn, new)
    return p


def addr(bias):
    """add wD, wN, wM -> the same, plus bias."""
    def p(gen, a):
        w = _word(gen, a)
        _chk((w & 0xffe0fc00) == 0x0b000000, a, w, 'add w, w, w')
        return '{ c->x[%d] = (uint32_t)((uint32_t)c->x[%d] + (uint32_t)c->x[%d] + (uint32_t)(%d)); }' % (
            w & 31, (w >> 5) & 31, (w >> 16) & 31, bias)
    return p


def addlsl3():
    """add wD, wN, wM, lsl #3 (row + column * 8) -> row + column * H."""
    def p(gen, a):
        w = _word(gen, a)
        _chk((w & 0xffe0fc00) == 0x0b000c00, a, w, 'add w, w, w, lsl #3')
        return '{ c->x[%d] = (uint32_t)((uint32_t)c->x[%d] + (uint32_t)c->x[%d] * %du); }' % (
            w & 31, (w >> 5) & 31, (w >> 16) & 31, H)
    return p


def lsl3():
    """lsl wD, wN, #3 (column * 8) -> column * H."""
    def p(gen, a):
        w = _word(gen, a)
        _chk((w & 0xfffffc00) == 0x531d7000, a, w, 'lsl w, w, #3')
        return '{ c->x[%d] = (uint32_t)((uint32_t)c->x[%d] * %du); }' % (w & 31, (w >> 5) & 31, H)
    return p


def bicmax(bias):
    """bic wD, wN, wN, asr #31 (max(n, 0)) -> max(n, 0) + bias."""
    def p(gen, a):
        w = _word(gen, a)
        _chk((w & 0xffe0fc00) == 0x0a207c00 | (2 << 22) and (w >> 16) & 31 == (w >> 5) & 31, a, w, 'bic w, w, w, asr #31')
        return '{ int32_t v_ = (int32_t)c->x[%d]; c->x[%d] = (uint32_t)((v_ < 0 ? 0 : v_) + (%d)); }' % ((w >> 5) & 31, w & 31, bias)
    return p


def flit(lit, old, new):
    """ldr sN, [xM, #imm] of the float literal at `lit` (value old) -> new."""
    def p(gen, a):
        w = _word(gen, a)
        _chk((w & 0xffc00000) == 0xbd400000 and ((w >> 10) & 0xfff) * 4 == lit & 0xfff, a, w, 'ldr s, [x, #%#x]' % (lit & 0xfff))
        _chk(_f32(gen, lit) == old, a, w, 'a load of %g' % old)
        return '{ c->v[%d] = (__uint128_t)%#xu; }' % (w & 31, F(new))
    return p


def fmovi(old, new):
    """fmov sN, #old -> #new."""
    def p(gen, a):
        w = _word(gen, a)
        _chk((w & 0xffe01fe0) == 0x1e201000, a, w, 'fmov s, #imm')
        i8 = (w >> 13) & 0xff
        e = ((i8 >> 4) & 7) ^ 4
        v = (16 + (i8 & 15)) / 16.0 * 2.0 ** (e - 3) * (-1 if i8 & 0x80 else 1)
        _chk(v == old, a, w, 'fmov s, #%g' % old)
        return '{ c->v[%d] = (__uint128_t)%#xu; }' % (w & 31, F(new))
    return p


def raw(word, text, mask=0xffffffff):
    """The instruction `word` -> the C `text`."""
    def p(gen, a):
        w = _word(gen, a)
        _chk(w & mask == word & mask, a, w, '%08x' % word)
        return text
    return p


def ldp_minus(rt1, rt2, rn, off, d1, d2):
    """ldp wA, wB, [xN, #off] -> the same, minus (d1, d2): a tile's index back to the name it has in the files."""
    def p(gen, a):
        w = _word(gen, a)
        _chk((w & 0xffc00000) == 0x29400000 and (w & 31, (w >> 10) & 31, (w >> 5) & 31, ((w >> 15) & 0x7f) * 4) == (rt1, rt2, rn, off),
             a, w, 'ldp w%d, w%d, [x%d, #%#x]' % (rt1, rt2, rn, off))
        return ('{ c->x[%d] = (uint32_t)(LD32(c->x[%d] + %d) - %du); c->x[%d] = (uint32_t)(LD32(c->x[%d] + %d) - %du); }'
                % (rt1, rn, off, d1, rt2, rn, off + 4, d2))
    return p


SIZE = (H * 1000 << 32) | W * 1000                                        # two s32: 16000, 12000
ORIGIN = ((-OZ * 1000 - 4000) & 0xffffffff) << 32 | ((-OX * 1000 - 5000) & 0xffffffff)   # two s32: -8000, -6000
LETTER = 'extern uint32_t rt_tides_world_letter(int32_t); '
LIT_P5000, LIT_M5000 = 0x70016a1614, 0x70016a0f30                         # the shared literals 5000.0 and -5000.0

PATCHES = {
    # ---- terrain collision (RigidBodyDividedMeshShapeMgr): the grid's size and origin; the tile's name in the files
    0x7000c534bc: raw(0xf900bbe9, '{ ST64(c->sp + 0x170, %#xull); }' % SIZE),                       # str x9, [sp, #0x170]
    0x7000c534ec: raw(0xa917a7e8, '{ ST64(c->sp + 0x178, %#xull); ST64(c->sp + 0x180, c->x[9]); }' % ORIGIN),  # stp x8, x9
    0x70013082bc: ldp_minus(3, 4, 19, 0x50, OX * 4, OZ * 4),
    # ---- navmesh (NavMeshLoadMgr): the same
    0x7000c53b7c: raw(0xf90017e8, '{ ST64(c->sp + 0x28, %#xull); }' % SIZE),                        # str x8, [sp, #0x28]
    0x7000c53b94: raw(0xf81dc3a8, '{ ST64(c->x[29] - 0x24, %#xull); }' % ORIGIN),                   # stur x8, [x29, #-0x24]
    0x70012cfa64: ldp_minus(21, 22, 19, 0x50, OX * 4, OZ * 4),
    # ---- the physics worlds' extent (corner, half size, centre from the corner)
    0x700157f044: raw(0x72b8b388, '{ c->x[8] = %#xu; }' % F(-8000.0)),                              # movk w8, #0xc59c, lsl #16
    0x700157f068: movf(-4000.0, -6000.0),
    # MainField's worlds are four quarters of the grid (measured 8 Dec, run r17): each a half size of 2500 x 2000 round
    # a centre 2500 or 7500, 2000 or 6000 from the corner -> 4000 x 3000 round 4000 or 12000, 3000 or 9000
    0x700157f07c: raw(0x72a8a388, '{ c->x[8] = %#xu; }' % F(4000.0)),                              # movk w8, #0x451c, lsl #16 (2500.0)
    0x700157f084: movf(2000.0, 3000.0),
    0x700157f0b4: raw(0x72a8bd48, '{ c->x[8] = %#xu; }' % F(12000.0)),                             # movk w8, #0x45ea, lsl #16 (7500.0)
    0x700157f0bc: movf(2000.0, 3000.0),
    0x700157f398: raw(0x72a8bd48, '{ c->x[8] = %#xu; }' % F(12000.0)),
    0x700157f3a8: flit(0x70016a15ac, 6000.0, 9000.0),
    # the worlds' ground height field: 20000 x 20000 samples of 0.5 m from the corner (10 km) -> 32000 (16 km)
    0x700157f178: raw(0xf2c9c409, '{ c->x[9] = 0x00007d0000007d00ull; }'),                         # movk x9, #0x4e20, lsl #32
    # the physics worlds' own box (their broad phase): a cube of the system's world size and margin, 10000 + 100 m
    # (measured 8 Dec, run r20: +-5050 on every axis; no moving body lived past it, runs r10 to r19) -> 16000 + 100
    0x7001573188: raw(0x1e212800, '{ float v_ = rt_vf32(c, 0) + rt_vf32(c, 1); if (v_ > 10000.0f && v_ < 10200.0f) v_ += 6000.0f; '
                                  'uint32_t u_; __builtin_memcpy(&u_, &v_, 4); c->v[0] = (__uint128_t)u_; }'),   # fadd s0, s0, s1
    0x700157f0e8: movf(4000.0, 6000.0),
    0x700157f0ec: raw(0xf2e89f48, '{ c->x[8] = %#xull; }' % (F(2000.0) << 32 | F(8000.0))),         # movk x8, #0x44fa, lsl #48
    # (every path joins here: the extent is logged once per world, for the proofs)
    0x700157f164: raw(0x90000008, '{ extern void rt_tides_world_phys_bounds(Cpu *); rt_tides_world_phys_bounds(c); c->x[8] = 0x7001677000ull; }',
                      mask=0x9f00001f),                                                             # adrp x8, ...
    0x700157f120: flit(LIT_P5000, 5000.0, 8000.0),
    0x700157f124: movf(4000.0, 6000.0),
    # ---- the map units (PlacementMapMgr): 192 grid units; a unit's index is (column + 3) * 12 + (row index + 2)
    0x700109e194: addi(0x90, W * H + 0x40),
    0x700109e28c: raw(0x53037efa, '{ c->x[26] = (uint32_t)((uint32_t)c->x[23] / %du - %du); }' % (H, OX)),   # lsr w26, w23, #3
    0x700109e298: raw(0x12000afc, '{ c->x[28] = (uint32_t)((uint32_t)c->x[23] %% %du - %du); }' % (H, OZ)),  # and w28, w23, #7
    0x700109e45c: cmp(0x50, W * H),
    0x700109e468: movz(0x50, W * H),
    0x700109e48c: movz(0x50, W * H),
    0x700109e514: addi(-0x50, -W * H),
    0x700109e6b0: addi(-0x4f, -(W * H - 1)),
    # a new section has a unit only when the mod has its files (the game's own 80 always have theirs)
    0x700109e868: raw(0x2a0003f4, '{ extern uint32_t rt_tides_world_unit_exists(uint64_t, int32_t, int32_t, uint32_t); '
                                  'c->x[20] = rt_tides_world_unit_exists(c->x[22], (int32_t)c->x[21], (int32_t)c->x[20], (uint32_t)c->x[0]); }'),  # mov w20, w0
    # "is the ground at this place ready" (the unit's static compound of that quarter is loaded): a new section without
    # a unit, or without that quarter's compound file, has nothing to wait for (the world paused there otherwise)
    0x700109dd08: raw(0xf941cc08, '{ extern int rt_tides_world_ground_ready(uint64_t, uint64_t); if (rt_tides_world_ground_ready(c->x[0], c->x[1])) '
                                  '{ c->x[0] = 1; return; } c->x[8] = LD64(c->x[0] + 0x398); }'),     # ldr x8, [x0, #0x398]
    # "are the map units ready at this place" (a stage waits on it when it starts: a save or a warp past the old grid
    # never got an answer): the unit of the place's section in the grown frame
    0x70010a10e8: raw(0xbd400260, '{ union { uint32_t u; float f; } x_, z_; x_.u = LD32(c->x[19]); z_.u = LD32(c->x[19] + 8); '
                                  'int ci = (int)__builtin_floorf(x_.f / 1000.0f) + %d, ri = (int)__builtin_floorf(z_.f / 1000.0f) + %d; '
                                  'if (ci < 0 || ci >= %d || ri < 0 || ri >= %d) goto L_70010a1144; '
                                  'c->x[9] = (uint32_t)(ci * %d + ri); c->x[8] = 0; goto L_70010a10b8; }' % (OX + 5, OZ + 4, W, H, H)),   # ldr s0, [x19]
    # "is this quarter of the unit near the place" (its static compound is then asked for, and the unit's ground is
    # ready only when every near quarter has its compound): a new section's quarter without a compound file is never
    # near (the start of a stage past the old grid never ended otherwise: quarters 1 1 2 1, run pP)
    0x700109db48: raw(0x39cd4009, '{ extern int rt_tides_world_compound_missing(uint64_t, uint32_t); '
                                  'if (rt_tides_world_compound_missing(c->x[0], (uint32_t)c->x[1])) { c->x[0] = 0; return; } '
                                  'c->x[9] = (uint32_t)(int32_t)(int8_t)LD8(c->x[0] + 0x350); }'),   # ldrsb w9, [x0, #0x350]
    # a unit's wait for one quarter's static compound: a new section's quarter without a compound file has none
    0x700109d600: raw(0xa9bc7bfd, '{ extern int rt_tides_world_compound_missing(uint64_t, uint32_t); '
                                  'if (rt_tides_world_compound_missing(c->x[0], (uint32_t)c->x[1])) { c->x[0] = 2; return; } '
                                  'uint64_t ea = c->sp - 0x40; ST64(ea, c->x[29]); ST64(ea + 8, c->x[30]); c->sp = ea; }'),   # stp x29, x30, [sp, #-0x40]!
    # the distance pass (which units are near): the centre's row at entry, the whole grid at the first column's end
    0x700109ff40: raw(0x1a8d0051, '{ extern void rt_tides_world_dist_z(int32_t); c->x[17] = (uint32_t)((c->nzcv >> 30) & 1 ? c->x[2] : c->x[13]); '
                                  'rt_tides_world_dist_z((int32_t)c->x[17]); }'),                 # csel w17, w2, w13, eq
    0x70010a01f4: raw(0x71015e1f, '{ extern void rt_tides_world_dist(Cpu *); rt_tides_world_dist(c); }'),  # cmp w16, #0x57
    # the unit at a position; the fixed unit of the stages that have one (F-5)
    0x70010a10b0: movz(4, 4 + OZ),
    0x70010a10b4: movz(5, 5 + OX),
    0x70010a10bc: addlsl3(),
    0x70010a10ec: movz(0x1387, 7999),
    0x70010a10fc: cmp(0xf9f, 5999),
    0x70010a1108: movz(0x1388, 8000),
    0x70010a110c: addi(0xfa0, 6000),
    # the stage's own functions (MainField, and the second grid class): the section Link is in, its name, the parser
    0x7000c545a8: movz(0x1388, 8000),
    0x7000c545d8: cmp(9, W - 1),
    0x7000c545dc: addi(0xfa0, 6000),
    0x7000c545f0: movz(9, W - 1),
    0x7000c545f8: cmp(7, H - 1),
    0x7000c545fc: bicmax(-OX),
    0x7000c54600: movz(7, H - 1),
    0x7000c54608: bicmax(-OZ),
    0x7000c54620: raw(0x11010442, '{ %sc->x[2] = rt_tides_world_letter((int32_t)c->x[2]); }' % LETTER),     # add w2, w2, #0x41
    0x7001208b5c: raw(0x11010442, '{ %sc->x[2] = rt_tides_world_letter((int32_t)c->x[2]); }' % LETTER),
    0x7000c54684: raw(0x51010508, '{ extern uint32_t rt_tides_world_column(uint32_t); c->x[8] = rt_tides_world_column((uint32_t)c->x[8]); }'),  # sub w8, w8, #0x41
    0x7001208bc0: raw(0x51010508, '{ extern uint32_t rt_tides_world_column(uint32_t); c->x[8] = rt_tides_world_column((uint32_t)c->x[8]); }'),
    0x7000c546c4: raw(0x39400108, '{ extern uint32_t rt_tides_world_row_char(uint64_t); c->x[8] = rt_tides_world_row_char(c->x[8]); }'),      # ldrb w8, [x8]
    0x7001208c00: raw(0x39400108, '{ extern uint32_t rt_tides_world_row_char(uint64_t); c->x[8] = rt_tides_world_row_char(c->x[8]); }'),
    # the callers that work the section out of a position: from the grown corner (so the division never sees a
    # negative number), then back to vanilla origin
    0x7001540c04: movz(0x1388, 8000), 0x7001540c30: addi(0xfa0, 6000), 0x7001540c4c: addr(-OX), 0x7001540c5c: addr(-OZ),
    0x700153cd4c: movz(0x1388, 8000), 0x700153cd70: addi(0xfa0, 6000), 0x700153cd80: addr(-OX), 0x700153cd8c: addr(-OZ),
    0x7001542dfc: movz(0x1388, 8000), 0x7001542e30: addi(0xfa0, 6000), 0x7001542e2c: addr(-OX), 0x7001542e40: addr(-OZ),
    # the placement centre (the place the map units are loaded round) is kept inside the world: two places
    0x700153e494: flit(0x70016a14f4, -4999.0, -7999.0), 0x700153e4a8: flit(0x70016a188c, 4999.0, 7999.0),
    0x700153e4c4: flit(0x70016a1750, -3999.0, -5999.0), 0x700153e4d8: flit(0x70016a12c8, 3999.0, 5999.0),
    0x700153f5c0: flit(0x70016a14f4, -4999.0, -7999.0), 0x700153f5e4: flit(0x70016a188c, 4999.0, 7999.0),
    0x700153f5c8: flit(0x70016a1750, -3999.0, -5999.0), 0x700153f5d4: flit(0x70016a12c8, 3999.0, 5999.0),
    # a position's section and its place inside it: rounded down (the game's rounding to zero is the same inside
    # the old grid and wrong west and north of it)
    0x700153e42c: raw(0x1e380068, '{ c->x[8] = (uint32_t)(int32_t)__builtin_floorf(rt_vf32(c, 3)); }'),     # fcvtzs w8, s3
    0x700153e434: raw(0x1e380049, '{ c->x[9] = (uint32_t)(int32_t)__builtin_floorf(rt_vf32(c, 2)); }'),     # fcvtzs w9, s2
    # ---- the per-section lists beside the map units (rails and their junctions): 192 lists, the same index
    0x70010a1b4c: movz(0x50, W * H),
    0x70010a1dec: cmp(0x50, W * H), 0x70010a24b8: cmp(0x50, W * H), 0x70010a2628: cmp(0x50, W * H),
    0x70010a280c: cmp(0x50, W * H), 0x70010a3028: cmp(0x50, W * H), 0x70010a33b8: cmp(0x50, W * H),
    0x70010a3474: cmp(0x50, W * H),
    0x70010a29ac: cmp(0x4f, W * H - 1),
    0x70010a2980: raw(0xb8777b08, '{ extern uint32_t rt_tides_world_neighbour(uint64_t); c->x[8] = rt_tides_world_neighbour(c->x[23]); }'),  # ldr w8, [x24, x23, lsl #2]
    0x70010a2ad4: flit(LIT_P5000, 5000.0, 8000.0), 0x70010a2b18: movf(4000.0, 6000.0),
    0x70010a2b7c: cmp(9, W - 1), 0x70010a2b80: ccmp(7, H - 1), 0x70010a2b90: addlsl3(),
    0x70010a2bec: cmp(7, H - 1), 0x70010a2bf0: lsl3(), 0x70010a2bfc: cmp(0xa, W), 0x70010a2c08: addlsl3(),
    0x70010a2c68: cmp(9, W - 1), 0x70010a2c74: cmp(7, H - 1), 0x70010a2d50: cmp(7, H - 1), 0x70010a2d60: cmp(9, W - 1),
    0x70010a2d74: addlsl3(),
    0x70010a3090: flit(LIT_P5000, 5000.0, 8000.0), 0x70010a30e4: movf(4000.0, 6000.0),
    0x70010a3254: cmp(9, W - 1), 0x70010a325c: cmp(7, H - 1), 0x70010a3280: addlsl3(),
    # ---- the placement objects' search tree: the world's rectangle (the leaf 30 m -> 45 m keeps its depth and its cell count: its heap has no room for more)
    0x700153e298: raw(0xa90023f5, '{ ST64(c->sp, c->x[21]); ST64(c->sp + 8, %#xull); }' % (F(-6000.0) << 32 | F(-8000.0))),   # stp x21, x8, [sp]
    0x700153e2ac: raw(0xa90127e8, '{ ST64(c->sp + 0x10, %#xull); ST64(c->sp + 0x18, (c->x[9] & ~0xffffffffull) | %#xull); }'
                      % (F(6000.0) << 32 | F(8000.0), F(45.0))),                                    # stp x8, x9, [sp, #0x10]
    # ---- a save loads where it was made: the "inside the world" test
    0x7000c44090: flit(LIT_P5000, 5000.0, 8000.0), 0x7000c440a0: movf(4000.0, 6000.0),
    # ---- a stage starts where the save (or a warp) says: the start position's clamp to the world, 0.01 m inside
    0x7000c49058: flit(0x70016a187c, F32(-4999.99), F32(-7999.99)), 0x7000c4906c: flit(0x70016a0e44, F32(4999.99), F32(7999.99)),
    0x7000c49088: flit(0x70016a155c, F32(-3999.99), F32(-5999.99)), 0x7000c4909c: flit(0x70016a19ec, F32(3999.99), F32(5999.99)),
    # ---- area statistics: the query's "inside the world" test, the 2 x 2 window of quarters, the quarter's name
    0x700117a530: flit(LIT_P5000, 5000.0, 8000.0), 0x700117a540: movf(4000.0, 6000.0),
    0x700117a880: flit(LIT_P5000, 5000.0, 8000.0), 0x700117a890: movf(4000.0, 6000.0),
    0x700117abdc: flit(LIT_P5000, 5000.0, 8000.0), 0x700117abec: movf(4000.0, 6000.0),
    0x7001366a5c: flit(LIT_P5000, 5000.0, 8000.0), 0x7001366a7c: movf(4000.0, 6000.0),
    0x7001179560: fmovi(10.0, 16.0), 0x700117956c: movz(0x12, 2 * W - 2),
    0x7001179594: fmovi(8.0, 12.0), 0x700117959c: cmp(0x12, 2 * W - 2),
    0x70011795a8: movz(0xe, 2 * H - 2), 0x70011795b4: cmp(0xe, 2 * H - 2),
    0x700117c080: raw(0x11010542, '{ %sc->x[2] = rt_tides_world_letter((int32_t)c->x[10] - %d); }' % (LETTER, OX)),   # add w2, w10, #0x41
    0x700117c084: addi(1, 1 - OZ),
    0x700117c19c: raw(0x11010542, '{ %sc->x[2] = rt_tides_world_letter((int32_t)c->x[10] - %d); }' % (LETTER, OX)),
    0x700117c1a4: addi(1, 1 - OZ),
    # ---- clustering (plants): the same window and names
    0x7001286388: fmovi(10.0, 16.0), 0x700128638c: movz(0x12, 2 * W - 2),
    0x70012863b0: fmovi(8.0, 12.0), 0x70012863b8: cmp(0x12, 2 * W - 2),
    0x70012863c4: movz(0xe, 2 * H - 2), 0x70012863d0: cmp(0xe, 2 * H - 2),
    0x7001287164: raw(0x11010516, '{ %sc->x[22] = rt_tides_world_letter((int32_t)c->x[8] - %d); }' % (LETTER, OX)),   # add w22, w8, #0x41
    0x7001287170: addi(1, 1 - OZ),
    # ---- the area maps (.beco): a file in the grown frame is read in it (runtime/tides_world.c)
    0x70011858a8: raw(0x900028c8, '{ extern int rt_tides_world_beco(Cpu *); if (rt_tides_world_beco(c)) return; c->x[8] = 0x70016a0000ull; }',
                      mask=0x9f00001f),                                                             # adrp x8, ...
    # ---- AutoPlacement: its 200 m cells (80 x 60 of them)
    0x7000b0ea2c: flit(LIT_M5000, -5000.0, -8000.0), 0x7000b0ea54: movf(-4000.0, -6000.0),
    0x7000b15a18: movf(4000.0, 6000.0), 0x7000b15a20: flit(LIT_P5000, 5000.0, 8000.0),
    0x7000b15a28: movz(0x31, W * 5 - 1), 0x7000b15a48: movz(0x27, H * 5 - 1),
    0x7000b15a54: cmp(0x31, W * 5 - 1), 0x7000b15a64: cmp(0x27, H * 5 - 1),
    0x7000b15e60: movz(0x31, W * 5 - 1), 0x7000b15e64: flit(LIT_P5000, 5000.0, 8000.0), 0x7000b15e7c: cmp(0x31, W * 5 - 1),
    0x7000b15e84: movz(0x27, H * 5 - 1), 0x7000b15e90: movf(4000.0, 6000.0), 0x7000b15ea8: cmp(0x27, H * 5 - 1),
    0x7000b16020: cmp(0x27, H * 5 - 1), 0x7000b16030: cmp(0x31, W * 5 - 1),
    0x7000b1634c: flit(LIT_M5000, -5000.0, -8000.0), 0x7000b1638c: movf(-4000.0, -6000.0),
    0x7000b0c978: movz(-5000, -8000), 0x7000b0cbfc: movz(-4000, -6000),
    # ---- grass (two long functions): cells are made inside the world only. Each keeps the x edges in registers from
    # one load and makes the z edges anew after every call
    0x70013bb0b4: flit(LIT_M5000, -5000.0, -8000.0), 0x70013bb0bc: flit(LIT_P5000, 5000.0, 8000.0),
    0x70013a8d48: flit(LIT_M5000, -5000.0, -8000.0), 0x70013a8d54: flit(LIT_P5000, 5000.0, 8000.0),
    # ---- FarModelCullMgr: its tables (which far models are hidden from each 62.5 m cell) cover the old grid only, as
    # the vanilla land lies: past the old grid nothing is culled (SAVAGEWIND_TIDES_FAR_CULL=0: nowhere)
    0x7001225db0: raw(0x37100008 | ((0x7001225e04 - 0x7001225db0) // 4) << 5,
                      '{ extern int rt_tides_world_far_cull(uint64_t); if (((uint32_t)c->x[8] >> 2 & 1) && '
                      'rt_tides_world_far_cull(c->x[20])) goto L_7001225e04; }'),                 # tbnz w8, #2, ...
    # ---- Hero's Path: a point packs x in 13 bits and z in 12 (+-4095), its cell index in 12: past the old grid
    # nothing is recorded (a wrong track otherwise), until the map screen is redone
    0x7000e7444c: raw(0xa9bd7bfd, '{ extern int rt_tides_world_track(float, float); if (!rt_tides_world_track(rt_vf32(c, 0), rt_vf32(c, 1))) return; '
                                  'uint64_t ea = c->sp - 0x30; ST64(ea, c->x[29]); ST64(ea + 8, c->x[30]); c->sp = ea; }'),   # stp x29, x30, [sp, #-0x30]!
    0x7000e746c0: raw(0xa9bd7bfd, '{ extern int rt_tides_world_track(float, float); if (!rt_tides_world_track(rt_vf32(c, 0), rt_vf32(c, 1))) return; '
                                  'uint64_t ea = c->sp - 0x30; ST64(ea, c->x[29]); ST64(ea + 8, c->x[30]); c->sp = ea; }'),
    # ---- TeraTree (the sections' trees outside the units), the tree manager: a tree's cell is (column + 5, row index
    # + 4, one of 16 cells of 250 m) in bytes, its slot row * 160 + column * 16 + cell of 1280 (or row * 10 + column
    # of 80 in the coarse mode) -> column + 8 (0..15), row + 6 (0..11), row * 256 + column * 16 + cell of 3072
    # (row * 16 + column of 192)
    0x700122cca8: addi(5, OX + 5), 0x700122ccd8: addi(4, OZ + 4),
    0x700122b10c: cmp(9, W - 1), 0x700122b1ec: cmp(9, W - 1), 0x700122b7fc: cmp(9, W - 1), 0x700122b880: cmp(9, W - 1),
    0x700122bf04: cmp(9, W - 1), 0x700122cddc: cmp(9, W - 1),
    0x700122b118: cmp(7, H - 1), 0x700122b1f8: cmp(7, H - 1), 0x700122b808: cmp(7, H - 1),
    0x700122b884: ccmp(7, H - 1), 0x700122bf0c: ccmp(7, H - 1), 0x700122cde4: ccmp(7, H - 1),
    0x700122b8e0: movz(0xa0, W * 16), 0x700122bf40: movz(0xa0, W * 16), 0x700122c50c: movz(0xa0, W * 16), 0x700122c9f8: movz(0xa0, W * 16),
    0x700122b910: movz(0xa, W), 0x700122bf74: movz(0xa, W), 0x700122c504: movz(0xa, W), 0x700122ca18: movz(0xa, W),
    0x7001229d64: movz(0x500, W * H * 16), 0x700122c4d8: movz(0x500, W * H * 16), 0x700122c820: movz(0x500, W * H * 16),
    0x7001229d04: movz(0x50, W * H), 0x700122c4dc: movz(0x50, W * H), 0x700122c81c: movz(0x50, W * H),
    # ---- TeraTree, the tree lists (what is drawn). Their 10 x 8 section records are member arrays of one object,
    # walked by unrolled loops: not growable. A tree is kept as a 16-bit fraction of its record's kilometre square
    # (0x70013cd590) and the record's corner goes to the shader (0x70013cbe00), so a record serves one section: which
    # one, and how many trees it holds, comes from the mod (runtime/tides_world.c: TreeRecords.txt, TreeCapacity.txt)
    0x70013ca400: raw(0xd102c3ff, '{ extern int rt_tides_world_tree_has(uint64_t); if (!rt_tides_world_tree_has(c->x[2])) '
                                  '{ c->x[0] = 0xffffffffu; return; } c->sp -= 0xb0; }'),                     # sub sp, sp, #0xb0
    0x70013cc804: raw(0x2a0003f4, '{ extern uint32_t rt_tides_world_tree_rec(uint64_t, int); c->x[20] = rt_tides_world_tree_rec(c->x[22], 0); }'),   # mov w20, w0 (the record's column)
    0x70013cca38: raw(0x2a0003fa, '{ extern uint32_t rt_tides_world_tree_rec(uint64_t, int); c->x[26] = rt_tides_world_tree_rec(c->x[24], 0); }'),   # mov w26, w0 (the record's column)
    0x70013cdc7c: raw(0x2a0003f8, '{ extern uint32_t rt_tides_world_tree_rec(uint64_t, int); c->x[24] = rt_tides_world_tree_rec(c->x[23], 0); }'),   # mov w24, w0 (the record's column)
    0x70013ce24c: raw(0x2a0003f7, '{ extern uint32_t rt_tides_world_tree_rec(uint64_t, int); c->x[23] = rt_tides_world_tree_rec(c->x[22], 0); }'),   # mov w23, w0 (the record's column)
    0x70013ceb18: raw(0x2a0003f6, '{ extern uint32_t rt_tides_world_tree_rec(uint64_t, int); c->x[22] = rt_tides_world_tree_rec(c->x[20], 0); }'),   # mov w22, w0 (the record's column)
    0x70013cec60: raw(0x2a0003f6, '{ extern uint32_t rt_tides_world_tree_rec(uint64_t, int); c->x[22] = rt_tides_world_tree_rec(c->x[21], 0); }'),   # mov w22, w0 (the record's column)
    0x70013c760c: raw(0x0aa87d00, '{ extern uint32_t rt_tides_world_tree_iz(void); c->x[0] = rt_tides_world_tree_iz(); }'),   # bic w0, w8, w8, asr #31 (the row, after the column's call)
    0x70013cc450: raw(0x11001508, '{ extern uint32_t rt_tides_world_tree_rec(uint64_t, int); c->x[8] = rt_tides_world_tree_rec(c->x[19], 0); }'),   # add w8, w8, #5
    0x70013cc484: raw(0x11001129, '{ extern uint32_t rt_tides_world_tree_rec(uint64_t, int); c->x[9] = rt_tides_world_tree_rec(c->x[19], 1); }'),   # add w9, w9, #4
    0x70013cd59c: raw(0x51001448, '{ extern int32_t rt_tides_world_tree_sec(uint32_t, uint32_t, int); c->x[8] = (uint32_t)(rt_tides_world_tree_sec((uint32_t)c->x[2], (uint32_t)c->x[3], 0) - 5); }'),   # sub w8, w2, #5
    0x70013cd5a8: raw(0x51001068, '{ extern int32_t rt_tides_world_tree_sec(uint32_t, uint32_t, int); c->x[8] = (uint32_t)(rt_tides_world_tree_sec((uint32_t)c->x[2], (uint32_t)c->x[3], 1) - 4); }'),   # sub w8, w3, #4
    0x70013cb6f0: raw(0x39000101, '{ extern int32_t rt_tides_world_tree_sec(uint32_t, uint32_t, int); ST8(c->x[8], rt_tides_world_tree_sec((uint32_t)c->x[1], (uint32_t)c->x[2], 0)); }'),   # strb w1, [x8]
    0x70013cb6f8: raw(0x39000502, '{ extern int32_t rt_tides_world_tree_sec(uint32_t, uint32_t, int); ST8(c->x[8] + 1, rt_tides_world_tree_sec((uint32_t)c->x[1], (uint32_t)c->x[2], 1)); }'),   # strb w2, [x8, #1]
    0x70013c86d8: raw(0x72a00080, '{ extern uint64_t rt_tides_world_tree_heap(void); c->x[0] = (uint32_t)rt_tides_world_tree_heap(); }'),   # movk w0, #4, lsl #16 (0x4b000)
    # ---- the terrain scene's heap ("Terrain Scene", 0x1900000): grown with the mod's tscb area count (the terrain
    # tree's nodes ran it out with the 15-island world's 15,678 areas: a NULL node written at 0 while loading, 9 Dec)
    0x7000c5f614: raw(0x52a03200, '{ extern uint64_t rt_tides_world_terrain_heap(void); c->x[0] = (uint32_t)rt_tides_world_terrain_heap(); }'),   # mov w0, #0x1900000
    0x70013cc6a4: raw(0x913a7129, '{ extern uint64_t rt_tides_world_tree_cap(void); c->x[9] = rt_tides_world_tree_cap(); }'),    # add x9, x9, #0xe9c
    0x70013cc84c: raw(0x913a7129, '{ extern uint64_t rt_tides_world_tree_cap(void); c->x[9] = rt_tides_world_tree_cap(); }'),
    0x70013cca6c: raw(0x913a718c, '{ extern uint64_t rt_tides_world_tree_cap(void); c->x[12] = rt_tides_world_tree_cap(); }'),  # add x12, x12, #0xe9c
    # ---- the map screen draws the grown world scaled (runtime/tides_world.c): its one world-to-map scale, set before
    # the game uses it (the view's limits, the cursor from a world place, the view's centre)
    0x7000d88bac: raw(0xbd48b260, '{ extern void rt_tides_world_map(uint64_t); rt_tides_world_map(c->x[19]); c->v[0] = (__uint128_t)LD32(c->x[19] + 0x8b0); }'),   # ldr s0, [x19, #0x8b0]
    0x7000d8c870: raw(0xbd48b001, '{ extern void rt_tides_world_map(uint64_t); rt_tides_world_map(c->x[0]); c->v[1] = (__uint128_t)LD32(c->x[0] + 0x8b0); }'),   # ldr s1, [x0, #0x8b0]
    0x7000d8ca30: raw(0xbd48b260, '{ extern void rt_tides_world_map(uint64_t); rt_tides_world_map(c->x[19]); c->v[0] = (__uint128_t)LD32(c->x[19] + 0x8b0); }'),   # ldr s0, [x19, #0x8b0]
    0x7000d8bd98: raw(0xbd48b001, '{ extern void rt_tides_world_map(uint64_t); rt_tides_world_map(c->x[0]); c->v[1] = (__uint128_t)LD32(c->x[0] + 0x8b0); }'),   # ldr s1, [x0, #0x8b0]
    0x7000d8be80: raw(0xbd48b000, '{ extern void rt_tides_world_map(uint64_t); rt_tides_world_map(c->x[0]); c->v[0] = (__uint128_t)LD32(c->x[0] + 0x8b0); }'),   # ldr s0, [x0, #0x8b0]
    0x7000d8c1cc: raw(0xbd48b002, '{ extern void rt_tides_world_map(uint64_t); rt_tides_world_map(c->x[0]); c->v[2] = (__uint128_t)LD32(c->x[0] + 0x8b0); }'),   # ldr s2, [x0, #0x8b0]
    0x7000d74860: raw(0xbd48b002, '{ extern void rt_tides_world_map(uint64_t); rt_tides_world_map(c->x[0]); c->v[2] = (__uint128_t)LD32(c->x[0] + 0x8b0); }'),   # ldr s2, [x0, #0x8b0]
    # ---- the map screen's pin: a place inside the world
    0x7000da7214: flit(LIT_M5000, -5000.0, -8000.0), 0x7000da7224: flit(LIT_P5000, 5000.0, 8000.0),
    0x7000da7230: movf(-4000.0, -6000.0), 0x7000da7244: movf(4000.0, 6000.0),
}

for _a in (0x70013bb050, 0x70013bb42c, 0x70013bb9dc, 0x70013bbbd4, 0x70013bbcbc, 0x70013bc048, 0x70013bdd64, 0x70013be200,
           0x70013be654, 0x70013be824, 0x70013be9b0, 0x70013a8d78, 0x70013aa050, 0x70013aaa5c):
    PATCHES[_a] = movf(-4000.0, -6000.0)
for _a in (0x70013bb054, 0x70013bb414, 0x70013bb9e0, 0x70013bbbd8, 0x70013bbcc4, 0x70013bc04c, 0x70013bdd6c, 0x70013be208,
           0x70013be65c, 0x70013be82c, 0x70013be9c4, 0x70013a8d7c, 0x70013aa058, 0x70013aaa64):
    PATCHES[_a] = movf(4000.0, 6000.0)


def table(version_ok=True):
    """address -> patch, for the 1.9.0 main module."""
    return dict(PATCHES) if version_ok else {}
