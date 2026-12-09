// Tides of the Wild (ACCEPTANCE_GATES G08): the sea haze and the far cutoff, made in BOTW's own distance blur pass.
//
// The pass (fs f7731492223eb16a; exec.c blur_edge_source) is one full-screen draw over the lit scene, after the water
// and before the bloom and the tone mapping: for every pixel that is not sky it reads the scene's linear depth (t0) and
// blends a half-size copy of the scene (t1) over the pixel by that depth, with alpha. The same draw can lay a haze over
// the pixel: no pass, no target and no texture of ours. Its source is found by the same lines as the blur's fix, and
// these are added (the translation and its caches are untouched; another translation is left as it is):
//   - the pixel's distance from the camera: the linear depth d as view depth, d x ltint[8].x + ltint[8].y (metres),
//     times the length of the pixel's ray (the tangents of half the view, ltint[8].zw);
//   - the haze's share h = 1 - e^(-density x distance) (ltint[7].y);
//   - the cutoff's share k: 0 up to the cutoff less its fade (ltint[7].z, ltint[9].z), 1 from the cutoff on: past it a
//     pixel that is not sky shows nothing of the world;
//   - the low sky's colour round the pixel's direction: six reads of the half-size copy from 1.1 to 4.6 degrees above
//     the horizon (the horizon's row from the camera's pitch, ltint[9].xy); a read that is not sky (its depth) counts
//     for a twentieth, a bright one (the sun) for less. So both colours below follow the hour and the weather;
//   - the haze's colour: that sky colour times the tone (ltint[9].w; under 1: nearer the far sea's own, so an island
//     fades toward the sea it stands in and still stands out against the sky);
//   - the colour past the cutoff: above the horizon the sky colour itself (land there takes the colour of the sky
//     behind it), from a quarter of a degree below the horizon down the haze's (the far sea and its haze);
//   - the blur and both in one blend: alpha 1 - (1 - blur)(1 - h)(1 - k), the colour their weighted mean. Pixels the
//     blur left alone (too near for it) are drawn for the haze; under 0.2 % they are not.
// With no density and no cutoff (ltint[7].y and .z both 0: the default) the shader does what the game's does, pixel for
// pixel. Video > Depth of field off keeps the draw for the haze with the blur's own alpha at 0 (ltint[7].w).
// The floats are tides_boat.h's block (tides_shader_block; exec.c tides_haze_fill adds the renderer's).
// SAVAGEWIND_TIDES_NO_HAZE=1: the source is left alone (no haze and no cutoff picture, whatever the keys say).
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "tides_haze.h"

static const char k_fn[] =
    "// (Tides: the low sky's colour round the screen column u, for the haze)\n"
    "vec3 sw_hz_sky(float u) {\n"
    "  float tp = ltint[9].x / max(ltint[9].y, 0.01f);\n"
    "  float k = abs(ltint[8].w) > 1e-4f ? 0.5f / ltint[8].w : 0.0f;\n"
    "  vec3 acc = vec3(0.0f);\n"
    "  float ws = 0.0f;\n"
    "  for (int i = 0; i < 6; i++) {\n"
    "    float te = i % 3 == 0 ? 0.02f : i % 3 == 1 ? 0.045f : 0.08f;\n"
    "    vec2 q = vec2(clamp(u + 0.04f * float(i) - 0.10f, 0.01f, 0.99f), clamp(0.5f + k * (te - tp) / (1.0f + te * tp), 0.01f, 0.99f));\n"
    "    vec3 c = max(textureLod(t1, q, 0.0f).rgb, vec3(0.0f));\n"
    "    float w = (textureLod(t0, q, 0.0f).x >= uintBitsToFloat(cb3[0][2]) ? 1.0f : 0.05f) / (1.0f + dot(c, vec3(0.299f, 0.587f, 0.114f)));\n"
    "    acc += c * w;\n"
    "    ws += w;\n"
    "  }\n"
    "  return acc / max(ws, 1e-6f);\n"
    "}\n";
static const char k_init[] = "  bool sw_hz = ltint[7].y > 0.0f || ltint[7].z > 0.0f;   // (Tides: a haze or a cutoff is set)\n";
static const char k_disc[] = "if (!sw_hz) discard;";
static const char k_post[] =
    "  if (sw_hz) {   // (Tides: the haze over the blur, and the cutoff)\n"
    "    vec2 sw_uv = vec2(uintBitsToFloat(r4), uintBitsToFloat(r5));\n"
    "    float sw_z = textureLod(t0, sw_uv, 0.0f).x * ltint[8].x + ltint[8].y;\n"
    "    vec2 sw_n = (sw_uv * 2.0f - 1.0f) * ltint[8].zw;\n"
    "    float sw_d = sw_z * sqrt(1.0f + dot(sw_n, sw_n));\n"
    "    float sw_h = ltint[7].y > 0.0f ? 1.0f - exp(-ltint[7].y * max(sw_d, 0.0f)) : 0.0f;\n"
    "    float sw_k = ltint[7].z > 0.0f ? smoothstep(ltint[7].z - max(ltint[9].z, 1.0f), ltint[7].z, sw_d) : 0.0f;\n"
    "    float sw_b = ltint[7].w > 0.5f ? clamp(uintBitsToFloat(r3), 0.0f, 1.0f) : 0.0f;\n"
    "    float sw_t = (1.0f - sw_h) * (1.0f - sw_k);   // (what is left of the scene and the blur)\n"
    "    float sw_a = 1.0f - (1.0f - sw_b) * sw_t;\n"
    "    if (!(sw_a > 0.002f)) discard;\n"
    "    vec3 sw_c = vec3(uintBitsToFloat(r0), uintBitsToFloat(r1), uintBitsToFloat(r2)) * (sw_b * sw_t);\n"
    "    if (sw_t < 1.0f) {\n"
    "      vec3 sw_s = sw_hz_sky(sw_uv.x), sw_m = sw_s * ltint[9].w;\n"
    "      float sw_e = (sw_n.y * ltint[9].y + ltint[9].x) * inversesqrt(1.0f + dot(sw_n, sw_n));   // (the ray's rise: the sine of its elevation)\n"
    "      sw_c += sw_m * (sw_h * (1.0f - sw_k)) + mix(sw_m, sw_s, smoothstep(-0.004f, 0.0f, sw_e)) * sw_k;\n"
    "    }\n"
    "    sw_c /= sw_a;\n"
    "    r0 = floatBitsToUint(sw_c.x); r1 = floatBitsToUint(sw_c.y); r2 = floatBitsToUint(sw_c.z); r3 = floatBitsToUint(sw_a);\n"
    "  }\n";

static const char *only(const char *from, const char *what) {  // the one place of `what` from `from` on; NULL: none or several
    const char *a = from ? strstr(from, what) : NULL;
    return a && !strstr(a + 1, what) ? a : NULL;
}

char *tides_haze_source(const char *s, bool fragment, int ntex) {
    static int on = -1;
    if (on < 0) on = getenv("SAVAGEWIND_TIDES_NO_HAZE") == NULL;
    if (!on || !fragment || !s || ntex != 2) return NULL;
    static const char decl[] = "uniform Tint { vec4 ltint[2]; };", decl10[] = "uniform Tint { vec4 ltint[10]; };";
    static const char mainl[] = "void main() {\n", outl[] = "  c0[0] = as_f(r0);\n", disc[] = "discard;";
    // the distance blur's source: its depth read at (r4, r5), its sky test, its copy read (the game's or the fixed one)
    if (!strstr(s, "texture(t0, vec2(uintBitsToFloat(r4), uintBitsToFloat(r5)))") || !strstr(s, ">= uintBitsToFloat(cb3[0][2])") ||
        !strstr(s, "uniform sampler2D t0;") || !strstr(s, "uniform sampler2D t1;") ||
        !(only(s, "textureLod(t1, vec2(uintBitsToFloat(r4), uintBitsToFloat(r5)), uintBitsToFloat(r7))") ||
          only(s, "sw_blur_read(vec2(uintBitsToFloat(r4), uintBitsToFloat(r5)), uintBitsToFloat(r7))")))
        return NULL;
    const char *d = only(s, decl), *m = only(s, mainl), *o = only(m, outl);
    const char *d1 = m ? strstr(m, disc) : NULL, *d2 = d1 ? only(d1 + 1, disc) : NULL;  // (the sky's, then the blur's own)
    // (the screen position stays in r4 and r5: each is set once)
    if (!d || !m || !o || !d2 || d > m || d2 > o || !only(m, "\n    r4 = ") || !only(m, "\n    r5 = ") || strstr(s, "sw_hz")) return NULL;
    size_t n = strlen(s);
    char *out = malloc(n + sizeof decl10 + sizeof k_fn + sizeof k_init + sizeof k_disc + sizeof k_post + 1), *w = out;
    if (!out) return NULL;
#define PUT(p, len) (memcpy(w, (p), (len)), w += (len))
#define LIT(a) PUT(a, sizeof(a) - 1)
    PUT(s, (size_t)(d - s)); LIT(decl10);
    d += sizeof decl - 1;
    PUT(d, (size_t)(m - d)); LIT(k_fn); LIT(mainl); LIT(k_init);
    m += sizeof mainl - 1;
    PUT(m, (size_t)(d2 - m)); LIT(k_disc);
    d2 += sizeof disc - 1;
    PUT(d2, (size_t)(o - d2)); LIT(k_post);
    PUT(o, n - (size_t)(o - s));
#undef LIT
#undef PUT
    *w = 0;
    return out;
}
