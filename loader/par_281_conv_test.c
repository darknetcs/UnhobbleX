// par_281_conv_test.c - compares par_281_conv.c with the particle-shape tests of a 2.8.1.57 or 2.8.1.58 PhysXCore.dll (the core's own code) and
// times both: the convex test every output byte, the triangle test that no call is skipped that writes.  Not part of the loader.
// Build (Linux, as build.sh, with -msse2): clang-cl ... par_281_conv_test.c
//   par_281_conv_test.exe <PhysXCore.dll> [recording.bin] [millions of generated calls] [seed]
//   par_281_conv_test.exe <PhysXCore.dll> tri [recording.bin] [millions of generated calls] [seed]   the particle-triangle test (core+0x24BC20)
// The recording is what the diagnostic build (par_281_rec.c) writes in a game.
#define PAR_281_CONV_TEST
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "par_281_conv.c"
#define RVA_CONV   0x24CA80
#define RVA_CSITE1 0x24CA5F
#define RVA_CSITE2 0x24CF45
typedef void (__fastcall *conv_fn)(void* self, void* edx, unsigned char* r, unsigned n, const float* plane);
static int site_ok(const unsigned char* b, unsigned s, unsigned t) { return b[s] == 0xE8 && s + 5 + *(const int*)(b + s + 1) == t; }

static unsigned g_seed = 4242;
static unsigned rnd(void) { g_seed ^= g_seed << 13; g_seed ^= g_seed >> 17; g_seed ^= g_seed << 5; return g_seed; }
static float rf(float a, float b) { return a + (b - a) * (float)(rnd() >> 8) / 16777216.0f; }
static double ms(void) { LARGE_INTEGER t, f; QueryPerformanceCounter(&t); QueryPerformanceFrequency(&f); return t.QuadPart * 1e3 / f.QuadPart; }
static float odd(void)
{
    static const unsigned bits[] = { 0x7FC00000u, 0xFFC00000u, 0x7F800000u, 0xFF800000u, 0x80000000u, 0x00000000u, 0x00000001u, 0x80000001u,
                                     0x007FFFFFu, 0x7F7FFFFFu, 0x7F800001u, 0xFF800001u, 0x7FA00000u, 0xFF7FFFFFu, 0x3F800000u, 0xBF800000u, 0x1E3CE508u, 0x5D5E0B6Bu };
    unsigned b = bits[rnd() % (sizeof bits / sizeof bits[0])]; float f; memcpy(&f, &b, 4); return f;
}

static unsigned long long g_cmp, g_bad, g_fallback, g_written, g_paths[8];
static void compare(conv_fn orig, unsigned char* self, const unsigned char* r0, unsigned n, const float* pl)
{
    unsigned char a[0x38], b[0x38]; memcpy(a, r0, 0x38); memcpy(b, r0, 0x38);
    orig(self, NULL, a, n, pl);
    int done = par_281_conv_exact(self, b, n, pl);
    ++g_cmp;
    if (!done) { ++g_fallback; return; }
    if (memcmp(a, b, 0x38)) {
        if (++g_bad <= 8) {
            printf("MISMATCH (n=%u, flags in %04X out %04X / %04X):\n", n, *(unsigned short*)(r0 + 4), *(unsigned short*)(a + 4), *(unsigned short*)(b + 4));
            for (int o = 0; o < 0x38; o += 4) if (memcmp(a + o, b + o, 4)) printf("   +%02X core %08X  rewrite %08X\n", o, *(unsigned*)(a + o), *(unsigned*)(b + o));
        }
        return;
    }
    if (memcmp(a, r0, 0x38)) ++g_written;
    unsigned short f = *(unsigned short*)(a + 4) & ~*(const unsigned short*)(r0 + 4);
    g_paths[f & 4 ? (*(float*)a == 0.0f ? 1 : 2) : f & 0x18 ? (f & 0x10 ? (f & 8 ? 5 : 3) : 4) : 0]++;
}

// a box (6 planes, possibly rotated) or another convex of n planes around a centre; the particle path ends inside, crosses, grazes or misses
static void make_case(unsigned char* self, unsigned char* r, float* pl, unsigned* pn, int c)
{
    unsigned n = c % 5 ? 6 : 1 + rnd() % 16; *pn = n;
    float cx = rf(-50, 50), cy = rf(-5, 20), cz = rf(-50, 50), h = rf(0.05f, 3);
    float ang = rf(0, 6.2831853f), ca = cosf(ang), sa = sinf(ang);
    for (unsigned i = 0; i < n; ++i) {
        float nx, ny, nz;
        if (n == 6) { int ax = i >> 1; float s = i & 1 ? -1.f : 1.f; nx = ax == 0 ? s : 0; ny = ax == 1 ? s : 0; nz = ax == 2 ? s : 0;
                      if (c % 3) { float x = nx * ca - nz * sa, z = nx * sa + nz * ca; nx = x; nz = z; } }
        else { nx = rf(-1, 1); ny = rf(-1, 1); nz = rf(-1, 1); float l = sqrtf(nx * nx + ny * ny + nz * nz) + 1e-9f; nx /= l; ny /= l; nz /= l; }
        float ext = h * (n == 6 ? rf(0.5f, 2) : 1);
        pl[i * 4] = nx; pl[i * 4 + 1] = ny; pl[i * 4 + 2] = nz; pl[i * 4 + 3] = nx * cx + ny * cy + nz * cz + ext;
    }
    float R = (c & 7) == 0 ? rf(0.001f, 2) : (c & 1 ? 0.1f : 0.2f); *(float*)(self + 0x20) = R;
    memset(r, 0, 0x38);
    float* v = (float*)(r + 8);
    float sp = h * rf(0.2f, 3);
    v[0] = cx + rf(-sp, sp); v[1] = cy + rf(-sp, sp); v[2] = cz + rf(-sp, sp);
    float step = (c % 4 == 0) ? rf(0, 0.05f) : rf(0, 2 * sp);
    v[3] = v[0] + rf(-step, step); v[4] = v[1] + rf(-step, step); v[5] = v[2] + rf(-step, step);
    if (c % 9 == 0) { v[3] = v[0]; v[4] = v[1]; v[5] = v[2]; }                     // no motion: e = 0 everywhere
    if (c % 11 == 0) v[rnd() % 6] = v[rnd() % 6];
    *(unsigned short*)(r + 4) = (unsigned short)(rnd() % 7 == 0 ? 2 : rnd() % 3 == 0 ? (rnd() & 0x1D) : 0);
    for (int k = 0; k < 14; ++k) *(unsigned*)(r + 0x0C + 4 * 8 + (k % 3) * 4) = rnd();   // junk in the output fields (+2C..+37), as in a game
    if (c % 13 == 0) { int k = rnd() % 4; if (k == 0) v[rnd() % 6] = odd(); else if (k == 1) pl[rnd() % (n * 4)] = odd(); else if (k == 2) *(float*)(self + 0x20) = odd();
                       else { float s = odd(); for (int j = 0; j < 6; ++j) v[j] = s; } }
    if (c % 17 == 0) { float big = rf(1e35f, 3.4e38f) * (rnd() & 1 ? -1 : 1); v[rnd() % 6] = big; pl[3 + 4 * (rnd() % n)] = -big; }
    if (c % 7 == 3) {                                               // snapped to a 1/8 grid, with axis normals: many exact ties between planes
        for (int j = 0; j < 6; ++j) v[j] = floorf(v[j] * 8) / 8;
        for (unsigned i = 0; i < n * 4; ++i) pl[i] = (i & 3) == 3 ? floorf(pl[i] * 8) / 8 : roundf(pl[i]);
        if (rnd() & 1) *(float*)(self + 0x20) = 0.125f * (1 + rnd() % 8);
    }
    if (c % 101 == 0) *pn = 0;
}

// core+0x24BC20 against tri_no_write: where the rewrite says the original writes nothing, it must not write anything
typedef void (__fastcall *tri_t)(void* self, void* edx, unsigned char* p, const float* tri);
static unsigned long long g_tbad, g_tcalls, g_twrote, g_textra;
static void tri_one(tri_t orig, unsigned char* self, const unsigned char* p0, const float* tri)
{
    unsigned char q[0xB8]; memcpy(q, p0, 0xB8);
    orig(self, NULL, q, tri);
    int wrote = memcmp(q, p0, 0xB8) != 0, skip = tri_no_write(self, p0, tri);
    ++g_tcalls; g_twrote += wrote;
    if (skip && wrote) { if (++g_tbad <= 8) { printf("TRI MISMATCH: the rewrite skips a call that writes (R %g, flags %04X)\n", *(float*)(self + 0x20), *(const unsigned short*)p0); } }
    if (!skip && !wrote) ++g_textra;
}
static float tri_val(int wild, float lo, float hi) { return wild && rnd() % 6 == 0 ? (rnd() & 1 ? odd() : rf(-1e30f, 1e30f)) : rf(lo, hi); }
static void tri_gen(tri_t orig, unsigned calls)
{
    static unsigned char p[0xB8]; float tri[9]; unsigned char self[0x40] = { 0 };
    for (unsigned i = 0; i < calls; ++i) {
        int wild = i % 9 == 0, grid = i % 7 == 3, kind = i % 11;  // kinds: 1 collinear, 2 zero edge, 4/5 little motion, 6 crossing, 7/8 at the fast path boundary
        for (int k = 0; k < 0xB8; ++k) p[k] = (unsigned char)rnd();
        float* A = (float*)(p + 0x70); float* B = (float*)(p + 0x7C);
        float sc = rf(0.05f, 4);
        for (int k = 0; k < 3; ++k) tri[k] = tri_val(wild, -50, 50);
        for (int k = 3; k < 9; ++k) tri[k] = tri_val(wild, -sc, sc);
        if (kind == 1) for (int k = 6; k < 9; ++k) tri[k] = tri[k - 3] * rf(-2, 2);                      // collinear edges
        if (kind == 2) for (int k = 3 + 3 * (rnd() & 1), j = 0; j < 3; ++j) tri[k + j] = 0;            // a zero edge
        float R = i % 5 == 0 ? rf(0.001f, 1) : (i & 1 ? 0.1f : 0.2f);
        *(float*)(self + 0x20) = wild && rnd() % 9 == 0 ? odd() : R;
        float s = rf(-0.3f, 1.3f), t = rf(-0.3f, 1.3f), h = rf(-2 * R, 2 * R);
        float nx = tri[4] * tri[8] - tri[5] * tri[7], ny = tri[5] * tri[6] - tri[3] * tri[8], nz = tri[3] * tri[7] - tri[4] * tri[6];
        float l = sqrtf(nx * nx + ny * ny + nz * nz); if (!(l > 1e-20f)) { nx = 0; ny = 1; nz = 0; l = 1; }
        nx /= l; ny /= l; nz /= l;
        float n[3] = { nx, ny, nz };
        for (int k = 0; k < 3; ++k) B[k] = tri[k] + s * tri[3 + k] + t * tri[6 + k] + h * n[k];
        float mv = kind == 4 ? 0 : kind == 5 ? rf(0, 0.01f) : rf(0, 3 * R + 0.5f);
        for (int k = 0; k < 3; ++k) A[k] = B[k] + rf(-mv, mv) + (kind == 6 ? n[k] * rf(0, 4 * R) : 0);          // kind 6: A in front, a crossing
        if (wild) for (int k = 0; k < 6; ++k) if (rnd() % 8 == 0) (k < 3 ? A : B)[k % 3] = tri_val(1, -1, 1);
        if (grid) {
            for (int k = 0; k < 9; ++k) tri[k] = roundf(tri[k] * 4) / 4;
            for (int k = 0; k < 3; ++k) { A[k] = roundf(A[k] * 8) / 8; B[k] = roundf(B[k] * 8) / 8; }
            *(float*)(self + 0x20) = 0.125f * (1 + rnd() % 4);
        }
        if (kind == 7 || kind == 8) {                     // B just about 2R outside the triangle's box on one axis: the fast path's boundary
            int k = rnd() % 3; float c[4] = { tri[k], tri[k] + tri[3 + k], tri[k] + tri[6 + k], tri[k] + tri[3 + k] + tri[6 + k] };
            float lo = c[0], hi = c[0]; for (int j = 1; j < 4; ++j) { if (c[j] < lo) lo = c[j]; if (c[j] > hi) hi = c[j]; }
            float Rr = *(float*)(self + 0x20); if (!(Rr >= 0 && Rr < 1e30f)) Rr = 0.1f;
            float dd = 2 * Rr * (1 + rf(-3e-5f, 3e-5f)) + rf(-1e-6f, 1e-6f) * fabsf(hi);
            B[k] = kind == 7 ? hi + dd : lo - dd;
            for (int j = 0; j < 3; ++j) A[j] = B[j] + rf(-Rr, Rr);
        }
        *(unsigned short*)p = (unsigned short)(rnd() % 3 == 0 ? (rnd() & 0xFF) : 0);
        tri_one(orig, self, p, tri);
    }
}
static int tri_test(const unsigned char* base, const char* file, unsigned calls)
{
    tri_t orig = (tri_t)(base + 0x24BC20);
    if (file) {
        FILE* f = fopen(file, "rb"); if (!f) { puts("no recording"); return 2; }
        fseek(f, 0, SEEK_END); long len = ftell(f); fseek(f, 0, SEEK_SET);
        unsigned char* p = (unsigned char*)malloc(len); fread(p, 1, len, f); fclose(f);
        const unsigned RB = 20 + 0x24 + 2 * 0xB8; unsigned n = (unsigned)(len / RB), bad = 0, extra = 0, kinds[2] = { 0, 0 };
        unsigned char self[0x40] = { 0 };
        for (unsigned i = 0; i < n; ++i) {
            const unsigned char* o = p + (size_t)i * RB; unsigned kind = *(const unsigned short*)(o + 6) & 1; memcpy(self + 0x20, o + 16, 4);
            int skip = tri_no_write(self, o + 20 + 0x24, (const float*)(o + 20)); ++kinds[kind];
            if (skip && kind) ++bad; if (!skip && !kind) ++extra;
            tri_one(orig, self, o + 20 + 0x24, (const float*)(o + 20));                               // and against the core itself
        }
        printf("recording: %u game calls (%u wrote nothing, %u wrote): %u skipped that wrote, %u not skipped that wrote nothing\n", n, kinds[0], kinds[1], bad, extra);
        // time: the game's mix is 99.2%% calls that write nothing; time those
        double t0 = ms(); unsigned char q[0xB8]; volatile int sink = 0; g_tri_fast = 0;
        for (int rep = 0; rep < 20; ++rep) for (unsigned i = 0; i < n; ++i) { const unsigned char* o = p + (size_t)i * RB; if (*(const unsigned short*)(o + 6)) continue;
            memcpy(self + 0x20, o + 16, 4); memcpy(q, o + 20 + 0x24, 0xB8); orig(self, NULL, q, (const float*)(o + 20)); sink += q[0]; }
        double t1 = ms();
        for (int rep = 0; rep < 20; ++rep) for (unsigned i = 0; i < n; ++i) { const unsigned char* o = p + (size_t)i * RB; if (*(const unsigned short*)(o + 6)) continue;
            memcpy(self + 0x20, o + 16, 4); memcpy(q, o + 20 + 0x24, 0xB8); sink += tri_no_write(self, q, (const float*)(o + 20)); }
        double t2 = ms(); unsigned long long fast = g_tri_fast;
        g_tri_fast = 0;
        for (int rep = 0; rep < 20; ++rep) for (unsigned i = 0; i < n; ++i) { const unsigned char* o = p + (size_t)i * RB; if (*(const unsigned short*)(o + 6)) continue;
            memcpy(self + 0x20, o + 16, 4); memcpy(q, o + 20 + 0x24, 0xB8); sink += q[3]; }
        double t3 = ms();
        printf("time per call that writes nothing: core %.1f ns, rewrite %.1f ns (%.2fx); the loop's own copying %.1f ns; fast path taken by %.1f%%\n",
               (t1 - t0) * 1e6 / (20.0 * kinds[0]), (t2 - t1) * 1e6 / (20.0 * kinds[0]), (t1 - t0) / (t2 - t1), (t3 - t2) * 1e6 / (20.0 * kinds[0]),
               100.0 * (double)fast / (20.0 * kinds[0]));
        if (bad) return 1;
    }
    tri_gen(orig, calls);
    printf("all: %llu calls, %llu wrote; %llu skipped that wrote (must be 0), %llu not skipped that wrote nothing\n", g_tcalls, g_twrote, g_tbad, g_textra);
    return g_tbad != 0;
}

int main(int argc, char** argv)
{
    if (argc < 2) { puts("usage: par_281_conv_test <PhysXCore.dll> [recording.bin] [millions of generated calls] [seed]"); return 2; }
    HMODULE m = LoadLibraryExA(argv[1], NULL, DONT_RESOLVE_DLL_REFERENCES);
    if (!m) { printf("cannot load %s\n", argv[1]); return 2; }
    const unsigned char* base = (const unsigned char*)m;
    if (!site_ok(base, RVA_CSITE1, RVA_CONV) || !site_ok(base, RVA_CSITE2, RVA_CONV)) { puts("not a 2.8.1.57/58 core"); return 2; }
    conv_fn orig = (conv_fn)(base + RVA_CONV);
    { unsigned short cw; __asm { fnstcw cw } printf("x87 control word %04X, MXCSR %08X, modes_ok %d\n", cw, _mm_getcsr(), modes_ok()); }
    unsigned char self[0x40] = { 0 };
    int arg = 2;
    if (argc > 2 && !strcmp(argv[2], "tri")) {      // tri [recording.bin] [millions] [seed]
        int a = 3; const char* file = argc > a && strstr(argv[a], ".bin") ? argv[a++] : NULL;
        unsigned calls = (argc > a ? (unsigned)atoi(argv[a]) : 5) * 1000000u; ++a;
        if (argc > a) g_seed = (unsigned)atoi(argv[a]) * 2654435761u | 1;
        return tri_test(base, file, calls);
    }
    if (argc > arg && strstr(argv[arg], ".bin")) {
        FILE* f = fopen(argv[arg++], "rb"); if (!f) { puts("no recording"); return 2; }
        fseek(f, 0, SEEK_END); long len = ftell(f); fseek(f, 0, SEEK_SET);
        unsigned char* p = (unsigned char*)malloc(len); fread(p, 1, len, f); fclose(f);
        size_t at = 0; unsigned recs = 0, bad_rec = 0;
        while (at + 132 <= (size_t)len) {
            unsigned n = *(unsigned short*)(p + at + 6); memcpy(self + 0x20, p + at + 16, 4);
            const unsigned char* before = p + at + 20; const unsigned char* after = before + 0x38; const float* pl = (const float*)(after + 0x38);
            unsigned char b[0x38]; memcpy(b, before, 0x38);
            if (par_281_conv_exact(self, b, n, pl)) { if (memcmp(b, after, 0x38)) ++bad_rec; } else ++g_fallback;
            ++recs; at += 132 + 16 * (size_t)n;
        }
        printf("recording: %u game calls, %u differ from what the game's core wrote, %llu ran the original\n", recs, bad_rec, g_fallback);
        // timing on the recorded calls
        double t0 = ms(); for (int rep = 0; rep < 10; ++rep) for (at = 0; at + 132 <= (size_t)len; ) { unsigned n = *(unsigned short*)(p + at + 6); unsigned char b[0x38];
            memcpy(self + 0x20, p + at + 16, 4); memcpy(b, p + at + 20, 0x38); orig(self, NULL, b, n, (const float*)(p + at + 132)); at += 132 + 16 * (size_t)n; }
        double t1 = ms(); for (int rep = 0; rep < 10; ++rep) for (at = 0; at + 132 <= (size_t)len; ) { unsigned n = *(unsigned short*)(p + at + 6); unsigned char b[0x38];
            memcpy(self + 0x20, p + at + 16, 4); memcpy(b, p + at + 20, 0x38); par_281_conv_exact(self, b, n, (const float*)(p + at + 132)); at += 132 + 16 * (size_t)n; }
        double t2 = ms();
        { double c0 = ms(); volatile int sink = 0;
          for (int rep = 0; rep < 10; ++rep) for (at = 0; at + 132 <= (size_t)len; ) { unsigned n = *(unsigned short*)(p + at + 6); unsigned char b[0x38];
              memcpy(self + 0x20, p + at + 16, 4); memcpy(b, p + at + 20, 0x38); if (modes_ok()) par_281_conv_exact(self, b, n, (const float*)(p + at + 132)); at += 132 + 16 * (size_t)n; }
          double c1 = ms();
          for (int rep = 0; rep < 10; ++rep) for (at = 0; at + 132 <= (size_t)len; ) { unsigned n = *(unsigned short*)(p + at + 6); unsigned char b[0x38]; unsigned short cw;
              memcpy(self + 0x20, p + at + 16, 4); memcpy(b, p + at + 20, 0x38); __asm { fnstcw cw } if ((cw & 0x0F3F) == 0x023F) par_281_conv_exact(self, b, n, (const float*)(p + at + 132)); at += 132 + 16 * (size_t)n; }
          double c2 = ms();
          printf("rewrite with the full mode check %.1f ns, with the x87 check only %.1f ns\n", (c1 - c0) * 1e6 / (10.0 * recs), (c2 - c1) * 1e6 / (10.0 * recs)); (void)sink; }
        printf("time per recorded call: core %.1f ns, rewrite %.1f ns (%.2fx)\n", (t1 - t0) * 1e6 / (10.0 * recs), (t2 - t1) * 1e6 / (10.0 * recs), (t1 - t0) / (t2 - t1));
        if (bad_rec) return 1;
        g_fallback = 0;
    }
    unsigned calls = (argc > arg ? (unsigned)atoi(argv[arg]) : 5) * 1000000u; ++arg;
    if (argc > arg) g_seed = (unsigned)atoi(argv[arg]) * 2654435761u | 1;
    static float pl[64 * 4]; unsigned char r[0x38];
    for (unsigned i = 0; i < calls; ++i) { unsigned n; make_case(self, r, pl, &n, (int)i); compare(orig, self, r, n, pl); }
    { unsigned long long all = 0; for (int i = 0; i < 8; ++i) all += g_paths[i]; }
    printf("generated: %llu calls, %llu differ, %llu ran the original; outputs written %llu: start inside %llu, hit %llu, push-out 0x10 %llu, 8 %llu, both %llu\n",
           g_cmp, g_bad, g_fallback, g_written, g_paths[1], g_paths[2], g_paths[3], g_paths[4], g_paths[5]);
    return g_bad ? 1 : 0;
}
