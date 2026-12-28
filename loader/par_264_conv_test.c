// par_264_conv_test.c - offline test of par_264_conv.h against the original 2.6.4 convex test (needs the 2.6.4 PhysXCore.dll, 2,946,336 bytes).
// Build (x86): cl /nologo /O2 /W3 par_264_conv_test.c        Run: par_264_conv_test.exe <path to PhysXCore.dll> [millions of cases]
// For random boxes and convex shapes, particles inside / outside / on planes, moves parallel to planes, zero and non-zero radius, and both x87 precision
// modes, the original runs on one copy of the particle record and the pre-check (which runs the original when it does not decide) on another; every byte
// of the record must be the same afterwards, and the x87 stack must be balanced.
#define PAR264_CONV_TEST
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "par_264_conv.h"

typedef int (__fastcall *conv_fn)(void* self, void* edx, void* seg, int n, const float* planes);

static unsigned long long g_rng = 0x9E3779B97F4A7C15ull;
static unsigned rnd(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17; return (unsigned)(g_rng >> 32); }
static float frand(float lo, float hi) { return lo + (hi - lo) * (rnd() / 4294967296.0f); }

#define MAXP 40
typedef struct Case { float planes[MAXP * 4]; int n; unsigned char seg[64]; float r; } Case;

static void unit(float* v) { float l = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); if (l < 1e-6f) { v[0] = 1; v[1] = v[2] = 0; return; } v[0] /= l; v[1] /= l; v[2] /= l; }

static void make_case(Case* c)
{
    unsigned kind = rnd() % 8;
    float cx = frand(-50, 50), cy = frand(-50, 50), cz = frand(-50, 50), size = frand(0.05f, 5.0f);
    if (kind < 3) {                                     // a box, as 1E5ED0 builds it: +-x, +-y, +-z
        static const float ax[6][3] = { {1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0}, {0,0,1}, {0,0,-1} };
        float h[3] = { size * frand(0.2f, 1), size * frand(0.2f, 1), size * frand(0.2f, 1) }, ctr[3] = { cx, cy, cz };
        c->n = 6;
        for (int i = 0; i < 6; ++i) { float* p = c->planes + 4 * i; p[0] = ax[i][0]; p[1] = ax[i][1]; p[2] = ax[i][2]; int a = i / 2; p[3] = (i & 1 ? -ctr[a] : ctr[a]) + h[a]; }
    } else {                                            // a random convex: planes tangent to a sphere-ish blob around the centre
        c->n = 4 + rnd() % (MAXP - 4);
        for (int i = 0; i < c->n; ++i) {
            float* p = c->planes + 4 * i; p[0] = frand(-1, 1); p[1] = frand(-1, 1); p[2] = frand(-1, 1); unit(p);
            if (rnd() % 16 == 0) { p[0] = (float)(rnd() % 3) - 1; p[1] = (float)(rnd() % 3) - 1; p[2] = 0; unit(p); }   // exact axis-ish normals
            p[3] = p[0] * cx + p[1] * cy + p[2] * cz + size * frand(0.5f, 1.0f);
        }
    }
    // start and end around the shape: inside, near, far, on a plane, not moving, moving along a plane
    float* p0 = (float*)(c->seg + 8); float* p1 = (float*)(c->seg + 0x14);
    float spread = size * (rnd() % 4 == 0 ? 6.0f : 2.0f);
    p0[0] = cx + frand(-spread, spread); p0[1] = cy + frand(-spread, spread); p0[2] = cz + frand(-spread, spread);
    float step = rnd() % 3 == 0 ? frand(0, 0.05f) * size : frand(0, 1.5f) * size;
    float dir[3] = { frand(-1, 1), frand(-1, 1), frand(-1, 1) }; unit(dir);
    unsigned m = rnd() % 16;
    if (m == 0) { p1[0] = p0[0]; p1[1] = p0[1]; p1[2] = p0[2]; }                                   // not moving
    else {
        if (m == 1) { const float* pl = c->planes + 4 * (rnd() % c->n); float dn = dir[0] * pl[0] + dir[1] * pl[1] + dir[2] * pl[2];
                      dir[0] -= dn * pl[0]; dir[1] -= dn * pl[1]; dir[2] -= dn * pl[2]; }                // along a plane
        if (m == 2 && c->n == 6) { dir[0] = 0; dir[1] = 0; dir[2] = 1; }                               // along a box face
        p1[0] = p0[0] + step * dir[0]; p1[1] = p0[1] + step * dir[1]; p1[2] = p0[2] + step * dir[2];
    }
    if (m == 3) { const float* pl = c->planes + 4 * (rnd() % c->n);                                    // start on a plane (as close as float allows)
                  float dn = p0[0] * pl[0] + p0[1] * pl[1] + p0[2] * pl[2] - pl[3]; p0[0] -= dn * pl[0]; p0[1] -= dn * pl[1]; p0[2] -= dn * pl[2]; }
    c->r = rnd() % 5 == 0 ? 0.0f : size * frand(0, 0.3f);
    *(float*)c->seg = frand(-1, 1); *(unsigned short*)(c->seg + 4) = rnd() % 8 == 0 ? 2 : (unsigned short)(rnd() & 0xFFFD); *(unsigned short*)(c->seg + 6) = (unsigned short)rnd();
    for (int i = 0x20; i < 64; i += 4) *(unsigned*)(c->seg + i) = rnd();                               // the outputs: garbage, so a write shows
}

static unsigned fpu_top(void) { unsigned short sw; __asm { fnstsw sw } return (sw >> 11) & 7; }

int main(int argc, char** argv)
{
    if (argc < 2) { printf("usage: %s <2.6.4 PhysXCore.dll> [millions]\n", argv[0]); return 2; }
    HMODULE core = LoadLibraryA(argv[1]);
    if (!core) { printf("cannot load %s (%lu)\n", argv[1], GetLastError()); return 2; }
    unsigned char* base = (unsigned char*)core;
    static const unsigned char sig[] = { 0x83, 0xEC, 0x5C, 0xD9, 0x05 };
    if (memcmp(base + 0x1E5F90, sig, sizeof(sig))) { printf("not the 2.6.4 core this was written for\n"); return 2; }
    g_conv = base + 0x1E5F90;
    if (base[0x1E625D] != 0xDC || base[0x1E625E] != 0x15 || *(unsigned*)(base + 0x1E625F) != (unsigned)(uintptr_t)(base + 0x27F680)) { printf("unexpected code at 1E625D\n"); return 2; }
    const double* k2 = (const double*)(base + 0x27F680);             // 1E625D: fcom qword ptr [K2]
    g_conv_k2 = *k2; g_conv_skip_on = 1;
    printf("core at %p, K2 = %.9g (read via the instruction's operand %p)\n", base, g_conv_k2, (void*)k2);
    double millions = argc > 2 ? atof(argv[2]) : 2.0;
    unsigned long long total = (unsigned long long)(millions * 1e6), bad = 0, wrote = 0;
    static const unsigned short cws[2] = { 0x027F, 0x007F };
    float self[16]; memset(self, 0, sizeof(self));
    for (int w = 0; w < 2; ++w) {
        unsigned short cw = cws[w], old; __asm { fnstcw old } __asm { fldcw cw }
        unsigned skipped0 = g_conv_skipped; unsigned long long b0 = bad, w0 = wrote;
        for (unsigned long long i = 0; i < total; ++i) {
            Case c; make_case(&c); self[0x28 / 4] = c.r;
            unsigned char a[64], b[64]; memcpy(a, c.seg, 64); memcpy(b, c.seg, 64);
            unsigned t0 = fpu_top();
            ((conv_fn)g_conv)(self, NULL, a, c.n, c.planes);
            ((conv_fn)(void*)conv_skip)(self, NULL, b, c.n, c.planes);
            if (fpu_top() != t0) { printf("x87 stack unbalanced at case %llu\n", i); return 1; }
            if (memcmp(a, c.seg, 64)) ++wrote;
            if (memcmp(a, b, 64)) {
                if (++bad <= 10) {
                    int k = 0; while (a[k] == b[k]) ++k;
                    printf("MISMATCH cw %04X case %llu: n %d r %g, first byte 0x%X, p0 %g %g %g p1 %g %g %g\n", cw, i, c.n, c.r, k,
                           ((float*)(c.seg + 8))[0], ((float*)(c.seg + 8))[1], ((float*)(c.seg + 8))[2], ((float*)(c.seg + 0x14))[0], ((float*)(c.seg + 0x14))[1], ((float*)(c.seg + 0x14))[2]);
                }
            }
        }
        __asm { fldcw old }
        printf("cw %04X: %llu cases, original wrote %llu, pre-check decided %u (%.1f%%), mismatches %llu\n", cw, total, wrote - w0,
               g_conv_skipped - skipped0, 100.0 * (g_conv_skipped - skipped0) / total, bad - b0);
    }
    // speed: the same cases once more, timed
    {
        LARGE_INTEGER f, t0, t1, t2; QueryPerformanceFrequency(&f); unsigned n = 200000; Case* cs = (Case*)malloc(sizeof(Case) * n);
        for (unsigned i = 0; i < n; ++i) make_case(&cs[i]);
        QueryPerformanceCounter(&t0);
        for (unsigned i = 0; i < n; ++i) { self[0x28 / 4] = cs[i].r; unsigned char a[64]; memcpy(a, cs[i].seg, 64); ((conv_fn)g_conv)(self, NULL, a, cs[i].n, cs[i].planes); }
        QueryPerformanceCounter(&t1);
        for (unsigned i = 0; i < n; ++i) { self[0x28 / 4] = cs[i].r; unsigned char a[64]; memcpy(a, cs[i].seg, 64); ((conv_fn)(void*)conv_skip)(self, NULL, a, cs[i].n, cs[i].planes); }
        QueryPerformanceCounter(&t2);
        printf("speed on these cases: original %.1f ns, with pre-check %.1f ns per call\n", (t1.QuadPart - t0.QuadPart) * 1e9 / f.QuadPart / n, (t2.QuadPart - t1.QuadPart) * 1e9 / f.QuadPart / n);
    }
    printf(bad ? "FAILED\n" : "PASSED\n");
    return bad ? 1 : 0;
}
