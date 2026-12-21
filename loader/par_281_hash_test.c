// par_281_hash_test.c - compares par_281_hash.c with the grid-cell hash of a 2.8.1.57 or 2.8.1.58 PhysXCore.dll (the core's own code), bit for bit, and
// times both.  Not part of the loader.  Build (Linux, as build.sh): clang-cl ... par_281_hash_test.c ; run: par_281_hash_test.exe <PhysXCore.dll> [millions of keys]
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include "par_281_hash.c"
static ParCtl g_c; ParCtl* g_ctl = &g_c;
void logf_(const char* f, ...) { va_list a; va_start(a, f); vprintf(f, a); va_end(a); puts(""); }
static unsigned g_seed = 12345;
static unsigned rnd(void) { g_seed ^= g_seed << 13; g_seed ^= g_seed >> 17; g_seed ^= g_seed << 5; return g_seed; }
static double ms(void) { LARGE_INTEGER t, f; QueryPerformanceCounter(&t); QueryPerformanceFrequency(&f); return t.QuadPart * 1e3 / f.QuadPart; }

int main(int argc, char** argv)
{
    if (argc < 2) { puts("usage: par_281_hash_test <PhysXCore.dll> [millions of keys]"); return 2; }
    unsigned n = (argc > 2 ? (unsigned)atoi(argv[2]) : 20) * 1000000u;
    HMODULE m = LoadLibraryExA(argv[1], NULL, DONT_RESOLVE_DLL_REFERENCES);     // the hash needs no imports and no DllMain
    if (!m) { printf("cannot load %s (%lu)\n", argv[1], GetLastError()); return 2; }
    unsigned char* base = (unsigned char*)m;
    if (!par_281_hash_check(base)) { puts("code check FAILED: not the 2.8.1.57/58 hash"); return 1; }
    puts("code check passed (both functions, polynomial, both call sites)");
    build_table();
    hash_fn orig = (hash_fn)(base + RVA_HASH);
    unsigned bad = 0, i;
    // 1: what the core hashes - three 16-bit cell coordinates, x | y << 16 and z, small and negative ones included; 2: any 32-bit words
    for (i = 0; i < n; ++i) {
        unsigned a, b;
        if (i & 1) { a = rnd(); b = rnd(); }
        else { int s = 1 + (int)(rnd() % 12); short x = (short)((int)(rnd() % 4096) - 2048 >> (s % 4)), y = (short)((int)(rnd() % 4096) - 2048), z = (short)((int)(rnd() % 4096) - 2048);
               a = (unsigned short)x | (unsigned)(unsigned short)y << 16; b = (unsigned short)z; if (i % 7 == 0) b |= rnd() & 0xFFFF0000u; }
        if (i < 256 * 256) { a = i; b = i * 2654435761u; }                      // every low 16-bit pattern once
        unsigned r0 = orig(a, b) & 0xFFFF, r1 = par_281_cell_hash_table(a, b);
        if (r0 != r1 && ++bad <= 10) printf("MISMATCH a=%08X b=%08X core %04X table %04X\n", a, b, r0, r1);
    }
    printf("%u keys compared, %u mismatches\n", n, bad);
    // timing: the same keys through both
    volatile unsigned sink = 0; unsigned k = 4000000; double t0 = ms();
    for (i = 0; i < k; ++i) sink += orig(i * 2654435761u, i);
    double t1 = ms();
    for (i = 0; i < k; ++i) sink += par_281_cell_hash_table(i * 2654435761u, i);
    double t2 = ms();
    printf("per key: core %.1f ns, table %.1f ns (%.1fx)\n", (t1 - t0) * 1e6 / k, (t2 - t1) * 1e6 / k, (t1 - t0) / (t2 - t1));
    return bad ? 1 : 0;
}
