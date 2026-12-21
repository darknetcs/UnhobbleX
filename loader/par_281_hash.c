// par_281_hash.c - exact speed-up of the fluid grid-cell hash in the 2.8.1.57 / 2.8.1.58 PhysX cores (PhysX 9.19.0218 / 9.23.1019).
//
// Before the collision stage the fluid puts every particle into a 1024-slot hash table of grid cells (core+0x248270 and +0x2484xx, through
// core+0x248140 / +0x2481D0). The key of a cell is hashed by core+0x2480B0: a CRC-16 (polynomial 0x1021, start 0, not reflected) of the
// cell's two 32-bit words, high byte first, computed bit by bit by core+0x247F90 - eight shift-and-test steps per byte, 64 per key. In
// Darkest of Days' benchmark that bit loop alone was about a quarter of the PhysX thread's time, outside the threaded collision stage.
// The replacement computes the same CRC with a 256-entry table. It is integer arithmetic only, so every key gets the same 16 bits as
// before and the table fills in the same order; loader/par_281_hash_test.c compares it with the core's own code.
//
// Only the two calls of core+0x2480B0 are redirected; the function itself stays as it is, and "Off" (F5) calls it again.
#include <windows.h>
#include "par_ctl.h"

extern void logf_(const char* fmt, ...);

#define RVA_HASH   0x2480B0       // unsigned short __cdecl hash(unsigned a, unsigned b)
#define RVA_CRC    0x247F90       // void __cdecl crc_byte(unsigned* crc, unsigned char byte)
#define RVA_SITE1  0x248165       // in core+0x248140 (insert)
#define RVA_SITE2  0x2481F5       // in core+0x2481D0 (look up)

typedef unsigned (__cdecl *hash_fn)(unsigned a, unsigned b);
static hash_fn g_orig;
static unsigned short g_table[256];

static void build_table(void)
{
    for (unsigned i = 0; i < 256; ++i) {
        unsigned c = i << 8;
        for (int k = 0; k < 8; ++k) c = (c & 0x8000) ? ((c << 1) ^ 0x1021) & 0xFFFF : (c << 1) & 0xFFFF;
        g_table[i] = (unsigned short)c;
    }
}

#define STEP(c, x) (((c) << 8 & 0xFFFF) ^ g_table[((c) >> 8 ^ (x)) & 0xFF])
unsigned par_281_cell_hash_table(unsigned a, unsigned b)
{
    unsigned c = 0;
    c = STEP(c, a >> 24); c = STEP(c, a >> 16); c = STEP(c, a >> 8); c = STEP(c, a);
    c = STEP(c, b >> 24); c = STEP(c, b >> 16); c = STEP(c, b >> 8); c = STEP(c, b);
    return c;
}

// what the two call sites now reach: cdecl, two arguments, result in ax (the callers use only ax)
static unsigned __cdecl hook_hash(unsigned a, unsigned b)
{
    if (!g_ctl->enabled) return g_orig(a, b);            // "Off": the core's own code
    return par_281_cell_hash_table(a, b);
}

static int site_is(const unsigned char* base, unsigned site, unsigned target)
{
    return base[site] == 0xE8 && site + 5 + *(const int*)(base + site + 1) == target;
}
static void retarget(unsigned char* base, unsigned site, void* to)
{
    DWORD old; unsigned char* p = base + site;
    VirtualProtect(p, 5, PAGE_EXECUTE_READWRITE, &old);
    *(int*)(p + 1) = (int)((unsigned char*)to - (p + 5));
    VirtualProtect(p, 5, old, &old); FlushInstructionCache(GetCurrentProcess(), p, 5);
}

// The caller has checked the core's size and CRC32 (2.8.1.57 or 2.8.1.58: the same code at the same addresses). The code is checked again
// here: the start of both functions, the byte loop's polynomial and the two call sites.
int par_281_hash_check(const unsigned char* base)
{
    static const unsigned char sig_hash[] = { 0x55, 0x8B, 0xEC, 0x51, 0x56, 0x8B, 0x75, 0x08, 0x8B, 0xC6, 0xC1, 0xE8, 0x18, 0x50, 0x8D, 0x4D, 0xFC, 0x51,
                                              0xC7, 0x45, 0xFC, 0x00, 0x00, 0x00, 0x00, 0xE8 };
    static const unsigned char sig_crc[]  = { 0x55, 0x8B, 0xEC, 0x0F, 0xB6, 0x4D, 0x0C, 0x8B, 0x45, 0x08, 0xC1, 0xE1, 0x08, 0x31, 0x08, 0x8B, 0x08,
                                              0xF7, 0xC1, 0x00, 0x80, 0x00, 0x00, 0x74, 0x0D, 0x8D, 0x14, 0x09, 0x81, 0xF2, 0x21, 0x10, 0x00, 0x00 };
    if (memcmp(base + RVA_HASH, sig_hash, sizeof sig_hash) || memcmp(base + RVA_CRC, sig_crc, sizeof sig_crc)) return 0;
    if (!site_is(base, RVA_HASH + 25, RVA_CRC)) return 0;                     // the hash's first call is the byte loop
    { int n = 0; for (unsigned o = RVA_CRC; o < RVA_CRC + 0x11C; ++o) if (base[o] == 0x21 && base[o + 1] == 0x10 && base[o + 2] == 0 && base[o + 3] == 0) ++n;
      if (n != 8) return 0; }                          // all eight steps of the byte loop use 0x1021
    return site_is(base, RVA_SITE1, RVA_HASH) && site_is(base, RVA_SITE2, RVA_HASH);
}

int par_281_hash_install(unsigned char* base)
{
    if (!par_281_hash_check(base)) { logf_("par/281hash: code signature mismatch - grid-cell hash left as it is"); return 0; }
    build_table();
    g_orig = (hash_fn)(base + RVA_HASH);
    retarget(base, RVA_SITE1, (void*)hook_hash);
    retarget(base, RVA_SITE2, (void*)hook_hash);
    logf_("par/281hash: fluid grid-cell hash at core+0x%X replaced by an exact table CRC-16 (both callers, core+0x%X and +0x%X); Off uses the original",
          RVA_HASH, RVA_SITE1, RVA_SITE2);
    return 1;
}
