// par_264_conv.h - exact early exit for the 2.6.4 core's particle-vs-convex test (included by par_264.c and by the offline test tools/par_264_conv_test.c).
//
// 1E5F90(this, seg, n, planes; ret 0Ch): a particle's move from p0 (seg+8) to p1 (seg+14h) against a convex given by n planes {nx, ny, nz, d}; r = this+28h.
// Per plane it computes, each rounded to float: d0 = n.p0 - d, d1 = n.p1 - d, den = n.(p1 - p0), and for den != 0 the crossing t = (d - n.p0) / den.
// It writes into seg in three cases, and only then (read from the code, 1E61C6..1E6465):
//   start inside (no plane with d0 > 0 or unordered: flag 8 of its mask clear)                     -> contact at 1E61D5
//   start outside, and the clip hits: X = max t of entering planes (den < 0) >= K2 (a double at core+27F680), X < 1, T = min t of exiting planes >= X, and no
//   parallel plane (den == 0) with d1 > 0                                                           -> contact at 1E6297
//   otherwise, unless seg+4 has flag 2: an end within 2r of every plane (mask bit 4 clear)         -> contact 10h at 1E6369
//                                       an end within r of every plane (mask bit 1 clear)          -> contact 8 at 1E63E7
// One plane with  d0 > 0  and  d1 > r  and  d1 > 2r  rules out all three if, besides, it alone makes the clip miss:
//   den == 0 and d1 > 0                         (the parallel flag)
//   den < 0  and t >= 1                         (X >= t: X is the maximum)
//   den > 0  and t < K2                         (T <= t < K2: either X < K2, or T < K2 <= X)
// Every value is computed with the original's instructions in the original's order (the products are commutative, and the sums are formed in the same
// order), so with the same x87 control word each comparison has the original's outcome. Then the call returns without the original; it writes nothing either,
// and its return value is not read (1E5ED0 and 1E6470 pass it on, 1E42C0 ignores it).
#pragma once

static void* g_conv;                    // the original 1E5F90
static double g_conv_k2;                // its lower bound for the entry time (core+27F680)
static volatile LONG g_conv_skip_on;
#ifdef PAR264_CONV_TEST
static unsigned g_conv_skipped;
#define CONV_COUNT  inc g_conv_skipped
#else
#define CONV_COUNT
#endif

static __declspec(naked) void conv_skip(void)
{
    __asm {
        cmp  g_conv_skip_on, 0
        je   original
        mov  eax, [esp + 8]             ; n
        test eax, eax
        je   original
        push esi
        sub  esp, 40                    ; [0] scratch, [4..12] p1 - p0, [16] planes left, [24] 2r (double), [32] d1, [36] n.p0
        mov  [esp + 16], eax
        mov  edx, [esp + 48]            ; seg
        mov  esi, [esp + 56]            ; planes
        fld  dword ptr [edx + 14h]
        fsub dword ptr [edx + 8]
        fstp dword ptr [esp + 4]
        fld  dword ptr [edx + 18h]
        fsub dword ptr [edx + 0Ch]
        fstp dword ptr [esp + 8]
        fld  dword ptr [edx + 1Ch]
        fsub dword ptr [edx + 10h]
        fstp dword ptr [esp + 12]
        fld  dword ptr [ecx + 28h]
        fadd st(0), st
        fstp qword ptr [esp + 24]
    next:
        ; d0 (1E602C..1E6050)
        fld  dword ptr [edx + 0Ch]
        fmul dword ptr [esi + 4]
        fld  dword ptr [edx + 8]
        fmul dword ptr [esi]
        faddp st(1), st
        fld  dword ptr [edx + 10h]
        fmul dword ptr [esi + 8]
        faddp st(1), st
        fstp dword ptr [esp + 36]
        fld  dword ptr [esp + 36]
        fsub dword ptr [esi + 0Ch]
        fstp dword ptr [esp]
        fld  dword ptr [esp]
        ftst
        fnstsw ax
        fstp st(0)
        test ah, 41h
        jnp  cont                       ; d0 < 0 or d0 == 0: not outside this plane
        ; d1 (1E6008..1E6028)
        fld  dword ptr [esi + 4]
        fmul dword ptr [edx + 18h]
        fld  dword ptr [edx + 14h]
        fmul dword ptr [esi]
        faddp st(1), st
        fld  dword ptr [edx + 1Ch]
        fmul dword ptr [esi + 8]
        faddp st(1), st
        fstp dword ptr [esp]
        fld  dword ptr [esp]
        fsub dword ptr [esi + 0Ch]
        fstp dword ptr [esp + 32]
        fld  dword ptr [esp + 32]
        fld  dword ptr [ecx + 28h]      ; r < d1 (1E608D): mask bit 1
        fcomp st(1)
        fnstsw ax
        test ah, 1
        jz   pop1
        fcom qword ptr [esp + 24]       ; d1 > 2r (1E60C3): mask bit 4
        fnstsw ax
        test ah, 41h
        jnp  pop1
        fstp st(0)
        ; den (1E6104..1E611A)
        fld  dword ptr [esi]
        fmul dword ptr [esp + 4]
        fld  dword ptr [esi + 4]
        fmul dword ptr [esp + 8]
        faddp st(1), st
        fld  dword ptr [esi + 8]
        fmul dword ptr [esp + 12]
        faddp st(1), st
        fstp dword ptr [esp]
        fld  dword ptr [esp]
        ftst                            ; 1E6124
        fnstsw ax
        test ah, 44h
        jp   crossing
        fstp st(0)                      ; parallel: the original flags a miss if d1 > 0 (1E6131)
        fld  dword ptr [esp + 32]
        ftst
        fnstsw ax
        fstp st(0)
        test ah, 41h
        jnz  cont
        jmp  skip
    crossing:                           ; t (1E6141..1E616B)
        fld  dword ptr [esi + 0Ch]
        fsub dword ptr [esp + 36]
        fdiv st, st(1)
        fstp dword ptr [esp]
        ftst                            ; den's sign (1E6167)
        fnstsw ax
        fstp st(0)
        fld  dword ptr [esp]
        test ah, 5
        jp   leaving
        fld1                            ; entering: miss if 1 <= t (1E626E)
        fcomp st(1)
        fnstsw ax
        fstp st(0)
        test ah, 4
        jnz  cont
        test ah, 41h
        jz   cont
        jmp  skip
    leaving:                            ; leaving: miss if t < K2 (1E625D)
        fcom qword ptr [g_conv_k2]
        fnstsw ax
        fstp st(0)
        test ah, 4
        jnz  cont
        test ah, 1
        jz   cont
        jmp  skip
    pop1:
        fstp st(0)
    cont:
        add  esi, 10h
        dec  dword ptr [esp + 16]
        jne  next
        add  esp, 40                    ; no plane decides: the original runs
        pop  esi
        jmp  original
    skip:
        CONV_COUNT
        add  esp, 40
        pop  esi
        xor  eax, eax
        ret  0Ch
    original:
        jmp  dword ptr [g_conv]
    }
}
