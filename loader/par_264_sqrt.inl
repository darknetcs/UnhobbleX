// par_264_sqrt.inl - CellFactor (PhysX 2.6.4 core, 2,946,336 bytes, CRC32 9F741E0C): the core's square root, with exactly the original results.
// Included by par_264_cloth.inl, inside its namespace. "fastsqrt" in par_264_fluid.txt turns it on (live, read every 2 s).
//
// Why: the core calls its C runtime's square root (@260570, 717 call sites: cloth solver, contacts, planes, rigid bodies) for every length.
// That function works out the root with one fsqrt, but then looks at the precision-lost flag when the x87 control word is not 27Fh. The core
// itself switches to 64-bit mode (37Fh) for the whole physics step (@7DAD0, called @B53FB and @143AD2; the old mode is put back @B544E), and
// Direct3D 9 leaves the game's thread in 24-bit mode (7Fh). The flag stays set once any result was rounded, so nearly every call goes on through
// the runtime's error reporting (@269E07 -> 276C87 -> 26E31F -> 26E73E: several control word changes, a raised flag that is set already) and
// comes back with the same number. At least 11% of the samples in the core were in there (31 Dec).
//
// What the original does for a normal positive number, control word 7Fh, 27Fh or 37Fh: @269E65 sets the control word to (cw & 300h) | 7Fh, which
// is the same value; fsqrt; the error path, for "inexact", keeps errno, restores the control word, and passes the result through a double
// (@269E10, @269E33). That last step changes nothing in the 24- and 53-bit modes, but in 64-bit mode it rounds the root to 53 bits. Without the
// flag the root was exact, has at most 32 bits, and fits a double anyway: so in 64-bit mode the result is always fsqrt rounded to a double.
// So here: the same store (for the same flags), the same tests, fsqrt, and in 64-bit mode the same rounding. Everything else - zero, tiny,
// negative, infinite, NaN, any other control word - runs the original function. Before the hook goes in, both are compared on a few thousand
// numbers in this process, in all three modes.
enum : unsigned { RVA_SQRT_CONT=0x260576 };
static const unsigned char kSqrtSig[8]={0x83,0xEC,0x0C,0xDD,0x14,0x24,0xE8,0x5D};   // sub esp,0Ch / fst qword [esp] / call 269ED8
volatile LONG g_sqrt_req; bool g_sqrt_hooked; void* g_sqrt_cont;

// The number is in st(0), as is the result. Keeps ecx and edx.
__declspec(naked) void sqrt_entry() {
    __asm {
        sub esp, 0Ch
        fst qword ptr [esp]
        cmp g_sqrt_req, 0
        je core
        mov eax, [esp+4]
        sub eax, 00100000h              // below: zero or denormal (wraps round); from 7FE00000h: infinite, NaN or negative
        cmp eax, 7FE00000h
        jae core
        fnstcw word ptr [esp]
        movzx eax, word ptr [esp]
        cmp eax, 37Fh
        je root64
        cmp eax, 7Fh
        je root
        cmp eax, 27Fh
        jne other
    root:
        add esp, 0Ch
        fsqrt
        ret
    root64:
        fsqrt
        fstp qword ptr [esp]
        fld qword ptr [esp]
        add esp, 0Ch
        ret
    other:
        fst qword ptr [esp]             // the number again, where the control word was
    core:
        jmp g_sqrt_cont                 // the original, after its first two instructions
    }
}
// Calls a square root function of this kind: the result as the x87 holds it, and the exception flags it leaves.
__declspec(noinline) void sqrt_call(void* f,const double* x,unsigned char res[10],unsigned short* sw) {
    __asm {
        mov ecx, x
        mov eax, f
        fnclex
        fld qword ptr [ecx]
        call eax
        fnstsw ax
        mov ecx, sw
        mov [ecx], ax
        mov ecx, res
        fstp tbyte ptr [ecx]
    }
}
// The original function against the new one, in each of the three modes in turn; returns how many differ.
unsigned sqrt_compare(unsigned n) {
    static const unsigned short modes[3]={0x37F,0x7F,0x27F}; unsigned short old; __asm { fnstcw old }
    unsigned bad=0,seed=2640001u; const LONG req=g_sqrt_req; g_sqrt_req=1;
    for (unsigned i=0;i<n;++i) {
        unsigned short cw=modes[i%3]; __asm { fldcw cw }
        seed^=seed<<13; seed^=seed>>17; seed^=seed<<5;
        float v; const unsigned bits=(i&1)?seed&0x7FFFFFFFu:((seed>>9)|((unsigned)(100+(seed&63))<<23)); memcpy(&v,&bits,4);
        if (!(v<=3.4e38f)) v=1.f;
        double d=v; unsigned char a[10],b[10]; unsigned short sa,sb;
        sqrt_call((void*)(g_base+RVA_SQRT),&d,a,&sa); sqrt_call((void*)&sqrt_entry,&d,b,&sb);
        if (memcmp(a,b,10) || ((sa^sb)&0x387F)) ++bad;
    }
    __asm { fnclex }
    __asm { fldcw old }
    g_sqrt_req=req; return bad;
}
// From install_at (game thread, the core's physics thread and our helpers idle).
void sqrt_install() {
    unsigned char* p=(unsigned char*)(g_base+RVA_SQRT); g_sqrt_cont=(void*)(g_base+RVA_SQRT_CONT);
    if (memcmp(p,kSqrtSig,8)) { logf_("par/264 sqrt: not the expected code - off"); return; }
    const unsigned bad=sqrt_compare(6000); if (bad) { logf_("par/264 sqrt: %u of 6000 numbers differ from the core's function - off",bad); return; }
    DWORD old; if (!VirtualProtect(p,8,PAGE_EXECUTE_READWRITE,&old)) { logf_("par/264 sqrt: cannot write the core's code - off"); return; }
    LONG64 cur,nv; memcpy(&cur,p,8); unsigned char nb[8]; memcpy(nb,p,8); nb[0]=0xE9; const int rel=(int)((intptr_t)&sqrt_entry-(intptr_t)(p+5)); memcpy(nb+1,&rel,4); memcpy(&nv,nb,8);
    g_sqrt_hooked=InterlockedCompareExchange64((volatile LONG64*)p,nv,cur)==cur;
    VirtualProtect(p,8,old,&old); FlushInstructionCache(GetCurrentProcess(),p,8);
    unsigned short cw; __asm { fnstcw cw }
    logf_(g_sqrt_hooked?"par/264 sqrt: the core's square root hooked (core+%X), 6000 numbers the same as the original's; x87 control word here %04X (the original runs unless \"fastsqrt\" is set)"
                       :"par/264 sqrt: could not hook the square root (core+%X, control word %04X) - off",RVA_SQRT,cw);
}
