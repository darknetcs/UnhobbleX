// par_264_clothself.inl - CellFactor (PhysX 2.6.4 core, 2,946,336 bytes, CRC32 9F741E0C): the cloths' self-collision, with exactly the
// original results. Included by par_264_cloth.inl, inside its namespace. "clothself" in par_264_fluid.txt turns it on (live, read every
// 2 s); "clothself N" checks every Nth pass against the core's own loop (default 64, 0 = never).
//
// Why: once the contact phase ran on all threads, this was the largest single function on the physics thread (17% of the samples in the
// core, 31 Dec).
//
// What the core does (reverse engineered): the pre-step @110A20 calls @10F9A0(c, dt) for cloths with NX_CLF_SELFCOLLISION ([c+84h]&8).
// Three passes (hash offset 0, 1, 2), each on the physics thread:
//   - every particle's predicted position is hashed into one of 256 buckets (@102C30, cell = 20 x thickness [c+F4h]); counted, prefix sums,
//     then the particles are copied into the bucket's range of an entry array [c+2ACh] (30h bytes: index, velocity +4, position +10h, rest
//     position +1Ch, inverse mass +28h, flags +2Ch). The ranges cannot overlap;
//   - in each bucket every pair i < j, in order (@1104A1..1109A8): skip if either has flag 400h; skip unless the REST positions are further
//     apart than 2 x thickness; skip unless the PREDICTED positions (velocity x dt + position) are closer than that; otherwise change both
//     velocities at once. So a hit changes what later pairs see: the order matters;
//   - the velocities are written back to the particle records (@1109A9).
// Almost all of the time goes into pairs that are skipped, one at a time on the x87.
//
// The patch: a jump at 1104A1 replaces the bucket loop only. Four pairs at a time, SSE works out the two squared distances and rejects the
// pairs that miss a threshold by more than 1 part in 10,000. The core runs the step in 64-bit x87 mode (@7DAD0), but stores the predicted
// positions and all differences as floats, which gives the same values as SSE (a sum, difference or product of two floats, rounded to 53 bits
// or more first, rounds to the same float; only values below 1e-38 can differ). Only the sum of the three squares is rounded differently, by
// less than 1 part in a million, in any x87 precision: the margin is a hundred times wider. Every other pair - also any with a NaN - goes, in the
// original order, to the core's own code: a copy of 110506..110977, run for that one pair on the core's own stack frame, which makes the
// real tests and the real changes. A pair passed on needlessly costs time but changes nothing; so the result is the original's.
// Every Nth pass is worked out first with SSE, put back, and then run by a copy of the core's whole loop (that result is kept); the entry
// arrays are compared byte for byte. A difference turns this off for the session.
enum : unsigned { RVA_SELF=0x1104A1, RVA_SELF_LOOP=0x1104A9, RVA_SELF_AFTER=0x1109A9, RVA_PAIR=0x110506, RVA_PAIR_END=0x110978, RVA_PAIR_SQRT=0x110727,
    C_ENTRIES=0x2AC, C_ENTRIES_END=0x2B0, E_BYTES=0x30, E_VEL=0x4, E_POS=0x10, E_REST=0x1C, E_FLAGS=0x2C,
    RVA_SQRT=0x260570, F_DT=0x28, F_THR2=0x64, F_TABLE=0x190 };                 // the frame of 10F9A0: dt (double), (2 x thickness)^2, 256 x {count, start}
static const unsigned char kSelfSig[12]={0xC7,0x44,0x24,0x14,0,0,0,0,0x8B,0x4C,0x24,0x14};   // mov dword [esp+14h],0 / mov ecx,[esp+14h]
static const unsigned char kSelfAfterSig[6]={0x8B,0x93,0xAC,0x02,0,0};                       // mov edx,[ebx+2ACh]

volatile LONG g_self_req, g_self_every=DEFAULT_CHECK_EVERY; bool g_self_dead, g_self_hooked; unsigned g_self_k; unsigned short g_self_cw;
unsigned char* g_self_pair; unsigned char* g_self_all;       // the copies of the core's code
void* g_self_loop; void* g_self_after;
struct SelfStats { unsigned passes,orig,checks,bad,max_bucket; unsigned long long pairs,cand,hits; double us,chk_us,chk_core_us; };
SelfStats g_ss; unsigned long long g_self_checks_run, g_self_bad_run;

// Where the code copies jump when they are done: back to the private stack, into self_run's caller.
__declspec(naked) void self_back() {
    __asm {
        fstp st(0)
        mov esp, g_ret_esp
        mov ebx, g_priv_base
        mov fs:[4], ebx
        mov ebx, g_priv_limit
        mov fs:[8], ebx
        mov ebx, g_priv_seh
        mov fs:[0], ebx
        pop ebp
        pop edi
        pop esi
        pop ebx
        ret
    }
}
// Runs a code copy on the core's own frame with the registers it expects: ebx = cloth, edi / esi = entry i / j + 8, dt on the x87 stack,
// the frame's pair counter [esp+48h] = 1 (the whole-loop copy sets it itself) and bucket [esp+14h] = 0.
__declspec(naked) void __cdecl self_run(void* code,void* orig_esp,void* cloth,void* ei,void* ej) {
    __asm {
        push ebx
        push esi
        push edi
        push ebp
        mov g_ret_esp, esp
        mov ebx, fs:[0]
        mov g_priv_seh, ebx
        mov ebx, g_orig_seh
        mov fs:[0], ebx
        mov ebx, g_orig_slimit
        mov fs:[8], ebx
        mov ebx, g_orig_sbase
        mov fs:[4], ebx
        mov eax, [esp+20]
        mov ecx, [esp+24]
        mov ebx, [esp+28]
        mov edi, [esp+32]
        mov esi, [esp+36]
        add edi, 8
        add esi, 8
        mov esp, ecx
        fld qword ptr [esp+28h]
        mov dword ptr [esp+14h], 0
        mov dword ptr [esp+48h], 1
        jmp eax
    }
}
int __cdecl self_c(void* orig_esp,void* cloth);
__declspec(naked) void self_entry() {
    __asm {
        cmp g_self_req, 0
        je original
        mov eax, 1
        xchg eax, g_busy
        test eax, eax
        jnz original
        fstp st(0)                                           // dt; it is also at [esp+28h]
        mov g_orig_esp, esp
        mov g_orig_ebp, ebp
        mov eax, fs:[0]
        mov g_orig_seh, eax
        mov eax, fs:[4]
        mov g_orig_sbase, eax
        mov eax, fs:[8]
        mov g_orig_slimit, eax
        mov eax, g_priv_base
        mov fs:[4], eax
        mov eax, g_priv_limit
        mov fs:[8], eax
        mov esp, g_priv_top
        push ebx
        push g_orig_esp
        call self_c
        mov ecx, g_orig_seh
        mov fs:[0], ecx
        mov ecx, g_orig_slimit
        mov fs:[8], ecx
        mov ecx, g_orig_sbase
        mov fs:[4], ecx
        mov esp, g_orig_esp
        mov ebp, g_orig_ebp
        fld qword ptr [esp+28h]
        mov g_busy, 0
        test eax, eax
        jz original
        jmp g_self_after
    original:                                                // the displaced instruction, then the original loop
        mov dword ptr [esp+14h], 0
        jmp g_self_loop
    }
}

// One bucket's particles, by component: predicted position and rest position. Padded so that four can always be read.
struct SelfSoa { std::vector<float> v; unsigned cap; float *px,*py,*pz,*rx,*ry,*rz;
    void need(unsigned n) { n=(n+7)&~3u; if (n>cap) { cap=n*2; v.resize((size_t)cap*6); } float* p=&v[0]; px=p; py=p+cap; pz=p+2*cap; rx=p+3*cap; ry=p+4*cap; rz=p+5*cap; } };
SelfSoa g_soa;
inline float fl(const unsigned char* p) { float f; memcpy(&f,p,4); return f; }
// v x dt, rounded, + position, rounded: as @110512..11055B. Entries with flag 400h are put far away (the pair code tests the flag itself).
inline void self_pred(SelfSoa& s,unsigned k,const unsigned char* e,float dt) {
    if (*(const unsigned short*)(e+E_FLAGS)&0x400) { s.px[k]=s.py[k]=s.pz[k]=1e18f; return; }
    const float a=fl(e+E_VEL)*dt,b=fl(e+E_VEL+4)*dt,c=fl(e+E_VEL+8)*dt;
    s.px[k]=a+fl(e+E_POS); s.py[k]=b+fl(e+E_POS+4); s.pz[k]=c+fl(e+E_POS+8);
}
void self_bucket(void* orig_esp,void* cloth,unsigned char* e0,unsigned n,float dt,float thr) {
    SelfSoa& s=g_soa; s.need(n);
    for (unsigned k=0;k<n;++k) { const unsigned char* e=e0+k*E_BYTES; self_pred(s,k,e,dt); s.rx[k]=fl(e+E_REST); s.ry[k]=fl(e+E_REST+4); s.rz[k]=fl(e+E_REST+8); }
    const __m128 lo=_mm_set1_ps(thr*0.9999f), hi=_mm_set1_ps(thr*1.0001f);
    for (unsigned i=0;i+1<n;++i) {
        unsigned char* ei=e0+i*E_BYTES; if (*(unsigned short*)(ei+E_FLAGS)&0x400) continue;
        const __m128 rx=_mm_set1_ps(s.rx[i]), ry=_mm_set1_ps(s.ry[i]), rz=_mm_set1_ps(s.rz[i]);
        __m128 px=_mm_set1_ps(s.px[i]), py=_mm_set1_ps(s.py[i]), pz=_mm_set1_ps(s.pz[i]);
        for (unsigned j=i+1;j<n;j+=4) {
            unsigned done=0;                                 // the lanes already dealt with
            for (;;) {
                const __m128 ax=_mm_sub_ps(rx,_mm_loadu_ps(s.rx+j)), ay=_mm_sub_ps(ry,_mm_loadu_ps(s.ry+j)), az=_mm_sub_ps(rz,_mm_loadu_ps(s.rz+j));
                const __m128 bx=_mm_sub_ps(_mm_loadu_ps(s.px+j),px), by=_mm_sub_ps(_mm_loadu_ps(s.py+j),py), bz=_mm_sub_ps(_mm_loadu_ps(s.pz+j),pz);
                const __m128 rest2=_mm_add_ps(_mm_add_ps(_mm_mul_ps(ax,ax),_mm_mul_ps(ay,ay)),_mm_mul_ps(az,az));
                const __m128 cur2 =_mm_add_ps(_mm_add_ps(_mm_mul_ps(bx,bx),_mm_mul_ps(by,by)),_mm_mul_ps(bz,bz));
                unsigned m=(unsigned)_mm_movemask_ps(_mm_and_ps(_mm_cmpnle_ps(rest2,lo),_mm_cmpnge_ps(cur2,hi)))&~done;   // NaN: passed on
                if (n-j<4) m&=(1u<<(n-j))-1;
                if (!m) break;
                unsigned long b; _BitScanForward(&b,m); done|=(2u<<b)-1; const unsigned k=j+b; unsigned char* ek=e0+k*E_BYTES;
                unsigned char v[24]; memcpy(v,ei+E_VEL,12); memcpy(v+12,ek+E_VEL,12);
                self_run(g_self_pair,orig_esp,cloth,ei,ek); ++g_ss.cand;
                if (memcmp(v,ei+E_VEL,12) || memcmp(v+12,ek+E_VEL,12)) { ++g_ss.hits; self_pred(s,i,ei,dt); self_pred(s,k,ek,dt);
                    px=_mm_set1_ps(s.px[i]); py=_mm_set1_ps(s.py[i]); pz=_mm_set1_ps(s.pz[i]); }
            }
        }
    }
}
// Returns 0: run the original loop (nothing changed); 1: done.
int __cdecl self_c(void* orig_esp,void* cloth) {
    unsigned char* f=(unsigned char*)orig_esp; unsigned char* e0=*(unsigned char**)P(cloth,C_ENTRIES); unsigned char* e1=*(unsigned char**)P(cloth,C_ENTRIES_END);
    double dtd; memcpy(&dtd,f+F_DT,8); const float dt=(float)dtd, thr=fl(f+F_THR2); const unsigned* tab=(const unsigned*)(f+F_TABLE);
    unsigned short cw; __asm { fnstcw cw }
    const size_t total=e1>e0?(size_t)(e1-e0)/E_BYTES:0; unsigned mx=0; unsigned long long pairs=0; bool ok=true;
    for (unsigned b=0;b<256;++b) { const unsigned n=tab[2*b],st=tab[2*b+1]; if (!n) continue; if (st>total || n>total-st) ok=false; if (n>mx) mx=n; pairs+=(unsigned long long)n*(n-1)/2; }
    // round to nearest, all exceptions masked, one of the three precisions (the core's step: 64 bits); a threshold far from the ends of the float range
    if (!ok || g_self_dead || (cw&0xC3F)!=0x03F || (cw&0x300)==0x100 || (double)dt!=dtd || !(thr>1e-20f && thr<1e20f)) {
        static bool told; if (!told && !g_self_dead) { told=true; logf_("par/264 cloth self-collision: a pass is left to the core's loop: control word %04X, dt %.9g, threshold %.9g, buckets %s",cw,dtd,thr,ok?"fine":"out of range"); }
        ++g_ss.orig; return 0;
    }
    if (!g_self_cw) { g_self_cw=cw; logf_("par/264 cloth self-collision: first pass, x87 control word %04X",cw); }
    const unsigned csr=_mm_getcsr(); _mm_setcsr(0x1F80);
    ++g_ss.passes; g_ss.pairs+=pairs; if (mx>g_ss.max_bucket) g_ss.max_bucket=mx;
    const unsigned every=(unsigned)g_self_every; const bool check=every && ++g_self_k%every==0;
    static std::vector<unsigned char> before,mine; if (check) before.assign(e0,e1);
    const double t0=now_us();
    for (unsigned b=0;b<256;++b) if (tab[2*b]>1) self_bucket(orig_esp,cloth,e0+(size_t)tab[2*b+1]*E_BYTES,tab[2*b],dt,thr);
    const double t1=now_us(); g_ss.us+=t1-t0;
    if (check && total) {
        mine.assign(e0,e1); memcpy(e0,&before[0],before.size());
        _mm_setcsr(csr); const double t2=now_us(); self_run(g_self_all,orig_esp,cloth,e0,e0); g_ss.chk_core_us+=now_us()-t2; g_ss.chk_us+=t1-t0;
        ++g_ss.checks; ++g_self_checks_run;
        if (memcmp(e0,&mine[0],mine.size())) {
            size_t o=0; while (e0[o]==mine[o]) ++o;
            ++g_ss.bad; ++g_self_bad_run; g_self_dead=true;
            logf_("par/264 cloth self-collision: a checked pass differs from the core's loop (entry %u of %u, byte +%02X) - the core's result kept, OFF for this session",(unsigned)(o/E_BYTES),(unsigned)total,(unsigned)(o%E_BYTES));
        }
    }
    _mm_setcsr(csr);
    return 1;
}
void self_log(double s) {
    SelfStats& t=g_ss;
    if (t.passes || (t.orig && g_self_req)) {
        logf_("par/264 cloth self-collision: %u passes, %.1f ms/s; %.0f pairs a pass (largest bucket %u particles), %.1f passed to the core's code, %.1f hits; %u passes left to the core",
              t.passes,t.us/1000.0/s,t.passes?(double)t.pairs/t.passes:0.0,t.max_bucket,t.passes?(double)t.cand/t.passes:0.0,t.passes?(double)t.hits/t.passes:0.0,t.orig);
        if (t.checks || g_self_checks_run) logf_("par/264 cloth self-collision: CHECK: %u passes compared byte for byte with the core's loop, %u differ (whole run: %llu compared, %llu differ); there %.3f ms a pass, the core's loop %.3f ms%s",
              t.checks,t.bad,g_self_checks_run,g_self_bad_run,t.checks?t.chk_us/t.checks/1000.0:0.0,t.checks?t.chk_core_us/t.checks/1000.0:0.0,g_self_dead?" - OFF for this session":"");
    }
    memset(&t,0,sizeof(t));
}
// A copy of the core's code [from, to) that ends with a jump to self_back. Inside, only the call to the square root leaves the range.
unsigned char* self_copy(unsigned char* out,unsigned from,unsigned to) {
    const unsigned len=to-from; memcpy(out,(void*)(g_base+from),len);
    unsigned char* call=out+(RVA_PAIR_SQRT-from); const intptr_t target=(intptr_t)g_base+RVA_SQRT; int rel=(int)(target-(intptr_t)(call+5)); memcpy(call+1,&rel,4);
    out[len]=0xE9; rel=(int)((intptr_t)&self_back-(intptr_t)(out+len+5)); memcpy(out+len+1,&rel,4);
    return out;
}
void self_install() {
    unsigned char* p=(unsigned char*)(g_base+RVA_SELF); const unsigned char* q=(const unsigned char*)(g_base+RVA_PAIR_SQRT); int rel; memcpy(&rel,q+1,4);
    if (memcmp(p,kSelfSig,12) || memcmp((void*)(g_base+RVA_SELF_AFTER),kSelfAfterSig,6) || q[0]!=0xE8 || (uintptr_t)(q+5)+rel!=g_base+RVA_SQRT) { logf_("par/264 cloth self-collision: not the expected code - off"); return; }
    unsigned char* x=(unsigned char*)VirtualAlloc(nullptr,0x2000,MEM_COMMIT|MEM_RESERVE,PAGE_EXECUTE_READWRITE);
    if (!x) { logf_("par/264 cloth self-collision: no memory for the code copies - off"); return; }
    g_self_pair=self_copy(x,RVA_PAIR,RVA_PAIR_END); g_self_all=self_copy(x+0x1000,RVA_SELF_LOOP,RVA_SELF_AFTER); FlushInstructionCache(GetCurrentProcess(),x,0x2000);
    g_self_loop=(void*)(g_base+RVA_SELF_LOOP); g_self_after=(void*)(g_base+RVA_SELF_AFTER);
    DWORD old; if (!VirtualProtect(p,8,PAGE_EXECUTE_READWRITE,&old)) { logf_("par/264 cloth self-collision: cannot write the core's code - off"); return; }
    LONG64 cur; memcpy(&cur,p,8); unsigned char nb[8]; memcpy(nb,p,8); nb[0]=0xE9; rel=(int)((intptr_t)&self_entry-(intptr_t)(p+5)); memcpy(nb+1,&rel,4);
    LONG64 nv; memcpy(&nv,nb,8);
    g_self_hooked=InterlockedCompareExchange64((volatile LONG64*)p,nv,cur)==cur;
    VirtualProtect(p,8,old,&old); FlushInstructionCache(GetCurrentProcess(),p,8);
    logf_(g_self_hooked?"par/264 cloth self-collision: pair loop hooked (core+%X; the original loop runs unless \"clothself\" is set)":"par/264 cloth self-collision: could not hook the pair loop (core+%X) - off",RVA_SELF);
}

