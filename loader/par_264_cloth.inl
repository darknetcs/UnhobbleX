// par_264_cloth.inl - CellFactor (PhysX 2.6.4 core, 2,946,336 bytes, CRC32 9F741E0C): the cloths' shape-contact phase on all threads, with
// exactly the original results. Included by par_264_fluid.cpp; "cloth" in par_264_fluid.txt installs the hook (the original loop still runs),
// "clothfast" turns the threaded phase on (live, read every 2 s); "clothfast N" checks every Nth step against serial (default 64, 0 = never).
// The cloths' self-collision ("clothself") is in par_264_clothself.inl, their solver ("clothsolve") in par_264_clothsolve.inl, included below.
//
// Why: CellFactor's 15 cloths were made for the AGEIA card; on the CPU they cost more than half of the core's physics thread (sampling,
// 30 Dec: the contact phase alone 40% of all core time). That thread is what limits the game.
//
// What the core does (reverse engineered, RVAs of this core):
//   ClothManager::step(dt) @118330 (thiscall, ret 4; the cloths in a vector at this+1Ch..+20h; one caller, Scene @0B542C) runs, for the
//   cloths in vector order (asleep = vt+CCh, flags = vt+F0h, iterations = vt+74h; all three only read the cloth):
//     1  unless flags&2:                     prepare     @107B90(c)
//        pool reset @1182B0(this+30h)
//     2  unless asleep or flags&2:           pre-step    @110A20(c, dt);   unless flags&2: @8F60(c, this+30h) (shared pool);  maxIt = max iterations
//     3  unless asleep or flags&2:           contacts    @10AF70(c, this+30h)      <- 40% of the core's time; the pool argument is not used
//        (the loop @1183EC..11842A: ebp = this, edi = number of cloths, esp = the frame, 10AF70 called with the pool pushed)
//     4  for it < maxIt: for each cloth: unless asleep, it >= iterations or flags&2:  solve @107DF0(c, dt)
//     5  unless asleep or flags&2:           finish      @110DD0(c, dt)
//   10AF70(c): skip if [c+2C0h]; unless [c+84h]&4: @107330(c, &zero vector), the particle loop; then [c+1DCh] = [c+1D8h]. 107330 goes
//   through the particle records [c+190h]..[c+194h] (80h bytes each) one by one; each particle against each listed shape (c+15Ch, count
//   c+170h) goes to @116F00(shape, the particle's stack copy), which never sees the cloth, and the record is written back.
//
// The patch: only the phase-3 loop. A jump at 1183EC leads to p3_entry, which writes nothing on the thread's stack: it keeps the registers
// in globals and moves to a private stack for its own code. Without "clothfast" it runs the original loop instructions themselves.
//
// The threaded phase ("clothfast"):
//   - slices: a slice = a shallow copy of a cloth (364h bytes, as allocated @118980) whose record range is narrowed; 107330 on it does
//     exactly the work of those particles. Slices are sized from the measured cost, about 3 per thread; they run on all threads, then
//     [c+1DCh] = [c+1D8h] as 10AF70 does. Slicing alone (slices one after another): 0 of 4,422 steps differed (31 Dec).
//   - the race (found 31 Dec): the triangle-mesh test @1155A0 calls the shape's query @EE310, which takes an object from the scene's
//     mesh-query pool, runs OPCODE, RELEASES the object and hands back a pointer to the touched-triangle list inside it (@E8F75) - read
//     afterwards. With several threads another thread takes that object and overwrites the list. Each thread now holds one pool object for
//     the whole job (run_tasks), so its queries always get their own object back. (Before: up to 38% of threaded steps differed; with one
//     lock around the triangle-mesh tests 0 of 2,299, but slow in crowded scenes; with held objects 0 of 2,019 checked in play.)
//   - every Nth step is run serially first (kept) and then threaded, and the two compared byte for byte (records, c+1DCh, shape caches);
//     a difference turns the threaded phase off for the session. A fault on a helper puts the step back, runs it serially, and stops
//     threading for the session.
//   - not covered by the check: the stack below the loop's frame after a threaded step holds what the helpers' slices did not leave there
//     (the physics thread's own slices run on the private stack). The contact calls do not read stack they did not write (probe, 30 Dec:
//     848 calls); the later phases were not probed.
//   Measured (31 Dec, AMD 5800X3D, 8 cores): the contact phase about 8 ms -> about 2 ms per step; the physics thread kept its full step rate.
//
// Shared state phase 3 writes (every store reachable from 10AF70 was listed, re264/flow.py):
//   - the cloth's own particle records, c+1DCh, the caller's stack, the calling thread's mesh-query object (see above);
//   - the shapes' world-pose caches (s+8 / s+3Ch stamps): first writer in phase 3 always @116F00, data then stamp - identical bytes;
//   - a plane's bounds cache (stamp before data) -> the guard runs such a step serially; height fields (not analysed) likewise;
//   - a triangle mesh's edge helper ([mesh+54h]; 0 = not built, 1 = failed): built on first need by @0EAE64 -> @93430(mesh+4), which
//     publishes the pointer before building. Read nowhere else (@0EAE3D only; freed by the mesh's destructor), computed by @92230 from the
//     mesh's fixed data into its own new arrays - so the threaded path builds it first, by the same core code on the physics thread.
// The diagnostics that found all this (check, probe, repeat, watch, lock tests) are kept outside the repository.
namespace cloth {

enum : unsigned {
    CORE_BYTES=2946336u, CORE_CRC=0x9F741E0Cu,
    RVA_STEP=0x118330, RVA_P3=0x1183EC, RVA_P3_LOOP=0x1183F2, RVA_P3_AFTER=0x11842A, RVA_CONTACTS=0x10AF70, RVA_MESH_HELPER=0x93430,
    RVA_CLOTH_CONTACT=0x107330, RVA_POOL_GET=0x98C50, RVA_POOL_RELEASE=0x98CF0,
    VT_CLOTH=0x28700C, VT_PLANE=0x282884, VT_HEIGHTFIELD=0x281A6C, VT_TRIMESH=0x2869A4,
    SLOT_ITER=0x74/4, SLOT_ASLEEP=0xCC/4, SLOT_FLAGS=0xF0/4,
    CLOTH_BYTES=0x364, C_NOCONTACT_FLAGS=0x84, C_SHAPES=0x15C, C_NSHAPES=0x170, C_REC_BEGIN=0x190, C_REC_END=0x194, C_1D8=0x1D8, C_1DC=0x1DC, C_SKIP=0x2C0,
    S_CACHE=0x8, S_CACHE_END=0x70, S_BODY=0x108, S_SCENE=0x10C, B_STAMP=0x118, S_FLAGS=0x134, S_PLANE_STAMP=0xC0, S_MESH=0x148, M_HELPER=0x54, SC_QPOOL=0x13C,
    MAX_CLOTHS=64, MAX_HELPERS=15, PRIV_STACK=1u<<20, RES_BYTES=32768, DEFAULT_CHECK_EVERY=64 };
static const unsigned char kStepSig[8]={0x83,0xEC,0x08,0x53,0x55,0x56,0x57,0x8B};   // sub esp,8 / push ebx,ebp,esi,edi / mov ebp,ecx
static const unsigned char kP3Sig[9]={0x33,0xDB,0x85,0xFF,0x76,0x38,0x8B,0x4D,0x1C};  // xor ebx,ebx / test edi,edi / jbe +38h / mov ecx,[ebp+1Ch]

typedef void (__fastcall* F0)(void*,void*);
typedef void (__fastcall* Fp)(void*,void*,void*);
typedef unsigned char (__fastcall* Gb)(void*,void*);
typedef unsigned (__fastcall* Gu)(void*,void*);
typedef void* (__fastcall* FPoolGet)(void*,void*);           // @98C50 (thiscall, the pool)
typedef void (__fastcall* FPoolRel)(void*,void*,void*);      // @98CF0 (thiscall, the pool; the object)

bool g_on; volatile LONG g_installed; uintptr_t g_base;
volatile LONG g_fast_req, g_check_every=DEFAULT_CHECK_EVERY; // live switches (par_264_fluid.txt, every 2 s)
bool g_par_dead;                                             // a helper faulted: no threading for the rest of the run
bool g_fast_dead;                                            // a checked step differed: no threading for the rest of the run
F0 f_mesh_helper; Fp f_contacts; Fp f_cloth_contact; FPoolGet f_pool_get; FPoolRel f_pool_rel;
Fp g_call_target;                                            // what call_at calls (10AF70)
double g_qpc_us;

inline unsigned char* P(void* o,unsigned off) { return (unsigned char*)o+off; }
inline unsigned U(void* o,unsigned off) { return *(unsigned*)P(o,off); }
inline void* vfn(void* o,unsigned slot) { return (*(void***)o)[slot]; }
inline unsigned char asleep(void* c) { return ((Gb)vfn(c,SLOT_ASLEEP))(c,nullptr); }
inline unsigned flags(void* c) { return ((Gu)vfn(c,SLOT_FLAGS))(c,nullptr); }
inline double now_us() { LARGE_INTEGER t; QueryPerformanceCounter(&t); return (double)t.QuadPart*g_qpc_us; }

// ---- the jump target and the call on the original stack ----------------------------------------------------------------------------------
// Only one thread at a time uses the private stack (g_busy); another one (a second scene stepping at the same time) gets the original loop.
// The thread's exception-handler chain (fs:[0]) and stack limits (fs:[4] base, fs:[8] limit) move with the stack: exception dispatch only
// accepts handler records inside the current limits, and the core must see its own chain and limits while it runs on its own stack.
volatile LONG g_busy; unsigned char* g_priv_top; unsigned char* g_priv_base; unsigned char* g_priv_limit;
void* g_orig_esp; void* g_orig_ebp; void* g_orig_edi; void* g_ret_esp;
void* g_orig_seh; void* g_orig_sbase; void* g_orig_slimit; void* g_priv_seh;
void* g_p3_loop; void* g_p3_after;
int __cdecl p3_c(void* orig_esp,void* self,unsigned n);
__declspec(naked) void p3_entry() {
    __asm {
        mov eax, 1
        xchg eax, g_busy
        test eax, eax
        jnz original
        mov g_orig_esp, esp
        mov g_orig_ebp, ebp
        mov g_orig_edi, edi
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
        push edi
        push ebp
        push g_orig_esp
        call p3_c
        mov ecx, g_orig_seh
        mov fs:[0], ecx
        mov ecx, g_orig_slimit
        mov fs:[8], ecx
        mov ecx, g_orig_sbase
        mov fs:[4], ecx
        mov esp, g_orig_esp
        mov ebp, g_orig_ebp
        mov edi, g_orig_edi
        mov g_busy, 0
        test eax, eax
        jz original
        jmp g_p3_after
    original:                                                // the displaced instructions, then the original loop
        xor ebx, ebx
        test edi, edi
        jbe done
        jmp g_p3_loop
    done:
        jmp g_p3_after
    }
}
// 10AF70(c, pool) with esp exactly as in the original loop (the pool pushed below the loop's frame). Called on the private stack.
__declspec(naked) void __cdecl call_at(void* orig_esp,void* c,void* pool) {
    __asm {
        mov eax, [esp+4]
        mov ecx, [esp+8]
        mov edx, [esp+12]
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
        mov esp, eax
        push edx
        call g_call_target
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

// ---- statistics (logged every 5 s) -------------------------------------------------------------------------------------------------------
struct Stats { unsigned steps,orig,fast,built,ser_off,ser_small,ser_guard_plane,ser_guard_mesh,ser_guard_hf,ser_guard_class,ser_few,ser_dead,ser_pools,
               checks,check_bad,check_bad_shape,slices; double work_us,wall_us; };
Stats g_st; DWORD g_st_t0; unsigned g_logs, g_bad_logged; unsigned long long g_checks_run, g_bad_run;
struct Cost { void* c; float us; };
Cost g_cost[MAX_CLOTHS]; unsigned g_ncost;
float* cost_of(void* c) {
    for (unsigned i=0;i<g_ncost;++i) if (g_cost[i].c==c) return &g_cost[i].us;
    if (g_ncost<MAX_CLOTHS) { g_cost[g_ncost].c=c; g_cost[g_ncost].us=1000.f; return &g_cost[g_ncost++].us; }
    g_ncost=0; return cost_of(c);
}

// ---- helper threads ----------------------------------------------------------------------------------------------------------------------
enum { MAX_SLICES=256, MIN_SLICE_PARTS=24, MAX_POOLS=4 };
struct Job {
    void* task[MAX_SLICES]; unsigned n; Fp fn;               // fn(task) for each
    unsigned short cw; unsigned csr; unsigned npin; void* pin[MAX_POOLS];   // the mesh-query pools each thread holds an object of
    volatile LONG next, done, open, active, fault;
};
Job g_job; HANDLE g_sem; int g_helpers; HANDLE g_thr[MAX_HELPERS];
void __fastcall run_slice(void* copy,void*,void*);
void run_tasks_body(Job* j) {
    for (;;) {
        const LONG i=InterlockedIncrement(&j->next)-1; if (i>=(LONG)j->n) break;
        __try { j->fn(j->task[i],nullptr,nullptr); }
        __except (EXCEPTION_EXECUTE_HANDLER) { InterlockedCompareExchange(&j->fault,(LONG)GetExceptionCode(),0); }
        InterlockedIncrement(&j->done);
    }
}
// Each thread takes one object of every pool first and keeps it to the end (see the header: the triangle-mesh query's result list).
void run_tasks(Job* j) {
    void* held[MAX_POOLS]={}; const unsigned np=j->npin;
    for (unsigned k=0;k<np;++k) __try { held[k]=f_pool_get(j->pin[k],nullptr); } __except (EXCEPTION_EXECUTE_HANDLER) { InterlockedCompareExchange(&j->fault,(LONG)GetExceptionCode(),0); }
    run_tasks_body(j);
    for (unsigned k=0;k<np;++k) if (held[k]) __try { f_pool_rel(j->pin[k],nullptr,held[k]); } __except (EXCEPTION_EXECUTE_HANDLER) { InterlockedCompareExchange(&j->fault,(LONG)GetExceptionCode(),0); }
}
DWORD WINAPI helper_main(LPVOID) {
    for (;;) {
        WaitForSingleObject(g_sem,INFINITE);
        Job* j=&g_job; InterlockedIncrement(&j->active);
        if (j->open) { unsigned short cw=j->cw; unsigned csr=j->csr; __asm { fldcw cw } _mm_setcsr(csr); run_tasks(j); }
        InterlockedDecrement(&j->active);
    }
}
bool ensure_helpers() {
    if (g_helpers) return true;
    int want=g_ctl->threads>0?g_ctl->threads-1:0;
    if (want<=0) { SYSTEM_INFO si; GetSystemInfo(&si); want=(int)si.dwNumberOfProcessors-1; }
    if (want>MAX_HELPERS) want=MAX_HELPERS; if (want<1) return false;
    g_sem=CreateSemaphoreA(nullptr,0,0x7FFF,nullptr); if (!g_sem) return false;
    int n=0; for (;n<want;++n) { g_thr[n]=CreateThread(nullptr,256*1024,helper_main,nullptr,0,nullptr); if (!g_thr[n]) break; }
    g_helpers=n; logf_("par/264 cloth: %d helper threads",n);
    return n>0;
}

// n tasks on all threads, this one too; returns a helper's exception code, or 0. The caller has filled task, npin and pin, with no helper active.
LONG run_job(Job* j,unsigned n,Fp fn) {
    j->fn=fn; j->n=n; j->next=0; j->done=0; j->fault=0;
    { unsigned short cw; __asm { fnstcw cw } j->cw=cw; j->csr=_mm_getcsr(); }
    MemoryBarrier(); j->open=1;
    ReleaseSemaphore(g_sem,(LONG)(n-1<(unsigned)g_helpers?n-1:(unsigned)g_helpers),nullptr);
    run_tasks(j);
    while (j->done<(LONG)n) YieldProcessor();
    j->open=0; MemoryBarrier(); while (j->active) YieldProcessor();
    return j->fault;
}

// ---- the guard ---------------------------------------------------------------------------------------------------------------------------
enum Why { OK=0, W_PLANE, W_MESH, W_HF };
Why guard(void* const* tasks,unsigned n) {
    for (unsigned t=0;t<n;++t) {
        void* c=tasks[t]; if (U(c,C_SKIP)) continue;
        void** list=*(void***)P(c,C_SHAPES); const unsigned ns=U(c,C_NSHAPES);
        for (unsigned i=0;i<ns;++i) {
            void* s=*(void**)P(list[i],8); const uintptr_t vt=(uintptr_t)*(void**)s-g_base;
            if (vt==VT_PLANE) {
                void* body=*(void**)P(s,S_BODY);
                if ((*(unsigned short*)P(s,S_FLAGS)&8) || (body && U(s,S_PLANE_STAMP)!=U(body,B_STAMP))) return W_PLANE;
            } else if (vt==VT_TRIMESH) {
                void* m=*(void**)P(s,S_MESH);
                if (m && U(m,M_HELPER)==0) {
                    __try { f_mesh_helper(P(m,4),nullptr); if (U(m,M_HELPER)==0) *(unsigned*)P(m,M_HELPER)=1; }   // as @0EAE64..0EAEA2
                    __except (EXCEPTION_EXECUTE_HANDLER) { return W_MESH; }
                    ++g_st.built; static unsigned logged; if (++logged<=20) logf_("par/264 cloth: built the edge helper of triangle mesh %p ahead of the contact phase (%s)",m,U(m,M_HELPER)==1?"the build failed, as it would in the core":"ok");
                }
                if (m && U(m,M_HELPER)==0) return W_MESH;
            } else if (vt==VT_HEIGHTFIELD) return W_HF;
        }
    }
    return OK;
}

// ---- what phase 3 writes, saved and compared (checked steps) ---------------------------------------------------------------------------------------------
struct Snap { std::vector<unsigned char> b; };
template<class F> void each_region(void* const* tasks,unsigned n,bool shapes,F f) {
    for (unsigned t=0;t<n;++t) {
        void* c=tasks[t];
        unsigned char* r0=*(unsigned char**)P(c,C_REC_BEGIN); unsigned char* r1=*(unsigned char**)P(c,C_REC_END);
        if (r0 && r1>r0) f(r0,(size_t)(r1-r0),false);
        f(P(c,C_1DC),4,false);
        if (shapes) { void** list=*(void***)P(c,C_SHAPES); const unsigned ns=U(c,C_NSHAPES);
                      for (unsigned i=0;i<ns;++i) { void* s=*(void**)P(list[i],8); f(P(s,S_CACHE),S_CACHE_END-S_CACHE,true); } }
    }
}
void save(Snap& s,void* const* tasks,unsigned n,bool shapes=true) { s.b.clear(); each_region(tasks,n,shapes,[&](unsigned char* p,size_t k,bool){ s.b.insert(s.b.end(),p,p+k); }); }
void restore(const Snap& s,void* const* tasks,unsigned n,bool shapes=true) { size_t o=0; each_region(tasks,n,shapes,[&](unsigned char* p,size_t k,bool){ memcpy(p,&s.b[o],k); o+=k; }); }
void compare(const Snap& s,void* const* tasks,unsigned n) {
    size_t o=0; bool bad=false,bad_shape=false; unsigned cl=~0u,rec=0,off=0;
    for (unsigned t=0;t<n;++t) {
        void* one[1]={tasks[t]};
        each_region(one,1,true,[&](unsigned char* p,size_t k,bool shape){
            if (memcmp(p,&s.b[o],k)) {
                if (shape) bad_shape=true;
                else { if (!bad) { for (size_t i=0;i<k;++i) if (p[i]!=s.b[o+i]) { cl=t; rec=k>4?(unsigned)(i/0x80):0xFFFF; off=k>4?(unsigned)(i%0x80):0x1DC; break; } } bad=true; }
            }
            o+=k; });
    }
    ++g_st.checks; if (bad) ++g_st.check_bad; if (bad_shape) ++g_st.check_bad_shape;
    ++g_checks_run; if (bad) ++g_bad_run;
    if (bad && ++g_bad_logged<=30) logf_("par/264 cloth: CHECK: threaded contacts differ from serial: cloth %u of %u (%p), record %u, byte +%02X - serial result kept",cl,n,cl<n?tasks[cl]:nullptr,rec,off);
}

// ---- the stack window below the original loop's call position ----------------------------------------------------------------------------
// [orig_esp - 4 - len, orig_esp - 4): what the contact call and its callees may use (as far as it is committed, at most RES_BYTES).
unsigned char* res_lo(void* orig_esp,size_t* len) {
    unsigned char* top=(unsigned char*)orig_esp-4; unsigned char* lo=top-RES_BYTES;
    unsigned char* p=top-1;
    while (p>=lo) {
        MEMORY_BASIC_INFORMATION mi;
        if (!VirtualQuery(p,&mi,sizeof(mi)) || mi.State!=MEM_COMMIT || (mi.Protect&PAGE_GUARD)) { lo=p+1; break; }
        unsigned char* b=(unsigned char*)mi.BaseAddress; if (b<=lo) break; p=b-1;
    }
    lo=(unsigned char*)(((uintptr_t)lo+3)&~(uintptr_t)3); *len=(size_t)(top-lo); return lo;
}

// ---- slices ------------------------------------------------------------------------------------------------------------------------------
struct alignas(16) SliceObj { unsigned char b[CLOTH_BYTES]; };
SliceObj g_slice[MAX_SLICES]; unsigned g_slice_owner[MAX_SLICES]; float g_slice_us[MAX_SLICES];
void __fastcall run_slice(void* copy,void*,void*) {
    const double a=now_us(); float v[3]={0.f,0.f,0.f}; f_cloth_contact(copy,nullptr,v);
    g_slice_us[((SliceObj*)copy)-g_slice]=(float)(now_us()-a);
}
unsigned make_slices(void* const* tasks,unsigned n,void** out) {
    double total=0; for (unsigned i=0;i<n;++i) total+=*cost_of(tasks[i]);
    const unsigned threads=(unsigned)g_helpers+1; const double target=total/(threads*3.0)+1.0;
    unsigned ns=0;
    for (unsigned t=0;t<n;++t) {
        void* c=tasks[t]; if (U(c,C_SKIP) || (*P(c,C_NOCONTACT_FLAGS)&4)) continue;
        unsigned char* r0=*(unsigned char**)P(c,C_REC_BEGIN); unsigned char* r1=*(unsigned char**)P(c,C_REC_END);
        const unsigned parts=(r0&&r1>r0)?(unsigned)((r1-r0)/0x80):0; if (!parts) continue;
        unsigned k=(unsigned)(*cost_of(c)/target)+1; if (k>parts/MIN_SLICE_PARTS) k=parts/MIN_SLICE_PARTS; if (k<1) k=1; if (k>32) k=32;
        for (unsigned q=0;q<k && ns<MAX_SLICES;++q) {
            const unsigned a=(unsigned)((unsigned long long)parts*q/k), b=(unsigned)((unsigned long long)parts*(q+1)/k);
            g_slice_owner[ns]=t; memcpy(g_slice[ns].b,c,CLOTH_BYTES); unsigned char* lo=r0+0x80*a; unsigned char* hi=r0+0x80*b;
            memcpy(g_slice[ns].b+C_REC_BEGIN,&lo,4); memcpy(g_slice[ns].b+C_REC_END,&hi,4); out[ns]=g_slice[ns].b; ++ns;
        }
    }
    return ns;
}
// The scenes' mesh-query pools ([[shape+10Ch]+13Ch]) of the cloths' triangle-mesh shapes; more than MAX_POOLS -> MAX_POOLS+1.
unsigned query_pools(void* const* tasks,unsigned n,void** out) {
    unsigned k=0;
    for (unsigned t=0;t<n;++t) { void* c=tasks[t]; if (U(c,C_SKIP)) continue; void** list=*(void***)P(c,C_SHAPES);
        for (unsigned i=0;i<U(c,C_NSHAPES);++i) { void* s=*(void**)P(list[i],8); if ((uintptr_t)*(void**)s-g_base!=VT_TRIMESH) continue;
            void* sc=*(void**)P(s,S_SCENE); void* qp=sc?*(void**)P(sc,SC_QPOOL):nullptr; if (!qp) continue;
            bool have=false; for (unsigned q=0;q<k;++q) if (out[q]==qp) have=true;
            if (!have) { if (k==MAX_POOLS) return MAX_POOLS+1; out[k++]=qp; } } }
    return k;
}
// The whole phase 3 in slices on all threads (the physics thread too). Returns a helper's exception code, or 0. p3_c checked the pools.
LONG run_split(void* const* tasks,unsigned n) {
    Job* j=&g_job; while (j->active) YieldProcessor();
    const unsigned np=query_pools(tasks,n,j->pin);
    const unsigned ns=make_slices(tasks,n,j->task); LONG f=0;
    g_st.slices+=ns;
    if (ns) { j->npin=np; f=run_job(j,ns,run_slice); }
    for (unsigned t=0;t<n;++t) { void* c=tasks[t]; if (!U(c,C_SKIP)) *(unsigned*)P(c,C_1DC)=U(c,C_1D8); }
    if (!f && ns) { float cost[MAX_CLOTHS]={}; for (unsigned i=0;i<ns;++i) cost[g_slice_owner[i]]+=g_slice_us[i];   // the cloths' costs, for the next slicing
                    for (unsigned t=0;t<n;++t) if (cost[t]>0.f) *cost_of(tasks[t])=cost[t]; }
    return f;
}

#include "par_264_clothself.inl"
#include "par_264_clothsolve.inl"
#include "par_264_sqrt.inl"
// ---- phase 3 (on the private stack) ------------------------------------------------------------------------------------------------------
void log_stats() {
    const DWORD now=GetTickCount(); if (!g_st_t0) { g_st_t0=now; return; }
    if (now-g_st_t0<5000) return;
    const double s=(now-g_st_t0)/1000.0; Stats& t=g_st;
    if (t.steps && g_logs<3000) {
        ++g_logs;
        logf_("par/264 cloth: %.0f s: %u steps, %u original loop, %u threaded (%.1f slices each), serial: %u off, %u little work, %u few cloths, %u after a fault or difference, %u too many scenes, "
              "guard plane %u / mesh %u / heightfield %u / class %u; contacts %.1f ms/s of work in %.1f ms/s; %u mesh helpers built",
              s,t.steps,t.orig,t.fast,t.fast?(double)t.slices/t.fast:0.0,t.ser_off,t.ser_small,t.ser_few,t.ser_dead,t.ser_pools,
              t.ser_guard_plane,t.ser_guard_mesh,t.ser_guard_hf,t.ser_guard_class,t.work_us/1000.0/s,t.wall_us/1000.0/s,t.built);
        if (t.checks || g_checks_run) logf_("par/264 cloth: CHECK: %u threaded steps compared byte for byte with serial, %u differ in the cloths, %u in shape caches (whole run: %llu compared, %llu differ)%s",
                            t.checks,t.check_bad,t.check_bad_shape,g_checks_run,g_bad_run,g_fast_dead?" - threading OFF for this session":"");
    }
    self_log(s); solve_log(s); memset(&t,0,sizeof(t)); g_st_t0=now;
}
// Returns 0: run the original loop (nothing done here); 1: phase 3 done, with the original results.
unsigned g_step_k;
int __cdecl p3_c(void* orig_esp,void* self,unsigned n) {
    ++g_st.steps;
    if (!g_fast_req || n>MAX_CLOTHS) { ++g_st.orig; log_stats(); return 0; }
    void** v=*(void***)P(self,0x1C); void* pool=P(self,0x30);
    void* tasks[MAX_CLOTHS]; unsigned m=0;
    for (unsigned i=0;i<n;++i) { void* c=v[i]; if (!asleep(c) && !(flags(c)&2)) tasks[m++]=c; }   // the original loop's decisions, same order
    const double t0=now_us();
    auto serial=[&](unsigned* counter){ for (unsigned i=0;i<m;++i) { const double a=now_us(); call_at(orig_esp,tasks[i],pool); *cost_of(tasks[i])=(float)(now_us()-a); } if (counter) ++*counter; };
    double work=0; for (unsigned i=0;i<m;++i) work+=*cost_of(tasks[i]);
    bool cls=true; for (unsigned i=0;i<m;++i) if ((uintptr_t)*(void**)tasks[i]-g_base!=VT_CLOTH) cls=false;
    Why w=OK;
    if (g_par_dead || g_fast_dead) serial(&g_st.ser_dead);
    else if (!g_ctl->enabled || !ensure_helpers()) serial(&g_st.ser_off);
    else if (m<2) serial(&g_st.ser_few);
    else if (work<150.0) serial(&g_st.ser_small);
    else if (!cls) serial(&g_st.ser_guard_class);
    else if ((w=guard(tasks,m))==W_PLANE) serial(&g_st.ser_guard_plane);
    else if (w==W_MESH) serial(&g_st.ser_guard_mesh);
    else if (w==W_HF) serial(&g_st.ser_guard_hf);
    else if ([&]{ void* pp[MAX_POOLS]; return query_pools(tasks,m,pp)>MAX_POOLS; }()) serial(&g_st.ser_pools);   // more scenes than run_tasks holds objects for
    else {
        const unsigned every=(unsigned)g_check_every;
        if (every && ++g_step_k%every==0) {
            // checked step: serial on the original stack first (the real result), state put back, threaded, compared; serial state and stack kept
            static Snap before,serial_res; static std::vector<unsigned char> win_after; size_t len; unsigned char* lo=res_lo(orig_esp,&len);
            save(before,tasks,m); serial(nullptr); save(serial_res,tasks,m); win_after.assign(lo,lo+len);
            restore(before,tasks,m);
            const LONG f=run_split(tasks,m);
            if (f) { g_par_dead=true; logf_("par/264 cloth: exception %08lX on a helper thread (serial result kept) - no threading from now on",f); }
            else { const unsigned b0=g_st.check_bad+g_st.check_bad_shape; compare(serial_res,tasks,m);
                   if (g_st.check_bad+g_st.check_bad_shape!=b0) { g_fast_dead=true; logf_("par/264 cloth: a checked step differs from serial - serial kept, threading OFF for this session"); } }
            restore(serial_res,tasks,m); memcpy(lo,win_after.data(),len); ++g_st.fast;
        } else {
            static Snap before; save(before,tasks,m);
            const LONG f=run_split(tasks,m);
            if (f) { g_par_dead=true; restore(before,tasks,m); serial(nullptr);
                     logf_("par/264 cloth: exception %08lX on a helper thread (step put back and run serially) - no threading from now on",f); }
            else ++g_st.fast;
        }
    }
    double w2=0; for (unsigned i=0;i<m;++i) w2+=*cost_of(tasks[i]);
    g_st.work_us+=w2; g_st.wall_us+=now_us()-t0;
    log_stats();
    return 1;
}

// From the fetch hook (game thread, the core's physics thread idle between fetchResults and the next simulate).
void install_at(HMODULE core);
void install(void* scene) {
    if (InterlockedCompareExchange(&g_installed,1,0)) return;
    install_at(module_of(*(void**)scene));
}
void install_at(HMODULE core) {
    if (!core || !par_core_file_matches(core,CORE_BYTES,CORE_CRC)) { logf_("par/264 cloth: not the CellFactor 2.6.4 core (2,946,336 bytes, CRC32 9F741E0C) - off"); return; }
    g_base=(uintptr_t)core;
    unsigned char* p=(unsigned char*)(g_base+RVA_P3);
    if (memcmp((void*)(g_base+RVA_STEP),kStepSig,8) || memcmp(p,kP3Sig,9)) { logf_("par/264 cloth: ClothManager::step is not the expected code - off"); return; }
    f_mesh_helper=(F0)(g_base+RVA_MESH_HELPER); f_contacts=(Fp)(g_base+RVA_CONTACTS); f_cloth_contact=(Fp)(g_base+RVA_CLOTH_CONTACT); g_call_target=f_contacts;
    f_pool_get=(FPoolGet)(g_base+RVA_POOL_GET); f_pool_rel=(FPoolRel)(g_base+RVA_POOL_RELEASE);
    g_p3_loop=(void*)(g_base+RVA_P3_LOOP); g_p3_after=(void*)(g_base+RVA_P3_AFTER);
    LARGE_INTEGER f; QueryPerformanceFrequency(&f); g_qpc_us=1e6/(double)f.QuadPart;
    unsigned char* st=(unsigned char*)VirtualAlloc(nullptr,PRIV_STACK,MEM_COMMIT|MEM_RESERVE,PAGE_READWRITE);
    if (!st) { logf_("par/264 cloth: no memory for the private stack - off"); return; }
    g_priv_top=st+PRIV_STACK-64; g_priv_base=st+PRIV_STACK; g_priv_limit=st;
    DWORD old; if (!VirtualProtect(p,8,PAGE_EXECUTE_READWRITE,&old)) { logf_("par/264 cloth: cannot write the core's code - off"); return; }
    LONG64 cur; memcpy(&cur,p,8); unsigned char nb[8]; memcpy(nb,p,8);
    nb[0]=0xE9; const int rel=(int)((intptr_t)&p3_entry-(intptr_t)(p+5)); memcpy(nb+1,&rel,4);
    LONG64 nv; memcpy(&nv,nb,8);
    const bool done=InterlockedCompareExchange64((volatile LONG64*)p,nv,cur)==cur;
    VirtualProtect(p,8,old,&old); FlushInstructionCache(GetCurrentProcess(),p,8);
    logf_(done?"par/264 cloth: phase-3 loop of ClothManager::step hooked (core+%X; the original loop runs unless \"clothfast\" is set)"
              :"par/264 cloth: could not hook the phase-3 loop (core+%X) - off",RVA_P3);
    self_install();
    solve_install();
    sqrt_install();
}

// "name" or "name N" at the start of a line: true, and N (0 to 1,000,000) if there is one.
bool switch_line(const char* line,const char* name,long* n) {
    const size_t k=strlen(name); if (strncmp(line,name,k)) return false;
    char* e=nullptr; const long v=strtol(line+k,&e,10); if (e!=line+k && v>=0) *n=v>1000000?1000000:v;
    return true;
}
// Every 2 s from the poll: "clothfast [N]" (the threaded contact phase), "clothself [N]" (the self-collision), "clothsolve [N]" (the solver, one
// thread per cloth) and "fastsqrt" switch live; N = check every
// Nth step or pass, 0 = never.
void live_read(const char* dir) {
    static DWORD last; const DWORD now=GetTickCount(); if (last && now-last<2000) return; last=now;
    char p[MAX_PATH*2]; snprintf(p,sizeof(p),"%spar_264_fluid.txt",dir);
    bool fst=false,slf=false,slv=false,sq=false; long every=DEFAULT_CHECK_EVERY,severy=DEFAULT_CHECK_EVERY,vevery=DEFAULT_CHECK_EVERY; FILE* fp=fopen(p,"r");
    if (fp) { char line[64]; while (fgets(line,sizeof(line),fp)) { if (switch_line(line,"clothfast",&every)) fst=true; else if (switch_line(line,"clothself",&severy)) slf=true; else if (switch_line(line,"clothsolve",&vevery)) slv=true; else if (!strncmp(line,"fastsqrt",8)) sq=true; } fclose(fp); }
    if ((LONG)fst!=g_fast_req || (LONG)every!=g_check_every) {
        if (g_installed) { if (fst) logf_(every?"par/264 cloth: threaded contact phase ON, every %ld. step checked against serial":"par/264 cloth: threaded contact phase ON, no checks",every);
                           else logf_("par/264 cloth: original contact loop"); }
        g_check_every=every; g_fast_req=fst;
    }
    if ((LONG)slf!=g_self_req || (LONG)severy!=g_self_every) {
        if (g_installed) { if (slf) logf_(severy?"par/264 cloth self-collision: ON, every %ld. pass checked against the core's loop":"par/264 cloth self-collision: ON, no checks",severy);
                           else logf_("par/264 cloth self-collision: original loop"); }
        g_self_every=severy; g_self_req=slf;
    }
    if ((LONG)slv!=g_solve_req || (LONG)vevery!=g_solve_every) {
        if (g_installed) { if (slv) logf_(vevery?"par/264 cloth solve: one thread per cloth ON, every %ld. step checked against the original order":"par/264 cloth solve: one thread per cloth ON, no checks",vevery);
                           else logf_("par/264 cloth solve: original loop"); }
        g_solve_every=vevery; g_solve_req=slv;
    }
    if ((LONG)sq!=g_sqrt_req) { if (g_installed) logf_(sq?"par/264 sqrt: fast square root ON":"par/264 sqrt: original square root"); g_sqrt_req=sq; }
}

} // namespace cloth
