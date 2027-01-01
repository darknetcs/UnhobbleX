// par_264_fluid.cpp - CellFactor: Revolution (PhysX 2.6.4): installs this game's parts and lets them follow the mode.
//
//   Original PhysX   the core's own code: every patched loop runs its original instructions, the core simulates every fluid
//   UnhobbleX        exact parts only: the cloths' contacts, solver and self-collision and the core's square root (par_264_cloth.inl and
//                    the files it includes), with the threaded fluid collision of par_264.c
//   UnhobbleX+       the same, and UnhobbleX's own fluid for fluids without particle interaction (par_264_ownfluid.inl): NOT the PhysX
//                    solver, it can look different. Only Eastern Weapons has such a fluid; on the other maps it is as UnhobbleX
//
// Once the game has a scene, NxScene::fetchResults (slot 106 of the 2.6.4 core) is wrapped. After each completed fetch, on the game's own
// thread, with the core's physics thread idle, the parts are installed (once) and given the mode; a change holds from the next step on.
// par_enhanced.txt next to the loader starts the game in UnhobbleX+, as for the other games.
//
// For finding problems: par_264_debug.txt next to the loader, one word a line, read at the start:
//   no-contacts, no-solver, no-selfcollision, no-sqrt, no-skip (the fluid's convex pre-check), no-fluid   leave that part to the core
//   check [N]      compare every Nth (64th) cloth step and self-collision pass with the original, byte for byte
//   stats          a few log lines every 5 s;   prof, sample   the two profilers (read-only)
//
// The 2.6.4 method numbers: NxScene getNbFluids 92 / getFluids 93, fetchResults 106; NxFluid getNbEmitters 3 / getEmitters 4,
// getParticlesWriteData 12; NxFluidEmitter as in MarkPremier/Cellfactor-PhysX-Fix slots264.h (MIT): getGlobalPositionVal 6,
// getGlobalOrientationVal 7, getFrameShape 15, getDimensionX 16 / Y 17, getRandomPos 19, getRandomAngle 21,
// getFluidVelocityMagnitude 23, getRate 25, getParticleLifetime 27, and the bit tests getFlag 29, getShape 30, getType 31
// (each takes one bit, returns whether it is set and pops its argument: calling them without one corrupts the stack).
// Slot 5 (getGlobalPoseVal) returns with "ret 0" although it takes the result pointer, so it is not called. Read from the core's RTTI vtables (NpFluidEmitter has 36 entries,
// getters forward to the internal emitter), 28 Dec 2026; the fluid's slots were confirmed by the census (par_census.cpp).
#define NOMINMAX
#define _CRT_SECURE_NO_WARNINGS
#include <windows.h>
#include <tlhelp32.h>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <cstdint>
#include <vector>
#include <algorithm>
#include <xmmintrin.h>
#include "ux_fluid.h"
#include "ux_scene_link.h"
extern "C" {
#include "par_ctl.h"
extern int par264_conv_skip;                                      // par_264.c: the exact convex pre-check
void logf_(const char*, ...);
void* par_sdk(void);
unsigned par_sdk_version(void);
void par_264_fluid_poll(const char* dir);
int par_core_file_matches(HMODULE core,unsigned bytes,unsigned expected_crc);
}

namespace {
enum : unsigned { SDK_NB_SCENES=6, SDK_GET_SCENE=7, SCENE_FETCH=106, SCENE_NB_FLUIDS=92, SCENE_FLUIDS=93,
                  FLUID_NB_EMITTERS=3, FLUID_EMITTERS=4, FLUID_WRITE=12,
                  EM_POS=6, EM_ORIENT=7, EM_FRAME=15, EM_DIM_X=16, EM_DIM_Y=17, EM_RANDOM_POS=19, EM_RANDOM_ANGLE=21, EM_SPEED=23, EM_RATE=25,
                  EM_LIFE=27, EM_FLAG=29, EM_SHAPE=30, EM_TYPE=31, FLUID_REMOVE_ALL=10, FLUID_SET_FLAG=39, FLUID_GET_FLAG=40, FF_ENABLED=8 };
// Every call goes through call_checked: it saves the stack pointer, pushes the arguments, calls the method (this in ecx), puts the
// stack pointer back and checks that the method popped exactly its arguments. A method number or argument count guessed wrong then
// switches the observer off (and names the slot) instead of corrupting the game thread's stack.
struct CallRes { unsigned eax; float f; int popped; };
volatile LONG g_bad_slot=-1;
__declspec(noinline) void raw_call(void* obj,void* fn,unsigned n,const unsigned* args,int want_float,CallRes* r) {
    unsigned r_eax=0, after=0, before=0; float r_f=0.f;
    __asm {
        mov esi, esp
        mov ecx, n
        mov edx, args
    push_loop:
        test ecx, ecx
        jz pushed
        push dword ptr [edx+ecx*4-4]
        dec ecx
        jmp push_loop
    pushed:
        mov before, esp
        mov ecx, obj
        call fn
        mov edi, esp
        mov esp, esi
        mov r_eax, eax
        mov after, edi
    }
    if (want_float) { __asm { fstp r_f } }
    r->eax=r_eax; r->f=r_f; r->popped=(int)(after-before);
}
template<class R> struct Ret { static R from(const CallRes& r) { return (R)(uintptr_t)r.eax; } enum { fl=0 }; };
template<> struct Ret<float> { static float from(const CallRes& r) { return r.f; } enum { fl=1 }; };
template<> struct Ret<void> { static void from(const CallRes&) {} enum { fl=0 }; };
template<class R,class... A> R vcall(void* o,unsigned slot,A... a) {
    const unsigned args[sizeof...(A)+1]={ (unsigned)(uintptr_t)a..., 0u };
    CallRes r; raw_call(o,(*(void***)o)[slot],(unsigned)sizeof...(A),args,Ret<R>::fl,&r);
    if (r.popped!=(int)(4*sizeof...(A))) { if (g_bad_slot<0) g_bad_slot=(LONG)(slot*100+r.popped/4); RaiseException(0xE0264001,0,0,nullptr); }
    return Ret<R>::from(r);
}
struct V3 { float x,y,z; };
struct Mat34 { float m[9]; V3 t; };
struct M33 { float m[9]; };
struct PD264 { unsigned max; unsigned* count; float *pos,*vel,*life,*density; unsigned *id,*flags; unsigned strides[6]; const char* name; };
static_assert(sizeof(PD264)==60,"2.6.4 NxParticleData");

struct EmState {
    Mat34 pose; float dx,dy,rand_angle,speed,rate,life; V3 rand_pos; unsigned flags,shape,type; void* frame;
};
typedef int (__fastcall* FetchFn)(void*,void*,int,int,unsigned*);
FetchFn g_orig_fetch; volatile LONG g_state;                       // 0 waiting for the game's scene, 1 installed, 2 off
bool g_stats;                                                     // "stats": the 5 s log lines

EmState read_em(void* e) {
    EmState s; memset(&s,0,sizeof(s));
    { V3 t; M33 r; vcall<V3*>(e,EM_POS,&t); vcall<M33*>(e,EM_ORIENT,&r); s.pose.t=t; memcpy(s.pose.m,r.m,sizeof(r.m)); }
    vcall<V3*>(e,EM_RANDOM_POS,&s.rand_pos);
    s.dx=vcall<float>(e,EM_DIM_X); s.dy=vcall<float>(e,EM_DIM_Y); s.rand_angle=vcall<float>(e,EM_RANDOM_ANGLE);
    s.speed=vcall<float>(e,EM_SPEED); s.rate=vcall<float>(e,EM_RATE); s.life=vcall<float>(e,EM_LIFE);
    for (unsigned b=0;b<8;++b) {
        if (vcall<int>(e,EM_FLAG,1u<<b)&0xFF) s.flags|=1u<<b;
        if (vcall<int>(e,EM_SHAPE,1u<<b)&0xFF) s.shape|=1u<<b;
        if (vcall<int>(e,EM_TYPE,1u<<b)&0xFF) s.type|=1u<<b;
    }
    s.frame=vcall<void*>(e,EM_FRAME);
    return s;
}
#include "par_264_ownfluid.inl"
// "prof" in par_264_debug.txt: PhysX's own profiler, read-only. Every 5 s, after a completed fetch on the game's thread (the
// documented place), NxScene::readProfileData(true) (slot 108 of the 2.6.4 core: pops its one argument and returns the scene's
// NxProfileData {vtable, zone count, zones}, read from the core's code 30 Dec 2026) and the 15 zones with the most self time go to
// the log, per scene, in ms per second. The zone record is checked before it is trusted: 24 bytes {name, calls, hierarchical us,
// self us, level, percent} as in 2.8 if every name is a readable string inside the core, else 28 bytes; neither: the first bytes
// are logged and the profiler is left alone. Changes nothing in the simulation.
bool g_prof; struct ProfScene { void* scene; DWORD last; unsigned stride; } g_prof_sc[4];
HMODULE module_of(const void* p) { HMODULE m=nullptr; GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS|GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,(LPCSTR)p,&m); return m; }
struct ProfData264 { void* vt; unsigned n; unsigned char* z; };
bool zone_name_ok(HMODULE core,const unsigned char* z) { const char* nm=*(const char* const*)z; return nm && module_of(nm)==core && !IsBadStringPtrA(nm,64) && nm[0]>=32; }
unsigned zone_stride(HMODULE core,const ProfData264* pd) {
    for (unsigned st:{24u,28u}) { bool ok=true; for (unsigned i=0;i<pd->n && ok;++i) ok=zone_name_ok(core,pd->z+(size_t)i*st); if (ok) return st; }
    return 0;
}
void prof_read(void* scene) {
    ProfScene* ps=nullptr; for (ProfScene& x:g_prof_sc) if (x.scene==scene) ps=&x;
    if (!ps) { for (ProfScene& x:g_prof_sc) if (!x.scene) { ps=&x; break; } if (!ps) return; ps->scene=scene; ps->last=GetTickCount(); ps->stride=~0u; vcall<void*>(scene,108,1u); return; }
    const DWORD now=GetTickCount(); if (now-ps->last<5000 || ps->stride==0) return;
    const double secs=(now-ps->last)/1000.0; ps->last=now;
    const ProfData264* pd=vcall<const ProfData264*>(scene,108,1u);
    if (!pd || !pd->z || !pd->n || pd->n>3000) { logf_("par/264 prof: scene %p: no profile data (%p, %u zones)",scene,pd,pd?pd->n:0); return; }
    HMODULE core=module_of(*(void**)scene);
    if (ps->stride==~0u) {
        ps->stride=zone_stride(core,pd);
        if (!ps->stride) { const unsigned* w=(const unsigned*)pd->z; logf_("par/264 prof: scene %p: %u zones of an unknown layout, first words %08X %08X %08X %08X %08X %08X %08X %08X - profiler left alone",scene,pd->n,w[0],w[1],w[2],w[3],w[4],w[5],w[6],w[7]); return; }
        logf_("par/264 prof: scene %p: %u zones, %u-byte records",scene,pd->n,ps->stride);
    }
    struct Z { const char* name; unsigned calls,hier,self; } top[15]; unsigned nt=0; double total=0;
    for (unsigned i=0;i<pd->n;++i) {
        const unsigned char* z=pd->z+(size_t)i*ps->stride; Z c; memcpy(&c,z,sizeof(c)); if (!c.calls || !zone_name_ok(core,z)) continue;
        if (*(const unsigned*)(z+16)==0) total+=c.hier;                // level 0: the roots, for the total
        unsigned k=nt<15?nt++:15; if (k==15) { if (c.self<=top[14].self) continue; k=14; }
        top[k]=c; while (k && top[k].self>top[k-1].self) { Z t=top[k]; top[k]=top[k-1]; top[k-1]=t; --k; }
    }
    logf_("par/264 prof: scene %p, %.1f s: top-level zones %.1f ms/s; most self time:",scene,secs,total/1000.0/secs);
    for (unsigned i=0;i<nt;++i) logf_("par/264 prof:   %-36s calls/s %8.1f  self %8.2f ms/s  hier %8.2f ms/s",top[i].name,top[i].calls/secs,top[i].self/1000.0/secs,top[i].hier/1000.0/secs);
}
void prof_guarded(void* scene) {
    __try { prof_read(scene); }
    __except (EXCEPTION_EXECUTE_HANDLER) { g_prof=false; logf_("par/264 prof: exception %08lX while reading the profiler - profiler off",GetExceptionCode()); }
}
#include "par_264_sample.inl"
#include "par_264_cloth.inl"
char g_loader_dir[MAX_PATH];
struct Debug { bool contacts=true,solver=true,self=true,sqrt=true,fluid=true; LONG every=0; } g_dbg;
void read_debug(const char* dir) {
    char p[MAX_PATH*2]; snprintf(p,sizeof(p),"%spar_264_debug.txt",dir); FILE* fp=fopen(p,"r"); if (!fp) return;
    char line[64],got[256]; size_t n=0; got[0]=0;
    while (fgets(line,sizeof(line),fp)) {
        line[strcspn(line,"\r\n")]=0; long k=64; bool known=true;
        if (!strcmp(line,"no-contacts")) g_dbg.contacts=false; else if (!strcmp(line,"no-solver")) g_dbg.solver=false;
        else if (!strcmp(line,"no-selfcollision")) g_dbg.self=false; else if (!strcmp(line,"no-sqrt")) g_dbg.sqrt=false;
        else if (!strcmp(line,"no-skip")) par264_conv_skip=0; else if (!strcmp(line,"no-fluid")) g_dbg.fluid=false; else if (!strcmp(line,"stats")) g_stats=true;
        else if (!strcmp(line,"prof")) g_prof=true; else if (!strcmp(line,"sample")) samp::g_on=true;
        else if (!strncmp(line,"check",5) && (!line[5] || (sscanf(line+5," %ld",&k)==1 && k>0 && k<=1000000))) g_dbg.every=k;
        else known=false;
        if (line[0] && n+strlen(line)+12<sizeof(got)) n+=snprintf(got+n,sizeof(got)-n,known?" %s":" (unknown: %s)",line);
    }
    fclose(fp); logf_("par/264: par_264_debug.txt:%s",got);
}
// After every completed fetch: the parts that the selected mode and par_264_debug.txt ask for. Off = the core's own loops.
void follow_mode() {
    const int level=par_ctl_mode_level(g_ctl); const bool on=level==1 || level==2;
    cloth::g_check_every=cloth::g_self_every=cloth::g_solve_every=g_dbg.every;
    cloth::g_fast_req=on && g_dbg.contacts; cloth::g_solve_req=on && g_dbg.solver; cloth::g_self_req=on && g_dbg.self; cloth::g_sqrt_req=on && g_dbg.sqrt;
    static int was=-2; if (level==was) return; was=level;
    logf_("par/264: mode now %s",level==2?"UnhobbleX+ (exact cloth; own fluid where the map has one it can take)":level==1?"UnhobbleX (exact)":"original PhysX");
}
int __fastcall hook_fetch(void* scene,void* edx,int status,int block,unsigned* err) {
    const int r=g_orig_fetch(scene,edx,status,block,err);
    if (r&0xFF) {
        if (!cloth::g_installed) cloth::install(scene);
        follow_mode();
        if (own::g_on) own::guarded_frame(scene);
        if (g_prof) prof_guarded(scene);
        if (samp::g_on) samp::start(scene,g_loader_dir);
    }
    return r;
}
bool install(void* sdk) {
    void** svt=*(void***)sdk;
    const unsigned n=((unsigned(__fastcall*)(void*,void*))svt[SDK_NB_SCENES])(sdk,nullptr); if (n==0 || n>64) return false;
    void* scene=((void*(__fastcall*)(void*,void*,unsigned))svt[SDK_GET_SCENE])(sdk,nullptr,0); if (!scene) return false;
    void** vt=*(void***)scene; void* cur=vt[SCENE_FETCH];
    DWORD old; if (!VirtualProtect(&vt[SCENE_FETCH],sizeof(void*),PAGE_READWRITE,&old)) { logf_("par/264: cannot wrap fetchResults - the cloth parts and the own fluid are off"); g_state=2; return true; }
    g_orig_fetch=(FetchFn)cur;
    if (InterlockedCompareExchangePointer(&vt[SCENE_FETCH],(void*)hook_fetch,cur)!=cur) { VirtualProtect(&vt[SCENE_FETCH],sizeof(void*),old,&old); return false; }
    VirtualProtect(&vt[SCENE_FETCH],sizeof(void*),old,&old);
    if (g_dbg.fluid) own::install_scene(vt);
    g_state=1;
    return true;
}
} // namespace

// From the fps thread every 100 ms (par_fps.c): once the game has a scene, its fetch is wrapped.
extern "C" void par_264_fluid_poll(const char* dir) {
    if (g_state || g_ctl->game!=PC_GAME_CELLFACTOR || par_sdk_version()>>8!=0x020604) return;
    void* sdk=par_sdk(); if (!sdk) return;
    if (!g_loader_dir[0]) { strncpy(g_loader_dir,dir,sizeof(g_loader_dir)-1); read_debug(dir); }
    __try { install(sdk); }
    __except (EXCEPTION_EXECUTE_HANDLER) { logf_("par/264: exception %08lX while locating the scene - the cloth parts and the own fluid are off",GetExceptionCode()); g_state=2; }
}
// At the end of the run (par_264_report): what the parts did.
extern "C" void par_264_parts_report(void) {
    if (g_state!=1) return;
    const cloth::Totals& t=cloth::g_tot; const cloth::Stats& a=cloth::g_st; const cloth::SolveStats& b=cloth::g_sst; const cloth::SelfStats& c=cloth::g_ss;
    logf_("par/264: cloth steps %llu: contacts threaded in %llu, solver in %llu; %llu self-collision passes; compared with the original: %llu, %llu, %llu, of them different: %llu, %llu, %llu; own fluid taken over %u times",
          t.steps+a.steps,t.fast+a.fast,t.solved+b.fast,t.self+c.passes,cloth::g_checks_run,cloth::g_solve_checks_run,cloth::g_self_checks_run,
          cloth::g_bad_run,cloth::g_solve_bad_run,cloth::g_self_bad_run,own::g_takeovers);
}
