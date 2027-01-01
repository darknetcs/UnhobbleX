// par_264_fluid.cpp - CellFactor: Revolution (PhysX 2.6.4): step 1a of UnhobbleX's own fluid for this game, a read-only emitter observer.
//
// par_264_fluid.txt next to the loader turns it on. It wraps NxScene::fetchResults (slot 106 of the 2.6.4 core) and, after each
// completed fetch, on the game's own thread, reads every fluid's emitters through their getters and logs each change: position,
// orientation, size, randomness, speed, rate, lifetime, flags, shape, type and frame shape, and once a second the fluid's particle count. Nothing is
// written into the simulation. What it shows (how the silo trap's bursts are made) decides how our fluid's emitter driver works.
// The line "disable-test" in the file adds one experiment that is not read-only: 60 s after the first fluid appears, it is switched
// off with NxFluid::setFlag(NX_FF_ENABLED, false) (slot 39) for 10 s, logging its particle count and the collision stage's calls
// every 100 ms, and then on again. It shows whether a disabled 2.6.4 fluid costs anything and leaves the game's buffer alone.
// The line "off" is a DIAGNOSTIC ONLY, never meant to ship (UnhobbleX does not remove effects): every fluid is switched off as
// soon as it appears and stays off, its particles removed (removeAllParticles, slot 10) and the game's particle count set to 0,
// so a frame-rate run shows the most any fluid speed-up could gain and whether anything visible goes missing.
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
extern volatile long par264_stage_calls;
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
struct EmRec { void* em; EmState last; bool seen; unsigned changes; };
struct FlRec { void* fluid; unsigned last_count; DWORD last_log; bool off; };
EmRec g_em[32]; unsigned g_em_n;
FlRec g_fl[8]; unsigned g_fl_n;
typedef int (__fastcall* FetchFn)(void*,void*,int,int,unsigned*);
FetchFn g_orig_fetch; volatile LONG g_state; unsigned g_lines; DWORD g_started;
const unsigned kMaxLines=4000;
bool g_off_all; bool g_disable_test; int g_test_phase; DWORD g_first_fluid,g_test_t0,g_test_last; void* g_test_fluid;   // 0 waiting, 1 off, 2 done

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
bool moved(const EmState& a,const EmState& b) {
    float d=fabsf(a.pose.t.x-b.pose.t.x)+fabsf(a.pose.t.y-b.pose.t.y)+fabsf(a.pose.t.z-b.pose.t.z);
    for (int i=0;i<9;++i) d+=fabsf(a.pose.m[i]-b.pose.m[i]);
    return d>0.01f;
}
bool differs(const EmState& a,const EmState& b) {
    return moved(a,b) || a.dx!=b.dx || a.dy!=b.dy || a.rand_angle!=b.rand_angle || a.speed!=b.speed || a.rate!=b.rate || a.life!=b.life ||
           a.rand_pos.x!=b.rand_pos.x || a.rand_pos.y!=b.rand_pos.y || a.rand_pos.z!=b.rand_pos.z || a.flags!=b.flags || a.shape!=b.shape ||
           a.type!=b.type || a.frame!=b.frame;
}
void log_em(unsigned i,const EmState& s,const char* why) {
    if (g_lines>=kMaxLines) return; ++g_lines;
    const float* m=s.pose.m;
    logf_("par/264 fluid: emitter %u %s: pos (%.2f %.2f %.2f) axes (%.2f %.2f %.2f | %.2f %.2f %.2f | %.2f %.2f %.2f) size %.3f x %.3f, random pos (%.3f %.3f %.3f) angle %.3f, speed %.3f, rate %.2f, life %.2f, flags 0x%X, shape bits 0x%X, type bits 0x%X, frame shape %p",
          i,why,s.pose.t.x,s.pose.t.y,s.pose.t.z,m[0],m[1],m[2],m[3],m[4],m[5],m[6],m[7],m[8],s.dx,s.dy,s.rand_pos.x,s.rand_pos.y,s.rand_pos.z,s.rand_angle,
          s.speed,s.rate,s.life,s.flags,s.shape,s.type,s.frame);
}
#include "par_264_ownfluid.inl"
void disable_test(void* f);
void observe(void* scene) {
    const unsigned nf=vcall<unsigned>(scene,SCENE_NB_FLUIDS); if (!nf || nf>8) return;
    void** fl=vcall<void**>(scene,SCENE_FLUIDS); if (!fl) return;
    const DWORD now=GetTickCount();
    for (unsigned k=0;k<nf;++k) {
        void* f=fl[k]; if (!f) continue;
        FlRec* r=nullptr; for (unsigned i=0;i<g_fl_n;++i) if (g_fl[i].fluid==f) r=&g_fl[i];
        if (!r && g_fl_n<8) { r=&g_fl[g_fl_n++]; r->fluid=f; r->last_count=~0u; r->last_log=0; r->off=false; if (!g_first_fluid) g_first_fluid=now; if (g_lines<kMaxLines) { ++g_lines; logf_("par/264 fluid: fluid %p seen in scene %p",f,scene); } }
        if (r && g_off_all && !r->off) {
            r->off=true;
            vcall<void>(f,FLUID_SET_FLAG,(unsigned)FF_ENABLED,false); vcall<void>(f,FLUID_REMOVE_ALL);
            PD264 pd; memset(&pd,0,sizeof(pd)); vcall<PD264*>(f,FLUID_WRITE,&pd); if (pd.count) *pd.count=0;
            logf_("par/264 fluid: DIAGNOSTIC: fluid %p switched off for good and cleared (getFlag ENABLED now %d)",f,vcall<int>(f,FLUID_GET_FLAG,(unsigned)FF_ENABLED)&0xFF);
        }
        if (!g_off_all && g_disable_test && g_test_phase<2 && (g_test_phase==0 ? k==0 : f==g_test_fluid)) disable_test(f);
        if (r && now-r->last_log>=1000) {
            PD264 pd; memset(&pd,0,sizeof(pd)); vcall<PD264*>(f,FLUID_WRITE,&pd);
            const unsigned n=pd.count?*pd.count:0;
            if (n!=r->last_count && g_lines<kMaxLines) { ++g_lines; logf_("par/264 fluid: fluid %p has %u particles",f,n); }
            r->last_count=n; r->last_log=now;
        }
        const unsigned ne=vcall<unsigned>(f,FLUID_NB_EMITTERS); if (ne>32) continue;
        void** em=vcall<void**>(f,FLUID_EMITTERS); if (!em) continue;
        for (unsigned j=0;j<ne;++j) {
            void* e=em[j]; if (!e) continue;
            EmRec* x=nullptr; unsigned idx=0; for (unsigned i=0;i<g_em_n;++i) if (g_em[i].em==e) { x=&g_em[i]; idx=i; }
            if (!x) { if (g_em_n>=32) continue; idx=g_em_n; x=&g_em[g_em_n++]; x->em=e; x->seen=false; x->changes=0; }
            const EmState s=read_em(e);
            if (!x->seen) { log_em(idx,s,"new"); x->seen=true; x->last=s; }
            else if (differs(s,x->last)) { ++x->changes; log_em(idx,s,moved(s,x->last)?"moved/changed":"changed"); x->last=s; }
        }
    }
}
void disable_test(void* f) {
    const DWORD now=GetTickCount();
    if (g_test_phase==0) {
        if (now-g_first_fluid<60000) return;
        g_test_fluid=f; vcall<void>(f,FLUID_SET_FLAG,(unsigned)FF_ENABLED,false); g_test_phase=1; g_test_t0=g_test_last=now;
        logf_("par/264 fluid: TEST: fluid %p switched off (getFlag ENABLED now %d)",f,vcall<int>(f,FLUID_GET_FLAG,(unsigned)FF_ENABLED)&0xFF);
        return;
    }
    if (g_test_phase!=1 || f!=g_test_fluid) return;
    if (now-g_test_last>=100) {
        PD264 pd; memset(&pd,0,sizeof(pd)); vcall<PD264*>(f,FLUID_WRITE,&pd);
        logf_("par/264 fluid: TEST: %5lu ms off: %u particles in the game's buffer, collision stage calls so far %ld",now-g_test_t0,pd.count?*pd.count:0,par264_stage_calls);
        g_test_last=now;
    }
    if (now-g_test_t0>=10000) {
        vcall<void>(f,FLUID_SET_FLAG,(unsigned)FF_ENABLED,true); g_test_phase=2;
        logf_("par/264 fluid: TEST: fluid %p switched on again (getFlag ENABLED now %d)",f,vcall<int>(f,FLUID_GET_FLAG,(unsigned)FF_ENABLED)&0xFF);
    }
}
// "prof" in par_264_fluid.txt: PhysX's own profiler, read-only. Every 5 s, after a completed fetch on the game's thread (the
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
void reenable() {
    __try { vcall<void>(g_test_fluid,FLUID_SET_FLAG,(unsigned)FF_ENABLED,true); logf_("par/264 fluid: TEST: fluid %p switched on again after the observer stopped",g_test_fluid); }
    __except (EXCEPTION_EXECUTE_HANDLER) { logf_("par/264 fluid: TEST: could not switch fluid %p on again",g_test_fluid); }
}
void guarded(void* scene) {
    __try { if (g_state==1) observe(scene); }
    __except (EXCEPTION_EXECUTE_HANDLER) {
        g_state=2;
        if (GetExceptionCode()==0xE0264001) logf_("par/264 fluid: method %ld popped %ld arguments, not the number passed - observer off, nothing was harmed",g_bad_slot/100,g_bad_slot%100);
        else logf_("par/264 fluid: exception %08lX while reading the fluids - observer off",GetExceptionCode());

        if (g_test_phase==1 && g_test_fluid) { g_test_phase=2; reenable(); }
    }
}
int __fastcall hook_fetch(void* scene,void* edx,int status,int block,unsigned* err) {
    const int r=g_orig_fetch(scene,edx,status,block,err);
    if (r&0xFF) { if (g_state==1) guarded(scene); if (own::g_on) own::guarded_frame(scene); if (g_prof) prof_guarded(scene); if (samp::g_on) samp::start(scene,g_loader_dir); if (cloth::g_on && !cloth::g_installed) cloth::install(scene); }
    return r;
}
bool install(void* sdk) {
    void** svt=*(void***)sdk;
    const unsigned n=((unsigned(__fastcall*)(void*,void*))svt[SDK_NB_SCENES])(sdk,nullptr); if (n==0 || n>64) return false;
    void* scene=((void*(__fastcall*)(void*,void*,unsigned))svt[SDK_GET_SCENE])(sdk,nullptr,0); if (!scene) return false;
    void** vt=*(void***)scene; void* cur=vt[SCENE_FETCH];
    DWORD old; if (!VirtualProtect(&vt[SCENE_FETCH],sizeof(void*),PAGE_READWRITE,&old)) { logf_("par/264 fluid: cannot wrap fetchResults - off"); g_state=2; return true; }
    g_orig_fetch=(FetchFn)cur;
    if (InterlockedCompareExchangePointer(&vt[SCENE_FETCH],(void*)hook_fetch,cur)!=cur) { VirtualProtect(&vt[SCENE_FETCH],sizeof(void*),old,&old); return false; }
    VirtualProtect(&vt[SCENE_FETCH],sizeof(void*),old,&old);
    if (own::g_on) own::install_scene(vt);
    g_state=1; logf_("par/264 fluid: emitter observer on (read-only), fetchResults wrapped");
    return true;
}
} // namespace

// From the fps thread every 100 ms (par_fps.c), as the census: once the game has a scene, the fetch is wrapped.
extern "C" void par_264_fluid_poll(const char* dir) {
    static int asked=-1;
    if (own::g_on && asked==1) own::live_read(dir);
    if (cloth::g_on && asked==1) cloth::live_read(dir);
    if (g_state) return;
    if (asked<0) {
        char p[MAX_PATH*2]; snprintf(p,sizeof(p),"%spar_264_fluid.txt",dir);
        asked=GetFileAttributesA(p)!=INVALID_FILE_ATTRIBUTES && par_sdk_version()>>8==0x020604;
        if (!asked) { if (par_sdk_version()) g_state=2; else asked=-1; return; }
        if (FILE* fp=fopen(p,"r")) { char line[64]; while (fgets(line,sizeof(line),fp)) { if (!strncmp(line,"disable-test",12)) g_disable_test=true; else if (!strncmp(line,"off",3)) g_off_all=true; else if (!strncmp(line,"own",3)) own::g_on=true; else if (!strncmp(line,"prof",4)) g_prof=true; else if (!strncmp(line,"sample",6)) samp::g_on=true; else if (!strncmp(line,"cloth",5)) cloth::g_on=true; } fclose(fp); }
        if (g_off_all) logf_("par/264 fluid: requested: DIAGNOSTIC, every fluid switched off and cleared for the whole run (not for release)"); else
        logf_(g_disable_test?"par/264 fluid: requested (emitter observer, with the disable test: not read-only)":"par/264 fluid: requested (emitter observer, read-only)");
    }
    if (!g_loader_dir[0]) strncpy(g_loader_dir,dir,sizeof(g_loader_dir)-1);
    void* sdk=par_sdk(); if (!sdk) return;
    __try { install(sdk); }
    __except (EXCEPTION_EXECUTE_HANDLER) { logf_("par/264 fluid: exception %08lX while locating the scene - off",GetExceptionCode()); g_state=2; }
}
