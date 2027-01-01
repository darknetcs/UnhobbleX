// par_264_sample.inl - CellFactor (PhysX 2.6.4): a sampling profiler for the core's rigid-body step. Diagnostics only, read-only.
//
// Included by par_264_fluid.cpp. "sample" in par_264_debug.txt turns it on once the scene is found. The core's own profiler has
// only four zones in this build (PrSimulate, NfPrSimulate and two totals; 30 Dec 2026), so it cannot say what in the rigid-body
// step takes 300 to 900 ms a second. This thread samples instead:
//   - every 30 s, for 2 s, every thread of the game at 20 Hz: the (at most 4) threads that are inside PhysXCore most often are kept;
//   - then those threads about 250 times a second: each is suspended, its instruction pointer and the first 24 words on its stack
//     that point into the core's code (return addresses, roughly: the callers) are copied into fixed arrays, and it is resumed.
//     While a thread is suspended nothing is allocated, locked or logged.
//   - every 10 s unhobblex_264_samples.txt (next to the loader) is written again: the busiest 16-byte code blocks of the core, as
//     RVAs, where the threads were (self) and anywhere on their stacks (inclusive, once per sample).
// Nothing in the simulation changes; the threads lose a few microseconds per sample.
// In one run (1 Jan) the sampler never came back from its second look at all threads, while the game went on. So the sampling is done by a
// worker that this thread watches: if it stands still for 5 s, the log says at which step and thread, and a new worker leaves that thread out.
// And all threads are only looked at again when none of the kept ones was in the core for 30 s.
namespace samp {
bool g_on; HMODULE g_core; uintptr_t g_base; size_t g_size; volatile LONG g_started; DWORD g_game_tid; char g_dir[MAX_PATH];
enum : unsigned { kGrain=16, kStack=24 };
unsigned* g_self; unsigned* g_incl; unsigned g_buckets; unsigned g_total,g_in_core,g_rounds;
struct Kept { DWORD tid; HANDLE h; unsigned in_core,samples; } g_kept[4]; unsigned g_nkept;

volatile LONG g_gen, g_beat; volatile DWORD g_at_tid; const char* volatile g_at="start"; DWORD g_skip[8]; unsigned g_nskip;   // the worker's number, sign of life, place

bool in_core(uintptr_t a) { return a-g_base<g_size; }
// One sample of one thread. seen: the stack's buckets seen in this sample, to count each once.
bool sample(HANDLE h,DWORD tid,LONG gen,unsigned* seen,unsigned& nseen) {
    g_at_tid=tid; g_at="sampling a thread";
    if (SuspendThread(h)==(DWORD)-1) return false;
    CONTEXT c; memset(&c,0,sizeof(c)); c.ContextFlags=CONTEXT_CONTROL|CONTEXT_INTEGER; bool ok=GetThreadContext(h,&c)!=0;
    uintptr_t stack[kStack]; unsigned ns=0;
    if (ok) {
        const uintptr_t* sp=(const uintptr_t*)(uintptr_t)c.Esp;
        __try { for (unsigned i=0;i<512 && ns<kStack;++i) { const uintptr_t v=sp[i]; if (in_core(v)) stack[ns++]=v; } } __except (EXCEPTION_EXECUTE_HANDLER) {}
    }
    ResumeThread(h);
    if (!ok || g_gen!=gen) return false;
    ++g_total; const uintptr_t ip=c.Eip; nseen=0;
    if (!in_core(ip)) return true;
    ++g_in_core; ++g_self[(ip-g_base)/kGrain];
    auto once=[&](unsigned b) { for (unsigned k=0;k<nseen;++k) if (seen[k]==b) return; seen[nseen++]=b; ++g_incl[b]; };
    once((unsigned)((ip-g_base)/kGrain)); for (unsigned i=0;i<ns;++i) once((unsigned)((stack[i]-g_base)/kGrain));
    return true;
}
void choose_threads(LONG gen) {
    g_at_tid=0; g_at="listing the threads";
    for (unsigned i=0;i<g_nkept;++i) CloseHandle(g_kept[i].h);
    g_nkept=0;
    struct Cand { DWORD tid; HANDLE h; unsigned hits; } cand[96]; unsigned nc=0; const DWORD me=GetCurrentThreadId(),pid=GetCurrentProcessId();
    HANDLE snap=CreateToolhelp32Snapshot(TH32CS_SNAPTHREAD,0); if (snap==INVALID_HANDLE_VALUE) return;
    THREADENTRY32 te; te.dwSize=sizeof(te);
    for (BOOL ok=Thread32First(snap,&te);ok && nc<96;ok=Thread32Next(snap,&te)) {
        if (te.th32OwnerProcessID!=pid || te.th32ThreadID==me) continue;
        bool skip=false; for (unsigned i=0;i<g_nskip;++i) skip|=g_skip[i]==te.th32ThreadID; if (skip) continue;
        HANDLE h=OpenThread(THREAD_SUSPEND_RESUME|THREAD_GET_CONTEXT|THREAD_QUERY_INFORMATION,FALSE,te.th32ThreadID); if (!h) continue;
        cand[nc++]={te.th32ThreadID,h,0};
    }
    CloseHandle(snap);
    for (unsigned r=0;r<40;++r) {                                     // 2 s at 20 Hz
        for (unsigned i=0;i<nc;++i) {
            g_at_tid=cand[i].tid; g_at="looking at a thread"; InterlockedIncrement(&g_beat);
            if (SuspendThread(cand[i].h)==(DWORD)-1) continue;
            CONTEXT c; memset(&c,0,sizeof(c)); c.ContextFlags=CONTEXT_CONTROL; const BOOL ok=GetThreadContext(cand[i].h,&c);
            ResumeThread(cand[i].h); if (ok && in_core(c.Eip)) ++cand[i].hits;
            if (g_gen!=gen) return;                                   // replaced meanwhile (its handles stay open: diagnostics)
        }
        Sleep(50);
    }
    for (unsigned k=0;k<4;++k) {
        unsigned best=~0u; for (unsigned i=0;i<nc;++i) if (cand[i].h && cand[i].hits>=2 && (best==~0u || cand[i].hits>cand[best].hits)) best=i;
        if (best==~0u) break;
        g_kept[g_nkept++]={cand[best].tid,cand[best].h,0,0}; cand[best].h=nullptr;
    }
    for (unsigned i=0;i<nc;++i) if (cand[i].h) CloseHandle(cand[i].h);
    char line[256]; int n=snprintf(line,sizeof(line),"par/264 sample: %u threads looked at, kept:",nc);
    for (unsigned i=0;i<g_nkept;++i) n+=snprintf(line+n,sizeof(line)-n," %lu%s",g_kept[i].tid,g_kept[i].tid==g_game_tid?" (the game's fetch thread)":"");
    if (!g_nkept) snprintf(line+n,sizeof(line)-n," none (no thread is in the core often: nothing to sample yet)");
    logf_("%s",line);
}
void write_report() {
    char p[MAX_PATH*2]; snprintf(p,sizeof(p),"%sunhobblex_264_samples.txt",g_dir);
    FILE* f=fopen(p,"w"); if (!f) return;
    fprintf(f,"UnhobbleX 2.6.4 sampling profiler: core base %p, size %u; %u samples, %u in the core, %u rounds; %u-byte blocks as RVAs\n",(void*)g_base,(unsigned)g_size,g_total,g_in_core,g_rounds,kGrain);
    for (unsigned i=0;i<g_nkept;++i) fprintf(f,"thread %lu%s: %u samples, %u in the core\n",g_kept[i].tid,g_kept[i].tid==g_game_tid?" (game fetch thread)":"",g_kept[i].samples,g_kept[i].in_core);
    for (int pass=0;pass<2;++pass) {
        const unsigned* h=pass?g_incl:g_self; static unsigned top[200]; unsigned nt=0;
        for (unsigned b=0;b<g_buckets;++b) if (h[b]) {
            unsigned k=nt<200?nt++:200; if (k==200) { if (h[b]<=h[top[199]]) continue; k=199; }
            top[k]=b; while (k && h[top[k]]>h[top[k-1]]) { const unsigned t=top[k]; top[k]=top[k-1]; top[k-1]=t; --k; }
        }
        fprintf(f,"\n%s (count, %% of samples in the core, RVA):\n",pass?"inclusive: anywhere on the stack":"self: where the thread was");
        for (unsigned i=0;i<nt;++i) fprintf(f,"%8u %6.2f%%  %06X\n",h[top[i]],g_in_core?100.0*h[top[i]]/g_in_core:0.0,top[i]*kGrain);
    }
    fclose(f);
}
DWORD WINAPI work(void* p) {
    const LONG gen=(LONG)(LONG_PTR)p;
    __try {
        DWORD chosen=0,written=GetTickCount(),busy=0; unsigned seen[kStack+1],nseen;
        while (g_gen==gen) {
            const DWORD now=GetTickCount(); InterlockedIncrement(&g_beat);
            if (!chosen || (now-chosen>=30000 && (!g_nkept || now-busy>=30000))) { choose_threads(gen); if (g_gen!=gen) break; chosen=busy=GetTickCount(); }
            for (unsigned i=0;i<g_nkept && g_gen==gen;++i) { const unsigned before=g_in_core; if (sample(g_kept[i].h,g_kept[i].tid,gen,seen,nseen)) { ++g_kept[i].samples; if (g_in_core!=before) { ++g_kept[i].in_core; busy=now; } } }
            if (g_gen!=gen) break;
            g_at_tid=0; g_at="waiting or writing the report"; ++g_rounds;
            if (now-written>=10000) { write_report(); written=now; }
            Sleep(4);
        }
    }
    __except (EXCEPTION_EXECUTE_HANDLER) { logf_("par/264 sample: exception %08lX - sampling off",GetExceptionCode()); if (g_gen==gen) InterlockedExchange(&g_gen,-1); }
    return 0;
}
bool start_worker() { HANDLE t=CreateThread(nullptr,0,work,(void*)(LONG_PTR)InterlockedIncrement(&g_gen),0,nullptr); if (!t) return false; CloseHandle(t); return true; }
DWORD WINAPI run(void*) {
    __try {
        g_buckets=(unsigned)(g_size/kGrain+1);
        g_self=(unsigned*)VirtualAlloc(nullptr,(size_t)g_buckets*8,MEM_COMMIT|MEM_RESERVE,PAGE_READWRITE); if (!g_self) { logf_("par/264 sample: no memory - off"); return 0; }
        g_incl=g_self+g_buckets;
        logf_("par/264 sample: sampling profiler on (diagnostics, read-only): core %p, %u KB",(void*)g_base,(unsigned)(g_size/1024));
        timeBeginPeriod(1);
        if (!start_worker()) { logf_("par/264 sample: cannot start its worker - off"); return 0; }
        LONG beat=g_beat; DWORD since=GetTickCount();
        for (;;) {
            Sleep(500); if (g_gen<0) return 0;
            if (g_beat!=beat) { beat=g_beat; since=GetTickCount(); continue; }
            if (GetTickCount()-since<5000) continue;
            const DWORD tid=g_at_tid; const bool again=g_nskip<8;
            logf_("par/264 sample: the sampler has stood still for 5 s (%s, thread %lu) - %s",g_at,tid,again?"a new one goes on without that thread":"too often now, off");
            if (!again) { InterlockedExchange(&g_gen,-1); return 0; }
            g_skip[g_nskip++]=tid; g_nkept=0;                           // the old worker's handles stay open: it may still be using one
            if (!start_worker()) { logf_("par/264 sample: cannot start its worker - off"); return 0; }
            beat=g_beat; since=GetTickCount();
        }
    }
    __except (EXCEPTION_EXECUTE_HANDLER) { logf_("par/264 sample: exception %08lX - sampling off",GetExceptionCode()); }
    return 0;
}
// From the fetch hook (game thread) once: the core's module and this thread's id; the sampler thread starts.
void start(void* scene,const char* dir) {
    if (InterlockedExchange(&g_started,1)) return;
    g_game_tid=GetCurrentThreadId(); strncpy(g_dir,dir,sizeof(g_dir)-1);
    g_core=module_of(*(void**)scene); if (!g_core) { logf_("par/264 sample: core module not found - off"); return; }
    const IMAGE_DOS_HEADER* dos=(const IMAGE_DOS_HEADER*)g_core; const IMAGE_NT_HEADERS* nt=(const IMAGE_NT_HEADERS*)((const char*)g_core+dos->e_lfanew);
    g_base=(uintptr_t)g_core; g_size=nt->OptionalHeader.SizeOfImage;
    HANDLE t=CreateThread(nullptr,0,run,nullptr,0,nullptr); if (t) CloseHandle(t); else logf_("par/264 sample: cannot start its thread - off");
}
} // namespace samp
