// par_264_clothsolve.inl - CellFactor (PhysX 2.6.4 core, 2,946,336 bytes, CRC32 9F741E0C): the cloths' constraint solver, one thread per cloth,
// with exactly the original results. Included by par_264_cloth.inl, inside its namespace. "clothsolve" in par_264_fluid.txt turns it on (live,
// read every 2 s); "clothsolve N" checks every Nth step against the original order (default 64, 0 = never).
//
// Why: with the contacts threaded and the self-collision and square root fast, the solver is the largest single function left on the physics
// thread (about 21% of the samples in the core, 1 Jan).
//
// What the core does (reverse engineered): phase 4 of ClothManager::step (@11842A..1184A2) is
//     for it < maxIt: for each cloth, in order: unless asleep, it >= iterations or flags&2:  @107DF0(c, dt)
//   107DF0 (skips if [c+2C0h]) = @104190(c), one pass over the cloth's quads; @106660(c, dt), its attachments; unless [c+84h]&4 @106E50(c, dt, 0).
//   A quad (28h bytes at [c+1C4h]) is two neighbouring triangles: the shared edge +0, +4, the far corners +8, +0Ch, a second edge to keep at
//   its length +10h, +14h, rest lengths +18h, +1Ch, rest angle +20h, flags +24h (1, 2, 4 = leave out the first edge, the second, the bending).
//   Bending moves the four corners towards the rest angle between the triangles ([c+A4h] = 1), or works on a length (otherwise). Each quad sees
//   what the one before it changed, so a cloth's own order has to stay.
//
// Why whole cloths can run side by side: every store reachable from 107DF0 was listed (re264/flow.py). They go to the cloth's own particle
// records and its own [c+78h] and [c+80h] (the wake counter, @102B60), with one exception: 106660 refreshes the world-pose cache of a shape a
// particle is attached to when its stamp is old. The bytes are the same whichever cloth does it (same code, the body's and the shape's pose),
// and the stamp is written last (@106AEA). The bodies are only read; the forces on them are summed in the cloth's records and applied in phase 5.
//
// The patch: a jump at 11842A. Each awake cloth's whole chain of iterations is one task; the most expensive ones (by the last step) go first.
// Every Nth step runs in the original order on the original stack first (that result is kept), is put back and run threaded, and the cloths
// (object, records, quads) and the attached shapes' caches are compared byte for byte; a difference turns this off for the session. A fault on
// a helper puts the step back, runs it in the original order, and stops threading for the session.
enum : unsigned { RVA_P4=0x11842A, RVA_P4_CONT=0x11842F, RVA_P4_CALL=0x118485, RVA_P4_AFTER=0x1184A2, RVA_SOLVE=0x107DF0,
    SF_MAXIT=0x10, SF_IT=0x14, SF_DT=0x1C,                   // the frame of 118330: most iterations of any cloth, the loop's count, dt
    C_QUADS=0x1C4, C_QUADS_END=0x1C8, QUAD_BYTES=0x28, C_BENDMODE=0xA4, R_FLAGS=0x3C, R_ATTACHED=0x5C, REC_BYTES=0x80 };
static const unsigned char kP4Sig[15]={0x83,0x7C,0x24,0x10,0,0xC7,0x44,0x24,0x14,0,0,0,0,0x76,0x69};   // cmp [esp+10h],0 / mov [esp+14h],0 / jbe 1184A2
static const unsigned char kP4AfterSig[4]={0x33,0xDB,0x85,0xFF};                                      // xor ebx,ebx / test edi,edi

typedef void (__fastcall* FSolve)(void*,void*,float);        // @107DF0 (thiscall, dt; ret 4)
volatile LONG g_solve_req, g_solve_every=DEFAULT_CHECK_EVERY; bool g_solve_dead, g_solve_hooked; unsigned g_solve_k;
FSolve f_solve; void* g_p4_cont; void* g_p4_after;

int __cdecl p4_c(void* orig_esp,void* self,unsigned n);
__declspec(naked) void p4_entry() {
    __asm {
        cmp g_solve_req, 0
        je original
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
        call p4_c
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
        jmp g_p4_after
    original:                                                // the displaced instruction, then the original loop
        cmp dword ptr [esp+10h], 0
        jmp g_p4_cont
    }
}

// ---- what is known of each cloth: cost of the last step (for the order of the tasks) and, for the log, its size ----------------------------
struct SolveInfo { void* c; unsigned nrec,nquad; float us; double sum_us; };
SolveInfo g_si[MAX_CLOTHS]; unsigned g_nsi, g_si_logged;
// Read only. Levels: a quad's level is one more than the highest level of the earlier quads that share a particle with it. Quads of one level
// share none, so they could run side by side with the original result: this tells whether splitting a single cloth would pay.
void solve_describe(void* c,unsigned nrec,unsigned nq) {
    if (g_si_logged>=200) return; ++g_si_logged;
    static std::vector<unsigned> last,width; last.assign(nrec,0); width.assign(1,0);
    const unsigned char* r=*(unsigned char**)P(c,C_REC_BEGIN); const unsigned char* q=*(unsigned char**)P(c,C_QUADS);
    unsigned att=0,e1=0,e2=0,be=0; for (unsigned i=0;i<nrec;++i) if (U((void*)(r+i*REC_BYTES),R_FLAGS)&1) ++att;
    for (unsigned i=0;i<nq;++i,q+=QUAD_BYTES) {
        const unsigned* p=(const unsigned*)q; const unsigned fl=*(const unsigned short*)(q+0x24); if ((fl&7)==7) continue;
        if (!(fl&1)) ++e1; if (!(fl&2) && (int)p[4]>=0) ++e2; if (!(fl&4)) ++be;
        unsigned lv=0; for (unsigned k=0;k<6;++k) if (p[k]<nrec && last[p[k]]>lv) lv=last[p[k]];
        ++lv; for (unsigned k=0;k<6;++k) if (p[k]<nrec) last[p[k]]=lv;
        if (lv>=width.size()) width.resize(lv+1,0); ++width[lv];
    }
    unsigned widest=0; for (unsigned w:width) if (w>widest) widest=w; const unsigned levels=(unsigned)width.size()-1;
    logf_("par/264 cloth solve: cloth %p: %u particles (%u attached), %u quads (first edge %u, second edge %u, bending %u, kind %u), %u iterations; %u levels, %.1f quads in each, at most %u",
          c,nrec,att,nq,e1,e2,be,U(c,C_BENDMODE),U(c,0x68),levels,levels?(double)nq/levels:0.0,widest);
}
SolveInfo* solve_info(void* c) {
    const unsigned nrec=(U(c,C_REC_END)-U(c,C_REC_BEGIN))/REC_BYTES, nq=(U(c,C_QUADS_END)-U(c,C_QUADS))/QUAD_BYTES;
    SolveInfo* s=nullptr; for (unsigned i=0;i<g_nsi;++i) if (g_si[i].c==c) { s=&g_si[i]; break; }
    if (s && s->nrec==nrec && s->nquad==nq) return s;
    if (!s) { if (g_nsi==MAX_CLOTHS) g_nsi=0; s=&g_si[g_nsi++]; }
    else if (s->nquad==nq) { s->nrec=nrec; return s; }       // tearing only adds particles: nothing new to tell
    s->c=c; s->nrec=nrec; s->nquad=nq; s->us=100.f; s->sum_us=0; solve_describe(c,nrec,nq); return s;
}

// ---- statistics --------------------------------------------------------------------------------------------------------------------------
struct SolveStats { unsigned steps,orig,fast,few,small_,off,dead,checks,bad; double work_us,wall_us; };
SolveStats g_sst; unsigned long long g_solve_checks_run, g_solve_bad_run;
void solve_log(double s) {
    SolveStats& t=g_sst; static unsigned logs;
    if (t.steps && logs<3000) {
        ++logs; char line[512]; int n=0; line[0]=0; bool used[MAX_CLOTHS]={};
        for (int k=0;k<6;++k) { int b=-1; for (unsigned i=0;i<g_nsi;++i) if (!used[i] && g_si[i].sum_us>0 && (b<0 || g_si[i].sum_us>g_si[b].sum_us)) b=(int)i; if (b<0) break;
            used[b]=true; n+=snprintf(line+n,sizeof(line)-n," %p %.1f",g_si[b].c,g_si[b].sum_us/1000.0/s); }
        logf_("par/264 cloth solve: %u steps, %u original loop, %u threaded, in order: %u few cloths, %u little work, %u off, %u after a fault or difference; %.1f ms/s of work in %.1f ms/s; ms/s by cloth:%s",
              t.steps,t.orig,t.fast,t.few,t.small_,t.off,t.dead,t.work_us/1000.0/s,t.wall_us/1000.0/s,line);
        if (t.checks || g_solve_checks_run) logf_("par/264 cloth solve: CHECK: %u threaded steps compared byte for byte with the original order, %u differ (whole run: %llu compared, %llu differ)%s",
                                                  t.checks,t.bad,g_solve_checks_run,g_solve_bad_run,g_solve_dead?" - OFF for this session":"");
    }
    for (unsigned i=0;i<g_nsi;++i) g_si[i].sum_us=0; memset(&t,0,sizeof(t));
}

// ---- what phase 4 writes ------------------------------------------------------------------------------------------------------------------
// The list is made once per step, before it: a torn attachment clears its shape pointer on the way.
struct Region { unsigned char* p; size_t n; unsigned cloth; char kind; };   // o object, r records, q quads, s an attached shape's cache
void solve_regions(std::vector<Region>& out,void* const* tasks,unsigned n,bool quads) {
    static std::vector<void*> shapes; shapes.clear(); out.clear();
    for (unsigned t=0;t<n;++t) { void* c=tasks[t]; out.push_back(Region{(unsigned char*)c,CLOTH_BYTES,t,'o'});
        unsigned char* r0=*(unsigned char**)P(c,C_REC_BEGIN); unsigned char* r1=*(unsigned char**)P(c,C_REC_END); if (r0 && r1>r0) out.push_back(Region{r0,(size_t)(r1-r0),t,'r'});
        unsigned char* q0=*(unsigned char**)P(c,C_QUADS); unsigned char* q1=*(unsigned char**)P(c,C_QUADS_END); if (quads && q0 && q1>q0) out.push_back(Region{q0,(size_t)(q1-q0),t,'q'});
        void* prev=nullptr; for (unsigned char* r=r0;r<r1;r+=REC_BYTES) { if (!(U(r,R_FLAGS)&1)) continue; void* s=*(void**)P(r,R_ATTACHED); if (!s || s==prev) continue; prev=s;
            bool have=false; for (void* x:shapes) if (x==s) { have=true; break; }
            if (!have) { shapes.push_back(s); out.push_back(Region{P(s,S_CACHE),S_CACHE_END-S_CACHE,t,'s'}); } } }
}
void solve_save(std::vector<unsigned char>& b,const std::vector<Region>& r) { size_t k=0; for (const Region& x:r) k+=x.n; b.resize(k); k=0; for (const Region& x:r) { memcpy(&b[k],x.p,x.n); k+=x.n; } }
void solve_restore(const std::vector<unsigned char>& b,const std::vector<Region>& r) { size_t k=0; for (const Region& x:r) { memcpy(x.p,&b[k],x.n); k+=x.n; } }

// ---- the tasks ----------------------------------------------------------------------------------------------------------------------------
struct SolveTask { void* c; float us; }; SolveTask g_chain[MAX_CLOTHS]; float g_solve_dt; unsigned g_solve_maxit;
inline bool solve_now(void* c,unsigned it) { return !asleep(c) && it<((Gu)vfn(c,SLOT_ITER))(c,nullptr) && !(flags(c)&2); }   // the original loop's test
void __fastcall run_chain(void* task,void*,void*) {
    SolveTask* t=(SolveTask*)task; const double a=now_us();
    for (unsigned it=0;it<g_solve_maxit;++it) if (solve_now(t->c,it)) f_solve(t->c,nullptr,g_solve_dt);
    t->us=(float)(now_us()-a);
}
LONG solve_threaded(void* const* tasks,unsigned n) {
    Job* j=&g_job; while (j->active) YieldProcessor();
    unsigned ord[MAX_CLOTHS]; float us[MAX_CLOTHS]; for (unsigned i=0;i<n;++i) { ord[i]=i; us[i]=solve_info(tasks[i])->us; }
    std::sort(ord,ord+n,[&](unsigned a,unsigned b){ return us[a]!=us[b]?us[a]>us[b]:a<b; });
    for (unsigned i=0;i<n;++i) { g_chain[i].c=tasks[ord[i]]; g_chain[i].us=0; j->task[i]=&g_chain[i]; }
    j->npin=0; const LONG f=run_job(j,n,run_chain);
    if (!f) for (unsigned i=0;i<n;++i) { SolveInfo* s=solve_info(g_chain[i].c); s->us=g_chain[i].us; s->sum_us+=g_chain[i].us; }
    return f;
}
// Returns 0: run the original loop (nothing done here); 1: phase 4 done, with the original results.
int __cdecl p4_c(void* orig_esp,void* self,unsigned n) {
    ++g_sst.steps; const unsigned maxit=U(orig_esp,SF_MAXIT);
    void** v=*(void***)P(self,0x1C); void* tasks[MAX_CLOTHS]; unsigned m=0; bool cls=n<=MAX_CLOTHS;
    if (cls) for (unsigned i=0;i<n;++i) { void* c=v[i]; if ((uintptr_t)*(void**)c-g_base!=VT_CLOTH) { cls=false; break; } if (maxit && solve_now(c,0)) tasks[m++]=c; }   // nothing in phase 4 wakes another cloth
    if (!cls || !m) { ++g_sst.orig; return 0; }
    const double t0=now_us(); memcpy(&g_solve_dt,P(orig_esp,SF_DT),4); g_solve_maxit=maxit; void* dt_bits; memcpy(&dt_bits,&g_solve_dt,4);
    // the original order, on the original stack, timed per cloth
    auto serial=[&](unsigned* counter) {
        float us[MAX_CLOTHS]={}; const Fp keep=g_call_target; g_call_target=(Fp)f_solve;
        for (unsigned it=0;it<maxit;++it) for (unsigned i=0;i<m;++i) if (solve_now(tasks[i],it)) { const double a=now_us(); call_at(orig_esp,tasks[i],dt_bits); us[i]+=(float)(now_us()-a); }
        g_call_target=keep;
        for (unsigned i=0;i<m;++i) { SolveInfo* s=solve_info(tasks[i]); s->us=us[i]; if (counter) s->sum_us+=us[i]; }
        if (counter) ++*counter;
    };
    double work=0; for (unsigned i=0;i<m;++i) work+=solve_info(tasks[i])->us;
    if (g_par_dead || g_solve_dead) serial(&g_sst.dead);
    else if (!g_ctl->enabled || !ensure_helpers()) serial(&g_sst.off);
    else if (m<2) serial(&g_sst.few);
    else if (work<100.0) serial(&g_sst.small_);
    else {
        static std::vector<Region> reg; static std::vector<unsigned char> before,right;
        const unsigned every=(unsigned)g_solve_every; const bool check=every && ++g_solve_k%every==0;
        solve_regions(reg,tasks,m,check); solve_save(before,reg);
        if (check) {
            static std::vector<unsigned char> win; size_t len; unsigned char* lo=res_lo(orig_esp,&len);
            serial(nullptr); solve_save(right,reg); win.assign(lo,lo+len); solve_restore(before,reg);
            const LONG f=solve_threaded(tasks,m);
            if (f) { g_par_dead=true; logf_("par/264 cloth solve: exception %08lX on a helper thread (the original order's result kept) - no threading from now on",f); }
            else {
                ++g_sst.checks; ++g_solve_checks_run; size_t o=0;
                for (const Region& x:reg) { if (memcmp(x.p,&right[o],x.n)) { size_t i=0; while (x.p[i]==right[o+i]) ++i; ++g_sst.bad; ++g_solve_bad_run; g_solve_dead=true;
                        logf_("par/264 cloth solve: a checked step differs from the original order (cloth %u of %u, %p, %s, byte %u) - the original's result kept, OFF for this session",
                              x.cloth,m,tasks[x.cloth],x.kind=='o'?"object":x.kind=='r'?"particles":x.kind=='q'?"quads":"an attached shape's pose",(unsigned)i); break; }
                    o+=x.n; }
            }
            solve_restore(right,reg); memcpy(lo,win.data(),len); ++g_sst.fast;
        } else {
            const LONG f=solve_threaded(tasks,m);
            if (f) { g_par_dead=true; solve_restore(before,reg); serial(nullptr); logf_("par/264 cloth solve: exception %08lX on a helper thread (step put back and run in the original order) - no threading from now on",f); }
            else ++g_sst.fast;
        }
    }
    for (unsigned i=0;i<m;++i) g_sst.work_us+=solve_info(tasks[i])->us;
    g_sst.wall_us+=now_us()-t0; *(unsigned*)P(orig_esp,SF_IT)=maxit;
    return 1;
}
// From install_at, after phase 3's hook (the private stack exists).
void solve_install() {
    unsigned char* p=(unsigned char*)(g_base+RVA_P4); const unsigned char* q=(const unsigned char*)(g_base+RVA_P4_CALL); int rel; memcpy(&rel,q+1,4);
    if (memcmp(p,kP4Sig,15) || memcmp((void*)(g_base+RVA_P4_AFTER),kP4AfterSig,4) || q[0]!=0xE8 || (uintptr_t)(q+5)+rel!=g_base+RVA_SOLVE) { logf_("par/264 cloth solve: not the expected code - off"); return; }
    f_solve=(FSolve)(g_base+RVA_SOLVE); g_p4_cont=(void*)(g_base+RVA_P4_CONT); g_p4_after=(void*)(g_base+RVA_P4_AFTER);
    DWORD old; if (!VirtualProtect(p,8,PAGE_EXECUTE_READWRITE,&old)) { logf_("par/264 cloth solve: cannot write the core's code - off"); return; }
    LONG64 cur,nv; memcpy(&cur,p,8); unsigned char nb[8]; memcpy(nb,p,8); nb[0]=0xE9; rel=(int)((intptr_t)&p4_entry-(intptr_t)(p+5)); memcpy(nb+1,&rel,4); memcpy(&nv,nb,8);
    g_solve_hooked=InterlockedCompareExchange64((volatile LONG64*)p,nv,cur)==cur;
    VirtualProtect(p,8,old,&old); FlushInstructionCache(GetCurrentProcess(),p,8);
    logf_(g_solve_hooked?"par/264 cloth solve: phase-4 loop hooked (core+%X; the original loop runs unless \"clothsolve\" is set)":"par/264 cloth solve: could not hook the phase-4 loop (core+%X) - off",RVA_P4);
}
