// par_264.c - multi-threaded particle collision for PhysX 2.6.4 (CellFactor: Revolution), NVIDIA's legacy core 9.13.0604 (2,946,336 bytes, CRC 9F741E0C).
//
// Same idea as par_280.c, on an older and different stage. RVAs in that core:
//   1D4520 -> 1DE9A0 (ret 24h, a thin wrapper)
//               -> 1E2660(this, 12 stack args, ret 30h)   the collision stage: walks the fluid's sorted 10-byte cell records, groups them by packet, and for
//                                                           every packet looks up its shape list and calls
//                  1E2590(this, 11 stack args, ret 2Ch)   per packet: for each record {u16 x, y, z cell; u16 count @6; u16 first particle @8} it looks up the
//                                                           cell's shapes (2446F0) and calls 1E42C0 = `count` particles against those shapes.
// The per-packet tree reaches 23 functions plus the C library's sqrt (expects the 53-bit x87 mode). It allocates nothing, makes no virtual calls, and writes
// only the 0xA8-byte records of the particles it is given, its own stack, and one statistics counter (core+0x2B986C, never read). So the records can be split
// into pieces by particle: each particle still meets its shapes in the original order on one thread.
// That holds only while no particle appears in the records of two packets; every stage checks it and runs in the original order if it does not hold.
//
// The stage passes the per-packet function a pointer to an 8-byte local {shape table, count} that it reuses for the next packet: it is copied when queued.
// Check mode (PXPAR_264CHECK=1, or a file par_264_check.txt next to the loader): every stage runs serially and in parallel from the same particle state and the results are compared byte for byte.
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <intrin.h>
#include <xmmintrin.h>
#include "par_ctl.h"

extern void logf_(const char* fmt, ...);

#define RVA_STAGE       0x1E2660
#define RVA_STAGE_SITE  0x1DE9DF        // call 1E2660 in 1DE9A0
#define RVA_PKT         0x1E2590
#define RVA_PKT_SITE    0x1E27A2        // call 1E2590 in the stage
#define PSTRIDE         0xA8            // particle collision record
#define REC             10
#define NARGS           11
#define MAX_WORKERS     31

typedef void (__fastcall *pkt_fn)(void* self, void* edx, void* a1, void* a2, void* a3, void* a4, void* a5, void* a6,
                                  void* a7, void* a8, void* a9, void* a10, void* a11);
// a1 owner (particle records at *(a1+4)), a2/a3 records [begin,end), a4 the packet's shape table (or NULL), a5 -> local, a6..a11 the stage's own arguments
typedef struct Def { void* self; void* a[NARGS]; unsigned local[2]; unsigned weight, units, mult, slot; LONGLONG dt; } Def;   // units = particles, weight = units x mult (cost estimate), slot = g_cost entry
typedef struct Queue { Def* d; unsigned n, cap; int active, passthrough, off; void* ret; Def* t; unsigned tcap; unsigned char* arena; size_t acap; LARGE_INTEGER start; } Queue;
static __declspec(thread) Queue t_q;

static pkt_fn g_pkt;
void* g_264_stage;
static double g_freq_us = 1.0;
static volatile LONG g_busy, g_quit;
static volatile LONG g_calls_par, g_calls_ser, g_calls_busy, g_calls_small, g_calls_overlap, g_check_ok, g_check_bad;
static int g_check;
static unsigned g_unit_override;

static int reserve_defs(Def** data, unsigned* cap, unsigned count)
{
    if (count <= *cap) return 1;
    if (count > SIZE_MAX / sizeof(Def)) return 0;
    Def* next = (Def*)realloc(*data, count * sizeof(Def));
    if (!next) return 0;
    *data = next; *cap = count; return 1;
}

static unsigned rec_units(const unsigned char* b, const unsigned char* e)
{
    unsigned u = 0; for (; b < e; b += REC) u += *(const unsigned short*)(b + 6); return u;
}

// ------------------------------------------------------------------------------------------------ worker pool (as in par_280.c)
typedef struct Job { Def* d; unsigned n; volatile LONG next; unsigned short cw; unsigned csr; } Job;
typedef struct Worker { HANDLE th, go, done; } Worker;
static Worker g_w[MAX_WORKERS]; static int g_nw; static Job* volatile g_job;

static void run_packet(Def* d)
{
    g_pkt(d->self, NULL, d->a[0], d->a[1], d->a[2], d->a[3], d->local, d->a[5], d->a[6], d->a[7], d->a[8], d->a[9], d->a[10]);
}
static void run_one(Def* d)
{
    LARGE_INTEGER a, b; QueryPerformanceCounter(&a); run_packet(d); QueryPerformanceCounter(&b); d->dt = b.QuadPart - a.QuadPart;
}
static void run_loop(Job* j)
{
    for (;;) { LONG i = _InterlockedIncrement(&j->next) - 1; if ((unsigned)i >= j->n) break; run_one(&j->d[i]); }
}
static DWORD WINAPI worker_main(LPVOID p)
{
    Worker* w = (Worker*)p;
    for (;;) {
        WaitForSingleObject(w->go, INFINITE);
        if (g_quit) break;
        Job* j = g_job;
        { unsigned short cw = j->cw; unsigned csr = j->csr; __asm { fldcw cw } _mm_setcsr(csr); }   // same x87 / SSE mode as the physics thread
        run_loop(j);
        SetEvent(w->done);
    }
    return 0;
}
// 1 MB reservations: Reality.exe is not Large Address Aware
static void ensure_pool(int helpers)
{
    while (g_nw < helpers && g_nw < MAX_WORKERS) {
        int i = g_nw;
        g_w[i].go = CreateEventA(NULL, FALSE, FALSE, NULL); g_w[i].done = CreateEventA(NULL, FALSE, FALSE, NULL);
        g_w[i].th = CreateThread(NULL, 1u << 20, worker_main, &g_w[i], STACK_SIZE_PARAM_IS_A_RESERVATION, NULL);
        if (!g_w[i].th) { CloseHandle(g_w[i].go); CloseHandle(g_w[i].done); break; }
        ++g_nw;
    }
}
static int cmp_def(const void* a, const void* b) { unsigned x = ((const Def*)a)->weight, y = ((const Def*)b)->weight; return x < y ? 1 : x > y ? -1 : 0; }
static void run_parallel(Def* t, unsigned nt, int helpers)
{
    Job j; j.d = t; j.n = nt; j.next = 0;
    { unsigned short cw; __asm { fnstcw cw } j.cw = cw; j.csr = _mm_getcsr(); }
    if (helpers > 0) { ensure_pool(helpers); if (helpers > g_nw) helpers = g_nw; }
    if (helpers > 0) {
        g_job = &j;
        for (int i = 0; i < helpers; ++i) SetEvent(g_w[i].go);
        run_loop(&j);
        HANDLE h[MAX_WORKERS]; for (int i = 0; i < helpers; ++i) h[i] = g_w[i].done;
        WaitForMultipleObjects((DWORD)helpers, h, TRUE, INFINITE);
    } else run_loop(&j);
}

// Measured cost per particle, per packet: the same packet (keyed by its first cell) costs about the same from one step to the next, and the cost per particle
// differs a lot between packets (a particle near level meshes meets many triangles). Only the thread that holds g_busy reads and writes it.
#define COST_N 8192
typedef struct Cost { unsigned long long key; float us; } Cost;
static Cost g_cost[COST_N]; static float g_cost_mean = 1.0f;
static unsigned cost_slot(const unsigned char* rec)
{
    unsigned long long key = 1ull << 63 | (unsigned long long)*(const unsigned*)rec | (unsigned long long)*(const unsigned short*)(rec + 4) << 32;
    unsigned h = (unsigned)((key * 0x9E3779B97F4A7C15ull) >> 51);
    for (unsigned i = 0; i < 8; ++i) { Cost* c = &g_cost[(h + i) & (COST_N - 1)]; if (c->key == key || !c->key) { if (!c->key) { c->key = key; c->us = 0; } return (h + i) & (COST_N - 1); } }
    Cost* c = &g_cost[h]; c->key = key; c->us = 0; return h;                      // table crowded: reuse the home slot
}

// ------------------------------------------------------------------------------------------------ exact skip in the convex test (par_264_conv.h)
#define RVA_CONV        0x1E5F90
#define RVA_CONV_SITE1  0x1E5F78        // in 1E5ED0 (box)
#define RVA_CONV_SITE2  0x1E6480        // in 1E6470 (convex shape)
#define RVA_CONV_K2     0x27F680
#include "par_264_conv.h"
static int g_conv_skip_cfg;             // installed (0 in the serial half of a check-mode step: the original without the skip is the reference)

// ------------------------------------------------------------------------------------------------ queue
static void __fastcall hook_defer(void* self, void* edx, void* a1, void* a2, void* a3, void* a4, void* a5, void* a6,
                                  void* a7, void* a8, void* a9, void* a10, void* a11)
{
    Queue* q = &t_q;
    if (q->active && !q->passthrough && q->n == q->cap && !reserve_defs(&q->d, &q->cap, q->cap ? q->cap * 2 : 1024)) {
        logf_("par/264: queue growth failed, draining in order");
        for (unsigned i = 0; i < q->n; ++i) run_packet(&q->d[i]);
        q->n = 0; q->passthrough = 1;
    }
    if (!q->active || q->passthrough) { g_pkt(self, edx, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11); return; }
    Def* d = &q->d[q->n++];
    d->self = self;
    d->a[0] = a1; d->a[1] = a2; d->a[2] = a3; d->a[3] = a4; d->a[4] = a5; d->a[5] = a6; d->a[6] = a7; d->a[7] = a8; d->a[8] = a9; d->a[9] = a10; d->a[10] = a11;
    d->local[0] = ((unsigned*)a5)[0]; d->local[1] = ((unsigned*)a5)[1];
    // cost estimate: the packet's measured time per particle in earlier steps (cost_slot), else the mean
    d->units = rec_units((const unsigned char*)a2, (const unsigned char*)a3);
    d->slot = a2 != a3 ? cost_slot((const unsigned char*)a2) : 0;
    { float us = g_cost[d->slot].us > 0 ? g_cost[d->slot].us : g_cost_mean; d->mult = us < 1.0f / 64 ? 1 : us > 65536.0f / 64 ? 65536 : (unsigned)(us * 64); }   // 1/64 us steps
    d->weight = d->units * d->mult;
}

volatile long par264_stage_calls;                            // every collision stage the core ran (par_264_fluid.cpp's disable test reads it)
void __cdecl par264_begin(void* ret)
{
    Queue* q = &t_q; ParCtl* ctl = g_ctl;
    _InterlockedIncrement(&par264_stage_calls);
    q->ret = ret; q->passthrough = 0; q->n = 0; q->active = 0; q->off = !ctl->enabled;
    g_conv_skip_on = g_conv_skip_cfg && ctl->enabled;          // Off = the original code, skip included
    QueryPerformanceCounter(&q->start);
    ctl->heartbeat++;
    int want = ctl->enabled ? ctl->threads : 1;
    if (want < 2 && !g_check) { _InterlockedIncrement(&g_calls_ser); return; }
    if (_InterlockedCompareExchange(&g_busy, 1, 0) != 0) { _InterlockedIncrement(&g_calls_busy); ctl->calls_busy++; return; }
    if (!reserve_defs(&q->d, &q->cap, 1024)) { _InterlockedExchange(&g_busy, 0); _InterlockedIncrement(&g_calls_ser); return; }
    q->active = 1;
}

// Every particle range [first, first+count) of every record, tagged with its packet. Returns 1 if two packets share a particle.
typedef struct Span { unsigned lo, hi, pkt; } Span;
static Span* g_sp; static unsigned g_spcap;
static int cmp_span(const void* a, const void* b) { unsigned x = ((const Span*)a)->lo, y = ((const Span*)b)->lo; return x < y ? -1 : x > y; }
static int packets_overlap(Queue* q, unsigned* lo_out, unsigned* hi_out)
{
    unsigned n = 0, lo = 0xFFFFFFFFu, hi = 0;
    for (unsigned i = 0; i < q->n; ++i) n += (unsigned)(((unsigned char*)q->d[i].a[2] - (unsigned char*)q->d[i].a[1]) / REC);
    if (n > g_spcap) { Span* s = (Span*)realloc(g_sp, (n + n / 2 + 64) * sizeof(Span)); if (!s) return 1; g_sp = s; g_spcap = n + n / 2 + 64; }
    n = 0;
    for (unsigned i = 0; i < q->n; ++i)
        for (const unsigned char* r = (const unsigned char*)q->d[i].a[1]; r < (const unsigned char*)q->d[i].a[2]; r += REC) {
            unsigned c = *(const unsigned short*)(r + 6), f = *(const unsigned short*)(r + 8);
            if (!c) continue;
            g_sp[n].lo = f; g_sp[n].hi = f + c; g_sp[n].pkt = i; ++n;
            if (f < lo) lo = f; if (f + c > hi) hi = f + c;
        }
    qsort(g_sp, n, sizeof(Span), cmp_span);
    for (unsigned i = 1; i < n; ++i) if (g_sp[i].lo < g_sp[i - 1].hi && g_sp[i].pkt != g_sp[i - 1].pkt) return 1;
    *lo_out = lo; *hi_out = hi; return 0;
}

#define MAX_K 256
static unsigned piece_count(const Def* d, unsigned unit)
{
    unsigned k = d->weight > unit ? (d->weight + unit - 1) / unit : 1;
    if (k > d->units) k = d->units; if (k > MAX_K) k = MAX_K; if (k < 1) k = 1;
    return k;
}
// Cut a packet into pieces of about `unit` (particles x shapes). A piece is a private copy of the records, the first and last possibly narrowed to part of their range.
static unsigned plan_pieces(Queue* q, unsigned unit)
{
    size_t bytes = 0; unsigned nt = 0;
    for (unsigned i = 0; i < q->n; ++i) {
        unsigned k = piece_count(&q->d[i], unit);
        size_t nrec = ((unsigned char*)q->d[i].a[2] - (unsigned char*)q->d[i].a[1]) / REC;
        nt += k; if (k > 1) bytes += (nrec + 2 * k) * REC;
    }
    if (!reserve_defs(&q->t, &q->tcap, nt + 16)) return 0;
    if (q->acap < bytes) { unsigned char* a = (unsigned char*)realloc(q->arena, bytes + bytes / 2 + 4096); if (!a) return 0; q->arena = a; q->acap = bytes + bytes / 2 + 4096; }
    unsigned char* out = q->arena; nt = 0;
    for (unsigned i = 0; i < q->n; ++i) {
        Def* d = &q->d[i];
        unsigned k = piece_count(d, unit);
        if (k <= 1) { q->t[nt++] = *d; continue; }
        unsigned per = (d->units + k - 1) / k, have = 0;
        unsigned char* start = out;
        for (const unsigned char* r = (const unsigned char*)d->a[1]; r < (const unsigned char*)d->a[2]; r += REC) {
            unsigned c = *(const unsigned short*)(r + 6), f = *(const unsigned short*)(r + 8);
            while (c) {
                unsigned take = per - have < c ? per - have : c;
                memcpy(out, r, REC); *(unsigned short*)(out + 6) = (unsigned short)take; *(unsigned short*)(out + 8) = (unsigned short)f; out += REC;
                f += take; c -= take; have += take;
                if (have == per) { Def* t = &q->t[nt++]; *t = *d; t->a[1] = start; t->a[2] = out; t->units = have; t->weight = have * d->mult; start = out; have = 0; }
            }
        }
        if (out > start) { Def* t = &q->t[nt++]; *t = *d; t->a[1] = start; t->a[2] = out; t->units = have; t->weight = have * d->mult; }
    }
    return nt;
}

// par264_masked: record words +0x78 and +0x98 are copied by 1E42C0 (at 1E4A8D / 1E4AD7) from stack words nothing writes, so they hold whatever the stack had:
// the original code run twice from the same state already disagrees there (measured in check mode, 26 Dec). They are left out of the comparison.
static unsigned char* g_snap; static size_t g_snapcap;
static unsigned char* g_snap2; static size_t g_snap2cap;
static unsigned g_diff_at[PSTRIDE], g_sdiff_at[PSTRIDE];   // check mode: differing bytes by offset in the particle record (parallel; serial run twice)
static volatile LONG g_serial_ok, g_serial_bad;

void* __cdecl par264_flush(void)
{
    Queue* q = &t_q;
    if (!q->active) {
        LARGE_INTEGER end; QueryPerformanceCounter(&end);
        par_ctl_push(q->off ? PC_FLAG_OFF : PC_FLAG_SMALL, (double)(end.QuadPart - q->start.QuadPart) / g_freq_us / 1000.0);
        return q->ret;
    }
    q->active = 0;
    ParCtl* ctl = g_ctl;
    int want = ctl->enabled ? ctl->threads : 1; if (want > MAX_WORKERS + 1) want = MAX_WORKERS + 1; if (want < 1) want = 1;
    LARGE_INTEGER t0, t1; QueryPerformanceCounter(&t0);
    unsigned total = 0, parts = 0, lo = 0, hi = 0, nt = 0; int helpers = 0;
    for (unsigned i = 0; i < q->n; ++i) { total += q->d[i].weight; parts += q->d[i].units; }
    if (q->n && packets_overlap(q, &lo, &hi)) {
        _InterlockedIncrement(&g_calls_overlap);
        for (unsigned i = 0; i < q->n; ++i) run_packet(&q->d[i]);
        helpers = -1;
    } else if (q->n) {
        unsigned unit = total / (want * 16u) + 1; if (unit < 128) unit = 128; if (g_unit_override) unit = g_unit_override;   // ~16 pieces per thread, taken heaviest first
        nt = plan_pieces(q, unit);
        if (!nt) { for (unsigned i = 0; i < q->n; ++i) run_packet(&q->d[i]); helpers = -1; }
        else {
            helpers = (int)nt - 1; if (helpers > want - 1) helpers = want - 1;
            if (parts < (unsigned)(ctl->min_us > 0 ? ctl->min_us : 0) && !g_unit_override && !g_check) helpers = 0;   // ~1 us per particle: too little to wake anybody
            unsigned char* base = *(unsigned char**)((unsigned char*)q->d[0].a[0] + 4) + (size_t)lo * PSTRIDE;
            size_t span = (size_t)(hi - lo) * PSTRIDE;
            if (g_check && span && (g_snapcap >= 2 * span || ((g_snap = (unsigned char*)realloc(g_snap, 2 * span)) && (g_snapcap = 2 * span)))) {
                LONG skip = g_conv_skip_on; g_conv_skip_on = 0;                 // reference: the original code, in the original order
                memcpy(g_snap, base, span);                                       // state before
                for (unsigned i = 0; i < q->n; ++i) run_packet(&q->d[i]);
                memcpy(g_snap + span, base, span);                                // serial result
                if ((g_check_ok + g_check_bad) % 16 == 0 && (g_snap2cap >= span || ((g_snap2 = (unsigned char*)realloc(g_snap2, span)) && (g_snap2cap = span)))) {
                    memcpy(base, g_snap, span);
                    for (unsigned i = 0; i < q->n; ++i) run_packet(&q->d[i]);   // the same serial order again
                    if (memcmp(base, g_snap + span, span)) { _InterlockedIncrement(&g_serial_bad); for (size_t k = 0; k < span; ++k) if (base[k] != g_snap[span + k]) ++g_sdiff_at[k % PSTRIDE]; }
                    else _InterlockedIncrement(&g_serial_ok);
                }
                memcpy(base, g_snap, span);
                qsort(q->t, nt, sizeof(Def), cmp_def);
                g_conv_skip_on = skip;
                run_parallel(q->t, nt, helpers < 1 ? 1 : helpers);
                for (size_t r = 0; r < span; r += PSTRIDE) {             // two words the original copies from uninitialised stack (see par264_masked)
                    memcpy(base + r + 0x78, g_snap + span + r + 0x78, 2); memcpy(base + r + 0x98, g_snap + span + r + 0x98, 2); }
                if (memcmp(base, g_snap + span, span)) {
                    unsigned nd = 0;
                    for (size_t k = 0; k < span; ++k) if (base[k] != g_snap[span + k]) { ++g_diff_at[k % PSTRIDE]; ++nd; }
                    if (_InterlockedIncrement(&g_check_bad) <= 5) {
                        size_t k = 0; while (k < span && base[k] == g_snap[span + k]) ++k;
                        logf_("par/264: CHECK MISMATCH: %u packets, %u pieces, particles %u..%u, %u bytes differ, first: particle %u byte 0x%X", q->n, nt, lo, hi, nd,
                              lo + (unsigned)(k / PSTRIDE), (unsigned)(k % PSTRIDE));
                        if (g_check_bad <= 2) for (size_t r = k - k % PSTRIDE, e = r + PSTRIDE; r < e && r < span; r += 8)
                            logf_("par/264:   +%02X serial %02X %02X %02X %02X %02X %02X %02X %02X  parallel %02X %02X %02X %02X %02X %02X %02X %02X", (unsigned)(r % PSTRIDE),
                                  g_snap[span+r], g_snap[span+r+1], g_snap[span+r+2], g_snap[span+r+3], g_snap[span+r+4], g_snap[span+r+5], g_snap[span+r+6], g_snap[span+r+7],
                                  base[r], base[r+1], base[r+2], base[r+3], base[r+4], base[r+5], base[r+6], base[r+7]);
                    }
                    memcpy(base, g_snap + span, span);                            // keep the original result
                } else _InterlockedIncrement(&g_check_ok);
            } else {
                if (helpers > 0) qsort(q->t, nt, sizeof(Def), cmp_def);
                run_parallel(q->t, nt, helpers);
            }
        }
    }
    QueryPerformanceCounter(&t1);
    double wall_ms = (double)(t1.QuadPart - t0.QuadPart) / g_freq_us / 1000.0, work = 0, mx = 0;
    if (helpers >= 0) for (unsigned i = 0; i < nt; ++i) { double ms = (double)q->t[i].dt / g_freq_us / 1000.0; work += ms; if (ms > mx) mx = ms; }
    if (helpers >= 0 && nt && parts) {
        // per packet: summed piece time / particles (pieces of one packet share its slot); the step's mean for packets not seen before
        static float* acc; static unsigned* cnt; static unsigned cap;
        if (cap < COST_N) { acc = (float*)calloc(COST_N, sizeof(float)); cnt = (unsigned*)calloc(COST_N, sizeof(unsigned)); cap = acc && cnt ? COST_N : 0; }
        if (cap) {
            for (unsigned i = 0; i < nt; ++i) { acc[q->t[i].slot] += (float)((double)q->t[i].dt / g_freq_us); cnt[q->t[i].slot] += q->t[i].units; }
            for (unsigned i = 0; i < nt; ++i) { unsigned k = q->t[i].slot; if (cnt[k]) { float us = acc[k] / cnt[k]; Cost* c = &g_cost[k];
                c->us = us; acc[k] = 0; cnt[k] = 0; } }
        }
        g_cost_mean = (float)(work * 1000.0 / parts);
    }
    if (helpers > 0) {
        _InterlockedIncrement(&g_calls_par);
        par_ctl_push(PC_FLAG_PAR, wall_ms);
        par_ctl_last_parallel(q->n, parts, nt, (unsigned)helpers, wall_ms, work, mx, 0, want);
    } else { _InterlockedIncrement(&g_calls_small); par_ctl_push(PC_FLAG_SMALL, wall_ms); }
    _InterlockedExchange(&g_busy, 0);
    {
        static double s_ser, s_par, s_parts, s_pieces, s_work, s_cap, s_max; static unsigned s_n; static DWORD s_log;
        if (helpers > 0) { s_work += work; s_cap += wall_ms * (helpers + 1); s_max += mx; }
        s_ser += (double)(t0.QuadPart - q->start.QuadPart) / g_freq_us; s_par += (double)(t1.QuadPart - t0.QuadPart) / g_freq_us; s_parts += parts; s_pieces += nt; ++s_n;
        DWORD now = GetTickCount();
        if (now - s_log > 5000) {
            if (s_log) logf_("par/264: last 5 s: %u stage calls, per call %.0f us original stage + %.0f us packets, %.0f particle tests in %.0f pieces; "
                             "threads busy %.0f%% of the parallel time, longest piece %.0f us; parallel %ld, small %ld, overlap-fallback %ld, check ok %ld / mismatch %ld",
                             s_n, s_ser / s_n, s_par / s_n, s_parts / s_n, s_pieces / s_n, s_cap > 0 ? 100.0 * s_work / s_cap : 0.0, s_max * 1000 / s_n,
                             g_calls_par, g_calls_small, g_calls_overlap, g_check_ok, g_check_bad);
            if (g_check) {
                char b[700]; int n = 0;
                for (unsigned o = 0; o < PSTRIDE && n < 600; ++o) if (g_diff_at[o] || g_sdiff_at[o]) n += sprintf(b + n, " %02X:%u/%u", o, g_diff_at[o], g_sdiff_at[o]);
                b[n] = 0;
                logf_("par/264: check: serial repeat ok %ld / differs %ld; differing bytes by record offset (parallel/serial-repeat):%s", g_serial_ok, g_serial_bad, n ? b : " none");
            }
            s_ser = s_par = s_parts = s_pieces = s_work = s_cap = s_max = 0; s_n = 0; s_log = now;
        }
    }
    return q->ret;
}

// replaces `call 1E2660` in 1DE9A0: [ret][12 args] on the stack, ecx = this; the stage pops its own arguments
static __declspec(naked) void thunk_stage(void)
{
    __asm {
        pop  eax
        push ecx
        push eax
        call par264_begin
        add  esp, 4
        pop  ecx
        call dword ptr [g_264_stage]
        call par264_flush
        jmp  eax
    }
}

void par_264_report(void)
{
    if (g_calls_par || g_calls_ser || g_calls_busy || g_calls_small || g_calls_overlap)
        logf_("par/264: collision stage calls parallel %ld, small %ld, off %ld, busy-fallback %ld, overlap-fallback %ld; check ok %ld, mismatch %ld",
              g_calls_par, g_calls_small, g_calls_ser, g_calls_busy, g_calls_overlap, g_check_ok, g_check_bad);
}

static int site_is(unsigned char* base, unsigned site, unsigned target)
{
    return base[site] == 0xE8 && site + 5 + *(int*)(base + site + 1) == target;
}
static void retarget(unsigned char* base, unsigned site, void* to)
{
    DWORD old; unsigned char* p = base + site;
    VirtualProtect(p, 5, PAGE_EXECUTE_READWRITE, &old);
    *(int*)(p + 1) = (int)((unsigned char*)to - (p + 5));
    VirtualProtect(p, 5, old, &old); FlushInstructionCache(GetCurrentProcess(), p, 5);
}

// `base` = the core par.c identified by file size + CRC; `dir` = the loader's folder
int par_264_install(unsigned char* base, const char* dir)
{
    static const unsigned char sig_stage[] = { 0x83, 0xEC, 0x20, 0x83, 0x7C, 0x24, 0x30, 0x00, 0x89, 0x0C, 0x24 };
    static const unsigned char sig_pkt[]   = { 0x83, 0xEC, 0x14, 0x56, 0x8B, 0x74, 0x24, 0x20, 0x3B, 0x74, 0x24, 0x24 };
    if (memcmp(base + RVA_STAGE, sig_stage, sizeof(sig_stage)) || memcmp(base + RVA_PKT, sig_pkt, sizeof(sig_pkt)) ||
        !site_is(base, RVA_STAGE_SITE, RVA_STAGE) || !site_is(base, RVA_PKT_SITE, RVA_PKT)) {
        logf_("par/264: code signature mismatch - not hooked"); return 0;
    }
    LARGE_INTEGER f; QueryPerformanceFrequency(&f); g_freq_us = (double)f.QuadPart / 1e6;
    g_pkt = (pkt_fn)(base + RVA_PKT); g_264_stage = base + RVA_STAGE;
    { char e[16]; if (GetEnvironmentVariableA("PXPAR_264UNIT", e, sizeof(e)) > 0) g_unit_override = (unsigned)atoi(e);
                  if (GetEnvironmentVariableA("PXPAR_264CHECK", e, sizeof(e)) > 0) g_check = atoi(e) == 1; }
    { char p[MAX_PATH * 2]; snprintf(p, sizeof(p), "%spar_264_check.txt", dir); if (GetFileAttributesA(p) != INVALID_FILE_ATTRIBUTES) g_check = 1; }   // testing without env access
    retarget(base, RVA_PKT_SITE, (void*)hook_defer);
    retarget(base, RVA_STAGE_SITE, (void*)thunk_stage);
    {   // the convex test's exact pre-check (conv_skip): sub esp,5Ch / fld [1027FB98] / mov edx,[esp+60h]
        static const unsigned char sig_conv[] = { 0x83, 0xEC, 0x5C, 0xD9, 0x05 }, sig_conv2[] = { 0x8B, 0x54, 0x24, 0x60 };   // the constant's address is relocated
        // tested offline against the original (tools/par_264_conv_test.c); for now only with par_264_skip.txt next to the loader
        char p[MAX_PATH * 2]; snprintf(p, sizeof(p), "%spar_264_skip.txt", dir);
        if (GetFileAttributesA(p) == INVALID_FILE_ATTRIBUTES) ;
        else if (!memcmp(base + RVA_CONV, sig_conv, sizeof(sig_conv)) && *(unsigned*)(base + RVA_CONV + 5) == (unsigned)(uintptr_t)(base + 0x27FB98) &&
                 !memcmp(base + RVA_CONV + 9, sig_conv2, sizeof(sig_conv2)) && site_is(base, RVA_CONV_SITE1, RVA_CONV) && site_is(base, RVA_CONV_SITE2, RVA_CONV)) {
            g_conv = base + RVA_CONV; g_conv_k2 = *(const double*)(base + RVA_CONV_K2); g_conv_skip_cfg = 1;
            retarget(base, RVA_CONV_SITE1, (void*)conv_skip); retarget(base, RVA_CONV_SITE2, (void*)conv_skip);
            logf_("par/264: exact convex pre-check installed (core+0x%X, called from core+0x%X and core+0x%X)", RVA_CONV, RVA_CONV_SITE1, RVA_CONV_SITE2);
        } else logf_("par/264: convex test signature mismatch - pre-check not installed");
    }
    logf_("par/264: EXPERIMENTAL collision-stage hook installed (stage core+0x%X, per packet core+0x%X)%s", RVA_STAGE, RVA_PKT, g_check ? ", CHECK MODE" : "");
    return 1;
}
