// par_281_conv.c - exact SSE2 rewrites of two particle-shape tests of the 2.8.1.57 / 2.8.1.58 PhysX cores, the hottest code of the fluid
// collision stage (par_280.c threads that stage):
//   core+0x24CA80  a particle against a convex shape (its planes), rewritten whole;
//   core+0x24BC20  a particle against one triangle of a mesh: the loop that calls it (core+0x24C350) is replaced, and an exact test skips the
//                  triangles where the original writes nothing (99% of them in Darkest of Days); a contact runs the original.
// Both are called tens of millions of times a second in Darkest of Days' benchmark. The originals are x87 code that reads the FPU status word
// after almost every comparison; this is the same computation in SSE2 doubles.
//
// Why it is exact: the game's threads run the x87 unit with 53-bit precision and round-to-nearest (control word 0x027F; checked on every call,
// as is MXCSR - no flush-to-zero, no denormals-are-zero, round-to-nearest - once per piece of threaded work, and anything else runs the
// original). Every input is a float, so
// every x87 intermediate here fits the double range and an SSE2 double operation gives the same bits as the x87 one. The operations are done in
// the original order (only a + b vs b + a differs, which IEEE makes equal), values the original stores in float locals are rounded to float at the
// same points, and the comparisons keep the original's handling of NaN (unordered) and equality. Where the original would write stack memory it
// never initialised (no plane ever updated that local - only with distances beyond +-FLT_MAX or no planes at all), the original runs instead.
//
// loader/par_281_conv_test.c compares both with the core's own functions: recorded game calls and generated ones (for the convex test every output
// byte; for the triangle test, that nothing is skipped that the original would write). Recordings come from the diagnostic build (par_281_rec.c).
//
// Convex test layout (from the core's code):  this+0x20 float R (particle radius).  r: +0x00 float out (time of impact), +0x04 u16 flags (in: bit 1 = skip the
// push-out; out: |= 4 hit or start inside, |= 0x10 / 8 end point pushed out), +0x08 A (start), +0x14 B (end), +0x20 out normal, +0x2C out position.
// Planes: { nx, ny, nz, d } x n.
#include <windows.h>
#include <float.h>
#include <emmintrin.h>
#include <math.h>
#include <string.h>
// a*b+c must stay two rounded operations, as on the x87 (no fused multiply-add, whatever the target)
#if defined(__clang__)
#pragma clang fp contract(off)
#elif defined(_MSC_VER)
#pragma fp_contract(off)
#endif

static __inline double F(const unsigned char* p, int o) { return (double)*(const float*)(p + o); }
// The outputs: a normal (copied from a plane) and a position. Which NaN comes out of an x87 and an SSE2 operation differs when NaNs meet (the
// comparisons do not), and the x87 copies a plane value through a float load and store (an SNaN comes out quiet): so when any of the six would be
// a NaN, the original runs instead.
typedef struct Out { float n[3], p[3]; } Out;
static __inline int isnanf_(float f) { return f != f; }
static __inline int out_ok(Out* o, const float* n, double x, double y, double z)
{
    o->n[0] = n[0]; o->n[1] = n[1]; o->n[2] = n[2]; o->p[0] = (float)x; o->p[1] = (float)y; o->p[2] = (float)z;
    return !(isnanf_(o->n[0]) | isnanf_(o->n[1]) | isnanf_(o->n[2]) | isnanf_(o->p[0]) | isnanf_(o->p[1]) | isnanf_(o->p[2]));
}
static __inline void put(unsigned char* r, const Out* o) { memcpy(r + 0x20, o->n, 12); memcpy(r + 0x2C, o->p, 12); }

// 1: done (r updated exactly as the original would); 0: run the original (r untouched)
static int conv_scalar(const unsigned char* self, unsigned char* r, unsigned n, const float* pl)
{
    const double Ax = F(r, 0x08), Ay = F(r, 0x0C), Az = F(r, 0x10), Bx = F(r, 0x14), By = F(r, 0x18), Bz = F(r, 0x1C);
    const float Rf = *(const float*)(self + 0x20); const double R = Rf;
    const double Dx = (float)(Bx - Ax), Dy = (float)(By - Ay), Dz = (float)(Bz - Az);       // float locals [ebp-34h] [ebp-30h] [ebp-2Ch]
    const double R2 = (float)(R + R);                                                          // [ebp-28h]
    const double K0 = -FLT_MAX, V = 0.0;
    float m4 = -FLT_MAX, m8 = FLT_MAX, m10 = -FLT_MAX, mC = -FLT_MAX;                          // [ebp-4] [ebp-8] [ebp-10h] [ebp-0Ch]
    double U = K0;                                                                              // kept in an x87 register: not rounded to float
    unsigned fl = 0;
    const float *n40 = 0, *n64 = 0, *n58 = 0, *n4c = 0;
    for (unsigned i = 0; i < n; ++i, pl += 4) {
        const double nx = pl[0], ny = pl[1], nz = pl[2], d = pl[3];
        const double dB = ((By * ny + nx * Bx) + Bz * nz) - d;
        const double nxAx = nx * Ax;
        const double s = (Ay * ny + nxAx) + Az * nz;
        const double dA = s - d;
        if (!(dA <= V)) fl |= 8;                                                                // start point outside this plane (or NaN)
        else if (m4 < dA) { m4 = (float)dA; n40 = pl; }
        if (!(R >= dB)) fl |= 1;
        else if (m10 < dB) { m10 = (float)dB; n64 = pl; }
        if (!(R2 >= dB)) fl |= 4;
        else if (dB > V) { if (!(K0 == (double)mC)) fl |= 4; else { mC = (float)dB; n58 = pl; } }
        const double e = (ny * Dy + nx * Dx) + Dz * nz;
        if (V == e) { if (dB > V) fl |= 2; }
        else {
            const double q = (d - s) / e;
            if (e < V) { if (q > U) { U = q; n4c = pl; } }
            else if ((double)m8 > q) m8 = (float)q;                                             // e > 0, or e NaN
        }
    }
    if (!(fl & 8)) {                                                                            // inside every plane at the start
        if (!n40) return 0;
        const double k = R - (double)m4;
        Out o; if (!out_ok(&o, n40, n40[0] * k + Ax, n40[1] * k + Ay, n40[2] * k + Az)) return 0;
        *(unsigned short*)(r + 4) |= 4; *(float*)r = 0.0f; put(r, &o);
        return 1;
    }
    if (V <= U && 1.0 > U && (double)m8 >= U && !(fl & 2)) {                                    // hits a plane at time U
        if (!n4c) return 0;
        const double xr = n4c[0] * R, yr = n4c[1] * R, zr = n4c[2] * R;
        Out o; if (!out_ok(&o, n4c, xr + (Dx * U + Ax), yr + (Dy * U + Ay), zr + (Dz * U + Az))) return 0;
        put(r, &o); *(unsigned short*)(r + 4) |= 4; *(float*)r = (float)U;
        return 1;
    }
    if (r[4] & 2) return 1;
    if ((!(fl & 4) && !n58) || (!(fl & 1) && !n64)) return 0;
    Out o1, o2;
    if (!(fl & 4)) { const double k = R - (double)mC;  if (!out_ok(&o1, n58, n58[0] * k + Bx, n58[1] * k + By, n58[2] * k + Bz)) return 0; }  // pushed out along the one plane it crossed
    if (!(fl & 1)) { const double k = R - (double)m10; if (!out_ok(&o2, n64, n64[0] * k + Bx, n64[1] * k + By, n64[2] * k + Bz)) return 0; } // within R of every plane: along the nearest
    if (!(fl & 4)) { put(r, &o1); *(unsigned short*)(r + 4) |= 0x10; }
    if (!(fl & 1)) { put(r, &o2); *(unsigned short*)(r + 4) |= 8; }
    return 1;
}

// Six planes (every call in Darkest of Days' benchmark: boxes), two planes per SSE2 operation, the same operations in the same order per plane
// as above, so the same values. It only decides whether the call ends without writing anything - the case of nearly every call - and leaves
// everything else to conv_scalar. The running maximum and minimum of the loop above do not depend on the order of the planes here: U is a plain
// maximum (never rounded) and the [ebp-8] minimum always ends as the float rounding of the smallest crossing time (rounding is monotonic), and the
// flag 4 rule "a second plane crossed within 2R" is a count. Returns 1 when nothing would be written, 0 when conv_scalar has to decide.
static __inline __m128d pair(const float* pl, int c) { return _mm_set_pd((double)pl[4 + c], (double)pl[c]); }
static int conv6_no_write(const unsigned char* self, const unsigned char* r, const float* pl)
{
    const double ax = F(r, 0x08), ay = F(r, 0x0C), az = F(r, 0x10), bx = F(r, 0x14), by = F(r, 0x18), bz = F(r, 0x1C);
    const double R = *(const float*)(self + 0x20);
    const __m128d Ax = _mm_set1_pd(ax), Ay = _mm_set1_pd(ay), Az = _mm_set1_pd(az), Bx = _mm_set1_pd(bx), By = _mm_set1_pd(by), Bz = _mm_set1_pd(bz);
    const __m128d Dx = _mm_set1_pd((float)(bx - ax)), Dy = _mm_set1_pd((float)(by - ay)), Dz = _mm_set1_pd((float)(bz - az));
    const __m128d Rv = _mm_set1_pd(R), R2 = _mm_set1_pd((float)(R + R)), zero = _mm_setzero_pd();
    const __m128d K0 = _mm_set1_pd(-FLT_MAX), inf = _mm_set1_pd(HUGE_VAL);
    __m128d out8 = zero, f1 = zero, f4 = zero, f2 = zero, umax = K0, qmin = inf; int cand4 = 0;
    for (int k = 0; k < 3; ++k, pl += 8) {
        const __m128d nx = pair(pl, 0), ny = pair(pl, 1), nz = pair(pl, 2), d = pair(pl, 3);
        const __m128d dB = _mm_sub_pd(_mm_add_pd(_mm_add_pd(_mm_mul_pd(By, ny), _mm_mul_pd(nx, Bx)), _mm_mul_pd(Bz, nz)), d);
        const __m128d s = _mm_add_pd(_mm_add_pd(_mm_mul_pd(Ay, ny), _mm_mul_pd(nx, Ax)), _mm_mul_pd(Az, nz));
        const __m128d dA = _mm_sub_pd(s, d);
        const __m128d e = _mm_add_pd(_mm_add_pd(_mm_mul_pd(ny, Dy), _mm_mul_pd(nx, Dx)), _mm_mul_pd(Dz, nz));
        const __m128d q = _mm_div_pd(_mm_sub_pd(d, s), e);
        out8 = _mm_or_pd(out8, _mm_cmpnle_pd(dA, zero));                                        // !(dA <= 0)
        f1 = _mm_or_pd(f1, _mm_cmpnge_pd(Rv, dB));                                              // !(R >= dB)
        f4 = _mm_or_pd(f4, _mm_cmpnge_pd(R2, dB));                                              // !(2R >= dB)
        { const int m = _mm_movemask_pd(_mm_and_pd(_mm_cmpge_pd(R2, dB), _mm_cmpgt_pd(dB, zero))); cand4 += (m & 1) + (m >> 1); }
        const __m128d e0 = _mm_cmpeq_pd(e, zero), eneg = _mm_cmplt_pd(e, zero), qok = _mm_cmpord_pd(q, q);
        f2 = _mm_or_pd(f2, _mm_and_pd(e0, _mm_cmpgt_pd(dB, zero)));
        const __m128d ua = _mm_and_pd(eneg, qok), mb = _mm_andnot_pd(_mm_or_pd(eneg, e0), qok);   // e < 0: entry time; e > 0 or NaN: exit time
        umax = _mm_max_pd(umax, _mm_or_pd(_mm_and_pd(ua, q), _mm_andnot_pd(ua, K0)));
        qmin = _mm_min_pd(qmin, _mm_or_pd(_mm_and_pd(mb, q), _mm_andnot_pd(mb, inf)));
    }
    if (!_mm_movemask_pd(out8)) return 0;                                                        // starts inside: writes
    const double U = _mm_cvtsd_f64(_mm_max_sd(umax, _mm_unpackhi_pd(umax, umax)));
    const double qm = _mm_cvtsd_f64(_mm_min_sd(qmin, _mm_unpackhi_pd(qmin, qmin)));
    const double m8 = qm < FLT_MAX ? (double)(float)qm : FLT_MAX;
    if (0.0 <= U && 1.0 > U && m8 >= U && !_mm_movemask_pd(f2)) return 0;                        // hits: writes
    if (r[4] & 2) return 1;
    return _mm_movemask_pd(f4) || cand4 >= 2 ? (_mm_movemask_pd(f1) ? 1 : 0) : 0;              // both push-outs ruled out: nothing written
}

// 1: done (r updated exactly as the original would); 0: run the original (r untouched)
int par_281_conv_exact(const unsigned char* self, unsigned char* r, unsigned n, const float* pl)
{
    if (n == 6 && conv6_no_write(self, r, pl)) return 1;
    return conv_scalar(self, r, n, pl);
}

// core+0x24BC20, __thiscall(this, P* p, const float tri[9]), ret 8: a particle against one triangle (vertex v0, edges e1, e2). this+0x20 = the
// particle radius R; p+0x00 flags (bit 1: skip the contact), p+0x70 A (old position), p+0x7C B (new position). It finds the point of the triangle
// nearest B (with the clamped barycentric s, t of the original) and the plane crossing of the path A->B, and only when one of them makes a contact do
// its helpers (core+0x24A000, +0x24A070, +0x24AED0) write into p. In Darkest of Days' benchmark 99.2% of the calls write nothing.
// tri_no_write follows the original's arithmetic step by step up to each of its exits (operands in the same order, every value it keeps in a float
// local rounded to float at the same point, the FLT_MIN floors it puts on a denominator, and its NaN handling in every comparison), and answers 1 only
// where the original returns without calling a helper; everything else (a contact) runs the original. With only a decision to make, which NaN a
// sum produces never matters: every comparison treats them all the same.
static int tri_full(const unsigned char* self, const unsigned char* p, const float* T)
{
    const double r = *(const float*)(self + 0x20);
    const float L1c = (float)(r * r), L18 = (float)((r * r) * 4.0);
    const double Ax = F(p, 0x70), Ay = F(p, 0x74), Az = F(p, 0x78), Bx = F(p, 0x7C), By = F(p, 0x80), Bz = F(p, 0x84);
    const float Dx = (float)(Bx - Ax), Dy = (float)(By - Ay), Dz = (float)(Bz - Az);
    const double v0x = T[0], v0y = T[1], v0z = T[2], e1x = T[3], e1y = T[4], e1z = T[5], e2x = T[6], e2y = T[7], e2z = T[8];
    const double dx = v0x - Bx, dy = v0y - By, dz = v0z - Bz;
    const double a = (e1x * e1x + e1y * e1y) + e1z * e1z;
    const double b = (e1x * e2x + e1y * e2y) + e1z * e2z;
    const double c = (e2x * e2x + e2y * e2y) + e2z * e2z;
    const double d = (e1y * dy + e1x * dx) + e1z * dz;
    const double e = (dy * e2y + dx * e2x) + dz * e2z;
    float L14 = (float)a, L10 = (float)c;
    const float Pc = (float)d, P8 = (float)e;
    const double sn = e * b - d * c;
    const float L54 = (float)(d * b - e * a), L50 = (float)(c * a - b * b);
    const double fmin = FLT_MIN;
    int dl = 0; double s, t;
    if (sn <= 0.0) {                                                  // nearest point on the edge s = 0
        double cc = c; if (fmin > cc) { cc = fmin; L10 = FLT_MIN; }
        s = 0.0; t = -((double)P8 / cc);
    } else {
        const double tn = L54;
        if (tn <= 0.0) {                                              // on the edge t = 0
            double aa = a; if (fmin > aa) { aa = fmin; L14 = FLT_MIN; }
            s = -((double)Pc / aa); t = 0.0;
        } else if ((double)L50 < tn + sn) {                           // on the edge s + t = 1
            double den = ((a + c) - b) - b; if (fmin > den) den = fmin;
            s = (((c + (double)P8) - b) - (double)Pc) / den; t = 1.0 - s;
        } else {                                                      // inside
            double D = L50; if (fmin > D) D = fmin;
            const double inv = 1.0 / D;
            s = sn * inv; t = inv * (double)L54; dl = 1;
        }
    }
    if (s < 0.0) s = 0.0;
    if (t < 0.0) t = 0.0;
    if (!(s < 1.0)) s = 1.0;
    if (!(t < 1.0)) t = 1.0;
    const float L6c = (float)(e1y * s);
    const double X1 = e1x * s + v0x, Z1 = s * e1z + v0z;
    const float Y1 = (float)((double)L6c + v0y);
    const double Xc = t * e2x + X1, Yc = t * e2y + (double)Y1, Zc = t * e2z + Z1;
    const double ux = Bx - Xc, uy = By - Yc, uz = Bz - Zc;
    const float uyF = (float)uy, uzF = (float)uz;
    const float d2 = (float)((ux * ux + uy * uy) + uz * uz);
    const double nx = e1y * e2z - e1z * e2y, ny = e1z * e2x - e1x * e2z, nz = e1x * e2y - e1y * e2x;
    int Fl = ((ux * nx + ny * (double)uyF) + nz * (double)uzF) >= 0.0;  // B on the front side
    int G = dl && (double)d2 < (double)L18 && Fl;
    Fl = Fl && (double)L1c > (double)d2;                              // and within R of the triangle
    if (Fl || G) return (p[0] & 2) ? 1 : 0;                           // a contact, unless bit 1 says skip (then the original returns)
    // the path A->B against the triangle's plane
    const float numF = (float)(((v0y - Ay) * ny + (v0x - Ax) * nx) + (v0z - Az) * nz);
    const double den = (nx * (double)Dx + ny * (double)Dy) + nz * (double)Dz, nf = numF;
    if (!(nf < 0.0 || nf != nf)) return 1;
    if (!(nf > den || nf != nf || den != den)) return 1;
    const double q = nf / den;
    const double Ix = (double)Dx * q + Ax;
    const float IyF = (float)((double)(float)((double)Dy * q) + Ay), IzF = (float)(q * (double)Dz + Az);
    const double hx = v0x - Ix;
    const float hxF = (float)hx, hyF = (float)(v0y - (double)IyF), hzF = (float)(v0z - (double)IzF);
    const double u2 = ((double)hyF * e2y + (double)hxF * e2x) + (double)hzF * e2z;
    const float u1F = (float)((hx * e1x + e1y * (double)hyF) + e1z * (double)hzF), u2F = (float)u2;
    const double sn2 = u2 * b - (double)u1F * (double)L10;
    const float tn2F = (float)(b * (double)u1F - (double)u2F * (double)L14);
    const double eps = (double)L50 * (double)1e-4f;
    if (!(-eps <= sn2)) return 1;
    if (!((double)tn2F >= -eps)) return 1;
    if (!(eps + (double)L50 >= sn2 + (double)tn2F)) return 1;
    return 0;                                                         // the crossing is inside the triangle: a contact
}

// The fast path, for the ~99% of candidate triangles that are not near the particle at all.
// (1) The nearest point C the original computes is v0 + s*e1 + t*e2 with s and t clamped to [0, 1] (a NaN s or t becomes 1), so in exact arithmetic it
// lies in the box of the parallelogram v0, v0+e1, v0+e2, v0+e1+e2; the original's roundings (two to float on the y axis, the rest in double) move it
// by less than 3 * 2^-24 * (|v0| + |e1| + |e2|) on an axis. If on some axis B is further than 2R from that box by more than a margin m of 1e-6 times
// the size of the values on that axis (a hundred times that error), the original's squared distance d2 (rounded to float last) is >= float(4 R^2),
// which is its L18, and >= its L1c = float(R^2): neither contact on the nearest point can happen (both need d2 below one of them), whatever the
// flags. (2) The original then goes on to the plane crossing of A->B; its first two tests (no division) are computed here exactly as in tri_full, and
// only when the path does cross the plane does tri_full decide. All inputs must be finite and below 1e30 (so no product or sum overflows or makes a
// NaN), and R in [0, 1e30); anything else goes to tri_full.
#ifdef PAR_281_CONV_TEST
static unsigned long long g_tri_fast;
#endif
static __inline int fin(double x) { return x > -1e30 && x < 1e30; }
static int tri_no_write(const unsigned char* self, const unsigned char* p, const float* T)
{
    const double R = *(const float*)(self + 0x20);
    const double A[3] = { F(p, 0x70), F(p, 0x74), F(p, 0x78) }, B[3] = { F(p, 0x7C), F(p, 0x80), F(p, 0x84) };
    if (!(R >= 0.0 && R < 1e30)) return tri_full(self, p, T);
    int ok = 1, away = 0;
    for (int k = 0; k < 3; ++k) {
        const double v = T[k], e = T[3 + k], f = T[6 + k];
        ok &= fin(v) & fin(e) & fin(f) & fin(A[k]) & fin(B[k]);
        const double c1 = v + e, c2 = v + f, c3 = c1 + f;
        const double l1 = v < c1 ? v : c1, l2 = c2 < c3 ? c2 : c3, h1 = v > c1 ? v : c1, h2 = c2 > c3 ? c2 : c3;
        const double lo = l1 < l2 ? l1 : l2, hi = h1 > h2 ? h1 : h2;           // (a NaN input is caught by ok)
        const double m = 1e-6 * (fabs(v) + fabs(e) + fabs(f) + fabs(B[k])) + 1e-37, w = 2.0 * R * (1.0 + 1e-6);
        away |= (B[k] - w > hi + m) | (B[k] + w < lo - m);
    }
    if (!ok || !away) return tri_full(self, p, T);
#ifdef PAR_281_CONV_TEST
    ++g_tri_fast;
#endif
    // the original's plane-crossing tests, as in tri_full
    const double e1x = T[3], e1y = T[4], e1z = T[5], e2x = T[6], e2y = T[7], e2z = T[8];
    const double nx = e1y * e2z - e1z * e2y, ny = e1z * e2x - e1x * e2z, nz = e1x * e2y - e1y * e2x;
    const float Dx = (float)(B[0] - A[0]), Dy = (float)(B[1] - A[1]), Dz = (float)(B[2] - A[2]);
    const float numF = (float)((((double)T[1] - A[1]) * ny + ((double)T[0] - A[0]) * nx) + ((double)T[2] - A[2]) * nz);
    const double den = (nx * (double)Dx + ny * (double)Dy) + nz * (double)Dz, nf = numF;
    if (!(nf < 0.0 || nf != nf)) return 1;
    if (!(nf > den || nf != nf || den != den)) return 1;
    return tri_full(self, p, T);
}

// the x87 and SSE modes the rewrite is exact for: 53-bit precision, round to nearest, all exceptions masked; MXCSR round to nearest, no FTZ/DAZ,
// all exceptions masked (the sticky flags do not matter). Reading MXCSR waits for every SSE operation in flight - about 10 ns a call in the game,
// as much as a third of the rewrite itself - so inside a piece of par_280's threaded collision work it is read once, when the piece starts
// (par_281_conv_piece): nothing the core runs there leaves MXCSR changed (its only ldmxcsr are in the C runtime's floating-point control
// functions, which restore it). The x87 control word is cheap to read and is still checked on every call.
static __inline int cw_ok(void)  { unsigned short cw; __asm { fnstcw cw } return (cw & 0x0F3F) == 0x023F; }
static __inline int csr_ok(void) { return (_mm_getcsr() & 0xFFC0) == 0x1F80; }
static __inline int modes_ok(void) { return cw_ok() && csr_ok(); }

#ifndef PAR_281_CONV_TEST
#include "par_ctl.h"
extern void logf_(const char* fmt, ...);
#define RVA_CONV   0x24CA80
#define RVA_CSITE1 0x24CA5F
#define RVA_CSITE2 0x24CF45
typedef void (__fastcall *conv_fn)(void* self, void* edx, unsigned char* r, unsigned n, const float* plane);
static conv_fn g_conv;
static volatile LONG g_conv_fallback;
static __declspec(thread) int t_piece_ok;     // inside a par_280 piece, with MXCSR checked and the rewrite enabled when it started

// par_280.c, around each piece of the threaded collision stage: on = 1 before it, 0 after
void par_281_conv_piece(int on)
{
    t_piece_ok = on && g_conv && g_ctl->enabled && csr_ok();     // the triangle loop is only installed with the convex test
}

// core+0x24C350, __thiscall(this, P* p, List* l), ret 8: { const float* tri; unsigned n; } -> core+0x24BC20 for each of the n triangles (0x24 bytes
// apart) in order. Called from core+0x24BA5C. Replaced as a whole, so that the FPU mode is checked once per particle and mesh, not per triangle; a
// triangle that makes a contact runs the original, which writes into p before the next triangle is looked at, exactly as in the original loop.
#define RVA_TRILOOP 0x24C350
#define RVA_TRI     0x24BC20
#define RVA_TSITE   0x24BA5C
typedef void (__fastcall *tri_fn)(void* self, void* edx, unsigned char* p, const float* tri);
typedef struct TriList { const unsigned char* tri; unsigned n; } TriList;
static tri_fn g_tri;
static volatile LONG g_tri_fallback;
static void __fastcall hook_triloop(void* self, void* edx, unsigned char* p, const TriList* l)
{
    const int ok = t_piece_ok ? cw_ok() : g_ctl->enabled && modes_ok();
    if (!ok) InterlockedIncrement(&g_tri_fallback);
    for (unsigned i = 0; i < l->n; ++i) {
        const float* tri = (const float*)(l->tri + 0x24 * i);
        if (ok && tri_no_write((const unsigned char*)self, p, tri)) continue;
        g_tri(self, edx, p, tri);
    }
}

static void __fastcall hook_conv(void* self, void* edx, unsigned char* r, unsigned n, const float* plane)
{
    if ((t_piece_ok ? cw_ok() : g_ctl->enabled && modes_ok()) && par_281_conv_exact((const unsigned char*)self, r, n, plane)) return;
    InterlockedIncrement(&g_conv_fallback);
    g_conv(self, edx, r, n, plane);
}

static int site_ok(const unsigned char* base, unsigned site, unsigned target)
{
    return base[site] == 0xE8 && site + 5 + *(const int*)(base + site + 1) == target;
}
static void retarget_site(unsigned char* base, unsigned site, void* to)
{
    DWORD old; unsigned char* p = base + site;
    VirtualProtect(p, 5, PAGE_EXECUTE_READWRITE, &old);
    *(int*)(p + 1) = (int)((unsigned char*)to - (p + 5));
    VirtualProtect(p, 5, old, &old); FlushInstructionCache(GetCurrentProcess(), p, 5);
}

// The caller has checked the core's size and CRC32 (2.8.1.57 or 2.8.1.58). Checked again here: the function's opening (with the two constants it
// loads, -FLT_MAX and FLT_MAX), its loop step and end, and both call sites.
int par_281_conv_check(const unsigned char* base)
{
    static const unsigned char head[] = { 0x55, 0x8B, 0xEC, 0x83, 0xEC, 0x64, 0xD9, 0x05 };                     // push ebp / mov ebp,esp / sub esp,64h / fld [K0]
    static const unsigned char loop[] = { 0x83, 0xC6, 0x10, 0x49, 0x0F, 0x85, 0x9B, 0xFE, 0xFF, 0xFF };         // add esi,10h / dec ecx / jne loop
    static const unsigned char tail[] = { 0x66, 0x83, 0x4A, 0x04, 0x08, 0x5F, 0x5B, 0x8B, 0xE5, 0x5D, 0xC2, 0x0C, 0x00 };  // or [edx+4],8 / pop / ret 0Ch
    if (memcmp(base + RVA_CONV, head, sizeof head) || memcmp(base + RVA_CONV + 0x1F3, loop, sizeof loop) || memcmp(base + RVA_CONV + 0x373, tail, sizeof tail)) return 0;
    const float* k0 = *(const float* const*)(base + RVA_CONV + 8); const float* k1 = *(const float* const*)(base + RVA_CONV + 0x1A);
    if ((const unsigned char*)k0 != base + 0x2F0610 || (const unsigned char*)k1 != base + 0x2F0614 || *k0 != -FLT_MAX || *k1 != FLT_MAX) return 0;
    return site_ok(base, RVA_CSITE1, RVA_CONV) && site_ok(base, RVA_CSITE2, RVA_CONV);
}

void par_281_conv_report(void)
{
    if (g_conv) logf_("par/281conv: %ld calls ran the original (other FPU modes, Off, or a case the original fills from uninitialised memory)", g_conv_fallback);
    if (g_tri) logf_("par/281conv: triangle lists checked by the original alone: %ld (other FPU modes or Off)", g_tri_fallback);
}

// core+0x24C350 (the loop, all of it) and the opening of core+0x24BC20, the constants it loads (through the instructions' own pointers, the read-only
// data sits elsewhere in 2.8.1.58) and the one caller of the loop
static int tri_check(const unsigned char* base)
{
    static const unsigned char loop[] = { 0x55, 0x8B, 0xEC, 0x51, 0x56, 0x57, 0x8B, 0x7D, 0x0C, 0x33, 0xF6, 0x89, 0x4D, 0xFC, 0x39, 0x77, 0x04, 0x76, 0x1E,
        0x53, 0x33, 0xDB, 0x8B, 0x07, 0x8B, 0x4D, 0x08, 0x03, 0xC3, 0x50, 0x51, 0x8B, 0x4D, 0xFC, 0xE8, 0xA9, 0xF8, 0xFF, 0xFF, 0x46, 0x83, 0xC3, 0x24,
        0x3B, 0x77, 0x04, 0x72, 0xE6, 0x5B, 0x5F, 0x5E, 0x8B, 0xE5, 0x5D, 0xC2, 0x08, 0x00 };
    static const unsigned char head[] = { 0x55, 0x8B, 0xEC, 0x83, 0xEC, 0x70, 0xD9, 0x41, 0x20, 0x53, 0xDC, 0xC8, 0x56, 0x8B, 0x75, 0x0C };
    static const struct { unsigned at; float v; } k[] = { { 0x24BC37, 4.0f }, { 0x24BD3D, FLT_MIN }, { 0x24BD89, FLT_MIN }, { 0x24BDDF, FLT_MIN },
        { 0x24BE0E, FLT_MIN }, { 0x24C21A, 1e-4f } };
    if (memcmp(base + RVA_TRILOOP, loop, sizeof loop) || memcmp(base + RVA_TRI, head, sizeof head)) return 0;
    for (int i = 0; i < 6; ++i) {
        const unsigned char* in = base + k[i].at;
        if (!((in[0] == 0xD8 && in[1] == 0x0D) || (in[0] == 0xD9 && in[1] == 0x05))) return 0;          // fmul / fld DWORD PTR [abs]
        if (*(const float* const*)(in + 2) == NULL || **(const float* const*)(in + 2) != k[i].v) return 0;
    }
    return site_ok(base, RVA_TSITE, RVA_TRILOOP);
}

int par_281_conv_install(unsigned char* base)
{
    if (!par_281_conv_check(base)) { logf_("par/281conv: code signature mismatch - particle-convex test left as it is"); return 0; }
    g_conv = (conv_fn)(base + RVA_CONV);
    retarget_site(base, RVA_CSITE1, (void*)hook_conv);
    retarget_site(base, RVA_CSITE2, (void*)hook_conv);
    logf_("par/281conv: particle-convex test at core+0x%X replaced by an exact SSE2 version (callers core+0x%X and +0x%X); Off uses the original",
          RVA_CONV, RVA_CSITE1, RVA_CSITE2);
    if (tri_check(base)) {
        g_tri = (tri_fn)(base + RVA_TRI);
        retarget_site(base, RVA_TSITE, (void*)hook_triloop);
        logf_("par/281conv: particle-triangle loop at core+0x%X: an exact SSE2 test skips the triangles where the original writes nothing; contacts and Off use the original", RVA_TRILOOP);
    } else logf_("par/281conv: code signature mismatch at core+0x%X - particle-triangle test left as it is", RVA_TRILOOP);
    return 1;
}
#endif

