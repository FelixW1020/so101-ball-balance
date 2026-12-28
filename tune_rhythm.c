// A quick pretend arm for rhythm.c: thousands of balls a minute, everything drawn anew for each (tune_rhythm.py). The slower, more complete one is try_bounce.py.
#include "rhythm.c"
#include <stdio.h>
#define R (3.14159265358979 / 180)
#define PI 3.14159265358979
typedef struct { unsigned long long s; } Dice;
static double u(Dice *g) { g->s ^= g->s << 13; g->s ^= g->s >> 7; g->s ^= g->s << 17; return (g->s >> 11) * (1.0 / 9007199254740992.0); }
static double between(Dice *g, double a, double b) { return a + (b - a) * u(g); }
static double normal(Dice *g) { return sqrt(-2 * log(u(g) + 1e-12)) * cos(2 * PI * u(g)); }
enum { e0_, e1_, dull_, dull1_, en_, slip_, spread_, kick_, dome_, d0_, d1_, off_, tick_, secs_, lean_, ex_, ev_, evz_, fx_, fv_, fvz_, stiff_, sroll_, home_, late_, mt_, camj_, notice_, estk_, low_, warm_, row_,      // the world
       start_, A_, f_, land_, lsd_,                                                                                                                                                                          // how the ball comes
       kp_, kv_, ki_, aim_, most_, hop_, wmin_, wmax_, wT_, gv_, nmax_, ath_, aw_, ae_, et_, avq_, vq_, aq_, au_, aa_, hpred_, freeze_, calm_, tv_, isg_, rest_, room_, dw_, df_, soft_, jump_, NPAR };                 // the program
static Play drawn(Dice *g, const double *P) { double s = P[spread_]; if (u(g) < P[slip_]) return (Play){470 * exp(.05 * s * normal(g)), 600 * exp(.12 * s * normal(g)), 580 * exp(.08 * s * normal(g)), 140 * exp(.1 * s * normal(g)), 3.15 * exp(.12 * s * normal(g)), 120 * exp(.1 * s * normal(g)), 2.5 * exp(.2 * s * normal(g))};
    return (Play){570 * exp(.05 * s * normal(g)), 710 * exp(.1 * s * normal(g)), 1050 * exp(.15 * s * normal(g)), 100 * exp(.3 * s * normal(g)), 4.0 * exp(.2 * s * normal(g)), 0, 1}; }

int one(const double *P, unsigned long long seed, double *out, double *tr, int ntr) {
    Dice g = {seed * 2654435761ULL + 88172645463325252ULL}; for (int i = 0; i < 10; i++) u(&g); const double h = .001; double stf = P[stiff_], sr = P[sroll_], tick = P[tick_];
    double e0 = between(&g, P[e0_], P[e1_]), dull = between(&g, P[dull_], P[dull1_]), share = .98 + .03 * P[spread_] * normal(&g); Play W = drawn(&g, P); Hand X = {0, 0, 0};
    Motor F = {.0262 / stf * between(&g, .9, 1.1), .695 / stf * between(&g, .8, 1.2), between(&g, -1.7, 1.0) * P[home_], 14.28 * between(&g, .9, 1.1), .1006, .2358 * between(&g, .8, 1.2), 1.063, .469, 1, 7}, Q = {.0543 / sr * between(&g, .9, 1.1), .457 / sr * between(&g, .8, 1.2), between(&g, -.7, .8) * P[home_], 0, 0, 0, 0, 0, 0, 7}; double lagr = .0543 / sr, rubr = .457 / sr;
    static __thread Plan p; memset(&p, 0, sizeof p); p.w = (Weights){P[ath_], P[aw_], P[ae_], P[vq_], P[et_], P[au_], P[aa_], P[hpred_], P[freeze_], P[calm_], P[avq_], P[isg_], P[rest_], P[soft_], P[aq_], P[tv_], P[jump_], P[room_]}; p.hands = P[dw_] > 0 ? 5 : 1; p.M = (Motor){.0262 / stf, .695 / stf, 0, 14.28, .1006, .2358, 1.063, .469, 1, 7}; p.lag = p.M.lag; p.rub = p.M.rub; p.aw = 14.28; p.az = .1006; p.as = .2358; p.ae = 1.063;
    Play N = P[estk_] >= 0 ? (Play){W.kn * exp(P[estk_] * normal(&g)), W.kp * exp(2 * P[estk_] * normal(&g)), W.F * exp(2.5 * P[estk_] * normal(&g)), W.k2 * exp(3 * P[estk_] * normal(&g)), W.c * exp(3 * P[estk_] * normal(&g)), W.x, W.sl} : (Play){569, 702, 1031, 105, 4.2, 0, 1};
    for (int k = 0; k < HANDS; k++) p.S[k] = N; p.S[1].kn *= 1 + 2 * P[dw_]; p.S[1].kp *= 1 + 2 * P[dw_]; p.S[2].kn *= 1 - 2 * P[dw_]; p.S[2].kp *= 1 - 2 * P[dw_]; p.S[3].F *= 1 + P[df_]; p.S[4].F *= 1 - P[df_]; begin(&p, 0);
    Aim a = {P[kp_], P[kv_], P[aim_], P[most_], P[hop_], P[wmin_], P[wmax_], P[wT_], P[gv_], (int)P[nmax_], .5 * (P[e0_] + P[e1_]), .5 * (P[dull_] + P[dull1_]), 22, P[dome_], 0, 0};
    double le = P[lean_] * normal(&g), lr = P[lean_] * normal(&g), grip = between(&g, .4, .7), r0 = P[off_] * sqrt(u(&g)), an = between(&g, 0, 2 * PI), x = r0 * cos(an), y = r0 * sin(an), z = between(&g, P[d0_], P[d1_]), vx = 2 * normal(&g), vy = 2 * normal(&g), vz = 0, sx = 0, sy = 0, fall = sqrt(2 * z / 981), Om = 2 * PI * P[f_];
    int swing = P[start_] > 0; double tdrop = swing ? P[warm_] + between(&g, 0, 1 / P[f_]) : 1.0; if (swing && P[lsd_] >= 0) { double tw = (P[land_] + P[lsd_] * normal(&g)) * R / Om, ph = remainder(Om * (P[warm_] + fall), 2 * PI) / Om; tdrop = P[warm_] + remainder(tw - ph, 1 / P[f_]) + 1 / P[f_]; }
    double t = 0, next = 0, tend = tdrop + P[secs_], tfl = 1e9, E[6] = {0}, Fl[6] = {0}, rb0 = 0, rb1 = 0, rt0 = 0, rt1 = .1, goalf = 0, goalr = 0, sumr = 0, want[2] = {0}, wantt = 0, wantw = 0, T0 = .15, hs = 0, t10 = -1, before = 0, camj = P[camj_] * normal(&g), enc0 = 0; int hits = 0, best = 0, row = 0, why = 0, hn = 0, quit = 0, known = 0, fresh = 1; double angle = 0, speed = 0;
    while (t < tend) {
        if (t >= next) {
            double enc = floor((F.q + F.a) / .0879 + .5) * .0879, tt[HITS], tl[HITS], up[HITS], th[HITS], tv[HITS], at[2]; int nh = 0; if (t > 0) seen(&p, enc, t - before); before = t; next += tick; (void)enc0;
            if (known) {
                double age = t - tfl, sc = age < P[late_] ? 1 : 1 / (1 + pow((age - P[late_]) / P[mt_], 2)), b[6] = {x + Fl[0] + E[0] * sc, vx + Fl[3] + E[3] * sc, y + Fl[1] + E[1] * sc, vy + Fl[4] + E[4] * sc, z + E[2] * sc, vz + Fl[5] + E[5] * sc}, roll; nh = aims(&a, b, fresh ? 0 : T0, tt, tl, up, &roll, at); if (fresh) { T0 = tt[0]; fresh = 0; } tt[0] = fmax(.002, tt[0] + camj);
                if (!swing && !hits) { tl[0] = 0; up[0] = 0; }
                want[0] = tl[0] + a.dome * at[0]; want[1] = roll + a.dome * at[1]; wantt = t + tt[0]; wantw = up[0]; for (int i = 0; i < nh; i++) { th[i] = tl[i]; tv[i] = -up[i] / (22 + (i ? 0 : at[0])) / R; }
                double m = (t - rt0) / (rt1 - rt0); m = m > 1 ? 1 : m; rb0 += (rb1 - rb0) * m * m * m * (10 - 15 * m + 6 * m * m); rb1 = roll; rt0 = t; rt1 = t + fmax(tt[0] - .01, .05);
            } else if (swing) { double q = 1 / P[f_] - fmod(t, 1 / P[f_]), grow = fmin(t / 1.2, 1); if (q < .03) q += 1 / P[f_]; nh = (int)P[nmax_]; for (int k = 0; k < nh; k++) { tt[k] = q + k / P[f_]; th[k] = 0; tv[k] = -P[A_] * Om * grow / 22 / R; } }
            goalf = plan(&p, nh, tt, th, tv, 0, tick); goalf = floor(fmin(fmax(goalf, -P[room_]), P[room_]) / .0879 + .5) * .0879;
            { double D = rt1 - rt0, n = (t + .006 - rt0) / D; n = n > 1 ? 1 : n; double s = n * n * n * (10 - 15 * n + 6 * n * n), sv = n < 1 ? 30 * n * n * (1 - 2 * n + n * n) / D : 0, rb = rb0 + (rb1 - rb0) * s, rv = (rb1 - rb0) * sv; sumr += tick * .8 * (rb - Q.q) * (fabs(rv) < 5); goalr = floor((rb + lagr * rv + rubr * tanh(rv / 4) + sumr) / .0879 + .5) * .0879; }
        }
        double q = motor(&F, goalf, h), v = F.v + F.va; motor(&Q, goalr, h); hand(&X, &W, q, v, h); angle = q - share * (q - X.p); speed = v - share * (v - X.v); t += h; double zp = -22 * angle * R - x * (angle + le) * R - y * (Q.q + lr) * R;
        if (t < tdrop) { if (z < zp + 2) z = zp + 2; if (t + h >= tdrop) { E[0] = P[ex_] * normal(&g); E[1] = P[ex_] * normal(&g); E[2] = .2 * normal(&g); E[3] = P[ev_] * normal(&g); E[4] = P[ev_] * normal(&g); E[5] = P[evz_] * normal(&g); } }
        else {
            x += vx * h; y += vy * h; z += vz * h; vz -= 981 * h; if (!known && t > tdrop + P[notice_]) { known = 1; tfl = t; }
            if (z < zp) {
                double w = -(22 + x) * speed * R - y * Q.v * R, vr = w - vz;
                if (vr > 0) {
                    double e = e0 - dull * (vr - 100) + P[en_] * normal(&g), tp = (angle + le + P[dome_] * x) * R, rp = (Q.q + lr + P[dome_] * y) * R, tx = tp + P[kick_] * R * normal(&g), ty = rp + P[kick_] * R * normal(&g); e = e < .3 ? .3 : e > .9 ? .9 : e; if ((x / 7) * (x / 7) + (y / 7.2) * (y / 7.2) > 1) { why = 1; break; }
                    hits++; double q = vx + vr * tx, n = (1 - grip) * q + grip * sx + e * vr * tx; sx += 1.5 * grip * (q - sx); vx = n; q = vy + vr * ty; n = (1 - grip) * q + grip * sy + e * vr * ty; sy += 1.5 * grip * (q - sy); vy = n; vz = w + e * vr; double hh = vz > 0 ? vz * vz / 2 / 981 : 0;
                    if (tr && hits <= ntr) { double *o = tr + 12 * (hits - 1); o[0] = t - tdrop; o[1] = x; o[2] = y; o[3] = hh; o[4] = F.q + F.a - p.enc; o[5] = tp / R; o[6] = want[0]; o[7] = 1000 * (t - wantt); o[8] = w; o[9] = wantw; o[10] = p.rl; o[11] = rp / R - want[1]; }
                    if (known) { a.e += .3 * (e + a.dull * (vr - 100) - a.e); a.gx += P[ki_] * (x - P[aim_]); a.gy += P[ki_] * y; }
                    if (hh >= P[low_]) { if (++row > best) best = row; hs += hh; hn++; if (row == 10 && t10 < 0) t10 = t - tdrop; if (row >= P[row_]) break; } else row = 0; if (hh < .7) { if (++quit > 3) { why = 2; break; } } else quit = 0;
                    fresh = 1; tfl = t; Fl[0] = P[fx_] * normal(&g); Fl[1] = P[fx_] * normal(&g); Fl[3] = P[fv_] * normal(&g); Fl[4] = P[fv_] * normal(&g); Fl[5] = P[fvz_] * normal(&g); E[0] = P[ex_] * normal(&g); E[1] = P[ex_] * normal(&g); E[2] = .2 * normal(&g); E[3] = P[ev_] * normal(&g); E[4] = P[ev_] * normal(&g); E[5] = P[evz_] * normal(&g);
                }
                z = zp + 1e-3;
            }
            if (z < -9) { why = 1; break; }
        }
        if (!isfinite(angle) || fabs(angle) > 25) { why = 4; break; }
    }
    out[0] = best; out[1] = why; out[2] = hn ? hs / hn : 0; out[3] = t10; out[4] = hits; return hits;
}
void many(const double *P, int n, unsigned long long s0, double *out) { for (int i = 0; i < n; i++) one(P, s0 + i, out + 5 * i, 0, 0); }
int npar(void) { return NPAR; }
