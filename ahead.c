// Tries goal sequences for wrist flex on the wrist model (wrist_model.py) together with the ball, several hits ahead. Called by ahead.py. Units: s, cm, deg; tilts of the ball's part in rad.
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifndef NG
#define NG 9                    // goals in a sequence: G0 until t1, G1 until t2, ...
#endif
#define NP (2 * NG - 1)         // G0, t1, G1, t2, G2, ...
typedef struct {
    double cap, lag, rub, home, f, z, share, extra, slip, stick;                                     // the wrist
    double pl, w, q, v, a, va, sl, g, late[8];                                                       // where it is: the motor's own path, the joint, the arm behind it, the goal sent last, goals under way
    double bx, bvx, bs, bz, bvz, y, roll;                                                            // the ball; how far to the left it lands and the tilt that way, rad
    double reach, f0, lean, dome, e0, dull, grip;                                                    // the paddle
    double step, lo, hi, want, aim, h, tmax;                                                         // limits: deg a second for the goal, lowest, highest; wanted speed after a hit, wanted place, step of the sums, how long
    double wv, wup, wx, wvx, weff, wtilt, tick, doubt, hf, hz, hshare, hp, hv, wlow; int hits, nlate;                                           // weights
} S;
static const double R = 3.14159265358979 / 180, GR = 981.0;

// one sequence -> cost. out: for each hit time, flex, paddle's speed up, ball's speed after, place, tilt deg
double run(const S *s, const double *p, double *out) {
    double pl = s->pl, w = s->w, q = s->q, v = s->v, a = s->a, va = s->va, sl = s->sl, g = s->g, h = s->h, m = s->cap * h, late[8], c = 0; int nl = s->nlate, k = 0, n = 0, moved = v != 0; memcpy(late, s->late, sizeof late);
    double x = s->bx, vx = s->bvx, sp = s->bs, z = s->bz, vz = s->bvz, per = s->step * h, last = -1, hp = s->hp, hv = s->hv; int N = (int)(s->tmax / h);
    for (int i = 1; i <= N; i++) {
        double t = (i - 1) * h, tq = s->tick > 0 ? floor(t / s->tick + 1e-6) * s->tick + s->tick / 2 : t; while (k < NG - 1 && tq >= p[2 * k + 1]) k++;      // goals are sent once a tick
        double to = p[2 * k]; to = to < s->lo ? s->lo : to > s->hi ? s->hi : to; double dg = to - g; g += dg > per ? per : dg < -per ? -per : dg;
        double u = late[0]; for (int j = 0; j + 1 < nl; j++) late[j] = late[j + 1]; late[nl - 1] = g;
        double d = u - pl, ad = fabs(d), aw = fabs(w);
        if (d * w < 0 || w * w >= 2 * s->cap * ad) w = aw <= m ? 0 : w - copysign(m, w); else w += copysign(m < ad / h ? m : ad / h, d);
        pl += w * h; double pull = pl - q + s->home, hold = moved ? s->rub : s->rub * s->stick, nv = fabs(pull) <= hold ? 0 : (pull - copysign(s->rub, pull)) / s->lag, je = (nv - v) / h; v = nv; moved = v != 0; q += v * h;
        va += h * (-s->f * s->f * (a + s->extra * (a - sl)) - 2 * s->z * s->f * va - s->share * je); a += h * va; if (sl < a - s->slip) sl = a - s->slip; if (sl > a + s->slip) sl = a + s->slip;
        x += vx * h; z += vz * h - GR * h * h / 2; vz -= GR * h;
        double f = q + a, fv = v + va;
        if (s->hshare > 0) { hv += h * (s->hf * s->hf * (f - hp) + 2 * s->hz * s->hf * (fv - hv)); hp += h * hv; f -= s->hshare * (f - hp); fv -= s->hshare * (fv - hv); }      // the hand gives way
        double P = f * R + s->lean + s->dome * x, zp = -s->reach * (f - s->f0) * R - x * P - s->y * s->roll;
        if (z < zp && t - last > .02) {
            double wp = -(s->reach + x) * fv * R, vr = wp - vz; if (vr <= 0) { z = zp; continue; }
            double e = s->e0 - s->dull * (vr - 100); e = e < .3 ? .3 : e > .95 ? .95 : e; double kx = (1 + e - s->grip) * vr, nx = (1 - s->grip) * vx + s->grip * sp + kx * P; sp = 1.5 * s->grip * vx + (1 - 1.5 * s->grip) * sp + 1.5 * s->grip * vr * P; vx = nx;
            z = zp; vz = wp + e * vr; last = t; double T = 2 * vz / GR, sh = vz - s->want, nxt = x + vx * T; if (T < 0) T = 0;
            if (out) { double *o = out + 6 * n; o[0] = i * h; o[1] = f; o[2] = wp; o[3] = vz; o[4] = x; o[5] = P / R; }
            n++; double wt = n == 1 ? 1.0 : n == 2 ? .8 : .7;
            c += wt * (sh < 0 ? s->wv : s->wup) * sh * sh + wt * s->wx * (nxt - s->aim) * (nxt - s->aim) + wt * s->wvx * vx * vx + s->wtilt * P * P / R / R;
            { double lack = .85 * s->want - vz; if (lack > 0) c += wt * s->wlow * lack * lack; }      // low hops come too quickly for the wrist: hard to get out of
            if (vz < 25) return c + 60.0 * (s->hits - n) + 1;
            if (n >= s->hits) break;
        }
    }
    if (n < s->hits && n == 0) c += 100;
    for (int j = 1; j < NG; j++) c += s->weff * (p[2 * j] - p[2 * j - 2]) * (p[2 * j] - p[2 * j - 2]) * (p[2 * j - 1] < s->tmax);
    return c;
}

// the same with the ball `doubt` cm higher and lower than believed: a plan has to be good for both
static double both(const S *s, const double *p) {
    if (s->doubt <= 0) return run(s, p, 0);
    S a = *s; a.bz += s->doubt; double c = run(&a, p, 0); a.bz -= 2 * s->doubt; return .5 * (c + run(&a, p, 0));
}

static unsigned long long seed = 88172645463325252ULL;
static double uni(void) { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; return (seed >> 11) * (1.0 / 9007199254740992.0); }
static double gauss(void) { return sqrt(-2 * log(uni() + 1e-12)) * cos(6.283185307179586 * uni()); }
void again(unsigned long long k) { seed = k * 2654435761ULL + 88172645463325252ULL; }

// improves p (mean, in place) with spread sd: `rounds` times `many` tries, the best `keep` give the next mean and spread. fixed: how many numbers at the front stay. -> cost of the best
double better(const S *s, double *p, double *sd, int many, int keep, int rounds, double floor_g, double floor_t) {
    double (*X)[NP] = malloc(sizeof(double) * NP * many), *C = malloc(sizeof(double) * many), best[NP], bc = both(s, p); int *id = malloc(sizeof(int) * many); memcpy(best, p, sizeof best);
    for (int r = 0; r < rounds; r++) {
        for (int i = 0; i < many; i++) {
            double wide = i % 5 == 4 ? 2.5 : 1; for (int j = 0; j < NP; j++) X[i][j] = (i % 2 ? best[j] : p[j]) + wide * sd[j] * gauss();
            for (int j = 1; j < NP; j += 2) { double lo = j > 1 ? X[i][j - 2] + .004 : -1; if (X[i][j] < lo) X[i][j] = lo; }
            C[i] = both(s, X[i]); id[i] = i;
        }
        for (int a = 0; a < keep; a++) { int b = a; for (int i = a + 1; i < many; i++) if (C[id[i]] < C[id[b]]) b = i; int t = id[a]; id[a] = id[b]; id[b] = t; }
        if (C[id[0]] < bc) { bc = C[id[0]]; memcpy(best, X[id[0]], sizeof best); }
        for (int j = 0; j < NP; j++) { double m = 0, q = 0; for (int a = 0; a < keep; a++) m += X[id[a]][j]; m /= keep; for (int a = 0; a < keep; a++) q += (X[id[a]][j] - m) * (X[id[a]][j] - m); p[j] = .8 * m + .2 * p[j]; double fl = j % 2 ? floor_t : floor_g; q = sqrt(q / keep); sd[j] = .7 * q + .3 * sd[j]; if (sd[j] < fl) sd[j] = fl; }
    }
    memcpy(p, best, sizeof best); free(X); free(C); free(id); return bc;
}
