// Keeps the swinging hand in step with a bouncing ball. Called by rhythm.py; tune_rhythm.c tries thousands of balls with exactly this code. Units: s, deg.
// Every tick: given when the ball lands next (up to 4 hits), which tilt and which speed the hand should have then, it finds the wrist movement with little effort that does it
// (least squares on the wrist's acceleration in pieces of 20 ms), good for several possible hands at once. Then it tries goals on a model of the motor and sends the one that lands on that movement.
#include <math.h>
#include <string.h>
#define HANDS 5
#define PIECES 44
#define DU .02
#define ACC 2200.0
#define HITS 4
// one motor with its joint, 1 ms at a time: as class Joint in wrist_model.py
typedef struct { double lag, rub, home, f, z, share, extra, slip; int arm, wait; double pl, w, q, v, a, va, sl, late[12]; } Motor;
static double motor(Motor *j, double goal, double h) {
    double cap = 2232, m = cap * h, to = j->late[0]; int n = j->wait; for (int i = 0; i + 1 < n; i++) j->late[i] = j->late[i + 1]; j->late[n - 1] = goal; double d = to - j->pl, w = j->w;
    if (d * w < 0 || w * w / 2 / cap >= fabs(d)) w = fabs(w) <= m ? 0 : w - copysign(m, w); else w += copysign(fmin(m, fabs(d) / h), d);
    if (fabs(d) < .03 && fabs(w) <= m) { w = 0; j->pl = to; }
    j->w = w; j->pl += w * h; double pull = j->pl - j->q + j->home, hold = j->rub * (j->v == 0 ? 1.1 : 1), v = fabs(pull) <= hold ? 0 : (pull - copysign(j->rub, pull)) / j->lag, je = (v - j->v) / h; j->v = v; j->q += v * h;
    if (j->arm) { j->va += h * (-j->f * j->f * (j->a + j->extra * (j->a - j->sl)) - 2 * j->z * j->f * j->va - j->share * je); j->a += h * j->va; if (j->sl < j->a - j->slip) j->sl = j->a - j->slip; if (j->sl > j->a + j->slip) j->sl = j->a + j->slip; }
    return j->q + j->a;
}
// The hand behind the wrist: pushed up it is stiff (kn), pulled down harder than it falls by itself it gives way (kp near rest, then only F + k2 * stretch). c: damping, x: a part that slips after sl deg
typedef struct { double kn, kp, F, k2, c, x, sl; } Play;
typedef struct { double p, v, s; } Hand;
static inline double pull(const Play *s, double e, double *slope) { if (e < 0) { *slope = s->kn; return s->kn * e; } double b = exp(-e * s->kp / s->F); *slope = s->kp * b + s->k2; return s->F * (1 - b) + s->k2 * e; }
static inline void hand(Hand *x, const Play *s, double q, double v, double h) {
    double g, e = q - x->p, f = pull(s, e, &g); if (s->x > 0) { if (x->s < e - s->sl) x->s = e - s->sl; if (x->s > e + s->sl) x->s = e + s->sl; f += s->x * (e - x->s); }
    x->v += h * (f + s->c * (v - x->v)); x->p += h * x->v;
}
typedef struct { double tilt, speed, stretch, wspeed, level, effort, acc, later, freeze, calm, vweight, learn, rest, soft, room, step, jump, most; } Weights;   // see rhythm.py
typedef struct {
    Weights w; int hands; Play S[HANDS]; Hand X[HANDS]; Motor M; double lag, rub, aw, az, as, ae;                  // believed hands; the motor's model, kept in step with the encoder
    double rq, rv, rl, sum, off, enc, encv, last, goal, u[128]; int at[128]; double t, th[HITS], tv[HITS]; int fresh;      // the planned movement: motor's path, speed, joint; pieces of acceleration
} Plan;
#define U(i) p->u[(i) & 127]
#define AT(i) p->at[(i) & 127]
static double piece(const Plan *p, double t) { int g = (int)floor(t / DU + 1e-9); double a = p->at[g & 127] == g ? p->u[g & 127] : 0; return a > ACC ? ACC : a < -ACC ? -ACC : a; }

void begin(Plan *p, double q) { p->rq = p->rl = p->enc = p->last = q; p->rv = p->sum = p->off = p->encv = p->t = 0; p->goal = q; p->fresh = 0; memset(p->at, 255, sizeof p->at); p->M.pl = p->M.q = q; p->M.w = p->M.v = p->M.a = p->M.va = p->M.sl = 0; p->M.home = 0; for (int i = 0; i < 12; i++) p->M.late[i] = q; for (int k = 0; k < HANDS; k++) p->X[k] = (Hand){q, 0, 0}; }

// dt s later the encoder says q
void seen(Plan *p, double q, double dt) {
    int n = (int)(dt * 1000 + .5); n = n < 1 ? 1 : n > 60 ? 60 : n; double h = dt / n, a = p->enc, v = (q - a) / dt;
    for (int i = 0; i < n; i++) for (int k = 0; k < p->hands; k++) hand(&p->X[k], &p->S[k], a + v * h * (i + 1), v, h);
    p->enc = q; p->encv = v; if (!p->fresh) { p->t += dt; return; }                                                   // no goal sent yet
    for (int i = 0; i < n; i++) { motor(&p->M, p->goal, h); p->rv += piece(p, p->t + i * h) * h; p->rq += p->rv * h; p->rl += (p->rq - p->rl) / p->lag * h; } p->t += dt;
}
static int solve(double *A, double *b, int n) { for (int i = 0; i < n; i++) for (int j = 0; j <= i; j++) { double s = A[i * PIECES + j]; for (int k = 0; k < j; k++) s -= A[i * PIECES + k] * A[j * PIECES + k]; if (i == j) { if (s <= 0) return 0; A[i * PIECES + i] = sqrt(s); } else A[i * PIECES + j] = s / A[j * PIECES + j]; }
    for (int i = 0; i < n; i++) { double s = b[i]; for (int k = 0; k < i; k++) s -= A[i * PIECES + k] * b[k]; b[i] = s / A[i * PIECES + i]; } for (int i = n - 1; i >= 0; i--) { double s = b[i]; for (int k = i + 1; k < n; k++) s -= A[k * PIECES + i] * b[k]; b[i] = s / A[i * PIECES + i]; } return 1; }

// now = p->t. nh hits in tt[] s from now, wanted tilt th[] and speed tv[] of the hand (flex, deg and deg/s, both as the encoder would show them). dt: until the next tick -> the goal to send
double plan(Plan *p, int nh, const double *tt, const double *th, const double *tv, double level, double dt) {
    const Weights *w = &p->w; const double t = p->t, H = .002, LG = p->lag; double part = p->M.a; p->sum += dt * w->learn * (p->M.q + p->M.a - p->enc); p->sum = fmax(-3, fmin(3, p->sum)); p->off = w->rest * (p->enc - p->M.q - p->M.a);
    int n0 = (int)floor(t / DU + 1e-9) + 1; while (nh > 0 && tt[nh - 1] > (PIECES - 2) * DU) nh--;
    if (nh && tt[0] >= w->freeze) {
        double lastT = tt[nh - 1]; int n = (int)ceil((t + lastT) / DU) - n0; n = n > PIECES ? PIECES : n < 3 ? 3 : n; static __thread double A[PIECES * PIECES], b[PIECES]; memset(A, 0, sizeof A); memset(b, 0, sizeof b);
        for (int j = 0; j < n + 2; j++) if (AT(n0 + j) != n0 + j) { AT(n0 + j) = n0 + j; U(n0 + j) = 0; }
        for (int k = 0; k < p->hands; k++) {
            const Play *S = &p->S[k]; Hand y = p->X[k]; double pl = p->rq, pw = p->rv, q = p->rl, v = (p->rq - p->rl) / LG, a = part, va = p->M.va, much = k ? w->soft : 1; const double c1 = -p->aw * p->aw * (1 + p->ae), c2 = -2 * p->az * p->aw, as = p->as, c = S->c;
            float dw[PIECES] = {0}, dl[PIECES] = {0}, dq[PIECES] = {0}, dv[PIECES] = {0}, da[PIECES] = {0}, dva[PIECES] = {0}, dp[PIECES] = {0}, dpv[PIECES] = {0}; int last = (int)(lastT / H) + 1, m = 0; double off = p->off;
            for (int i = 0; i < last; i++) {
                double at = t + i * H, ac = piece(p, at); int now = (int)floor(at / DU + 1e-9) - n0, some = now + 1 < n ? now + 1 : n;
                pw += ac * H; pl += pw * H; double nv = (pl - q) / LG, d = nv - v; v = nv; q += nv * H; va += H * (c1 * a + c2 * va) - as * d; a += H * va; off *= 1 - H / .15; double qe = q + a + off, qv = v + va, e = qe - y.p, fp, f = pull(S, e, &fp);
                if (S->x > 0) { if (y.s < e - S->sl) y.s = e - S->sl; else if (y.s > e + S->sl) y.s = e + S->sl; else fp += S->x; f += S->x * (e - y.s); }
                y.v += H * (f + c * (qv - y.v)); y.p += H * y.v;
                if (now >= 0 && now < n) dw[now] += H;
                { const float h = H, il = 1 / LG, C1 = c1 * H, C2 = c2 * H, As = as, Fp = fp * H, Cc = c * H; for (int j = 0; j < some; j++) { dl[j] += dw[j] * h; float x = (dl[j] - dq[j]) * il, r = x - dv[j]; dv[j] = x; dq[j] += x * h; dva[j] += C1 * da[j] + C2 * dva[j] - As * r; da[j] += h * dva[j]; dpv[j] += Fp * (dq[j] + da[j] - dp[j]) + Cc * (dv[j] + dva[j] - dpv[j]); dp[j] += h * dpv[j]; } }
                while (m < nh && i == (int)(tt[m] / H)) {
                    double c = (m ? pow(w->later, m) : 1) * much, g = (m ? 1 : .7) * much, k1 = c / w->tilt, k2 = c / w->speed, k3 = g / w->stretch, k4 = g / w->vweight, o[4] = {(th[m] - y.p) * k1, (tv[m] - y.v) * k2, (w->level - (qe - y.p)) * k3, (w->wspeed - pw) * k4}; double r[4][PIECES];
                    for (int j = 0; j < some; j++) { r[0][j] = dp[j] * k1; r[1][j] = dpv[j] * k2; r[2][j] = (dq[j] + da[j] - dp[j]) * k3; r[3][j] = dw[j] * k4; }
                    for (int s = 0; s < 4; s++) for (int x = 0; x < some; x++) { b[x] += r[s][x] * o[s]; for (int z = 0; z <= x; z++) A[x * PIECES + z] += r[s][x] * r[s][z]; } m++;
                }
                if (k == 0 && i % 10 == 9) { double k1 = 1 / w->room, k2 = 1 / w->effort, o1 = (level - pl) * k1, o2 = -pw * k2; for (int x = 0; x < some; x++) { double r1 = dl[x] * k1, r2 = dw[x] * k2; b[x] += r1 * o1 + r2 * o2; for (int z = 0; z <= x; z++) A[x * PIECES + z] += r1 * dl[z] * k1 + r2 * dw[z] * k2; } }
            }
        }
        double ia = 1 / w->acc / w->acc; for (int j = 0; j < n; j++) { A[j * PIECES + j] += ia; b[j] -= ia * U(n0 + j); } if (solve(A, b, n)) for (int j = 0; j < n; j++) U(n0 + j) += b[j];
    } else if (!nh) { for (int j = 0; j < 8; j++) { AT(n0 + j) = n0 + j; U(n0 + j) = 0; } U(n0) = -36 * (p->rq - level) - 12 * p->rv; U(n0 + 1) = U(n0); }
    // where the joint should be at the end of this tick, 6 ms later (the motor's delay)
    const double h = .001; int nd = (int)(dt * 1000 + .5) + p->M.wait - 1; double q = p->rq, v = p->rv, l = p->rl, lv = 0;
    for (int i = 0; i < nd; i++) { v += piece(p, t + i * h) * h; q += v * h; lv = (q - l) / LG; l += lv * h; }
    double nice = q + p->rub * tanh((q - l) / LG / 4) + v * fabs(v) / 2 / 2232, cost = 1e18, mid = l, lo = fmax(p->last - w->jump, level - w->most) - p->sum, hi = fmin(p->last + w->jump, level + w->most) - p->sum; if (lo > hi) { if (p->last > level) hi = lo; else lo = hi; } double best = fmin(fmax(nice, lo), hi);
    for (int pass = 0; pass < 3; pass++) { double st = pass == 0 ? .8 : pass == 1 ? .2 : .05, c0 = pass ? best : mid; for (int c = -6; c <= 6; c++) { double g = c0 + c * st; g = fmin(fmax(g, lo), hi); Motor m = p->M; for (int i = 0; i < nd; i++) motor(&m, g, h); double d = m.q - l, dv = (m.v - lv) * w->step, k = d * d + dv * dv + w->calm * (g - nice) * (g - nice); if (k < cost) { cost = k; best = g; } } }
    p->goal = best; p->fresh = 1; p->last = best + p->sum; return p->last;
}

// The ball now (cm from the paddle's middle, cm/s; z above the level paddle) -> when it lands next and the times after that, and the tilt and upward speed the paddle should have then
typedef struct { double kp, kv, aim, most, hop, least, fastest, per, firm; int hits; double e, dull, reach, dome, gx, gy; } Aim;      // gx, gy: deg that proved to be missing
double after(const Aim *a, double in, double w) { double e = a->e - a->dull * (in + w - 100); e = e < .3 ? .3 : e > .95 ? .95 : e; return w + e * (in + w); }
static double lift(const Aim *a, double in, double T) { double top = sqrt(2 * 981 * a->hop), want = in + a->firm * (top - in), w = 20; want = fmin(want, top + 15); for (int i = 0; i < 4; i++) { double e = a->e - a->dull * (in + w - 100); e = e < .3 ? .3 : e > .95 ? .95 : e; w = (want - e * in) / (1 + e); w = fmin(fmax(w, a->least), a->fastest); } return a->per > 0 ? fmin(w, a->per * T) : w; }
// tt s, tilt deg (0 = level), up cm/s; roll: deg (0 = level) at the next hit; at: where it lands. T0: how long this flight takes in all
int aims(const Aim *a, const double *b, double T0, double *tt, double *tilt, double *up, double *roll, double *at) {
    const double R = 3.14159265358979 / 180; double x = b[0], vx = b[1], y = b[2], vy = b[3], z = b[4], vz = b[5], zl = 0, tl = 0, mx = 0, my = 0, tx = 0, ty = 0; int n = 1;
    for (int i = 0; i < 4; i++) { double q = vz * vz + 2 * 981 * (z - zl); tl = fmax((vz + sqrt(q > 0 ? q : 0)) / 981, .002); mx = x + vx * tl; my = y + vy * tl; tx = -(a->kp * (mx - a->aim) + a->kv * vx) - a->gx; ty = -(a->kp * my + a->kv * vy) - a->gy; tx = fmin(fmax(tx, -a->most), a->most); ty = fmin(fmax(ty, -a->most), a->most); zl = -(a->reach + mx) * tx * R; }
    double in = 981 * tl - vz, w = lift(a, in, T0 > tl ? T0 : tl); tt[0] = tl; tilt[0] = tx - a->dome * mx; up[0] = w; *roll = ty - a->dome * my; at[0] = mx; at[1] = my; double t = tl, v = after(a, in, w);
    for (; n < a->hits; n++) { double T = 2 * v / 981, u = lift(a, v, T); t += T; tt[n] = t; tilt[n] = 0; up[n] = u; v = after(a, v, u); }
    return n;
}
int size(void) { return sizeof(Plan); }
// the hand's path for a whole round, encoder readings every h s: for fitting the hand to a film (hand.py)
void path(const double *q, int n, double h, const Play *s, double share, double *out) { Hand x = {q[0], 0, 0}; for (int i = 0; i < n; i++) { double v = i ? (q[i] - q[i - 1]) / h : 0; hand(&x, s, q[i], v, h); out[i] = q[i] - share * (q[i] - x.p); } }
