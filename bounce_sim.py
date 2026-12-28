"""Pretend arm bouncing a ping-pong ball. N arms side by side. cm, s, deg. Nothing here touches hardware.
Pitch P > 0: far edge down (ball goes forward). Roll r > 0: arm's left edge down (ball goes left).
  $PY bounce_sim.py            table of heights and ways of moving      $PY bounce_sim.py h=10 n=200 secs=40 key=value ...
"""
import sys; sys.dont_write_bytecode = True
import numpy as np
G, D2R = 981.0, np.pi / 180
# wrist camera, from shape.json by geo.py: ball's middle lying in the paddle's middle, and the paddle's directions, in the camera's frame
O, FW, LF, UP = np.array([1.84, -2.59, 22.56]), np.array([.087, -.249, .965]), np.array([-.996, -.034, .081]), np.array([.012, -.968, -.251]); F = 314.7
BASE = dict(n=128, secs=30., h=10., seed=0, mode='wrist',
    e=(.80, .05), e_sc=.025, lean=1.0, creep=.5, flex=1.0, grip=(.4, .7), kick=.3,          # bounciness mean/half-range, scatter per bounce; lean error half-range deg; creep deg/min; springiness of the grip deg per g (0..flex); rubber's tangential grip; random kick deg
    model=.10, fric=.30, rng=.015, rbias=.01, px=.4, lost=.03, camerr=.003, cam=.046, depth=0,          # joint model error, friction error, size noise, size bias, pixel noise, lost pictures, delay error
    blind=0, a_hit=-300., kq=.05, rq=.35, wgain=.8, freeze=.035, P=.3, I=2.0, e0=.80, see_top=1, most=6., elbow=(14., .5, 150., .45), learn=1, slow=1., dead=11, stall=0., start=(1., 3., .25))
J = dict(wrist=(17., .47, 215., .30), roll=(25., .95, 64., .45))
SC = .385      # cm the paddle's middle moves per deg of wrist flex


def lqr(T, vk, e, a, q=1., r=.05):
    """Tilt at the hit (rad) from (x, vx, s) just before it: next = A state + B tilt. r: cost of tilt relative to cm."""
    S = np.array([[1, 0, 0], [0, 1 - a, a], [0, 1.5 * a, 1 - 1.5 * a]]); Bk = np.array([0, (1 + e - a) * vk, 1.5 * a * vk]); Fl = np.array([[1, T, 0], [0, 1, 0], [0, 0, 1]])
    A, B = Fl @ S, Fl @ Bk; Q = np.diag([1., .0, .0]); R = r / D2R ** 2 * .01; P = Q.copy()
    for _ in range(300):
        K = (B @ P @ A) / (R + B @ P @ B); P = Q + A.T @ P @ (A - np.outer(B, K))
    return K


def quintic(q0, v0, a0, q1, v1, a1, T):
    T = np.maximum(T, 1e-3); h = q1 - q0 - v0 * T - a0 * T * T / 2; v = v1 - v0 - a0 * T; a = a1 - a0
    return q0, v0, a0 / 2, (10 * h - 4 * v * T + a * T * T / 2) / T ** 3, (-15 * h + 7 * v * T - a * T * T) / T ** 4, (6 * h - 3 * v * T + a * T * T / 2) / T ** 5


def poly(c, t):
    q = c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5])))); v = c[1] + t * (2 * c[2] + t * (3 * c[3] + t * (4 * c[4] + t * 5 * c[5]))); a = 2 * c[2] + t * (6 * c[3] + t * (12 * c[4] + t * 20 * c[5])); return q, v, a


def run(**kw):
    p = {**BASE, **kw}; n = p['n']; rng = np.random.default_rng(p['seed']); U = lambda a, b: rng.uniform(a, b, n); lvl = p['mode'] == 'level'
    par = np.array([p['elbow'], J['wrist'], J['roll']]); w0, ze, top, fr = [np.repeat(par[:, i:i + 1], n, 1) for i in range(4)]            # what the controller believes
    W, Z = w0 * (1 + rng.uniform(-1, 1, (3, n)) * p['model']), ze * (1 + rng.uniform(-1, 1, (3, n)) * 2 * p['model']); W = W * p['slow']; FR = fr * (1 + rng.uniform(-1, 1, (3, n)) * p['fric']); sag = rng.uniform(-1, 1, (3, n)) * .3
    e_true = p['e'][0] + U(-1, 1) * p['e'][1]; grip = U(*p['grip']); lean = np.stack([U(-1, 1), U(-1, 1)]) * p['lean']; creep = U(0, 1) * p['creep'] / 60; flex = U(0, 1) * p['flex']; wn = np.sqrt(9.81 / (.10 * np.maximum(flex, .15) * D2R)); rb = rng.normal(0, p['rbias'], n); camd = p['cam'] + U(-1, 1) * p['camerr']; phase = U(0, 1 / 30)
    q = np.zeros((3, n)); qd = np.zeros((3, n)); dyn, dynv = np.zeros(n), np.zeros(n); hs = p['h']; T0 = 2 * np.sqrt(2 * hs / G); vs = np.sqrt(2 * G * hs)
    x = rng.normal(0, p['start'][0], (2, n)); v = rng.normal(0, p['start'][1], (2, n)); s = np.zeros((2, n)); z = hs * (1 + U(-1, 1) * p['start'][2]); vz = np.zeros(n)
    dt = .001; steps = int(p['secs'] / dt); alive = np.ones(n, bool); count = np.zeros(n, int); tdead = np.full(n, p['secs']); why = np.array(['still bouncing'] * n, dtype=object); hits = [[] for _ in range(n)]
    cmds = [np.zeros((3, n))] * 40; NH = 64; enc = np.zeros((NH, 3, n)); et = np.full(NH, -9.); ref = np.zeros((NH, 3, n)); k = -1; zp_old = np.zeros(n); vp_old = np.zeros(n)
    nextpic = phase.copy(); queue = []
    # estimator: per horizontal axis (place, speed, spin, lean error rad), vertical (z, vz, e)
    X = np.zeros((2, n, 4)); X[0, :, 0], X[1, :, 0] = x + 0; PX = np.tile(np.diag([1., 100., 25., (p['lean'] * .6 * D2R + 1e-4) ** 2]), (2, n, 1, 1)); Zs = np.stack([z * 0 + hs, 0 * z, 0 * z + p['e0']], 1); PZ = np.tile(np.diag([9., 400., .03 ** 2]), (n, 1, 1)); te = np.zeros(n); a_n = np.mean(p['grip'])
    vk = vs * (1 + (1 - p['e0']) / (1 + p['e0'])); K = lqr(T0, vk, p['e0'], a_n, r=p['rq']); rz = np.zeros((3, n)), np.zeros((3, n)), np.zeros((3, n)); Ig = np.zeros((3, n)); plan = None; plan_t0 = np.zeros(n); t_hit_plan = np.zeros(n) - 1; hold = np.zeros((3, 3, n)); lastseen = np.zeros(n)
    coef = [np.zeros((3, n)) for _ in range(6)]; ct = np.zeros(n)
    log = []

    def encat(t):                                   # encoder history at times t (n,)
        order = np.argsort(et); T = et[order]; i = np.clip(np.searchsorted(T, t) - 1, 0, NH - 2); f = np.clip((t - T[i]) / np.maximum(T[i + 1] - T[i], 1e-6), 0, 1); A = enc[order]; r = np.arange(n)
        return A[i, :, r].T * (1 - f) + A[i + 1, :, r].T * f

    def geom(Q, xx, yy):
        P, r = Q[0] + Q[1], Q[2]; return -(.618 - SC) / 1. * Q[0] - (SC / D2R + xx) * P * D2R - yy * r * D2R, P, r          # plate height, pitch, roll

    def advance(Xs, PXs, Zz, PZz, t0, t1, cov=True):
        """estimate from t0 to t1, at most one bounce, with the plate where the encoders say"""
        m = 9; ts = t0 + (t1 - t0) * np.linspace(0, 1, m)[:, None]; gap = np.zeros((m, n))
        for i in range(m):
            d = ts[i] - t0; zp, _, _ = geom(encat(ts[i]), Xs[0, :, 0] + Xs[0, :, 1] * d, Xs[1, :, 0] + Xs[1, :, 1] * d); gap[i] = Zz[:, 0] + Zz[:, 1] * d - G * d * d / 2 - zp
        neg = gap < 0; neg[0] = False; b = neg.any(0) & (t1 > t0 + 1e-6); i = np.where(b, neg.argmax(0), 1); r = np.arange(n); g0, g1 = np.maximum(gap[i - 1, r], 0), gap[i, r]; tb = np.where(b, ts[i - 1, r] + (ts[i, r] - ts[i - 1, r]) * g0 / np.maximum(g0 - g1, 1e-6), t1)
        d = tb - t0; Fl = np.tile(np.eye(4), (n, 1, 1)); Fl[:, 0, 1] = d; Xs = np.einsum('nij,anj->ani', Fl, Xs); Fz = np.tile(np.eye(3), (n, 1, 1)); Fz[:, 0, 1] = d; Zz = np.einsum('nij,nj->ni', Fz, Zz) - np.stack([G * d * d / 2, G * d, 0 * d], 1)
        if cov:
            PXs = Fl[None] @ PXs @ np.swapaxes(Fl, 1, 2)[None]; PZz = Fz @ PZz @ np.swapaxes(Fz, 1, 2)
        if b.any():
            Q = encat(tb); Qa, Qb = encat(tb - .015), encat(tb + .015); av = np.minimum(t1 + .02, et.max()); dd = np.minimum(tb + .015, et.max()) - (tb - .015); h0, P0, r0 = geom(Q, Xs[0, :, 0], Xs[1, :, 0]); w = (geom(Qb, Xs[0, :, 0], Xs[1, :, 0])[0] - geom(Qa, Xs[0, :, 0], Xs[1, :, 0])[0]) / np.maximum(dd, .005)
            e = Zz[:, 2]; vr = np.maximum(w - Zz[:, 1], 0); Mz = np.tile(np.eye(3), (n, 1, 1)); Mz[b, 1, 1] = -e[b]; Mz[b, 1, 2] = vr[b]; new = Zz.copy(); new[:, 1] = np.where(b, w + e * vr, Zz[:, 1]); new[:, 0] = np.where(b, h0, Zz[:, 0]); Zz = new
            tilt = np.stack([P0, r0]) * D2R; Mx = np.tile(np.eye(4), (n, 1, 1)); a = a_n; kk = (1 + e - a) * vr
            for (i_, j_), val in {(1, 1): 1 - a, (1, 2): a, (1, 3): kk, (2, 1): 1.5 * a, (2, 2): 1 - 1.5 * a, (2, 3): 1.5 * a * vr}.items():
                Mx[:, i_, j_] = np.where(b, val, Mx[:, i_, j_])
            Xs = np.einsum('nij,anj->ani', Mx, Xs); Xs[:, :, 1] += b * kk * tilt; Xs[:, :, 2] += b * 1.5 * a * vr * tilt
            if cov:
                qx = np.zeros((n, 4, 4)); qx[:, 1, 1] = b * (kk * .5 * D2R + .5) ** 2; qx[:, 2, 2] = b * (vr * .5 * D2R + 1) ** 2; PXs = Mx[None] @ PXs @ np.swapaxes(Mx, 1, 2)[None] + qx; qz = np.zeros((n, 3, 3)); qz[:, 1, 1] = b * (vr * .03 + 1.5) ** 2; qz[:, 0, 0] = b * .1 ** 2; PZz = Mz @ PZz @ np.swapaxes(Mz, 1, 2) + qz
            d = np.where(b, t1 - tb, 0); Xs = Xs.copy(); Xs[:, :, 0] += Xs[:, :, 1] * d; Zz[:, 0] += Zz[:, 1] * d - G * d * d / 2; Zz[:, 1] -= G * d
            if cov:
                Fl[:] = np.eye(4); Fl[:, 0, 1] = d; Fz[:] = np.eye(3); Fz[:, 0, 1] = d; PXs = Fl[None] @ PXs @ np.swapaxes(Fl, 1, 2)[None]; PZz = Fz @ PZz @ np.swapaxes(Fz, 1, 2)
        return Xs, PXs, Zz, PZz

    def update(S_, P_, y, R, on):
        Hs = P_[..., :, 0] / (P_[..., 0, 0] + R)[..., None]; Hs = Hs * on[..., None]; S2 = S_ + Hs * np.where(on, y - S_[..., 0], 0)[..., None]; return S2, P_ - Hs[..., :, None] * P_[..., None, 0, :]

    for it in range(steps):
        t = it * dt
        # -- joints
        u = cmds[p['dead']]; pull = u - q + sag; stuck = (np.abs(pull) <= FR * 1.6); to = np.where(qd != 0, np.sign(qd), np.sign(pull)); nv = qd + dt * (W * W * (pull - FR * to) - 2 * Z * W * qd); qd = np.clip(np.where(stuck & ((qd == 0) | (nv * qd < 0)), 0, nv), -top, top); q = q + qd * dt
        cmds.pop(); cmds.insert(0, cmds[0])
        L0 = lean[0] + creep * t + dyn; lr = lean[1]
        Pt, rt = q[0] + q[1] + L0, q[2] + lr
        def plate(a_, b_):
            return -(.618 - SC) * q[0] - SC * (q[0] + q[1]) - 8 * (dyn) * D2R - a_ * Pt * D2R - b_ * rt * D2R
        zmid = -(.618 - SC) * q[0] - SC * (q[0] + q[1]); vp = (zmid - zp_old) / dt if it else 0 * zmid; ap = (vp - vp_old) / dt; zp_old, vp_old = zmid, vp
        dynv = dynv + dt * (wn ** 2 * (np.clip(ap, -4000, 4000) / G * flex - dyn) - 2 * .15 * wn * dynv); dyn = dyn + dt * dynv
        # -- ball
        x = x + v * dt; vz_ = vz - G * dt; z = z + (vz + vz_) / 2 * dt; vz = vz_; zp = plate(x[0], x[1]); hit = alive & (z < zp)
        if hit.any():
            wl = vp - 8 * D2R * dynv - x[0] * D2R * (qd[0] + qd[1] + dynv) - x[1] * D2R * qd[2]; vr = wl - vz; nudge = rng.normal(0, p['kick'], (2, n)); th = (np.stack([Pt, rt]) + nudge) * D2R; vn = vr + (v * th).sum(0) * -1; e = np.clip(e_true - .0002 * (vn - 100) + rng.normal(0, p['e_sc'], n), .3, .95)
            vt = v + vn * th; vt2 = (1 - grip) * vt + grip * s; s2 = s + 1.5 * grip * (vt - s); vx2 = vt2 + e * vn * th
            v = np.where(hit, vx2, v); s = np.where(hit, s2, s); vz = np.where(hit, np.maximum(wl + e * vn, vz), vz); z = np.where(hit, zp + 1e-3, z)
            off = hit & ((x[0] / 7.2) ** 2 + (x[1] / 7.2) ** 2 > 1); dead = hit & ~off & (vz - wl < 15); count += hit & ~off & ~dead
            for i in np.flatnonzero(hit & ~off):
                hits[i].append((t, x[0, i], x[1, i], Pt[i], rt[i], wl[i], vz[i] ** 2 / 2 / G, ap[i]))
            for m_, txt in ((off, None), (dead, 'ball came to rest')):
                for i in np.flatnonzero(m_):
                    alive[i] = False; tdead[i] = t; why[i] = txt or ('off ' + ('far edge' if x[0, i] > abs(x[1, i]) else 'near edge' if -x[0, i] > abs(x[1, i]) else 'a side'))
            if not alive.any():
                break
        # -- camera: exposure now, result later
        shot = nextpic <= t
        if shot.any():
            nextpic = nextpic + shot / 30; Ph, rh = (q[0] + q[1]) * D2R, q[2] * D2R; hh = z + (SC / D2R + x[0]) * Ph + x[1] * rh + (.618 - SC) * q[0]; xh, yh = x[0] - (z) * Ph, x[1] - z * rh
            C = O[:, None] + FW[:, None] * xh + LF[:, None] * yh + UP[:, None] * hh; uu, vv, rr = 320 + F * C[0] / C[2], 180 + F * C[1] / C[2], F * 2 / C[2]; ok = shot & alive & (rng.random(n) > p['lost']) & ((vv > 0 if p['see_top'] == 1 else vv > rr) | (p['see_top'] == 2))
            blur = np.abs(vz) * .004 * F / 23; uu = uu + rng.normal(0, p['px'], n); vv = vv + rng.normal(0, 1, n) * (p['px'] + .1 * blur); rr = rr * (1 + rb + rng.normal(0, 1, n) * p['rng']); far = F * 2 / rr; Cm = np.stack([(uu - 320) / F * far, (vv - 180) / F * far, far]) - O[:, None]
            queue.append((t + camd, ok, t, FW @ Cm, LF @ Cm, UP @ Cm, x.copy() + rng.normal(0, .25, (2, n)), z + rng.normal(0, .25, n)))
        # -- controller
        if it % 10 == 0:
            k += 1; enc[k % NH] = np.round((q) / .0879) * .0879; et[k % NH] = t
            while queue and (queue[0][0] <= t).all() or (queue and queue[0][2] < t - .06):
                _, ok, ts, a1, a2, a3, dx, dz = queue.pop(0); tx = np.where(ok, ts + (camd - p['cam']), te); tx = np.maximum(tx, te); X, PX, Zs, PZ = advance(X, PX, Zs, PZ, te, tx); te = tx; Q = encat(tx); Ph, rh = (Q[0] + Q[1]) * D2R, Q[2] * D2R
                zz = a3 - (SC / D2R + a1) * Ph - a2 * rh - (.618 - SC) * Q[0]; mx, my = a1 + zz * Ph, a2 + zz * rh; R1 = np.full(n, .4 ** 2); X[0], PX[0] = update(X[0], PX[0], mx, R1, ok); X[1], PX[1] = update(X[1], PX[1], my, np.full(n, .08 ** 2), ok); Zs, PZ = update(Zs, PZ, zz, np.full(n, .15 ** 2), ok)
                if p['depth']:
                    X[0], PX[0] = update(X[0], PX[0], dx[0], np.full(n, .3 ** 2), ok)
                if not p['learn']:
                    X[:, :, 3] = 0; Zs[:, 2] = p['e0']
                Zs[:, 2] = np.clip(Zs[:, 2], .6, .95)
            Xn, _, Zn, _ = advance(X, None, Zs, None, te, np.full(n, t), cov=False)
            ta = t + .011 + .005; el = ta - ct; rq, rv, ra = poly(coef, el); over = ta > t_hit_plan                      # reference where the motors will be when this goal takes effect
            if over.any():
                eh = t_hit_plan - ct; rq1, rv1, ra1 = poly(coef, eh); dd = np.minimum(ta - t_hit_plan, .06); rq = np.where(over, rq1 + rv1 * dd + ra1 * dd * dd / 2, rq); rv = np.where(over, rv1 + ra1 * dd, rv); ra = np.where(over, ra1, ra)
            e = Zn[:, 2]; zh = np.zeros(n)
            if k < 2:
                tilt = np.zeros((2, n))
            for _ in range(2):
                tau = (Zn[:, 1] + np.sqrt(np.maximum(Zn[:, 1] ** 2 + 2 * G * (Zn[:, 0] - zh), 1))) / G; vin = G * tau - Zn[:, 1]; xi = Xn.copy(); xi[:, :, 0] += xi[:, :, 1] * tau; wanted = np.sqrt(2 * G * hs); wst = np.clip((wanted - e * vin) / (1 + e) * p['wgain'] + (1 - p['wgain']) * wanted * (1 - e) / (1 + e), 2, 45)
                tilt = np.clip(-(xi[:, :, :3] @ K) / D2R, -p['most'], p['most']) - xi[:, :, 3] / D2R; zh = -SC * tilt[0] * (not lvl) - xi[0, :, 0] * D2R * tilt[0]
            if p['blind']:                                                      # a metronome: keeps its own beat for the height
                beat = np.ceil((ta - T0 / 2 * .95) / T0 + 1e-9); th_ = T0 / 2 * .95 + beat * T0; tau = np.maximum(th_ - t, .001); wst = np.full(n, wanted * (1 - p['e0']) / (1 + p['e0']))
            left = t + tau - ta; go = left > p['freeze']; far = go & (left < 2)
            if lvl:                                                             # elbow lifts, wrist keeps the tilt
                dq0 = -wst / (.618 - SC); tgt = np.stack([0 * wst, tilt[0], tilt[1]]); vel = np.stack([dq0, -dq0, 0 * dq0]); acc = np.stack([0 * wst - p['a_hit'] / (.618 - SC), 0 * wst + p['a_hit'] / (.618 - SC), 0 * wst])
            else:
                tgt = np.stack([0 * wst, tilt[0], tilt[1]]); vel = np.stack([0 * wst, -wst / SC, 0 * wst]); acc = np.stack([0 * wst, 0 * wst - p['a_hit'] / SC, 0 * wst])
            c = quintic(rq, rv, ra, tgt, vel, acc, np.maximum(left, .02)); coef = [np.where(far, a_, b_) for a_, b_ in zip(c, coef)]; ct = np.where(far, ta, ct); t_hit_plan = np.where(far, t + tau, t_hit_plan)
            ref[k % NH] = rq; past = ref[(k - 2) % NH] * .6 + ref[(k - 1) % NH] * .4 if k > 2 else rq * 0; err = past - enc[k % NH]; Ig = np.clip(Ig + p['I'] * err * .01, -2, 2)
            un = rq + 2 * ze / w0 * rv + ra / w0 ** 2 + fr * np.tanh(rv / 6) + p['P'] * err + Ig; un = np.clip(un, enc[k % NH] - 12, enc[k % NH] + 12); un = np.round(un / .0879) * .0879
            if not lvl:
                un[0] = 0
            cmds[0] = np.where(rng.random(n) < p['stall'], cmds[1], un)
            if p.get('trace') and it < 3000:
                log.append((t, z[0], zp[0], q[1, 0], rq[1, 0], un[1, 0], Zn[0, 0], Xn[0, 0, 0], x[0, 0], tilt[0, 0], q[2, 0], tilt[1, 0], t_hit_plan[0], x[1, 0], Xn[1, 0, 0]))
    return dict(count=count, t=tdead, why=why, hits=hits, log=np.array(log))


def show(name, r):
    c = r['count']; H = [np.array(h) for h in r['hits']]; H = [h[3:] for h in H if len(h) > 6]; A = np.concatenate(H) if H else np.zeros((1, 8)); names, num = np.unique(r['why'], return_counts=True)
    print(f"{name:34s} median {np.median(c):4.0f} worst {c.min():3d} 10% {np.quantile(c, .1):4.0f} best {c.max():4d} | off middle {np.sqrt((A[:, 1:3] ** 2).mean(0)).round(1)} cm, tilt at hit {A[:, 3:5].std(0).round(1)}, paddle {A[:, 5].mean():.0f}+-{A[:, 5].std():.0f} cm/s, height {A[:, 6].mean():.1f}+-{A[:, 6].std():.1f} | " + ", ".join(f"{b} {a}" for a, b in sorted(zip(names, num), key=lambda q: -q[1])), flush=True)


if __name__ == "__main__":
    kw = {}
    for a in sys.argv[1:]:
        a, b = a.split("="); kw[a] = b if a == 'mode' else eval(b)
    show(str(kw), run(**kw))
