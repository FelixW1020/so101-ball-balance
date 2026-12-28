"""The careful first tests on the pretend arm: tilt only, one to three strokes, and a hand that carries the ball about without letting go."""
import sys; sys.dont_write_bytecode = True
import numpy as np, collections, try_bounce as T
from bounce import Bouncer
WW, ZZ = np.array([21., 28.]), np.array([.75, .95])
def many(case, n=60, **kw):
    R = [T.one(500 + i, case, 8., **kw) for i in range(n)]; act = [r['b'].active for r in R]; why = collections.Counter(r['why'].split(':')[0].split(' cm')[0] if not r['why'].startswith('hits') else 'low' for r in R)
    first = [r['tops'][1] for r in R if len(r['tops']) > 1]; good = [r for r in R if r['why'].startswith('hits') or 'strokes done' in r['why']]; land = [np.hypot(*r['left'][0][:2]) for r in good] or [np.nan]; roll = [np.hypot(*r['left'][1][:2]) for r in good] or [np.nan]
    print(case, kw, '| hits', collections.Counter(r['hits'] for r in R).most_common(6), '| class counts the same', np.mean([abs(r['hits'] - r['counted']) <= 1 for r in R]), '| strokes', collections.Counter(act).most_common(4), '| height after hit 2:', np.round(np.quantile(first, (.1, .5, .9)), 1), f'| ended level with the ball on the paddle {len(good)}/{n}, cm from the middle', np.round(np.quantile(land, (.5, .9)), 1), 'rolling cm/s', np.round(np.quantile(roll, (.5, .9)), 1), '|', dict(why), flush=True)
def hand(n=300, seed=0, **kw):
    """carried in from the side, waved about, lowered at 10 to 70 cm/s, held 0 to 3 cm over the red, lifted again"""
    g = np.random.default_rng(seed); joined = stroked = 0; peak = []; p = T.SH.paddle(T.POSE); up = np.cross(p.fwd, p.left); up = -up if up[1] > 0 else up
    for _ in range(n):
        lean = (9.0, 5.0); b = Bouncer(p, lean, **kw); q = np.array([-9.0, -5.0]); pts = [np.array([g.uniform(-3, 6), g.uniform(-12, 12), g.uniform(6, 12)])]; ts = [0.0]
        for _ in range(8):
            new = np.array([g.uniform(-3, 3), g.uniform(-3, 3), g.choice([g.uniform(0, 3), g.uniform(4, 10)])]); ts.append(ts[-1] + max(np.linalg.norm(new - pts[-1]) / g.uniform(10, 70), .05)); pts.append(new)
            ts.append(ts[-1] + g.uniform(.05, .5)); pts.append(new)
        pts = np.array(pts); nxt = 0.0; vel = np.zeros(2); pics = []; most = 0.0; j = s = False
        for k in range(int(ts[-1] * 100)):
            t = k * .01
            if t >= nxt:
                nxt += 1 / 30; x = np.array([np.interp(t, ts, pts[:, i]) for i in range(3)]); C = p.o + p.fwd * x[0] + p.left * x[1] + up * x[2]; r = p.f * 2 / C[2]; v = 180 + p.f * C[1] / C[2]
                pics.append((t + .046, 320 + p.f * C[0] / C[2] + g.normal(0, .5), v + g.normal(0, .5), r * (1 + g.normal(0, .02))) if v > 0 else None)
            pic = None
            while pics and (pics[0] is None or pics[0][0] <= t):
                pic = pics.pop(0)
            old = q; go = np.array(b.tick(t, q, pic)) - [1.1, -.8]; vel = (vel + .01 * (WW ** 2 * (go - q) - 2 * ZZ * WW * vel)); q = q + vel * .01; most = max(most, abs(q[0] - old[0]) * .385 / .01); j |= b.phase != 'wait'; s |= b.active > 0 or b.phase == 'bounce'
            if b.over:
                b.again()
        joined += j; stroked += s; peak.append(most)
    print(f"{"with juggle.REAL: " if kw else ""}", end=""); print(f'a hand carries the ball about, {n} times for {ts[-1]:.0f} s: taken for a dropped ball in {joined / n:.0%}, began to bounce in {stroked / n:.0%}; paddle speed median {np.median(peak):.0f}, 95 % {np.quantile(peak, .95):.0f}, most {max(peak):.0f} cm/s', flush=True)
if __name__ == '__main__':
    if sys.argv[1] == 'hand': hand()
    elif sys.argv[1] == 'handreal':
        from juggle import REAL
        hand(**REAL)
    else:
        for c in ('high', 'worsehigh'):
            many(c, tilt_only=True); many(c, strokes=1); many(c, strokes=3)
