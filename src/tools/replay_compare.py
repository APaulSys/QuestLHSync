#!/usr/bin/env python3
"""Compare two qlhs_replay --jsonl outputs (C++ against C++, or a port against the C++) and print the worst differences.

  python replay_compare.py a.jsonl b.jsonl [--mm 1] [--deg 0.02] [--lock-s 0.1] [--top 10]

Checks, step by step (matched by time):
  alignment   the solver's alignment (yaw, translation) and the applied transform, as the move of a head point
  lock        lock state, and lock/unlock events: each one in A needs one in B within --lock-s
  stations    which base stations each step lists, and their support
  timing      the exposure timing (expo) and whether it was learned
  log         the log lines (time-independent text, then their times)
Exit status: 0 within the tolerances, 1 not, 2 bad input.
"""
import argparse
import bisect
import hashlib
import json
import math
import sys


def load(path):
    steps, logs, events, end = [], [], [], None
    with open(path, 'rb') as f:
        for n, raw in enumerate(f, 1):
            try:
                r = json.loads(raw.decode('utf-8', 'replace'))
            except ValueError as e:
                sys.exit(f'{path}:{n}: not JSON ({e})')
            k = r.get('k')
            if k == 'step':
                steps.append(r)
            elif k == 'log':
                logs.append(r)
            elif k == 'event':
                events.append(r)
            elif k == 'end':
                end = r
    return steps, logs, events, end


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def num(v):
    return float('nan') if v is None else float(v)


def ry(yaw_deg, p):
    a = math.radians(yaw_deg)
    c, s = math.cos(a), math.sin(a)
    return (c * p[0] + s * p[2], p[1], -s * p[0] + c * p[2])


def align_move(xa, xb, head):
    """mm the head point moves between alignment A and B (yaw about +y, then translation), and the yaw difference."""
    pa = ry(xa[0], head)
    pb = ry(xb[0], head)
    d = [(pa[i] + xa[i + 1]) - (pb[i] + xb[i + 1]) for i in range(3)]
    dyaw = (xa[0] - xb[0] + 180) % 360 - 180
    return math.sqrt(sum(v * v for v in d)) * 1000, abs(dyaw)


def qmul(a, b):
    return (a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0])


def qrot(q, p):
    r = qmul(qmul(q, (0.0, p[0], p[1], p[2])), (q[0], -q[1], -q[2], -q[3]))
    return r[1:]


def xf_move(a, b, head):
    """mm and degrees between two applied transforms (raw -> headset space), at the head point."""
    qa, qb = [num(v) for v in a['q']], [num(v) for v in b['q']]
    pa = [x + t for x, t in zip(qrot(qa, head), (num(v) for v in a['t']))]
    pb = [x + t for x, t in zip(qrot(qb, head), (num(v) for v in b['t']))]
    mm = math.sqrt(sum((x - y) ** 2 for x, y in zip(pa, pb))) * 1000
    dot = min(1.0, abs(sum(x * y for x, y in zip(qa, qb))))
    return mm, math.degrees(2 * math.acos(dot))


def lock_events(steps):
    ev, prev = [], False
    for s in steps:
        if s['locked'] != prev:
            ev.append((s['t_ns'] / 1e9, 'lock' if s['locked'] else 'unlock'))
            prev = s['locked']
    return ev


class Worst:
    def __init__(self, top):
        self.top, self.items = top, []

    def add(self, value, t, what):
        if value is None or (isinstance(value, float) and math.isnan(value)):
            value = float('inf')
        self.items.append((value, t, what))

    def worst(self):
        return sorted(self.items, key=lambda x: -x[0])[: self.top]

    def max(self):
        return max((v for v, _, _ in self.items), default=0.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('a')
    ap.add_argument('b')
    ap.add_argument('--mm', type=float, default=1.0, help='alignment tolerance at the head point (mm)')
    ap.add_argument('--deg', type=float, default=0.02, help='alignment yaw tolerance (degrees)')
    ap.add_argument('--lock-s', type=float, default=0.1, help='lock/unlock event time tolerance (s)')
    ap.add_argument('--head', default='0,1.6,0', help='head point for the alignment move, x,y,z (m)')
    ap.add_argument('--top', type=int, default=10, help='how many of the worst differences to print')
    o = ap.parse_args()
    head = tuple(float(v) for v in o.head.split(','))

    ha, hb = sha256(o.a), sha256(o.b)
    if ha == hb:
        print(f'identical files (sha256 {ha})')
        return 0
    sa, la, ea, enda = load(o.a)
    sb, lb, eb, endb = load(o.b)
    if not sa or not sb:
        print('no step records in', o.a if not sa else o.b)
        return 2
    t0 = min(sa[0]['t_ns'], sb[0]['t_ns'])
    rel = lambda t_ns: (t_ns - t0) / 1e9 if t_ns else 0.0  # log lines before the first record have t_ns 0
    ok = True

    # match steps by time: exact, else the nearest within half a tick
    bi = {s['t_ns']: s for s in sb}
    btimes = sorted(bi)
    pairs, unmatched = [], 0
    for s in sa:
        m = bi.get(s['t_ns'])
        if m is None:
            j = bisect.bisect_left(btimes, s['t_ns'])
            near = [btimes[k] for k in (j - 1, j) if 0 <= k < len(btimes)]
            best = min(near, key=lambda t: abs(t - s['t_ns']), default=None)
            if best is not None and abs(best - s['t_ns']) <= 25_000_000:
                m = bi[best]
        if m is None:
            unmatched += 1
        else:
            pairs.append((s, m))
    print(f'steps: A {len(sa)}, B {len(sb)}, matched {len(pairs)}, A unmatched {unmatched}')
    if unmatched or len(sa) != len(sb):
        ok = False

    wa, wy, wx, wxd = Worst(o.top), Worst(o.top), Worst(o.top), Worst(o.top)
    wexpo, wsup = Worst(o.top), Worst(o.top)
    has_x_diff = lock_diff = learned_diff = st_set_diff = 0
    for a, b in pairs:
        t = rel(a['t_ns'])
        if a['has_x'] != b['has_x']:
            has_x_diff += 1
        elif a['has_x']:
            mm, dyaw = align_move([num(v) for v in a['x']], [num(v) for v in b['x']], head)
            wa.add(mm, t, 'solver alignment, mm at the head')
            wy.add(dyaw, t, 'solver yaw, deg')
        if a['xf']['active'] and b['xf']['active']:
            mm, deg = xf_move(a['xf'], b['xf'], head)
            wx.add(mm, t, 'applied transform, mm at the head')
            wxd.add(deg, t, 'applied transform, deg')
        elif a['xf']['active'] != b['xf']['active']:
            wx.add(float('inf'), t, 'applied transform active in one only')
        lock_diff += a['locked'] != b['locked']
        learned_diff += a['timing_learned'] != b['timing_learned']
        wexpo.add(abs(num(a['expo']) - num(b['expo'])) * 1000, t, 'expo, ms')
        sta = {e['id']: e for e in a['st']}
        stb = {e['id']: e for e in b['st']}
        if set(sta) != set(stb):
            st_set_diff += 1
        for k in set(sta) & set(stb):
            wsup.add(abs(sta[k]['support'] - stb[k]['support']), t, f'support of station #{sorted(sta).index(k)}')

    def show(title, w, tol=None):
        nonlocal ok
        m = w.max()
        bad = tol is not None and m > tol
        ok = ok and not bad
        print(f'{title}: worst {m:.6g}' + (f' (tolerance {tol:g}){"  FAIL" if bad else ""}' if tol is not None else ''))
        for v, t, what in w.worst():
            if v > 0:
                print(f'    {v:12.6g}  at {t:9.2f} s  {what}')

    show('alignment (solver)', wa, o.mm)
    show('yaw (solver)', wy, o.deg)
    show('applied transform', wx, o.mm)
    show('applied rotation', wxd, o.deg)
    show('timing (expo)', wexpo)
    show('station support', wsup)
    for name, n in (('steps with an alignment in one only', has_x_diff), ('steps locked in one only', lock_diff),
                    ('steps with timing learned in one only', learned_diff),
                    ('steps listing other stations', st_set_diff)):
        print(f'{name}: {n}')
        ok = ok and n == 0

    # lock events: each in A needs the same kind in B within --lock-s
    eva, evb = lock_events(sa), lock_events(sb)
    worst_ev, missing = 0.0, []
    for t, kind in eva:
        cands = [abs(t - u) for u, k2 in evb if k2 == kind]
        d = min(cands, default=float('inf'))
        if d > o.lock_s:
            missing.append((rel(int(t * 1e9)), kind, d))
        else:
            worst_ev = max(worst_ev, d)
    print(f'lock events: A {len(eva)}, B {len(evb)}, worst matched offset {worst_ev:.3f} s, unmatched {len(missing)}')
    for t, kind, d in missing[: o.top]:
        print(f'    {kind} at {t:9.2f} s: nearest in B {d:.3f} s away')
    ok = ok and not missing and len(eva) == len(evb)

    # recorded commands replayed
    ka = [(e['what'], e['t_ns']) for e in ea]
    kb = [(e['what'], e['t_ns']) for e in eb]
    print(f'events: A {len(ka)}, B {len(kb)}{"" if ka == kb else "  DIFFER"}')
    ok = ok and ka == kb

    # log lines: the text in order, then the time of each matching line
    ma, mb = [r['msg'] for r in la], [r['msg'] for r in lb]
    first = next((i for i, (x, y) in enumerate(zip(ma, mb)) if x != y), None)
    if first is None and len(ma) == len(mb):
        dt = max((abs(x['t_ns'] - y['t_ns']) / 1e9 for x, y in zip(la, lb)), default=0.0)
        print(f'log: {len(ma)} lines, same text, worst time offset {dt:.3f} s')
    else:
        ok = False
        i = first if first is not None else min(len(ma), len(mb))
        print(f'log: A {len(ma)} lines, B {len(mb)}; first difference at line {i + 1}')
        for side, recs in (('A', la), ('B', lb)):
            if i < len(recs):
                print(f'    {side} {rel(recs[i]["t_ns"]):9.2f} s  {recs[i]["msg"][:160]}')
    if enda and endb:
        diff = {k for k in set(enda) | set(endb) if enda.get(k) != endb.get(k)}
        print('end record: ' + ('same' if not diff else 'differs in ' + ', '.join(sorted(diff))))
        ok = ok and not diff
    print('PASS' if ok else 'DIFFERENT')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
