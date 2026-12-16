"""online_mesa.py: causal incremental replay of the MESA fleet back end (S6), on the online GBP engine.

Everything up to the solver is pipeline.fleet.online:
  * the same causal candidates (cache shared with gbp_online);
  * the same factors, hosts, merges, frames and channel.
Only the GBP round is replaced by one MESA round per 100 ms tick. MESA is McGann et al., ICRA 2024 (pipeline.mesa_core,
geodesic SE(2) variant).

Per robot r
  * Its own variables mu[r] and a copy cp[r][v] of every remote variable that an active factor it hosts touches. Both
    are held in r's root frame. A copy starts at the host's guess (the remote robot's map pose moved by the merge).
  * Shared variables of the directed edge (r, o):
      - the copies r holds of o's variables;
      - r's own variables that o's latest packet lists as copies it holds (the owner learns the set from the host).
    Each has an edge variable z, a dual lam (tangent, R^3) and a penalty beta. A new shared variable starts with
    z = r's value, lam = 0 and beta = mesa_beta0 (Remark 1 of the paper).
  * Local update: mesa_local_steps robust Gauss-Newton steps (admm_core.gauss_newton_step) over
      - r's active hosted factors;
      - its weak and gauge priors (as in GBP; GBP's diagonal-loading priors are not used);
      - beta/2 || Log(z^-1 o x) + lam/beta ||^2 for every shared variable.
Per tick
  1. Every robot updates locally.
  2. On every edge with shared variables, each side sends one packet tagged with the tick and its frame: its values of
     the shared variables, with their ids (2 numbers each: the set changes online, so ids travel).
  3. Exchange k of an edge completes when both of its packets have arrived and both robots can express them in their
     current root frame. Then each side, for the variables in both packets:
       z = SPLIT midpoint;  lam += beta Log(theirs^-1 o mine);  beta = min(beta * mesa_alpha, beta_max).
     Exchanges complete in order. An older exchange that lost a packet is dropped when a later one completes.
     As in batch MESA with a channel, the completion check is idealised (both robots apply the same exchanges; the
     acknowledgement is not sent or counted).
Differences from batch MESA, forced by the online setting
  * beta per shared variable, not per edge. Variables join an edge continuously, and an edge's beta that had already
    grown would pin a new variable to its first guess.
  * beta is capped at beta_max = mesa_beta0 * mesa_alpha ** mesa_max_rounds, the largest value batch MESA can reach.
  * No convergence stop: the estimate is whatever the rounds so far give (as for online GBP).
  * On a frame change, copies and z move with their owner's frame change (as GBP's delivered means do). lam is a
    tangent vector of z^-1 o x and is unchanged by a common rigid move.
Outputs: as pipeline.fleet.online, in out_root / mesa_online.
"""
import json
import time
from collections import defaultdict
from pathlib import Path

import numpy as np

from pipeline import comm as CM, gbp_core as G, mesa_core as MC
from pipeline.admm_core import gauss_newton_step
from pipeline.fleet import online as O

NAME = "mesa_online"
KIND = "fleet"
REQUIRES = O.REQUIRES
INPUTS = O.INPUTS
RUNTIME = "local"
MESA_KEYS = ("mesa_beta0", "mesa_alpha", "mesa_max_rounds", "mesa_local_steps", "mesa_beta_max", "mesa_max_age_ticks")
DEFAULTS = {**O.DEFAULTS, "loading": 0.0, "mesa_beta_max": None, "mesa_max_age_ticks": 600}
compose = O.compose


class MesaEngine(O.Engine):
    NAME = NAME
    SOURCE = "online causal MESA (pipeline.fleet.online_mesa), final keyframe means"

    def __init__(self, cand, cfg, channel, log=print):
        super().__init__(cand, cfg, channel, log)
        self.cp = {r: {} for r in self.names}                        # remote var -> copy, in r's root frame
        self.sh = {r: defaultdict(dict) for r in self.names}         # o -> {s: [z, lam, beta]}
        self.mirror = {r: {} for r in self.names}                    # o -> r-owned vars o's latest packet lists
        self.sent = defaultdict(dict)                                # (r, o) -> tick -> (tag, {s: value})
        self.recv = defaultdict(dict)                                # (r, o) -> tick -> (tag, {s: value}) from o
        self.last_n = defaultdict(int)                               # (r, o) -> variables in the last packet
        self.beta0, self.alpha = cfg["mesa_beta0"], cfg["mesa_alpha"]
        self.beta_max = cfg["mesa_beta_max"] or self.beta0 * self.alpha ** cfg["mesa_max_rounds"]
        self.mstats = defaultdict(int)
        self.local_wall = 0.0

    # --- variable ids on the link
    def enc(self, v):
        return (float(self.idx[v[0]]), float(v[1])) if v[0] != "L" else (-1.0 - self.idx[v[2]], float(v[1]))

    def dec(self, a, b):
        a = int(a)
        return (self.names[a], int(b)) if a >= 0 else ("L", int(b), self.names[-1 - a])

    # --- GBP-specific parts replaced
    def x_of(self, f):
        h = f.host
        return np.concatenate([self.mu[h][v] if v not in f.remote else
                               (self.cp[h][v] if v in self.cp[h] else self.guess(f, v)) for v in f.vars])

    def activate(self, f):
        if not super().activate(f):
            return False
        for v in f.remote:
            if v not in self.cp[f.host]:
                self.cp[f.host][v] = self.guess(f, v)
        return True

    def deactivate(self, f):
        f.active = False        # copies and shared entries are pruned at the next round; nothing to tell the owner

    def handle(self, src, dst, key, val):
        if key[0] != "mx":
            return super().handle(src, dst, key, val)
        vals, ids, meta = val
        d = {self.dec(ids[2 * i], ids[2 * i + 1]): np.asarray(vals[3 * i:3 * i + 3], float) for i in range(len(ids) // 2)}
        self.recv[(dst, src)][int(meta[1])] = (meta[0], d)
        self.mirror[dst][src] = {s for s in d if self.owner(s) == dst}
        return True

    def apply_roots(self):
        deltas = {}
        for r in self.names:
            V = self.view[r]; new = {o: V.find(o) for o in self.names}; old = self.seen[r]
            if all(new[o][0] == old[o][0] and np.allclose(new[o][1], old[o][1], atol=1e-12) for o in self.names):
                continue
            deltas[r] = {o: compose(new[o][1], O.inverse(old[o][1])) for o in self.names if old[o][0] == old[r][0]}
        super().apply_roots()
        for r, delta in deltas.items():
            for v in list(self.cp[r]):
                d = delta.get(self.owner(v))
                if d is None:
                    del self.cp[r][v]
                else:
                    self.cp[r][v] = compose(d, self.cp[r][v])
            for o, S in self.sh[r].items():
                for s in list(S):
                    d = delta.get(self.owner(s))
                    if d is None:
                        del S[s]
                    else:
                        S[s][0] = compose(d, S[s][0])

    # --- MESA
    def shared_sets(self):
        for r in self.names:
            need = {}
            for f in self.hosted[r]:
                if f.active:
                    for v in f.remote:
                        need[v] = self.owner(v)
            for v in list(self.cp[r]):
                if v not in need:
                    del self.cp[r][v]
            for v, o in need.items():
                if v not in self.cp[r]:
                    self.cp[r][v] = next(self.guess(f, v) for f in self.hosted[r] if f.active and v in f.remote)
                self.sh[r][o].setdefault(v, [self.cp[r][v].copy(), np.zeros(3), self.beta0])
            for o, vs in self.mirror[r].items():
                for v in vs:
                    if v in self.mu[r]:
                        self.sh[r][o].setdefault(v, [self.mu[r][v].copy(), np.zeros(3), self.beta0])
            for o, S in self.sh[r].items():
                mine = self.mirror[r].get(o, set())
                for s in list(S):
                    if (s not in mine) if self.owner(s) == r else (s not in need):
                        del S[s]

    def local_update(self, r):
        if not self.mu[r]:
            return 0.0
        xs = {**self.mu[r], **self.cp[r]}
        idx = {v: i for i, v in enumerate(xs)}
        facs = [f for f in self.hosted[r] if f.active]
        facs += [MC.BiasedPrior(s, st[0], st[1], st[2]) for S in self.sh[r].values() for s, st in S.items()]
        un = {v: [(z, W) for k, (z, W) in us.items() if k != "load"] for v, us in self.unary[r].items()}
        step = 0.0
        for _ in range(self.cfg["mesa_local_steps"]):
            pen = {}
            for v, zw in un.items():
                if not zw:
                    continue
                P = np.zeros((3, 3)); g = np.zeros(3)
                for z, W in zw:
                    d = xs[v] - z; d[2] = G.wrap(d[2])
                    P += W; g += W @ d
                pen[v] = (P, np.linalg.solve(P, g))
            step = max(step, gauss_newton_step(facs, xs, idx, pen))
        for v, x in xs.items():
            x = x.copy(); x[2] = G.wrap(x[2])
            if v in self.mu[r]:
                self.mu[r][v] = x
            else:
                self.cp[r][v] = x
        return step

    def complete(self):
        pairs = {tuple(sorted(k, key=self.idx.get)) for k in self.recv}
        for a, b in pairs:
            # an exchange needs all four halves; under a cap or delay one robot's half can arrive after the other
            # side's matching half was dropped as too old, so such a key can never complete (the age rule drops it)
            ks = sorted(set(self.recv[(a, b)]) & set(self.recv[(b, a)]) & set(self.sent[(a, b)]) & set(self.sent[(b, a)]))
            done = None
            for k in ks:
                Ds = {}
                for me, ot in ((a, b), (b, a)):
                    Ds[me] = (self.conv(me, self.sent[(me, ot)][k][0]), self.conv(me, self.recv[(me, ot)][k][0]))
                if any(D is None for pair in Ds.values() for D in pair):
                    break                                   # keep exchange order: wait until both can convert
                for me, ot in ((a, b), (b, a)):
                    own, th = self.sent[(me, ot)].pop(k)[1], self.recv[(me, ot)].pop(k)[1]
                    Do, Dt = Ds[me]; S = self.sh[me].get(ot, {})
                    for s in own.keys() & th.keys():
                        st = S.get(s)
                        if st is None:
                            continue
                        tm, to = compose(Do, own[s]), compose(Dt, th[s])
                        st[0] = MC.split_mid(tm, to) if me == a else MC.split_mid(to, tm)
                        st[1] = st[1] + st[2] * MC.q(tm, to)
                        st[2] = min(st[2] * self.alpha, self.beta_max)
                        self.mstats["consensus_updates"] += 1
                self.mstats["exchanges"] += 1
                done = k
            old = self.tick - self.cfg["mesa_max_age_ticks"]
            for key in ((a, b), (b, a)):
                for dct in (self.sent[key], self.recv[key]):
                    for k in [k for k in dct if (done is not None and k < done) or k < old]:
                        del dct[k]; self.mstats["exchange_halves_dropped"] += 1

    def gbp_round(self):          # one MESA round per tick (called by Engine.step)
        self.shared_sets()
        w = time.perf_counter()
        for r in self.names:
            self.local_update(r)
        self.local_wall += time.perf_counter() - w
        for r in self.names:
            tg = self.tag(r)
            for o, S in self.sh[r].items():
                if not S and not self.last_n[(r, o)]:
                    continue
                vals = {s: (self.mu[r][s] if self.owner(s) == r else self.cp[r][s]).copy() for s in S}
                self.sent[(r, o)][self.tick] = (tg, vals)
                self.last_n[(r, o)] = len(vals)
                ids = np.array([c for s in vals for c in self.enc(s)], float)
                x = np.concatenate(list(vals.values())) if vals else np.zeros(0)
                self.ch.send(r, o, ("mx", self.tick), (x, ids, np.array([tg, float(self.tick)])))
                self.mstats["packets"] += 1
        self.deliver()
        self.complete()

    def copy_gap(self):
        """Largest disagreement between a host's copy and the owner's value, over copies whose two robots share a
        frame (diagnostic; uses both robots' state, which no robot has)."""
        gap = 0.0
        for r in self.names:
            for v, c in self.cp[r].items():
                o = self.owner(v)
                if v in self.mu[o] and self.root[o][0] == self.root[r][0]:
                    gap = max(gap, float(np.abs(MC.q(c, self.mu[o][v])).max()))
        return gap


def run(package, robots, out_root, cfg):
    cfg = {**DEFAULTS, **(cfg or {})}
    assert abs(CM.ROUND_S - 0.1) < 1e-12
    out_root = Path(out_root)
    from pipeline import inputs as _inputs
    _inputs.check_calibration(out_root / "inputs", list(robots) if robots else None)
    cand = O.candidates(out_root, robots, cfg)
    eng = MesaEngine(cand, cfg, O.make_channel(cfg), log=lambda m: print(m, flush=True))
    t_end = None if cfg["t_end_s"] is None else eng.t0 + int(cfg["t_end_s"] * 1e9)
    eng.run(t_end)
    out = out_root / NAME
    O.write(eng, out, cfg)
    p = out / "fleet.json"; fleet = json.loads(p.read_text())
    fleet["solver"] = "MESA (geodesic, SE(2)), online"
    fleet["mesa"] = {**dict(eng.mstats), "beta_max": eng.beta_max, "copy_gap_at_end": eng.copy_gap(),
                     "local_update_wall_s": round(eng.local_wall, 1),
                     "shared_at_end": sum(len(S) for r in eng.names for S in eng.sh[r].values())}
    fleet["settings"].update({k: cfg[k] for k in MESA_KEYS})
    fleet["settings"]["loading"] = cfg["loading"]
    p.write_text(json.dumps(fleet, indent=1, default=float) + "\n")
    return eng


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("results", help="results dir with <front_end>/<robot>/ and inputs/<robot>/")
    ap.add_argument("--robots", nargs="+", required=True)
    ap.add_argument("--cfg", default="{}", help="JSON overrides")
    a = ap.parse_args()
    run(None, a.robots, Path(a.results), json.loads(a.cfg))
