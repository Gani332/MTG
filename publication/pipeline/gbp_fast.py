"""gbp_fast.py: the same synchronous / diagonal-loaded GBP as pipeline.gbp_core.Graph.solve, run on arrays.

Why: gbp_core keeps one Python object per factor and computes every message with a few 3x3 numpy calls; on the S4
ten-robot graph (4,002 poses, 7,527 factors, 15,053 factor-variable edges) one synchronous iteration costs 2-5 s, almost
all of it Python and numpy call overhead (profiled 14 Dec), so a 400-round loaded solve takes 13 h and an S6 run under a
capped link 30-40 h. This module performs exactly the same operations, factor by factor and in the same order, but on
stacked arrays (one numpy call per factor type instead of one per factor), and replaces pipeline.comm.Channel by
ArrayChannel, which implements the same link model message by message order (keep-last queues, send-on-change, FIFO
byte cap, seeded loss draws in transmission order, delay) on arrays.

Nothing about the method changes: factors, linearisation, Huber weights, Schur-complement messages with the 1e-9 ridge,
damping, relinearisation rule, loading priors and their re-centring, stopping rules and the channel semantics are those
of gbp_core / comm. test_gbp_fast.py checks it against gbp_core on random graphs, with and without channels.

Use: solve(graph, **same keyword arguments as Graph.solve) -> same result dict; graph.mu and every factor's weight are
written back, the loading priors are removed again, exactly as Graph.solve leaves the graph.
"""
import math
from collections import defaultdict

import numpy as np

from pipeline import comm as CM
from pipeline import gbp_core as G

DIM = G.DIM
TRIU = np.triu_indices(3)
TWO_PI = 2 * math.pi


def _wrap(a):
    return np.remainder(a + math.pi, TWO_PI) - math.pi


def _cos_sin(t):
    """math.cos/math.sin element-wise (gbp_core uses math, numpy's vectorised cos/sin may differ in the last bit)."""
    t = np.asarray(t, float).ravel()
    return (np.fromiter((math.cos(v) for v in t), float, len(t)), np.fromiter((math.sin(v) for v in t), float, len(t)))


class _Factors:
    """Stacked factor data. Edge e = (factor i, slot a); edges are numbered in factor order, slot order."""

    def __init__(self, graph, vidx):
        fs = graph.factors
        self.n = len(fs)
        self.arity = np.array([len(f.vars) for f in fs])
        if self.arity.max() > 2:
            raise ValueError("gbp_fast supports unary and binary factors only")
        self.first_edge = np.concatenate([[0], np.cumsum(self.arity)[:-1]])
        self.E = int(self.arity.sum())
        self.edge_fac = np.repeat(np.arange(self.n), self.arity)
        self.edge_slot = np.concatenate([np.arange(a) for a in self.arity])
        self.edge_var = np.array([vidx[v] for f in fs for v in f.vars])
        self.var_of = np.full((self.n, 2), -1); self.var_of[self.edge_fac, self.edge_slot] = self.edge_var
        self.types = {}
        for name, cls in (("prior", G.Prior), ("between", G.Between), ("point", G.PointInFrame), ("yaw", G.YawBetween)):
            ids = np.array([i for i, f in enumerate(fs) if type(f) is cls], int)
            self.types[name] = ids
        known = sum(len(v) for v in self.types.values())
        if known != self.n:
            raise ValueError("gbp_fast: unsupported factor class in the graph")
        self.k = np.array([np.inf if f.k is None else float(f.k) for f in fs])
        self.robust = np.array([f.k is not None for f in fs])
        self.kind = [f.kind for f in fs]
        zdim = {"prior": 3, "between": 3, "point": 2, "yaw": 1}
        self.z = {t: np.array([fs[i].z for i in ids], float).reshape(len(ids), zdim[t]) for t, ids in self.types.items()}
        self.W = {t: np.array([fs[i].W for i in ids]).reshape(len(ids), self.z[t].shape[1], self.z[t].shape[1])
                  for t, ids in self.types.items()}
        self.m = np.array([fs[i].m for i in self.types["point"]]).reshape(-1, 2)
        self.weight = np.array([f.weight for f in fs], float)
        self.x0 = np.zeros((self.n, 6)); self.has_x0 = np.array([f.x0 is not None for f in fs])
        for i, f in enumerate(fs):
            if f.x0 is not None:
                self.x0[i, :len(f.x0)] = f.x0
        self.eta = np.zeros((self.n, 6)); self.Lam = np.zeros((self.n, 6, 6))
        self.msg_e = np.array([f.msgs[v][0] for f in fs for v in f.vars]).reshape(self.E, 3)
        self.msg_L = np.array([f.msgs[v][1] for f in fs for v in f.vars]).reshape(self.E, 3, 3)

    # --- linearisation (Factor.linearise, per type)
    def linearise(self, ids, X):
        """ids: factor indices; X: (len(ids), 6) stacked means (unary factors use X[:, :3])."""
        if len(ids) == 0:
            return
        X = np.asarray(X, float)
        self.x0[ids] = X; self.has_x0[ids] = True
        pos = {t: np.isin(ids, v) for t, v in self.types.items()}
        for t, sel in pos.items():
            if not sel.any():
                continue
            fid = ids[sel]; x = X[sel]
            row = np.searchsorted(self.types[t], fid)
            z = self.z[t][row]; W = self.W[t][row]
            if t == "prior":
                J = np.broadcast_to(np.eye(3), (len(fid), 3, 3)).copy(); h = x[:, :3].copy()
                r = z - h; r[:, 2] = _wrap(r[:, 2]); xs = x[:, :3]
            elif t == "between":
                c, s = _cos_sin(x[:, 2]); dx = x[:, 3] - x[:, 0]; dy = x[:, 4] - x[:, 1]
                h = np.stack([c * dx + s * dy, -s * dx + c * dy, x[:, 5] - x[:, 2]], 1)
                J = np.zeros((len(fid), 3, 6))
                J[:, 0, 0] = -c; J[:, 0, 1] = -s; J[:, 0, 2] = -s * dx + c * dy; J[:, 0, 3] = c; J[:, 0, 4] = s
                J[:, 1, 0] = s; J[:, 1, 1] = -c; J[:, 1, 2] = -c * dx - s * dy; J[:, 1, 3] = -s; J[:, 1, 4] = c
                J[:, 2, 2] = -1; J[:, 2, 5] = 1
                r = z - h; r[:, 2] = _wrap(r[:, 2]); xs = x
            elif t == "point":
                m = self.m[row]
                ci, si = _cos_sin(x[:, 2]); cj, sj = _cos_sin(x[:, 5])
                qx = x[:, 3] + (cj * m[:, 0] - sj * m[:, 1]) - x[:, 0]
                qy = x[:, 4] + (sj * m[:, 0] + cj * m[:, 1]) - x[:, 1]
                h = np.stack([ci * qx + si * qy, -si * qx + ci * qy], 1)
                J = np.zeros((len(fid), 2, 6))
                J[:, 0, 0] = -ci; J[:, 0, 1] = -si; J[:, 1, 0] = si; J[:, 1, 1] = -ci
                J[:, 0, 2] = -si * qx + ci * qy; J[:, 1, 2] = -ci * qx - si * qy
                J[:, 0, 3] = ci; J[:, 0, 4] = si; J[:, 1, 3] = -si; J[:, 1, 4] = ci
                RiT = np.stack([np.stack([ci, si], 1), np.stack([-si, ci], 1)], 1)       # Ri.T @ dRj @ m, as gbp_core
                dRj = np.stack([np.stack([-sj, -cj], 1), np.stack([cj, -sj], 1)], 1)
                J[:, :, 5] = ((RiT @ dRj) @ m[:, :, None])[:, :, 0]
                r = z - h; xs = x
            else:  # yaw
                h = (x[:, 5] - x[:, 2])[:, None]
                J = np.zeros((len(fid), 1, 6)); J[:, 0, 2] = -1; J[:, 0, 5] = 1
                r = z - h; r[:, 0] = _wrap(r[:, 0]); xs = x
            rob = self.robust[fid]
            if rob.any():
                rW = (r[:, None, :] @ W)[:, 0, :]                       # float(r @ W @ r), same association
                q = (rW[:, None, :] @ r[:, :, None])[:, 0, 0]
                mm = np.sqrt(np.maximum(q, 0.0))
                w = np.where(mm <= self.k[fid], 1.0, self.k[fid] / np.where(mm > 0, mm, 1.0))
                self.weight[fid[rob]] = w[rob]
                W = np.where(rob[:, None, None], W * np.where(rob, self.weight[fid], 1.0)[:, None, None], W)
            JT = np.swapaxes(J, 1, 2)
            JTW = JT @ W
            Lam = JTW @ J
            eta = (JTW @ ((J @ xs[:, :, None])[:, :, 0] + r)[:, :, None])[:, :, 0]
            nd = Lam.shape[1]
            self.Lam[fid] = 0.0; self.eta[fid] = 0.0
            self.Lam[fid, :nd, :nd] = Lam; self.eta[fid, :nd] = eta

    # --- factor -> variable messages (Factor.messages) for the given factors
    def messages(self, ids, cav_e, cav_L, damping):
        """cav_e/cav_L: (E, 3)/(E, 3, 3) cavities per edge (only edges of ids are read). Updates msg_e/msg_L."""
        if len(ids) == 0:
            return
        ar = self.arity[ids]
        u = ids[ar == 1]
        if len(u):
            e = self.first_edge[u]
            self.msg_e[e] = (1 - damping) * self.eta[u, :3] + damping * self.msg_e[e]
            self.msg_L[e] = (1 - damping) * self.Lam[u, :3, :3] + damping * self.msg_L[e]
        b = ids[ar == 2]
        if len(b):
            e0 = self.first_edge[b]; e1 = e0 + 1
            Lam = self.Lam[b]; eta = self.eta[b]
            new = []
            for a, ea, eb, sa, sb in ((0, e0, e1, slice(0, 3), slice(3, 6)), (1, e1, e0, slice(3, 6), slice(0, 3))):
                L_bb = Lam[:, sb, sb] + cav_L[eb]
                Lbb_inv = np.linalg.inv(L_bb + 1e-9 * np.eye(3))
                L_ab = np.ascontiguousarray(Lam[:, sa, sb]); L_ba = np.ascontiguousarray(Lam[:, sb, sa])
                e_b = eta[:, sb] + cav_e[eb]
                A = L_ab @ Lbb_inv
                mL = Lam[:, sa, sa] - A @ L_ba
                me = eta[:, sa] - (A @ e_b[:, :, None])[:, :, 0]
                new.append((ea, me, mL))
            for ea, me, mL in new:
                self.msg_e[ea] = (1 - damping) * me + damping * self.msg_e[ea]
                self.msg_L[ea] = (1 - damping) * mL + damping * self.msg_L[ea]


class ArrayChannel(CM.Channel):
    """pipeline.comm.Channel on fixed message slots (one per directed (factor, variable) crossing). Same model, same
    order of operations: send_batch = Channel.send called for each slot in the given order; deliver = Channel.deliver."""

    def __init__(self, base, src, dst, names, nfloats):
        super().__init__(cap_bytes=base.cap, loss=base.loss, delay_rounds=base.delay, seed=base.seed, profile=base.profile)
        self.rng = base.rng; self.round = base.round; self.link_delay = dict(base.link_delay)
        if base.pending or base.inflight or base.waiting or base.last_tx or base.link_delay:
            raise ValueError("ArrayChannel needs a fresh Channel")
        S = len(src)
        self.names = names; self.src = np.asarray(src); self.dst = np.asarray(dst)
        nr = len(names); self.link = self.src * nr + self.dst
        self.nb = CM.FLOAT_BYTES * np.asarray(nfloats)
        self.pend = np.zeros(S, bool); self.pfirst = np.zeros(S, int); self.pdone = np.zeros(S, int)
        self.pseq = np.zeros(S, int); self.seq = 0
        self.wait = np.zeros(S, bool)
        W = 15
        self.pval = np.zeros((S, W)); self.pcmp = np.zeros((S, 12)); self.wval = np.zeros((S, W)); self.wcmp = np.zeros((S, 12))
        self.last = np.zeros((S, 12)); self.has_last = np.zeros(S, bool)
        self.ncmp = np.asarray(nfloats)
        self.batches = []                 # [due_round, slots, values, first_rounds] in transmission order

    def send_batch(self, slots, values, cmps):
        if len(slots) == 0:
            return
        old = self.last[slots]; d = np.abs(cmps - old).max(1); scale = 1.0 + np.abs(old).max(1)
        same = self.has_last[slots] & (d <= CM.CHANGE_REL * scale)
        s = slots[same]
        if len(s):
            dele = self.pend[s] & (self.pdone[s] == 0)
            self.pend[s[dele]] = False
            self.wait[s] = False
            self.n["suppressed"] += len(s)
        ch = ~same; s = slots[ch]; v = values[ch]; c = cmps[ch]
        if not len(s):
            return
        self.n["enqueued"] += len(s)
        partly = self.pend[s] & (self.pdone[s] > 0)
        if partly.any():
            sp = s[partly]
            self.n["superseded"] += int(self.wait[sp].sum())
            self.wait[sp] = True; self.wval[sp] = v[partly]; self.wcmp[sp] = c[partly]
        inq = self.pend[s] & (self.pdone[s] == 0)
        if inq.any():
            sq = s[inq]; self.pval[sq] = v[inq]; self.pcmp[sq] = c[inq]; self.n["superseded"] += len(sq)
        new = ~self.pend[s]
        if new.any():
            sn = s[new]
            self.pend[sn] = True; self.pfirst[sn] = self.round; self.pdone[sn] = 0
            self.pseq[sn] = self.seq + np.arange(len(sn)); self.seq += len(sn)
            self.pval[sn] = v[new]; self.pcmp[sn] = c[new]

    def deliver(self, links=None):
        if links is not None:
            raise ValueError("ArrayChannel delivers on all links")
        cand = np.nonzero(self.pend)[0]
        if len(cand):
            order = cand[np.lexsort((self.pseq[cand], self.pfirst[cand], self.pdone[cand] == 0))]
            left = self.nb[order] - self.pdone[order]
            lk = self.link[order]
            if self.cap is None:
                comp = np.ones(len(order), bool); step = left.copy()
            else:
                pos = np.argsort(lk, kind="stable")                 # per-link sequences, transmission order kept
                lks = lk[pos]; ls = left[pos]
                starts = np.r_[0, np.nonzero(np.diff(lks))[0] + 1]
                room0 = np.array([self.cap - self.used.get(self._lname(l), 0) for l in lks[starts]])
                cs = np.cumsum(ls); grp = np.repeat(np.arange(len(starts)), np.diff(np.r_[starts, len(lks)]))
                base = np.r_[0, cs][starts][grp]
                within = cs - base; before = within - ls
                r0 = room0[grp]
                comp_s = within <= r0
                part_s = (~comp_s) & (before < r0) & (r0 > 0)
                step_s = np.where(comp_s, ls, np.where(part_s, r0 - before, 0))
                comp = np.zeros(len(order), bool); comp[pos] = comp_s
                step = np.zeros(len(order), int); step[pos] = step_s
            sent = step > 0
            if sent.any():
                ul, inv = np.unique(lk[sent], return_inverse=True)
                for l, b in zip(ul, np.bincount(inv, weights=step[sent])):
                    ln = self._lname(l); self.used[ln] = self.used.get(ln, 0) + int(b); self.tx_bytes[ln[0]] += int(b)
            part = sent & ~comp
            if part.any():
                self.pdone[order[part]] += step[part]
            done = order[comp]
            if len(done):
                self.pend[done] = False
                self.last[done] = self.pcmp[done]; self.has_last[done] = True
                vals = self.pval[done].copy(); firsts = self.pfirst[done].copy()
                for si, c in zip(*np.unique(self.src[done], return_counts=True)):
                    self.tx_msgs[self.names[si]] += int(c)
                self.n["transmitted"] += len(done)
                w = self.wait[done]
                if w.any():
                    sw = done[w]
                    self.pend[sw] = True; self.pval[sw] = self.wval[sw]; self.pcmp[sw] = self.wcmp[sw]
                    self.pfirst[sw] = self.round; self.pdone[sw] = 0
                    self.pseq[sw] = self.seq + np.arange(len(sw)); self.seq += len(sw)
                    self.wait[sw] = False
                keep = np.ones(len(done), bool)
                if self.loss:
                    draws = np.array([self.rng.random() for _ in range(len(done))])
                    lost = draws < self.loss; keep = ~lost
                    for si, c in zip(*np.unique(self.src[done[lost]], return_counts=True)):
                        self.lost_msgs[self.names[si]] += int(c)
                    self.n["lost"] += int(lost.sum())
                if keep.any():
                    self.batches.append([self.round + self.delay, done[keep], vals[keep], firsts[keep]])
        out_s, out_v = [], []
        while self.batches and self.batches[0][0] <= self.round:
            _, s, v, f = self.batches.pop(0)
            out_s.append(s); out_v.append(v)
            ud, inv = np.unique(self.dst[s], return_inverse=True)
            for di, b, c in zip(ud, np.bincount(inv, weights=self.nb[s]), np.bincount(inv)):
                self.rx_bytes[self.names[di]] += int(b); self.rx_msgs[self.names[di]] += int(c)
            for a, c in zip(*np.unique(self.round - f, return_counts=True)):
                self.age[int(a)] += int(c)
            self.n["delivered"] += len(s)
        if not out_s:
            return np.zeros(0, int), np.zeros((0, 15))
        return np.concatenate(out_s), np.concatenate(out_v)

    def _lname(self, l):
        nr = len(self.names)
        return (self.names[l // nr], self.names[l % nr])

    def settled(self):
        return not self.pend.any() and not self.batches and not self.wait.any()


def _flat_msg(e, L, mu=None):
    """Channel numbers of a GBP message: eta, upper triangle of Lambda (and the mean for variable-to-factor)."""
    parts = [e, L[:, TRIU[0], TRIU[1]]] + ([mu] if mu is not None else [])
    return np.concatenate(parts, 1)


class _Solver:
    def __init__(self, graph, channel=None, agents=None):
        self.g = graph
        self.vars = list(graph.mu)
        self.vidx = {v: i for i, v in enumerate(self.vars)}
        self.mu = np.array([graph.mu[v] for v in self.vars], float).reshape(-1, 3)
        self.F = _Factors(graph, self.vidx)
        self.ch = None
        if channel is not None:
            self._comm_setup(channel, agents)

    def _comm_setup(self, channel, agents):
        if not agents:
            raise ValueError("a channel needs the robot names (agents)")
        var_owner, fac_owner = CM.owners(self.g, list(agents))
        names = list(agents)
        for o in set(var_owner.values()) | set(fac_owner):
            if o not in names:
                names.append(o)
        ni = {n: i for i, n in enumerate(names)}
        F = self.F
        host = np.array([ni[fac_owner[i]] for i in range(F.n)])
        vown = np.array([ni[var_owner[v]] for v in self.vars])
        self.remote = vown[F.edge_var] != host[F.edge_fac]               # per edge
        per_fac = np.bincount(F.edge_fac[self.remote], minlength=F.n)
        if per_fac.max(initial=0) > 1:
            raise ValueError("gbp_fast: a factor with two remote variables (set order would matter)")
        self.fac_remote = per_fac > 0
        self.redges = np.nonzero(self.remote)[0]                         # remote edge r -> edge id
        self.rpos = np.full(F.E, -1); self.rpos[self.redges] = np.arange(len(self.redges))
        R = len(self.redges)
        src = np.r_[vown[F.edge_var[self.redges]], host[F.edge_fac[self.redges]]]
        dst = np.r_[host[F.edge_fac[self.redges]], vown[F.edge_var[self.redges]]]
        nfl = np.r_[np.full(R, 12), np.full(R, 9)]
        self.ch = ArrayChannel(channel, src, dst, names, nfl)
        self.base_channel = channel
        self.rx_e = np.zeros((R, 3)); self.rx_L = np.zeros((R, 3, 3))           # variable side: delivered f->v
        self.rcav_e = np.zeros((R, 3)); self.rcav_L = np.zeros((R, 3, 3)); self.has_rcav = np.zeros(R, bool)
        self.rmu = np.zeros((R, 3)); self.has_rmu = np.zeros(R, bool)

    # --- helpers
    def _x(self, ids):
        """Linearisation points (gbp_core.Graph._x): own means; remote variables at their last delivered mean."""
        F = self.F
        X = np.zeros((len(ids), 6))
        for a in (0, 1):
            vi = F.var_of[ids, a]; ok = vi >= 0
            X[ok, 3 * a:3 * a + 3] = self.mu[vi[ok]]
        if self.ch is not None and len(ids):
            for a in (0, 1):
                e = F.first_edge[ids] + a
                ok = (F.arity[ids] > a)
                ok[ok] &= self.remote[e[ok]]
                if not ok.any():
                    continue
                r = self.rpos[e[ok]]; rows = np.nonzero(ok)[0]
                hm = self.has_rmu[r]
                X[rows[hm], 3 * a:3 * a + 3] = self.rmu[r[hm]]
                nh = ~hm; hx = F.has_x0[ids[rows[nh]]]
                X[rows[nh][hx], 3 * a:3 * a + 3] = F.x0[ids[rows[nh][hx]], 3 * a:3 * a + 3]
        return X

    def _beliefs(self):
        F = self.F
        me, mL = F.msg_e, F.msg_L
        if self.ch is not None:
            me = me.copy(); mL = mL.copy()
            me[self.redges] = self.rx_e; mL[self.redges] = self.rx_L
        be = np.zeros((len(self.vars), 3)); bL = np.zeros((len(self.vars), 3, 3))
        np.add.at(be, F.edge_var, me); np.add.at(bL, F.edge_var, mL)
        return be, bL

    def _comm_iteration(self, be, bL, damping, relinearise, beta):
        F, ch = self.F, self.ch
        relins = 0
        R = len(self.redges)
        # variable -> factor across robots (every remote edge, edge order)
        ev = F.edge_var[self.redges]
        ve = be[ev] - self.rx_e; vL = bL[ev] - self.rx_L
        vals = np.zeros((R, 15)); vals[:, :3] = ve; vals[:, 3:12] = vL.reshape(R, 9); vals[:, 12:] = self.mu[ev]
        cmp = np.zeros((R, 12)); cmp[:] = _flat_msg(ve, vL, self.mu[ev])
        ch.send_batch(np.arange(R), vals, cmp)
        cav_e = be[F.edge_var] - F.msg_e; cav_L = bL[F.edge_var] - F.msg_L    # local cavities (remote ones replaced)
        self._apply(*ch.deliver())
        speak = np.ones(F.n, bool)
        rf = F.edge_fac[self.redges]
        speak[rf[~self.has_rcav]] = False
        ids = np.nonzero(speak)[0]
        if relinearise:
            rem = ids[self.fac_remote[ids]]
            if len(rem):
                X = self._x(rem)
                mv = np.abs(X - F.x0[rem]).max(1) > beta
                F.linearise(rem[mv], X[mv]); relins += int(mv.sum())
        cav_e[self.redges] = self.rcav_e; cav_L[self.redges] = self.rcav_L
        F.messages(ids, cav_e, cav_L, damping)
        rs = np.nonzero(speak[rf])[0]                                            # f2v for factors that spoke
        e = self.redges[rs]
        vals = np.zeros((len(rs), 15)); vals[:, :3] = F.msg_e[e]; vals[:, 3:12] = F.msg_L[e].reshape(-1, 9)
        cmp = np.zeros((len(rs), 12)); cmp[:, :9] = _flat_msg(F.msg_e[e], F.msg_L[e])
        ch.send_batch(R + rs, vals, cmp)
        self._apply(*ch.deliver())
        ch.next_round()
        return relins

    def _apply(self, slots, vals):
        if not len(slots):
            return
        R = len(self.redges)
        rev = slots[::-1]; _, first = np.unique(rev, return_index=True)            # last delivery of a slot wins
        keep = len(slots) - 1 - first
        slots = slots[keep]; vals = vals[keep]
        v2f = slots < R
        r = slots[v2f]; v = vals[v2f]
        self.rcav_e[r] = v[:, :3]; self.rcav_L[r] = v[:, 3:12].reshape(-1, 3, 3); self.has_rcav[r] = True
        self.rmu[r] = v[:, 12:15]; self.has_rmu[r] = True
        r = slots[~v2f] - R; v = vals[~v2f]
        self.rx_e[r] = v[:, :3]; self.rx_L[r] = v[:, 3:12].reshape(-1, 3, 3)

    def flood(self, max_iters=500, damping=0.5, tol=1e-5, relinearise=True, beta=0.01, log=None, min_iters=10):
        F = self.F
        relins = 0
        allf = np.arange(F.n)
        F.linearise(allf, self._x(allf))
        change = float("inf"); it = 0
        local = allf if self.ch is None else allf[~self.fac_remote]
        for it in range(1, max_iters + 1):
            be, bL = self._beliefs()
            if self.ch is None:
                F.messages(allf, be[F.edge_var] - F.msg_e, bL[F.edge_var] - F.msg_L, damping)
            else:
                relins += self._comm_iteration(be, bL, damping, relinearise, beta)
            be, bL = self._beliefs()
            new = np.linalg.solve(bL, be[:, :, None])[:, :, 0]
            change = float(np.abs(new - self.mu).max()) if len(new) else 0.0
            self.mu = new
            if relinearise:
                X = self._x(local)
                mv = np.abs(X - F.x0[local]).max(1) > beta
                F.linearise(local[mv], X[mv]); relins += int(mv.sum())
            if log and (it % 50 == 0 or it == 1):
                log(f"[gbp] iter {it}: max mean change {change:.2e}")
            settled = self.ch is None or self.ch.settled()
            if change < tol and it >= min_iters and settled:
                break
        settled = self.ch is None or self.ch.settled()
        return {"iterations": it, "max_mean_change": change, "converged": change < tol and settled,
                "relinearisations": relins}


def solve(graph, max_iters=500, damping=0.5, tol=1e-5, relinearise=True, beta=0.01, log=None, loading=0.0,
          outer_iters=100, outer_tol=1e-4, channel=None, agents=None, loading_adapt=False, loading_min=1e-3,
          loading_max=10.0):
    """Drop-in for gbp_core.Graph.solve (same arguments, same result dict, same side effects on graph)."""
    if loading_adapt:
        raise NotImplementedError("gbp_fast: loading_adapt (off in every reported run) is only in gbp_core")
    if loading <= 0:
        S = _Solver(graph, channel, agents)
        res = S.flood(max_iters, damping, tol, relinearise, beta, log)
        _write_back(graph, S)
        if S.ch is not None:
            _copy_stats(channel, S.ch)
        return res
    load = {}
    for v in list(graph.mu):
        load[v] = graph.add(G.Prior([v], graph.mu[v], np.zeros((DIM, DIM)), kind="loading"))
    S = _Solver(graph, channel, agents)
    F = S.F
    lid = np.array([len(graph.factors) - len(load) + i for i in range(len(load))])   # loading factors, var order
    lvar = F.edge_var[F.first_edge[lid]]
    nonload = np.arange(F.n - len(load))
    total = relins = 0; outer_change = float("inf"); res = {}; lam = float(loading)
    for outer in range(1, outer_iters + 1):
        F.linearise(nonload, S._x(nonload))
        diag = np.zeros((len(S.vars), 3))
        ne = F.first_edge[nonload]
        dl = np.diagonal(F.Lam[nonload], axis1=1, axis2=2)                   # (n, 6)
        e_all = np.concatenate([ne + a for a in (0, 1)]); keep = np.concatenate([F.arity[nonload] > a for a in (0, 1)])
        d_all = np.concatenate([dl[:, 3 * a:3 * a + 3] for a in (0, 1)])
        order = np.argsort(e_all[keep], kind="stable")                         # factor order, slot order
        np.add.at(diag, F.edge_var[e_all[keep]][order], d_all[keep][order])
        rows = np.arange(len(lid))
        F.z["prior"][np.searchsorted(F.types["prior"], lid)] = S.mu[lvar]
        Wl = np.zeros((len(lid), 3, 3)); Wl[:, [0, 1, 2], [0, 1, 2]] = lam * np.maximum(diag[lvar], 1e-12)
        F.W["prior"][np.searchsorted(F.types["prior"], lid)] = Wl
        X = np.zeros((len(lid), 6)); X[:, :3] = S.mu[lvar]
        F.linearise(lid, X)
        start = S.mu.copy()
        res = S.flood(max_iters, damping, tol, relinearise, beta, None)
        total += res["iterations"]; relins += res["relinearisations"]
        outer_change = float(np.abs(S.mu - start).max())
        if log:
            log(f"[gbp] outer {outer}: {res['iterations']} inner iterations, mean moved {outer_change:.2e}")
        if outer_change < outer_tol and res["converged"]:
            break
    _write_back(graph, S)
    if S.ch is not None:
        _copy_stats(channel, S.ch)
    for f in load.values():
        graph.factors.remove(f)
    graph.adj = {v: [] for v in graph.mu}
    for i, f in enumerate(graph.factors):
        for v in f.vars:
            graph.adj[v].append(i)
    return {"iterations": total, "max_mean_change": outer_change, "converged": outer_change < outer_tol and
            res.get("converged", False), "relinearisations": relins, "outer_iterations": outer, "loading": loading}


def _write_back(graph, S):
    for i, v in enumerate(S.vars):
        graph.mu[v] = S.mu[i].copy()
    F = S.F
    for i, f in enumerate(graph.factors):
        f.weight = float(F.weight[i])
        f.x0 = F.x0[i, :3 * len(f.vars)].copy()
        nd = 3 * len(f.vars)
        f._Lam = F.Lam[i, :nd, :nd].copy(); f._eta = F.eta[i, :nd].copy()
        for a, v in enumerate(f.vars):
            e = F.first_edge[i] + a
            f.msgs[v] = (F.msg_e[e].copy(), F.msg_L[e].copy())


def _copy_stats(channel, ac):
    """Carry the array channel's counters back into the caller's Channel so ch.stats() reports this run."""
    for a in ("n", "tx_bytes", "rx_bytes", "tx_msgs", "rx_msgs", "lost_msgs", "hist", "round_max", "age"):
        setattr(channel, a, getattr(ac, a))
    channel.links_seen = ac.links_seen; channel.round = ac.round; channel.used = ac.used
    channel.pending = {} if not ac.pend.any() else {("array", int(s)): None for s in np.nonzero(ac.pend)[0]}
    channel.inflight = [None] * sum(len(b[1]) for b in ac.batches)
    channel.waiting = {}
