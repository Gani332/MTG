"""Standard Gaussian Belief Propagation (GBP) for planar pose graphs.

Textbook synchronous GBP on a factor graph, following:
  A. J. Davison, J. Ortiz, "FutureMapping 2: Gaussian Belief Propagation for Spatial AI", arXiv:1910.14139 (2019)
  J. Ortiz, T. Evans, A. J. Davison, "A visual introduction to Gaussian Belief Propagation", arXiv:2107.02308 (2021)

* Variables: planar poses x = (x, y, theta) in an absolute frame; each holds a Gaussian belief in information form
  (eta, Lambda) with mean mu = Lambda^-1 eta. Theta is an unbounded real; only factor residuals are angle-wrapped.
* Factors: a measurement z with model h(x_vars) and noise precision W. Each iteration a factor is linearised at the
  current means x0 of its variables (relinearisation), giving a Gaussian over its absolute variables:
      J = dh/dx(x0),  r = z (-) h(x0)  (angles wrapped)
      Lambda_f = J^T W J,   eta_f = J^T W (J x0 + r)
* Robustness: Huber kernel on the Mahalanobis residual m = sqrt(r^T W r): if m > k the factor precision is scaled by
  k / m (Ortiz et al. 2021, Sec. "robust factors"); k is the only robustness parameter.
* Messages: variable-to-factor = belief / last factor-to-variable message (the cavity); factor-to-variable =
  factor Gaussian times the incoming cavities of the factor's OTHER variables, marginalised onto the target by the
  Schur complement. Factor-to-variable messages are damped: m = (1 - d) m_new + d m_old  (d = damping in [0, 1)).
* Schedule: synchronous ("flooding"): all factors compute messages from the previous iteration's beliefs, then all
  beliefs are updated. Stop when the largest change in any mean is below tol, or after max_iters.
No global objective, line search, clamping or re-projection is used: every update is a local GBP message.

* Convergence on non-walk-summable graphs (optional, loading > 0): walk-summability (spectral radius of the normalised
  |R| < 1) is sufficient for synchronous GBP to converge, not necessary. Planar pose graphs are typically not
  walk-summable even as a single odometry chain (heading couples strongly into position; S4: radius 1.05 scalar,
  1.19 block-normalised); GBP is still exact on loop-free graphs, but with many inter-robot loops (S4 six-robot run:
  hundreds of tag sightings) plain synchronous GBP diverged whatever the damping. Diagonal loading (D. Johnson, D. Bickson, D. Dolev, "Fixing convergence of
  Gaussian belief propagation", ISIT 2009): an outer loop adds to every variable a unary prior centred on its current
  mean with precision loading x that variable's own diagonal information, runs GBP to convergence, re-centres the
  priors and repeats. At the outer fixed point every loading prior has zero residual, so the solution is that of the
  unloaded graph; only the iteration is made convergent. The loading priors are purely local (each variable's own
  information), so the method stays fully distributed. loading = 0 is plain synchronous GBP.
"""
import math

import numpy as np

DIM = 3   # (x, y, theta)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def face_yaw_in_keyframes(normal_in_anchor_body, anchor_motion_yaw, floating_motion_yaw):
    """Move a face-normal heading from observation time into both robots' keyframe frames."""
    return wrap(normal_in_anchor_body + anchor_motion_yaw - floating_motion_yaw)


def resolve_quarter_turn_yaw(observed_normal_angle, yaw_estimate, min_margin):
    """Choose the closest of four face-normal yaw hypotheses, or reject an ambiguous choice."""
    candidates = [wrap(observed_normal_angle - k * math.pi / 2) for k in range(4)]
    ranked = sorted((abs(wrap(candidate - yaw_estimate)), candidate) for candidate in candidates)
    margin = ranked[1][0] - ranked[0][0]
    return (ranked[0][1] if margin >= min_margin else None), margin


def rot(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


class Factor:
    """Base factor. Subclasses implement h(x) -> prediction and jac(x) -> (dim_z, DIM * n_vars)."""
    angle_idx = ()   # indices of z that are angles (residual wrapped)

    def __init__(self, var_ids, z, W, robust_k=None, kind="factor"):
        self.vars = list(var_ids)
        self.z = np.asarray(z, float)
        self.W = np.asarray(W, float)
        self.k = robust_k
        self.kind = kind
        n = DIM * len(self.vars)
        self.msgs = {v: (np.zeros(DIM), np.zeros((DIM, DIM))) for v in self.vars}   # factor -> variable
        self.weight = 1.0
        self.x0 = None   # current linearisation point
        self._eta = np.zeros(n); self._Lam = np.zeros((n, n))

    def residual(self, x):
        r = self.z - self.h(x)
        for i in self.angle_idx:
            r[i] = wrap(r[i])
        return r

    def linearise(self, x):
        """x: stacked means of this factor's variables."""
        self.x0 = np.array(x, float)
        J = self.jac(x)
        r = self.residual(x)
        W = self.W
        if self.k is not None:
            m = math.sqrt(max(float(r @ W @ r), 0.0))
            self.weight = 1.0 if m <= self.k else self.k / m
            W = W * self.weight
        self._Lam = J.T @ W @ J
        self._eta = J.T @ W @ (J @ x + r)

    def messages(self, cavities, damping):
        """cavities: {var: (eta, Lam)} = belief of var divided by this factor's last message to var."""
        n = len(self.vars)
        eta = self._eta.copy(); Lam = self._Lam.copy()
        for a, v in enumerate(self.vars):
            ce, cL = cavities[v]
            eta[DIM * a:DIM * (a + 1)] += ce
            Lam[DIM * a:DIM * (a + 1), DIM * a:DIM * (a + 1)] += cL
        out = {}
        for a, v in enumerate(self.vars):
            ia = slice(DIM * a, DIM * (a + 1))
            if n == 1:
                me, mL = self._eta.copy(), self._Lam.copy()
            else:
                ib = np.r_[0:DIM * a, DIM * (a + 1):DIM * n]
                # the target's own cavity is excluded from the message (it is the factor's info only on that block)
                e_a = self._eta[ia]; L_aa = self._Lam[ia, ia]
                e_b = eta[ib]; L_ab = Lam[ia][:, ib]; L_ba = Lam[ib][:, ia]; L_bb = Lam[np.ix_(ib, ib)]
                Lbb_inv = np.linalg.inv(L_bb + 1e-9 * np.eye(len(ib)))   # numerical ridge only
                mL = L_aa - L_ab @ Lbb_inv @ L_ba
                me = e_a - L_ab @ Lbb_inv @ e_b
            oe, oL = self.msgs[v]
            out[v] = ((1 - damping) * me + damping * oe, (1 - damping) * mL + damping * oL)
        self.msgs = out
        return out


class Prior(Factor):
    """Unary prior on a pose: z = (x, y, theta)."""
    angle_idx = (2,)

    def h(self, x):
        return x.copy()

    def jac(self, x):
        return np.eye(DIM)


class Between(Factor):
    """Relative pose z = x_i^-1 * x_j in SE(2): (dx, dy) in frame i, dtheta."""
    angle_idx = (2,)

    def h(self, x):
        xi, xj = x[:3], x[3:]
        d = rot(xi[2]).T @ (xj[:2] - xi[:2])
        return np.array([d[0], d[1], xj[2] - xi[2]])

    def jac(self, x):
        xi, xj = x[:3], x[3:]
        c, s = math.cos(xi[2]), math.sin(xi[2])
        dx, dy = xj[0] - xi[0], xj[1] - xi[1]
        J = np.zeros((3, 6))
        J[0, :3] = [-c, -s, -s * dx + c * dy]; J[0, 3:5] = [c, s]
        J[1, :3] = [s, -c, -c * dx - s * dy];  J[1, 3:5] = [-s, c]
        J[2, 2] = -1; J[2, 5] = 1
        return J


class PointInFrame(Factor):
    """Point fixed to pose j (offset m_j in j's frame) observed in pose i's frame:
    z = R(theta_i)^T (p_j + R(theta_j) m_j - p_i). Position-only (no relative heading)."""

    def __init__(self, var_ids, z, W, offset_j, robust_k=None, kind="sighting"):
        super().__init__(var_ids, z, W, robust_k, kind)
        self.m = np.asarray(offset_j, float)

    def h(self, x):
        xi, xj = x[:3], x[3:]
        q = xj[:2] + rot(xj[2]) @ self.m - xi[:2]
        return rot(xi[2]).T @ q

    def jac(self, x):
        xi, xj = x[:3], x[3:]
        Ri, Rj = rot(xi[2]), rot(xj[2])
        q = xj[:2] + Rj @ self.m - xi[:2]
        dRi_T = np.array([[-math.sin(xi[2]), math.cos(xi[2])], [-math.cos(xi[2]), -math.sin(xi[2])]])
        dRj = np.array([[-math.sin(xj[2]), -math.cos(xj[2])], [math.cos(xj[2]), -math.sin(xj[2])]])
        J = np.zeros((2, 6))
        J[:, 0:2] = -Ri.T
        J[:, 2] = dRi_T @ q
        J[:, 3:5] = Ri.T
        J[:, 5] = Ri.T @ dRj @ self.m
        return J


class YawBetween(Factor):
    """Relative heading z = theta_j - theta_i, measured modulo 2*pi after face disambiguation."""
    angle_idx = (0,)

    def h(self, x):
        return np.array([x[5] - x[2]])

    def jac(self, x):
        J = np.zeros((1, 6))
        J[0, 2] = -1
        J[0, 5] = 1
        return J


class Graph:
    def __init__(self):
        self.mu = {}          # var -> mean (3,)
        self.factors = []
        self.adj = {}         # var -> factor indices

    def add_var(self, v, init):
        self.mu[v] = np.asarray(init, float).copy()
        self.adj[v] = []

    def add(self, f):
        self.factors.append(f)
        for v in f.vars:
            self.adj[v].append(len(self.factors) - 1)
        return f

    def beliefs(self):
        out = {}
        for v, fs in self.adj.items():
            e = np.zeros(DIM); L = np.zeros((DIM, DIM))
            for i in fs:
                f = self.factors[i]
                rx = getattr(f, "rx", None)   # S6 channel: a remote variable sees only the delivered message
                me, mL = rx[v] if rx and v in rx else f.msgs[v]
                e += me; L += mL
            out[v] = (e, L)
        return out

    def solve(self, max_iters=500, damping=0.5, tol=1e-5, relinearise=True, beta=0.01, log=None, loading=0.0,
              outer_iters=100, outer_tol=1e-4, channel=None, agents=None, loading_adapt=False, loading_min=1e-3,
              loading_max=10.0):
        """Synchronous GBP (loading = 0), or diagonal-loaded GBP: outer iterations of synchronous GBP, each to
        convergence (max_iters, tol), with loading priors re-centred between them until the means move by less than
        outer_tol. Returns {"iterations", "max_mean_change", "converged", "relinearisations"} (+ "outer_iterations",
        "loading" when loaded); "iterations" counts all inner iterations.
        channel (pipeline.comm.Channel, with agents = robot names): S6 replay. Every message between a factor and a
        variable hosted on different robots goes through the channel; convergence also needs the channel settled.
        loading_adapt: Levenberg-Marquardt-style schedule for the loading (the fixed point does not depend on it, only
        the speed): an outer round whose inner GBP converged is accepted and the loading halved (floor loading_min);
        one that did not converge is rejected (means restored) and the loading quadrupled (cap loading_max)."""
        self._comm = None
        if loading <= 0:
            if channel is not None:
                self._comm_setup(channel, agents)
            try:
                return self._flood(max_iters, damping, tol, relinearise, beta, log)
            finally:
                self._comm_clear()
        load = {}
        for v in list(self.mu):
            load[v] = self.add(Prior([v], self.mu[v], np.zeros((DIM, DIM)), kind="loading"))
        if channel is not None:
            self._comm_setup(channel, agents)
        total = relins = 0; outer_change = float("inf"); res = {}; lam = float(loading); history = []
        for outer in range(1, outer_iters + 1):
            diag = {v: np.zeros(DIM) for v in self.mu}
            for f in self.factors:
                if f.kind == "loading":
                    continue
                f.linearise(self._x(f))
                for a, v in enumerate(f.vars):
                    diag[v] += np.diag(f._Lam)[DIM * a:DIM * (a + 1)]
            for v, f in load.items():
                f.z = self.mu[v].copy(); f.W = np.diag(lam * np.maximum(diag[v], 1e-12))
                f.linearise(self.mu[v])
            start = {v: m.copy() for v, m in self.mu.items()}
            if loading_adapt:
                saved = [{v: (e.copy(), L.copy()) for v, (e, L) in f.msgs.items()} for f in self.factors]
            res = self._flood(max_iters, damping, tol, relinearise, beta, None)
            total += res["iterations"]; relins += res["relinearisations"]
            outer_change = max(float(np.abs(self.mu[v] - start[v]).max()) for v in self.mu)
            if log:
                log(f"[gbp] outer {outer}: {res['iterations']} inner iterations, mean moved {outer_change:.2e}"
                    + (f", loading {lam:.3g}" if loading_adapt else ""))
            if loading_adapt:
                history.append(lam)
                if res["converged"]:
                    lam = max(lam * 0.5, loading_min)
                else:                                              # reject: restore the means, damp harder
                    for v in self.mu:
                        self.mu[v] = start[v]
                    for f, m in zip(self.factors, saved):
                        f.msgs = m
                    lam = min(lam * 4.0, loading_max); outer_change = float("inf")
                    continue
            if outer_change < outer_tol and res["converged"]:
                break
        self._comm_clear()
        for f in load.values():                                   # remove the loading priors again
            self.factors.remove(f)
        self.adj = {v: [] for v in self.mu}
        for i, f in enumerate(self.factors):
            for v in f.vars:
                self.adj[v].append(i)
        return {"iterations": total, "max_mean_change": outer_change, "converged": outer_change < outer_tol and
                res.get("converged", False), "relinearisations": relins, "outer_iterations": outer, "loading": loading,
                **({"loading_adapt": True, "loading_final": lam, "loading_rejected_rounds":
                    sum(1 for i in range(1, len(history)) if history[i] > history[i - 1])} if loading_adapt else {})}

    def _flood(self, max_iters=500, damping=0.5, tol=1e-5, relinearise=True, beta=0.01, log=None, min_iters=10):
        """Synchronous GBP. Convergence (largest mean change < tol) is only accepted after min_iters iterations:
        before messages have spread, beliefs can be pinned by unary priors and show no change although the graph has
        not been solved. A factor is relinearised when any of its variables' means has moved more than beta from
        that factor's linearisation point (Ortiz et al. 2021); beta = 0 relinearises every iteration, relinearise=False
        never. Returns {"iterations", "max_mean_change", "converged", "relinearisations"}."""
        relins = 0
        for f in self.factors:
            f.linearise(self._x(f))
        change = float("inf")
        it = 0
        for it in range(1, max_iters + 1):
            bel = self.beliefs()
            if self._comm is None:
                for f in self.factors:
                    cav = {}
                    for v in f.vars:
                        be, bL = bel[v]; me, mL = f.msgs[v]
                        cav[v] = (be - me, bL - mL)
                    f.messages(cav, damping)
            else:
                relins += self._comm_iteration(bel, damping, relinearise, beta)
            bel = self.beliefs()
            change = 0.0
            for v, (e, L) in bel.items():
                new = np.linalg.solve(L, e)
                change = max(change, float(np.abs(new - self.mu[v]).max()))
                self.mu[v] = new
            if relinearise:
                for f in self.factors:
                    if self._comm is not None and f.remote:
                        continue              # relinearised when the remote means arrive (_comm_iteration)
                    x = self._x(f)
                    if float(np.abs(x - f.x0).max()) > beta:
                        f.linearise(x); relins += 1
            if log and (it % 50 == 0 or it == 1):
                log(f"[gbp] iter {it}: max mean change {change:.2e}")
            settled = self._comm is None or self._comm[0].settled()
            if change < tol and it >= min_iters and settled:
                break
        return {"iterations": it, "max_mean_change": change, "converged": change < tol and settled,
                "relinearisations": relins}

    # --- S6 channel (pipeline.comm); unused unless solve(channel=...)
    def _x(self, f):
        """Linearisation point of f: own robot's means, and the last delivered mean of each remote variable."""
        remote = getattr(f, "remote", None) if self._comm is not None else None
        if not remote:
            return np.concatenate([self.mu[v] for v in f.vars])
        parts = []
        for a, v in enumerate(f.vars):
            if v not in remote:
                parts.append(self.mu[v])
            elif v in f.rmu:
                parts.append(f.rmu[v])
            else:
                parts.append(f.x0[DIM * a:DIM * (a + 1)] if f.x0 is not None else self.mu[v])
        return np.concatenate(parts)

    def _comm_setup(self, channel, agents):
        from pipeline.comm import owners
        if not agents:
            raise ValueError("a channel needs the robot names (agents)")
        var_owner, fac_owner = owners(self, list(agents))
        for i, f in enumerate(self.factors):
            f.host = fac_owner[i]
            f.remote = {v for v in f.vars if var_owner[v] != f.host}
            f.rx = {v: (np.zeros(DIM), np.zeros((DIM, DIM))) for v in f.remote}   # variable side: delivered f->v
            f.rcav = {}                                                          # factor side: delivered v->f cavity
            f.rmu = {}                                                           # factor side: delivered mean
        self._comm = (channel, var_owner)

    def _comm_clear(self):
        if self._comm is None:
            return
        for f in self.factors:
            for a in ("host", "remote", "rx", "rcav", "rmu"):
                if hasattr(f, a):
                    delattr(f, a)
        self._comm = None

    def _comm_iteration(self, bel, damping, relinearise, beta):
        ch, var_owner = self._comm
        relins = 0
        local_cav = []
        for i, f in enumerate(self.factors):
            cav = {}
            for v in f.vars:
                be, bL = bel[v]
                if v in f.remote:   # computed on the variable's robot, against what it last received from f
                    me, mL = f.rx[v]
                    ch.send(var_owner[v], f.host, ("v2f", i, v), (be - me, bL - mL, self.mu[v]))
                else:
                    me, mL = f.msgs[v]
                    cav[v] = (be - me, bL - mL)
            local_cav.append(cav)
        self._comm_apply(ch.deliver())
        for i, f in enumerate(self.factors):
            if f.remote and len(f.rcav) < len(f.remote):
                continue                      # nothing yet from a remote variable: the factor cannot speak
            if f.remote and relinearise:      # same rule as _flood, at the newest means this robot has
                x = self._x(f)
                if float(np.abs(x - f.x0).max()) > beta:
                    f.linearise(x); relins += 1
            cav = local_cav[i]
            for v in f.remote:
                cav[v] = f.rcav[v]
            out = f.messages(cav, damping)
            for v in f.remote:
                ch.send(f.host, var_owner[v], ("f2v", i, v), out[v])
        self._comm_apply(ch.deliver())
        ch.next_round()
        return relins

    def _comm_apply(self, delivered):
        """Store delivered messages; either kind can arrive in either half of an iteration (delay, fragmentation)."""
        for _, _, (kind, i, v), val in delivered:
            f = self.factors[i]
            if kind == "v2f":
                f.rcav[v] = (val[0], val[1]); f.rmu[v] = np.asarray(val[2], float)
            else:
                f.rx[v] = val

    def chi2(self):
        tot = 0.0
        for f in self.factors:
            r = f.residual(np.concatenate([self.mu[v] for v in f.vars]))
            tot += float(r @ f.W @ r)
        return tot
