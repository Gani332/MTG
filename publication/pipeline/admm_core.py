"""Consensus ADMM for multi-robot planar pose graphs, on the same factor objects as pipeline.gbp_core.

General-form consensus ADMM (S. Boyd, N. Parikh, E. Chu, B. Peleato, J. Eckstein, "Distributed optimization and
statistical learning via the alternating direction method of multipliers", Found. Trends Mach. Learn. 3(1), 2011,
Sec. 7.2), scaled form:

* Agents: one per robot. Every factor is assigned to one agent (its first robot variable: the observing robot for
  inter-robot factors; the owner for priors). An agent holds a local copy x_i,v of every variable v its factors touch.
  A variable held by more than one agent (an inter-robot link or a shared landmark) is a separator with a global
  consensus value z_v; every other variable is purely local.
* x-update (each agent, in parallel, using only its own factors and the current z, u):
      minimise  sum_f rho(r_f(x_i))  +  sum_{v shared} 1/2 || x_i,v - z_v + u_i,v ||^2_{P_v}
  by local_steps Gauss-Newton steps (inexact ADMM). rho(.) is the same Huber kernel as GBP (threshold k on the
  Mahalanobis residual, applied by reweighting), so both back ends minimise the same robust objective.
* z-update: z_v = mean over the agents holding v of (x_i,v + u_i,v); the heading is averaged on the circle around the
  previous z_v.
* u-update: u_i,v += x_i,v - z_v (heading difference wrapped).
* Penalty: P_v = rho * diag(information of v from all factors at the start), so rho is unit-free and comparable across
  variables (metres vs radians). Residual balancing (Boyd Sec. 3.4.1, mu = 10, tau = 2) adapts rho when adapt=True;
  u is rescaled with it.
* Stop when the primal residual max|x_i,v - z_v| and the dual residual max|z_v - z_v,prev| are both below tol
  (metres / radians), or after max_iters. Only separator values (z) cross agent boundaries, so the method is
  distributed: each agent needs its own factors plus the z of the variables it shares.
* Gauge: with a soft gauge prior (gbp's gauge_sigma 1 m / 1 rad) the map's absolute placement is almost
  unconstrained, and ADMM moves along that direction very slowly, so it can stop with the map rigidly offset from the
  centralised optimum (0.3 m / 9 deg in the 2-robot test) while its shape matches it to < 0.1 mm. Aligned ATE is
  unaffected; unaligned comparisons against GBP are not meaningful.
"""
import math
from collections import defaultdict

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

from pipeline.gbp_core import DIM, wrap


def _diff(a, b):
    d = np.asarray(a, float) - np.asarray(b, float)
    d[2] = wrap(d[2])
    return d


def _owner(f, default):
    for v in f.vars:
        if isinstance(v, tuple) and v and v[0] != "L":
            return v[0]
    return default


def partition(graph, agents):
    """Assign factors to agents; returns (factors per agent, variables per agent, holders per variable)."""
    first_holder = {}
    for f in graph.factors:
        a = _owner(f, None)
        if a is not None:
            for v in f.vars:
                first_holder.setdefault(v, a)
    fac = defaultdict(list)
    for f in graph.factors:
        a = _owner(f, None) or first_holder.get(f.vars[0], agents[0])   # e.g. a prior on a landmark
        fac[a].append(f)
    var = {a: sorted({v for f in fac[a] for v in f.vars}, key=repr) for a in agents}
    holders = defaultdict(list)
    for a in agents:
        for v in var[a]:
            holders[v].append(a)
    return fac, var, holders


def gauss_newton_step(factors, xs, idx, penalty=None, lm=1e-6, max_step=None):
    """One robust Gauss-Newton step on the local problem. xs: {var: x}; idx: {var: column block}.
    penalty: {var: (P, e)} adds 1/2 (x - c)^T P (x - c) with current offset e = x - c.
    max_step (optional trust region): the whole step is scaled down so no component exceeds it (m or rad); None keeps
    the plain Gauss-Newton step."""
    n = DIM * len(idx)
    rows, cols, vals = [], [], []
    b = np.zeros(n)
    for f in factors:
        x = np.concatenate([xs[v] for v in f.vars])
        J = f.jac(x); r = f.residual(x); W = f.W
        if f.k is not None:
            m = math.sqrt(max(float(r @ W @ r), 0.0))
            f.weight = 1.0 if m <= f.k else f.k / m
            W = W * f.weight
        H = J.T @ W @ J; g = J.T @ W @ r
        cols_f = np.concatenate([np.arange(DIM * idx[v], DIM * idx[v] + DIM) for v in f.vars])
        rr, cc = np.meshgrid(cols_f, cols_f, indexing="ij")
        rows.append(rr.ravel()); cols.append(cc.ravel()); vals.append(H.ravel())
        b[cols_f] += g
    for v, (P, e) in (penalty or {}).items():
        c = np.arange(DIM * idx[v], DIM * idx[v] + DIM)
        rr, cc = np.meshgrid(c, c, indexing="ij")
        rows.append(rr.ravel()); cols.append(cc.ravel()); vals.append(P.ravel())
        b[c] -= P @ e
    diag = np.arange(n)
    rows.append(diag); cols.append(diag); vals.append(np.full(n, lm))
    H = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n)).tocsc()
    dx = spsolve(H, b)
    if max_step is not None and n:
        big = float(np.abs(dx).max())
        if big > max_step:
            dx = dx * (max_step / big)
    for v, i in idx.items():
        xs[v] = xs[v] + dx[DIM * i:DIM * i + DIM]
    return float(np.abs(dx).max()) if n else 0.0


def _robust_cost(factors, xs, penalty=None):
    """Total robust (Huber) cost of the local problem, as GTSAM evaluates it: 1/2 m^2 inside the Huber threshold k,
    k m - 1/2 k^2 outside (m = Mahalanobis norm of the residual); plus the penalty terms."""
    c = 0.0
    for f in factors:
        r = f.residual(np.concatenate([xs[v] for v in f.vars]))
        m2 = max(float(r @ f.W @ r), 0.0)
        c += 0.5 * m2 if f.k is None or m2 <= f.k ** 2 else f.k * math.sqrt(m2) - 0.5 * f.k ** 2
    for v, (P, e) in (penalty or {}).items():
        c += 0.5 * float(e @ P @ e)
    return c


def levenberg_marquardt(factors, xs, idx, max_iters=100, rel_tol=1e-5, abs_tol=1e-5, lam0=1e-5, lam_factor=10.0,
                        lam_max=1e5):
    """Levenberg-Marquardt on the local problem to convergence, with GTSAM's LevenbergMarquardtParams defaults
    (maxIterations 100, relative/absolute error tolerance 1e-5, lambdaInitial 1e-5, lambdaFactor 10, lambdaUpperBound
    1e5; damping lambda * I). This is the local solver of the reference MESA code (rpl-cmu/mesa BatchMESA-inl.h:
    gtsam::LevenbergMarquardtOptimizer on the biased local graph). A step is kept only if it lowers the robust cost;
    otherwise lambda grows and the step is retried. Returns the largest accepted change (m or rad)."""
    lam = lam0; err = _robust_cost(factors, xs); moved = np.zeros(0)
    total = {v: np.zeros(DIM) for v in idx}
    for _ in range(max_iters):
        x0 = {v: xs[v].copy() for v in idx}
        accepted = False
        while lam <= lam_max:
            gauss_newton_step(factors, xs, idx, lm=lam)
            new = _robust_cost(factors, xs)
            if new < err:
                accepted = True; lam = max(lam / lam_factor, 1e-12)
                break
            for v in idx:
                xs[v] = x0[v].copy()
            lam *= lam_factor
        if not accepted:
            break
        for v in idx:
            total[v] += xs[v] - x0[v]
        done = err - new < abs_tol or (err - new) < rel_tol * err
        err = new
        if done:
            break
    return float(max((np.abs(d).max() for d in total.values()), default=0.0))


def solve(graph, agents, rho=1.0, max_iters=500, tol=1e-4, local_steps=2, adapt=True, log=None, channel=None):
    """Consensus ADMM on graph (a gbp_core.Graph; graph.mu is the initial value and receives the result).
    channel (pipeline.comm.Channel): S6 replay, see _solve_channel."""
    if channel is not None:
        return _solve_channel(graph, agents, rho, max_iters, tol, local_steps, adapt, log, channel)
    fac, var, holders = partition(graph, agents)
    shared = {v for v, hs in holders.items() if len(hs) > 1}
    info = defaultdict(lambda: np.zeros(DIM))
    for f in graph.factors:
        x = np.concatenate([graph.mu[v] for v in f.vars])
        J = f.jac(x); d = np.diag(J.T @ f.W @ J)
        for a, v in enumerate(f.vars):
            info[v] += d[DIM * a:DIM * a + DIM]
    base = {v: np.diag(np.maximum(info[v], 1e-9)) for v in shared}
    x = {a: {v: graph.mu[v].copy() for v in var[a]} for a in agents}
    idx = {a: {v: i for i, v in enumerate(var[a])} for a in agents}
    z = {v: graph.mu[v].copy() for v in shared}
    u = {(a, v): np.zeros(DIM) for v in shared for a in holders[v]}
    r_pri = r_dual = float("inf"); it = 0
    for it in range(1, max_iters + 1):
        for a in agents:                                               # x-update (parallel across agents)
            for _ in range(local_steps):
                pen = {v: (rho * base[v], _diff(x[a][v], z[v]) + u[(a, v)]) for v in var[a] if v in shared}
                gauss_newton_step(fac[a], x[a], idx[a], pen)
        z_prev = {v: z[v].copy() for v in shared}
        for v in shared:                                               # z-update
            off = np.mean([_diff(x[a][v], z[v]) + u[(a, v)] for a in holders[v]], axis=0)
            z[v] = z[v] + off
        r_pri = r_dual = 0.0
        for v in shared:                                               # u-update
            for a in holders[v]:
                d = _diff(x[a][v], z[v])
                u[(a, v)] += d
                r_pri = max(r_pri, float(np.abs(d).max()))
            r_dual = max(r_dual, rho * float(np.abs(_diff(z[v], z_prev[v])).max()))
        if log and (it == 1 or it % 25 == 0):
            log(f"[admm] iter {it}: primal {r_pri:.2e} dual {r_dual:.2e} rho {rho:.3g}")
        if r_pri < tol and r_dual < tol:
            break
        if adapt:
            if r_pri > 10 * r_dual:
                rho *= 2; u = {k: w / 2 for k, w in u.items()}
            elif r_dual > 10 * r_pri:
                rho /= 2; u = {k: w * 2 for k, w in u.items()}
    for v in graph.mu:                                                 # result: consensus for separators
        graph.mu[v] = z[v].copy() if v in shared else x[holders[v][0]][v].copy()
    for f in graph.factors:                                            # final robust weights at the solution
        f.linearise(np.concatenate([graph.mu[v] for v in f.vars]))
    return {"solver": "consensus ADMM", "iterations": it, "primal_residual": r_pri, "dual_residual": r_dual,
            "converged": r_pri < tol and r_dual < tol, "rho_final": rho, "agents": len(agents),
            "separator_variables": len(shared), "local_steps": local_steps}


def _solve_channel(graph, agents, rho, max_iters, tol, local_steps, adapt, log, ch):
    """solve() with every value that crosses robots sent through ch (pipeline.comm). Without a coordinator the
    consensus value is held per robot: after its x-update, robot a sends (x_a,v, u_a,v) for each shared v to the other
    holders; each holder forms its own z_a,v as the mean over holders of (x_b,v + u_b,v) using its own values and the
    last ones delivered (a holder not yet heard from is left out). With instant, lossless delivery every copy equals
    solve()'s z. The scalar residuals and the rho adaptation stay global (a few numbers per iteration, not counted)."""
    fac, var, holders = partition(graph, agents)
    shared = {v for v, hs in holders.items() if len(hs) > 1}
    info = defaultdict(lambda: np.zeros(DIM))
    for f in graph.factors:
        x = np.concatenate([graph.mu[v] for v in f.vars])
        J = f.jac(x); d = np.diag(J.T @ f.W @ J)
        for a, v in enumerate(f.vars):
            info[v] += d[DIM * a:DIM * a + DIM]
    base = {v: np.diag(np.maximum(info[v], 1e-9)) for v in shared}
    x = {a: {v: graph.mu[v].copy() for v in var[a]} for a in agents}
    idx = {a: {v: i for i, v in enumerate(var[a])} for a in agents}
    z = {(a, v): graph.mu[v].copy() for v in shared for a in holders[v]}
    u = {(a, v): np.zeros(DIM) for v in shared for a in holders[v]}
    heard = {}                                          # (receiver, sender, v) -> (x, u) last delivered
    r_pri = r_dual = float("inf"); it = 0
    for it in range(1, max_iters + 1):
        for a in agents:                                               # x-update (parallel across agents)
            for _ in range(local_steps):
                pen = {v: (rho * base[v], _diff(x[a][v], z[(a, v)]) + u[(a, v)]) for v in var[a] if v in shared}
                gauss_newton_step(fac[a], x[a], idx[a], pen)
        for v in shared:
            for a in holders[v]:
                for b in holders[v]:
                    if b != a:
                        ch.send(a, b, v, (x[a][v].copy(), u[(a, v)].copy()))
        for src, dst, v, val in ch.deliver():
            heard[(dst, src, v)] = val
        ch.next_round()
        z_prev = {k: w.copy() for k, w in z.items()}
        for v in shared:                                               # z-update, one copy per holder
            for a in holders[v]:
                terms = []
                for b in holders[v]:
                    if b == a:
                        terms.append(_diff(x[a][v], z[(a, v)]) + u[(a, v)])
                    elif (a, b, v) in heard:
                        xb, ub = heard[(a, b, v)]
                        terms.append(_diff(xb, z[(a, v)]) + ub)
                z[(a, v)] = z[(a, v)] + np.mean(terms, axis=0)
        r_pri = r_dual = 0.0
        for v in shared:                                               # u-update
            for a in holders[v]:
                d = _diff(x[a][v], z[(a, v)])
                u[(a, v)] += d
                r_pri = max(r_pri, float(np.abs(d).max()))
                r_dual = max(r_dual, rho * float(np.abs(_diff(z[(a, v)], z_prev[(a, v)])).max()))
        if log and (it == 1 or it % 25 == 0):
            log(f"[admm] iter {it}: primal {r_pri:.2e} dual {r_dual:.2e} rho {rho:.3g}")
        if r_pri < tol and r_dual < tol and ch.settled():
            break
        if adapt:
            if r_pri > 10 * r_dual:
                rho *= 2; u = {k: w / 2 for k, w in u.items()}
            elif r_dual > 10 * r_pri:
                rho /= 2; u = {k: w * 2 for k, w in u.items()}
    for v in graph.mu:                                                 # result: the owning robot's copy
        own = v[0] if isinstance(v, tuple) and v[0] in var and v in var[v[0]] else holders[v][0]
        graph.mu[v] = z[(own, v)].copy() if v in shared else x[holders[v][0]][v].copy()
    for f in graph.factors:
        f.linearise(np.concatenate([graph.mu[v] for v in f.vars]))
    return {"solver": "consensus ADMM", "iterations": it, "primal_residual": r_pri, "dual_residual": r_dual,
            "converged": r_pri < tol and r_dual < tol and ch.settled(), "rho_final": rho, "agents": len(agents),
            "separator_variables": len(shared), "local_steps": local_steps, "comm": ch.stats()}
