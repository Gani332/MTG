"""MESA: on-manifold, edge-based consensus ADMM for multi-robot planar pose graphs (SE(2)), on the same factor
objects and robot partition as pipeline.admm_core.

D. McGann, K. Lassak, M. Kaess, "Asynchronous Distributed Smoothing and Mapping via On-Manifold Consensus ADMM",
ICRA 2024 (arXiv 2310.12320), Algorithm 1, "Geodesic" variant, specialised to SE(2):

* Robots: each factor belongs to one robot (admm_core.partition: the observing robot for inter-robot factors). Robot
  i keeps a local copy of every variable its factors touch. For every pair of robots (i, j) that share variables
  (an edge of the communication graph), each shared variable s has edge variables z_(i,j)s = z_(j,i)s, duals
  lambda_(i,j)s and lambda_(j,i)s (tangent vectors, R^3) and a scalar penalty beta per directed edge. Consensus is
  per edge (pairwise), not global.
* Consensus residual q(theta, z) = Log(z^-1 o theta) in SE(2) (tangent order [rho_x, rho_y, phi], matching the
  state [x, y, yaw]).
* Local (primal) update of robot i, Eq. 13 in biased-prior form (Eq. 17): its own factors plus, for every neighbour
  j and shared s, the prior  beta/2 || Log(z_(i,j)s^-1 o theta_s) + lambda_(i,j)s / beta ||^2. Solved as the
  reference code does (rpl-cmu/mesa BatchMESA-inl.h: gtsam::LevenbergMarquardtOptimizer, default parameters, warm
  start): Levenberg-Marquardt to convergence (admm_core.levenberg_marquardt, GTSAM's defaults), local_solver="lm".
  local_solver="gn" keeps the earlier local_steps undamped robust Gauss-Newton steps (diverged on S5 10 Dec).
* One communication event on edge (i, j) (Alg. 1 lines 6-11): local updates of i and j (each using the last
  values it holds for its other neighbours); exchange the shared copies; z = SPLIT midpoint of the two copies
  (translation averaged linearly, yaw on the circle; the paper's closed form, exact for lambda = 0); dual update
  Eq. 18 with both copies: lambda_(i,j)s += beta Log(theta_sj^-1 o theta_si), and the mirror for (j, i);
  beta *= alpha.
* Schedule: the paper is asynchronous (any edge may communicate at any time). Offline we emulate that with rounds:
  in each round every edge communicates once, in a seeded random order. Stop when, after a round, every pair of
  copies of every shared variable agrees within tol (metres / radians on the tangent) and no local estimate moved
  more than tol, or after max_rounds. Rounds x edges = communications, the paper's cost unit.
* Penalty: beta0 and alpha are the paper's 2D/benchmark values (2, 1.05). The paper scales rotation and translation
  equally (no information weighting) and has no robust consensus term; the measurement factors keep their own
  Huber kernel, as in GBP and admm_core.
* Result: each variable takes the copy of the robot that owns it (its pose's robot; a landmark's first holder).
"""
import math
import random
from collections import defaultdict

import numpy as np

from pipeline.admm_core import gauss_newton_step, levenberg_marquardt, partition
from pipeline.gbp_core import DIM, wrap


def _V(phi):
    if abs(phi) < 1e-9:
        return np.eye(2)
    s, c = math.sin(phi), math.cos(phi)
    return np.array([[s, -(1 - c)], [1 - c, s]]) / phi


def se2_log(T):
    """[x, y, yaw] -> tangent [rho_x, rho_y, phi]."""
    phi = wrap(T[2])
    return np.array([*np.linalg.solve(_V(phi), T[:2]), phi])


def se2_exp(xi):
    phi = xi[2]
    return np.array([*(_V(phi) @ xi[:2]), wrap(phi)])


def se2_inv(T):
    c, s = math.cos(T[2]), math.sin(T[2])
    return np.array([-(c * T[0] + s * T[1]), s * T[0] - c * T[1], -T[2]])


def se2_compose(A, B):
    c, s = math.cos(A[2]), math.sin(A[2])
    return np.array([A[0] + c * B[0] - s * B[1], A[1] + s * B[0] + c * B[1], wrap(A[2] + B[2])])


def q(theta, z):
    """Consensus residual Log(z^-1 o theta)."""
    return se2_log(se2_compose(se2_inv(z), theta))


def split_mid(a, b):
    """Paper's SPLIT(a, b, 0.5): translation linearly, rotation on the circle."""
    return np.array([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, wrap(a[2] + wrap(b[2] - a[2]) / 2)])


class BiasedPrior:
    """beta/2 || Log(z^-1 o x) + lam/beta ||^2 as a factor for admm_core.gauss_newton_step (numeric Jacobian)."""
    k = None
    weight = 1.0

    def __init__(self, v, z, lam, beta):
        self.vars = [v]; self.z = z; self.off = lam / beta; self.W = beta * np.eye(DIM)

    def residual(self, x):   # gbp_core convention: r = measurement - h(x), J = dh/dx; here h = q, measurement = -lam/beta
        return -self.off - q(x, self.z)

    def jac(self, x, h=1e-6):
        J = np.zeros((DIM, DIM))
        for c in range(DIM):
            d = np.zeros(DIM); d[c] = h
            J[:, c] = (q(x + d, self.z) - q(x - d, self.z)) / (2 * h)
        return J


def solve(graph, agents, beta0=2.0, alpha=1.05, max_rounds=200, tol=1e-4, local_steps=2, seed=0, log=None,
          channel=None, max_step=None, local_solver="lm"):
    """MESA on graph (a gbp_core.Graph; graph.mu is the initial value and receives the result).
    channel (pipeline.comm.Channel): S6 replay. Each communication event e on edge (i, j) is an exchange: both robots
    send their shared copies (one packet, tagged e, 8-byte id) through the channel and keep what they sent. MESA's
    duals stay consistent only if both robots apply the same exchanges, so exchange e completes for both robots, each
    pairing its own copies from e with the peer's, when both packets e have arrived; then each updates its edge
    variable, dual and beta. The acknowledgement this needs is idealised (instant, bytes not counted). A lost packet
    is an exchange that happens for neither robot; a late or fragmented one completes late. The convergence check also needs the channel settled. With instant, lossless delivery
    this is the same algorithm as without a channel."""
    fac, var, holders = partition(graph, agents)
    x = {a: {v: graph.mu[v].copy() for v in var[a]} for a in agents}
    idx = {a: {v: i for i, v in enumerate(var[a])} for a in agents}
    edges = []
    shared = {}
    for ia, a in enumerate(agents):
        for b in agents[ia + 1:]:
            s = sorted(set(var[a]) & set(var[b]), key=repr)
            if s:
                edges.append((a, b)); shared[(a, b)] = s
    z, lam, beta = {}, {}, {}
    for a, b in edges:
        beta[(a, b)] = beta[(b, a)] = beta0
        for s in shared[(a, b)]:
            z[(a, b, s)] = x[a][s].copy(); z[(b, a, s)] = x[b][s].copy()   # Remark 1: own copy until first contact
            lam[(a, b, s)] = np.zeros(DIM); lam[(b, a, s)] = np.zeros(DIM)
    nbr = defaultdict(list)
    for a, b in edges:
        nbr[a].append(b); nbr[b].append(a)
    alone = [a for a in agents if not nbr[a]]   # no shared variable with anyone: solved locally every round

    def local_update(a):
        priors = [BiasedPrior(s, z[(a, b, s)], lam[(a, b, s)], beta[(a, b)])
                  for b in nbr[a] for s in shared[(a, b) if (a, b) in shared else (b, a)]]
        step = 0.0
        if local_solver == "lm":
            step = levenberg_marquardt(fac[a] + priors, x[a], idx[a])
        else:
            for _ in range(local_steps):
                step = max(step, gauss_newton_step(fac[a] + priors, x[a], idx[a], max_step=max_step))
        for v in x[a]:
            x[a][v][2] = wrap(x[a][v][2])
        return step

    # channel only: exchange counter per edge; per side: own copies sent in each exchange, the peer's copies received
    ev = defaultdict(int); snap = defaultdict(dict); got = defaultdict(dict)
    rng = random.Random(seed)
    rnd, gap, moved, comms = 0, float("inf"), float("inf"), 0
    for rnd in range(1, max_rounds + 1):
        order = edges[:]; rng.shuffle(order); moved = 0.0
        for a in alone:     # 9 Dec fix: these were never updated (no edge -> no local step), so they kept the front end
            moved = max(moved, local_update(a))
        for a, b in order:                                             # one communication event per edge
            moved = max(moved, local_update(a), local_update(b))
            if channel is None:
                for s in shared[(a, b)]:
                    ta, tb = x[a][s], x[b][s]
                    z[(a, b, s)] = z[(b, a, s)] = split_mid(ta, tb)
                    lam[(a, b, s)] = lam[(a, b, s)] + beta[(a, b)] * q(ta, tb)
                    lam[(b, a, s)] = lam[(b, a, s)] + beta[(b, a)] * q(tb, ta)
                beta[(a, b)] *= alpha; beta[(b, a)] *= alpha
            else:   # exchange e on edge (a, b): completes for both robots once both of its packets have arrived
                ev[(a, b)] += 1; e = ev[(a, b)]
                for me, other in ((a, b), (b, a)):
                    mine = np.array([x[me][s] for s in shared[(a, b)]])
                    snap[(me, other)][e] = mine
                    channel.send(me, other, ("edge", a, b), (mine.ravel(), np.array([float(e)])), compare=mine.ravel())
                for src, dst, _, (copies, ids) in channel.deliver({(a, b), (b, a)}):
                    got[(dst, src)][int(ids[0])] = copies.reshape(-1, DIM)
                ready = sorted(set(got[(a, b)]) & set(got[(b, a)]))
                for k in ready:     # in exchange order; both sides apply the same exchanges
                    for me, other in ((a, b), (b, a)):
                        own, theirs = snap[(me, other)].pop(k), got[(me, other)].pop(k)
                        for i, s in enumerate(shared[(a, b)]):
                            tm, to = own[i], theirs[i]
                            z[(me, other, s)] = split_mid(tm, to) if me == a else split_mid(to, tm)
                            lam[(me, other, s)] = lam[(me, other, s)] + beta[(me, other)] * q(tm, to)
                        beta[(me, other)] *= alpha
                if ready:          # an older exchange missing a packet can no longer complete
                    for d in (snap[(a, b)], snap[(b, a)], got[(a, b)], got[(b, a)]):
                        for k in [k for k in d if k < ready[-1]]:
                            del d[k]
            comms += 1
        if channel is not None:
            channel.next_round()
        gap = max((float(np.abs(q(x[a][s], x[b][s])).max()) for a, b in edges for s in shared[(a, b)]), default=0.0)
        if log and (rnd == 1 or rnd % 10 == 0):
            log(f"[mesa] round {rnd}: copy gap {gap:.2e} max step {moved:.2e} beta {beta0 * alpha ** rnd:.3g}")
        if gap < tol and moved < tol and (channel is None or channel.settled()):
            break
    for v in graph.mu:
        owner = v[0] if v[0] in x and v in x[v[0]] else holders[v][0]
        graph.mu[v] = x[owner][v].copy()
    for f in graph.factors:                                            # final robust weights at the solution
        f.linearise(np.concatenate([graph.mu[v] for v in f.vars]))
    return {"solver": "MESA (geodesic, SE(2))", "rounds": rnd, "communications": comms, "edges": len(edges),
            "copy_gap": gap, "max_local_step": moved,
            "converged": gap < tol and moved < tol and (channel is None or channel.settled()),
            "beta0": beta0, "alpha": alpha, "beta_final": beta0 * alpha ** rnd, "agents": len(agents),
            "shared_variables": len({s for e in shared.values() for s in e}), "local_steps": local_steps, "local_solver": local_solver,
            **({"comm": channel.stats()} if channel is not None else {})}
