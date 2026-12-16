"""comm.py: a simulated inter-robot link for the S6 communication-robustness replay of the fleet back ends.

GBP, ADMM and MESA (pipeline.gbp_core / admm_core / mesa_core) solve a frozen whole-run graph in one process, with
one partition per robot, so there is no real network to shape with tc/netem. S6 therefore routes every value that
crosses a robot boundary through a Channel, and the solvers only ever use what the Channel has delivered.

Model (one Channel object holds every directed robot-to-robot link):
* Round: the solver's own iteration unit (GBP: one flooding iteration; ADMM: one iteration; MESA: one round, in which
  every edge communicates once). Assumption for S6: one round = ROUND_S seconds of link time (robots exchange at 10 Hz),
  so a delay given in milliseconds becomes ceil(ms / 1000 / ROUND_S) rounds.
* Keep-last-1 queue per (link, key), like a ROS 2 keep-last(1) publisher: a newer value for a key replaces the pending
  one. A key keeps its first-enqueue round while it waits, so the oldest waiting key goes first (no starvation).
* Send-on-change: a sender enqueues a value only if it differs from the last value it transmitted on that key by more
  than CHANGE_REL relative (max-abs). Unchanged values are not re-sent, so links fall silent at convergence.
* Cap: at most cap_bytes per directed link per round. Each directed link is a FIFO byte stream: a message larger
  than the room left is sent in part and finishes in later rounds; keys behind it wait. A new value for a key that is
  partly on the wire waits behind it (keep-last).
* Loss: each transmitted message is lost with probability loss (seeded). Its bytes still count as sent. No
  retransmission: the receiver keeps its last delivered value until the sender sends a changed one.
* Delay: a message transmitted in round r is visible to the receiver from round r + delay_rounds.
* Payload sizes count float64 numbers only (8 bytes each; no headers): GBP message 9 (eta 3 + symmetric Lambda 6),
  ADMM 6 (x and u of one shared variable), MESA 3 (one shared copy). A GBP variable-to-factor message also carries
  the variable's current mean (3), which the remote factor needs as its linearisation point: 12 in all.
* Median payload: the lower median of the bytes a link carried in one round, over (link, round) cases with traffic.
* Semantics (decided 9 Dec): asynchronous. Robots iterate at the fixed round rate on whatever has arrived; nothing
  waits for messages. The synchronous alternative (wait for every message) only changes time, never the answer; it
  can be computed from a C0 run's round_busiest_link_bytes_hist (sync_time_s below).
* Settled: no pending, waiting or in-flight message. Solvers accept convergence only when the channel is settled.

Channel(None) is never created by default: without a channel every solver runs its original code path.
"""
import math
import random
from collections import defaultdict

import numpy as np

ROUND_S = 0.1          # one solver round = 100 ms of link time (assumption, METHODOLOGY S6)
CHANGE_REL = 1e-9      # send-on-change threshold, relative max-abs difference
FLOAT_BYTES = 8

# Protocol profiles (slam_scenarios.html, S6). cap_fraction applies to the C0 median payload per link per round.
PROFILES = {
    "C0": {"cap_fraction": None, "delay_ms": 0, "loss": 0.0},
    "C1": {"cap_fraction": 0.5, "delay_ms": 0, "loss": 0.0},
    "C3": {"cap_fraction": 0.5, "delay_ms": 100, "loss": 0.0},
    "C4": {"cap_fraction": 0.5, "delay_ms": 0, "loss": 0.05},
    "C2": {"cap_fraction": 0.5, "delay_ms": 100, "loss": 0.05},
}


def flat(value):
    """Numbers carried by a message value: an array, or a tuple of arrays (GBP: eta and the upper triangle of Lambda)."""
    if isinstance(value, tuple):
        parts = []
        for p in value:
            p = np.asarray(p, float)
            parts.append(p[np.triu_indices(p.shape[0])] if p.ndim == 2 else p.ravel())
        return np.concatenate(parts)
    return np.asarray(value, float).ravel()


class Channel:
    def __init__(self, cap_bytes=None, loss=0.0, delay_rounds=0, seed=0, profile=None):
        self.cap = cap_bytes
        self.loss = float(loss)
        self.delay = int(delay_rounds)
        self.rng = random.Random(seed)
        self.seed = seed
        self.profile = profile
        self.round = 0
        self.pending = {}                    # (src, dst, key) -> [value, first_enqueue_round, bytes_sent, compare]
        self.waiting = {}                    # (src, dst, key) -> (value, compare) queued behind a partly sent one
        self.inflight = []                   # (due_round, src, dst, key, value, sent_round)
        self.last_tx = {}                    # (src, dst, key) -> flat numbers last transmitted
        self.used = defaultdict(int)         # (src, dst) -> bytes transmitted in the current round
        self.n = defaultdict(int)            # counters
        self.tx_bytes = defaultdict(int); self.rx_bytes = defaultdict(int)
        self.tx_msgs = defaultdict(int); self.rx_msgs = defaultdict(int); self.lost_msgs = defaultdict(int)
        self.hist = defaultdict(int)         # bytes a link carried in one round -> number of (link, round) cases
        self.links_seen = set()
        self.round_max = defaultdict(int)    # busiest link's bytes in a round -> number of rounds (sync time model)
        self.age = defaultdict(int)          # delivered message age in rounds (delivery round - first enqueue)
        self.link_delay = {}                 # (src, dst) -> extra rounds (tests only; empty = the profile's delay)

    @classmethod
    def from_profile(cls, name, c0_median_bytes=None, seed=0, **over):
        p = {**PROFILES[name], **over}
        cap = None
        if p["cap_fraction"] is not None:
            if not c0_median_bytes:
                raise ValueError(f"profile {name} needs the C0 median payload per link per round")
            cap = max(1, int(p["cap_fraction"] * c0_median_bytes))
        return cls(cap_bytes=cap, loss=p["loss"], delay_rounds=math.ceil(p["delay_ms"] / 1000 / ROUND_S - 1e-12),
                   seed=seed, profile=name)

    # -- sender side
    def send(self, src, dst, key, value, compare=None):
        """Enqueue value on link src->dst unless it is unchanged since the last transmission on this key. compare:
        the numbers used for that test (default: the whole value), e.g. without an exchange counter."""
        k = (src, dst, key)
        new = flat(value if compare is None else compare)
        old = self.last_tx.get(k)
        if old is not None and float(np.abs(new - old).max(initial=0.0)) <= CHANGE_REL * (1.0 + float(np.abs(old).max(initial=0.0))):
            if k in self.pending and self.pending[k][2] == 0:   # changed back before it left: nothing to send
                del self.pending[k]
            self.waiting.pop(k, None)
            self.n["suppressed"] += 1
            return
        self.n["enqueued"] += 1
        if k in self.pending and self.pending[k][2] > 0:       # partly on the wire: the new value waits behind it
            if k in self.waiting:
                self.n["superseded"] += 1
            self.waiting[k] = (value, new)
        elif k in self.pending:
            self.pending[k][0] = value; self.pending[k][3] = new; self.n["superseded"] += 1
        else:
            self.pending[k] = [value, self.round, 0, new]       # value, first round, bytes already sent, compare

    # -- link side
    def deliver(self, links=None):
        """Transmit what the cap allows on the given links (all if None) this round, then return the messages due
        now: list of (src, dst, key, value). Each directed link is a FIFO byte stream (oldest key first): a message
        larger than the remaining budget is sent in part and finishes in later rounds, blocking the keys behind it."""
        keys = [k for k in self.pending if links is None or (k[0], k[1]) in links]
        keys.sort(key=lambda k: (self.pending[k][2] == 0, self.pending[k][1]))   # partly sent first, then oldest
        full = set()
        for k in keys:
            link = (k[0], k[1])
            if link in full:
                continue
            value, first, done, cmp = self.pending[k]
            nb = FLOAT_BYTES * flat(value).size
            left = nb - done
            room = left if self.cap is None else self.cap - self.used[link]
            if room <= 0:
                full.add(link); continue
            step = min(left, room)
            self.used[link] += step; self.tx_bytes[k[0]] += step
            if step < left:
                self.pending[k][2] = done + step; full.add(link); continue
            del self.pending[k]
            if k in self.waiting:
                v2, c2 = self.waiting.pop(k)
                self.pending[k] = [v2, self.round, 0, c2]
            self.last_tx[k] = cmp
            self.tx_msgs[k[0]] += 1; self.n["transmitted"] += 1
            if self.loss and self.rng.random() < self.loss:
                self.lost_msgs[k[0]] += 1; self.n["lost"] += 1
                continue
            self.inflight.append((self.round + self.delay + self.link_delay.get((k[0], k[1]), 0), k[0], k[1], k[2],
                                  value, first))
        out, keep = [], []
        for m in self.inflight:
            if m[0] <= self.round and (links is None or (m[1], m[2]) in links):
                out.append((m[1], m[2], m[3], m[4]))
                nb = FLOAT_BYTES * flat(m[4]).size
                self.rx_bytes[m[2]] += nb; self.rx_msgs[m[2]] += 1; self.n["delivered"] += 1
                self.age[self.round - m[5]] += 1
            else:
                keep.append(m)
        self.inflight = keep
        return out

    def _flush(self):
        busiest = 0
        for link, b in self.used.items():
            if b:
                self.hist[b] += 1; self.links_seen.add(link); busiest = max(busiest, b)
        if self.used:
            self.round_max[busiest] += 1
        self.used.clear()

    def next_round(self):
        self._flush()
        self.round += 1

    def settled(self):
        return not self.pending and not self.inflight and not self.waiting

    # -- report
    def stats(self):
        self._flush()
        n_lr = sum(self.hist.values())
        median = None
        if n_lr:
            acc = 0
            for b in sorted(self.hist):
                acc += self.hist[b]
                if acc * 2 >= n_lr:
                    median = float(b); break
        ages = sorted(self.age.items())
        n_age = sum(c for _, c in ages)
        mean_age = sum(a * c for a, c in ages) / n_age if n_age else None
        return {"profile": self.profile, "round_s": ROUND_S, "cap_bytes_per_link_round": self.cap, "loss": self.loss,
                "delay_rounds": self.delay, "seed": self.seed, "rounds": self.round, "counts": dict(self.n),
                "bytes_sent": dict(self.tx_bytes), "bytes_received": dict(self.rx_bytes),
                "messages_sent": dict(self.tx_msgs), "messages_received": dict(self.rx_msgs),
                "messages_lost": dict(self.lost_msgs), "bytes_total": int(sum(self.tx_bytes.values())),
                "median_bytes_per_link_round": median, "active_link_rounds": n_lr, "links": len(self.links_seen),
                "delivered_age_rounds": {"mean": mean_age, "max": ages[-1][0] if ages else None},
                "unsettled_at_end": {"pending": len(self.pending), "inflight": len(self.inflight)},
                "round_busiest_link_bytes_hist": {int(b): c for b, c in sorted(self.round_max.items())}}


def owners(graph, agents):
    """Robot hosting each variable and each factor (by index): a pose belongs to its robot; a landmark to its first
    holder; a factor to its observing robot (admm_core.partition, the same split ADMM and MESA use)."""
    from pipeline.admm_core import partition
    fac, _, holders = partition(graph, agents)
    var_owner = {v: (v[0] if isinstance(v, tuple) and v and v[0] in agents else holders[v][0]) for v in holders}
    for v in graph.mu:
        var_owner.setdefault(v, agents[0])
    by_id = {id(f): a for a, fs in fac.items() for f in fs}
    fac_owner = [by_id.get(id(f), agents[0]) for f in graph.factors]
    return var_owner, fac_owner


def sync_time_s(c0_stats, cap_bytes=None, delay_rounds=0, loss=0.0):
    """Time a synchronous solver (every round waits for all its messages) would need under a link profile, from a
    C0 run's histogram of the busiest link's bytes per round. Per round: transmission time of the busiest link at
    cap_bytes per ROUND_S (at least one round), plus the delay, with bytes inflated by 1 / (1 - loss) for
    retransmission (expected value)."""
    total = 0.0
    for b, n in c0_stats["round_busiest_link_bytes_hist"].items():
        b = float(b) / (1.0 - loss)
        tx = ROUND_S if cap_bytes is None else max(ROUND_S, math.ceil(b / cap_bytes) * ROUND_S)
        total += n * (tx + delay_rounds * ROUND_S)
    return total
