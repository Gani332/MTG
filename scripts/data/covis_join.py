import json, glob, collections, sys
RF = "/Volumes/LaCie/ORKAR-Data/results_final"
runs = {"s5h1": "S5/*run1", "s5h2": "S5/*run2", "s5h3": "S5/*run3"}
for sc in ("S3A", "S3B"):
    for i in (1, 2, 3): runs[f"s3{sc[-1].lower()}d10r{i}"] = f"S3/{sc}/*run{i}"
splits = {"s5h2": "100,103,111,112|101,105,106,114", "s3ad10r3": "100,101,103,114|105,112|109,111", "s3bd10r3": "100,101,103,114|105,112|109,111"}
cur = None; res = {}
for line in open("covis25.txt"):
    if line.startswith("== "): cur = line[3:].strip()
    elif line.startswith("{"): res[cur] = json.loads(line)
print(f"{'run':10} {'opp_s':>6} {'det_s':>6} {'det/opp':>7} {'pairs opp>=30s,det=0':>21} {'graph rr factors':>17}")
for rec, o in res.items():
    gp = glob.glob(f"{RF}/{runs[rec]}/fleet/gbp/graph.json")
    fac = collections.Counter()
    if gp:
        g = json.load(open(gp[0]))
        for f in g["factors"]:
            rs = sorted({v[0] for v in f["vars"] if str(v[0]).startswith("agv")})
            if len(rs) == 2: fac[f"{rs[0]}-{rs[1]}"] += 1
    P = o["pairs"]; opp = sum(v[0] for v in P.values()); det = sum(v[2] for v in P.values())
    blind = [k for k, v in P.items() if v[0] >= 30 and v[1] == 0]
    print(f"{rec:10} {opp:6} {det:6} {det/max(opp,1):7.2f} {len(blind):>10}/{len(P):<10} {sum(fac.values()):>17}  {'' if gp else 'NO GRAPH'}")
    sp = splits.get(rec) or splits.get({"s5h1":"s5h2","s5h3":"s5h2"}.get(rec, rec[:-1]+"3"))
    if sp:
        gid = {f"agv{r}": i for i, grp in enumerate(sp.split('|')) for r in grp.split(',')}
        for lab, sel in (("within", lambda a, b: gid.get(a, -1) == gid.get(b, -2)), ("across", lambda a, b: gid.get(a, -1) != gid.get(b, -2))):
            ks = [k for k in P if sel(*k.split('-'))]
            print(f"   {lab:7} pairs={len(ks):2}  opp/pair={sum(P[k][0] for k in ks)/len(ks):6.1f}  det/pair={sum(P[k][2] for k in ks)/len(ks):6.1f}  factors/pair={sum(fac[k] for k in ks)/len(ks):6.1f}")
    # per-observer: which robots never detect anyone despite opportunities
    seen = collections.Counter(); oppr = collections.Counter()
    for k, v in P.items():
        a, b = k.split('-'); oppr[a] += v[0]; oppr[b] += v[0]; seen[a] += v[2]; seen[b] += v[2]
    print("   per-robot det/opp:", " ".join(f"{r[3:]}:{seen[r]/max(oppr[r],1):.2f}" for r in o["robots"]),
          " det bearing", o.get("det_bearing_deg_p5_50_95"), "range", o.get("det_range_m_p5_50_95"))
