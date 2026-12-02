"""Compare IRIS CTM state estimates with SUMO ground-truth vehicle positions.

Usage: LOOK_MPH=40.2 python analysis/ctm_compare.py <max-pressure log> <start_line> <veh_positions.csv> <out_dir> [start_event_id] [end_event_id]
Run with the sumo_test venv (needs sumolib), cwd = "sumo code".
"""
import sys, re, csv, bisect, collections, datetime, subprocess
import sumolib

LOG, START, POS, OUT = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4]
M_PER_MI = 1609.344

# ---------- SUMO mainline coordinate s (metres from start of ent-EB610-94) ----------
net = sumolib.net.readNet('610EB/610EB.net.xml')
path, _ = net.getShortestPath(net.getEdge('ent-EB610-94'), net.getEdge('exit-EB610'))
s_edge, s = {}, 0.0
for e in path:
    s_edge[e.getID()] = s
    s += e.getLength()
main_edges = set(s_edge)

def s_of(edge, pos):
    return s_edge[edge] + pos if edge in s_edge else None

# merge points: where each merge-* edge's lanes join the mainline path
merge_s = {}
for e in net.getEdges():
    if e.getID().startswith('merge-'):
        to = e.getToNode()
        for o in to.getOutgoing():
            if o.getID() in s_edge:
                merge_s[e.getFromNode().getID()] = s_edge[o.getID()]  # keyed by meter junction (e.g. J21)

# ---------- detector positions ----------
det_s = {}
for d in sumolib.xml.parse('610EB/detectors.xml', ['inductionLoop', 'e1Detector']):
    edge = d.lane.rsplit('_', 1)[0]
    if edge in s_edge:
        det_s[d.id] = s_of(edge, float(d.pos))

rows = subprocess.run(['psql', '-h', 'localhost', '-U', 'tms', 'tms', '-AtF,', '-c',
    "select name, r_node, coalesce(lane_code,'') from iris.detector where controller='sumo_ctl'"],
    capture_output=True, text=True).stdout.split()
rnode_dets = collections.defaultdict(list)
for r in rows:
    name, rn, lc = r.split(',')
    rnode_dets[rn].append((name, lc))

# ---------- parse IRIS log ----------
lines = open(LOG).read().splitlines()[START:]
node_mile = {}
ctm = []   # (wall datetime, meter, links)
for ln in lines:
    m = re.match(r'(\S+ \S+) m1 NB: (SN|EN|XN|LN):(\S+) mile=(\S+)', ln)
    if m:
        name = m.group(3)
        rn = 'n-' + name[3:] if m.group(2) == 'SN' else name
        node_mile[rn] = float(m.group(4))
        continue
    m = re.match(r'(\S+ \S+) m1 NB: CTM (\S+) (\d+)(.*)', ln)
    if m:
        t = datetime.datetime.strptime(m.group(1), '%Y-%m-%d %H:%M:%S')
        links = []
        for part in m.group(4).split(' | ')[1:]:
            f = part.split(':')
            if f[0] == 'C':
                a, b = f[1].split('>')
                kv = dict(x.split('=') for x in f[2:])
                links.append(dict(a=a, b=b, L=float(kv['L']), cl=float(kv['cl']),
                                  lanes=int(kv['lanes']), n=[float(v) for v in kv['n'].split(',')]))
        ctm.append((t, m.group(2), links))

# ---------- mile -> s fit from mainline station detectors ----------
pts = []
for rn, mi in node_mile.items():
    ss = [det_s[d] for d, lc in rnode_dets.get(rn, []) if lc == '' and d in det_s]
    if ss:
        pts.append((mi, sum(ss) / len(ss), rn))
n = len(pts)
mx = sum(p[0] for p in pts) / n; my = sum(p[1] for p in pts) / n
b = sum((p[0] - mx) * (p[1] - my) for p in pts) / sum((p[0] - mx) ** 2 for p in pts)
a = my - b * mx
resid = [p[1] - (a + b * p[0]) for p in pts]
fit_msg = (f"mile->s fit from {n} stations: s = {a:.1f} + {b:.1f}*mile "
           f"(m/mi; 1609.3 expected), residual max |{max(abs(r) for r in resid):.0f}| m")

def node_s(rn):
    """SUMO position of an IRIS node: its mainline detectors if any, else the fit."""
    ss = [det_s[d] for d, lc in rnode_dets.get(rn, []) if lc == '' and d in det_s]
    if ss:
        return sum(ss) / len(ss)
    j = rn[2:]
    if j in merge_s:
        return merge_s[j]
    return a + b * node_mile[rn]

# ---------- SUMO vehicle positions per period ----------
periods = collections.defaultdict(list)
wall_of = {}
with open(POS) as f:
    for r in csv.DictReader(f):
        st = float(r['sim_time'])
        wall_of[st] = float(r['wall_time'])
        sv = s_of(r['edge'], float(r['pos']))
        if sv is not None:
            periods[st].append(sv)
for st in periods:
    periods[st].sort()
ptimes = sorted(wall_of, key=lambda k: wall_of[k])
pwalls = [wall_of[k] for k in ptimes]

def count(st, s0, s1):
    v = periods.get(st, [])
    return bisect.bisect_left(v, s1) - bisect.bisect_left(v, s0)

# ---------- compare; pick the lag (in SUMO periods) that matches best ----------
def build(lag):
    out = []
    for t, meter, links in ctm:
        w = t.timestamp()
        i = bisect.bisect_right(pwalls, w) - 1 - lag
        if i < 0:
            continue
        st = ptimes[i]
        for L in links:
            s0, s1 = node_s(L['a']), node_s(L['b'])
            true_len = (s1 - s0) / M_PER_MI
            model_len = L['cl'] * len(L['n'])
            n_ctm = sum(L['n'])
            n_true_full = count(st, s0, s1)
            n_true_model = count(st, s0, s0 + model_len * M_PER_MI)
            cells = []
            for k, nk in enumerate(L['n']):
                c0 = s0 + k * L['cl'] * M_PER_MI
                cells.append((nk, count(st, c0, c0 + L['cl'] * M_PER_MI)))
            out.append(dict(wall=t.strftime('%H:%M:%S'), sim_time=st, meter=meter,
                link=f"{L['a']}>{L['b']}", lanes=L['lanes'], L_iris_mi=L['L'],
                L_sumo_mi=true_len, L_model_mi=model_len, n_ctm=n_ctm,
                n_sumo_link=n_true_full, n_sumo_modelspan=n_true_model,
                k_ctm=n_ctm / model_len / L['lanes'],
                k_sumo=n_true_full / true_len / L['lanes'] if true_len > 0 else 0,
                cells=cells))
    return out

best = None
for lag in (0, 1, 2):
    rs = build(lag)
    err = sum(abs(r['n_ctm'] - r['n_sumo_modelspan']) for r in rs) / max(1, len(rs))
    print(f"lag {lag} SUMO periods: mean |N_ctm - N_sumo| = {err:.2f} veh over {len(rs)} link-steps")
    if rs and (best is None or err < best[0]):
        best = (err, lag, rs)
err, lag, rs = best
print("using lag", lag)
print(fit_msg)

with open(OUT + '/ctm_vs_sumo_links.csv', 'w', newline='') as f:
    cols = ['wall', 'sim_time', 'meter', 'link', 'lanes', 'L_iris_mi', 'L_sumo_mi', 'L_model_mi',
            'n_ctm', 'n_sumo_link', 'n_sumo_modelspan', 'k_ctm', 'k_sumo']
    w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
    w.writeheader()
    for r in rs:
        w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items() if k in cols})

# summary per distinct link (dedupe links shared by several meters)
seen = {}
for r in rs:
    seen.setdefault(r['link'], []).append(r)
print(f"\n{'link':22s} {'L iris':>7s} {'L sumo':>7s} {'L model':>7s} {'avg N ctm':>9s} {'avg N sumo':>10s} {'ratio':>6s} {'corr':>5s}")
for link, xs in sorted(seen.items(), key=lambda kv: node_s(kv[0].split('>')[0])):
    nc = [x['n_ctm'] for x in xs]; ns = [x['n_sumo_link'] for x in xs]
    mc, ms = sum(nc) / len(nc), sum(ns) / len(ns)
    sc = (sum((u - mc) ** 2 for u in nc)) ** .5; sn = (sum((u - ms) ** 2 for u in ns)) ** .5
    corr = sum((u - mc) * (v - ms) for u, v in zip(nc, ns)) / (sc * sn) if sc > 0 and sn > 0 else float('nan')
    x = xs[0]
    print(f"{link:22s} {x['L_iris_mi']:7.3f} {x['L_sumo_mi']:7.3f} {x['L_model_mi']:7.3f} {mc:9.1f} {ms:10.1f} {mc / ms if ms else float('nan'):6.2f} {corr:5.2f}")

# ---------- weights: logged (CTM) vs truth (SUMO positions) ----------
if len(sys.argv) > 5:
    START_ID = int(sys.argv[5])
    q = ("select extract(epoch from event_date), ramp_meter, us_weight, ds_weight, "
         "us_density_estimated, ds_density_estimated, us_density_detected, ds_density_detected "
         f"from event.max_pressure_event where id > {START_ID}" + (f" and id <= {sys.argv[6]}" if len(sys.argv) > 6 else "") + " order by id")
    ev = [l.split('|') for l in subprocess.run(['psql', '-h', 'localhost', '-U', 'tms', 'tms', '-Atc', q],
                                               capture_output=True, text=True).stdout.split()]
    # lanes and merge mile per meter from CTM dumps: the link that ends at the meter's entrance
    lanes_in, lanes_out = {}, {}
    for t, meter, links in ctm:
        j = 'n-' + meter.split('-')[1]
        for L in links:
            if L['b'] == j: lanes_in[meter] = L['lanes']
            if L['a'] == j: lanes_out[meter] = L['lanes']
    import os
    LOOK = float(os.environ.get('LOOK_MPH', '40.2')) * 30 / 3600 * M_PER_MI   # v * STEP_SECONDS, metres (CTM free-flow speed)
    res = collections.defaultdict(list)
    for e in ev:
        w = float(e[0]); meter = e[1]
        if meter not in lanes_in: continue
        i = bisect.bisect_right(pwalls, w) - 1 - lag
        if i < 0: continue
        veh = periods[ptimes[i]]
        sm = node_s('n-' + meter.split('-')[1])
        up = sum(1 - (sm - v) / LOOK for v in veh if sm - LOOK <= v < sm) / lanes_in[meter]
        dn = sum(1 - (v - sm) / LOOK for v in veh if sm <= v < sm + LOOK) / lanes_out[meter]
        # true densities over the same CTM links (veh/mi/lane) for the logged density estimates
        res[meter].append((float(e[2]), up, float(e[3]), dn))
    print("\nMax-pressure weights per lane: logged (from CTM) vs true (SUMO vehicle positions, 0.5 mi window)")
    print(f"{'meter':11s} {'n':>3s} {'us logged':>9s} {'us true':>8s} {'us ratio':>8s} {'us corr':>7s} | {'ds logged':>9s} {'ds true':>8s} {'ds ratio':>8s} {'ds corr':>7s}")
    def corr(a, b):
        ma, mb = sum(a)/len(a), sum(b)/len(b)
        sa = sum((x-ma)**2 for x in a)**.5; sb = sum((x-mb)**2 for x in b)**.5
        return sum((x-ma)*(y-mb) for x, y in zip(a, b))/(sa*sb) if sa > 0 and sb > 0 else float('nan')
    with open(OUT + '/weights_vs_sumo.csv', 'w') as f:
        f.write('meter,us_weight_logged,us_weight_true,ds_weight_logged,ds_weight_true\n')
        for meter, xs in sorted(res.items(), key=lambda kv: int(kv[0].split('J')[1])):
            for x in xs: f.write(f"{meter},{x[0]:.3f},{x[1]:.3f},{x[2]:.3f},{x[3]:.3f}\n")
            a = [x[0] for x in xs]; b = [x[1] for x in xs]; c = [x[2] for x in xs]; d = [x[3] for x in xs]
            ma, mb, mc, md = (sum(v)/len(v) for v in (a, b, c, d))
            print(f"{meter:11s} {len(xs):3d} {ma:9.2f} {mb:8.2f} {ma/mb if mb else float('nan'):8.2f} {corr(a,b):7.2f} | {mc:9.2f} {md:8.2f} {mc/md if md else float('nan'):8.2f} {corr(c,d):7.2f}")
