"""Build a self-contained, offline guide from the release tables. Standard Python only."""
import csv
from html import escape
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = {
    'S1': ('Encounters', '11', 'Can later laps recover a missed encounter?'),
    'S2': ('Shared views', '12', 'What connects the two rows of routes?'),
    'S3': ('Rendezvous', '13', 'Compare a single planned visit pair (A) with repeated visits (B).'),
    'S4': ('Fleet size', '14–16', 'Compare team sizes. Table 4 uses full runs. The matched comparison uses the first six minutes.'),
    'S5': ('Dynamic obstruction', '17', 'Compare the pedestrian recordings with the same routes in S2.'),
    'S6': ('Communication', '18', 'Compare link conditions on the same three ten-robot S4 recordings.'),
    'S7': ('Coverage', '19', 'Do further observations help after most of the room is mapped?')
}
COLS = ('orbslam3', 'orbslam3_vi', 'rtabmap_vo', 'slam_toolbox')
SOLVERS = ('gtsam','gbp','admm','mesa')
# Recordings whose prepared sensor inputs are on the store; the others can be prepared from raw_data.
CLEANED = {'S1-08-03', 'S2-08-03', 'S3B-08-02', 'S4-10-03', 'S5-08-02', 'S7-08-01'}


def rows(name):
    with (ROOT / 'catalogue' / (name + '.csv')).open(newline='') as stream:
        return list(csv.DictReader(stream))


def score(row, method):
    status = row[method+'_status']
    if status == 'no full-team score':
        return 'NC'
    if status == 'diverged (run log)':
        return '<b>D</b>'
    value = float(row[method+'_team_cm'])
    return f'{value:.2f}' + {'unconverged': '<b>†</b>', 'converged': ''}[status]


def table(headers, body):
    head = ''.join(f'<th scope="col">{escape(x)}</th>' for x in headers)
    cells = ''.join('<tr><th scope="row">'+r[0]+'</th>'+''.join('<td>'+x+'</td>' for x in r[1:])+'</tr>' for r in body)
    return '<div class="scroll" tabindex="0"><table><thead><tr>'+head+'</tr></thead><tbody>'+cells+'</tbody></table></div>'


def physical(records):
    links = []
    for r in records:
        code = escape(r['recording_id'])
        links.append(f'<a href="#{code}">{code}</a>')
    team = [[link]+[score(r,s) for s in SOLVERS] for link,r in zip(links,records)]
    local = [[link]+[f"{float(r[m+'_median_cm']):.2f}" for m in COLS] for link,r in zip(links,records)]
    out = ['<h3>Table 4b · Team error (cm)</h3>', table(['Recording','GTSAM','GBP','ADMM','MESA'], team),
           '<p class="note">† Iteration limit &nbsp; · &nbsp; D Diverged &nbsp; · &nbsp; NC Disconnected team</p>',
           '<h3>Table 4a · Median individual error (cm)</h3>',
           table(['Recording','ORB-SLAM3','ORB-SLAM3 + IMU','RTAB-Map VO','SLAM Toolbox'],local),
           '<h3>Recording locations</h3>']
    for raw in records:
        r = {k:escape(v) for k,v in raw.items()}
        path = r['recording']
        has = raw['recording_id'] in CLEANED
        cleaned = f"<code>cleaned_data/{path}/</code>" if has else ''
        note = 'In cleaned_data, prep_manifest.json records hashes and calibration and inputs/ holds one directory per robot. ' if has else ''
        out.append(f"""<article id="{r['recording_id']}"><strong>{r['recording_id']}</strong> · {r['robots']} robots · {r['duration_s']} s
        <p>{r['roster']}</p><code>raw_data/{path}/</code>{cleaned}<code>results/{path}/</code>
        <details><summary>Original recording and verification</summary><p>Session ID &nbsp; {r['bag_folder']}</p>
        <code>python3 mtg.py show {r['recording_id']}</code>
        <p>raw_data holds one folder per robot with its ROS 2 bag and SHA256SUMS. {note}See truth/ in results for the reference used for scoring and fleet/ for team estimates.</p></details></article>""")
    return ''.join(out)


def network(records):
    cases = rows('replays')
    limits = rows('caps')
    out = ['''<p>Five conditions apply to each method. C0 allows unrestricted delivery. C1 limits the payload. C2 adds both 100 ms delay and 5% loss to C1. C3 adds only delay and C4 adds only loss.</p>
    <p><strong>Read across a row</strong> for error in cm. A fraction gives the number of robots in the scored group when fewer than ten shared a map. The cap is bytes per directed link per 100 ms round for C1–C4. † denotes an iteration limit, D divergence. Online runs report the final state without a batch convergence test.</p>''']
    for r in records:
        code = r['recording_id']
        run = Path(r['recording']).name
        data = []
        for cap in limits:
            mode, method = cap['mode'], cap['method']
            values = [mode.title()+' '+method.upper(), cap[code]]
            for profile in ('C0','C1','C2','C3','C4'):
                case, = [c for c in cases if (c['recording'],c['mode'],c['method'],c['profile']) == (code,mode,method,profile)]
                if case['status']=='diverged':
                    values.append('<b>D</b>')
                else:
                    assert case['status']=='ok'
                    values.append(f"{float(case['ATE_cm']):.2f}" + ('<b>†</b>' if case['converged']=='False' else '')
                                  + (f" ({case['scored_robots']}/10)" if case['scored_robots'] != '10' else ''))
            data.append(values)
        out.append(f'<h3>Source <a href="#{escape(code)}">{escape(code)}</a></h3><code>results/S6/{escape(run)}/</code>')
        out.append(table(['Method','Cap','C0','C1','C2','C3','C4'],data))
    out.append('<p class="note">Use catalogue/replays.csv for the scored groups and errors in centimetres. The archived communication.csv uses metres and lower precision for batch results.</p>')
    return ''.join(out)


def render():
    records = rows('recordings')
    nav = ''.join(f'<a href="#{key}">{key} · {name}</a>' for key,(name,_,_) in SCENARIOS.items())
    diagram = (ROOT/'docs/workflow.svg').read_text()
    parts = [f"""<!doctype html><html lang="en-GB"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Mind the Gap · Recording and replay guide</title><style>
*{{box-sizing:border-box}}body{{margin:0;background:#f2f6f7;color:#142f43;font:16px/1.5 system-ui,sans-serif}}
main{{max-width:1040px;margin:auto;padding:22px 16px}}header,section{{background:white;border:1px solid #d7e4e9;border-radius:14px;padding:clamp(16px,3vw,36px);margin-bottom:20px}}
h1,h2,h3,p{{margin:0 0 .65em}}h1{{font-size:clamp(30px,4vw,46px);letter-spacing:-.04em}}h2{{font-size:26px}}h3{{font-size:17px;margin-top:1.5em}}a,summary{{color:#00666d;font-weight:600}}summary{{cursor:pointer}}
nav{{display:flex;flex-wrap:wrap;gap:7px;margin:20px 0}}nav a{{padding:6px 11px;border-radius:5px;background:#e0f3f1;text-decoration:none}}nav a:hover{{text-decoration:underline}}
svg{{width:100%;height:auto;min-width:650px}}.scroll{{overflow-x:auto}}.note,small{{font-size:14px;color:#465f71}}small{{font-weight:700;letter-spacing:.08em}}b{{color:#ab410e}}
table{{width:100%;font-variant-numeric:tabular-nums;border-collapse:collapse}}th,td{{padding:9px;text-align:right;border-bottom:1px solid #d7e4e9;white-space:nowrap}}th:first-child{{text-align:left}}thead{{background:#edf4f6;font-size:14px}}
article{{border-left:3px solid #228789;padding:5px 14px;margin:16px 0;overflow-wrap:anywhere}}article:target{{background:#e9f6f3}}article p{{font-size:14px}}code{{display:block;overflow-wrap:anywhere;padding:3px 0}}details{{margin-top:8px}}
@media print{{section{{break-before:page}}article,table{{break-inside:avoid}}body{{font-size:11px}}.scroll{{overflow:visible}}}}
</style><main id="top"><header><small>MTG-SLAM &nbsp; / &nbsp; REVIEW GUIDE</small><h1>Mind the Gap</h1>
<p>25 recordings &nbsp; · &nbsp; 194 robot trajectories &nbsp; · &nbsp; 25.2 robot-hours &nbsp; · &nbsp; 75 communication replays</p>
<p>Choose a scenario, then select a recording ID to find its folders. Paths start at the root of the authorised data store. The final two digits of each ID preserve its original recording number.</p><nav>{nav}</nav>
<div class="scroll">{diagram}</div><h3>Check one result offline</h3>
<p>In the <a href="https://github.com/Gani332/MTG-SLAM">MTG-SLAM repository</a>, run the command below with Python 3.11. The included eight-robot example gives 6.09 cm for ADMM in S1-08-01.</p><code>python3 mtg.py demo</code>
<p>Absolute trajectory error (ATE) measures the root mean square distance between estimated and reference positions. Team ATE preserves relative placement by using one alignment. Individual scores fit each robot separately.</p>
<details><summary>Where do I find the data?</summary><p>Start with raw_data for the original ROS 2 recordings, cleaned_data for prepared sensor inputs and reference poses (one recording per scenario), calibration for mounting geometry and camera parameters, or results for estimates. RGB-D images are in each robot’s rgbd.tar. Copy and verify one archive in a separate workspace before unpacking. For S6, open the source run under results/S6, then batch or online and the method plus profile, for example gbp_C2.</p>
<p>Use the exact paths below. S6 has replay outputs only. The repository guide in docs/data.md describes fields, units and checks.</p></details></header>"""]
    for key,(name,fig,question) in SCENARIOS.items():
        parts.append(f'<section id="{key}"><small>RESULTS · FIG. {fig}</small><h2>{key} · {name}</h2><p>{question}</p>')
        if key=='S6':
            parts.append(network([r for r in records if r['recording_id'].startswith('S4-10-')]))
        else:
            parts.append(physical([r for r in records if r['scenario'].startswith(key)]))
        parts.append('<a href="#top">↑ All scenarios</a></section>')
    return '\n'.join(parts)+'</main></html>\n'


if __name__ == '__main__':
    (ROOT/'docs/reviewer.html').write_text(render(),encoding='utf-8')
