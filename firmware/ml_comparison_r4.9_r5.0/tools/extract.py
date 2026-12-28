"""Extract exact capture features and CRC-checked LIVE observations. No classifier output used as truth."""
from pathlib import Path
import argparse, csv, hashlib, zipfile, json, struct
import obs_decode as obs
P=Path(__file__).resolve().parents[1]
ap=argparse.ArgumentParser(); ap.add_argument('upload',type=Path); a=ap.parse_args(); U=a.upload
sources=[]
def readzip(name,suffix):
    p=U/name
    if not any(x['file']==p.name for x in sources): sources.append(dict(file=p.name,sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
    with zipfile.ZipFile(p) as z:
        names=[n for n in z.namelist() if n.endswith(suffix)]
        assert len(names)==1,names
        return json.loads(z.read(names[0]))
W=readzip('MotorGuard_A2_R35e_candidate_2026-12-24.zip','/windows_features.json')
R=readzip('MotorGuard_A2_R35e_Y1_Candidate_2026-12-25.zip','/normal_runs_results.json')['candY']
F=obs.FEATURES
rows=[]
PATHS={None:-1,'OUTER_RULE':0,'INNER_CURRENT_VIBRATION':1,'INNER_SPECTRAL_MECHANICAL_SAME_AXIS':2,'ACCEPTED':3}
for run in ['normal_d600_r1d','normal_d600_r2','normal_d600_r3','normal_d600_r4','normal_d600_r5','normal_d450_r4b','normal_d450_r5']:
    lookup={w['window_id']:w for w in R[run]['per_window']}
    for w in W[run]:
        if not w['steady']: continue
        r=lookup[w['window_id']]
        split='train' if run in ('normal_d600_r1d','normal_d600_r2','normal_d600_r3') else ('low_gate' if 'd450' in run else 'normal_test')
        role='compliant' if run in ('normal_d600_r1d','normal_d600_r2','normal_d450_r4b') else 'rest_interval_deviation'
        rows.append(dict(run=run,split=split,label=0,label_basis='normal_capture_'+role,window=int(w['window_id']),boot=int(w['boot']),run_id=int(w['run']),state=int(w['state']),q=int(w['quality_flags']),n_valid=int(w['n_valid']),fs=float(w['fs_hz']),gap=float(w['max_gap_ms']),rpm=float(w['rpm_mean']),rpm_min=float(w['rpm_min']),rpm_max=float(w['rpm_max']),mask=int(w['mask']),rule_sev=int(r['severity']),rule_disp=int(r['disposition']),rule_path=PATHS[r['path']],**{f:w['features'][f] for f in F}))
for run,filename,hi,lo in [
    ('H6b','MVP_H6b_LIVE_20261225.log',range(234,258),[]),
    ('VIB','MVP_H6b_VIB_20261225.log',range(197,201),range(201,206)),
    ('VIB2','MVP_H6b_VIB2_20261225.log',range(182,186),range(186,191))]:
    p=U/filename; sources.append(dict(file=p.name,sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
    good,_,report=obs.decode(p); assert not report['incomplete'] and not report['checksum_failed'] and not report['malformed_lines']
    if run=='VIB2':
        (P/'host_test/vib2_high_four_windows.bin').write_bytes(b''.join(struct.pack('<hhh',*a) for i in hi for a in good[i]['raw']))
    for i in list(hi)+list(lo):
        w=good[i]; c=w['C']; g=w['G']; fs=w['W']; sev=int(g[11])
        if i in hi: assert g[0]=='1' and sev in (0,1,2)
        label=0 if run=='H6b' else 1
        split='normal_test' if run=='H6b' else ('vibration_cv' if i in hi else 'low_gate')
        # Domain transition windows are intentionally not assigned an anomaly truth.
        if i in lo and int(g[11])==255: label=-1
        basis='no_stimulus_operator_report' if run=='H6b' else ('external_vibration_operator_report_no_exact_start_end' if label==1 else 'transition_not_scored')
        rows.append(dict(run=run,split=split,label=label,label_basis=basis,window=int(fs[5]),boot=int(c[0]),run_id=int(c[1]),state=int(c[9]),q=3 if g[0]=='1' else (int(fs[4]) | (2 if int(c[10]) else 0)),n_valid=int(c[3]),fs=float(fs[6]),gap=float(c[8]),rpm=float(c[4]),rpm_min=float(c[5]),rpm_max=float(c[6]),mask=(1<<19)-1,rule_sev=sev,rule_disp=int(g[15]),rule_path=int(g[5]) if int(g[5])<4 else -1,**dict(zip(F,map(float,w['F'])))))
# All features are floats exactly as provided by the frozen C feature pipeline; no FFT reimplementation.
with open(P/'data/windows.csv','w',newline='') as f:
    cw=csv.DictWriter(f,fieldnames=list(rows[0])); cw.writeheader();cw.writerows(rows)
(P/'data/sources.json').write_text(json.dumps(sources,indent=2)+'\n')
print('Extracted',len(rows),'rows. By split:',__import__('collections').Counter(r['split'] for r in rows))
