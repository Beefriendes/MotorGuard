"""Use frozen Board A C pipeline; original 12/20 acquisition directory passed explicitly."""
import sys, subprocess, pathlib, hashlib, pandas as pd, numpy as np
P=pathlib.Path(__file__).resolve().parents[1]
src=P/'BoardA_A2_R48_TinyML/src'
names=[f'{f}_{a}' for f in ('rms','peak','cf','kurt','f1_high','f2_1x') for a in 'xyz']+['current_mean_ma']
root=pathlib.Path(sys.argv[1])
runs=[(0,k,root/'dataset/2026-12-20'/f'normal_d900_r{k}') for k in (1,2,3,4)]+[(1,k,root/'abnormal'/f'loose_d900_r{k}') for k in (2,3,4)]
exe=P/'results/extract'
subprocess.run(['gcc','-O2','-std=c11','-I'+str(src),str(P/'tools/extract.c'),*[str(src/f) for f in ('r4_pipeline.c','r4_spectral.c','a21_preprocess.c','a22_features.c','a22_fft.c')],'-lm','-o',str(exe)],check=True)
rows=[]; excluded=[]; provenance=[]; buf=[]
for y,k,d in runs:
    f=d/f'normal_d900_r{k}_context.csv'; v=d/f'normal_d900_r{k}_vibration.csv'
    assert f.exists() and v.exists(),d
    run=f'{"loose" if y else "normal"}_d900_r{k}'
    for file in [f,v]:
        provenance.append({'run':run,'path':str(file.relative_to(root)),'sha256':hashlib.sha256(file.read_bytes()).hexdigest()})
    c=pd.read_csv(f,comment='#'); a=pd.read_csv(v,comment='#')
    assert not c.window_id.duplicated().any()
    groups=dict(tuple(a.groupby('window_id',sort=False)))
    for w in c.itertuples():
        g=groups.get(w.window_id)
        reason=''
        # This range includes confirmed bad windows 29..36 and disputed neighbours.
        if y and k==4 and 27<=w.window_id<=37: reason='known_or_suspected_FIFO_corruption'
        elif g is None or len(g)!=512 or np.any(np.diff(g.sample_index)!=1): reason='incomplete_or_noncontiguous_samples'
        elif w.quality_flags!=3 or w.n_telemetry<8 or not 0<=w.max_gap_ms<=150: reason='bad_quality'
        elif not 950<=w.fs_hz<=1050: reason='fs_outside_950_1050'
        elif not (431.57<=w.rpm_mean<=441.57 and 0<=w.rpm_min<=w.rpm_mean<=w.rpm_max and (w.rpm_max-w.rpm_min)/w.rpm_mean<=0.05): reason='rpm_gate'
        if reason:
            excluded.append(dict(run=run,window=w.window_id,reason=reason)); continue
        xyz=g[['ax_mps2','ay_mps2','az_mps2']].to_numpy()
        if not np.isfinite(xyz).all() or np.max(np.abs(xyz))>19.614: 
            excluded.append(dict(run=run,window=w.window_id,reason='nonfinite_or_out_of_range_samples')); continue
        rows.append(dict(run=run,window=w.window_id,label=y,split='holdout' if k==3 else 'train',rpm=w.rpm_mean,fs=w.fs_hz))
        buf.append(' '.join(map(str,[w.fs_hz,w.rpm_mean,w.current_mean_ma,*xyz.ravel()])))
    for wid in sorted(set(groups)-set(c.window_id)):
        excluded.append(dict(run=run,window=wid,reason='no_context'))
out=subprocess.run([str(exe)],input='\n'.join(buf)+'\n',text=True,capture_output=True,check=True)
assert len(rows)==len(out.stdout.splitlines())
valid=[]
for row,line in zip(rows,out.stdout.splitlines()):
    s,mask,*feat=line.split(','); fs=list(map(float,feat))
    if int(s)!=0 or int(mask)!=((1<<19)-1) or not all(np.isfinite(fs)) or min(fs)<0 or any(x>1 for x in fs[12:18]):
        excluded.append(dict(run=row['run'],window=row['window'],reason='feature_invalid')); continue
    valid.append(dict(row,**dict(zip(names,fs))))
pd.DataFrame(valid).to_csv(P/'data/features.csv',index=False)
pd.DataFrame(excluded).to_csv(P/'data/excluded.csv',index=False)
pd.DataFrame(provenance).to_csv(P/'data/source_sha256.csv',index=False)
print(pd.DataFrame(valid).groupby(['split','run','label']).size())
print(pd.DataFrame(excluded).groupby(['run','reason']).size())
