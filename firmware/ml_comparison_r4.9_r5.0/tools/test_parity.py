"""Rebuild real C implementations, check every fixture row and adversarial gate/temporal cases."""
from pathlib import Path
import subprocess as sp, tempfile, pandas as pd, numpy as np
P=Path(__file__).resolve().parents[1]; S=P/'firmware/BoardA_R50_Hybrid/src'
d=pd.read_csv(P/'results/refit_fixture.csv'); F=list(pd.read_csv(P/'data/windows.csv').columns[-19:])
fields=['boot','run_id','window','state','q','n_valid','fs','gap','rpm','rpm_min','rpm_max','mask']+F
names=['group','window','rule_sev','rule_cand','ml_cand','ml_sev','ml_streak','or_sev','or_cand','cond_cand','cond_sev','fallback']
def run(rows, exe):
    text='\n'.join(' '.join(str(r[k]) if isinstance(r[k],str) else format(float(r[k]),'.17g') for k in ['group']+fields) for r in rows.to_dict('records'))+'\n'
    s=sp.run([str(exe)],input=text,text=True,capture_output=True,check=True)
    import io
    return pd.read_csv(io.StringIO(s.stdout),names=names)
with tempfile.TemporaryDirectory() as t:
    exe=Path(t)/'fixture'
    sp.run(['gcc','-std=c11','-O2','-Wall','-Wextra','-Werror','-I',str(S),str(P/'tools/fixture_eval.c')]+[str(S/x) for x in ['r4_model.c','r4_profiles_data.c','ml49.c','hybrid50.c']]+['-lm','-o',str(exe)],check=True)
    d['group']=d.groupby('run',sort=False).ngroup()+1
    a=run(d,exe)
    assert len(a)==len(d)
    exp=d.ml_expected.map({-1:0,0:2,1:3})
    assert (a.ml_cand==exp).all(),d.loc[a.ml_cand!=exp]
    # same candidate and severity from source C trace, not independent labels
    match=(a.rule_sev==d.rule_sev)
    print('ML gate + model C parity',len(d),'/',len(d))
    print('Rule original trace severity parity',int(match.sum()),'/',len(d))
    if not match.all(): print(pd.concat([d.loc[~match,['run','window','rule_sev']],a.loc[~match,['rule_sev','rule_cand']]],axis=1).to_string(index=False))
    assert match.all()
    # Python independent reference temporal and hybrid outputs for refit, not accuracy.
    from collections import defaultdict
    last={}; ms=defaultdict(int); cs=defaultdict(int)
    for i,r in d.iterrows():
        o=a.iloc[i]; g=r.group; key=(r.boot,r.run_id,r.window)
        cont=g in last and last[g][:2]==key[:2] and key[2]==last[g][2]+1
        if not cont: ms[g]=cs[g]=0
        mc=int(r.ml_expected)
        ms[g]=ms[g]+1 if mc==1 else 0
        msev=255 if mc<0 else (0 if mc==0 else (2 if ms[g]>=3 else 1))
        rs=int(r.rule_sev)
        assert o.ml_sev==msev and o.ml_streak==ms[g]
        if msev==255 or rs==255:
            assert o.fallback==1 and o.or_sev==rs and o.cond_sev==rs
            cs[g]=0
        else:
            assert o.fallback==0 and o.or_sev==max(rs,msev)
            c=(mc==1) or (rs>0 and (r.rule_path!=2 or rs==2))
            cs[g]=cs[g]+1 if c else 0
            s=2 if cs[g]>=3 else (1 if cs[g] else 0)
            assert o.cond_sev==max(s,2 if rs==2 else 0),(r,o)
        last[g]=key
    print('C temporal and both fusion policies parity',len(d),'/',len(d))
    pd.concat([d[['run','split','label','window','rule_sev','ml_expected']],a.drop(columns=['group','window','rule_sev'])],axis=1).to_csv(P/'results/refit_c_outputs.csv',index=False)
    # Quality, domain, nonfinite, duplicate, gap, new key, low speed.
    base=d[(d.run=='VIB')&(d.split=='vibration_cv')].iloc[0].to_dict()
    rows=[]; expected=[]
    def seq(g, windows, mods, sev):
        for w,mod,ex in zip(windows,mods,sev):
            r={**base,'group':g,'window':w,**mod};rows.append(r);expected.append(ex)
    seq(100,[0,1,2,3],[{}]*4,[1,1,2,2])
    seq(101,[0,1,3,4,5],[{}]*5,[1,1,1,1,2])
    seq(102,[0,1,1,2,3,4],[{}]*6,[1,1,255,1,1,2])
    seq(103,[0,1,2,3,4],[{},{},{'run_id':999},{'run_id':999},{'run_id':999}],[1,1,1,1,2])
    mods=[{'q':1},{'gap':151},{'fs':949},{'fs':1051},{'n_valid':7},{'mask':(1<<19)-2},{'rpm_min':300},{'rpm_max':400},{'rpm':float('nan')},{'rms_z':float('nan')},{'state':5},{'state':1},{'rpm':203.58,'rpm_min':201,'rpm_max':206,'state':4},{'rpm':436.57,'rpm_min':435,'rpm_max':438},{'rpm':274.659,'rpm_min':274,'rpm_max':275}]
    for j,mod in enumerate(mods):
        seq(200+j,[0,1,2,3,4],[{},{},mod,{},{}],[1,1,255,1,1])
    b=run(pd.DataFrame(rows),exe)
    assert b.ml_sev.tolist()==expected,[(i,x,y) for i,(x,y) in enumerate(zip(b.ml_sev.tolist(),expected)) if x!=y]
    print('Injected quality/domain/sequence cases',19,'/',19,';',len(b),'/',len(b),'window assertions')
    print('PASS; no firmware publication paths exercised by this test')
