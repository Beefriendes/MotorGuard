"""Exploratory, run-disjoint cross-validation. No independent final test remains.
The one-feature RMS-Z family was selected after inspecting previous experiments,
so cross-validation is descriptive, not an estimate of deployment accuracy."""
from pathlib import Path
import pandas as pd, numpy as np, json, sklearn
from sklearn.tree import DecisionTreeClassifier, export_text
from sklearn.metrics import confusion_matrix
P=Path(__file__).resolve().parents[1]
D=pd.read_csv(P/'data/windows.csv')
F=list(D.columns[-19:])
def gate(d):
    return (d.q.eq(3)&d.n_valid.ge(8)&d.gap.between(0,150)&d.fs.between(950,1050)&d.state.isin([2,3])&d.rpm.between(274.66,284.66)&d.rpm_min.ge(0)&d.rpm_min.le(d.rpm)&d.rpm_max.ge(d.rpm)&((d.rpm_max-d.rpm_min)/d.rpm).le(.05)&d['mask'].eq((1<<19)-1)&np.isfinite(d[F]).all(axis=1)&d[F].ge(0).all(axis=1)&d[F[12:18]].le(1).all(axis=1))
D['eligible']=gate(D)
D['rule_cand']=np.where(D.rule_sev.isin([0,1,2]),D.rule_sev.gt(0).astype(int),-1)
train=D[(D.split=='train')&D.eligible]; ntest=D[D.split=='normal_test']
assert len(train)==146 and len(ntest)==126 and ntest.eligible.all()
assert len(D[D.split=='vibration_cv'])==8 and D[D.split=='vibration_cv'].eligible.all()
configs={'all18':(F[:-1],2),'rms_z':(['rms_z'],1),'rms_xyz':(F[:3],1)}
def fit(ab,names,depth):
    t=pd.concat([train,ab]); return DecisionTreeClassifier(max_depth=depth,class_weight='balanced',random_state=42).fit(t[names].to_numpy(dtype=np.float32),t.label)
def temporal(rows,cand):
    # same temporal semantics, reset at run/key/GAP, never bridge an abstention
    out=[]; last=None; streak=0
    for (_,r),c in zip(rows.iterrows(),cand):
        key=(r.run,int(r.boot),int(r.run_id)); w=int(r.window)
        if last is None or last[:3]!=key or w!=last[3]+1: streak=0
        if last and last[:3]==key and w<=last[3]: c=-1
        streak=streak+1 if c==1 else 0
        out.append(255 if c<0 else (0 if c==0 else (2 if streak>=3 else 1)))
        if not(last and last[:3]==key and w<=last[3]): last=(*key,w)
    return np.array(out)
def metrics(d,p,s):
    y=d.label.to_numpy(); tn,fp,fn,tp=confusion_matrix(y,p,labels=[0,1]).ravel()
    derates=0
    for _,g in d.assign(sev=s).groupby('run',sort=False):
        v=g.sev.to_numpy(); ids=g.window.to_numpy()
        derates+=int(any(v[i-1]==2 and v[i]==2 and ids[i]==ids[i-1]+1 for i in range(1,len(v))))
    return dict(n=len(y),tn=int(tn),fp=int(fp),fn=int(fn),tp=int(tp),normal_rate=float(tn/(tn+fp)) if tn+fp else None,recall=float(tp/(tp+fn)) if tp+fn else None,sev2=int((s==2).sum()),derate_requests_proxy_runs=derates)
comparisons=[]; preds=[]; model_records=[]
for name,(names,depth) in configs.items():
    for a,b in [('VIB','VIB2'),('VIB2','VIB')]:
        t=D[(D.run==a)&(D.split=='vibration_cv')]; test=pd.concat([ntest,D[(D.run==b)&(D.split=='vibration_cv')]],ignore_index=True)
        model=fit(t,names,depth); ml=model.predict(test[names].to_numpy(dtype=np.float32)); rule=test.rule_cand.to_numpy()
        # Use rule's original temporal severity. ML independent temporal has same N=3.
        rsev=test.rule_sev.to_numpy(); msev=temporal(test,ml)
        # OR max severity; never combine alternating streams into a forged streak.
        oc=np.maximum(rule,ml); osev=np.maximum(rsev,msev)
        # Conditional: retain hard rule candidates; only soft same-axis suspicion needs ML
        # corroboration. Never suppress a rule-confirmed severity 2. Shadow research output only.
        cc=((ml==1)|((rule==1)&((test.rule_path.to_numpy()!=2)|(rsev==2)))).astype(int)
        csev=np.maximum(temporal(test,cc),np.where(rsev==2,2,0))
        model_records.append(dict(family=name,train=a,test=b,tree=export_text(model,feature_names=names,decimals=9)))
        pairs={'Rule':(rule,rsev),'ML':(ml,msev),'OR':(oc,osev),'Conditional':(cc,csev)}
        for method,(p,s) in pairs.items():
            comparisons.append(dict(family=name,train=a,holdout=b,method=method,**metrics(test,p,s)))
            for (_,r),pi,si in zip(test.iterrows(),p,s):
                preds.append(dict(family=name,train=a,holdout=b,method=method,run=r.run,window=r.window,label=r.label,pred=int(pi),severity=int(si)))
# One experimental deployable-to-SHADOW model refit on both stimulus runs. H6b normal test
# excluded from numerical model fitting but seen in model family selection; do not call final holdout.
model=fit(D[D.split=='vibration_cv'],['rms_z'],1); t=model.tree_
assert t.node_count==3 and int(t.feature[0])==0
threshold=float(t.threshold[0]); assert model.predict(np.array([[0.0],[1.0]],dtype=np.float32)).tolist()==[0,1]
(P/'results/model.json').write_text(json.dumps(dict(sklearn=sklearn.__version__,model='RMS-Z decision stump',feature_index=2,threshold=threshold,normal_train=len(train),vib_train=8,normal_excluded=int((D.split=='train').sum()-len(train)),training_all_positive_run_count=2,selection='exploratory; both stimulus runs seen; no blind final holdout',tree=export_text(model,feature_names=['rms_z'],decimals=12),fold_trees=model_records),indent=2)+'\n')
pd.DataFrame(comparisons).to_csv(P/'results/cross_run_metrics.csv',index=False)
pd.DataFrame(preds).to_csv(P/'results/cross_run_predictions.csv',index=False)
# Expected outputs of refit (C parity fixture only, not validation).
D['ml_expected']=np.where(D.eligible,model.predict(D[['rms_z']].to_numpy(dtype=np.float32)),-1)
D.to_csv(P/'results/refit_fixture.csv',index=False)
src=P/'firmware/BoardA_R49_ML/src'
(src/'ml49_tree.h').write_text('/* Generated; exploratory RMS-Z decision stump, 280 rpm only. */\n#pragma once\n#define ML49_RMS_Z_THRESHOLD '+format(threshold,'.17g')+'\n')
for dst in ['BoardA_R50_Hybrid','BoardA_Comparison_SelfTest']:
    target=P/'firmware'/dst/'src/ml49_tree.h'
    if target.parent.is_dir(): target.write_bytes((src/'ml49_tree.h').read_bytes())
print(pd.DataFrame(comparisons).to_string(index=False)); print('refit threshold',threshold)
