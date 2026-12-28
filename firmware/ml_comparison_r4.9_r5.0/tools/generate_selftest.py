from pathlib import Path
import pandas as pd
P=Path(__file__).resolve().parents[1]
d=pd.read_csv(P/'results/refit_fixture.csv');a=pd.read_csv(P/'results/refit_c_outputs.csv')
F=list(pd.read_csv(P/'data/windows.csv').columns[-19:])
d['group']=d.groupby('run',sort=False).ngroup()+1
f=P/'firmware/BoardA_Comparison_SelfTest/fixtures.h'
lines=['#pragma once','#include <stdint.h>',
       'struct Fixture { uint32_t group,boot,run,window; int32_t state; uint32_t q,n_valid; double fs,gap,rpm,rpm_min,rpm_max; uint32_t mask; double f[19]; uint8_t rule,ml,or_sev,conditional, fallback; };',
       'static const Fixture kFixtures[]={']
for i,r in d.iterrows():
    e=a.iloc[i]
    assert r.run==e.run and r.window==e.window
    fields=['group','boot','run_id','window','state','q','n_valid','fs','gap','rpm','rpm_min','rpm_max','mask']
    lines.append('    {'+','.join(format(float(r[k]),'.17g') for k in fields)+',{'+','.join(format(float(r[k]),'.17g') for k in F)+'},'+','.join(str(int(e[k])) for k in ['rule_sev','ml_sev','or_sev','cond_sev','fallback'])+'},')
lines.append('};')
f.write_text('\n'.join(lines)+'\n')
