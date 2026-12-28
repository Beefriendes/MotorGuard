"""Feed comparison-derived severity sequences to actual Board B v0.2.8 HOST shim.
No candidate Board A messages are ever sent to real hardware. Plant is synthetic."""
from pathlib import Path
import pandas as pd, tempfile, subprocess as sp, os
P=Path(__file__).resolve().parents[1]
import argparse
ap=argparse.ArgumentParser(); ap.add_argument('boardb',type=Path); args=ap.parse_args()
B=args.boardb.resolve(); b=B/'firmware/BoardB_A3'; s=b/'src'
flags=['-std=c++17','-Wall','-Wextra','-Werror','-pedantic','-O1','-DARDUINO=10819','-DA3_HOST_TEST','-DMG_HAL_PROFILE=7','-DMG_REAL_H6B_RELEASE=1','-I'+str(B/'tests/arduino_shim'),'-I'+str(b),'-I'+str(s)]
harness=(B/'tests/test_real_h6b.cpp').read_text()
harness=harness.replace('CHECK(argc==2);','CHECK(argc==3);')
orig='if(scenario=="isolated_warning"){'
inject='''if(scenario=="comparison" || scenario=="no_derate") {
                const std::string seq=argv[2];
                CHECK(seq.size()>=4);
                // One message per 512-ms frame, based on an offline candidate severity.
                for(int i=0;i<4;++i){
                    sev=unsigned(seq[i]-'0'); CHECK(sev<=2);
                    go(512);
                    if(i<3) CHECK(mode()!=Mode::DERATING && active(mode()));
                }
                if(scenario=="no_derate"){
                    CHECK(mode()!=Mode::DERATING && active(mode()));
                    sev=0; go(1100); CHECK(mode()==Mode::NORMAL); send('x');
                    CHECK(mode()==Mode::IDLE);
                }else{
                    CHECK(mode()==Mode::DERATING && dp->f5().duty<=450);
                    // Low-speed model abstains. Existing Rule result handles the transition and persistent fault.
                    for(unsigned i=4;i<seq.size() && active(mode());++i){
                        diagnose=seq[i]!='-';
                        if(diagnose){sev=unsigned(seq[i]-'0');CHECK(sev<=2);}
                        go(512);
                    }
                    CHECK(mode()==Mode::FAULT_LATCHED);
                    CHECK(dp->f6().reason&PERSISTENT);
                }
            }else if(scenario=="isolated_warning"){'''
assert orig in harness
harness=harness.replace(orig,inject)
d=pd.read_csv(P/'results/cross_run_predictions.csv')
raw=pd.read_csv(P/'data/windows.csv')
count=0
with tempfile.TemporaryDirectory() as t:
    t=Path(t); f=t/'test.cpp'; f.write_text(harness); exe=t/'test'
    sp.run([os.getenv('CXX','g++')]+flags+[str(s/x) for x in ['hal/esp32_hal.cpp','datapath/datapath.cpp','datapath/mg1.cpp','controller/controller.cpp']]+[str(f),'-o',str(exe)],check=True)
    for name in ['rms_z','all18']:
        for held in ['VIB','VIB2']:
            for method in ['Rule','ML','OR','Conditional']:
                q=d[(d.family==name)&(d.holdout==held)&(d.run==held)&(d.method==method)]
                # Keep actual window order and original low-speed Rule fallback, including the RPM-transition skip.
                q=q.sort_values('window'); seq=''.join(str(x) for x in q.severity.tolist())
                lo=raw[(raw.run==held)&(raw.split=='low_gate')].sort_values('window')
                assert len(seq)==4 and len(lo)==5
                low=''.join('-' if x==255 else str(x) for x in lo.rule_sev.tolist())
                derate='22' in seq
                kind='comparison' if derate else 'no_derate'
                r=sp.run([str(exe),kind,seq+low],capture_output=True,text=True)
                print(name,held,method,seq+low, 'expected_DERATE' if derate else 'expected_NO_DERATE',r.stdout.strip(),r.stderr.strip(),flush=True)
                assert r.returncode==0
                count+=1
print(f'PASS {count}/{count} actual Board B HOST sequence-route checks; not real actuation')
