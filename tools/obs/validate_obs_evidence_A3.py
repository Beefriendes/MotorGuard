#!/usr/bin/env python3
"""Offline evidence integrity gate for one Board A R4.7-OBS boot/log.
Does not send commands, approve motion, certify diagnostic accuracy, or infer B receipt from #OD.
Use the original raw serial or dual terminal log, from boot to final status after IDLE.
"""
import argparse, base64, collections, math, re, struct, sys
from pathlib import Path
PREFIX = re.compile(r'^\d\d:\d\d:\d\d\.\d{3} (A|B|PC)\| ')
def fields(line):
    return dict(p.split('=',1) for p in line.split(',') if '=' in p)
def audit(path):
    errors=[]; wins=collections.defaultdict(lambda:collections.defaultdict(list)); live={}; tx={}; tel=[]; stats=[]; boot=[]; short=[]; epochs=0
    def err(s): errors.append(s)
    for lineno, line in enumerate(Path(path).read_text(encoding='utf-8',errors='replace').splitlines(),1):
        m=PREFIX.match(line)
        if m:
            if m.group(1)!='A': continue
            line=line[m.end():]
        if line.startswith('A2,BOOT,Board A'): boot.append(line)
        if line.startswith('A2,LIVE,'):
            w=int(fields(line)['a2_window'])
            if w in live: err(f'duplicate LIVE id {w}')
            live[w]=line
        elif line.startswith('TX,DIAGNOSIS,'):
            f=fields(line); w=int(f['window_id'])
            if w in tx: err(f'duplicate TX id {w}')
            tx[w]=f
        elif line.startswith('A1,OBSQ,'): stats.append(fields(line))
        elif line.startswith('A2,STATUS2,'): short.append(fields(line))
        elif line.startswith('A2,MODE,LIVE'): epochs+=1
        elif line.startswith('#OM,'):
            try:
                t=list(map(int,line.split(',')[1:]))
                if len(t)!=10: raise ValueError('length')
                tel.append((lineno,t))
            except ValueError: err(f'malformed telemetry line {lineno}')
        elif line.startswith('#O'):
            try:
                tag,w,*p=line.split(','); w=int(w) if tag!='#OLOST' else int(p[0])
                if tag=='#OLOST': err(f'explicit dropped window {w}'); continue
                if tag not in ('#OW','#OS','#OE','#OC','#OF','#OG','#OP','#OD'): raise ValueError('tag')
                wins[w][tag].append((lineno,p))
            except (ValueError,IndexError): err(f'malformed observation line {lineno}')
    if len(boot)!=1: err(f'expected one A boot, got {len(boot)}')
    if not boot or 'R4.7-OBS-candidate' not in boot[0]: err('wrong firmware banner')
    if not live: err('no LIVE records')
    if set(wins)!=set(live): err(f'LIVE/OBS mismatch missing={sorted(set(live)-set(wins))[:12]} extra={sorted(set(wins)-set(live))[:12]}')
    if not stats or not short: err('missing final OBSQ/STATUS2')
    else:
        for k in ('obs_lost_windows','obs_lost_tel','lost_logs'):
            if any(int(s[k])!=0 for s in stats): err(f'{k} nonzero')
        if int(stats[-1]['obs_windows'])!=len(wins): err(f'final OBSQ count {stats[-1]["obs_windows"]} != {len(wins)}')
        if any(int(s['tx_short'])!=0 for s in short): err('tx_short nonzero: #OD is not TX completion')
    if len({(t[1],t[2],t[3]) for _,t in tel})!=len(tel): err('duplicate telemetry identity')
    for w,rec in wins.items():
        try:
            for tag,n in (('#OW',7),('#OE',1),('#OC',15),('#OF',19),('#OG',17),('#OD',9)):
                if len(rec[tag])!=1 or len(rec[tag][0][1])!=n: raise ValueError(f'{tag} count/length')
            raw=[]
            if len(rec['#OS'])!=8: raise ValueError('raw block count')
            blocks={int(p[0]):base64.b64decode(p[1],validate=True) for _,p in rec['#OS'] if len(p)==2}
            if sorted(blocks)!=list(range(8)) or any(len(b)!=384 for b in blocks.values()): raise ValueError('raw block integrity')
            for i in range(8): raw.extend(struct.unpack('<192h',blocks[i]))
            if sum(raw)&0xffffffff != int(rec['#OE'][0][1][0]): raise ValueError('checksum')
            W=rec['#OW'][0][1]; C=rec['#OC'][0][1]; G=rec['#OG'][0][1]; D=rec['#OD'][0][1]
            if len(rec['#OP'])!=int(G[8]): raise ValueError('profile count vs n_evals')
            profiles=[]
            for _,p in rec['#OP']:
                if len(p)!=12 or len(p[6])!=19 or len(p[7])!=19 or set(p[6]+p[7])-set('.LH'): raise ValueError('profile shape')
                profiles.append(int(p[0]))
            if len(set(profiles))!=len(profiles): raise ValueError('duplicate Profile')
            # Rebuild accepted telemetry context from records already logged before this window.
            boot_b,run,n,nv=map(int,C[:4]); t0,t1,now=map(int,C[12:15]); span=(t1-t0)&0xffffffff
            rows=[t for ln,t in tel if ln<rec['#OC'][0][0] and t[1]==boot_b and t[2]==run and (t[0]-t0)&0xffffffff<span]
            if len(rows)!=n: raise ValueError(f'telemetry count {len(rows)} != {n}')
            valid=[t for t in rows if t[9]&3==3 and t[8]!=5]
            if len(valid)!=nv: raise ValueError('valid telemetry count')
            last=t0; gap=0
            for t in rows: gap=max(gap,(t[0]-last)&0xffffffff); last=t[0]
            gap=max(gap,(t1-last)&0xffffffff)
            if gap!=float(C[8]): raise ValueError('telemetry gap')
            if rows and rows[-1][8]!=int(C[9]): raise ValueError('motor state')
            if valid:
                rpm=[t[4]/10.0 for t in valid]; total=0.
                for r in rpm: total+=r
                actual=[total/len(rpm),min(rpm),max(rpm),sum(t[5] for t in valid)/len(valid)]
                if not all(math.isclose(x,float(y),rel_tol=0,abs_tol=1e-10) for x,y in zip(actual,C[4:8])): raise ValueError('mean/min/max/current not reproducible')
                if valid[-1][3]!=int(C[11]): raise ValueError('telemetry_seq')
            pub=int(D[0])
            if pub==0:
                if w not in tx: raise ValueError('missing TX line')
                f=tx[w]; expected={'severity':D[1],'score':D[2],'label':D[3],'flags':D[4],'telemetry_seq':D[5],'boot':D[6],'run':D[7]}
                if any(int(f[k],0)!=int(v,0) for k,v in expected.items()): raise ValueError('TX vs OD mismatch')
            elif pub not in (1,2,3) or w in tx: raise ValueError('SKIP/TX mismatch')
            if w in live and int(fields(live[w])['src_window'])!=int(W[5]): raise ValueError('temporal id vs LIVE')
        except (ValueError,IndexError,KeyError,struct.error) as e: err(f'window {w}: {e}')
    print(f'LIVE={len(live)} OBS={len(wins)} telemetry={len(tel)} boot={len(boot)} LIVE entries={epochs}')
    print(f'errors={len(errors)}')
    for e in errors[:30]: print('ERROR',e)
    print('EVIDENCE_INTEGRITY='+('NOT_MET' if errors else 'PASS'))
    return bool(errors)
if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__); ap.add_argument('log')
    sys.exit(audit(ap.parse_args().log))
