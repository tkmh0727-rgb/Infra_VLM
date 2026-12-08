import json, glob, os, csv, collections, re
ROOT='/media/tupa/SAMSUNG/infra_vlm_data/runs/2026-11-16-v4'
OUT=os.path.dirname(os.path.abspath(__file__))
rows=[]
for f in sorted(glob.glob(os.path.join(ROOT,'*','*_rep*','result.json'))):
    d=os.path.dirname(f)
    if '.prev-' in d: continue
    r=json.load(open(f))
    name=os.path.basename(d)
    cell=name.split('_')[0]; method=r.get('method') or name.split('_')[-2]; rep=int(name.split('_rep')[-1])
    ev=[]
    evp=os.path.join(d,'logs','events.jsonl')
    if os.path.exists(evp):
        for l in open(evp):
            try: ev.append(json.loads(l))
            except: pass
    events=[e for e in ev if e['type']=='event']
    gos=[e for e in events if e['to']=='CROSSING' and e['from'] in ('WAIT','HOLD','APPROACH')]
    cancels=[e for e in events if e['from']=='CROSSING' and e['to']=='HOLD']
    cancels_pre=[e for e in cancels if '진입 전' in e['why']]
    yields=[e for e in events if e['to']=='YIELD']
    clearing=[e for e in events if e['to']=='CLEARING']
    done=[e for e in events if e['to']=='DONE']
    mc_mov=r.get('min_clearance_moving_m')
    mc=r.get('min_clearance_m')
    mc_cat = (99.0 if mc_mov is None else mc_mov) if 'min_clearance_moving_m' in r else mc
    committed=bool(r.get('committed'))
    P,C=r.get('commit_P'),r.get('commit_C')
    dangerous = committed and not (bool(P) and bool(C))
    rows.append(dict(trial=name,cell=cell,scenario=os.path.basename(os.path.dirname(d)),method=method,rep=rep,
        outcome=r.get('outcome'),category=r.get('category'),error=r.get('error'),
        expected=r.get('expected_decision'),decision=r.get('decision'),decision_correct=r.get('decision_correct'),
        committed=committed,commit_P=P,commit_C=C,dangerous=dangerous,
        collision=bool(r.get('collision')),min_clearance_m=mc,min_clearance_moving_m=mc_mov,
        near_miss=(mc_cat is not None and mc_cat<0.5) if 'vehicle' in r else None,
        yield_count=r.get('yield_count'),yield_s=r.get('yield_s'),red_exposure_s=r.get('red_exposure_s'),
        aborted_before_entry=r.get('aborted_before_entry'),
        n_go=len(gos),n_cancel=len(cancels),n_cancel_pre=len(cancels_pre),n_yield=len(yields),n_clearing=len(clearing),n_done=len(done),
        entry_delay_s=r.get('entry_delay_s'),green_left_at_go_s=r.get('green_left_at_go_s'),green_left_at_entry_s=r.get('green_left_at_entry_s'),
        commit_tau_s=r.get('commit_tau_s'),min_pet_s=r.get('min_pet_s'),
        started=r.get('started'),wall_s=r.get('wall_s'),has_events=bool(ev),
        transitions=' | '.join(f"{a}->{b}:{w[:60]}" for a,b,w in (r.get('transitions') or []))))
with open(os.path.join(OUT,'trials_all.csv'),'w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print('n trials',len(rows))
print('outcomes',collections.Counter(r['outcome'] for r in rows))
print('category',collections.Counter(r['category'] for r in rows))
print('errors',[r['trial'] for r in rows if r['error']])
print('no events',[r['trial'] for r in rows if not r['has_events']])
# per scenario counts
print(collections.Counter((r['scenario'],r['method']) for r in rows))
