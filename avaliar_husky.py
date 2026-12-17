#!/usr/bin/env python3
import argparse
from bisect import bisect_left
import csv
from decimal import Decimal
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def ns(s):
    return int(Decimal(s)*10**9)


def pairs(t, delta=10**9, tol=20_000_000):
    for i,x in enumerate(t):
        target=x+delta
        j=bisect_left(t,target,i+1)
        choices=[k for k in (j-1,j) if i<k<len(t)]
        if choices:
            k=min(choices,key=lambda k:abs(t[k]-target))
            if abs(t[k]-target)<=tol:
                yield i,k


def stats(x):
    return dict(n=len(x), rmse=float(np.sqrt(np.mean(np.square(x)))) if len(x) else None,
                mediana=float(np.median(x)) if len(x) else None)


def accuracy(gt, est, timestamps, indices):
    gt_xyz=np.array([gt[t][:3] for t in timestamps])
    es_xyz=np.array([est[t][:3] for t in timestamps])
    ate=[]
    if len(timestamps)>=3:
        a=es_xyz-es_xyz.mean(axis=0); b=gt_xyz-gt_xyz.mean(axis=0)
        if np.linalg.matrix_rank(a)>=2 and np.linalg.matrix_rank(b)>=2:
            u,_,vt=np.linalg.svd(a.T@b)
            s=np.eye(3); s[-1,-1]=np.linalg.det(u@vt)
            ate=np.linalg.norm(a@u@s@vt-b,axis=1)
    trans,ang=[],[]
    if indices:
        gr=Rotation.from_quat([gt[t][3:] for t in timestamps]); er=Rotation.from_quat([est[t][3:] for t in timestamps])
        i,j=np.asarray(indices).T
        a=gr[i].inv().apply(gt_xyz[j]-gt_xyz[i]); b=er[i].inv().apply(es_xyz[j]-es_xyz[i]); trans=np.linalg.norm(a-b,axis=1)
        ga=gr[i].inv()*gr[j]; ea=er[i].inv()*er[j]; ang=np.degrees((ga.inv()*ea).magnitude())
    return dict(poses=len(timestamps),ate_m=stats(ate),rpe_m=stats(trans),rpe_graus=stats(ang))


def read_run(file,truth):
    with file.open(newline='') as f:
        rows=list(csv.DictReader(f))
    t=[ns(x['stamp']) for x in rows]
    if t!=list(truth) or any(i!=int(r['frame']) for i,r in enumerate(rows)):
        raise ValueError(f'{file.name}: log não cobre a sequência de referência, na mesma ordem.')
    valid=[r['valid']=='1' for r in rows]
    first=next((i for i,v in enumerate(valid) if v),None)
    lost=[]; i=first if first is not None else len(t)
    while i<len(t):
        if valid[i]:
            i+=1; continue
        start=i
        while i<len(t) and not valid[i]: i+=1
        lost.append(dict(primeiro_quadro=start, quadros=i-start, duracao_observada_s=(t[min(i,len(t)-1)]-t[start])/1e9, sem_recuperacao_ate_fim=i==len(t)))
    times={key:dict(mediana=float(np.median(vals)), p95=float(np.percentile(vals,95))) for key in ('read_ms','gray_ms','dark_ms','clahe_ms','realce_ms','track_ms','pipeline_ms') if (vals:=[float(r[key]) for r in rows if r.get(key) not in ('',None)])}
    est={ts:tuple(float(r[k]) for k in ('tx','ty','tz','qx','qy','qz','qw')) for ts,r in zip(t,rows) if r['valid']=='1' and r['segment']=='1'}
    rep=dict(quadros=len(t),poses_validas=sum(valid),cobertura_pct=100*sum(valid)/len(t),
             inicio_s=(t[first]-t[0])/1e9 if first is not None else None,
             perdas_apos_inicio=lost, tempos_ms=times,
             quadros_acima_do_intervalo=sum(r.get('period_overrun')=='1' for r in rows) if 'period_overrun' in rows[0] else None)
    return rep,est


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('gt',type=Path); p.add_argument('logs',type=Path,nargs='+'); args=p.parse_args()
    gt={}
    for l in args.gt.read_text().splitlines():
        if l and not l.startswith('#'):
            t,*xyzq=l.split(); gt[ns(t)]=tuple(float(x) for x in xyzq)
    if not gt or any(a>=b for a,b in zip(gt,list(gt)[1:])):
        raise ValueError('Referência vazia ou não crescente.')
    runs=[]
    for file in args.logs:
        rep,est=read_run(file,gt); timestamps=list(est)
        rep['primeiro_trecho_continuo']=accuracy(gt,est,timestamps,list(pairs(timestamps)))
        runs.append((file,rep,est))
    result={'execucoes':{str(file):rep for file,rep,_ in runs}}
    if len(runs)>1:
        common=sorted(set.intersection(*(set(est) for _,_,est in runs)))
        pair_indices=list(pairs(common))
        result['comparacao_trechos_iniciais_comuns']={str(file):accuracy(gt,est,common,pair_indices) for file,_,est in runs}
    print(json.dumps(result,indent=2,ensure_ascii=False))

if __name__=='__main__':
    try: main()
    except (ValueError, OSError, KeyError, ZeroDivisionError) as e: raise SystemExit(f'Erro: {e}') from e
