#!/usr/bin/env python3
import argparse
from bisect import bisect_left
from decimal import Decimal
import math
from pathlib import Path
import sys

import numpy as np

NS = 10**9
CAM = '/a200_0000/sensors/camera_0'


def stamp(s):
    return int(Decimal(s)*NS)


def rows(p):
    return [l.split() for l in p.read_text(encoding='utf-8').splitlines() if l.strip() and not l.lstrip().startswith('#')]


def read_assoc(p):
    r=rows(p)
    if not r or any(len(x)!=4 for x in r):
        raise ValueError('Associações precisam de quatro colunas: tempo RGB, arquivo RGB, tempo depth, arquivo depth.')
    times=[stamp(x[0]) for x in r]
    if any(a>=b for a,b in zip(times,times[1:])):
        raise ValueError('Timestamps RGB das associações devem ser estritamente crescentes.')
    return r,times


def nearest(times,t,tol):
    j=bisect_left(times,t)
    k=min((k for k in (j-1,j) if 0<=k<len(times)),key=lambda k:abs(times[k]-t),default=None)
    return k if k is not None and abs(times[k]-t)<=tol else None


def link_input(root,n):
    p=(root/n).resolve(strict=True)
    if not p.is_file() or not p.is_relative_to(root):
        raise ValueError(f'Entrada de imagem fora da sequência ou inválida: {n}')
    return p


def prepare(a):
    import cv2
    root=a.seq.resolve(strict=True)
    r,_=read_assoc(a.assoc)
    if not math.isfinite(a.clip) or not 0<a.clip or not 1<=a.grade<=64:
        raise ValueError('Informe um clip positivo e uma grade de 1 a 64.')
    if not 0<a.brilho<=1:
        raise ValueError('Brilho deve ser maior que zero e menor ou igual a 1.')
    out=a.out.resolve(); out.mkdir(parents=True,exist_ok=False)
    for sub in ('sem_clahe','com_clahe','depth'):
        (out/sub).mkdir()
    # As duas condições usam o mesmo PNG de profundidade, sem recodificar.
    for sub in ('sem_clahe','com_clahe'):
        (out/sub/'depth').symlink_to('../depth',target_is_directory=True)
    c=cv2.createCLAHE(clipLimit=a.clip,tileGridSize=(a.grade,a.grade))
    lut=np.rint(np.arange(256)*a.brilho).astype(np.uint8)
    acc=[]
    for i,(tr,rgb,td,depth) in enumerate(r):
        rgb=link_input(root,rgb); depth=link_input(root,depth)
        image=cv2.imread(str(rgb),cv2.IMREAD_UNCHANGED)
        if image is None or image.dtype!=np.uint8:
            raise ValueError(f'RGB inválido ou não é de 8 bits: {rgb.name}')
        if image.ndim==3 and image.shape[2] in (3,4):
            image=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY if image.shape[2]==3 else cv2.COLOR_BGRA2GRAY)
        elif image.ndim!=2:
            raise ValueError(f'Formato RGB inesperado: {image.shape}')
        d=cv2.imread(str(depth),cv2.IMREAD_UNCHANGED)
        if d is None or d.shape!=image.shape or d.dtype!=np.uint16:
            raise ValueError(f'Profundidade precisa ser PNG de 16 bits na mesma grade RGB: {depth.name}')
        if a.brilho!=1:
            image=cv2.LUT(image,lut)
        filtered=c.apply(image)
        name=f'{i:06}.png'
        (out/'depth'/name).symlink_to(depth)
        for sub,im in (('sem_clahe',image),('com_clahe',filtered)):
            if not cv2.imwrite(str(out/sub/name),im,[cv2.IMWRITE_PNG_COMPRESSION,2]):
                raise OSError(f'Falha ao salvar {name}.')
        acc.append(f'{tr} {name} {td} depth/{name}\n')
        if i==len(r)//2:
            sample=np.hstack((image,filtered)); bar=np.zeros((31,sample.shape[1]),np.uint8)
            for j,title in enumerate(('Sem CLAHE','Com CLAHE')):
                cv2.putText(bar,title,(8+j*image.shape[1],22),cv2.FONT_HERSHEY_SIMPLEX,.56,255,1,cv2.LINE_AA)
            if not cv2.imwrite(str(out/'amostra.png'),np.vstack((bar,sample))):
                raise OSError('Falha ao salvar amostra.png.')
    (out/'associacoes.txt').write_text(''.join(acc),encoding='utf-8')
    (out/'config_clahe.txt').write_text(f'pares={len(r)}\nclipLimit={a.clip}\ngrade={a.grade}x{a.grade}\nbrilho_multiplicador={a.brilho}\n',encoding='utf-8')
    print(f'{len(r)} pares preparados. CLAHE: clipLimit={a.clip}, grade={a.grade}x{a.grade}, brilho comum={a.brilho}.')


def poses(p,times,tol):
    r=rows(p)
    if any(len(x)!=8 for x in r):
        raise ValueError(f'{p.name}: formato TUM inválido.')
    stamps=[stamp(x[0]) for x in r]
    if any(a>=b for a,b in zip(stamps,stamps[1:])) or any(not np.isfinite(list(map(float,x[1:]))).all() for x in r):
        raise ValueError(f'{p.name}: timestamps repetidos, fora de ordem ou dados não finitos.')
    result={}; outside=0
    for t,x in zip(stamps,r):
        j=nearest(times,t,tol)
        if j is None:
            outside+=1; continue
        if j in result:
            raise ValueError(f'{p.name}: duas poses associadas ao mesmo par.')
        result[j]=np.asarray(x[1:4],dtype=float)
    return result,outside


def aligned(estimate,ref):
    x=estimate-estimate.mean(axis=0); y=ref-ref.mean(axis=0)
    u,s,vt=np.linalg.svd(x.T@y)
    if s[0]<=0 or s[1]<=1e-9*s[0]:
        raise ValueError('As poses em comum são paradas ou praticamente colineares e não há alinhamento 3D confiável.')
    rot=u@np.diag([1,1,np.linalg.det(u@vt)])@vt
    fit=x@rot+ref.mean(axis=0)
    return fit,np.linalg.norm(fit-ref,axis=1)


def compare(a):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    _,times=read_assoc(a.assoc)
    conditions=['Sem CLAHE','Com CLAHE']
    runs=[]; kfs=[]
    for d in (a.sem,a.com):
        p=d/'CameraTrajectory.txt'
        # SaveTrajectoryTUM pode não gerar arquivo quando não há mapa exportável.
        m,outside=poses(p,times,1000) if p.is_file() else ({},0)
        if not p.is_file():
            if not a.aceitar_sem_trajetoria:
                raise ValueError(f'Sem CameraTrajectory.txt em {d.name} e confira o status e o log da execução.')
            print(f'AVISO: sem trajetória exportada em {d.name}. Contada como cobertura zero.')
        if outside:
            raise ValueError(f'{d.name}: {outside} poses não correspondem à sequência. Confira os arquivos usados.')
        runs.append(m)
        p=d/'KeyFrameTrajectory.txt'; kfs.append(str(len(rows(p))) if p.is_file() else '—')
    use=sorted(set(runs[0])&set(runs[1])); N=len(times)
    errs=[None,None]; fits=[]; gt_used=None; warning=''; total_gt=None
    if a.gt:
        gt,outside=poses(a.gt,times,1000)
        if not gt:
            raise ValueError('Nenhum timestamp da referência coincide com a entrada. Use a referência da mesma gravação.')
        if outside: print(f'Referência: {outside} poses fora das associações foram ignoradas.')
        total_gt=len(gt); use=sorted(set(use)&set(gt))
        if len(use)>=3:
            gt_used=np.array([gt[k] for k in use]); tmp=[aligned(np.array([m[k] for k in use]),gt_used) for m in runs]
            fits,errs=map(list,zip(*tmp))
        else: warning='ATE indisponível: menos de três poses em comum com a referência.'
    else: warning='ATE indisponível: nenhuma referência foi informada.'
    def fmt(v):return f'{v:.3f}'.replace('.',',')
    def coverage(m):return f'{len(m)}/{N} ({100*len(m)/N:.2f}%)'.replace('.',',')
    def rm(e):return fmt(100*np.sqrt(np.mean(e**2))) if e is not None else '—'
    def fmetric(index,op):return fmt(100*op(errs[index])) if errs[index] is not None else '—'
    lines=['# Comparação ORB-SLAM3 RGB-D: CLAHE desligado × ligado','',f'Pares de entrada por condição: {N}.']
    if total_gt is not None:lines += [f'Pares de entrada com referência: {total_gt}/{N}.',f'Timestamps comuns às duas condições e à referência: {len(use)}.']
    lines += ['', '| Métrica | Sem CLAHE | Com CLAHE |','| --- | ---: | ---: |',
              f'| Poses exportadas / pares (cobertura) | {coverage(runs[0])} | {coverage(runs[1])} |',
              f'| Quadros-chave exportados | {kfs[0]} | {kfs[1]} |',
              f'| RMSE do ATE de posição (cm) | {rm(errs[0])} | {rm(errs[1])} |',
              f'| ATE médio (cm) | {fmetric(0,np.mean)} | {fmetric(1,np.mean)} |',
              f'| P95 do ATE (cm) | {fmetric(0,lambda x:np.percentile(x,95))} | {fmetric(1,lambda x:np.percentile(x,95))} |','']
    if warning:lines += [warning,'']
    lines += ['ATE: erro 3D após alinhamento rígido independente por condição, sem ajuste de escala, nos mesmos timestamps.',
              'Cobertura é a fração de pares com pose exportada; não mede precisão nem conta diretamente perdas e recuperações.']
    a.out.mkdir(exist_ok=False,parents=True)
    summary='\n'.join(lines)+'\n'; (a.out/'comparacao.md').write_text(summary,encoding='utf-8'); print(summary)
    if fits:
        fig,axs=plt.subplots(1,2,figsize=(11.4,4.7),layout='constrained'); ax=axs[0]
        ax.plot(gt_used[:,0],gt_used[:,1],lw=3,alpha=.7,label='Gazebo')
        for label,x,e in zip(conditions,fits,errs):
            ax.plot(x[:,0],x[:,1],ls='--',lw=1.5,label=label)
            axs[1].plot([(times[k]-times[0])/NS for k in use],e*100,label=label)
        ax.set(xlabel='X no Gazebo (m)',ylabel='Y no Gazebo (m)',title='Trajetória alinhada'); ax.set_aspect('equal',adjustable='box')
        axs[1].set(xlabel='Tempo do percurso (s)',ylabel='Erro 3D (cm)',title='ATE nos instantes comuns')
        for ax in axs:ax.grid(alpha=.25);ax.legend()
        fig.savefig(a.out/'comparacao.png',dpi=170);plt.close(fig)


def groundtruth(a):
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from scipy.spatial.transform import Rotation, Slerp
    _,times=read_assoc(a.assoc)
    if not math.isfinite(a.max_gap_ms) or a.max_gap_ms<=0:
        raise ValueError('Limite de intervalo da referência deve ser positivo.')
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(a.bag.resolve(strict=True)),storage_id=a.storage),rosbag2_py.ConverterOptions('',''))
    typ={t.name:t.type for t in reader.get_all_topics_and_types()}
    if typ.get(a.topic)!='nav_msgs/msg/Odometry':
        raise ValueError(f'{a.topic} não existe no bag como nav_msgs/msg/Odometry.')
    filt=rosbag2_py.StorageFilter(); filt.topics=[a.topic];reader.set_filter(filt)
    data={}
    while reader.has_next():
        _,raw,_=reader.read_next(); m=deserialize_message(raw,Odometry)
        if (m.header.frame_id,m.child_frame_id)!=(a.frame,a.child):
            raise ValueError(f'Frames da referência: {m.header.frame_id!r}, {m.child_frame_id!r}. Confirme os frames e a extrínseca antes de ajustar os argumentos.')
        tt=m.header.stamp.sec*NS+m.header.stamp.nanosec
        pp,qq=m.pose.pose.position,m.pose.pose.orientation
        xyz=(pp.x,pp.y,pp.z); q=(qq.x,qq.y,qq.z,qq.w)
        if not np.isfinite((*xyz,*q)).all() or np.linalg.norm(q)<1e-10:
            raise ValueError('Pose de referência inválida.')
        if data and tt<=last:
            if tt==last and data[last]==(xyz,q):continue
            raise ValueError('Timestamps da referência regressivos ou duplicados com poses distintas.')
        data[tt]=(xyz,q); last=tt
    if len(data)<2:raise ValueError('Menos de duas poses de referência.')
    times_gt=sorted(data); base=times_gt[0]; out=[]
    rel=Rotation.from_quat(a.quat); trans=np.array(a.xyz)
    for val in times:
        k=bisect_left(times_gt,val)
        if k<len(times_gt) and times_gt[k]==val:
            xyz,q=data[val]; orient=Rotation.from_quat(q)
        elif 0<k<len(times_gt) and times_gt[k]-times_gt[k-1]<=round(a.max_gap_ms*1e6):
            t0,t1=times_gt[k-1:k+1]; (p0,q0),(p1,q1)=data[t0],data[t1]
            frac=(val-t0)/(t1-t0); xyz=(1-frac)*np.array(p0)+frac*np.array(p1)
            orient=Slerp([0,1],Rotation.from_quat([q0,q1]))([frac])[0]
        else:continue
        cam=xyz+orient.apply(trans); cq=(orient*rel).as_quat()
        out.append(f'{val//NS}.{val%NS:09d} '+ ' '.join(f'{v:.12f}' for v in (*cam,*cq))+'\n')
    if not out:raise ValueError('Sem sobreposição temporal entre as imagens e a referência.')
    if not np.isfinite(trans).all():raise ValueError('Extrínseca não finita.')
    with a.out.open('x',encoding='utf-8') as fp:fp.writelines(out)
    print(f'Referência da câmera: {len(out)}/{len(times)} pares, sem extrapolar nem interpolar sobre lacunas grandes.')


def main():
    p=argparse.ArgumentParser(description=__doc__); sub=p.add_subparsers(dest='cmd',required=True)
    s=sub.add_parser('preparar'); s.add_argument('--seq',type=Path,required=True);s.add_argument('--assoc',type=Path,required=True);s.add_argument('--out',type=Path,required=True)
    s.add_argument('--clip',type=float,default=2);s.add_argument('--grade',type=int,default=8);s.add_argument('--brilho',type=float,default=1);s.set_defaults(fn=prepare)
    s=sub.add_parser('comparar')
    for key in ('assoc','sem','com','out'):s.add_argument('--'+key,type=Path,required=True)
    s.add_argument('--gt',type=Path);s.add_argument('--aceitar-sem-trajetoria',action='store_true');s.set_defaults(fn=compare)
    s=sub.add_parser('referencia');s.add_argument('--bag',type=Path,required=True);s.add_argument('--assoc',type=Path,required=True);s.add_argument('--out',type=Path,required=True)
    s.add_argument('--storage',default='');s.add_argument('--topic',default='/experimento/gt_model');s.add_argument('--frame',default='world');s.add_argument('--child',default='husky_model');s.add_argument('--max-gap-ms',type=float,default=50)
    s.add_argument('--xyz',nargs=3,type=float,required=True,metavar=('X','Y','Z'));s.add_argument('--quat',nargs=4,type=float,required=True,metavar=('QX','QY','QZ','QW'));s.set_defaults(fn=groundtruth)
    a=p.parse_args()
    try:a.fn(a)
    except (ImportError,OSError,ValueError,RuntimeError,ArithmeticError) as e:
        print(f'ERRO: {e}',file=sys.stderr);return 1
    return 0

if __name__=='__main__':
    sys.exit(main())
