#!/usr/bin/env python3
import argparse
from bisect import bisect_left
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median
import xml.etree.ElementTree as ET

NS = 10**9


def stamp(msg):
    s = msg.header.stamp
    return s.sec * NS + s.nanosec


def tum_time(t):
    return f'{t // NS}.{t % NS:09d}'


def bracket(t, keys, max_gap):
    j = bisect_left(keys, t)
    if j < len(keys) and keys[j] == t:
        return (t, t)
    if 0 < j < len(keys) and keys[j] - keys[j-1] <= max_gap:
        return (keys[j-1], keys[j])
    return None


def camera_pose(sdf, np, Rot):
    root = ET.parse(sdf).getroot()
    models = [root] if root.tag == 'model' else root.findall('model')
    if len(models) != 1:
        raise ValueError('Use o SDF de um único modelo do Husky, não o SDF do mundo.')
    model = models[0]
    links = model.findall('link')
    items = {el.attrib['name']: (el, '__model__') for el in links}
    items.update({el.attrib['name']: (el, el.get('attached_to') or '__model__') for el in model.findall('frame')})
    matches = [(el.attrib['name'], s) for el in links for s in el.findall('sensor') if s.get('type') == 'rgbd_camera']
    if len(matches) != 1:
        raise ValueError(f'Esperava uma rgbd_camera no SDF e foi encontrada {len(matches)}.')

    def local(el, parent):
        p = el.find('pose')
        if p is None:
            return parent, np.zeros(3), Rot.identity()
        vals = [float(x) for x in (p.text or '').split()]
        if (len(vals) != 6 or not np.isfinite(vals).all() or p.get('degrees', 'false') not in ('0', 'false')
                or p.get('rotation_format', 'euler_rpy') != 'euler_rpy'):
            raise ValueError('Pose SDF não suportada, esperava-se xyz/rpy em radianos.')
        return p.get('relative_to') or p.get('frame') or parent, np.array(vals[:3]), Rot.from_euler('xyz', vals[3:])

    def resolve(ref, seen):
        if ref in ('__model__', model.get('name')):
            return np.zeros(3), Rot.identity()
        if ref not in items or ref in seen:
            raise ValueError(f'Referência SDF não resolvida: {ref}.')
        parent, t, r = local(*items[ref])
        p, q = resolve(parent, seen | {ref})
        return p + q.apply(t), q * r
    link, sensor = matches[0]
    ref, t, r = local(sensor, link)
    p, q = resolve(ref, set())
    optical = Rot.from_euler('xyz', [-math.pi/2, 0., -math.pi/2])
    return p + q.apply(t), q * r * optical


def run():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument('bag')
    a.add_argument('--sdf', type=Path, help='SDF do modelo convertido a partir da descrição usada no spawn')
    a.add_argument('--out', type=Path, help='Pasta nova')
    a.add_argument('--prefix', default='/a200_0000/sensors/camera_0')
    a.add_argument('--gt', default='/experimento/gt_model')
    a.add_argument('--storage', default='sqlite3')
    a.add_argument('--gap-ms', type=float, default=50.0)
    opt = a.parse_args()
    if bool(opt.sdf) != bool(opt.out) or (opt.out and opt.out.exists()) or not 0 < opt.gap_ms < float('inf'):
        a.error('Use --sdf e --out juntos.')
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image, CameraInfo
    from nav_msgs.msg import Odometry
    rgb, depth, info = [opt.prefix.rstrip('/') + x for x in ('/color/image','/depth/image','/color/camera_info')]
    types = {rgb: Image, depth: Image, info: CameraInfo, opt.gt: Odometry}

    def read(topics):
        r = rb.SequentialReader()
        r.open(rb.StorageOptions(uri=opt.bag, storage_id=opt.storage), rb.ConverterOptions('', ''))
        missing = set(topics) - {t.name for t in r.get_all_topics_and_types()}
        if missing:
            raise ValueError('Tópicos ausentes: ' + ', '.join(sorted(missing)))
        r.set_filter(rb.StorageFilter(topics=list(topics)))
        while r.has_next():
            topic, data, _ = r.read_next()
            yield topic, deserialize_message(data, types[topic])

    image_stamps = {rgb: Counter(), depth: Counter()}
    formats = {rgb: set(), depth: set()}
    cfg, frames = set(), set()
    last, backwards, gt = {}, Counter(), {}
    for topic, msg in read(types):
        t = stamp(msg)
        if topic in last and t < last[topic]:
            backwards[topic] += 1
        last[topic] = t
        if topic in image_stamps:
            image_stamps[topic][t] += 1
            formats[topic].add((msg.width, msg.height, msg.encoding, msg.header.frame_id))
        elif topic == info:
            cfg.add((msg.width, msg.height, tuple(msg.k), tuple(msg.d), msg.distortion_model, msg.header.frame_id))
        else:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            pose = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
            if not all(math.isfinite(x) for v in pose for x in v) or abs(math.hypot(*pose[1])-1) > .001:
                raise ValueError('Pose de referência inválida.')
            if t in gt and gt[t] != pose:
                raise ValueError('Poses diferentes compartilham timestamp de referência.')
            frames.add((msg.header.frame_id, msg.child_frame_id))
            gt[t] = pose
    keys = sorted(gt)
    rk, dk = (set(x) for x in image_stamps.values())
    pairs = sorted(rk & dk)
    usable = [t for t in pairs if bracket(t, keys, opt.gap_ms * 10**6)]
    interior = sum(bool(keys) and keys[0] <= t <= keys[-1] for t in pairs)
    duplicates = sum(n-1 for c in image_stamps.values() for n in c.values())

    def intervals(seq):
        ds = [(b-a)/10**6 for a,b in zip(seq,seq[1:])]
        return {'mediana_ms': median(ds), 'maior_ms': max(ds)} if ds else None
    report = dict(rgb=len(rk), depth=len(dk), pares_exatos=len(pairs), rgb_sem_depth=len(rk-dk),
                  depth_sem_rgb=len(dk-rk), duplicatas=duplicates, regressoes=dict(backwards),
                  poses_gt=len(gt), frames_gt=sorted(frames), pares_com_gt=len(usable),
                  pares_fora_do_intervalo_gt=len(pairs)-interior, pares_em_lacunas_gt=interior-len(usable),
                  intervalos_pares=intervals(pairs), intervalos_gt=intervals(keys), gap_ms=opt.gap_ms,
                  calibracoes_distintas=len(cfg), formatos={k: sorted(v) for k,v in formats.items()})
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not opt.out:
        return
    if not usable or len(cfg) != 1 or frames != {('world','husky_model')} or backwards or duplicates or interior != len(usable):
        raise ValueError('Falha na integridade da sequência: veja a auditoria acima.')
    w, h, k, d, model, frame = next(iter(cfg))
    if model != 'plumb_bob' or len(d) != 5 or any(d) or not all(math.isfinite(x) for x in k) or min(k[0],k[4]) <= 0:
        raise ValueError('Calibração diferente da câmera pinhole simulada sem distorção.')
    for topic, enc in ((rgb,'rgb8'), (depth,'32FC1')):
        if len(formats[topic]) != 1 or next(iter(formats[topic]))[:3] != (w,h,enc):
            raise ValueError(f'Tamanho inesperados em {topic}.')
    if next(iter(formats[rgb]))[3] != frame:
        raise ValueError('Imagem RGB e CameraInfo discordam sobre o frame.')
    import cv2
    import numpy as np
    from cv_bridge import CvBridge
    from scipy.spatial.transform import Rotation as Rot, Slerp
    lever, optical = camera_pose(opt.sdf,np,Rot)
    opt.out.mkdir(parents=True)
    for sub in ('rgb','depth'):
        (opt.out/sub).mkdir()
    idx = {t:i for i,t in enumerate(usable)}
    cv = CvBridge()
    far_pixels = written = 0
    for topic,msg in read([rgb,depth]):
        t = stamp(msg)
        if t not in idx:
            continue
        if topic == rgb:
            image = cv.imgmsg_to_cv2(msg,'bgr8')
            sub = 'rgb'
        else:
            z = cv.imgmsg_to_cv2(msg,'passthrough')
            positive = np.isfinite(z) & (z > 0)
            far_pixels += int(np.count_nonzero(positive & (z > 65.535)))
            valid = positive & (z <= 65.535)
            image = np.zeros(z.shape,dtype=np.uint16)
            image[valid] = np.maximum(1,np.rint(z[valid].astype(np.float64)*1000)).astype(np.uint16)
            sub = 'depth'
        if not cv2.imwrite(str(opt.out/sub/f'{idx[t]:06d}.png'),image):
            raise ValueError(f'Falha ao salvar a imagem {idx[t]}.')
        written += 1
    if written != 2*len(usable):
        raise ValueError('Contagem de PNGs errada.')
    with (opt.out/'associations.txt').open('w') as assoc,(opt.out/'groundtruth.tum').open('w') as gtfile:
        for i,t in enumerate(usable):
            a,b = bracket(t,keys,opt.gap_ms*10**6)
            p,q = gt[a]
            if a == b:
                pos,rot = np.array(p),Rot.from_quat(q)
            else:
                p2,q2 = gt[b]
                f = (t-a)/(b-a)
                pos = (1-f)*np.array(p)+f*np.array(p2)
                rot = Slerp([0,1],Rot.from_quat([q,q2]))(f)
            values = list(pos+rot.apply(lever))+list((rot*optical).as_quat())
            s = tum_time(t)
            assoc.write(f'{s} rgb/{i:06d}.png {s} depth/{i:06d}.png\n')
            gtfile.write(s+' '+' '.join(f'{x:.12f}' for x in values)+'\n')
    report.update(dict(camera_xyz_modelo_m=lever.tolist(), camera_quat_optico_xyzw=optical.as_quat().tolist(),
                       pixels_acima_de_65_535_m=far_pixels, camera_info=dict(width=w,height=h,k=k,d=d,frame_id=frame)))
    (opt.out/'audit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(f'Exportação: {len(usable)} pares completos e {far_pixels} pixels acima de 65,535 m.')
    print('Centro e orientação óptica no modelo:',lever,optical.as_quat())


if __name__ == '__main__':
    try:
        run()
    except (OSError, ValueError, RuntimeError, ET.ParseError) as e:
        raise SystemExit(f'Erro: {e}') from e
