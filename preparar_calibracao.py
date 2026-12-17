#!/usr/bin/env python3
"""Preenche os intrínsecos do Husky a partir da auditoria, no formato ORB-SLAM3 v1."""
import argparse
import json
import re
from pathlib import Path


def render(audit, template, fps):
    camera = audit['camera_info']
    k,d = camera['k'],camera['d']
    if len(k)!=9 or len(d)!=5 or fps<1:
        raise ValueError('Calibração ou taxa nominal inválida.')
    subs = dict(zip(('Camera1.fx','Camera1.fy','Camera1.cx','Camera1.cy'),(float(k[0]),float(k[4]),float(k[2]),float(k[5]))))
    subs.update(dict(zip(('Camera1.k1','Camera1.k2','Camera1.p1','Camera1.p2','Camera1.k3'),map(float,d))))
    subs.update({'Camera.width':int(camera['width']),'Camera.height':int(camera['height']),
                 'Camera.fps':fps,'Camera.RGB':0,'RGBD.DepthMapFactor':1000.0})
    for key,v in subs.items():
        template,n=re.subn(r'^'+re.escape(key)+r'\s*:[^\n]*$',f'{key}: {v}',template,flags=re.M)
        if n!=1:
            raise ValueError(f'Esperava uma única chave {key} no modelo.')
    return template

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('audit',type=Path)
    p.add_argument('modelo_yaml',type=Path)
    p.add_argument('saida_yaml',type=Path)
    p.add_argument('--fps',type=int,default=30)
    a=p.parse_args()
    try:
        text=render(json.loads(a.audit.read_text()),a.modelo_yaml.read_text(),a.fps)
        with a.saida_yaml.open('x') as f: f.write(text)
    except (ValueError, OSError, KeyError) as e:
        raise SystemExit(f'Erro: {e}') from e
