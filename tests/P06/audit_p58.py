"""Audit ulang kontur mask biner dari gambar debug asli; tidak menjalankan PyBullet."""
import argparse, ast, csv, hashlib, math
from pathlib import Path
import cv2
import numpy as np

SHA = 'e8d8522d9a72c767f3284437ec8b6032eac7efe13f6d1f10a5b314958db46eef'
CASES = [('P05',17,4,'p58_p05_trial17_scan04.png'),('P05',26,4,'p58_p05_trial26_scan04.png'),('P05',35,1,'p58_p05_trial35_scan01.png'),('P06',25,1,'p58_p06_trial25_scan01.png'),('P06',26,1,'p58_p06_trial26_scan01.png')]

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--source',required=True,type=Path)
    ap.add_argument('--images',type=Path,default=Path(__file__).resolve().parent/'gambar')
    ap.add_argument('--out',type=Path,default=Path(__file__).resolve().parent/'audit_kontur.csv')
    args=ap.parse_args()
    raw=args.source.read_bytes()
    if hashlib.sha256(raw).hexdigest()!=SHA: raise ValueError('SHA-256 source tidak sama dengan pengujian formal')
    tree=ast.parse(raw)
    names={'VISUAL_SEARCH_MIN_AREA','VISUAL_SEARCH_MIN_SCORE','VISUAL_SEARCH_STRICT_MIN_AREA','VISUAL_SEARCH_STRICT_MIN_SCORE','VISUAL_SEARCH_STRICT_SHAPE_SCORE','VISUAL_SEARCH_SHAPE_MARGIN'}
    nodes=[n for n in tree.body if (isinstance(n,ast.FunctionDef) and n.name=='classify_shape_from_contour') or (isinstance(n,ast.Assign) and len(n.targets)==1 and isinstance(n.targets[0],ast.Name) and n.targets[0].id in names)]
    ns={'cv2':cv2,'math':math};exec(compile(ast.Module(body=nodes,type_ignores=[]),str(args.source),'exec'),ns)
    rows=[]
    for test,trial,scan,name in CASES:
        image=cv2.imread(str(args.images/name))
        if image is None or image.shape!=(720,1920,3): raise ValueError(f'Gambar tidak valid: {name}')
        panel=image[:,960:,:]
        if not np.all(panel==panel[:,:,0:1]) or not set(np.unique(panel)).issubset({0,255}): raise ValueError(f'Mask bukan biner: {name}')
        mask=panel[:,:,0].copy()
        contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        for c in sorted(contours,key=cv2.contourArea,reverse=True):
            area=cv2.contourArea(c)
            if area<ns['VISUAL_SEARCH_MIN_AREA']: continue
            label,_,m=ns['classify_shape_from_contour'](c)
            ts=m['shape_scores']['triangle']; alt=max(m['shape_scores']['box'],m['shape_scores']['cylinder']); score=.45+.55*ts; margin=ts-alt
            pre=ts>=.2 and score>=ns['VISUAL_SEARCH_MIN_SCORE']
            checks={'area_ok':area>=ns['VISUAL_SEARCH_STRICT_MIN_AREA'],'score_ok':score>=ns['VISUAL_SEARCH_STRICT_MIN_SCORE'],'shape_ok':ts>=ns['VISUAL_SEARCH_STRICT_SHAPE_SCORE'],'margin_ok':margin>=ns['VISUAL_SEARCH_SHAPE_MARGIN']}
            rows.append(dict(test=test,trial=trial,scan=scan,image=name,area_px2=area,bbox=str(m['bbox']),vertices=m['vertices'],rectangularity=m['rectangularity'],circularity=m['circularity'],visual_shape_label=label,target_shape_score=ts,best_alternative_score=alt,visual_score=score,shape_margin=margin,prefilter_ok=pre,**checks,visual_gate_ok=pre and all(checks.values())))
    with args.out.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print(f'{len(rows)} kontur dari {len(CASES)} frame: {args.out}')
if __name__=='__main__': main()
