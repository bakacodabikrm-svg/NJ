"""Compute rigid per-camera mounts from surveyed points on the stationary car."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
try:
    from .vision import Calibration, read_factory
except ImportError:
    from vision import Calibration, read_factory


def fit_mount(camera, body):
    camera,body = np.asarray(camera,dtype=float),np.asarray(body,dtype=float)
    if (camera.shape!=body.shape or camera.ndim!=2 or camera.shape[1]!=3
            or len(camera)<3 or not np.isfinite([camera,body]).all()):
        raise ValueError('Need at least three finite paired 3D points in mm')
    source = camera-camera.mean(axis=0)
    dest = body-body.mean(axis=0)
    u,s,vt = np.linalg.svd(source.T @ dest)
    if s[1] <= max(s[0]*1e-4,1e-6):
        raise ValueError('Calibration marks are collinear')
    sign = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1.,1.,sign]) @ u.T
    matrix = np.eye(4)
    matrix[:3,:3], matrix[:3,3] = r,body.mean(axis=0)-r@camera.mean(axis=0)
    return matrix


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('samples_csv')
    parser.add_argument('factory_dir')
    parser.add_argument('output_json')
    parser.add_argument('--max-check-mm',type=float,required=True,
                        help='allowed worst independent point error from your grasp error budget')
    args = parser.parse_args()
    if not 0 < args.max_check_mm < float('inf'):
        parser.error('--max-check-mm must be positive and finite')
    with open(args.samples_csv,newline='',encoding='utf-8-sig') as f:
        rows = list(csv.DictReader(f))
    serials = sorted({p['serial'] for p in rows})
    if len(serials)!=2:
        parser.error('Expected point observations from the two camera serials')
    result = {}
    for serial in serials:
        factory = read_factory(serial,args.factory_dir)
        k = factory['rgb_intrinsic']
        width,height=k['width'],k['height']
        roi=factory.get('rgb_valid_roi',[0,0,width,height])
        if factory.get('color_mode')=='native 640x360 padded top/bottom 60 to 640x480':
            roi=[0,60,640,360]
        left,top,w,h=roi
        if not (0<=left<left+w<=width and 0<=top<top+h<=height):
            parser.error(f'{serial}: invalid calibrated image ROI')
        optical = Calibration([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0,0,1]],np.eye(4),
                              factory['rgb_distortion'])
        pairs = {'fit':([],[]),'check':([],[])}
        for p in (p for p in rows if p['serial']==serial):
            c,b = pairs[p['use']]
            u,v,z = (float(p[k]) for k in ('u','v','depth_mm'))
            if not (z>0 and left<=u<left+w and top<=v<top+h):
                parser.error(f'{serial}: sample outside native colour image or no depth')
            c.append(optical.point((u,v),z))
            b.append([float(p[k]) for k in ('x_mm','y_mm','z_mm')])
        if len(pairs['check'][0])<1:
            parser.error(f'{serial}: missing independent check point')
        m = fit_mount(*pairs['fit'])
        c,b = map(np.asarray,pairs['check'])
        errors = np.linalg.norm(c@m[:3,:3].T + m[:3,3]-b,axis=1)
        print(f'{serial} check: {len(errors)} points, max {max(errors):.2f} mm, RMS {np.mean(errors**2)**.5:.2f} mm')
        if not np.isfinite(errors).all() or np.max(errors)>args.max_check_mm:
            parser.error('Check points exceed the chosen grasp error budget')
        result[serial] = {'body_from_camera':m.tolist()}
    out = Path(args.output_json)
    tmp = out.with_suffix(out.suffix+'.tmp')
    tmp.write_text(json.dumps(result,indent=2),encoding='utf-8')
    tmp.replace(out)


if __name__=='__main__':
    main()
