"""Image evidence of separation at a visible green fruit/stem joint on the bench tree."""
from dataclasses import dataclass
import json
from pathlib import Path

import cv2
import numpy as np


MODEL = Path(__file__).with_name('mango_yolo') / 'green_detachment.json'


@dataclass(frozen=True)
class Observation:
    status: str
    epoch: float
    features: dict
    reason: str


def _foliage(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, (32, 42, 18), (100, 255, 255))


def _xyxy(box):
    a = np.asarray(getattr(box, 'xyxy', box), dtype=float)
    if a.shape != (4,) or not np.isfinite(a).all() or not (0 <= a[0] < a[2] <= 640 and 0 <= a[1] < a[3] <= 360):
        raise ValueError('Invalid detection in the 640×360 RGB image')
    return a


class DetachmentTracker:
    def __init__(self, reference_bgr, target_xyxy, *, model_path=MODEL):
        self.profile = json.loads(Path(model_path).read_text(encoding='utf8'))
        self.enabled_for_control = self.profile['enabled_for_control'] is True
        self.pull_epoch = self.last_epoch = None
        self.window = []
        self.template = None
        if reference_bgr.shape != (360,640,3):
            raise ValueError('Detachment model requires a 640×360 exposure')
        self.box = _xyxy(target_xyxy)
        x, y, r, b = np.rint(self.box).astype(int)
        self.w, self.h = r-x, b-y
        if self.w < 18 or self.h < 20 or y < .65*self.h or b >= 359:
            return
        mask = _foliage(reference_bgr)
        self.background_rows=[]
        for cy in range(360):
            left=max(0,x-self.w)
            right=min(640,r+self.w)
            nearby=np.r_[reference_bgr[cy,left:x:2],reference_bgr[cy,r:right:2]]
            nongreen=np.r_[mask[cy,left:x:2],mask[cy,r:right:2]]==0
            nearby=nearby[nongreen]
            # Exposed floor or shelf can be dark under a ledge. Its same-row
            # reference colour discriminates measured background from a white finger.
            nearby=nearby[(nearby.max(1)<205)&(nearby.max(1)>12)]
            self.background_rows.append(nearby.astype(np.int16))
        self.surface_hsv = cv2.cvtColor(reference_bgr,cv2.COLOR_BGR2HSV)[
            y+round(.22*self.h):y+round(.73*self.h), x+round(.20*self.w):x+round(.80*self.w)]
        self.core = mask[y+int(.10*self.h):y+int(.48*self.h), x+int(.22*self.w):x+int(.78*self.w)].copy()
        if np.mean(self.core > 0) < .55:
            return
        # Find the green neck just above the actual fruit. Reject a view without a visible support.
        mid = (x+r)//2
        xx = np.arange(max(x,mid-int(.22*self.w)), min(r,mid+int(.22*self.w)+1))
        valid = xx[np.mean(mask[y-5:y-1, xx] > 0,axis=0) > .5]
        if not len(valid):
            return
        self.neck = int(np.median(valid))
        self.tx = max(0, self.neck-int(.44*self.w))
        self.ty = max(0, y-int(.57*self.h))
        self.template = reference_bgr[self.ty:y-3,self.tx:min(640,self.neck+int(.44*self.w)+1)].copy()
        if self.template.shape[0]<8 or self.template.shape[1]<9 or float(self.template.std(axis=(0,1)).max())<10:
            self.template=None

    def start_pull(self, epoch):
        self.pull_epoch = self.last_epoch = float(epoch)
        self.window.clear()

    def retained_surface(self,image,jaw):
        """Recover visible fruit-coloured lobes on either side of the closed fingers."""
        if self.template is None or image is None or image.shape!=(360,640,3):
            return None
        try:
            jaw=_xyxy(jaw)
        except (TypeError,ValueError):
            return None
        x,y,r,b=self.box
        w,h=self.w,self.h
        jx,jy,jr,jb=jaw
        # The reference fruit supplies the colour distribution. Do not accept bare white pads.
        ref=self.surface_hsv.reshape(-1,3)
        ref=ref[(ref[:,0]>=32)&(ref[:,0]<=100)&(ref[:,1]>42)]
        if len(ref)<.08*w*h:
            return None
        lo,hi=np.percentile(ref,[6,94],axis=0)
        low=np.maximum((32,45,15),lo-[4,29,45]).astype(np.uint8)
        high=np.minimum((100,255,250),hi+[6,48,52]).astype(np.uint8)
        u=max(0,int(max(x-.85*w,jx-.35*w)))
        v=max(0,int(max(y-.20*h,jy-.40*h)))
        right=min(640,round(min(r+.85*w,jr+.35*w)))
        bottom=min(360,round(min(b+1.80*h,jb+.15*h)))
        if right-u<8 or bottom-v<8:
            return None
        hsv=cv2.cvtColor(image[v:bottom,u:right],cv2.COLOR_BGR2HSV)
        mask=cv2.inRange(hsv,low,high)
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
        _,_,parts,_=cv2.connectedComponentsWithStats(mask)
        pieces=[]
        for px,py,pw,ph,area in parts[1:]:
            available_h=min(h,360-v-py)
            if (area<max(55,.05*w*available_h) or not .12*w<=pw<=1.28*w or not .18*available_h<=ph<=1.35*h
                    or area/(pw*ph)<.33):
                continue
            pieces.append((u+px,v+py,u+px+pw,v+py+ph,area))
        if not 1<=len(pieces)<=3:
            return None
        fx,fy,fr,fb=(min(p[0] for p in pieces),min(p[1] for p in pieces),
                     max(p[2] for p in pieces),max(p[3] for p in pieces))
        visible_h=min(h,360-fy)
        if (sum(p[4] for p in pieces)<max(120,.20*w*visible_h)
                or not (.29*w<fr-fx<1.55*w and max(12,.3*visible_h)<fb-fy<1.35*h
                        and abs((fr+fx-r-x)/2)<.82*w)):
            return None
        if len(pieces)>1 and min(p[3] for p in pieces)-max(p[1] for p in pieces)<.08*visible_h:
            return None
        return np.array((fx,fy,fr,fb),dtype=float)

    def _features(self, image, fruits, jaws):
        if self.template is None or image.shape != (360,640,3):
            return {}, '未辨清原挂点'
        if len(jaws)!=1:
            return {}, '未唯一看到前爪'
        x,y,r,b=self.box
        w,h=self.w,self.h
        plausible=[]
        for box in fruits:
            f=_xyxy(box)
            fx,fy,fr,fb=f
            if (abs((fx+fr-x-r)/2)<.85*w and -.32*h<fy-y<1.9*h and .40*w<fr-fx<1.65*w
                    and fb-fy>.32*h):
                plausible.append(f)
        source='yolo'
        if len(plausible)<=1 and self.profile.get('visible_surface',False):
            recovered=self.retained_surface(image,jaws[0])
            if recovered is not None:
                if plausible:
                    ax,ay,ar,ab=plausible[0]
                    bx,by,br,bb=recovered
                    shared=max(0,min(ar,br)-max(ax,bx))*max(0,min(ab,bb)-max(ay,by))
                    agrees=shared>=.63*min((ar-ax)*(ab-ay),(br-bx)*(bb-by))
                else:
                    agrees=True
                if agrees:
                    plausible=[recovered]
                    source='visible_surface'
        if len(plausible)!=1:
            return {}, '果实不可见或身份不唯一'
        fx,fy,fr,fb=plausible[0]
        jx,jy,jr,jb=_xyxy(jaws[0])
        th,tw=self.template.shape[:2]
        pad=max(4,int(.22*w))
        xa,ya=max(0,self.tx-pad),max(0,self.ty-pad)
        search=image[ya:min(360,self.ty+th+pad),xa:min(640,self.tx+tw+pad)]
        scores=cv2.matchTemplate(search,self.template,cv2.TM_CCOEFF_NORMED)
        _,corr,_,(sx,sy)=cv2.minMaxLoc(scores)
        dx,dy=xa+sx-self.tx,ya+sy-self.ty
        if corr<.80 or abs(dx)>=pad or abs(dy)>=pad:
            return {}, '枝条未稳定匹配'
        mask=_foliage(image)
        top=int(round(y+dy))
        left=int(round(x+dx))
        patch=mask[top+int(.10*h):top+int(.48*h),left+int(.22*w):left+int(.78*w)]
        if patch.shape!=self.core.shape:
            return {}, '原挂点出画'
        vacancy=1-float(np.mean(patch[self.core>0]>0))
        # Look for newly exposed background between the registered neck and the moving fruit.
        # The whole narrow corridor must be clear; a green connection vetoes a row.
        fruit_x=(fx+fr)/2
        start_y=max(0,top-4)
        end_y=min(360,int(fy)+3)
        gap=run=background_rows=0
        half_width=max(3,round(.10*w))
        # A bending stalk need not follow the straight line between the two points.
        # Veto a connected green path anywhere across the fruit/neck neighbourhood.
        u=max(0,int(min(x+dx,fx)-.4*w))
        v=max(0,top-round(.33*h))
        right=min(640,int(max(r+dx,fr)+.4*w)+1)
        bottom=min(360,int(fb)+1)
        connected=True
        if bottom>v+5:
            _,components=cv2.connectedComponents(mask[v:bottom,u:right],connectivity=8)
            px=self.neck+dx-u
            py=start_y-v
            grows=components[max(0,py-4):py+1,max(0,px-half_width):px+half_width+1]
            fruit_region=components[max(0,int(fy+.15*(fb-fy))-v):int(fy+.65*(fb-fy))-v,
                                    max(0,int(fx+.2*(fr-fx))-u):int(fr-.2*(fr-fx))-u]
            support_ids=np.unique(grows[grows>0])
            fruit_ids=np.unique(fruit_region[fruit_region>0])
            if len(support_ids) and len(fruit_ids):
                connected=bool(np.intersect1d(support_ids,fruit_ids).size)
        if end_y>start_y:
            for cy in range(start_y,end_y):
                frac=(cy-start_y)/max(1,end_y-start_y-1)
                cx=round((self.neck+dx)*(1-frac)+fruit_x*frac)
                strip=image[cy,max(0,cx-half_width):min(640,cx+half_width+1)]
                green=mask[cy,max(0,cx-half_width):min(640,cx+half_width+1)]
                # White pads, orange palm and deep shadows cannot prove a visible air gap.
                background=(strip.max(1)<222)&(strip.min(1)>38)&((strip.max(1).astype(int)-strip.min(1))<67)
                if self.profile.get('visible_surface',False):
                    palette=self.background_rows[int(np.clip(cy-dy,0,359))]
                    if len(palette):
                        distance=np.abs(strip.astype(np.int16)[:,None,:]-palette[None,:,:]).max(axis=2)
                        background|=(distance.min(axis=1)<19)&(strip.max(1)<205)
                if np.any(green):
                    run=background_rows=0
                else:
                    run+=1
                    background_rows+=int(np.mean(background)>=.72)
                    if background_rows>=.70*run:
                        gap=max(gap,run)
        overlap=max(0,min(fr,jr)-max(fx,jx))*max(0,min(fb,jb)-max(fy,jy))
        overlap/=max(1,(fr-fx)*(fb-fy))
        return dict(drop=(fy-y-dy)/h, gap=0. if connected else gap/h, vacancy=vacancy, overlap=overlap,
                    offset_x=(fruit_x-(jx+jr)/2)/w, offset_y=(fy-jy)/h,
                    fruit_y=(fy-dy)/h, jaw_y=(jy-dy)/h, branch_corr=corr,source=source), ''

    def observe(self,bgr,epoch,fruit_boxes,jaw_boxes):
        if self.pull_epoch is None:
            return Observation('UNKNOWN',float(epoch),{},'等待下拉后的新帧')
        f,reason=self._features(bgr,fruit_boxes,jaw_boxes)
        return self._update(epoch,f,reason)

    def _update(self,epoch,f,reason):
        epoch=float(epoch)
        if self.pull_epoch is None or epoch<=self.pull_epoch or not np.isfinite(epoch):
            return Observation('UNKNOWN',epoch,{},'等待下拉后的新帧')
        if epoch<=self.last_epoch:
            return Observation('UNKNOWN',epoch,{},'重复或乱序曝光')
        if epoch-self.last_epoch>.24:
            self.window.clear()
        self.last_epoch=epoch
        good=bool(f) and all(f[k]>=v for k,v in self.profile['minimum'].items())
        if not good:
            self.window.clear()
            return Observation('UNKNOWN',epoch,f,reason or '果枝间隙、离位或爪内果身证据不足')
        if self.window and self.window[-1][1].get('source')!=f.get('source'):
            self.window.clear()
        self.window.append((epoch,f))
        self.window=[v for v in self.window if epoch-v[0]<=.32]
        if len(self.window)<2 or epoch-self.window[0][0]<.09:
            return Observation('UNKNOWN',epoch,f,'等待连续曝光')
        rows=[v[1] for v in self.window]
        if (np.ptp([v['offset_x'] for v in rows])>.27 or np.ptp([v['offset_y'] for v in rows])>.23 or
                rows[-1]['fruit_y']-rows[0]['fruit_y']<.025 or rows[-1]['jaw_y']-rows[0]['jaw_y']<.025):
            return Observation('UNKNOWN',epoch,f,'尚未验证果爪同步下移')
        return Observation('DETACHED',epoch,f,'原挂点露空，果与爪持续同步下降')
