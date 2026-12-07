"""Estimate short metric camera trajectories from static RGB-D background only."""
import math
import time

import cv2
import numpy as np


class RightBackground:
    """anchor_from_camera maps native optical (right, down, forward) mm to the first frame."""

    def __init__(self, cal, budget_s=.080):
        self.cal = cal
        self.budget_s = budget_s
        self.orb = cv2.ORB_create(nfeatures=280, nlevels=4, fastThreshold=13)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.segment = 0
        self.reset()

    def reset(self):
        self.previous = None
        self.pose = np.eye(4)
        self.anchor_s = None
        self.steps = 0

    @staticmethod
    def _spread(pixels):
        span = np.percentile(pixels,90,axis=0)-np.percentile(pixels,10,axis=0)
        area = cv2.contourArea(cv2.convexHull(pixels.astype(np.float32)))
        return span[0]>=130 and span[1]>=65 and area>=15000

    def _features(self, bgr, depth, boxes):
        h, w = depth.shape
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        # White fingers and their orange mount can move independently of the scenery.
        fore = cv2.inRange(hsv, (0, 0, 145), (179, 65, 255))
        fore |= cv2.inRange(hsv, (0, 85, 75), (23, 255, 255))
        for x, y, r, b in boxes:
            cv2.rectangle(fore, (int(x),int(y)), (int(r),int(b)), 255, -1)
        fore = cv2.dilate(fore, np.ones((17,17),np.uint8))
        valid = (fore == 0) & (depth >= 350) & (depth <= 3500)
        valid[int(.85*h):] = False
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        points, desc = self.orb.detectAndCompute(gray, valid.astype(np.uint8)*255)
        if desc is None or len(points) < 14:
            return None
        uv = np.float64([p.pt for p in points])
        x, y = np.rint(uv).astype(int).T
        taps = np.array([-2, 0, 2])
        samples = depth[(y[:,None,None]+taps[None,:,None]).clip(0,h-1),
                        (x[:,None,None]+taps[None,None,:]).clip(0,w-1)].reshape(-1,9)
        sorted_z = np.sort(samples,axis=1)
        z = sorted_z[:,4].astype(float)
        keep = ((z >= 350) & (z <= 3500) & (sorted_z[:,1] >= 350) &
                ((sorted_z[:,7]-sorted_z[:,1]) <= np.maximum(15., .025*z)))
        if np.count_nonzero(keep) < 14:
            return None
        uv, z, desc = uv[keep], z[keep], desc[keep]
        if not self._spread(uv):
            return None
        ray = cv2.undistortPoints(uv.reshape(-1,1,2),self.cal.K,self.cal.distortion).reshape(-1,2)
        return uv, np.column_stack((ray,np.ones(len(ray))))*z[:,None], desc

    @staticmethod
    def _rigid(src,dst):
        # SVD for a batch of 3D correspondence sets. Always fit a proper rotation.
        a, b = src.mean(axis=-2,keepdims=True), dst.mean(axis=-2,keepdims=True)
        u, _, vt = np.linalg.svd((src-a).swapaxes(-2,-1) @ (dst-b))
        v = vt.swapaxes(-2,-1).copy()
        v[..., :, -1] *= np.linalg.det(v @ u.swapaxes(-2,-1))[...,None]
        rot = v @ u.swapaxes(-2,-1)
        return rot, b[...,0,:] - (rot @ a.swapaxes(-2,-1))[...,0]

    def _relative(self, current, old, dt):
        uv, xyz, descriptors = current
        old_uv, old_xyz, old_desc = old
        forward = self.matcher.knnMatch(descriptors,old_desc,k=2)
        reverse = {m.queryIdx:m.trainIdx for m in self.matcher.match(old_desc,descriptors)}
        pairs = [(m.queryIdx,m.trainIdx) for m,n in forward
                 if m.distance < .76*n.distance and reverse.get(m.trainIdx)==m.queryIdx]
        if len(pairs) < 14:
            return None
        i,j = np.asarray(pairs).T
        a,b = xyz[i],old_xyz[j]  # new -> old
        # Small deterministic RANSAC budget. Exclude repeated/collinear samples.
        sample = np.random.default_rng(5703).integers(len(a),size=(96,3))
        aa,bb = a[sample],b[sample]
        spread = np.linalg.norm(np.cross(aa[:,1]-aa[:,0],aa[:,2]-aa[:,0]),axis=1)
        if not np.any(spread>400):
            return None
        rotations, shifts = self._rigid(aa[spread>400],bb[spread>400])
        norm = np.linalg.norm(a @ rotations.swapaxes(-1,-2)+shifts[:,None,:]-b,axis=2)
        threshold = np.minimum(28.,np.maximum(7.,.013*np.minimum(a[:,2],b[:,2])))
        best = (norm < threshold).sum(axis=1).argmax()
        keep = norm[best] < threshold
        if keep.sum() < max(14,.60*len(pairs)):
            return None
        rot,shift = self._rigid(a[keep],b[keep])
        errors = np.linalg.norm(a @ rot.T+shift-b,axis=1)
        keep = errors < threshold
        if keep.sum() < max(14,.60*len(pairs)):
            return None
        # A coherent moving patch in one corner cannot supply a camera pose.
        if not self._spread(uv[i][keep]) or not self._spread(old_uv[j][keep]):
            return None
        angle = math.degrees(math.acos(float(np.clip((np.trace(rot)-1)/2,-1,1))))
        if np.linalg.norm(shift) > 650.*dt+20. or angle > 40.*dt+3.:
            return None
        step = np.eye(4)
        step[:3,:3], step[:3,3] = rot,shift
        return step,int(keep.sum()),len(pairs),float(np.median(errors[keep]))

    def update(self, at, bgr, depth, boxes):
        start = time.monotonic()
        def invalid(reason):
            self.reset()
            return {'valid':False,'frame_s':at,'reason':reason}
        if self.previous is not None and at <= self.previous[0]:
            return {'valid':False,'frame_s':at,'reason':'duplicate_frame'}
        try:
            points = self._features(bgr, depth, boxes)
            if points is None:
                return invalid('insufficient_background')
            if time.monotonic()-start > self.budget_s:
                return invalid('background_budget')
            if self.previous is None or at-self.previous[0]>.85 or at-self.anchor_s>5.0:
                self.reset()
                self.segment += 1
                self.anchor_s = at
                inliers=matches=0; error=None
            else:
                prev_at,old = self.previous
                estimate = self._relative(points,old,at-prev_at)
                if estimate is None:
                    return invalid('background_motion_unresolved')
                step,inliers,matches,error = estimate
                if time.monotonic()-start > self.budget_s:
                    return invalid('background_budget')
                self.pose = self.pose @ step
                self.steps += 1
            self.previous=(at,points)
            return {'valid':True,'frame_s':at,'segment':self.segment,'anchor_s':self.anchor_s,
                    'anchor_from_camera':self.pose.tolist(),'steps':self.steps,'features':len(points[0]),
                    'inliers':inliers,'matches':matches,'median_error_mm':error,
                    'processing_ms':round(1000*(time.monotonic()-start),2)}
        except (cv2.error,np.linalg.LinAlgError):
            return invalid('background_estimation_failed')
