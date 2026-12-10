"""Controlled LK / LK+RANSAC / LK+RANSAC+attitude replay on each native camera.

Run with the same --trial and --out arguments as analyze_fullflight.py.
Histories are shared among the three configurations within each camera.
Ground truth is used only after estimation and history updates are complete.
"""
from pathlib import Path
from collections import Counter
import json,csv,math,hashlib
import fullflight_core as b

np,cv=b.np,b.cv
IDENTITY=np.array([0.,0.,0.,1.])

class Diagnostic:
    def __init__(self,side):
        w,h,K,D=b.cal[side]
        self.K=K.copy();self.K[0,:]*=500/w;self.K[1,:]*=500/h;self.D=D
        self.previous=None;self.rows={};self.rejected=Counter();self.reference_rejected=Counter();self.resets=0

    def reset(self,gray,t,q,d):
        self.previous=(gray,cv.goodFeaturesToTrack(gray,mask=None,**b.FEATURE),t,q,d)
        self.resets+=1

    def process(self,frame):
        t,received,img=frame;gray=cv.resize(img,(500,500));sensors_ok=False
        try:
            if not b.airborne(t):raise ValueError('not_in_armed_flight_phase')
            q,_=b.sample(b.imu,t,.08,True);d,_=b.sample(b.ranges,t,.15)
            if not .8<=d<=4:raise ValueError('range_outside_0.8_4m')
            if b.rotation(q)[2,2]<math.cos(math.radians(20)):raise ValueError('tilt_over_20deg')
            sensors_ok=True
            if self.previous is None:raise ValueError('initialize')
            old,points,ot,oq,od=self.previous;dt=t-ot
            if not .005<=dt<=.3:raise ValueError('image_dt_outside_0.005_0.3s')
            if points is None or len(points)<8:raise ValueError('few_features')
            tracked,st,_=cv.calcOpticalFlowPyrLK(old,gray,points,None,**b.LK)
            if tracked is None or st is None:raise ValueError('LK_failure')
            a=points.reshape(-1,2)[st.ravel()==1];c=tracked.reshape(-1,2)[st.ravel()==1]
            finite=np.isfinite(a).all(1)&np.isfinite(c).all(1);a,c=a[finite],c[finite]
            if len(a)<8:raise ValueError('few_tracked')
            cv.setRNGSeed(0);_,mask=cv.findHomography(a,c,cv.RANSAC,3.0)
            if mask is None:raise ValueError('RANSAC_failure')
            keep=mask.ravel().astype(bool);ni=int(keep.sum())
            if ni<8 or keep.mean()<.5:raise ValueError('few_inliers')
            an=cv.undistortPoints(a.reshape(-1,1,2),self.K,self.D).reshape(-1,2)
            cn=cv.undistortPoints(c.reshape(-1,1,2),self.K,self.D).reshape(-1,2)
            va=b.estimate_velocity(an,cn,IDENTITY,IDENTITY,od,d,dt)[0]
            vb=b.estimate_velocity(an[keep],cn[keep],IDENTITY,IDENTITY,od,d,dt)[0]
            vc=b.estimate_velocity(an[keep],cn[keep],oq,q,od,d,dt)[0]
            assert all(np.isfinite(v).all() for v in (va,vb,vc))
            tm=(ot+t)/2
            if not b.airborne(tm):raise ValueError('midpoint_not_in_flight_phase')
            # Continue every successfully tracked point identically in A/B/C.
            # RANSAC selects only the points used in B/C's velocity calculation.
            self.previous=(gray,c.reshape(-1,1,2),t,q,d)
            if len(c)<15:self.reset(gray,t,q,d)
        except (ValueError,cv.error) as exc:
            self.rejected[str(exc)]+=1
            if sensors_ok:self.reset(gray,t,q,d)
            else:self.previous=None
            return
        try:gt=b.reference(tm)
        except ValueError as exc:
            self.reference_rejected[str(exc)]+=1;return
        key=(int(round(ot*1e9)),int(round(t*1e9)))
        self.rows[key]=dict(t=tm,old_t=ot,new_t=t,A=va.tolist(),B=vb.tolist(),C=vc.tolist(),
                           gt=gt.tolist(),tracked=len(a),inliers=ni,dt=dt)

lanes={side:Diagnostic(side) for side in (64,500)}
for ix,key in enumerate(b.common):
    for side in (64,500):lanes[side].process(b.images[side][key])
    if ix%250==0:print('Diagnostic frame',ix,'/',len(b.common),flush=True)

def metrics(rows,name):
    if not rows:return dict(samples=0)
    v=np.array([r[name] for r in rows])[:,:2];g=np.array([r['gt'] for r in rows])[:,:2];e=v-g
    return dict(samples=len(rows),rmse=np.sqrt(np.mean(e*e,axis=0)).tolist(),
                horizontal_vector_rmse=float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),
                bias=e.mean(0).tolist(),reference_rms=np.sqrt(np.mean(g*g,axis=0)).tolist(),
                first_s=rows[0]['t'],last_s=rows[-1]['t'])

intersection=sorted(set(lanes[64].rows)&set(lanes[500].rows))
out={'source_bag':b.BAG.name,'source_sha256':hashlib.sha256(b.BAG.read_bytes()).hexdigest(),
     'camera_groups':{},'six_group_common_pairs':len(intersection),'six_group_comparison':{},
     'protocol':{'image_processing_size':[500,500],'point_history':'Same all-tracked history in A/B/C within each camera; histories may differ between cameras.',
                 'A':'LK, calibrated ground-plane scale, no attitude compensation',
                 'B':'LK plus RANSAC; otherwise same as A',
                 'C':'LK plus RANSAC and archived quaternion ground-plane compensation',
                 'thresholds':'Range 0.8–4 m, tilt <=20 deg, dt 0.005–0.3 s, >=8 inliers and ratio >=0.5. Same mask within A/B/C. No velocity-magnitude or ground-truth-error rejection.',
                 'ground_truth':'Queried only after velocity and track state are final; same midpoint and <=0.05s bracketing.',
                 'scope':'Offline horizontal geometry ablation; does not replay the V2 vertical-fit replacement or live ROS scheduling and does not control PX4.',
                 'comparison_warning':'Do not compare this table numerically to the independent-history V2 camera-resolution replay as if it used identical tracks.'}}
for side in (64,500):
    lane=lanes[side];keys=sorted(lane.rows);rows=[lane.rows[k] for k in keys]
    out['camera_groups'][str(side)]={'accepted_pairs':len(rows),'rejections':dict(lane.rejected),
        'reference_rejections':dict(lane.reference_rejected),'resets':lane.resets,
        'configurations':{name:metrics(rows,name) for name in 'ABC'}}
    out['six_group_comparison'][str(side)]={name:metrics([lane.rows[k] for k in intersection],name) for name in 'ABC'}
with (b.OUT/'three_configuration_fullflight.csv').open('w',encoding='utf8',newline='') as f:
    wr=csv.writer(f);wr.writerow(['native_side','old_image_s','new_image_s','time_s','A_vx','A_vy','B_vx','B_vy','C_vx','C_vy','gt_vx','gt_vy','tracked','inliers','dt_s','in_six_group_intersection'])
    common_set=set(intersection)
    for side in (64,500):
        for key,r in sorted(lanes[side].rows.items()):
            wr.writerow([side,r['old_t'],r['new_t'],r['t'],*r['A'][:2],*r['B'][:2],*r['C'][:2],*r['gt'][:2],r['tracked'],r['inliers'],r['dt'],int(key in common_set)])
(b.OUT/'three_configuration_fullflight_metrics.json').write_text(json.dumps(out,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
print(json.dumps(out,ensure_ascii=False,indent=2))
