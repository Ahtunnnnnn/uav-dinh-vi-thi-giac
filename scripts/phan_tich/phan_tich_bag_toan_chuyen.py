#!/usr/bin/env python3
"""Read-only ROS1 bag corroboration and Gazebo drift evaluation (stdlib only)."""
import argparse
from bisect import bisect_left
from collections import Counter
import csv
import json
import math
from pathlib import Path
import struct
import sys


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag',type=Path)
    parser.add_argument('assessment',type=Path)
    args=parser.parse_args()
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'.uav-qa'))
    from inspect_sensor_timing import messages,header,string
    assessment=json.loads(args.assessment.read_text(encoding='utf-8'))
    hold=assessment['hold_intervals'][0]
    a,b=hold['start_s'],hold['end_exclusive_s']
    counts,status_all,status_hold=Counter(),Counter(),Counter()
    ranges,odoms,gt,events=[],[],[],[]
    previous=None;camera_info=None
    for topic,typ,t,raw in messages(args.bag):
        counts[topic]+=1
        if typ=='sensor_msgs/Range':
            stamp,frame,offset=header(raw)
            radiation,fov,minimum,maximum,distance=struct.unpack_from('<Bffff',raw,offset)
            ranges.append((t,stamp,distance))
        elif topic=='/uav_kiem_chung/status':
            value,_=string(raw);value=json.loads(value)
            status_all[value['status']]+=1
            if a<=t<b:status_hold[value['status']]+=1
        elif topic=='/mavros/odometry/out':
            stamp,frame,offset=header(raw)
            child,offset=string(raw,offset)
            odoms.append((t,stamp,frame,child))
        elif topic=='/mavros/state':
            _,_,offset=header(raw)
            connected,armed,guided,manual=struct.unpack_from('<????',raw,offset)
            mode,_=string(raw,offset+4)
            if (armed,mode)!=previous:
                events.append(dict(ros_s=t,armed=armed,mode=mode));previous=(armed,mode)
        elif typ=='sensor_msgs/CameraInfo' and camera_info is None:
            stamp,frame,offset=header(raw)
            h,w=struct.unpack_from('<II',raw,offset);offset+=8
            model,offset=string(raw,offset)
            n,=struct.unpack_from('<I',raw,offset);offset+=4+8*n
            K=struct.unpack_from('<9d',raw,offset)
            camera_info=dict(width=w,height=h,fx=K[0],fy=K[4],frame=frame)
        elif topic=='/gazebo/link_states':
            n,=struct.unpack_from('<I',raw)
            offset,names=4,[]
            for i in range(n):
                name,offset=string(raw,offset);names.append(name)
            poses,=struct.unpack_from('<I',raw,offset);offset+=4
            ids=[i for i,name in enumerate(names) if name.startswith('iris_opt_flow::') and name.endswith('::base_link')]
            if len(ids)!=1:raise ValueError('Ambiguous Gazebo body; cannot evaluate GT')
            x,y,z,qx,qy,qz,qw=struct.unpack_from('<7d',raw,offset+56*ids[0])
            roll=math.degrees(math.atan2(2*(qw*qx+qy*qz),1-2*(qx*qx+qy*qy)))
            pitch=math.degrees(math.asin(max(-1,min(1,2*(qw*qy-qz*qx)))))
            gt.append((t,x,y,z,roll,pitch))
    if not gt:raise ValueError('No GT samples')
    times=[r[0] for r in gt]
    hgt=[r for r in gt if a<=r[0]<b]
    if not hgt:raise ValueError('No GT during hold')
    origin=hgt[0]
    xy=[math.hypot(r[1]-origin[1],r[2]-origin[2]) for r in hgt]
    dz=[r[3]-origin[3] for r in hgt]
    flight=assessment['flights'][0]
    takeoff=gt[bisect_left(times,flight['takeoff_s'])]
    landed=gt[bisect_left(times,flight['landed_s'])]
    end=gt[bisect_left(times,flight['disarm_s'])]
    prehold=[r for r in gt if flight['takeoff_s']<=r[0]<a]

    def sensor_stats(data):
        if len(data)<2:return dict(samples=len(data))
        stamps=[r[1] for r in data]
        ages=[r[0]-r[1] for r in data]
        return dict(samples=len(data),mean_hz=(len(data)-1)/(stamps[-1]-stamps[0]),
                    max_stamp_gap_s=max(y-x for x,y in zip(stamps,stamps[1:])),
                    age_min_s=min(ages),age_max_s=max(ages))

    metrics=dict(scope='Gazebo displacement from first sample of the entire native Position interval; not ATE/RPE',
                 position_interval=[a,b],gt_first_sample_s=origin[0],gt_samples=len(hgt),
                 reference_xyz_m=list(origin[1:4]),last_xyz_m=list(hgt[-1][1:4]),
                 xy_displacement_max_m=max(xy),xy_displacement_rms_m=math.sqrt(sum(v*v for v in xy)/len(xy)),
                 z_displacement_min_m=min(dz),z_displacement_max_m=max(dz),
                 z_displacement_abs_max_m=max(abs(x) for x in dz),
                 hold_altitude_world_mean_m=sum(r[3] for r in hgt)/len(hgt),
                 hold_roll_abs_max_deg=max(abs(r[4]) for r in hgt),
                 hold_pitch_abs_max_deg=max(abs(r[5]) for r in hgt))
    out=dict(native_assessment=assessment['verdict'],topic_counts=dict(counts),camera_info=camera_info,
             ros_state_events=events,status_counts_all=dict(status_all),status_counts_position=dict(status_hold),
             range_all=sensor_stats(ranges),range_position=sensor_stats([r for r in ranges if a<=r[0]<b]),
             odometry_all=sensor_stats(odoms),odometry_position=sensor_stats([r for r in odoms if a<=r[0]<b]),
             hold_drift=metrics,
             full_flight=dict(gt_world_z_max_m=max(r[3] for r in gt),takeoff_xyz_m=list(takeoff[1:4]),
                              landed_xyz_m=list(landed[1:4]),disarmed_xyz_m=list(end[1:4]),
                              before_position_xy_displacement_max_from_takeoff_m=max(
                                  [math.hypot(r[1]-takeoff[1],r[2]-takeoff[2]) for r in prehold] or [0]),
                              landing_xy_displacement_from_takeoff_m=math.hypot(end[1]-takeoff[1],end[2]-takeoff[2])))
    report=args.bag.with_name(args.bag.stem+'_doi_chieu_rosbag.json')
    report.write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf-8')
    trajectory=args.bag.with_name(args.bag.stem+'_quy_dao_gazebo_20Hz.csv')
    with trajectory.open('w',encoding='utf-8',newline='') as stream:
        writer=csv.writer(stream);writer.writerow(['ros_time_s','x_m','y_m','z_m','roll_deg','pitch_deg'])
        last=-1
        for row in gt:
            if row[0]-last>=.05:writer.writerow(row);last=row[0]
    print('HOLD GT:',json.dumps(metrics))
    print('FULL FLIGHT:',json.dumps(out['full_flight']))
    print('STATUS DURING POSITION:',dict(status_hold))
    print('REPORT:',report)


if __name__=='__main__':main()
