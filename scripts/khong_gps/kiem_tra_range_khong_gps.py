#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Validate real lidar telemetry on the ground; optional disarmed stick monitor.

Requests only the MAVLink DISTANCE_SENSOR telemetry rate, 20Hz. No PX4 parameter
writes, arming, flight mode changes, measurements, or control setpoints.
"""
import argparse
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

TOPIC = '/mavros/distance_sensor/lidar_down'


def check_stopped():
    found=[]
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            args=(proc/'cmdline').read_bytes().split(b'\0')
            if args and Path(os.fsdecode(args[0])).name in ('px4','gzserver'):
                found.append(proc.name + ':' + Path(os.fsdecode(args[0])).name)
        except OSError:
            pass
    if found:
        raise ValueError('Dung launch PX4/Gazebo cu bang Ctrl+C truoc: ' + ', '.join(found))


def verify_bundle(folder):
    data=json.loads((folder/'manifest.json').read_text(encoding='utf-8'))
    if data.get('schema')!='mavros-real-lidar-route-v1':
        raise ValueError('Manifest goi Range khong dung')
    for name, digest in data['files'].items():
        if Path(name).name != name or hashlib.sha256((folder/name).read_bytes()).hexdigest()!=digest:
            raise ValueError('SHA256 goi Range khong khop: ' + name)


def assess(rows):
    if len(rows)<20:
        raise ValueError('Thieu mau Range: %s' % len(rows))
    times=[x['stamp'] for x in rows]
    if any(b<=a for a,b in zip(times,times[1:])):
        raise ValueError('Timestamp Range lap lai/quay lui')
    span=times[-1]-times[0]
    gaps=[b-a for a,b in zip(times,times[1:])]
    if span<3 or (len(times)-1)/span<10 or max(gaps)>0.2:
        raise ValueError('Range qua cham/gian doan')
    ages=[x['ros_time']-x['stamp'] for x in rows]
    if min(ages)<-0.05 or max(ages)>0.15:
        raise ValueError('Dong ho/tuoi Range chua hop le: %.3f .. %.3fs' % (min(ages),max(ages)))
    for row in rows:
        if (row['frame']!='lidar_down' or
                not all(math.isfinite(row[k]) for k in ('range','minimum','maximum')) or
                not 0 < row['minimum'] <= row['range'] <= row['maximum']):
            raise ValueError('Gia tri/frame Range khong hop le')
    return dict(samples=len(rows),hz=(len(times)-1)/span,max_gap_ros_s=max(gaps),
                age_min_s=min(ages),age_max_s=max(ages),
                distance_min_m=min(x['range'] for x in rows),
                distance_max_m=max(x['range'] for x in rows))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group()
    group.add_argument('--truoc-khoi-dong',action='store_true')
    group.add_argument('--can-ao',action='store_true')
    args=parser.parse_args()
    ros=None
    try:
        if not sys.platform.startswith('linux'):
            raise ValueError('Chay trong Ubuntu')
        folder=Path(__file__).resolve().parent
        verify_bundle(folder)
        project=Path.home()/'uav_kiem_chung'
        sys.path.insert(0,str(project))
        import chuan_bi_khong_gps as prep
        if args.truoc_khoi_dong:
            check_stopped()
            prep.verify_files(project/'khong_gps_tu_khoi_dong')
            print('DA KIEM TRA: PX4 cu da dung; mo hinh khong GPS khong doi.')
            return 0
        import rospy as ros
        from sensor_msgs.msg import Range
        from mavros_msgs.srv import MessageInterval
        import rosgraph
        ros.init_node('kiem_tra_lidar_khong_gps',anonymous=True,disable_signals=True)
        ground=prep.Ground()
        native=prep.Native(Path.home()/'PX4-Autopilot')
        if args.can_ao:
            print('CHUA ARM. Giu hai can o giua, roi chi thu can TRAI theo chieu doc.',flush=True)
            print('Can TRAI len/xuong phai doi throttle; roll/pitch phai gan 0.',flush=True)
            deadline=time.monotonic()+30
            while time.monotonic()<deadline:
                ground.check()
                manual,_=native.topic('manual_control_setpoint')
                prep.require_fresh_native(manual,'manual control',0.8)
                if manual.get('valid') is not True:
                    raise ValueError('Chua co manual input QGC hop le')
                print('roll=%+.3f pitch=%+.3f yaw=%+.3f throttle=%+.3f' % tuple(
                    manual.get(k,float('nan')) for k in ('roll','pitch','yaw','throttle')),flush=True)
                time.sleep(0.2)
            print('Da theo doi can ao; UAV van disarmed. Chua tu dong ket luan hieu chuan.')
            return 0
        ground_check=prep.verify(native,ground,project/'khong_gps_tu_khoi_dong',
                                 prep.running_server(Path.home()/'PX4-Autopilot'))
        if 'distance_sensor' in ros.get_param('/mavros/plugin_blacklist',[]):
            raise ValueError('MAVROS van chan distance_sensor; dung launch moi trong goi nay')
        entry=ros.get_param('/mavros/distance_sensor/lidar_down',{})
        if entry.get('id')!=0 or entry.get('subscriber',False) is not False or entry.get('orientation')!='PITCH_270':
            raise ValueError('Cau hinh lidar_down khong dung id=0, publish-only, PITCH_270')
        ros.wait_for_service('/mavros/set_message_interval',timeout=8)
        ground.check()
        response=ros.ServiceProxy('/mavros/set_message_interval',MessageInterval)(message_id=132,message_rate=20.0)
        if not response.success:
            raise ValueError('PX4 chua chap nhan tan so DISTANCE_SENSOR 20 Hz')
        rows,lock=[],threading.Lock()
        def receive(msg):
            row=dict(stamp=msg.header.stamp.to_sec(),ros_time=ros.Time.now().to_sec(),
                     frame=msg.header.frame_id,range=float(msg.range),
                     minimum=float(msg.min_range),maximum=float(msg.max_range))
            with lock:
                rows.append(row)
        sub=ros.Subscriber(TOPIC,Range,receive,queue_size=100)
        start=ros.Time.now().to_sec()
        deadline=time.monotonic()+45
        print('Dang kiem tra 5 giay ROS tren mat dat...',flush=True)
        while ros.Time.now().to_sec()-start<5:
            ground.check()
            if time.monotonic()>deadline:
                raise ValueError('Dong ho mo phong dung/qua cham')
            time.sleep(0.03)
        sub.unregister()
        with lock:
            samples=list(rows)
        stats=assess(samples)
        pubs,_,_=rosgraph.Master(ros.get_name()).getSystemState()
        if dict(pubs).get(TOPIC)!=['/mavros']:
            raise ValueError('Range phai do duy nhat node MAVROS phat')
        distance,raw=native.topic('distance_sensor',0)
        prep.require_fresh_native(distance,'distance_sensor',0.2)
        if distance.get('orientation')!=25:
            raise ValueError('Native lidar khong huong xuong')
        if abs(distance.get('current_distance',float('inf'))-samples[-1]['range'])>0.06:
            raise ValueError('Range ROS va native lidar khong khop tren mat dat')
        ground.check()
        path=project/'khong_gps_tu_khoi_dong'/('kiem_tra_range_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
        prep.save_json(path,dict(status='GROUND_LIDAR_ROUTE_VERIFIED_ONLY',topic=TOPIC,
                                 statistics=stats,samples=samples,native=distance,raw=raw,
                                 ground_check=ground_check,full_flight_proven=False),exclusive=True)
        print('DAT RANGE TREN MAT DAT: %.1f Hz, tre lon nhat %.3fs, gap lon nhat %.3fs.' % (
            stats['hz'],stats['age_max_s'],stats['max_gap_ros_s']))
        print('KENH:',TOPIC,'| khoang cach:',round(samples[-1]['range'],3),'m')
        print('TEP KIEM TRA:',path)
        print('CHUA ARM. Can kiem tra can ao va bat ghi truoc khi bay lai.')
        return 0
    except (Exception,KeyboardInterrupt) as exc:
        print('CHUA DAT:',str(exc) or 'Ctrl+C',flush=True)
        return 2
    finally:
        if ros is not None:
            ros.signal_shutdown('Ground range check finished')


if __name__=='__main__':
    sys.exit(main())
