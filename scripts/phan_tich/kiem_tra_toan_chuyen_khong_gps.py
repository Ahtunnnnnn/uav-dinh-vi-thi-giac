#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Read-only assessment of a GPS-free boot/takeoff/Position hold/landing.

Requires the full-flight journal, native JSONL trace, and the exact matching ULog.
Reports sampled/logged evidence; does not command a flight or edit the evidence.
"""
import argparse
from bisect import bisect_right
from collections import Counter
import datetime
import hashlib
import json
import math
from pathlib import Path
import sys


GPS_FLAGS=('cs_gps','cs_gps_hgt','cs_gps_yaw')


def covered(rows,start,end,max_gap,label,missing):
    if any(b['timestamp']<a['timestamp'] for a,b in zip(rows,rows[1:])):
        missing.append(label+': timestamps moved backwards')
    rows=sorted(rows,key=lambda x:x['timestamp'])
    stamps=[r['timestamp']/1e6 for r in rows]
    left=bisect_right(stamps,start)-1
    right=next((i for i,t in enumerate(stamps) if t>=end),None)
    if left<0 or right is None:
        missing.append(label+': missing boundary coverage')
        return [],None
    witness=rows[left:right+1]
    gap=max([(b['timestamp']-a['timestamp'])/1e6 for a,b in zip(witness,witness[1:])] or [0])
    if gap>max_gap:
        missing.append(label+': excessive data gap %.3fs'%gap)
    return [r for r in witness if r['timestamp']/1e6<end],gap


def flight_segments(status,land):
    """Ignore an arm/disarm test on the ground; retain every actual flight."""
    transitions=[];previous=None
    for r in sorted(status,key=lambda x:x['timestamp']):
        armed=r.get('arming_state')==2
        if armed!=previous:
            transitions.append((r['timestamp']/1e6,armed))
            previous=armed
    starts=[];current=None
    for t,armed in transitions:
        if armed:current=t
        elif current is not None:
            in_air=[r for r in land if current<=r['timestamp']/1e6<=t and r.get('landed') is False]
            if in_air:
                takeoff=in_air[0]['timestamp']/1e6
                landed=next((r['timestamp']/1e6 for r in land
                             if takeoff<r['timestamp']/1e6<=t and r.get('landed') is True),None)
                starts.append(dict(arm_s=current,takeoff_s=takeoff,landed_s=landed,disarm_s=t))
            current=None
    return starts,transitions


def position_intervals(status,arm,disarm):
    events=[];prev=None
    for r in sorted(status,key=lambda x:x['timestamp']):
        t=r['timestamp']/1e6
        value=r.get('arming_state')==2 and r.get('nav_state')==2
        if value!=prev:
            events.append((t,value));prev=value
    intervals=[];start=None
    for t,on in events:
        if on and arm<=t<disarm:start=t
        elif not on and start is not None:
            intervals.append((start,min(t,disarm)));start=None
    if start is not None:intervals.append((start,disarm))
    return intervals


def assess(parsed,journal,trace):
    result=dict(schema='gps-free-full-flight-assessment-v1',verdict='UNVERIFIED',
                scope='Gazebo SITL; manual Altitude takeoff/landing and Position hold with Python EV velocity',
                failures=[],missing_evidence=[],hold_intervals=[],full_flight_without_gps_proven=False)
    fail,missing=result['failures'],result['missing_evidence']
    if (journal.get('status')!='RECORDED_REQUIRES_ULOG_ASSESSMENT' or
            journal.get('bag_closed') is not True or journal.get('ros_observed_full_flight') is not True or
            journal.get('error')):
        missing.append('Recorder did not observe and close a complete flight')
    ground=journal.get('ground_check',{})
    if ground.get('status')!='GROUND_SETUP_VERIFIED_ONLY':missing.append('Ground setup not verified')
    if ground.get('gps_topics',{}).get('sensor_gps')!='never published':
        fail.append('Raw GPS was present before arming')
    if journal.get('gps_check_after',{}).get('sensor_gps')!='never published' or journal.get('gps_ctrl_after')!=0:
        fail.append('GPS absence/mask not confirmed after disarming')
    if ground.get('params',{}).get('EKF2_OF_CTRL')!=0:fail.append('Native optical flow was not disabled')
    model=ground.get('model_manifest',{})
    if model.get('model')!='uav_iris_no_gps_v1' or model.get('removed',{}).get('include_uri')!='model://gps':
        missing.append('No verified no-GPS model manifest')
    if journal.get('range_source')!='/mavros/distance_sensor/lidar_down':
        missing.append('Unexpected range source')
    for key,value in [('EKF2_GPS_CTRL',0),('EKF2_EV_CTRL',4),('EKF2_HGT_REF',0),('SDLOG_MODE',2)]:
        values=parsed.get('params',{}).get(key,[])
        if not values:missing.append('ULog parameter missing: '+key)
        elif any(v!=value for v in values):fail.append('ULog parameter changed/mismatched: '+key)
    for name in ('sensor_gps','vehicle_gps_position'):
        if any(count>0 for key,count in parsed.get('counts',{}).items() if key.startswith(name+':')):
            fail.append('ULog contains a GPS measurement: '+name)
    if parsed.get('warnings'):missing.extend('ULog: '+w for w in parsed['warnings'])
    status=parsed['rows'].get(('vehicle_status',0),[])
    land=parsed['rows'].get(('vehicle_land_detected',0),[])
    flights,arm_events=flight_segments(status,land)
    result.update(arm_events=arm_events,flights=flights)
    if len(flights)!=1:
        missing.append('Expected exactly one completed airborne flight; found %d'%len(flights))
        return result
    flight=flights[0]
    if flight['landed_s'] is None:
        fail.append('No landing before disarming')
        return result
    start,end=flight['arm_s'],flight['disarm_s']
    _,status_gap=covered(status,start,end,1.5,'vehicle status full flight',missing)
    _,land_gap=covered(land,start,end,1.5,'land detector full flight',missing)
    result.update(vehicle_status_max_gap_s=status_gap,land_detector_max_gap_s=land_gap)
    result['flight_duration_ros_s']=end-start
    result['airborne_duration_ros_s']=flight['landed_s']-flight['takeoff_s']
    if not trace or trace[0].get('armed') is not False or trace[0].get('landed_state')!=1:
        missing.append('Trace does not start landed and disarmed')
    if trace and not(trace[0]['ros_time']<start and trace[-1]['ros_time']>end):
        missing.append('Trace does not span arming through disarming')
    selector=parsed['rows'].get(('estimator_selector_status',0),[])
    sel,gap=covered(selector,start,end,2.5,'selector full flight',missing)
    primaries={r.get('primary_instance') for r in sel}
    if len(primaries)!=1:
        missing.append('Changing/missing primary estimator; multi-instance assessment required')
        return result
    primary=primaries.pop()
    result.update(primary_instance=primary,selector_full_flight_max_gap_s=gap)
    if any(r.get('healthy[%d]'%primary) is not True for r in sel):fail.append('Primary EKF was unhealthy in flight')
    flags_all=parsed['rows'].get(('estimator_status_flags',primary),[])
    if not flags_all:missing.append('No estimator status flags')
    # From first logged flags near boot through the complete snapshot, not only hover.
    if flags_all and flags_all[0]['timestamp']/1e6>2:missing.append('Flags do not start near boot')
    for r in flags_all:
        for k in GPS_FLAGS+('cs_opt_flow',):
            if r.get(k) is not False:
                fail.append('%.6fs: %s active/missing'%(r['timestamp']/1e6,k))
    flags,gap=covered(flags_all,start,end,1.5,'flags full flight',missing)
    result['flags_full_flight_max_gap_s']=gap
    # Exact native signatures tie this ULog to this recording instead of matching filenames.
    signatures={(r['timestamp'],r.get('cs_gps'),r.get('cs_ev_vel')) for r in flags_all}
    natives=[r['native'] for r in trace if r.get('native') and 'flags' in r['native']]
    matching=[n for n in natives if (n['flags'].get('timestamp'),n['flags'].get('cs_gps'),
                                    n['flags'].get('cs_ev_vel')) in signatures]
    result.update(native_snapshots=len(natives),exact_matching_native_snapshots=len(matching))
    if len(matching)<3:missing.append('ULog does not match enough exact native timestamps/flags')
    if any(n.get('gps_ctrl')!=0 for n in natives):fail.append('Native snapshot GPS_CTRL not zero')
    intervals=position_intervals(status,start,end)
    if not intervals:missing.append('No Position hold interval in flight')
    for a,b in intervals:
        local_missing=[];errors=[]
        f,fgap=covered(flags_all,a,b,1.5,'hold flags',local_missing)
        aids,agap=covered(parsed['rows'].get(('estimator_aid_src_ev_vel',primary),[]),
                          a,b,.8,'hold EV aid',local_missing)
        for row in f:
            for k,v in dict(cs_ev_vel=True,cs_in_air=True,cs_fake_pos=False,
                            cs_fake_hgt=False,cs_inertial_dead_reckoning=False).items():
                if row.get(k) is not v:errors.append('%.6fs: %s=%s'%(row['timestamp']/1e6,k,row.get(k)))
        for row in aids:
            if row.get('fusion_enabled') is not True or row.get('estimator_instance')!=primary:
                errors.append('EV aid source disabled/wrong estimator')
            last=row.get('time_last_fuse',0)
            if last<=0 or not -200000<=row['timestamp']-last<=500000:
                errors.append('EV fusion age exceeds existing 0.5s criterion')
        inside=[r for r in aids if a<=r['timestamp']/1e6<b]
        fused=sum(r.get('fused') is True for r in inside)
        if not aids or not fused:local_missing.append('No actual EV fuse recorded during hold')
        if b-a<30:errors.append('Position hold shorter than 30 simulated seconds')
        item=dict(start_s=a,end_exclusive_s=b,duration_ros_s=b-a,flags=len(f),
                  aid_rows=len(inside),aid_rows_with_boundary_context=len(aids),fused_rows=fused,
                  rejected_rows=sum(r.get('innovation_rejected') is True for r in inside),
                  last_fusion_age_max_s=max([(r['timestamp']-r.get('time_last_fuse',0))/1e6 for r in aids] or [0]),
                  flags_max_gap_s=fgap,aid_max_gap_s=agap,failures=sorted(set(errors)),
                  missing_evidence=local_missing)
        item['verdict']='PASS_LOGGED_HOLD' if not errors and not local_missing else 'HOLD_NOT_VERIFIED'
        result['hold_intervals'].append(item)
        fail.extend(errors);missing.extend(local_missing)
    result.update(failures=sorted(set(fail)),missing_evidence=sorted(set(missing)))
    if fail:result['verdict']='FAIL_LOGGED_FULL_FLIGHT'
    elif not missing:
        result['verdict']='PASS_LOGGED_GPS_FREE_FULL_FLIGHT'
        result['full_flight_without_gps_proven']=True
    result['limits']=[
        'Simulation evidence only; not a real aircraft flight.',
        'Takeoff/landing used manual Altitude. Python camera+IMU+lidar EV velocity aided Position hold.',
        'EV is allowed to start after takeoff and stop near the ground; continuous logged EV is assessed over the full Position hold.',
        'Outlier rejections are reported; they are not equivalent to EV fusion being switched off.',
        'Raw GPS absence is supported jointly by the no-GPS SDF, fresh-boot/native checks, parameters and ULog; missing ULog data alone is not proof.',
    ]
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('journal',type=Path)
    parser.add_argument('ulog',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    for candidate in (Path(__file__).resolve().parent.parent/'Kiem_chung_Khong_GPS',
                      Path.home()/'uav_kiem_chung'):
        sys.path.insert(0,str(candidate))
    if (Path(__file__).resolve().parent/'kiem_tra_ulog_ev.py').is_file():
        sys.path.insert(0,str(Path(__file__).resolve().parent))
    import kiem_tra_ulog_ev as reader
    reader.TOPICS=reader.TOPICS|{'vehicle_status','vehicle_land_detected','sensor_gps','vehicle_gps_position'}
    journal=json.loads(args.journal.read_text(encoding='utf-8'))
    trace=[json.loads(line) for line in args.journal.with_suffix('.jsonl').read_text(encoding='utf-8').splitlines()]
    before=args.ulog.stat()
    parsed=reader.read_ulog(args.ulog,0,float('inf'))
    result=assess(parsed,journal,trace)
    after=args.ulog.stat()
    if (before.st_size,before.st_mtime_ns)!=(after.st_size,after.st_mtime_ns):
        result['missing_evidence'].append('ULog changed while reading; use a fixed snapshot')
        result['verdict']='UNVERIFIED'
        result['full_flight_without_gps_proven']=False
    result.update(journal=str(args.journal.resolve()),ulog=str(args.ulog.resolve()),
                  evaluated_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                  ulog_bytes_read=args.ulog.stat().st_size,
                  ulog_sha256=hashlib.sha256(args.ulog.read_bytes()).hexdigest(),
                  parameters=parsed['params'],topic_counts=parsed['counts'])
    path=args.output or args.journal.with_name(args.journal.stem+'_xac_minh_toan_chuyen.json')
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print('KET QUA:',result['verdict'])
    print('CAC MOC:',result.get('flights'))
    print('GIU POSITION:',json.dumps(result['hold_intervals'],ensure_ascii=True))
    print('LOI:',result['failures'],'| THIEU BANG CHUNG:',result['missing_evidence'])
    print('TEP PHAN TICH:',path)
    return 0 if result['full_flight_without_gps_proven'] else 2


if __name__=='__main__':sys.exit(main())
