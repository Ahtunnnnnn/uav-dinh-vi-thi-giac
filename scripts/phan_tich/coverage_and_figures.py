from pathlib import Path
from collections import Counter
import sys,json,csv,struct,hashlib,math
import numpy as np
R=Path(__file__).resolve().parent
import argparse
parser=argparse.ArgumentParser(description='Verify flight coverage and draw full-reference figures')
parser.add_argument('--trial',type=Path,default=R/'data/Thu_camera_64_500/Du_lieu_20261210_120606_298084')
parser.add_argument('--out',type=Path,default=R/'analysis')
parser.add_argument('--inventory',type=Path,default=R/'bag_inventory.json')
args=parser.parse_args()
sys.path.insert(0,str(R.parent/'teacher_review_20261209/data/Cong_cu_phan_tich'))
sys.path.insert(0,str(args.trial/'Cau_hinh_va_ma'))
from inspect_sensor_timing import messages,header
from camera_velocity_check_v2 import rotation

TRIAL=args.trial
BAG=TRIAL/'camera_64_500.bag';OUT=args.out
primary=json.loads((OUT/'camera_resolution_metrics.json').read_text('utf8'))
diag=json.loads((OUT/'three_configuration_fullflight_metrics.json').read_text('utf8'))
inv=json.loads(args.inventory.read_text('utf8'))[0]
arm=next(x['t'] for x in inv['state_changes'] if x['armed'])
disarm=next(x['t'] for x in inv['state_changes'] if not x['armed'] and x['t']>arm)
plans=[];reached=[];gt=[]
for topic,typ,receipt,raw in messages(BAG):
    if typ=='mavros_msgs/WaypointList':
        current,n=struct.unpack_from('<HI',raw)
        assert len(raw)==6+n*45
        wp=[]
        for i in range(n):
            frame,cmd,ic,ac,p1,p2,p3,p4,lat,lon,alt=struct.unpack_from('<BH??ffffddd',raw,6+45*i)
            wp.append(dict(seq=i,frame=frame,command=cmd,param1=p1,param2=p2,param3=p3,param4=p4,latitude=lat,longitude=lon,altitude_m=alt))
        plans.append(dict(receipt_s=receipt,current_seq=current,waypoints=wp))
    elif typ=='mavros_msgs/WaypointReached':
        stamp,frame,o=header(raw);seq,=struct.unpack_from('<H',raw,o)
        if arm<=stamp<=disarm:reached.append(dict(stamp_s=stamp,receipt_s=receipt,seq=seq))
    elif typ=='gazebo_msgs/LinkStates':
        from inspect_sensor_timing import string
        n,=struct.unpack_from('<I',raw);o=4;names=[]
        for _ in range(n):name,o=string(raw,o);names.append(name)
        ix=names.index('iris_opt_flow::iris::base_link')
        count,=struct.unpack_from('<I',raw,o);o+=4;pose=struct.unpack_from('<7d',raw,o+56*ix);o+=56*count
        nt,=struct.unpack_from('<I',raw,o);o+=4;assert count==nt
        velocity=np.array(struct.unpack_from('<3d',raw,o+48*ix))
        if primary['recorded_flight_phase_interval'][0]<=receipt<=primary['recorded_flight_phase_interval'][1]:
            gt.append((receipt,*pose[:3],*(rotation(pose[3:]).T@velocity)))
assert plans and all(x['waypoints']==plans[0]['waypoints'] for x in plans)
wp=plans[0]['waypoints'];assert [x['command'] for x in wp]==[22,178,16,16,16,16,21]
seq=[]
for row in reached:
    if not seq or seq[-1]!=row['seq']:seq.append(row['seq'])
assert seq==list(range(7)),seq

with (OUT/'paired_camera_velocity.csv').open(encoding='utf8',newline='') as f:rows=[{k:float(v) for k,v in x.items()} for x in csv.DictReader(f)]
lanes={side:[x for x in rows if x['native_side']==side] for side in (64,500)}
assert all(len(x)==60 for x in lanes.values())
a=lanes[64]
assert all((x['old_image_s'],x['new_image_s'],x['gt_vx'],x['gt_vy'])==(y['old_image_s'],y['new_image_s'],y['gt_vx'],y['gt_vy']) for x,y in zip(lanes[64],lanes[500]))
assert all(x['new_image_s']<=y['old_image_s']+1e-9 for x,y in zip(a,a[1:]))
coverage={
 'record_bounds_s':inv['time_range'],'record_duration_s':inv['time_range'][1]-inv['time_range'][0],
 'arm_s':arm,'disarm_s':disarm,'arm_to_disarm_s':disarm-arm,
 'before_arm_recorded_s':arm-inv['time_range'][0],'after_disarm_recorded_s':inv['time_range'][1]-disarm,
 'recorded_flight_phase_interval':primary['recorded_flight_phase_interval'],
 'flight_phase_meaning':'MAVROS taking-off, in-air and landing states (3/2/4), not a contact-sensor airborne duration.',
 'waypoint_sequence_during_arm':seq,'waypoint_events':reached,'uploaded_mission':wp,
 'full_mission_capture_supported_by_ros':True,'ulog_provided_for_this_trial':False,
 'accepted_common_pairs':60,'sum_nonoverlapping_valid_pair_durations_s':sum(x['dt_s'] for x in a),
 'max_gap_between_valid_midpoints_s':max(y['time_s']-x['time_s'] for x,y in zip(a,a[1:])),
 'reference_speed_max_on_primary_pairs_m_s':max(math.hypot(x['gt_vx'],x['gt_vy']) for x in a),
 'primary_pairs_reference_speed_below_0_2_m_s':sum(math.hypot(x['gt_vx'],x['gt_vy'])<.2 for x in a),
 'primary_pairs_reference_speed_above_0_6_m_s':sum(math.hypot(x['gt_vx'],x['gt_vy'])>.6 for x in a),
 'speed_bins_are_descriptive_only':True,
 'gt_horizontal_speed_max_during_flight_phase_m_s':max(math.hypot(x[-3],x[-2]) for x in gt),
 'quality_warning':'The complete recording covers the flight, but accepted velocity pairs cover only sparse low-speed portions; missing estimates are not zeros and the RMSE does not describe continuous operation at the mission speed.',
}
for side in (64,500):
    for j,axis in enumerate('xyz'):
        rmse=math.sqrt(sum((x['v'+axis]-x['gt_v'+axis])**2 for x in lanes[side])/60)
        assert abs(rmse-primary['camera_metrics'][str(side)]['rmse'][j])<1e-12
with (OUT/'three_configuration_fullflight.csv').open(encoding='utf8',newline='') as f:drows=list(csv.DictReader(f))
for side in (64,500):
    rs=[x for x in drows if x['native_side']==str(side)]
    for name in 'ABC':
        for j,axis in enumerate('xy'):
            rmse=math.sqrt(sum((float(x[name+'_v'+axis])-float(x['gt_v'+axis]))**2 for x in rs)/len(rs))
            assert abs(rmse-diag['camera_groups'][str(side)]['configurations'][name]['rmse'][j])<1e-12
coverage['csv_rmse_independently_verified']=True
(OUT/'fullflight_coverage.json').write_text(json.dumps(coverage,ensure_ascii=False,indent=2),encoding='utf8')

# Plot the full reference curve and accepted estimates as points. Never connect
# sparse estimates across the long intervals where tracking failed.
sys.path.insert(0,str(R.parent/'final_report_20261208/py_deps'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':'Times New Roman','font.size':18})
t0=primary['recorded_flight_phase_interval'][0]
g=np.array(gt)[::13]
fig,axes=plt.subplots(2,1,figsize=(8,5.6),sharex=True,constrained_layout=True)
for j,ax in enumerate(axes):
    ax.plot(g[:,0]-t0,g[:,4+j],color='black',lw=1.15,label='Chuẩn Gazebo')
    for side,color,marker in [(64,'#df8b18','o'),(500,'#1565b5','x')]:
        z=lanes[side]
        ax.scatter([x['time_s']-t0 for x in z],[x['v'+'xy'[j]] for x in z],s=18,marker=marker,color=color,label='Gốc %d × %d'%(side,side),linewidths=.8)
    ax.set_ylabel(['Vx (m/s)','Vy (m/s)'][j]);ax.grid(alpha=.25)
axes[-1].set_xlabel('Thời gian từ giai đoạn cất cánh (s mô phỏng)')
fig.set_layout_engine(None)
fig.subplots_adjust(left=.10,right=.985,top=.87,bottom=.14,hspace=.09)
fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=3,fontsize=18,frameon=False)
fig.savefig(OUT/'camera_resolution_velocity.png',dpi=200);plt.close(fig)

rs=sorted([x for x in drows if x['native_side']=='500'],key=lambda x:float(x['time_s']))
fig,axes=plt.subplots(2,1,figsize=(8,5.6),sharex=True,constrained_layout=True)
for j,ax in enumerate(axes):
    ax.plot(g[:,0]-t0,g[:,4+j],color='black',lw=1.1,label='Chuẩn Gazebo')
    for name,color,marker in [('A','#df8b18','o'),('B','#b63736','+'),('C','#1565b5','x')]:
        ax.scatter([float(x['time_s'])-t0 for x in rs],[float(x[name+'_v'+'xy'[j]]) for x in rs],s=18,marker=marker,color=color,label=name,linewidths=.8)
    ax.set_ylabel(['Vx (m/s)','Vy (m/s)'][j]);ax.grid(alpha=.25)
axes[-1].set_xlabel('Thời gian từ giai đoạn cất cánh (s mô phỏng)')
fig.set_layout_engine(None)
fig.subplots_adjust(left=.10,right=.985,top=.87,bottom=.14,hspace=.09)
fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=4,fontsize=18,frameon=False)
fig.savefig(OUT/'three_configuration_500_fullflight.png',dpi=200);plt.close(fig)
print(json.dumps({k:v for k,v in coverage.items() if k not in ['uploaded_mission','waypoint_events']},ensure_ascii=False,indent=2))
