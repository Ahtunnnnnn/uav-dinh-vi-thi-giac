#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Luot thu MO PHONG co GPS duoc cho phep, de danh gia van toc Python V2.

Chay: python3 thu_chuyen_dong_nho.py
Doc bag: python3 thu_chuyen_dong_nho.py --analyse FILE.bag

Chi chay khi Gazebo co iris_opt_flow va UAV dang bay AUTO.LOITER.
Khong arm, khong cat canh, khong doi tham so EKF2/GPS, khong phat external
odometry. Co chuyen sang OFFBOARD de gui diem dat vi tri, roi ve AUTO.LOITER.
Vi tri PX4 chi dung dat quy dao kiem tra; chuong trinh camera van doc
anh + IMU + range. Du lieu Gazebo chi dung tinh sai so SAU luot thu.
"""
import argparse
import datetime
import json
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np


PHASE_TOPIC = "/uav_kiem_chung/test_stage"
ZERO = (0.0,0.0,0.0)
FORWARD = (0.5,0.0,0.0)
LEFT = (0.0,0.5,0.0)
UP = (0.0,0.0,0.3)
# Ten, thoi luong ROS (s), diem dau, diem cuoi, truc than de danh gia.
PLAN = [
    ("HOLD_START",3.0,ZERO,ZERO,None),
    ("FORWARD",8.0,ZERO,FORWARD,0),
    ("HOLD_FORWARD",2.0,FORWARD,FORWARD,None),
    ("BACK_TO_START",8.0,FORWARD,ZERO,0),
    ("HOLD_CENTER_1",2.0,ZERO,ZERO,None),
    ("LEFT",8.0,ZERO,LEFT,1),
    ("HOLD_LEFT",2.0,LEFT,LEFT,None),
    ("RIGHT_TO_START",8.0,LEFT,ZERO,1),
    ("HOLD_CENTER_2",2.0,ZERO,ZERO,None),
    ("UP",5.0,ZERO,UP,2),
    ("HOLD_UP",2.0,UP,UP,None),
    ("DOWN_TO_START",5.0,UP,ZERO,2),
    ("HOLD_END",3.0,ZERO,ZERO,None),
]
TOTAL_SECONDS = sum(row[1] for row in PLAN)


def smoothstep(fraction):
    s = min(1.0,max(0.0,float(fraction)))
    return 10*s**3-15*s**4+6*s**5


def trajectory(elapsed):
    start = 0.0
    for name,duration,a,b,axis in PLAN:
        if elapsed < start+duration:
            fraction = smoothstep((elapsed-start)/duration)
            offset = np.asarray(a)+(np.asarray(b)-np.asarray(a))*fraction
            return offset,{"phase":name,"phase_offset":start,"duration":duration,"axis":axis}
        start += duration
    return np.zeros(3),{"phase":"DONE","phase_offset":start,"duration":0.0,"axis":None}


def world_offset(body_offset,yaw):
    x,y,z = body_offset
    return np.array([math.cos(yaw)*x-math.sin(yaw)*y,
                     math.sin(yaw)*x+math.cos(yaw)*y,z])


class Trial:
    def __init__(self):
        import rospy
        from geometry_msgs.msg import PoseStamped
        from mavros_msgs.msg import State,ExtendedState
        from mavros_msgs.srv import SetMode,ParamGet
        from sensor_msgs.msg import Range
        from std_msgs.msg import String
        self.ros,self.Pose,self.String = rospy,PoseStamped,String
        self.SetMode,self.ParamGet = SetMode,ParamGet
        self.lock = threading.RLock()
        self.received = {}
        self.pose,self.state,self.extended,self.range,self.vision = None,None,None,None,None
        self.target,self.yaw,self.timer = None,0.0,None
        self.engaged = False
        self.stage = {"phase":"PRECHECK","stamp":0.0,"scenario":"small_motion_v1"}
        self.pub = rospy.Publisher("/mavros/setpoint_position/local",PoseStamped,queue_size=1)
        self.marker = rospy.Publisher(PHASE_TOPIC,String,queue_size=5,latch=True)
        for topic,typ,key in [
            ("/mavros/local_position/pose",PoseStamped,"pose"),
            ("/mavros/state",State,"state"),
            ("/mavros/extended_state",ExtendedState,"extended"),
            ("/mavros/px4flow/ground_distance",Range,"range"),
            ("/uav_kiem_chung/status",String,"vision")]:
            rospy.Subscriber(topic,typ,lambda msg,k=key:self.receive(k,msg),queue_size=10)

    def receive(self,key,msg):
        if key=="vision":
            try:
                msg = json.loads(msg.data)
            except (ValueError,TypeError):
                return
        with self.lock:
            setattr(self,key,msg)
            self.received[key] = time.monotonic()

    def publish(self,event=None):
        with self.lock:
            if self.target is None:
                return
            target = self.target.copy()
            stage = dict(self.stage)
        now = self.ros.Time.now()
        pose = self.Pose()
        pose.header.stamp,pose.header.frame_id = now,"map"
        pose.pose.position.x,pose.pose.position.y,pose.pose.position.z = target.tolist()
        pose.pose.orientation.z = math.sin(self.yaw/2)
        pose.pose.orientation.w = math.cos(self.yaw/2)
        self.pub.publish(pose)
        stage["stamp"] = now.to_sec()
        stage["target_enu"] = target.tolist()
        self.marker.publish(self.String(data=json.dumps(stage)))

    def precheck(self):
        from gazebo_msgs.srv import GetWorldProperties
        import rosgraph
        ros = self.ros
        ros.wait_for_service("/gazebo/get_world_properties",timeout=8)
        world = ros.ServiceProxy("/gazebo/get_world_properties",GetWorldProperties)()
        if not world.success or "iris_opt_flow" not in world.model_names:
            raise RuntimeError("Chi dung cho Gazebo co model iris_opt_flow")
        deadline = time.monotonic()+10
        ready = False
        while time.monotonic()<deadline and not ros.is_shutdown():
            with self.lock:
                ready = all(getattr(self,key) is not None for key in ("pose","state","extended","range","vision"))
            if ready and ros.Time.now().to_sec()>0:
                break
            time.sleep(0.05)
        with self.lock:
            if not ready:
                raise RuntimeError("Thieu du lieu MAVROS/range/V2")
            if any(time.monotonic()-self.received.get(key,0)>5 for key in self.received):
                raise RuntimeError("Co kenh du lieu da dung cap nhat")
            if not self.state.connected or not self.state.armed or self.extended.landed_state!=2:
                raise RuntimeError("UAV phai dang bay va da ket noi MAVROS; chuong trinh khong tu arm/cat canh")
            if self.pose.header.frame_id!="map":
                raise RuntimeError("Vi tri MAVROS khong o frame map nhu cau hinh da kiem tra")
            if self.state.mode!="AUTO.LOITER":
                raise RuntimeError("Can de UAV o Hold (AUTO.LOITER) truoc khi chay")
            if self.vision.get("version")!="v2_vertical_fit" or self.vision.get("send_to_px4") is not False:
                raise RuntimeError("Can chay V2 voi _send_to_px4:=false")
            if not self.range.min_range<self.range.range<self.range.max_range or not 0.8<self.range.range<4.0:
                raise RuntimeError("Can khoang cach mat dat hop le trong 0.8-4.0 m")
            p = self.pose.pose.position
            self.origin = np.array([p.x,p.y,p.z],float)
            if not np.isfinite(self.origin).all():
                raise RuntimeError("Vi tri PX4 khong hop le")
            q = self.pose.pose.orientation
            norm = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
            if not math.isfinite(norm) or not 0.9<norm<1.1:
                raise RuntimeError("Tu the PX4 khong hop le")
            self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            self.target = self.origin.copy()
        publishers,_,_ = rosgraph.Master(ros.get_name()).getSystemState()
        for topic,nodes in publishers:
            if topic=="/mavros/setpoint_position/local" and any(node!=ros.get_name() for node in nodes):
                raise RuntimeError("Co chuong trinh khac dang gui diem dat vi tri: "+str(nodes))
            if topic in ("/mavros/setpoint_raw/local","/mavros/setpoint_velocity/cmd_vel",
                         "/mavros/setpoint_velocity/cmd_vel_unstamped") and nodes:
                raise RuntimeError("Co chuong trinh dieu khien khac dang phat: "+topic)
        ros.wait_for_service("/mavros/param/get",timeout=8)
        get = ros.ServiceProxy("/mavros/param/get",self.ParamGet)
        parameters = {}
        for name in ("EKF2_GPS_CTRL","EKF2_EV_CTRL","EKF2_OF_CTRL","EKF2_HGT_REF"):
            result = get(param_id=name)
            parameters[name] = int(result.value.integer) if result.success else None
        if parameters["EKF2_GPS_CTRL"]!=7:
            raise RuntimeError("Luot kiem tra nay can giu EKF2_GPS_CTRL=7; khong tu sua tham so")
        self.stage.update(parameters=parameters,origin_enu=self.origin.tolist(),yaw=self.yaw)
        ros.wait_for_service("/mavros/set_mode",timeout=8)
        self.set_mode = ros.ServiceProxy("/mavros/set_mode",self.SetMode)
        ros.loginfo("Da kiem tra. Se chuyen OFFBOARD, thu tien 0.5m, trai 0.5m, len 0.3m va tro ve diem dau.")
        ros.loginfo("Khong thay doi GPS/EKF2. Van toc camera van o kenh kiem tra.")

    def mode(self):
        with self.lock:
            return self.state.mode if self.state is not None else None

    def check_tracking(self):
        with self.lock:
            if time.monotonic()-self.received.get("pose",0)>3:
                raise RuntimeError("Mat cap nhat vi tri PX4")
            if time.monotonic()-self.received.get("state",0)>5 or not self.state.connected:
                raise RuntimeError("Mat cap nhat trang thai MAVROS")
            if not self.state.armed or self.extended.landed_state!=2:
                raise RuntimeError("UAV khong con o trang thai dang bay")
            if self.vision.get("send_to_px4") is not False:
                raise RuntimeError("Phat hien van toc dang duoc gui PX4: dung luot kiem tra nay")
            if self.vision.get("version")!="v2_vertical_fit":
                raise RuntimeError("Phien ban camera da thay doi trong luot thu")
            p = self.pose.pose.position
            actual = np.array([p.x,p.y,p.z])
            if not np.isfinite(actual).all() or np.linalg.norm(actual-self.target)>1.0:
                raise RuntimeError("UAV lech qua 1m so voi diem dat")

    def run(self):
        ros = self.ros
        self.precheck()
        self.timer = ros.Timer(ros.Duration(0.05),self.publish)
        rate = ros.Rate(20)
        # Phat lien tuc truoc khi yeu cau OFFBOARD; khong goi dich vu arm.
        prime_start = ros.Time.now().to_sec()
        while not ros.is_shutdown() and ros.Time.now().to_sec()-prime_start<3:
            self.check_tracking()
            rate.sleep()
        if self.mode()!="AUTO.LOITER":
            raise RuntimeError("Che do da thay doi truoc khi chuyen OFFBOARD")
        # Danh dau truoc khi goi: neu Ctrl+C trong luc cho dich vu, van thu ve Hold.
        self.engaged = True
        response = self.set_mode(base_mode=0,custom_mode="OFFBOARD")
        if not response.mode_sent:
            raise RuntimeError("PX4 khong nhan yeu cau OFFBOARD")
        deadline = time.monotonic()+8
        while self.mode()!="OFFBOARD" and time.monotonic()<deadline and not ros.is_shutdown():
            rate.sleep()
        if self.mode()!="OFFBOARD":
            raise RuntimeError("Khong xac nhan duoc che do OFFBOARD")
        start = ros.Time.now().to_sec()
        last_phase = None
        while not ros.is_shutdown():
            now = ros.Time.now().to_sec()
            if now<start:
                raise RuntimeError("Dong ho mo phong quay lui")
            if self.mode()!="OFFBOARD":
                raise RuntimeError("Che do bay da doi; dung phat quy dao thu")
            self.check_tracking()
            offset,description = trajectory(now-start)
            with self.lock:
                self.target = self.origin+world_offset(offset,self.yaw)
                self.stage.update(description,phase_start=start+description["phase_offset"],
                                  scenario="small_motion_v1")
            if description["phase"]!=last_phase:
                ros.loginfo("GIAI DOAN: %s",description["phase"])
                last_phase = description["phase"]
            if description["phase"]=="DONE":
                break
            rate.sleep()
        if ros.is_shutdown():
            raise RuntimeError("ROS da dung")
        if not self.restore_hold("DONE"):
            raise RuntimeError("Chua xac nhan tro lai Hold; chon Hold trong QGroundControl")
        ros.loginfo("HOAN THANH LUOT THU. Da ve AUTO.LOITER. Chua chung minh bay khong GPS.")

    def restore_hold(self,reason):
        if not self.engaged or not hasattr(self,"set_mode"):
            return True
        with self.lock:
            self.stage.update(phase=reason,axis=None,duration=0.0,stamp=self.ros.Time.now().to_sec())
            if reason!="DONE" and self.pose is not None:
                p = self.pose.pose.position
                candidate = np.array([p.x,p.y,p.z],float)
                if np.isfinite(candidate).all():
                    self.target = candidate
        # Neu nguoi dung da doi che do, khong doi nguoc lai.
        if self.mode()!="OFFBOARD":
            return True
        for _ in range(2):
            try:
                self.set_mode(base_mode=0,custom_mode="AUTO.LOITER")
            except Exception as exc:
                self.ros.logwarn("Yeu cau Hold: %s",exc)
            deadline = time.monotonic()+3
            while self.mode()=="OFFBOARD" and time.monotonic()<deadline:
                time.sleep(0.05)
            if self.mode()!="OFFBOARD":
                return True
        return False

    def close(self):
        if self.timer is not None:
            self.timer.shutdown()


def analyse_trial(path):
    import rosbag
    from phan_tich_bag import read_bag,analyse,error_metrics
    data = read_bag(path)
    base,comparison = analyse(data)
    if comparison is None:
        raise ValueError(base.get("reference_error","Khong doi chieu duoc"))
    intervals = {}
    saw_done = False
    with rosbag.Bag(str(path),"r") as bag:
        for _,msg,_ in bag.read_messages(topics=[PHASE_TOPIC]):
            try:
                stage = json.loads(msg.data)
            except ValueError:
                continue
            if stage.get("scenario")!="small_motion_v1":
                continue
            if stage.get("phase")=="DONE":
                saw_done = True
            if stage.get("axis") is not None and "phase_start" in stage:
                intervals.setdefault(stage["phase"],stage)
    if not intervals:
        raise ValueError("Khong co dau moc giai doan chuyen dong trong bag")
    report = {"bag":str(path),"base_analysis":base,"saw_done":saw_done,"phases":{},
              "notes":["Du lieu Gazebo chi de danh gia; khong tu doi dau, fit ty le hay bu tre.",
                       "Chua kiem tra fusion EKF2, chua chung minh bay khong GPS."]}
    print("\nDOI CHIEU THEO GIAI DOAN (m/s)")
    print("Da ghi nhan ket thuc DONE:",saw_done)
    print("Giai doan            N   GT trung binh   Python TB     RMSE truc   Cung chieu")
    for name,stage in sorted(intervals.items(),key=lambda item:item[1]["phase_start"]):
        axis = int(stage["axis"])
        start,end = stage["phase_start"]+0.5,stage["phase_start"]+stage["duration"]-0.3
        rows = comparison[(comparison[:,0]>=start)&(comparison[:,0]<=end)]
        if len(rows)<10:
            print("%-20s CHUA DU MAU (%d)" % (name,len(rows)))
            report["phases"][name] = {"samples":int(len(rows)),"error":"too_few_samples"}
            continue
        estimate,truth = rows[:,1:4],rows[:,4:7]
        metrics = error_metrics(estimate,truth)
        excited = np.abs(truth[:,axis])>0.025
        agreement = (float(np.mean(np.sign(estimate[excited,axis])==np.sign(truth[excited,axis])))
                     if np.any(excited) else None)
        record = {"axis":axis,"mean_groundtruth":np.mean(truth,axis=0).tolist(),
                  "mean_python":np.mean(estimate,axis=0).tolist(),"metrics":metrics,
                  "sign_agreement":agreement,"excited_samples":int(excited.sum())}
        report["phases"][name] = record
        print("%-20s %3d %13.4f %11.4f %12.4f %11s" %
              (name,len(rows),record["mean_groundtruth"][axis],record["mean_python"][axis],
               metrics["rmse"][axis],("%.1f%%" % (agreement*100)) if agreement is not None else "thieu CD"))
    output = path.parent/(path.stem+"_theo_giai_doan_"+datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    output.mkdir(exist_ok=False)
    (output/"ket_qua.json").write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf-8")
    print("THU MUC KET QUA:",output)
    print("Cung chieu chi tinh khi |van toc Gazebo| > 0.025 m/s; day la danh gia, khong tu sua dau.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--analyse",type=Path)
    args = parser.parse_args()
    if args.analyse:
        try:
            analyse_trial(args.analyse.expanduser().resolve())
            return 0
        except Exception as exc:
            print("LOI PHAN TICH:",exc)
            return 2
    import rospy
    rospy.init_node("thu_chuyen_dong_nho",anonymous=False,disable_signals=True)
    trial = Trial()
    result = 0
    try:
        trial.run()
    except (Exception,KeyboardInterrupt) as exc:
        result = 2
        rospy.logerr("DUNG LUOT THU: %s",str(exc) or "Ctrl+C")
        if not trial.restore_hold("ABORT"):
            rospy.logerr("CHUA VE HOLD. Giu cua so nay va chon Hold trong QGroundControl.")
            try:
                while trial.mode()=="OFFBOARD" and not rospy.is_shutdown():
                    time.sleep(0.1)
            except KeyboardInterrupt:
                rospy.logerr("Da dung theo Ctrl+C lan hai; kiem tra che do tren QGroundControl.")
    finally:
        trial.publish()
        trial.close()
        rospy.signal_shutdown("Ket thuc luot thu")
    return result


if __name__ == "__main__":
    sys.exit(main())
