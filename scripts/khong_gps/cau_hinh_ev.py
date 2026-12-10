#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Cau hinh luot thu EV velocity tren PX4 v1.14.3 SITL, VAN GIU GPS.

Xem/kiem tra: python3 cau_hinh_ev.py
Sao luu va dat: python3 cau_hinh_ev.py --apply
Hoan tac cac muc da doi: python3 cau_hinh_ev.py --restore FILE.json

Chi cho phep ghi khi UAV tren mat dat, disarmed va co Gazebo iris_opt_flow.
Khong arm/cat canh, khong reboot, khong sua GPS_CTRL, khong gui odometry.
Can khoi dong lai PX4/SITL sau khi apply vi HGT_REF/SDLOG co yeu cau reboot.
"""
import argparse
import datetime
import json
import math
from pathlib import Path
import sys
import time


TYPES = {
    "EKF2_EV_CTRL":"int", "EKF2_HGT_REF":"int", "EKF2_BARO_CTRL":"int",
    "EKF2_OF_CTRL":"int", "EKF2_EV_NOISE_MD":"int", "EKF2_EV_QMIN":"int",
    "EKF2_EV_POS_X":"float", "EKF2_EV_POS_Y":"float", "EKF2_EV_POS_Z":"float",
    "EKF2_EV_DELAY":"float", "SDLOG_MODE":"int", "SDLOG_PROFILE":"int",
    "EKF2_GPS_CTRL":"int", "EKF2_EVV_NOISE":"float",
}
MUTABLE = set(TYPES)-{"EKF2_GPS_CTRL","EKF2_EVV_NOISE"}


def target_profile(before):
    if before["EKF2_GPS_CTRL"]!=7:
        raise ValueError("Luot thu nay can GPS_CTRL=7 nhu luot doi chieu; chuong trinh khong tu doi GPS")
    return {
        "EKF2_BARO_CTRL":1,
        "EKF2_HGT_REF":0,       # Dat truoc EV_CTRL de tranh PX4 tu bat lai EV vertical position.
        "EKF2_EV_NOISE_MD":0,   # Dung covariance trong ban tin, van co san tham so san nhieu.
        "EKF2_EV_QMIN":0,       # MAVROS 1.20.1 khong truyen chi so quality qua nav_msgs/Odometry.
        "EKF2_EV_POS_X":0.0,    # Ma camera da bu lech tam, dau ra tai goc body.
        "EKF2_EV_POS_Y":0.0,
        "EKF2_EV_POS_Z":0.0,
        "EKF2_EV_DELAY":0.0,    # Dau thoi gian la giua cap anh, khong phai luc phat.
        "EKF2_OF_CTRL":0,       # Tat fusion quang luu goc, KHONG tat camera/lidar.
        "EKF2_EV_CTRL":4,       # Chi van toc 3D; khong pose/yaw tu thi giac.
        "SDLOG_MODE":2,        # Tu khoi dong den khi tat, de co bang chung ca truoc arm.
        "SDLOG_PROFILE":int(before["SDLOG_PROFILE"])|1|128,  # Giu cac bit cu, them default + vision.
    }


def require_ground(state,extended):
    if state is None or extended is None or not state.connected:
        raise ValueError("Chua co trang thai MAVROS da ket noi")
    if state.armed or extended.landed_state!=1:
        raise ValueError("Chi dat tham so sau khi landed_state=1 va armed=False. Hay ha canh va cho disarm.")


def equal_value(name,a,b):
    return int(a)==int(b) if TYPES[name]=="int" else math.isclose(float(a),float(b),rel_tol=1e-5,abs_tol=1e-6)


class Client:
    def __init__(self):
        import rospy
        from mavros_msgs.msg import State,ExtendedState,ParamValue
        from mavros_msgs.srv import ParamGet,ParamSet,ParamPull
        from gazebo_msgs.srv import GetWorldProperties
        self.ros,self.ParamValue = rospy,ParamValue
        self.state,self.extended = None,None
        self.state_received,self.extended_received = 0.0,0.0
        rospy.Subscriber("/mavros/state",State,self.on_state,queue_size=2)
        rospy.Subscriber("/mavros/extended_state",ExtendedState,self.on_extended,queue_size=2)
        deadline = time.monotonic()+10
        while (self.state is None or self.extended is None) and time.monotonic()<deadline:
            time.sleep(0.05)
        rospy.wait_for_service("/gazebo/get_world_properties",timeout=8)
        world = rospy.ServiceProxy("/gazebo/get_world_properties",GetWorldProperties)()
        if not world.success or "iris_opt_flow" not in world.model_names:
            raise ValueError("Chi dung cho mo phong Gazebo iris_opt_flow")
        rospy.wait_for_service("/mavros/param/get",timeout=8)
        rospy.wait_for_service("/mavros/param/set",timeout=8)
        rospy.wait_for_service("/mavros/param/pull",timeout=8)
        self.get_service = rospy.ServiceProxy("/mavros/param/get",ParamGet)
        self.set_service = rospy.ServiceProxy("/mavros/param/set",ParamSet)
        self.pull_service = rospy.ServiceProxy("/mavros/param/pull",ParamPull)

    def on_state(self,msg):
        self.state,self.state_received = msg,time.monotonic()

    def on_extended(self,msg):
        self.extended,self.extended_received = msg,time.monotonic()

    def grounded(self):
        require_ground(self.state,self.extended)
        if time.monotonic()-min(self.state_received,self.extended_received)>6:
            raise ValueError("Trang thai MAVROS da cu; khong ghi tham so")

    def read(self,name):
        response = self.get_service(param_id=name)
        if not response.success:
            raise ValueError("Khong doc duoc tham so "+name)
        value = int(response.value.integer) if TYPES[name]=="int" else float(response.value.real)
        if not math.isfinite(value):
            raise ValueError("Gia tri tham so khong hop le: "+name)
        return value

    def refresh(self):
        print("Dang tai lai tham so truc tiep tu PX4...",flush=True)
        result = self.pull_service(force_pull=True)
        if not result.success:
            raise ValueError("Khong tai lai duoc tham so tu PX4")

    def await_filter_update(self):
        # Cho EKF2 xu ly parameter_update, bao gom cac rang buoc tu bat nguon cao.
        self.ros.sleep(1.0)
        self.grounded()

    def write(self,name,value):
        if name not in MUTABLE:
            raise ValueError("Khong nam trong danh sach cho phep doi: "+name)
        self.grounded()
        request_value = self.ParamValue()
        if TYPES[name]=="int":
            request_value.integer = int(value)
            request_value.real = 0.0
        else:
            request_value.integer = 0
            request_value.real = float(value)
        response = self.set_service(param_id=name,value=request_value)
        if not response.success:
            raise ValueError("PX4 khong xac nhan dat "+name)
        actual = self.read(name)
        if not equal_value(name,actual,value):
            raise ValueError("Doc lai khong khop %s: can %s, nhan %s" % (name,value,actual))


def save_journal(path,journal):
    # Ten rieng cho tung lan chay; ghi cap nhat vao tep cua chinh lan nay.
    path.write_text(json.dumps(journal,ensure_ascii=False,indent=2),encoding="utf-8")


def apply_changes(client,targets,before,journal,path):
    changed = []
    try:
        for name,target in targets.items():
            if equal_value(name,before[name],target):
                print("GIU: %-18s = %s" % (name,target),flush=True)
                continue
            # Ghi y dinh truoc: van biet muc can kiem tra neu mat ket noi giua luc dat.
            journal["pending"] = name
            save_journal(path,journal)
            client.write(name,target)
            changed.append(name)
            journal["changed"] = changed.copy()
            journal["pending"] = None
            save_journal(path,journal)
            print("DAT: %-18s %s -> %s [da doc lai]" % (name,before[name],target),flush=True)
            if name=="EKF2_HGT_REF":
                client.await_filter_update()
        client.grounded()
        client.await_filter_update()
        client.refresh()
        after = {name:client.read(name) for name in TYPES}
        mismatches = {name:{"expected":value,"actual":after[name]} for name,value in targets.items()
                      if not equal_value(name,after[name],value)}
        if mismatches:
            raise ValueError("Tham so tu PX4 sau khi cho EKF2 khong khop: "+json.dumps(mismatches))
        if after["EKF2_GPS_CTRL"]!=before["EKF2_GPS_CTRL"]:
            raise ValueError("GPS_CTRL da bi thay doi tu nguon khac trong luc dat")
        journal.update(status="applied",after=after,pending=None)
        save_journal(path,journal)
        return True
    except (Exception,KeyboardInterrupt) as exc:
        journal.update(status="failed",error=str(exc) or "Ctrl+C")
        save_journal(path,journal)
        # Khong tu lam them thay doi khi co loi. Ban sao luu co ca pending
        # de nguoi dung khoi phuc dung cac muc da cham toi.
        print("DUNG CAU HINH:",journal["error"])
        print("Da giu sao luu va danh sach muc da doi tai:",path)
        return False


def restore(client,path):
    backup = json.loads(path.read_text(encoding="utf-8"))
    if backup.get("schema")!=1 or not isinstance(backup.get("before"),dict):
        raise ValueError("Khong phai tep sao luu cua cau_hinh_ev.py")
    names = list(backup.get("changed",[]))
    if backup.get("pending"):
        names.append(backup["pending"])
    names = list(dict.fromkeys(names))
    if any(name not in MUTABLE or name not in backup["before"] for name in names):
        raise ValueError("Tep sao luu chua ten tham so khong hop le")
    client.grounded()
    for name in reversed(names):
        client.write(name,backup["before"][name])
        print("KHOI PHUC:",name,"=",backup["before"][name],flush=True)
    print("Da khoi phuc cac muc chuong trinh nay da doi. GPS_CTRL van giu nguyen.")
    print("Can khoi dong lai PX4/SITL truoc khi thu tiep.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--apply",action="store_true")
    group.add_argument("--restore",type=Path)
    args = parser.parse_args()
    import rospy
    rospy.init_node("cau_hinh_ev",anonymous=True,disable_signals=True)
    try:
        client = Client()
        client.refresh()
        if args.restore:
            restore(client,args.restore.expanduser().resolve())
            return 0
        before = {name:client.read(name) for name in TYPES}
        targets = target_profile(before)
        print("THAM SO HIEN TAI -> CAU HINH THU CO GPS")
        for name,target in targets.items():
            print("%-18s %s -> %s" % (name,before[name],target))
        print("EKF2_GPS_CTRL: %s (giu nguyen)" % before["EKF2_GPS_CTRL"])
        if not args.apply:
            print("CHI DOC; chua doi tham so. Dung --apply sau khi ha canh va disarm.")
            return 0
        client.grounded()
        stamp = datetime.datetime.now().astimezone()
        path = Path(__file__).resolve().parent/("sao_luu_truoc_ev_"+stamp.strftime("%Y%m%d_%H%M%S_%f")+".json")
        journal = {"schema":1,"created_local":stamp.isoformat(),"px4_target":"v1.14.3 SITL",
                   "purpose":"EV velocity test; preserve GPS control", "status":"prepared",
                   "before":before,"targets":targets,"changed":[],"pending":None}
        with path.open("x",encoding="utf-8") as stream:
            json.dump(journal,stream,ensure_ascii=False,indent=2)
        print("SAO LUU:",path,flush=True)
        if not apply_changes(client,targets,before,journal,path):
            return 2
        print("\nDA DAT VA DOC LAI CAU HINH. GPS_CTRL =",before["EKF2_GPS_CTRL"])
        print("CAN KHOI DONG LAI PX4/SITL truoc khi bay thu do HGT_REF va SDLOG.")
        print("Chua gui van toc vao PX4. Sau khoi dong lai, chay tep nay KHONG co --apply de kiem tra lai.")
        print("TEP SAO LUU:",path)
        return 0
    except (Exception,KeyboardInterrupt) as exc:
        print("LOI:",str(exc) or "Ctrl+C")
        return 2
    finally:
        rospy.signal_shutdown("Hoan tat kiem tra/cau hinh")


if __name__=="__main__":
    sys.exit(main())
