#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Ghi rosbag -> chay thu_chuyen_dong_nho.py -> dung ghi -> phan tich.

Chay trong Ubuntu sau khi source ROS. Can V2 dang chay send_to_px4=false,
UAV Gazebo dang o Hold. Dung lai chuong trinh thu da kiem tra, khong doi
GPS/EKF2 va khong tu arm/cat canh. Neu luot thu cu con chay thi tu choi.
"""
import datetime
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


TOPICS = [
    "/clock", "/uav_kiem_chung/odometry", "/uav_kiem_chung/status",
    "/uav_kiem_chung/test_stage", "/downward_cam/camera/image",
    "/downward_cam/camera/camera_info", "/mavros/imu/data",
    "/mavros/px4flow/ground_distance", "/mavros/local_position/pose",
    "/mavros/local_position/velocity_body", "/mavros/state",
    "/mavros/extended_state", "/gazebo/link_states",
]


def interrupt_owned(process):
    if process is not None and process.poll() is None:
        try:
            # Chi nhom tien trinh do chuong trinh nay vua tao.
            os.killpg(process.pid,signal.SIGINT)
        except ProcessLookupError:
            pass


def wait_for_trial_stop(process):
    if process is None or process.poll() is not None:
        return
    interrupt_owned(process)
    last_notice = 0.0
    while process.poll() is None:
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            if time.monotonic()-last_notice>8:
                print("Dang cho chuong trinh thu ve Hold. Neu co yeu cau tren man hinh, chon Hold trong QGroundControl.",flush=True)
                last_notice = time.monotonic()
        except KeyboardInterrupt:
            print("Dang cho ve Hold; khong gui them lan ngat vao chuong trinh dieu khien.",flush=True)


def close_recorder(process):
    if process is None or process.poll() is not None:
        return
    print("Dang dong tep rosbag, cho ghi xong chi muc...",flush=True)
    interrupt_owned(process)
    while process.poll() is None:
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            print("Rosbag chua dong xong, tiep tuc cho...",flush=True)
        except KeyboardInterrupt:
            print("Hay cho rosbag dong tep de giu du lieu da ghi.",flush=True)


def main():
    if os.name!="posix":
        print("Chay tep nay trong Ubuntu, khong chay tren Windows.")
        return 2
    directory = Path(__file__).resolve().parent
    trial_file = directory/"thu_chuyen_dong_nho.py"
    for name in ("thu_chuyen_dong_nho.py","phan_tich_bag.py"):
        if not (directory/name).is_file():
            print("THIEU TEP:",directory/name)
            return 2
    try:
        nodes = subprocess.run(["rosnode","list"],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                               timeout=8,text=True)
    except (OSError,subprocess.TimeoutExpired) as exc:
        print("LOI KIEM TRA ROS:",exc)
        print("Chay truoc: source /opt/ros/noetic/setup.bash")
        return 2
    if nodes.returncode:
        print(nodes.stdout)
        return 2
    names = nodes.stdout.splitlines()
    if "/thu_chuyen_dong_nho" in names:
        print("LUOT THU CU VAN DANG CHAY. Cho luot cu ket thuc va ve Hold, sau do chay lai lenh nay.")
        return 2
    recorders = [name for name in names if name.rsplit("/",1)[-1].startswith("record_")]
    if recorders:
        print("VAN CON TERMINAL GHI ROSBAG:",recorders)
        print("Dung Terminal ghi cu truoc. Chuong trinh nay se tu ghi mot tep moi.")
        return 2
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    bag = directory/("chuyen_dong_day_du_"+stamp+".bag")
    print("TEP GHI MOI:",bag,flush=True)
    recorder,trial = None,None
    outcome = 2
    try:
        recorder = subprocess.Popen(["rosbag","record","-q","-O",str(bag),*TOPICS],
                                    start_new_session=True)
        active = Path(str(bag)+".active")
        deadline = time.monotonic()+15
        while not active.exists() and time.monotonic()<deadline:
            if recorder.poll() is not None:
                raise RuntimeError("Rosbag ket thuc truoc khi bat dau ghi")
            time.sleep(0.1)
        if not active.exists():
            raise RuntimeError("Chua xac nhan tao duoc tep .bag.active")
        time.sleep(1.0)
        print("DA BAT DAU GHI. Dang khoi chay luot chuyen dong; khong can mo them Terminal ghi.",flush=True)
        trial = subprocess.Popen([sys.executable,str(trial_file)],start_new_session=True)
        while trial.poll() is None:
            if recorder.poll() is not None:
                raise RuntimeError("Bo ghi rosbag da dung som; dang dung luot thu")
            time.sleep(0.2)
        outcome = trial.returncode
        if outcome:
            print("Luot thu dung som. Du lieu van duoc giu de kiem tra.",flush=True)
        else:
            print("Luot thu da ket thuc. Cho nhan het cac ban tin cuoi...",flush=True)
        time.sleep(1.0)
    except KeyboardInterrupt:
        print("Da nhan Ctrl+C. Dang yeu cau dung luot thu va giu du lieu...",flush=True)
    except (OSError,RuntimeError) as exc:
        print("LOI:",exc,flush=True)
    finally:
        # Dung dieu khien / cho ve Hold truoc, sau do moi dong tep ghi.
        wait_for_trial_stop(trial)
        close_recorder(recorder)
    if not bag.is_file():
        print("CHUA CO TEP BAG DA DONG:",bag)
        return 2
    print("DA DONG TEP:",bag,flush=True)
    print("DANG PHAN TICH...",flush=True)
    result = subprocess.run([sys.executable,str(trial_file),"--analyse",str(bag)])
    if outcome:
        print("LUOT THU CHUA HOAN TAT. Khong dung ban ghi nay de ket luan da thu du 6 dong tac.")
    return result.returncode if outcome==0 else 2


if __name__=="__main__":
    sys.exit(main())
