#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Record raw paired camera data in SITL. No arming, control or parameter writes.

Load and upload vuong_20m_GPS_cao_3m.plan in QGC before running this script.
Velocity processing is performed offline, with Gazebo used only as reference.
"""
import datetime
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

GIB = 1024 ** 3
TOPICS = ["/clock", "/tf", "/tf_static", "/camera_compare_64/image",
          "/camera_compare_64/camera_info", "/camera_compare_500/image",
          "/camera_compare_500/camera_info", "/mavros/imu/data",
          "/mavros/distance_sensor/lidar_down", "/gazebo/link_states",
          "/mavros/state", "/mavros/extended_state", "/mavros/local_position/pose",
          "/mavros/local_position/velocity_body", "/mavros/mission/waypoints",
          "/mavros/mission/reached"]


def image_check(image, info, side):
    if (image.width, image.height, info.width, info.height) != (side,) * 4:
        raise ValueError("Kich thuoc Image/CameraInfo khong khop: %d" % side)
    if image.encoding != "mono8" or image.step < side or len(image.data) != image.step * side:
        raise ValueError("Du lieu anh mono8 khong hop le: %d" % side)
    if image.header.frame_id != info.header.frame_id or image.header.frame_id != "px4flow":
        raise ValueError("Frame anh/CameraInfo khong khop px4flow")
    if not (info.K[0] > 0 and info.K[4] > 0):
        raise ValueError("Noi tai camera khong hop le")
    return dict(width=side, height=side, encoding=image.encoding, step=image.step,
                data_bytes=len(image.data), frame=image.header.frame_id,
                stamp=image.header.stamp.to_sec(), K=list(info.K), D=list(info.D))


def mission_check(waypoints):
    if [w.command for w in waypoints] != [22, 178, 16, 16, 16, 16, 21]:
        raise ValueError("Can Upload ke hoach vuong_20m_GPS_cao_3m.plan: 7 muc Takeoff/Speed/4 Waypoint/Land")
    if any(w.frame not in (3, 6) or not math.isfinite(w.z_alt) or abs(w.z_alt - 3) > .01 for w in [waypoints[0]] + waypoints[2:6]):
        values = [(i, w.frame, w.z_alt) for i, w in enumerate(waypoints) if i in (0, 2, 3, 4, 5)]
        raise ValueError("Can frame=3 hoac 6 va cao=3m. Cac muc (seq, frame, cao) hien tai: " + str(values))
    if abs(waypoints[1].param2 - 1) > .01:
        raise ValueError("Toc do ke hoach can la 1 m/s")
    lat, lon = 47.3977419, 8.5455940
    expected_ne = [(0, 0), (20, 0), (20, 20), (0, 20), (0, 0), (0, 0)]
    positional = [waypoints[0]] + waypoints[2:]
    for point, (north, east) in zip(positional, expected_ne):
        n = math.radians(point.x_lat - lat) * 6371000
        e = math.radians(point.y_long - lon) * 6371000 * math.cos(math.radians(lat))
        if math.hypot(n - north, e - east) > .75:
            raise ValueError("Toa do ke hoach khac hinh vuong 20 m da chuan bi")
    return dict(items=7, nominal_side_m=20, relative_altitude_m=3, speed_m_s=1)


class Progress:
    def __init__(self):
        self.arm = self.takeoff = self.land = self.disarm = self.last = None

    def update(self, now, armed, landed):
        if self.last is not None and now < self.last:
            raise ValueError("Dong ho ROS quay lui")
        self.last = now
        if armed and self.arm is None:
            self.arm = now
        if armed and landed == 2 and self.takeoff is None:
            self.takeoff = now
        if self.takeoff is not None and landed == 1:
            if self.land is None:
                self.land = now
            if not armed and self.disarm is None:
                self.disarm = now
        if armed or landed != 1:
            self.disarm = None
        return self.disarm is not None and now - self.disarm >= 2


def record_command(path):
    return ["rosbag", "record", "--buffsize=64", "--size=1300", "--duration=180",
            "--min-space=1G", "-O", str(path)] + TOPICS


def native_param(home, name):
    tool = home / "PX4-Autopilot/build/px4_sitl_default/bin/px4-param"
    result = subprocess.run([str(tool), "show", name], stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, timeout=5, text=True)
    match = re.search(re.escape(name) + r"\s+\[[^\]]+\]\s*:\s*(-?\d+)", result.stdout)
    if result.returncode or not match:
        raise ValueError("Chua doc duoc tham so " + name + ": " + result.stdout[-500:])
    return int(match.group(1)), result.stdout


def preflight(home, ros):
    import rosgraph
    from sensor_msgs.msg import Image, CameraInfo, Imu, Range
    from mavros_msgs.msg import State, ExtendedState, WaypointList
    from gazebo_msgs.msg import LinkStates
    if ros.get_param("/use_sim_time", False) is not True:
        raise ValueError("Can /use_sim_time=true")
    master = rosgraph.Master(ros.get_name())
    pubs = dict(master.getSystemState()[0])
    if pubs.get("/clock") != ["/gazebo"]:
        raise ValueError("Can duy nhat Gazebo phat /clock")
    if pubs.get("/mavros/odometry/out"):
        raise ValueError("Con chuong trinh gui Odometry toi PX4: " + str(pubs["/mavros/odometry/out"]) +
                         ". Dung Terminal camera gui PX4 bang Ctrl+C truoc khi thu GPS doi chung.")
    if shutil.disk_usage(str(home)).free < 2 * GIB:
        raise ValueError("Can it nhat 2 GiB trong de bat dau. Chua bat ghi.")
    gps, raw = native_param(home, "EKF2_GPS_CTRL")
    if gps != 7:
        raise ValueError("Phep thu nay dung GPS; EKF2_GPS_CTRL hien la %d" % gps)
    wait = lambda topic, typ: ros.wait_for_message(topic, typ, timeout=8)
    cameras = {}
    for side in (64, 500):
        print("Kiem tra camera", side, flush=True)
        msg = wait("/camera_compare_%d/image" % side, Image)
        info = wait("/camera_compare_%d/camera_info" % side, CameraInfo)
        cameras[str(side)] = image_check(msg, info, side)
    imu = wait("/mavros/imu/data", Imu)
    if imu.header.frame_id != "base_link" or imu.orientation_covariance[0] < 0:
        raise ValueError("IMU chua co tu the hop le theo base_link")
    q = imu.orientation
    if not .9 < math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w) < 1.1:
        raise ValueError("Quaternion IMU khong hop le")
    distance = wait("/mavros/distance_sensor/lidar_down", Range)
    if distance.header.frame_id != "lidar_down" or not math.isfinite(distance.range):
        raise ValueError("Thieu Range lidar_down")
    # A clamped minimum reading is expected on the ground. Offline evaluation
    # will exclude clamped readings and restrict the airborne height interval.
    if not distance.min_range - 1e-6 <= distance.range <= distance.max_range + 1e-6:
        raise ValueError("Range ngoai gioi han cam bien")
    gt = wait("/gazebo/link_states", LinkStates)
    body = "iris_opt_flow::iris::base_link"
    if gt.name.count(body) != 1:
        raise ValueError("Khong tim thay duy nhat than UAV trong du lieu chuan Gazebo: " + str(gt.name))
    mission = wait("/mavros/mission/waypoints", WaypointList)
    plan = mission_check(list(mission.waypoints))
    state, ext = wait("/mavros/state", State), wait("/mavros/extended_state", ExtendedState)
    if not state.connected or state.armed or ext.landed_state != 1:
        raise ValueError("Bat ghi khi UAV ket noi, o mat dat va disarmed")
    return dict(cameras=cameras, gps_ctrl=gps, gps_param_raw=raw,
                lidar=dict(range_m=distance.range, minimum=distance.min_range, maximum=distance.max_range),
                mission=plan, gt_body=body, mode=state.mode,
                free_bytes=shutil.disk_usage(str(home)).free)


def main():
    if not sys.platform.startswith("linux"):
        print("Chay tep nay trong Ubuntu sau khi source ROS.")
        return 1
    try:
        import rospy as ros
        from mavros_msgs.msg import State, ExtendedState
        import rosbag
    except ImportError as exc:
        print("Chay source /opt/ros/noetic/setup.bash truoc.", exc)
        return 1
    home = Path.home()
    ros.init_node("ghi_so_sanh_camera", anonymous=True, disable_signals=True)
    try:
        print("Dang kiem tra truoc khi ghi; UAV van o mat dat...", flush=True)
        before = preflight(home, ros)
    except Exception as exc:
        print("CHUA BAT GHI:", exc, flush=True)
        return 1
    dest = home / "uav_kiem_chung/Thu_camera_64_500" / ("Du_lieu_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    dest.mkdir(parents=True)
    (dest / "kiem_tra_truoc_ghi.json").write_text(json.dumps(before, ensure_ascii=False, indent=2), encoding="utf8")
    # Preserve the exact local measurement code/configuration for later replay.
    metadata = dest / "Cau_hinh_va_ma"
    metadata.mkdir()
    for relative in ["camera_velocity_check_v2.py", "camera_velocity_check_sync.py", "kiem_tra_van_toc_dung.py",
                     "Thu_camera_64_500/manifest.json", "Thu_camera_64_500/iris_opt_flow_camera_compare.sdf",
                     "Thu_camera_64_500/models/uav_camera_resolution_compare/model.sdf"]:
        source = home / "uav_kiem_chung" / relative
        if source.is_file():
            target = metadata / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(str(source), str(target))
    lock, current = threading.Lock(), {}
    def receive(key, msg):
        with lock:
            current[key] = (msg, time.monotonic())
    subscribers = [ros.Subscriber("/mavros/state", State, lambda m: receive("state", m), queue_size=2),
                   ros.Subscriber("/mavros/extended_state", ExtendedState, lambda m: receive("ext", m), queue_size=2)]
    bagpath = dest / "camera_64_500.bag"
    command = record_command(bagpath)
    progress, reason, child = Progress(), "NOT_STARTED", None
    wall_start, ros_start, last_print, announced = time.monotonic(), ros.Time.now().to_sec(), -100, False
    log = (dest / "rosbag_record.log").open("w", encoding="utf8")
    try:
        child = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log,
                                 stderr=subprocess.STDOUT, start_new_session=True)
        while not ros.is_shutdown():
            wall, now = time.monotonic(), ros.Time.now().to_sec()
            if child.poll() is not None:
                reason = "RECORDER_EXITED_OR_REACHED_DATA_LIMIT"
                break
            with lock:
                snapshot = dict(current)
            state, stime = snapshot.get("state", (None, wall_start))
            ext, etime = snapshot.get("ext", (None, wall_start))
            if wall - wall_start > 10 and (state is None or ext is None or not state.connected or wall-max(stime,etime)>6 or wall-min(stime,etime)>6):
                reason = "STATE_TELEMETRY_LOST"
                break
            if state is not None and ext is not None:
                if progress.update(now, state.armed, ext.landed_state):
                    reason = "OBSERVED_LANDED_DISARMED_AFTER_FLIGHT"
                    break
            active = Path(str(bagpath) + ".active")
            nbytes = active.stat().st_size if active.exists() else (bagpath.stat().st_size if bagpath.exists() else 0)
            if not announced and now-ros_start >= 3 and nbytes > 4096:
                announced = True
                print("\nDA BAT GHI HAI CAMERA. Bay gio bat dau Mission trong QGroundControl.", flush=True)
                print("Luu tai:", dest, flush=True)
                print("Tu dong dung sau ha canh/disarm; gioi han 180s ROS hoac 1300 MB.", flush=True)
            if progress.arm is None and now - ros_start > 60:
                reason = "NO_ARM_WITHIN_60_ROS_SECONDS"
                break
            if shutil.disk_usage(str(home)).free < GIB:
                reason = "FREE_DISK_BELOW_1_GIB"
                break
            if wall-wall_start > 600:
                reason = "WALL_TIME_LIMIT_600_SECONDS"
                break
            if wall-last_print >= 5:
                phase = "DANG_BAY" if progress.takeoff is not None else "CHO_BAT_DAU_MISSION"
                print("%s | %.1f s ROS | %.1f MB" % (phase, now-ros_start, nbytes/1024**2), flush=True)
                last_print = wall
            time.sleep(.2)
    except KeyboardInterrupt:
        reason = "USER_STOPPED_RECORDING"
    except Exception as exc:
        reason = "RECORDING_ERROR: " + str(exc)
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=5)
        log.close()
        for sub in subscribers:
            sub.unregister()
    summary = dict(reason=reason, progress=progress.__dict__, command=command,
                   wall_seconds=time.monotonic()-wall_start, bag_closed=bagpath.is_file(),
                   accuracy_evaluated=False, mission_completion_verified=False)
    if bagpath.is_file():
        try:
            with rosbag.Bag(str(bagpath), "r") as bag:
                info = bag.get_type_and_topic_info()
                summary["topic_counts"] = {name: entry.message_count for name, entry in info.topics.items()}
                summary["duration_ros_s"] = bag.get_end_time()-bag.get_start_time()
                summary["both_camera_streams_recorded"] = all(summary["topic_counts"].get("/camera_compare_%d/image" % side, 0)>0 for side in (64,500))
        except Exception as exc:
            summary["bag_read_error"] = str(exc)
    (dest / "ket_qua_ghi.json").write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding="utf8")
    (dest.parent / "lan_ghi_moi_nhat.txt").write_text(str(dest)+"\n",encoding="utf8")
    print("\nDA DUNG GHI:",reason,flush=True)
    print("THU MUC:",dest,flush=True)
    print("BAG DA DONG:",summary["bag_closed"],flush=True)
    print("HAI CAMERA CO DU LIEU:",summary.get("both_camera_streams_recorded",False),flush=True)
    print("CHUA KET LUAN SAI SO. Can doi chieu du lieu sau chuyen bay.",flush=True)
    if not summary["bag_closed"]:
        print("Bag chua dong sach. Giu tep .active va rosbag_record.log de kiem tra.",flush=True)
    return 0 if summary["bag_closed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
