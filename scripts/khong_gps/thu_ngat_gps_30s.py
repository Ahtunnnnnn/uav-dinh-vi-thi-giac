#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Thu NGAT HOP NHAT GPS 30 giay ROS tren PX4 v1.14.3 SITL dang Hold.

Chay trong Ubuntu: python3 ~/uav_kiem_chung/thu_ngat_gps_30s.py
Can camera_velocity_check_v2.py dang chay _send_to_px4:=true.

Chi doi EKF2_GPS_CTRL: 7 -> 5 -> 0 -> 7. Khong arm, cat canh hay gui diem dat.
Tat GPS height truoc khi tat GPS horizontal/velocity, de PX4 v1.14.3 cap nhat
co gps_hgt khi controlGpsFusion van con xu ly cac mau GPS.
Native px4-param doc/ghi truc tiep SITL, khong phu thuoc cache MAVROS.
Ghi rosbag + JSON + nguyen van cac mau listener cua EKF duoc chon.
Gazebo chi de danh gia do troi va dung thu neu vuot gioi han, KHONG tao EV.
Day la khoang khong hop nhat GPS SAU khoi dau co GPS, khong phai toan bo
chuyen bay khong GPS. GPS van ton tai trong mo hinh va duoc bat lai cuoi thu.
"""
import ast
import datetime
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time


PREFIX = "/uav_kiem_chung/gps_test"
TOPICS = [
    "/clock", "/mavros/odometry/out", "/uav_kiem_chung/status",
    PREFIX + "_stage", PREFIX + "_native", "/mavros/state",
    "/mavros/extended_state", "/mavros/local_position/pose",
    "/mavros/local_position/velocity_body", "/mavros/imu/data",
    "/mavros/px4flow/ground_distance", "/mavros/timesync_status",
    "/downward_cam/camera/image", "/downward_cam/camera/camera_info",
    "/gazebo/link_states", "/mavros/statustext/recv",
]
EXPECTED = {"EKF2_GPS_CTRL": 7, "EKF2_EV_CTRL": 4,
            "EKF2_HGT_REF": 0, "EKF2_OF_CTRL": 0, "SDLOG_MODE": 2}
RESTORE_COMMAND = ('"$HOME/PX4-Autopilot/build/px4_sitl_default/bin/px4-param" '
                   'set EKF2_GPS_CTRL 7 fail')


def parse_listener(text):
    """Chi nhan mot instance; giu ca tuoi timestamp do PX4 in ra."""
    text = re.sub(r"\x1b\[[0-9;]*m", "", text)
    result = {}
    for key, value in re.findall(r"^\s+([a-z][a-z0-9_]*):\s*(.+)$", text, re.M):
        if key in result:
            raise ValueError("Listener tra ve nhieu instance: " + key)
        token = value.split(" (", 1)[0].strip()
        try:
            result[key] = ast.literal_eval(token)
        except (ValueError, SyntaxError):
            continue
        if key == "timestamp":
            age = re.search(r"\(([-+0-9.eE]+) seconds ago\)", value)
            if age:
                result["timestamp_age_s"] = float(age.group(1))
    return result


def check_snapshot(row, gps=None):
    """Kiem tra chinh EKF duoc selector chon, khong doc nham instance rong."""
    selector, flags, aid = row["selector"], row["flags"], row["ev_vel"]
    primary = selector.get("primary_instance")
    healthy = selector.get("healthy", [])
    if not isinstance(primary, int) or not 0 <= primary < len(healthy) or healthy[primary] is not True:
        raise RuntimeError("EKF duoc chon khong healthy")
    if aid.get("estimator_instance") != primary:
        raise RuntimeError("Khong khop instance selector va EV aid source")
    # PX4 v1.14.3 phat status_flags ~1 Hz khi khong co thay doi.
    for label, data, limit in [("selector", selector, 2.5), ("flags", flags, 1.5),
                               ("EV aid", aid, 0.8)]:
        age = data.get("timestamp_age_s", float("inf"))
        if not math.isfinite(age) or not -0.05 <= age <= limit:
            raise RuntimeError("Du lieu native da cu: " + label)
    required = {"cs_in_air": True, "cs_ev_vel": True, "cs_opt_flow": False,
                "cs_fake_pos": False, "cs_fake_hgt": False,
                "cs_inertial_dead_reckoning": False}
    for key, value in required.items():
        if flags.get(key) is not value:
            raise RuntimeError("Khong dat dieu kien EKF: " + key)
    if aid.get("fusion_enabled") is not True:
        raise RuntimeError("EV velocity fusion khong duoc bat")
    stamp, last = aid.get("timestamp", 0), aid.get("time_last_fuse", 0)
    if last <= 0 or not -200000 <= stamp - last <= 500000:
        raise RuntimeError("EV khong co lan hop nhat moi trong 0.5 giay PX4")
    if abs(stamp - flags.get("timestamp", 0)) > 2000000:
        raise RuntimeError("Flags va EV aid source khong cung khoang thoi gian")
    if gps is not None and flags.get("cs_gps") is not gps:
        raise RuntimeError("Trang thai hop nhat GPS khong dung giai doan")
    if gps is False:
        for key in ("cs_gps_hgt", "cs_gps_yaw"):
            if flags.get(key) is not False:
                raise RuntimeError("Van con nguon GPS dang hop nhat: " + key)


class Native:
    def __init__(self):
        directory = Path.home() / "PX4-Autopilot/build/px4_sitl_default/bin"
        self.listener, self.param = directory / "px4-listener", directory / "px4-param"
        for path in (self.listener, self.param):
            if not path.is_file():
                raise RuntimeError("Khong tim thay lenh SITL: " + str(path))

    def run(self, command):
        result = subprocess.run([str(x) for x in command], stdin=subprocess.DEVNULL,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, timeout=3, start_new_session=True)
        if result.returncode:
            raise RuntimeError("Lenh PX4 that bai: " + result.stdout[-1000:])
        return result.stdout

    def read_param(self, name):
        text = self.run([self.param, "show", "-q", name])
        values = re.findall(r"^\s*(-?\d+(?:\.\d+)?)\s*$", text, re.M)
        if len(values) != 1:
            raise RuntimeError("Khong doc duoc tham so truc tiep: " + name + "\n" + text)
        return float(values[0])

    def set_gps(self, value):
        if value not in (0, 5, 7):
            raise ValueError("Chi cho phep GPS_CTRL=0, 5 hoac 7")
        self.run([self.param, "set", "EKF2_GPS_CTRL", str(value), "fail"])
        if self.read_param("EKF2_GPS_CTRL") != value:
            raise RuntimeError("PX4 chua xac nhan GPS_CTRL=" + str(value))

    def sample(self):
        raw = {}
        raw["selector"] = self.run([self.listener, "estimator_selector_status", "-n", "1"])
        selector = parse_listener(raw["selector"])
        primary = selector.get("primary_instance")
        if not isinstance(primary, int) or not 0 <= primary <= 8:
            raise RuntimeError("Khong doc duoc primary_instance")
        for name, topic in [("flags", "estimator_status_flags"),
                            ("ev_vel", "estimator_aid_src_ev_vel")]:
            raw[name] = self.run([self.listener, topic, "-i", str(primary), "-n", "1"])
        after = parse_listener(self.run([self.listener, "estimator_selector_status", "-n", "1"]))
        if after.get("primary_instance") != primary:
            raise RuntimeError("EKF doi instance giua luc lay mau; dung thu")
        return {"selector": selector, "flags": parse_listener(raw["flags"]),
                "ev_vel": parse_listener(raw["ev_vel"]), "raw": raw,
                "gps_ctrl": self.read_param("EKF2_GPS_CTRL")}


class Live:
    def __init__(self):
        import rospy
        from gazebo_msgs.msg import LinkStates
        from mavros_msgs.msg import State, ExtendedState
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Range
        from std_msgs.msg import String
        self.ros, self.String = rospy, String
        self.lock, self.data, self.received = threading.RLock(), {}, {}
        self.reference, self.recorder = None, None
        self.last_ros, self.last_clock_wall = None, time.monotonic()
        self.stage = rospy.Publisher(PREFIX + "_stage", String, queue_size=5, latch=True)
        self.native = rospy.Publisher(PREFIX + "_native", String, queue_size=10, latch=True)
        for topic, typ, key in [
                ("/mavros/state", State, "state"),
                ("/mavros/extended_state", ExtendedState, "extended"),
                ("/uav_kiem_chung/status", String, "vision"),
                ("/mavros/odometry/out", Odometry, "odometry"),
                ("/mavros/px4flow/ground_distance", Range, "range"),
                ("/gazebo/link_states", LinkStates, "gt")]:
            rospy.Subscriber(topic, typ, lambda msg, k=key: self.receive(k, msg), queue_size=3)

    def receive(self, key, msg):
        if key == "vision":
            try:
                msg = json.loads(msg.data)
            except (ValueError, TypeError):
                return
        elif key == "gt":
            choices = [i for i, name in enumerate(msg.name)
                       if name.startswith("iris_opt_flow::") and name.endswith("::base_link")]
            if len(choices) != 1:
                return
            pos = msg.pose[choices[0]].position
            msg = [pos.x, pos.y, pos.z]
        with self.lock:
            self.data[key], self.received[key] = msg, time.monotonic()

    def check(self):
        now, wall = self.ros.Time.now().to_sec(), time.monotonic()
        if self.ros.is_shutdown() or now <= 0:
            raise RuntimeError("ROS dang dung hoac chua co dong ho mo phong")
        if self.last_ros is not None and now < self.last_ros - 0.000001:
            raise RuntimeError("Dong ho ROS quay lui; khong tiep tuc phep thu")
        if self.last_ros is None or now > self.last_ros:
            self.last_clock_wall = wall
        elif wall - self.last_clock_wall > 4:
            raise RuntimeError("Dong ho mo phong da dung")
        self.last_ros = now
        with self.lock:
            data = dict(self.data)
            for key in ("state", "extended", "vision", "odometry", "range", "gt"):
                limit = 6 if key in ("state", "extended") else 3
                if key not in data or wall - self.received.get(key, 0) > limit:
                    raise RuntimeError("Thieu/da cu kenh " + key)
        state, vision = data["state"], data["vision"]
        if not state.connected or not state.armed or state.mode != "AUTO.LOITER":
            raise RuntimeError("Can UAV dang armed, ket noi va o AUTO.LOITER (Hold)")
        if data["extended"].landed_state != 2:
            raise RuntimeError("UAV khong o trang thai dang bay")
        if (vision.get("status") != "OK" or vision.get("send_to_px4") is not True
                or vision.get("version") != "v2_vertical_fit"):
            raise RuntimeError("Can V2 OK va _send_to_px4:=true; khong doi tham so GPS")
        age = now - data["odometry"].header.stamp.to_sec()
        if not -0.05 <= age <= 0.5:
            raise RuntimeError("Odometry Python da cu/khac dong ho")
        distance = data["range"].range
        if not math.isfinite(distance) or not 0.8 <= distance <= 4.0:
            raise RuntimeError("Can range tu 0.8 den 4.0 m khi thu")
        xyz = data["gt"]
        if not all(math.isfinite(v) for v in xyz):
            raise RuntimeError("Gazebo position khong hop le")
        if self.reference is not None:
            xy = math.hypot(xyz[0] - self.reference[0], xyz[1] - self.reference[1])
            z = abs(xyz[2] - self.reference[2])
            if xy > 1.0 or z > 0.6:
                raise RuntimeError("Troi qua gioi han dung thu: ngang %.2fm, dung %.2fm" % (xy, z))
        if self.recorder is not None and self.recorder.poll() is not None:
            raise RuntimeError("Rosbag da dung som")
        return {"ros_time": now, "gt_xyz": xyz, "mode": state.mode,
                "armed": state.armed, "landed_state": data["extended"].landed_state,
                "vision_status": vision, "odometry_age_s": age}

    def precheck(self):
        import rosgraph
        from gazebo_msgs.srv import GetWorldProperties
        ros = self.ros
        if ros.get_param("/use_sim_time", False) is not True:
            raise RuntimeError("Can /use_sim_time=true cua Gazebo")
        ros.wait_for_service("/gazebo/get_world_properties", timeout=5)
        world = ros.ServiceProxy("/gazebo/get_world_properties", GetWorldProperties)()
        if not world.success or "iris_opt_flow" not in world.model_names:
            raise RuntimeError("Chi cho phep mo phong Gazebo iris_opt_flow")
        deadline = time.monotonic() + 10
        while len(self.data) < 6 and time.monotonic() < deadline:
            time.sleep(0.1)
        row = self.check()
        publishers, subscribers, _ = rosgraph.Master(ros.get_name()).getSystemState()
        pubs, subs = dict(publishers), dict(subscribers)
        odom_nodes, status_nodes = pubs.get("/mavros/odometry/out", []), pubs.get("/uav_kiem_chung/status", [])
        if len(odom_nodes) != 1 or odom_nodes != status_nodes or "/mavros" not in subs.get("/mavros/odometry/out", []):
            raise RuntimeError("Can duy nhat mot node V2 phat ca status va odometry/out; MAVROS phai dang nhan")
        return row


def execute_outage(ops, journal):
    """ops gom capture/set_gps/restore/wait. Khoi phuc ke ca set=0 bi timeout."""
    touched = False
    try:
        start = ops.capture("GPS_ON", True)["ros_time"]
        while ops.capture("GPS_ON", True)["ros_time"] - start < 3.0:
            ops.wait()
        touched = True
        journal["gps_change_attempted"] = True
        journal["gps_disable_sequence"] = [7, 5, 0, 7]
        # PX4 v1.14.3 tra ve som khoi controlGpsFusion khi CTRL=0.
        # Neu gps_data_ready dang False, gps_hgt co the chua duoc cap nhat
        # trong khi GPS buffer van nhan du lieu. Tat rieng bit height truoc.
        ops.set_gps(5)
        transition_wall = time.monotonic()
        while True:
            row = ops.capture("WAIT_GPS_HEIGHT_OFF", True)
            if row["flags"].get("cs_baro_hgt") is not True:
                raise RuntimeError("Barometer height fusion khong hoat dong; khoi phuc GPS")
            if row["flags"].get("cs_gps_hgt") is False:
                journal["gps_height_off_ros"] = row["ros_time"]
                break
            if time.monotonic() - transition_wall > 30:
                raise RuntimeError("PX4 chua dung GPS height; khoi phuc GPS")
            ops.wait()
        ops.set_gps(0)
        transition_wall = time.monotonic()
        while True:
            row = ops.capture("WAIT_GPS_OFF", None)
            if all(row["flags"].get(k) is False for k in ("cs_gps", "cs_gps_hgt", "cs_gps_yaw")):
                check_snapshot(row, False)
                break
            if time.monotonic() - transition_wall > 30:
                raise RuntimeError("PX4 chua dung hop nhat GPS sau khi dat CTRL=0")
            ops.wait()
        ops.reference(row["gt_xyz"])
        start = row["ros_time"]
        journal["gps_off_start_ros"] = start
        while True:
            row = ops.capture("GPS_OFF", False)
            journal["gps_off_seconds_sampled"] = row["ros_time"] - start
            if row["ros_time"] - start >= 30.0:
                journal["interval_completed"] = True
                break
            ops.wait()
    finally:
        if touched:
            journal["gps_restored"] = ops.restore()


class Operations:
    def __init__(self, live, native, journal, trace):
        self.live, self.native, self.journal, self.trace = live, native, journal, trace
        self.start_wall, self.last_print = time.monotonic(), -10.0

    def capture(self, phase, gps):
        if time.monotonic() - self.start_wall > 240:
            raise RuntimeError("Phep thu qua 4 phut thoi gian thuc; dung va khoi phuc GPS")
        self.live.check()
        row = self.native.sample()
        row.update(self.live.check(), phase=phase)
        # Luu mau LOI truoc khi danh gia, de khong che mat lan mat fusion.
        self.trace.write(json.dumps(row, ensure_ascii=False) + "\n")
        self.trace.flush()
        self.journal["samples"].append({key: value for key, value in row.items() if key != "raw"})
        self.live.native.publish(self.live.String(data=json.dumps(row)))
        self.live.stage.publish(self.live.String(data=json.dumps({"phase": phase, "ros_time": row["ros_time"]})))
        expected_ctrl = 7 if phase == "GPS_ON" else (5 if phase == "WAIT_GPS_HEIGHT_OFF" else 0)
        if row["gps_ctrl"] != expected_ctrl:
            raise RuntimeError("GPS_CTRL khac gia tri dang thu; co thay doi tu nguon khac")
        check_snapshot(row, gps)
        if time.monotonic() - self.last_print > 5:
            self.last_print = time.monotonic()
            print("%s | GPS fusion=%s | GPS height=%s | EV velocity=%s | last fuse %.3fs" %
                  (phase, row["flags"]["cs_gps"], row["flags"].get("cs_gps_hgt"), row["flags"]["cs_ev_vel"],
                   (row["ev_vel"]["timestamp"] - row["ev_vel"]["time_last_fuse"]) / 1e6), flush=True)
        return row

    def reference(self, xyz):
        self.live.reference = list(xyz)

    def set_gps(self, value):
        print("DAT EKF2_GPS_CTRL =", value, flush=True)
        self.native.set_gps(value)

    def wait(self):
        time.sleep(0.35)

    def restore(self):
        # Ctrl+C lan dau da vao finally; khong cho lan thu hai cat ngang khoi phuc.
        old_handlers = {sig: signal.signal(sig, signal.SIG_IGN)
                        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        try:
            for attempt in range(3):
                try:
                    self.native.set_gps(7)
                    print("DA KHOI PHUC VA DOC LAI GPS_CTRL=7.", flush=True)
                    return True
                except Exception as exc:
                    print("Thu khoi phuc GPS lan %s: %s" % (attempt + 1, exc), flush=True)
            print("CHUA XAC NHAN KHOI PHUC GPS. Chay ngay trong Terminal Ubuntu:\n" + RESTORE_COMMAND, flush=True)
            return False
        finally:
            for sig, handler in old_handlers.items():
                signal.signal(sig, handler)


def close_recorder(process):
    if process is None or process.poll() is not None:
        return
    old_handlers = {sig: signal.signal(sig, signal.SIG_IGN)
                    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            return
        print("Dang dong rosbag; cho ghi xong chi muc...", flush=True)
        while process.poll() is None:
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                print("Rosbag van dang dong tep...", flush=True)
    finally:
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)


def drift_summary(samples):
    rows = [row for row in samples if row.get("phase") == "GPS_OFF"]
    if not rows:
        return {}
    origin = rows[0]["gt_xyz"]
    xy = [math.hypot(row["gt_xyz"][0] - origin[0], row["gt_xyz"][1] - origin[1]) for row in rows]
    z = [abs(row["gt_xyz"][2] - origin[2]) for row in rows]
    times = [row["ros_time"] for row in rows]
    return {"reference": "Gazebo displacement from first GPS_OFF sample; not ATE/RPE",
            "samples": len(rows), "xy_max_m": max(xy), "z_max_m": max(z),
            "xy_rms_m": math.sqrt(sum(v*v for v in xy) / len(xy)),
            "max_native_sampling_gap_ros_s": max([b-a for a, b in zip(times, times[1:])] or [0]),
            "ev_fused_true_samples": sum(row["ev_vel"].get("fused") is True for row in rows),
            "ev_innovation_rejected_samples": sum(row["ev_vel"].get("innovation_rejected") is True for row in rows)}


def main():
    if os.name != "posix":
        print("Chay tep nay trong Ubuntu, khong chay tren Windows.")
        return 2
    def stop_signal(number, frame):
        raise KeyboardInterrupt("Nhan tin hieu dung %s" % number)
    # Dong Terminal / gui SIGTERM cung di qua finally de khoi phuc GPS.
    signal.signal(signal.SIGTERM, stop_signal)
    signal.signal(signal.SIGHUP, stop_signal)
    try:
        check = subprocess.run(["rosnode", "list"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True, timeout=6)
        if check.returncode:
            raise RuntimeError(check.stdout)
        if any(name in check.stdout.splitlines() for name in ("/thu_ngat_gps_30s", "/thu_chuyen_dong_nho")):
            raise RuntimeError("Van con mot luot thu dang chay; cho luot cu ket thuc")
        native = Native()
        before = {name: native.read_param(name) for name in EXPECTED}
        if before != EXPECTED:
            raise RuntimeError("Cau hinh chua dung. Hien tai: " + json.dumps(before) + "; can: " + json.dumps(EXPECTED))
    except Exception as exc:
        print("CHUA DOI GPS:", exc)
        print("Neu chua source ROS: source /opt/ros/noetic/setup.bash")
        return 2
    import rospy
    rospy.init_node("thu_ngat_gps_30s", disable_signals=True)
    directory = Path(__file__).resolve().parent
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    bag = directory / ("thu_ngat_gps_" + stamp + ".bag")
    result_path = bag.with_suffix(".json")
    trace_path = directory / (bag.stem + "_native.jsonl")
    journal = {"schema": 1, "scope": "30s GPS fusion outage after GPS-assisted start",
               "flight_started_with_gps": True, "gps_sensor_absence_proven": False,
               "full_flight_without_gps_proven": False, "before": before,
               "interval_completed": False, "gps_change_attempted": False,
               "gps_restored": None, "samples": [], "bag": str(bag), "native_trace": str(trace_path)}
    live, recorder = None, None
    try:
        live = Live()
        live.precheck()
        snapshot = native.sample()
        check_snapshot(snapshot, True)
        if snapshot["ev_vel"].get("fused") is not True or snapshot["ev_vel"].get("innovation_rejected") is not False:
            raise RuntimeError("Mau EV truoc thu chua fused=True va innovation_rejected=False; giu GPS va thu lai")
        result_path.write_text(json.dumps(journal, indent=2), encoding="utf-8")
        print("TEP GHI:", bag, flush=True)
        recorder = subprocess.Popen(["rosbag", "record", "-q", "-O", str(bag), *TOPICS], start_new_session=True)
        live.recorder = recorder
        deadline = time.monotonic() + 12
        while not Path(str(bag) + ".active").exists():
            if recorder.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("Chua mo duoc tep rosbag")
            time.sleep(0.1)
        time.sleep(1.0)
        print("BAT DAU: giu AUTO.LOITER, thu 30 giay MO PHONG. Khong dong Terminal PX4/V2.", flush=True)
        with trace_path.open("x", encoding="utf-8") as trace:
            execute_outage(Operations(live, native, journal, trace), journal)
        if journal["gps_restored"]:
            # Ghi them bang chung GPS tro lai, khong dieu khien phuong tien.
            recovery_deadline = time.monotonic() + 15
            while time.monotonic() < recovery_deadline:
                recovered = native.sample()
                if recovered["flags"].get("cs_gps") is True:
                    journal["gps_fusion_resumed"] = recovered
                    live.native.publish(live.String(data=json.dumps(dict(recovered, phase="GPS_RESTORED"))))
                    print("GPS FUSION DA BAT LAI (cs_gps=True).", flush=True)
                    break
                time.sleep(0.35)
    except (Exception, KeyboardInterrupt) as exc:
        journal["error"] = str(exc) or "Nguoi dung nhan Ctrl+C"
        print("DUNG THU:", journal["error"], flush=True)
    finally:
        # execute_outage da khoi phuc GPS truoc khi dong recorder.
        close_recorder(recorder)
        journal["drift_evaluation"] = drift_summary(journal["samples"])
        journal["bag_closed"] = bag.is_file()
        journal["sampled_interval_passed"] = bool(journal["interval_completed"]
                                                and journal["gps_restored"] and journal["bag_closed"]
                                                and not journal.get("error"))
        result_path.write_text(json.dumps(journal, ensure_ascii=False, indent=2), encoding="utf-8")
        rospy.signal_shutdown("Da ket thuc phep thu")
    print("\nKET QUA: %s | %.3f giay ROS duoc kiem tra" %
          ("DAT PHEP THU KHOANG NGAT GPS" if journal["sampled_interval_passed"] else "CHUA DAT",
           journal.get("gps_off_seconds_sampled", 0.0)))
    drift = journal["drift_evaluation"]
    if drift:
        print("Do troi Gazebo so voi dau khoang: ngang toi da %.3fm; dung toi da %.3fm" %
              (drift["xy_max_m"], drift["z_max_m"]))
        print("So mau native: %s; khoang cach mau lon nhat %.3fs ROS" %
              (drift["samples"], drift["max_native_sampling_gap_ros_s"]))
    print("GPS_CTRL da khoi phuc:", journal["gps_restored"] if journal["gps_change_attempted"] else "Chua thay doi GPS")
    print("TEP KET QUA:", result_path)
    print("BANG CHUNG NATIVE:", trace_path)
    print("ROSBAG:", bag)
    print("Day la thu ngat GPS SAU khoi dau co GPS. Chua chung minh cat canh-ha canh hoan toan khong GPS.")
    print("Native duoc lay mau dinh ky; can doi chieu ULog de ket luan fusion lien tuc giua cac mau.")
    return 0 if journal["sampled_interval_passed"] else 2


if __name__ == "__main__":
    sys.exit(main())
