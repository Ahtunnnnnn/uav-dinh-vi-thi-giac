#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Record a manually flown GPS-free SITL flight, starting on the ground.

No parameter writes, arm/mode/takeoff commands, or control setpoints.
Requires the verified profile and camera_velocity_check_sync.py already running.
Automatically closes the bag after observing flight, landing and disarming.
This recorder never declares a GPS-free flight PASS: ULog must be assessed later.
"""
import datetime
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
import time


PREFIX = "/uav_kiem_chung/full_flight"
TOPICS = ["/clock", "/tf", "/tf_static", "/mavros/state", "/mavros/extended_state",
          "/mavros/imu/data", "/mavros/local_position/pose",
          "/mavros/local_position/velocity_body", "/mavros/px4flow/ground_distance",
          "/mavros/odometry/out", "/mavros/timesync_status", "/mavros/statustext/recv",
          "/downward_cam/camera/image", "/downward_cam/camera/camera_info",
          "/gazebo/link_states", "/uav_kiem_chung/status", PREFIX + "_sample"]


def finite(value):
    return float(value) if math.isfinite(float(value)) else None


class FlightProgress:
    """ROS observations mark phases only; they do not prove EKF continuity."""
    def __init__(self):
        self.arm_ros = self.takeoff_ros = self.landed_ros = self.disarm_ros = None
        self.last_ros = None

    def update(self, row):
        now, armed, landed = row["ros_time"], row["armed"], row["landed_state"]
        if self.last_ros is not None and now < self.last_ros:
            raise ValueError("Dong ho ROS quay lui; lan ghi nay khong hop le")
        if self.last_ros is None and (armed or landed != 1):
            raise ValueError("Phai bat ghi khi disarmed va landed_state=1")
        self.last_ros = now
        if armed and self.arm_ros is None:
            self.arm_ros = now
        if armed and landed == 2 and self.arm_ros is not None and self.takeoff_ros is None:
            self.takeoff_ros = now
        if self.takeoff_ros is not None and landed == 1:
            if self.landed_ros is None:
                self.landed_ros = now
            if not armed and self.disarm_ros is None:
                self.disarm_ros = now
        # Require two ROS seconds of sustained landed/disarmed observations.
        if self.disarm_ros is not None and (armed or landed != 1):
            self.disarm_ros = None
        if self.disarm_ros is not None:
            return "LANDED_DISARMED", now - self.disarm_ros >= 2.0
        if self.takeoff_ros is not None:
            return ("LANDING" if landed == 4 else "AIRBORNE"), False
        return ("ARMED_ON_GROUND" if armed else "GROUND_RECORDING"), False

    def summary(self):
        return dict(arm_ros=self.arm_ros, takeoff_ros=self.takeoff_ros,
                    landed_ros=self.landed_ros, disarm_ros=self.disarm_ros)


def position_ready(row, snapshot):
    """Pilot guidance from sampled data, not automatic mode switching."""
    if not snapshot or row["ros_time"] - snapshot.get("ros_time", -100) > 0.8:
        return False
    flag, aid, local = (snapshot.get(k, {}) for k in ("flags", "ev_vel", "local_position"))
    vision = row.get("vision", {})
    distance, age = row.get("range_m"), row.get("odometry_age_ros_s")
    if (not row.get("armed") or row.get("landed_state") != 2 or
            distance is None or not 0.8 <= distance <= 4 or
            age is None or not -0.05 <= age <= 0.5 or
            vision.get("status") != "OK" or vision.get("send_to_px4") is not True):
        return False
    if any(flag.get(k) is not False for k in
           ("cs_gps", "cs_gps_hgt", "cs_gps_yaw", "cs_opt_flow", "cs_fake_pos", "cs_fake_hgt")):
        return False
    if (flag.get("cs_ev_vel") is not True or local.get("xy_valid") is not True or
            local.get("v_xy_valid") is not True or local.get("z_valid") is not True or
            aid.get("fusion_enabled") is not True or aid.get("fused") is not True or
            aid.get("innovation_rejected") is not False):
        return False
    last, stamp = aid.get("time_last_fuse", 0), aid.get("timestamp", 0)
    return last > 0 and -200000 <= stamp - last <= 500000 and snapshot.get("gps_ctrl") == 0


class Live:
    def __init__(self, ros):
        from mavros_msgs.msg import State, ExtendedState
        from sensor_msgs.msg import Range
        from nav_msgs.msg import Odometry
        from gazebo_msgs.msg import LinkStates
        from std_msgs.msg import String
        self.ros, self.lock, self.data = ros, threading.Lock(), {}
        self.String = String
        self.pub = ros.Publisher(PREFIX + "_sample", String, queue_size=10, latch=True)
        for topic, typ, key in [("/mavros/state", State, "state"),
                                ("/mavros/extended_state", ExtendedState, "extended"),
                                ("/uav_kiem_chung/status", String, "vision"),
                                ("/mavros/px4flow/ground_distance", Range, "range"),
                                ("/mavros/odometry/out", Odometry, "odometry"),
                                ("/gazebo/link_states", LinkStates, "gt")]:
            ros.Subscriber(topic, typ, lambda m, k=key: self.receive(k, m), queue_size=3)

    def receive(self, key, msg):
        if key == "vision":
            try:
                msg = json.loads(msg.data)
            except ValueError:
                return
        elif key == "gt":
            choices = [i for i, name in enumerate(msg.name)
                       if name.startswith("iris_opt_flow::") and name.endswith("::base_link")]
            if len(choices) != 1:
                return
            p = msg.pose[choices[0]].position
            msg = [finite(p.x), finite(p.y), finite(p.z)]
        with self.lock:
            self.data[key] = (msg, time.monotonic())

    def row(self):
        now, wall = self.ros.Time.now().to_sec(), time.monotonic()
        with self.lock:
            entries = dict(self.data)

        def get(key, limit):
            msg, received = entries.get(key, (None, -100))
            return msg if wall - received <= limit else None

        state, extended = get("state", 6), get("extended", 6)
        if not state or not extended or not state.connected or now <= 0:
            raise ValueError("Thieu trang thai MAVROS moi/dong ho ROS")
        distance, odom = get("range", 3), get("odometry", 3)
        return dict(ros_time=now, armed=bool(state.armed), mode=state.mode,
                    landed_state=int(extended.landed_state), vision=get("vision", 4) or {},
                    range_m=finite(distance.range) if distance else None,
                    range_source=self.ros.resolve_name("/mavros/px4flow/ground_distance"),
                    range_age_ros_s=finite(now-distance.header.stamp.to_sec()) if distance else None,
                    odometry_age_ros_s=finite(now - odom.header.stamp.to_sec()) if odom else None,
                    gt_xyz=get("gt", 3))

    def check_camera(self):
        import rosgraph
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            try:
                row = self.row()
                vision = row["vision"]
                if vision.get("send_to_px4") is True and vision.get("version") == "v2_vertical_fit":
                    break  # A range/feature warning on the ground is allowed.
            except ValueError:
                pass
            time.sleep(0.1)
        else:
            raise ValueError("Chay camera_velocity_check_sync.py _send_to_px4:=true truoc khi ghi")
        row = self.row()
        age = row.get("range_age_ros_s")
        if row.get("range_m") is None or age is None or not -0.05 <= age <= 0.15:
            raise ValueError("Range chua moi ngay tren mat dat. Chay kiem_tra_range_khong_gps.py truoc; chua arm.")
        pubs, subs, _ = rosgraph.Master(self.ros.get_name()).getSystemState()
        pubs, subs = dict(pubs), dict(subs)
        a, b = pubs.get("/mavros/odometry/out", []), pubs.get("/uav_kiem_chung/status", [])
        if len(a) != 1 or a != b or "/mavros" not in subs.get("/mavros/odometry/out", []):
            raise ValueError("Can mot node camera duy nhat phat status+odometry/out va MAVROS nhan")


def native_snapshot(native, prep, ros_time):
    selector, raw_selector = native.topic("estimator_selector_status")
    prep.require_fresh_native(selector, "selector", 2.5)
    primary = selector.get("primary_instance")
    healthy = selector.get("healthy", [])
    if not isinstance(primary, int) or not 0 <= primary < len(healthy) or healthy[primary] is not True:
        raise ValueError("EKF duoc chon chua healthy")
    flags, raw_flags = native.topic("estimator_status_flags", primary)
    prep.require_fresh_native(flags, "flags", 1.5)
    result = dict(ros_time=ros_time, selector=selector, flags=flags,
                  gps_ctrl=native.read("EKF2_GPS_CTRL"),
                  raw=dict(selector=raw_selector, flags=raw_flags))
    if flags.get("cs_ev_vel") is True:
        aid, raw_aid = native.topic("estimator_aid_src_ev_vel", primary)
        prep.require_fresh_native(aid, "EV aid", 0.8)
        if aid.get("estimator_instance") != primary:
            raise ValueError("EV aid khong khop EKF duoc chon")
        local, raw_local = native.topic("vehicle_local_position")
        prep.require_fresh_native(local, "local position", 0.5)
        result.update(ev_vel=aid, local_position=local)
        result["raw"].update(ev_vel=raw_aid, local_position=raw_local)
    after, _ = native.topic("estimator_selector_status")
    if after.get("primary_instance") != primary:
        raise ValueError("EKF doi instance giua mau; khong dung mau nay de bao san sang")
    return result


def close_bag(process):
    if process is None or process.poll() is not None:
        return
    old = {s: signal.signal(s, signal.SIG_IGN) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            return
        print("Dang dong rosbag, cho ghi xong chi muc...", flush=True)
        while process.poll() is None:
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                print("Rosbag van dang dong tep...", flush=True)
    finally:
        for s, handler in old.items():
            signal.signal(s, handler)


def main():
    if not sys.platform.startswith("linux"):
        print("Chay tep nay trong Ubuntu")
        return 2
    # Use the real lidar publication, independent of optical-flow validity.
    sys.argv.append("/mavros/px4flow/ground_distance:=/mavros/distance_sensor/lidar_down")
    import fcntl
    folder = Path.home() / "uav_kiem_chung"
    sys.path.insert(0, str(folder))
    import chuan_bi_khong_gps as prep
    from kiem_tra_ulog_ev import find_ulog
    import rospy as ros
    lock = (folder / ".ghi_chuyen_khong_gps.lock").open("a")
    try:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print("Da co mot bo ghi toan chuyen dang chay")
        return 2
    def stop_signal(number, frame):
        raise KeyboardInterrupt()
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop_signal)
    ros.init_node("ghi_chuyen_khong_gps", disable_signals=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    base = folder / ("toan_chuyen_khong_gps_" + stamp)
    bag, trace_path, result_path = (base.with_suffix(ext) for ext in (".bag", ".jsonl", ".json"))
    progress, process, finished = FlightProgress(), None, False
    journal = dict(schema="uav-gps-free-full-flight-recording-v1", bag=str(bag),
                   trace=str(trace_path), full_flight_proven=False,
                   controls="manual QGC; this recorder sends no flight commands or parameter writes",
                   gt_usage="evaluation only; no GT measurement/control publications")
    try:
        repo = Path.home() / "PX4-Autopilot"
        native = prep.Native(repo)
        server = prep.running_server(repo)
        ground = prep.Ground()
        journal["ground_check"] = prep.verify(native, ground, folder / "khong_gps_tu_khoi_dong", server)
        ulog, method = find_ulog()
        if "mtime" in method:
            raise ValueError("Chua lien ket duoc ULog voi logger dang chay")
        with ulog.open("rb") as stream:
            if stream.read(7) != b"ULog\x01\x125":
                raise ValueError("ULog chua ghi header; cho PX4 logger ghi xong roi chay lai")
        journal.update(ulog=str(ulog), ulog_locator=method, ulog_size_start=ulog.stat().st_size)
        free = shutil.disk_usage(folder).free
        print("DIA TRONG: %.2f GiB" % (free / 2**30), flush=True)
        if free < 1.5 * 2**30:
            raise ValueError("Can toi thieu 1.5 GiB trong de ghi; chua arm/cat canh")
        live = Live(ros)
        live.check_camera()
        progress.update(live.row())
        ground.check()
        print("TEP GHI:", bag, flush=True)
        record_topics = list(dict.fromkeys(ros.resolve_name(t) for t in TOPICS))
        journal["recorded_topics"] = record_topics
        journal["range_source"] = ros.resolve_name("/mavros/px4flow/ground_distance")
        process = subprocess.Popen(["rosbag", "record", "-q", "-O", str(bag), *record_topics],
                                   start_new_session=True)
        deadline = time.monotonic() + 12
        while not Path(str(bag) + ".active").is_file():
            if process.poll() is not None or time.monotonic() > deadline:
                raise ValueError("Rosbag chua mo duoc tep")
            time.sleep(0.1)
        time.sleep(1)
        ground.check()
        journal["recording_start_ros"] = ros.Time.now().to_sec()
        prep.save_json(result_path, journal, exclusive=True)
        print("DA BAT DAU GHI TOAN CHUYEN. Dang cho ban dieu khien QGC.", flush=True)
        print("Giu Terminal PX4, camera va bo ghi nay dang chay.", flush=True)
        snapshot, next_native, next_print = None, 0.0, 0.0
        with trace_path.open("x", encoding="utf-8") as trace:
            while not ros.is_shutdown():
                if process.poll() is not None:
                    raise ValueError("Rosbag da dung som; file nay chua du bang chung toan chuyen")
                row, wall = live.row(), time.monotonic()
                if wall >= next_native:
                    try:
                        snapshot = native_snapshot(native, prep, row["ros_time"])
                        row["native"] = snapshot
                    except Exception as exc:
                        snapshot = None
                        row["native_error"] = str(exc)
                    next_native = time.monotonic() + 0.4
                phase, finished = progress.update(row)
                ready = position_ready(row, snapshot)
                row.update(phase=phase, sampled_position_ready=ready)
                text = json.dumps(row, ensure_ascii=False, allow_nan=False)
                trace.write(text + "\n")
                trace.flush()
                live.pub.publish(live.String(data=text))
                if wall >= next_print:
                    flag = (snapshot or {}).get("flags", {})
                    print("%s | mode=%s | range=%s | GPS_CTRL=%s | EV=%s | Position_ready=%s" %
                          (phase, row["mode"], round(row["range_m"], 2) if row["range_m"] is not None else "?",
                           (snapshot or {}).get("gps_ctrl", "?"), flag.get("cs_ev_vel", "?"), ready), flush=True)
                    if row.get("native_error"):
                        print("CANH BAO NATIVE:", row["native_error"], flush=True)
                    if snapshot and (snapshot["gps_ctrl"] != 0 or any(
                            flag.get(k) is not False for k in ("cs_gps", "cs_gps_hgt", "cs_gps_yaw"))):
                        print("GPS KHONG CON TAT. Luot nay khong du dieu kien; ha canh bang QGC.", flush=True)
                    next_print = wall + 1.5
                if finished:
                    print("DA GHI NHAN BAY, HA CANH VA DISARM. Dang ket thuc ghi...", flush=True)
                    break
                time.sleep(0.12)
        journal["ros_observed_full_flight"] = finished
        journal["gps_check_after"] = prep.check_gps_absence(native)[0]
        journal["gps_ctrl_after"] = native.read("EKF2_GPS_CTRL")
    except (Exception, KeyboardInterrupt) as exc:
        journal["error"] = str(exc) or "Nguoi dung dung ghi bang Ctrl+C"
        print("DUNG GHI:", journal["error"], flush=True)
    finally:
        close_bag(process)
        journal.update(progress=progress.summary(), bag_closed=bag.is_file(),
                       ros_observed_full_flight=finished,
                       status="RECORDED_REQUIRES_ULOG_ASSESSMENT" if finished and bag.is_file()
                       and not journal.get("error") else "INCOMPLETE_RECORDING")
        prep.save_json(result_path, journal)
        ros.signal_shutdown("Recording finished")
        lock.close()
    print("KET QUA GHI:", journal["status"])
    print("TEP KET QUA:", result_path)
    print("ULOG:", journal.get("ulog", "chua xac dinh"))
    print("CHUA KET LUAN BAY DAT; can doi chieu ULog tu khoi dong den sau ha canh.")
    return 0 if journal["status"] == "RECORDED_REQUIRES_ULOG_ASSESSMENT" else 2


if __name__ == "__main__":
    sys.exit(main())
