#!/usr/bin/env python3
"""Thu thap thong tin ROS/PX4; khong doi tham so, khong arm, khong ra lenh bay.

Chay trong Ubuntu sau khi source ROS: python3 thu_thap_cau_hinh.py
Thu vien: chi thu vien chuan Python 3.8+. Moi lan chay tao thu muc moi.
"""
import argparse
import concurrent.futures
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time


def execute(argv, timeout=8):
    start = time.monotonic()
    try:
        proc = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                start_new_session=(os.name == "posix"))
    except OSError as exc:
        return {"command": argv, "returncode": None, "error": str(exc)}
    expired = False
    try:
        raw, _ = proc.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        expired = True
        if os.name == "posix":
            os.killpg(proc.pid, signal.SIGTERM)
        else:
            proc.terminate()
        try:
            raw, _ = proc.communicate(timeout=2)
        except subprocess.TimeoutExpired:
            if os.name == "posix":
                os.killpg(proc.pid, signal.SIGKILL)
            else:
                proc.kill()
            raw, _ = proc.communicate()
    return {"command": argv, "returncode": proc.returncode, "timeout": expired,
            "wall_seconds": round(time.monotonic() - start, 3),
            "text": raw.decode("utf-8", errors="replace")[:250000]}


def collect(output):
    output.mkdir(parents=True, exist_ok=False)
    home = Path.home()
    commands = {
        "00_thoi_gian_may": (["date", "--iso-8601=seconds"], 5),
        "01_dung_luong": (["df", "-h", "/"], 5),
        "02_px4_phien_ban": (["git", "-C", str(home / "PX4-Autopilot"),
                               "describe", "--tags", "--always", "--dirty"], 8),
        "03_px4_commit": (["git", "-C", str(home / "PX4-Autopilot"), "rev-parse", "HEAD"], 8),
        "04_mavros_phien_ban": (["rosversion", "mavros"], 8),
        "05_mavros_duong_dan": (["rospack", "find", "mavros"], 8),
        "06_gazebo_package": (["rospack", "find", "mavlink_sitl_gazebo"], 8),
        "07_topics": (["rostopic", "list"], 8),
        "08_nodes": (["rosnode", "list"], 8),
        "09_use_sim_time": (["rosparam", "get", "/use_sim_time"], 8),
        "10_mavros_cau_hinh": (["rosparam", "get", "/mavros"], 8),
        "11_trang_thai": (["rostopic", "echo", "-n", "1", "/mavros/state"], 8),
        "12_anh_thong_so": (["rostopic", "echo", "-n", "1", "--noarr",
                              "/downward_cam/camera/image"], 8),
        "13_camera_hieu_chuan": (["rostopic", "echo", "-n", "1",
                                   "/downward_cam/camera/camera_info"], 8),
        "14_do_cao": (["rostopic", "echo", "-n", "1", "/mavros/altitude"], 8),
        "15_imu": (["rostopic", "echo", "-n", "1", "/mavros/imu/data"], 8),
        "16_vi_tri_cuc_bo": (["rostopic", "echo", "-n", "1", "/mavros/local_position/pose"], 8),
        "17_rel_alt": (["rostopic", "echo", "-n", "1", "/mavros/global_position/rel_alt"], 8),
        "18_kenh_cu": (["rostopic", "info", "/mavros/vision_speed/speed_twist"], 8),
        "19_kenh_odometry": (["rostopic", "info", "/mavros/odometry/out"], 8),
        "20_kenh_cam_bien_khoang_cach": (["rostopic", "find", "sensor_msgs/Range"], 8),
        "21_tan_so_anh": (["rostopic", "hz", "/downward_cam/camera/image"], 10),
        "22_dong_bo_thoi_gian": (["rostopic", "echo", "-n", "1", "/mavros/timesync_status"], 8),
        "23_tf_odom": (["rosrun", "tf", "tf_echo", "odom", "odom_ned"], 5),
        "24_tf_than": (["rosrun", "tf", "tf_echo", "base_link", "base_link_frd"], 5),
    }
    parameters = ["EKF2_GPS_CTRL", "EKF2_EV_CTRL", "EKF2_OF_CTRL", "EKF2_HGT_REF",
                  "EKF2_BARO_CTRL", "EKF2_RNG_CTRL", "EKF2_EV_NOISE_MD", "EKF2_EVV_NOISE",
                  "EKF2_EV_DELAY", "EKF2_EV_QMIN", "EKF2_EV_POS_X", "EKF2_EV_POS_Y",
                  "EKF2_EV_POS_Z", "SYS_HAS_NUM_GPS", "SDLOG_MODE", "SDLOG_PROFILE"]
    for name in parameters:
        commands["param_" + name] = (["rosservice", "call", "/mavros/param/get",
                                       "{param_id: '" + name + "'}"], 8)
    results = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
        futures = {pool.submit(execute, argv, timeout): name
                   for name, (argv, timeout) in commands.items()}
        for future in concurrent.futures.as_completed(futures):
            name = futures[future]
            results[name] = future.result()
            (output / (name + ".txt")).write_text(results[name].get("text", results[name].get("error", "")),
                                                  encoding="utf-8")
            print(name + ": " + ("da thu thap" if results[name].get("returncode") == 0
                                  else "xem tep ket qua"), flush=True)
    range_topics = results["20_kenh_cam_bien_khoang_cach"].get("text", "").splitlines()
    for index, topic in enumerate(t for t in range_topics if re.fullmatch(r"/[A-Za-z0-9_/]+", t)):
        if index >= 8:
            break
        result = execute(["rostopic", "echo", "-n", "1", topic], 5)
        name = "range_" + topic.strip("/").replace("/", "_")
        results[name] = result
        (output / (name + ".txt")).write_text(result.get("text", ""), encoding="utf-8")
    source = home / "catkin_ws/scripts/camera_viewer.py"
    snapshots = []
    if source.is_file():
        target = output / "camera_viewer_ban_goc.py"
        shutil.copy2(str(source), str(target))
        snapshots.append({"source": str(source), "copy": target.name,
                          "sha256": hashlib.sha256(target.read_bytes()).hexdigest()})
    manifest = {"created_local": datetime.datetime.now().astimezone().isoformat(),
                "python": sys.version, "host": os.uname().nodename if hasattr(os, "uname") else os.name,
                "purpose": "Read-only preflight; no parameter writes or flight commands",
                "commands": results, "source_snapshots": snapshots,
                "important": ["A timeout on rostopic hz/tf_echo is expected; inspect captured output.",
                              "A configured parameter is not evidence of actual EKF2 fusion.",
                              "ROS simulated-time rates are not necessarily wall-clock frame rates."]}
    (output / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print("\nTHU MUC KET QUA: " + str(output.resolve()))
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if os.name != "posix" or not shutil.which("rostopic"):
        parser.error("Chay trong Ubuntu, sau lenh: source /opt/ros/noetic/setup.bash")
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    output = args.output or Path.home() / "uav_kiem_chung" / ("preflight_" + stamp)
    collect(output.expanduser())


if __name__ == "__main__":
    main()
