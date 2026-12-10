#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Tao launch rieng dung chung dong ho Gazebo/PX4 SITL voi MAVROS 1.20.1.

python3 sua_dong_ho_sitl.py          # Tao file khi da ha canh, disarmed.
python3 sua_dong_ho_sitl.py --check  # Kiem tra 10 giay ROS sau khi mo lai.

Chi doc trang thai PX4; khong doi tham so FCU, khong arm, khong cat canh.
Chi ghi cac ban sao launch va script mo lai trong thu muc cua tep nay.
Khong sua /opt/ros, khong sua launch goc trong PX4-Autopilot.
PASSTHROUGH chi duoc dung khi native HRT va /clock da duoc kiem tra trung nhau.
"""
import argparse
import datetime
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET


OVERRIDES = [
    ("time/timesync_mode", "str", "PASSTHROUGH"),
    ("conn/timesync_rate", "double", "0.0"),
    ("time/publish_sim_time", "bool", "false"),
]


def make_launches(px4_text, node_text, node_path):
    root, child = ET.fromstring(px4_text), ET.fromstring(node_text)
    includes = [element for element in root.findall("include")
                if element.get("file") == "$(find mavros)/launch/px4.launch"]
    nodes = [element for element in child.findall("node") if element.get("name") == "mavros"]
    if len(includes) != 1 or len(nodes) != 1:
        raise RuntimeError("Launch goc khac cau truc da kiem tra; chua tao ban sua")
    node = nodes[0]
    if node.get("pkg") != "mavros" or node.get("type") != "mavros_node":
        raise RuntimeError("Khong dung node MAVROS da kiem tra")
    # Them sau cac rosparam load: cac gia tri nay thay the cau hinh MAVLINK mac dinh.
    for name, typ, value in OVERRIDES:
        ET.SubElement(node, "param", name=name, type=typ, value=value)
    include = includes[0]
    include.set("file", str(node_path))
    values = {"pluginlists_yaml": "$(find mavros)/launch/px4_pluginlists.yaml",
              "config_yaml": "$(find mavros)/launch/px4_config.yaml",
              "tgt_system": "1", "tgt_component": "1",
              "log_output": "screen", "fcu_protocol": "v2.0"}
    for name, value in values.items():
        existing = include.find("arg[@name='%s']" % name)
        if existing is None:
            ET.SubElement(include, "arg", name=name, value=value)
        else:
            existing.attrib.pop("default", None)
            existing.set("value", value)
    return ET.tostring(root, encoding="unicode"), ET.tostring(child, encoding="unicode")


def checked_run(command):
    result = subprocess.run([str(value) for value in command], stdin=subprocess.DEVNULL,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            timeout=4, text=True, start_new_session=True)
    if result.returncode:
        raise RuntimeError(result.stdout[-1200:])
    return result.stdout


def native_timestamp(text):
    match = re.search(r"^\s+timestamp:\s+(\d+)\s+\(([-+0-9.eE]+) seconds ago\)", text, re.M)
    if not match or not -0.05 <= float(match.group(2)) <= 0.2:
        raise RuntimeError("Chua co vehicle_attitude native moi")
    return int(match.group(1)) / 1e6


def check_domain(before, native, after):
    if not 0 < before <= after or not before - 0.2 <= native <= after + 0.05:
        raise RuntimeError("PX4 native va /clock KHONG cung mien thoi gian; khong dung PASSTHROUGH")


class ReadOnlyClient:
    def __init__(self):
        import rospy
        import rosgraph
        from rosgraph_msgs.msg import Clock
        self.ros = rospy
        if rospy.get_param("/use_sim_time", False) is not True:
            raise RuntimeError("Can /use_sim_time=true")
        publishers = dict(rosgraph.Master(rospy.get_name()).getSystemState()[0])
        self.clock_publishers = publishers.get("/clock", [])
        if self.clock_publishers != ["/gazebo"]:
            raise RuntimeError("Can duy nhat /gazebo phat /clock. Hien tai: " + str(self.clock_publishers))
        rospy.wait_for_message("/clock", Clock, timeout=6)
        self.binary = Path.home() / "PX4-Autopilot/build/px4_sitl_default/bin/px4-listener"
        if not self.binary.is_file():
            raise RuntimeError("Khong tim thay px4-listener cua SITL")

    def clocks(self):
        before = self.ros.Time.now().to_sec()
        stamp = native_timestamp(checked_run([self.binary, "vehicle_attitude", "-n", "1"]))
        after = self.ros.Time.now().to_sec()
        check_domain(before, stamp, after)
        return {"ros_before": before, "px4_native": stamp, "ros_after": after}

    def require_ground(self):
        from mavros_msgs.msg import State, ExtendedState
        state = self.ros.wait_for_message("/mavros/state", State, timeout=8)
        extended = self.ros.wait_for_message("/mavros/extended_state", ExtendedState, timeout=8)
        if not state.connected or state.armed or extended.landed_state != 1:
            raise RuntimeError("Hay chon Land, cho UAV landed va disarmed, roi chay lai lenh nay")


def prepare(client):
    import rospkg
    client.require_ground()
    probes = [client.clocks() for _ in range(3)]
    px4_launch = Path.home() / "PX4-Autopilot/launch/mavros_posix_sitl.launch"
    mavros_dir = Path(rospkg.RosPack().get_path("mavros"))
    stock_node = mavros_dir / "launch/node.launch"
    directory = Path(__file__).resolve().parent
    node_path = directory / "mavros_sitl_passthrough.launch"
    root_path = directory / "mo_phong_dong_ho_chung.launch"
    shell_path = directory / "mo_phong_dong_ho_chung.sh"
    root_text, node_text = make_launches(px4_launch.read_text(), stock_node.read_text(), node_path)
    shell = '''#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source "$HOME/catkin_ws/devel/setup.bash"
cd "$HOME/PX4-Autopilot"
source Tools/simulation/gazebo-classic/setup_gazebo.bash "$PWD" "$PWD/build/px4_sitl_default"
export ROS_PACKAGE_PATH="$PWD:$PWD/Tools/simulation/gazebo-classic/sitl_gazebo-classic:${ROS_PACKAGE_PATH:-}"
exec roslaunch %s vehicle:=iris_opt_flow z:=1.0 "$@"
''' % shlex.quote(str(root_path))
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    for path, text in [(node_path, node_text), (root_path, root_text), (shell_path, shell)]:
        if path.exists():
            shutil.copy2(path, path.with_name(path.name + ".bak_" + stamp))
        path.write_text(text + "\n", encoding="utf-8")
    (directory / ("kiem_tra_dong_ho_truoc_" + stamp + ".json")).write_text(
        json.dumps({"clock_publishers": client.clock_publishers, "probes": probes,
                    "overrides": OVERRIDES, "original_px4_launch": str(px4_launch),
                    "original_mavros_node_launch": str(stock_node)}, indent=2), encoding="utf-8")
    print("DA TAO BO KHOI DONG RIENG. Khong sua launch goc hoac tham so GPS/EKF2.")
    print("1. Ctrl+C Terminal camera V2, sau do Ctrl+C Terminal roslaunch PX4 cu.")
    print("2. Cho PX4/Gazebo cu tat xong. Mo lai bang:")
    print("bash " + shlex.quote(str(shell_path)))
    print("3. Trong Terminal khac, sau khi source ROS:")
    print("python3 " + shlex.quote(str(Path(__file__).resolve())) + " --check")


def verify(client):
    from sensor_msgs.msg import Imu
    mode = client.ros.get_param("/mavros/time/timesync_mode", "")
    rate = client.ros.get_param("/mavros/conn/timesync_rate", -1)
    if mode != "PASSTHROUGH" or rate != 0:
        raise RuntimeError("Chua khoi dong bang launch moi. timesync_mode=%s, rate=%s" % (mode, rate))
    rows = []
    start, wall_start = client.ros.Time.now().to_sec(), time.monotonic()
    last = start
    print("Dang kiem tra dong ho va timestamp IMU trong 10 giay MO PHONG...", flush=True)
    while True:
        clocks = client.clocks()
        msg = client.ros.wait_for_message("/mavros/imu/data", Imu, timeout=5)
        now = client.ros.Time.now().to_sec()
        age = now - msg.header.stamp.to_sec()
        if now < last or not -0.02 <= age <= 0.15:
            raise RuntimeError("Timestamp IMU khac /clock hoac da cu: age=%.6fs" % age)
        last = now
        rows.append(dict(clocks, imu_stamp=msg.header.stamp.to_sec(), imu_age_s=age))
        if now - start >= 10:
            break
        if time.monotonic() - wall_start > 60:
            raise RuntimeError("Dong ho mo phong dung/qua cham; chua dat kiem tra 10 giay")
        time.sleep(0.3)
    filename = Path(__file__).resolve().parent / ("dong_ho_sau_sua_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f") + ".json")
    filename.write_text(json.dumps({"mode": mode, "clock_publishers": client.clock_publishers,
                                    "duration_ros_s": last-start, "probes": rows}, indent=2), encoding="utf-8")
    print("DAT KIEM TRA DONG HO: PASSTHROUGH, PX4 va Gazebo cung mien thoi gian.")
    print("So mau:", len(rows), "| IMU age lon nhat: %.6fs" % max(row["imu_age_s"] for row in rows))
    print("BANG CHUNG:", filename)
    print("Day moi la kiem tra dong ho; chua chung minh EV fusion lien tuc hoac bay khong GPS.")


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("--check", action="store_true")
    options = args.parse_args()
    if os.name != "posix":
        print("Chay tep nay trong Ubuntu, khong chay tren Windows.")
        return 2
    try:
        checked_run(["rosnode", "list"])
        import rospy
        rospy.init_node("sua_dong_ho_sitl", anonymous=True, disable_signals=True)
        client = ReadOnlyClient()
        if options.check:
            verify(client)
        else:
            prepare(client)
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        print("CHUA DAT:", str(exc) or "Ctrl+C")
        return 2


if __name__ == "__main__":
    sys.exit(main())
