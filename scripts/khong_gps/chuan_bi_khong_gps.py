#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Prepare a separate GPS-free Gazebo/PX4 v1.14.3 profile; no flight commands.

Ubuntu: place this file in ~/uav_kiem_chung/.
--prepare: generate new SDF/launcher only, without a ROS/PX4 connection.
--apply: require landed/disarmed SITL, back up/apply/save parameters.
--verify: after restarting with the new launcher, check the ground setup.
--restore BACKUP.json: restore only parameters changed by --apply, on ground.

This does not arm, take off, publish a measurement/setpoint, or rebuild PX4.
"""
import argparse
import ast
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET


SCHEMA = "uav-no-gps-ground-profile-v1"
MODEL = "uav_iris_no_gps_v1"
TARGETS = {
    # Height first: PX4 must not automatically enable EV height fusion.
    "EKF2_HGT_REF": 0,
    "EKF2_BARO_CTRL": 1,
    "EKF2_OF_CTRL": 0,
    "EKF2_EV_CTRL": 4,
    "EKF2_EV_NOISE_MD": 0,
    "EKF2_EV_QMIN": 0,
    "EKF2_EV_POS_X": 0.0,
    "EKF2_EV_POS_Y": 0.0,
    "EKF2_EV_POS_Z": 0.0,
    "EKF2_EV_DELAY": 0.0,
    "SDLOG_MODE": 2,
    "COM_RC_IN_MODE": 1,       # QGC joystick/manual input, not disabled input.
    "COM_ARM_WO_GPS": 1,      # Normal arming checks for other sensors remain.
    "EKF2_GPS_CTRL": 0,
}
PARAMS = tuple(TARGETS) + ("SDLOG_PROFILE",)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def save_json(path, data, exclusive=False):
    with path.open("x" if exclusive else "w", encoding="utf-8") as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())


def same(a, b):
    return math.isclose(float(a), float(b), abs_tol=1e-6, rel_tol=1e-6)


def make_models(iris_bytes, flow_bytes):
    """Clone the actual models. Remove exactly one GPS include and its joint."""
    iris, flow = ET.fromstring(iris_bytes), ET.fromstring(flow_bytes)
    base, root = iris.find("model"), flow.find("model")
    if base is None or base.get("name") != "iris":
        raise ValueError("Mo hinh iris goc khong khop; khong tao ban thu")
    if root is None or root.get("name") != "iris_opt_flow":
        raise ValueError("Mo hinh iris_opt_flow goc khong khop")
    gps = [x for x in base.findall("include")
           if (x.findtext("uri") or "").strip() == "model://gps"]
    if len(gps) != 1:
        raise ValueError("Can dung mot GPS include trong iris goc")
    gps_name = (gps[0].findtext("name") or "gps").strip()
    joints = [x for x in base.findall("joint")
              if (x.findtext("child") or "").strip() == gps_name + "::link"]
    if len(joints) != 1:
        raise ValueError("Khong xac dinh duoc dung joint cua GPS")
    removed = {"include_uri": "model://gps", "include_name": gps_name,
               "joint_name": joints[0].get("name")}
    base.remove(joints[0])
    base.remove(gps[0])
    base.set("name", MODEL)
    includes = [x for x in root.findall("include")
                if (x.findtext("uri") or "").strip() == "model://iris"]
    if len(includes) != 1:
        raise ValueError("Khong tim thay dung iris include trong iris_opt_flow")
    includes[0].find("uri").text = "model://" + MODEL
    name = includes[0].find("name")
    if name is None:
        name = ET.SubElement(includes[0], "name")
    name.text = "iris"  # Preserve all iris::base_link joint/camera references.
    for item in list(iris.iter("include")) + list(flow.iter("include")):
        if (item.findtext("uri") or "").strip().lower() == "model://gps":
            raise ValueError("Con GPS include sau khi tao ban sao")
    return (ET.tostring(iris, encoding="utf-8", xml_declaration=True),
            ET.tostring(flow, encoding="utf-8", xml_declaration=True), removed)


def launcher_text(base_launcher, models, sdf):
    q = shlex.quote
    return ("#!/usr/bin/env bash\nset -euo pipefail\n"
            "# Separate model; vehicle/airframe name stays iris_opt_flow.\n"
            "export GAZEBO_MODEL_PATH=" + q(str(models)) +
            '\":${GAZEBO_MODEL_PATH:-}\"\n' +
            "exec bash " + q(str(base_launcher)) + " " + q("sdf:=" + str(sdf)) + "\n")


def prepare(repo, folder):
    models = repo / "Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
    originals = [models / "iris/iris.sdf", models / "iris_opt_flow/iris_opt_flow.sdf"]
    base_launcher = folder / "mo_phong_dong_ho_chung.sh"
    if not base_launcher.is_file():
        raise ValueError("Thieu launch dong ho da kiem chung: " + str(base_launcher))
    if "mo_phong_dong_ho_chung.launch" not in base_launcher.read_text(encoding="utf-8"):
        raise ValueError("Launch nen khong khop ban dong ho da kiem chung")
    before = [p.read_bytes() for p in originals]
    base, flow, removed = make_models(*before)
    profile = folder / "khong_gps_tu_khoi_dong"
    model_dir = profile / "models" / MODEL
    sdf = profile / "iris_opt_flow_no_gps.sdf"
    launcher = folder / "mo_phong_khong_gps.sh"
    config = ("<?xml version='1.0'?>\n<model><name>UAV Iris without GPS</name>"
              "<version>1.0</version><sdf version='1.5'>iris_no_gps.sdf</sdf>"
              "<description>Local clone of PX4 iris; GPS include and joint removed."
              " Original iris meshes remain dependencies.</description></model>\n").encode()
    outputs = {
        model_dir / "iris_no_gps.sdf": base,
        model_dir / "model.config": config,
        sdf: flow,
        launcher: launcher_text(base_launcher, profile / "models", sdf).encode(),
    }
    # Refuse overwrite of any generated file changed by a different run/user.
    for path, data in outputs.items():
        if path.exists() and path.read_bytes() != data:
            raise ValueError("Tep dich da co noi dung khac; khong ghi de: " + str(path))
    for path, data in outputs.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        if not path.exists():
            with path.open("xb") as stream:
                stream.write(data)
    if [p.read_bytes() for p in originals] != before:
        raise ValueError("Nguon SDF goc thay doi trong luc tao ban sao")
    manifest = dict(schema=SCHEMA, model=MODEL, sdf=str(sdf), launcher=str(launcher),
                    removed=removed, originals={str(p): sha(b) for p, b in zip(originals, before)},
                    files={str(p): sha(b) for p, b in outputs.items()})
    manifest_path = profile / "model_manifest.json"
    if manifest_path.exists():
        if json.loads(manifest_path.read_text(encoding="utf-8")) != manifest:
            raise ValueError("Manifest mo hinh da khac; can kiem tra thu cong")
    else:
        save_json(manifest_path, manifest, exclusive=True)
    return manifest, profile


def verify_files(profile):
    manifest = json.loads((profile / "model_manifest.json").read_text(encoding="utf-8"))
    if manifest.get("schema") != SCHEMA or manifest.get("model") != MODEL:
        raise ValueError("Manifest mo hinh khong hop le")
    for key in ("files", "originals"):
        for name, expected in manifest[key].items():
            if sha(Path(name).read_bytes()) != expected:
                raise ValueError("SHA256 khong khop: " + name)
    return manifest


def running_server(repo):
    expected = (repo / "build/px4_sitl_default/bin/px4").resolve()
    found = []
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            argv = (proc / "cmdline").read_bytes().split(b"\0")
            if argv and Path(os.fsdecode(argv[0])).name == "px4":
                exe = Path(os.readlink(str(proc / "exe")))
                if exe.resolve() != expected:
                    raise ValueError("Co PX4 server khac; chi dung mot SITL cua repo nay")
                # /proc/stat field 22 is starttime; comm may contain spaces.
                start = (proc / "stat").read_text().rsplit(")", 1)[1].split()[19]
                found.append(dict(pid=int(proc.name), start_ticks=start,
                                  cwd=os.readlink(str(proc / "cwd"))))
        except (OSError, ProcessLookupError):
            continue
    if len(found) != 1:
        raise ValueError("Can dung mot PX4 SITL server dang chay; tim thay %s" % len(found))
    return found[0]


def parse_native(text):
    result = {}
    for key, value in re.findall(r"^\s+([a-z][a-z0-9_]*):\s*(.+)$", text, re.M):
        if key in result:
            raise ValueError("Native tra ve nhieu instance")
        try:
            result[key] = ast.literal_eval(value.split(" (", 1)[0].strip())
        except (ValueError, SyntaxError):
            continue
        if key == "timestamp":
            age = re.search(r"\(([-+0-9.eE]+) seconds ago\)", value)
            if age:
                result["timestamp_age_s"] = float(age.group(1))
    return result


class Native:
    def __init__(self, repo):
        self.bin = repo / "build/px4_sitl_default/bin"
        for name in ("px4-param", "px4-listener"):
            if not (self.bin / name).is_file():
                raise ValueError("Thieu lenh SITL: " + name)

    def command(self, module, *args, allow_failure=False):
        result = subprocess.run([str(self.bin / ("px4-" + module)), *args],
                                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, timeout=5)
        if result.returncode and not allow_failure:
            raise ValueError("Lenh PX4 that bai: " + result.stdout[-1200:])
        return result.stdout

    def read(self, name):
        text = self.command("param", "show", "-q", name)
        values = re.findall(r"^\s*(-?\d+(?:\.\d+)?)\s*$", text, re.M)
        if len(values) != 1:
            raise ValueError("Khong doc duoc tham so native " + name + ": " + text[-500:])
        value = float(values[0])
        if not math.isfinite(value):
            raise ValueError("Tham so khong huu han: " + name)
        return value

    def write(self, name, value):
        if name not in PARAMS:
            raise ValueError("Tham so ngoai danh sach cho phep: " + name)
        integer = name == "SDLOG_PROFILE" or isinstance(TARGETS.get(name), int)
        if not math.isfinite(float(value)) or (integer and float(value) != int(value)):
            raise ValueError("Gia tri tham so khong hop le: " + name)
        token = str(int(value)) if integer else str(float(value))
        self.command("param", "set", name, token, "fail")
        if not same(self.read(name), value):
            raise ValueError("Doc lai khong khop: " + name)

    def save(self):
        return self.command("param", "save")

    def topic(self, name, instance=None):
        args = [name, "-n", "1"]
        if instance is not None:
            args += ["-i", str(instance)]
        text = self.command("listener", *args)
        clean = re.sub(r"\x1b\[[0-9;]*m", "", text)
        if re.fullmatch(r"\s*never published\s*", clean):
            return None, text
        values = parse_native(text)
        if values.get("timestamp", 0) <= 0:
            raise ValueError("Chua doc duoc native " + name + ": " + text[-500:])
        return values, text


def check_gps_absence(native):
    """PX4 v1.14.3 advertises its selected GPS output before it receives GPS.

    VehicleGPSPosition's constructor calls advertise(). With no sensor input,
    listener -n 1 may print just the output topic header: orb_copy has no data.
    This case is allowed only for that output and only after the raw sensor
    topic reports never published. Malformed output and command failures fail.
    """
    raw, result = {}, {}
    values, raw["sensor_gps"] = native.topic("sensor_gps")
    if values is not None:
        raise ValueError("PX4 da nhan GPS trong lan khoi dong nay: sensor_gps")
    result["sensor_gps"] = "never published"
    text = native.command("listener", "vehicle_gps_position", "-n", "1")
    raw["vehicle_gps_position"] = text
    clean = re.sub(r"\x1b\[[0-9;]*m", "", text)
    if re.fullmatch(r"\s*never published\s*", clean):
        result["vehicle_gps_position"] = "never published"
    elif re.fullmatch(r"\s*TOPIC: vehicle_gps_position\s*", clean):
        result["vehicle_gps_position"] = "advertised_without_sample"
    else:
        if parse_native(clean).get("timestamp", 0) > 0:
            raise ValueError("PX4 da nhan GPS trong lan khoi dong nay: vehicle_gps_position")
        raise ValueError("Chua xac minh duoc GPS output: " + text[-500:])
    return result, raw


def require_ground(state, extended, age, use_sim_time):
    if use_sim_time is not True:
        raise ValueError("Can /use_sim_time=true cua Gazebo")
    if state is None or extended is None or not state.connected or age > 6:
        raise ValueError("Trang thai MAVROS thieu, cu hoac chua ket noi")
    if state.armed or extended.landed_state != 1:
        raise ValueError("Ha canh va cho disarm: can armed=False, landed_state=1")


class Ground:
    def __init__(self):
        import rospy
        from mavros_msgs.msg import State, ExtendedState
        from gazebo_msgs.srv import GetWorldProperties
        self.ros = rospy
        self.lock, self.data = threading.Lock(), {}
        for topic, kind, key in [("/mavros/state", State, "state"),
                                 ("/mavros/extended_state", ExtendedState, "extended")]:
            rospy.Subscriber(topic, kind, lambda m, k=key: self.receive(k, m), queue_size=2)
        deadline = time.monotonic() + 10
        while len(self.data) < 2 and time.monotonic() < deadline and not rospy.is_shutdown():
            time.sleep(0.05)
        rospy.wait_for_service("/gazebo/get_world_properties", timeout=6)
        response = rospy.ServiceProxy("/gazebo/get_world_properties", GetWorldProperties)()
        if not response.success or "iris_opt_flow" not in response.model_names:
            raise ValueError("Chi dung cho Gazebo iris_opt_flow")
        self.check()

    def receive(self, key, msg):
        with self.lock:
            self.data[key] = (msg, time.monotonic())

    def check(self):
        with self.lock:
            rows = dict(self.data)
        now = time.monotonic()
        state, st = rows.get("state", (None, 0))
        extended, et = rows.get("extended", (None, 0))
        require_ground(state, extended, now - min(st, et),
                       self.ros.get_param("/use_sim_time", False))

    def wait_update(self):
        # Wait in wall time while checking the vehicle, without a simulated-time hang.
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            self.check()
            time.sleep(0.1)


def rollback(native, ground, journal, path):
    names = journal["attempted"]
    errors = {}
    for name in reversed(names):
        try:
            ground.check()
            # Do not overwrite changes made by another source during a failure.
            actual = native.read(name)
            if not (same(actual, journal["targets"][name]) or same(actual, journal["before"][name])):
                raise ValueError("Gia tri da bi thay doi tu nguon khac")
            native.write(name, journal["before"][name])
        except (Exception, KeyboardInterrupt) as exc:
            errors[name] = str(exc) or "Ctrl+C"
    try:
        ground.check()
        native.save()
    except Exception as exc:
        errors["param_save"] = str(exc)
    journal["rollback_errors"] = errors
    journal["status"] = "rollback_incomplete" if errors else "rolled_back"
    save_json(path, journal)
    return not errors


def apply_profile(native, ground, folder, profile, server):
    ground.check()
    before = {name: native.read(name) for name in PARAMS}
    targets = dict(TARGETS, SDLOG_PROFILE=int(before["SDLOG_PROFILE"]) | 1 | 128)
    pointer = profile / "active_profile.json"
    if pointer.exists():
        previous = json.loads(Path(json.loads(pointer.read_text())["backup"]).read_text())
        if previous.get("status") == "applied":
            if all(same(before[n], v) for n, v in previous["targets"].items()):
                print("Cau hinh nay da duoc ap dung. Khong tao de ban sao luu cu.")
                return Path(json.loads(pointer.read_text())["backup"])
            raise ValueError("Cau hinh da doi sau lan apply truoc; hay verify/restore, khong ghi de")
    stamp = datetime.datetime.now().astimezone()
    path = folder / ("sao_luu_truoc_khong_gps_" + stamp.strftime("%Y%m%d_%H%M%S_%f") + ".json")
    journal = dict(schema=SCHEMA, status="prepared", created_local=stamp.isoformat(),
                   before=before, targets=targets, attempted=[], server_before=server,
                   changed=[], pending=None)
    save_json(path, journal, exclusive=True)
    print("SAO LUU:", path, flush=True)
    try:
        for name, value in targets.items():
            ground.check()
            print("%-18s %s -> %s" % (name, before[name], value), flush=True)
            if same(before[name], value):
                continue
            if not same(native.read(name), before[name]):
                raise ValueError("Tham so da bi nguon khac thay doi: " + name)
            journal["attempted"].append(name)  # Include a write that times out after PX4 applied it.
            journal["pending"] = name
            save_json(path, journal)
            native.write(name, value)
            journal["changed"].append(name)
            journal["pending"] = None
            save_json(path, journal)
            if name == "EKF2_HGT_REF":
                ground.wait_update()
        ground.wait_update()
        after = {name: native.read(name) for name in PARAMS}
        if any(not same(after[n], v) for n, v in targets.items()):
            raise ValueError("Tham so tu thay doi sau khi EKF2 cap nhat")
        ground.check()
        journal["save_output"] = native.save()
        journal.update(status="applied", after=after)
        save_json(path, journal)
        save_json(pointer, dict(schema=SCHEMA, backup=str(path)))
        return path
    except (Exception, KeyboardInterrupt) as exc:
        journal["error"] = str(exc) or "Ctrl+C"
        restored = rollback(native, ground, journal, path)
        raise ValueError("Apply khong xong: %s. Khoi phuc: %s. Xem %s" %
                         (journal["error"], "da doc lai" if restored else "CHUA XONG", path))


def require_fresh_native(values, label, limit):
    age = (values or {}).get("timestamp_age_s", float("inf"))
    if not math.isfinite(age) or not -0.05 <= age <= limit:
        raise ValueError("Native chua moi: " + label)


def verify(native, ground, profile, server):
    ground.check()
    manifest = verify_files(profile)
    pointer = json.loads((profile / "active_profile.json").read_text())
    journal = json.loads(Path(pointer["backup"]).read_text(encoding="utf-8"))
    if journal.get("schema") != SCHEMA or journal.get("status") != "applied":
        raise ValueError("Chua co profile apply thanh cong")
    old = journal["server_before"]
    if (server["pid"], server["start_ticks"]) == (old["pid"], old["start_ticks"]):
        raise ValueError("PX4 van la tien trinh cu; bat buoc dung launch cu va khoi dong lai")
    sdf_arg = "sdf:=" + manifest["sdf"]
    launch_args = []
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            args = [os.fsdecode(x) for x in (proc / "cmdline").read_bytes().split(b"\0") if x]
            if sdf_arg in args and any(Path(x).name == "roslaunch" for x in args[:2]):
                launch_args.append(args)
        except OSError:
            continue
    if len(launch_args) != 1:
        raise ValueError("Chua thay roslaunch dung SDF khong GPS; chay mo_phong_khong_gps.sh")
    params = {name: native.read(name) for name in PARAMS}
    if any(not same(params[n], v) for n, v in journal["targets"].items()):
        raise ValueError("Cau hinh sau khoi dong khong khop: " + json.dumps(params))
    gps, raw = check_gps_absence(native)
    selector, raw["selector"] = native.topic("estimator_selector_status")
    require_fresh_native(selector, "selector", 2.5)
    primary = selector.get("primary_instance")
    health = selector.get("healthy", [])
    if not isinstance(primary, int) or not 0 <= primary < len(health) or health[primary] is not True:
        raise ValueError("EKF duoc chon chua healthy")
    flags, raw["flags"] = native.topic("estimator_status_flags", primary)
    require_fresh_native(flags, "flags", 1.5)
    for name in ("cs_gps", "cs_gps_hgt", "cs_gps_yaw", "cs_opt_flow",
                 "cs_ev_pos", "cs_ev_hgt", "cs_ev_yaw"):
        if flags.get(name) is not False:
            raise ValueError("Nguon hop nhat khong dung cau hinh: " + name)
    for name in ("cs_tilt_align", "cs_yaw_align", "cs_baro_hgt"):
        if flags.get(name) is not True:
            raise ValueError("EKF chua san sang tren mat dat: " + name)
    horizon = (flags["timestamp"] - flags.get("timestamp_sample", flags["timestamp"])) / 1000
    if horizon < 150:
        raise ValueError("Chua thay buffer EV da sua trong PX4 dang chay")
    ground.check()
    result = dict(schema=SCHEMA, status="GROUND_SETUP_VERIFIED_ONLY", server=server,
                  params=params, gps_topics=gps, selector=selector, flags=flags,
                  native_horizon_ms=horizon, launch_args=launch_args[0], raw=raw,
                  model_manifest=manifest, full_flight_proven=False)
    path = profile / ("kiem_tra_mat_dat_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f") + ".json")
    save_json(path, result, exclusive=True)
    print("DAT CAU HINH MAT DAT: PX4 moi, SDF rieng khong GPS, GPS_CTRL=0.")
    print("GPS native:", json.dumps(gps, ensure_ascii=False))
    print("EV_CTRL=4; OF_CTRL=0; HGT_REF=0; fusion horizon %.1f ms." % horizon)
    print("TEP KIEM TRA:", path)
    print("CHUA BAY. Can bat ghi toan chuyen truoc khi arm/cat canh.")
    return result


def restore(native, ground, path):
    journal = json.loads(path.read_text(encoding="utf-8"))
    if (journal.get("schema") != SCHEMA or
            any(n not in PARAMS for n in journal.get("attempted", []))):
        raise ValueError("Khong phai ban sao luu cua tep nay")
    # Only touched values, with conflict checks and ground checks in rollback().
    if not rollback(native, ground, journal, path):
        raise ValueError("Chua khoi phuc het; xem rollback_errors trong " + str(path))
    print("DA KHOI PHUC VA LUU CAC THAM SO DA DOI.")
    print("Sau do dung launch khong GPS, chay lai mo_phong_dong_ho_chung.sh.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--prepare", action="store_true")
    group.add_argument("--apply", action="store_true")
    group.add_argument("--verify", action="store_true")
    group.add_argument("--restore", type=Path)
    args = parser.parse_args()
    ros = None
    try:
        if not sys.platform.startswith("linux"):
            raise ValueError("Chay tep nay trong Ubuntu; Windows chi de sao chep tep")
        folder, repo = Path(__file__).resolve().parent, Path.home() / "PX4-Autopilot"
        version = subprocess.run(["git", "-C", str(repo), "describe", "--tags", "--always", "--dirty"],
                                 stdout=subprocess.PIPE, check=True, text=True, timeout=8).stdout.strip()
        if not re.match(r"^v1\.14\.3(?:$|[-+])", version):
            raise ValueError("Chi ho tro v1.14.3 SITL; hien tai: " + version)
        print("PX4 SOURCE:", version, flush=True)
        profile = folder / "khong_gps_tu_khoi_dong"
        if args.prepare:
            manifest, _ = prepare(repo, folder)
            print("DA TAO BAN SAO SDF KHONG GPS:", manifest["sdf"])
            print("Chua doi tham so. Can --apply khi ha canh/disarm truoc khi khoi dong ban nay.")
            return 0
        server = running_server(repo)
        native = Native(repo)
        if not same(native.read("SYS_AUTOSTART"), 1010):
            raise ValueError("Can airframe iris_opt_flow SYS_AUTOSTART=1010")
        if "UAV_EV_BUFFER_FLOOR_300MS" not in (repo / "src/modules/ekf2/EKF/estimator_interface.cpp").read_text():
            raise ValueError("Chua thay ban sua buffer da kiem chung; khong thay doi cau hinh")
        import rospy as ros
        ros.init_node("chuan_bi_khong_gps", anonymous=True, disable_signals=True)
        ground = Ground()
        if args.restore:
            restore(native, ground, args.restore.expanduser().resolve())
        elif args.verify:
            verify(native, ground, profile, server)
        else:
            manifest, profile = prepare(repo, folder)
            backup = apply_profile(native, ground, folder, profile, server)
            print("\nDA SAO LUU, DAT VA LUU PROFILE KHONG GPS. CHUA CAT CANH.")
            print("TEP SAO LUU:", backup)
            print("1. Dung Terminal camera bang Ctrl+C.")
            print("2. Dung Terminal launch PX4/Gazebo bang Ctrl+C, cho ket thuc.")
            print("3. Khoi dong moi: bash ~/uav_kiem_chung/mo_phong_khong_gps.sh")
            print("4. Terminal khac: source /opt/ros/noetic/setup.bash")
            print("   python3 ~/uav_kiem_chung/chuan_bi_khong_gps.py --verify")
            print("Giu UAV tren mat dat de kiem tra va bat ghi truoc khi bay.")
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        print("DUNG CHUAN BI:", str(exc) or "Ctrl+C", flush=True)
        return 2
    finally:
        if ros is not None:
            ros.signal_shutdown("Ground profile preparation finished")


if __name__ == "__main__":
    sys.exit(main())
