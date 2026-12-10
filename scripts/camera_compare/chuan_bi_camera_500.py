#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Prepare an isolated Gazebo camera comparison; never arm or change PX4 parameters.

Run in Ubuntu: python3 ~/Downloads/chuan_bi_camera_500.py
The original PX4Flow camera remains 64 x 64. Two ROS-only cameras on the same
link provide native 64 x 64 and 500 x 500 images at the same target rate.
"""
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

MODEL_NAME = "uav_camera_resolution_compare"
RATE = 30


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def element(parent, tag, value):
    item = parent.find(tag)
    if item is None:
        item = ET.SubElement(parent, tag)
    item.text = str(value)
    return item


def make_models(flow_text, iris_text):
    flow, iris = ET.fromstring(flow_text), ET.fromstring(iris_text)
    candidates = []
    for link in flow.findall("./model/link"):
        for sensor in link.findall("sensor"):
            if sensor.get("type") != "camera":
                continue
            for plugin in sensor.findall("plugin"):
                if (plugin.get("filename") == "libgazebo_ros_camera.so"
                        and plugin.findtext("imageTopicName", "").strip()
                        == "/downward_cam/camera/image"):
                    candidates.append((link, sensor, plugin))
    if len(candidates) != 1:
        raise ValueError("Chua xac dinh duoc duy nhat camera ROS /downward_cam/camera/image.")
    link, original, original_ros = candidates[0]
    camera = original.find("camera")
    size = (camera.findtext("image/width"), camera.findtext("image/height"))
    if size != ("64", "64"):
        raise ValueError("Camera goc khac 64 x 64: %r. Chua tao ban thu." % (size,))
    if camera.findtext("image/format") != "L8":
        raise ValueError("Dinh dang camera goc khac L8, can kiem tra lai.")
    if camera.find("intrinsics") is not None or camera.find("lens/intrinsics") is not None:
        raise ValueError("Camera co noi tai tuy chinh, can kiem tra truoc khi doi do phan giai.")
    for key in ("Cx", "Cy", "CxPrime", "focalLength"):
        if float(original_ros.findtext(key, "0")) != 0:
            raise ValueError("Plugin co %s tuy chinh, can kiem tra truoc." % key)
    frame = original_ros.findtext("frameName", "").strip()
    if frame != "px4flow":
        raise ValueError("frameName khac cau hinh da kiem tra: " + frame)
    includes = [inc for inc in iris.findall("./model/include")
                if inc.findtext("uri", "").strip() == "model://px4flow"]
    if len(includes) != 1:
        raise ValueError("Mo hinh iris_opt_flow khong gan dung mot model://px4flow.")
    original_sensor = ET.tostring(original)
    original_children = [ET.tostring(child) for child in link]
    flow.find("model").set("name", MODEL_NAME)
    for side in (64, 500):
        sensor = deepcopy(original)
        sensor.set("name", "comparison_camera_%d" % side)
        element(sensor, "update_rate", RATE)
        element(sensor, "visualize", "false")
        element(sensor, "topic", "/camera_compare_%d/gazebo_image" % side)
        element(sensor.find("camera/image"), "width", side)
        element(sensor.find("camera/image"), "height", side)
        # The PX4 optical-flow plugin requires 64 x 64. It stays solely on
        # the original sensor; comparison sensors only publish ROS images.
        for plugin in list(sensor.findall("plugin")):
            sensor.remove(plugin)
        plugin = deepcopy(original_ros)
        plugin.set("name", "comparison_ros_camera_%d" % side)
        for key, value in {
            "robotNamespace": "/",
            "alwaysOn": "true",
            "updateRate": str(RATE),
            "cameraName": "camera_compare_%d" % side,
            "imageTopicName": "/camera_compare_%d/image" % side,
            "cameraInfoTopicName": "/camera_compare_%d/camera_info" % side,
        }.items():
            element(plugin, key, value)
        sensor.append(plugin)
        link.append(sensor)
    assert ET.tostring(original) == original_sensor
    assert [ET.tostring(child) for child in list(link)[:len(original_children)]] == original_children
    includes[0].find("uri").text = "model://" + MODEL_NAME
    element(includes[0], "name", "px4flow")
    return flow, iris


def write_xml(path, root):
    ET.ElementTree(root).write(str(path), encoding="utf-8", xml_declaration=True)


def prepare(home):
    project = home / "uav_kiem_chung"
    models = home / "PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
    source_flow = models / "px4flow/px4flow.sdf"
    source_iris = models / "iris_opt_flow/iris_opt_flow.sdf"
    launch = project / "Bo_sua_range_khong_GPS/mo_phong_khong_gps_range.launch"
    required = [source_flow, source_iris, launch,
                home / "catkin_ws/devel/setup.bash",
                home / "PX4-Autopilot/Tools/simulation/gazebo-classic/setup_gazebo.bash"]
    missing = [str(path) for path in required if not path.is_file()]
    if missing:
        raise ValueError("Thieu tep:\n" + "\n".join(missing))
    dest = project / "Thu_camera_64_500"
    if dest.exists():
        manifest = dest / "manifest.json"
        if manifest.is_file():
            data = json.loads(manifest.read_text(encoding="utf-8"))
            if (data.get("schema") == "uav-native-resolution-comparison-v1"
                    and all((dest / name).is_file() and digest(dest / name) == value
                            for name, value in data.get("generated_sha256", {}).items())
                    and all(Path(name).is_file() and digest(Path(name)) == value
                            for name, value in data.get("sources_sha256", {}).items())):
                return dest, data
        raise ValueError("Thu muc da ton tai va khong khop manifest; giu nguyen: " + str(dest))
    if shutil.disk_usage(str(home)).free < 2 * 1024**3:
        raise ValueError("Con duoi 2 GiB trong. Can sap xep dung luong truoc khi ghi du lieu anh.")
    hashes = {str(path): digest(path) for path in (source_flow, source_iris, launch)}
    flow, iris = make_models(source_flow.read_bytes(), source_iris.read_bytes())
    # All validation above happens before creating files.
    model_dir = dest / "models" / MODEL_NAME
    model_dir.mkdir(parents=True)
    backups = dest / "Cau_hinh_goc"
    backups.mkdir()
    shutil.copy2(str(source_flow), str(backups / "px4flow.sdf"))
    shutil.copy2(str(source_iris), str(backups / "iris_opt_flow.sdf"))
    write_xml(model_dir / "model.sdf", flow)
    config = ET.Element("model")
    element(config, "name", MODEL_NAME)
    element(config, "version", "1.0")
    sdf = ET.SubElement(config, "sdf", {"version": flow.get("version", "1.5")})
    sdf.text = "model.sdf"
    element(config, "description", "Original PX4Flow plus paired ROS-only native-resolution cameras")
    write_xml(model_dir / "model.config", config)
    write_xml(dest / "iris_opt_flow_camera_compare.sdf", iris)
    script = '''#!/usr/bin/env bash
set -e
trial_dir="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
if pgrep -x px4 >/dev/null || pgrep -x gzserver >/dev/null; then
  echo "PX4/Gazebo cu van chay. Dung launch cu bang Ctrl+C, cho tat xong roi chay lai."
  exit 1
fi
source /opt/ros/noetic/setup.bash
source "$HOME/catkin_ws/devel/setup.bash"
cd "$HOME/PX4-Autopilot"
source Tools/simulation/gazebo-classic/setup_gazebo.bash "$PWD" "$PWD/build/px4_sitl_default"
export ROS_PACKAGE_PATH="$PWD:$PWD/Tools/simulation/gazebo-classic/sitl_gazebo-classic:${ROS_PACKAGE_PATH:-}"
export GAZEBO_MODEL_PATH="$trial_dir/models:${GAZEBO_MODEL_PATH:-}"
exec roslaunch "$HOME/uav_kiem_chung/Bo_sua_range_khong_GPS/mo_phong_khong_gps_range.launch" vehicle:=iris_opt_flow z:=1.0 "sdf:=$trial_dir/iris_opt_flow_camera_compare.sdf" "$@"
'''
    (dest / "mo_phong_camera_64_500.sh").write_text(script, encoding="utf-8")
    files = [path for path in dest.rglob("*") if path.is_file()]
    assert all(digest(Path(name)) == value for name, value in hashes.items())
    data = {"schema": "uav-native-resolution-comparison-v1", "sources_sha256": hashes,
            "generated_sha256": {str(path.relative_to(dest)): digest(path) for path in files},
            "native_sizes": [64, 500], "comparison_target_hz": RATE,
            "horizontal_fov": float(flow.find("./model/link/sensor[@type='camera']/camera/horizontal_fov").text),
            "frame_id": "px4flow", "original_camera_preserved": True,
            "px4_parameters_modified": False, "flight_or_accuracy_verified": False,
            "topics": ["/camera_compare_%d/%s" % (side, kind)
                       for side in (64, 500) for kind in ("image", "camera_info")]}
    (dest / "manifest.json").write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    return dest, data


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    if not sys.platform.startswith("linux"):
        print("Hay chep tep nay vao Downloads trong Ubuntu, roi chay bang python3.")
        return 1
    try:
        dest, data = prepare(Path.home())
    except (ValueError, OSError, ET.ParseError) as exc:
        print("CHUA HOAN TAT:", exc)
        return 1
    print("DA TAO BAN THU CAMERA RIENG:", dest)
    print("Camera goc: giu nguyen 64 x 64 va plugin quang luu PX4.")
    print("Hai camera doi chung: 64 x 64 va 500 x 500; cung HFOV, vi tri va muc tieu 30 Hz.")
    print("HFOV:", data["horizontal_fov"])
    print("Tep goc va tham so PX4: khong sua.")
    print("LENH MO MO PHONG:")
    print('bash "$HOME/uav_kiem_chung/Thu_camera_64_500/mo_phong_camera_64_500.sh"')
    print("MO PHONG MOI CHUA DUOC CHAY; CHUA KET LUAN VE CHAT LUONG HAY SAI SO.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
