#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Fix ground verification of an advertised GPS topic with no sample.

Only edits ~/uav_kiem_chung/chuan_bi_khong_gps.py, with a backup.
Does not connect to ROS/PX4, change parameters, or command a flight.
"""
import datetime
import os
from pathlib import Path
import stat
import sys
import tempfile


GPS_FUNCTION = '''def check_gps_absence(native):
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
    clean = re.sub(r"\\x1b\\[[0-9;]*m", "", text)
    if re.fullmatch(r"\\s*never published\\s*", clean):
        result["vehicle_gps_position"] = "never published"
    elif re.fullmatch(r"\\s*TOPIC: vehicle_gps_position\\s*", clean):
        result["vehicle_gps_position"] = "advertised_without_sample"
    else:
        if parse_native(clean).get("timestamp", 0) > 0:
            raise ValueError("PX4 da nhan GPS trong lan khoi dong nay: vehicle_gps_position")
        raise ValueError("Chua xac minh duoc GPS output: " + text[-500:])
    return result, raw


'''

REPLACEMENTS = [
    ('''        text = self.command("listener", *args, allow_failure=True)
        if "never published" in text.lower():
''', '''        text = self.command("listener", *args)
        clean = re.sub(r"\\x1b\\[[0-9;]*m", "", text)
        if re.fullmatch(r"\\s*never published\\s*", clean):
'''),
    ('def require_ground(state, extended, age, use_sim_time):\n',
     GPS_FUNCTION + 'def require_ground(state, extended, age, use_sim_time):\n'),
    ('''    raw, gps = {}, {}
    for topic in ("sensor_gps", "vehicle_gps_position"):
        values, raw[topic] = native.topic(topic)
        if values is not None:
            raise ValueError("PX4 da nhan GPS trong lan khoi dong nay: " + topic)
        gps[topic] = "never published"
''', '''    gps, raw = check_gps_absence(native)
'''),
    ('''    print("GPS native: sensor_gps va vehicle_gps_position deu never published.")
''', '''    print("GPS native:", json.dumps(gps, ensure_ascii=False))
'''),
]


def patched_text(text):
    if 'def check_gps_absence(native):' in text:
        if (GPS_FUNCTION not in text or
                any(new not in text for _, new in REPLACEMENTS)):
            raise ValueError("Da co cach sua khac; khong ghi de")
        return text
    for old, _ in REPLACEMENTS:
        if text.count(old) != 1:
            raise ValueError("Tep nguon khong khop ban da kiem tra; khong sua")
    for old, new in REPLACEMENTS:
        text = text.replace(old, new, 1)
    compile(text, "chuan_bi_khong_gps.py", "exec")
    return text


def install(target):
    before = target.read_bytes()
    text = before.decode("utf-8").replace("\r\n", "\n")
    after = patched_text(text).encode("utf-8")
    if after == before:
        return None
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    backup = target.with_name(target.name + ".truoc_sua_gps_rong_" + stamp + ".bak")
    with backup.open("xb") as stream:
        stream.write(before)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=str(target.parent), delete=False,
                                         suffix=".gps_tmp") as stream:
            temporary = Path(stream.name)
            stream.write(after)
            stream.flush()
            os.fsync(stream.fileno())
        if target.read_bytes() != before:
            raise ValueError("Tep nguon thay doi trong luc sao luu; khong ghi de")
        os.chmod(str(temporary), stat.S_IMODE(target.stat().st_mode))
        os.replace(str(temporary), str(target))
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
    return backup


def main():
    try:
        if not sys.platform.startswith("linux"):
            raise ValueError("Chay tep sua nay trong Ubuntu")
        target = Path.home() / "uav_kiem_chung/chuan_bi_khong_gps.py"
        backup = install(target)
        print("DA SUA XAC MINH GPS RONG." if backup else "BAN SUA DA CO SAN.")
        if backup:
            print("SAO LUU:", backup)
        print("Khong doi tham so. Khong can khoi dong lai mo phong.")
        print("Chay: python3 ~/uav_kiem_chung/chuan_bi_khong_gps.py --verify")
        return 0
    except Exception as exc:
        print("CHUA SUA:", str(exc))
        return 2


if __name__ == "__main__":
    sys.exit(main())
