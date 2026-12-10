#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Doc ULog PX4 va doi chieu lan EV dung, khong can cai them thu vien.

python3 kiem_tra_ulog_ev.py [ket_qua.json] [flight.ulg]
Mac dinh doc tep thu_ngat_gps_*.json moi nhat va ULog hien tai cua SITL.
Chi doc file / goi px4-logger status, khong doi tham so hay dieu khien bay.
Reader nay chi xu ly ULog khong nen, dung cho cac ban ghi SITL cua de tai.
"""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import datetime
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import sys


TYPES = {"int8_t":"b", "uint8_t":"B", "int16_t":"h", "uint16_t":"H",
         "int32_t":"i", "uint32_t":"I", "int64_t":"q", "uint64_t":"Q",
         "float":"f", "double":"d", "bool":"?", "char":"c"}
TOPICS = {"estimator_selector_status", "estimator_status_flags", "estimator_aid_src_ev_vel",
          "vehicle_visual_odometry", "estimator_event_flags", "timesync_status"}


def read_ulog(path, low, high):
    """Doc den kich thuoc file luc mo; giu rieng cua so thoi gian can xem."""
    formats, streams, rows = {}, {}, defaultdict(list)
    messages, totals, params = [], Counter(), defaultdict(list)
    warnings, matched = [], 0

    def expand(name, prefix="", depth=0):
        if depth > 8 or name not in formats:
            raise ValueError("ULog format khong ho tro: " + name)
        for field in formats[name]:
            match = re.fullmatch(r"(\w+)(?:\[(\d+)\])?\s+(\w+)", field.strip())
            if not match:
                raise ValueError("ULog field khong ho tro: " + field)
            typ, number, key = match.groups()
            for i in range(int(number or 1)):
                label = prefix + key + ("[%d]" % i if number else "")
                if typ in TYPES:
                    yield label, TYPES[typ]
                else:
                    yield from expand(typ, label + ".", depth + 1)

    with path.open("rb") as source:
        limit = source.seek(0, 2)
        source.seek(0)
        header = source.read(16)
        if len(header) != 16 or header[:7] != b"ULog\x01\x125" or header[7] != 1:
            raise ValueError("Khong phai ULog chuan")
        while source.tell() + 3 <= limit:
            size, kind = struct.unpack("<HB", source.read(3))
            if source.tell() + size > limit:
                warnings.append("Bo qua ban tin cuoi chua ghi xong")
                break
            data = source.read(size)
            if kind == ord("F"):
                name, fields = data.decode("utf-8").split(":", 1)
                formats[name] = [field for field in fields.split(";") if field]
            elif kind == ord("A"):
                if len(data) < 4:
                    raise ValueError("ULog add subscription bi loi")
                instance, stream_id = struct.unpack_from("<BH", data)
                name = data[3:].decode("utf-8")
                if name in TOPICS:
                    fields = list(expand(name))
                    while fields and fields[-1][0].startswith("_padding"):
                        fields.pop()
                    decoder = struct.Struct("<" + "".join(code for _, code in fields))
                    streams[stream_id] = (name, instance, [key for key, _ in fields], decoder)
            elif kind == ord("R") and len(data) >= 2:
                streams.pop(struct.unpack_from("<H", data)[0], None)
            elif kind == ord("D") and len(data) >= 2:
                stream_id = struct.unpack_from("<H", data)[0]
                if stream_id not in streams:
                    continue
                name, instance, keys, decoder = streams[stream_id]
                if len(data) < decoder.size + 2:
                    raise ValueError("ULog data ngan hon format: " + name)
                values = dict(zip(keys, decoder.unpack_from(data, 2)))
                t = values.get("timestamp", 0) / 1e6
                totals[(name, instance)] += 1
                if low <= t <= high:
                    rows[(name, instance)].append(values)
                    matched += 1
            elif kind == ord("L") and len(data) >= 9:
                timestamp = struct.unpack_from("<Q", data, 1)[0] / 1e6
                if low <= timestamp <= high:
                    text = data[9:].decode("utf-8", errors="replace").rstrip("\0")
                    messages.append({"time_s": timestamp, "text": text})
            elif kind == ord("P") and data:
                length = data[0]
                label = data[1:1+length].decode("utf-8")
                if " " in label:
                    typ, name = label.split(" ", 1)
                    if name in ("EKF2_GPS_CTRL", "EKF2_EV_CTRL", "EKF2_HGT_REF", "SDLOG_MODE", "SDLOG_PROFILE") and typ in TYPES:
                        decoder = struct.Struct("<" + TYPES[typ])
                        if len(data) >= 1 + length + decoder.size:
                            params[name].append(decoder.unpack_from(data, 1+length)[0])
            elif kind == ord("O"):
                warnings.append("ULog co dropout; can xem muc do truoc khi ket luan lien tuc")
    return {"rows": rows, "messages": messages, "params": dict(params),
            "warnings": sorted(set(warnings)), "matched_rows": matched,
            "counts": {name + ":" + str(instance): n for (name, instance), n in totals.items()}}


def px4_workdirs(build, proc_root=Path("/proc")):
    """Lay cwd cua server PX4; roslaunch co the chay server tai ~/.ros."""
    binary = (build / "bin/px4").resolve()
    result = set()
    for process in proc_root.glob("[0-9]*"):
        try:
            if (process / "exe").resolve(strict=True) != binary:
                continue
            argv = (process / "cmdline").read_bytes().split(b"\0")
            if not argv or Path(argv[0].decode()).name != "px4":
                continue  # Bo qua client px4-logger/px4-listener cung dung mot executable.
            result.add((process / "cwd").resolve(strict=True))
        except (OSError, UnicodeError):
            continue
    return sorted(result)


def find_ulog():
    base = Path.home() / "PX4-Autopilot"
    build = base / "build/px4_sitl_default"
    executable = build / "bin/px4-logger"
    if executable.is_file():
        try:
            result = subprocess.run([str(executable), "status"], text=True,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    timeout=5, stdin=subprocess.DEVNULL)
            text = re.sub(r"\x1b\[[0-9;]*m", "", result.stdout)
            if result.returncode != 0 or "Not logging" in text:
                raise ValueError("PX4 logger chua xac nhan dang ghi. Ket qua logger status:\n" + text)
            match = re.search(r"Log file:\s*(.+\.ulg)", text)
            if match:
                name = Path(match.group(1).strip())
                # Uu tien cwd cua server dang chay, tranh nham file cu cung ten trong build/rootfs.
                current = [name] if name.is_absolute() else [cwd / name for cwd in px4_workdirs(build)]
                existing_current = {path.resolve() for path in current if path.is_file()}
                if len(existing_current) == 1:
                    return existing_current.pop(), "native logger status + cwd server PX4"
                if len(existing_current) > 1:
                    raise ValueError("Nhieu server PX4 co file cung ten; can chi dinh dung ULog")
                paths = [name] if name.is_absolute() else [Path.home() / ".ros" / name,
                        build / "rootfs" / name, base / name, build / name]
                existing = {path.resolve() for path in paths if path.is_file()}
                if len(existing) == 1:
                    return existing.pop(), "native px4-logger status"
                raise ValueError("PX4 bao file ULog: " + str(name) +
                                 "; chua tim thay duong dan day du. Hay gui ket qua px4-logger status")
        except (OSError, subprocess.TimeoutExpired):
            pass
    candidates = list(build.rglob("*.ulg")) if build.is_dir() else []
    ros_logs = Path.home() / ".ros/log"
    if ros_logs.is_dir():
        candidates += list(ros_logs.rglob("*.ulg"))
    if not candidates:
        raise ValueError("Chua tim thay ULog. Truyen duong dan .ulg lam doi so thu hai")
    return max(candidates, key=lambda path: path.stat().st_mtime), "mtime moi nhat; phai khop timestamp native"


def snapshot_report(journal):
    output = []
    for row in journal["samples"][-3:]:
        flag, aid = row["flags"], row["ev_vel"]
        output.append({"ros_s": row["ros_time"], "flags_s": flag["timestamp"] / 1e6,
                       "cs_ev_vel": flag.get("cs_ev_vel"), "aid_s": aid["timestamp"] / 1e6,
                       "aid_sample_s": aid.get("timestamp_sample", 0) / 1e6,
                       "aid_fused": aid.get("fused"), "last_fuse_s": aid.get("time_last_fuse", 0) / 1e6})
    return output


def assess_interval(parsed, journal, primary):
    """Kiem tra khoang [start,end), de GPS bat lai ngay sau end la hop le.

Chi ket luan trong pham vi ULog da ghi: can state truoc start va sau end,
khong dropout, selector dung instance va co cac phep fuse EV moi.
"""
    result = {"verdict": "UNVERIFIED", "scope": "GPS fusion outage after GPS-assisted start",
              "failures": [], "missing_evidence": []}
    if journal.get("sampled_interval_passed") is not True:
        result["missing_evidence"].append("Luot native chua hoan thanh/khong dat phep thu")
        return result
    start = journal.get("gps_off_start_ros")
    duration = journal.get("gps_off_seconds_sampled")
    if (not isinstance(start, (int, float)) or not isinstance(duration, (int, float))
            or not math.isfinite(start) or not math.isfinite(duration) or duration < 30):
        result["missing_evidence"].append("Khong co khoang native du 30 giay hop le")
        return result
    end = start + duration
    low, high = round(start * 1e6), round(end * 1e6)
    result.update(start_s=start, end_exclusive_s=end, duration_s=duration)
    if journal.get("gps_restored") is not True:
        result["failures"].append("Chua xac nhan khoi phuc GPS")

    def covered(name, instance, max_gap):
        rows = sorted(parsed["rows"].get((name, instance), []), key=lambda row: row["timestamp"])
        times = [row["timestamp"] for row in rows]
        left = bisect_right(times, low) - 1
        right = next((i for i, value in enumerate(times) if value >= high), None)
        if left < 0 or right is None:
            result["missing_evidence"].append(name + ": chua phu du hai dau khoang")
            return []
        witness = rows[left:right+1]
        gaps = [(b["timestamp"]-a["timestamp"])/1e6 for a, b in zip(witness, witness[1:])]
        gap = max(gaps or [0])
        result[name + "_max_gap_s"] = gap
        if gap > max_gap:
            result["missing_evidence"].append(name + ": khoang trong du lieu qua lon")
        # Hang cuoi la bang chung phu end; gia tri sau end khong thuoc phep thu.
        return [row for row in witness if row["timestamp"] < high]

    flags = covered("estimator_status_flags", primary, 1.5)
    expected = {"cs_gps": False, "cs_gps_hgt": False, "cs_gps_yaw": False,
                "cs_ev_vel": True, "cs_in_air": True, "cs_opt_flow": False,
                "cs_fake_pos": False, "cs_fake_hgt": False,
                "cs_inertial_dead_reckoning": False}
    for row in flags:
        for key, value in expected.items():
            if key not in row:
                result["missing_evidence"].append("Thieu flag " + key)
            elif row[key] is not value:
                result["failures"].append("%.6fs: %s=%s" % (row["timestamp"]/1e6, key, row[key]))

    selectors = covered("estimator_selector_status", 0, 2.5)
    for row in selectors:
        if row.get("primary_instance") != primary:
            result["missing_evidence"].append("Primary EKF thay doi trong khoang; can doi chieu nhieu instance")
        if row.get("healthy[%d]" % primary) is not True:
            result["failures"].append("Primary EKF khong healthy trong ULog")

    aid_rows = covered("estimator_aid_src_ev_vel", primary, .8)
    for row in aid_rows:
        if row.get("fusion_enabled") is not True:
            result["failures"].append("EV aid source khong fusion_enabled")
        if row.get("estimator_instance") != primary:
            result["missing_evidence"].append("EV aid source khong khop primary")
        last = row.get("time_last_fuse", 0)
        if last <= 0 or not -200000 <= row["timestamp"] - last <= 500000:
            result["failures"].append("EV aid source khong co lan fuse moi theo nguong native")
    fused_count = sum(row.get("fused") is True for row in aid_rows)
    result.update(flags_checked=len(flags), ev_aid_rows=len(aid_rows), fused_rows=fused_count,
                  rejected_rows=sum(row.get("innovation_rejected") is True for row in aid_rows))
    if aid_rows and not fused_count:
        result["failures"].append("Khong co phep fuse EV duoc ghi trong khoang")
    if any("dropout" in warning.lower() for warning in parsed.get("warnings", [])):
        result["missing_evidence"].append("ULog co dropout; can xac dinh vi tri dropout truoc khi ket luan")
    result["failures"] = sorted(set(result["failures"]))
    result["missing_evidence"] = sorted(set(result["missing_evidence"]))
    if result["failures"]:
        result["verdict"] = "FAIL_LOGGED_INTERVAL"
    elif not result["missing_evidence"]:
        result["verdict"] = "PASS_LOGGED_INTERVAL"
    return result


def summarize(parsed, journal):
    samples = journal["samples"]
    primary = samples[-1]["selector"]["primary_instance"]
    flag_rows = parsed["rows"].get(("estimator_status_flags", primary), [])
    signatures = {(row["flags"]["timestamp"], row["flags"].get("cs_gps"),
                   row["flags"].get("cs_gps_hgt"), row["flags"].get("cs_ev_vel")) for row in samples[-5:]}
    matches = [row for row in flag_rows if (row["timestamp"], row.get("cs_gps"),
               row.get("cs_gps_hgt"), row.get("cs_ev_vel")) in signatures]
    # So khop timestamp NGUYEN us va cac co native; khong chap nhan chi trung ten file/ngay.
    if not matches:
        raise ValueError("ULog chua khop cac timestamp/co native cua luot nay. Chua ket luan tu tep nay")
    end = samples[-1]["ros_time"]
    transitions, last = [], None
    for row in flag_rows:
        key = (row.get("cs_ev_vel"), row.get("cs_gps"), row.get("cs_gps_hgt"), row.get("cs_opt_flow"))
        if key != last:
            transitions.append({"time_s": row["timestamp"] / 1e6, "EV": key[0], "GPS": key[1],
                                "GPS_height": key[2], "native_OF": key[3]})
            last = key
    visual = [row for (name, _), rows in parsed["rows"].items() if name == "vehicle_visual_odometry"
              for row in rows if end-3 <= row["timestamp"] / 1e6 <= end+0.3]
    visual.sort(key=lambda row: row["timestamp"])
    arrival = [row["timestamp"] / 1e6 for row in visual]
    stamps = [row.get("timestamp_sample", 0) / 1e6 for row in visual]
    delays = [a-b for a, b in zip(arrival, stamps)]
    gaps = [b-a for a, b in zip(arrival, arrival[1:])]
    source_gaps = [b-a for a, b in zip(stamps, stamps[1:])]
    aid = parsed["rows"].get(("estimator_aid_src_ev_vel", primary), [])
    relevant_aid = [{k: row.get(k) for k in ("timestamp", "timestamp_sample", "time_last_fuse",
                    "fusion_enabled", "fused", "innovation_rejected")} for row in aid
                    if end-.6 <= row["timestamp"] / 1e6 <= end+.5]
    events = []
    for row in parsed["rows"].get(("estimator_event_flags", primary), []):
        selected = {key: value for key, value in row.items()
                    if ("vision" in key or "ev_" in key) and value}
        if selected:
            events.append({"time_s": row["timestamp"] / 1e6, "flags": selected})
    return {"primary_from_native": primary, "exact_native_matches": len(matches),
            "native_snapshots": snapshot_report(journal), "EV_GPS_transitions": transitions,
            "FCU_visual_odometry_last_3s": {"samples": len(visual),
                "arrival_gap_max_s": max(gaps) if gaps else None,
                "measurement_age_max_s": max(delays) if delays else None,
                "measurement_age_min_s": min(delays) if delays else None,
                "sample_gap_max_s": max(source_gaps) if source_gaps else None,
                "sample_backwards_count": sum(gap < 0 for gap in source_gaps)},
            "aid_near_stop": relevant_aid, "vision_events": events,
            "logged_messages": parsed["messages"], "parameters": parsed["params"],
            "warnings": parsed["warnings"],
            "interval_verification": assess_interval(parsed, journal, primary)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("journal", nargs="?", type=Path)
    parser.add_argument("ulog", nargs="?", type=Path)
    args = parser.parse_args()
    directory = Path(__file__).resolve().parent
    try:
        path = args.journal
        if path is None:
            candidates = [path for path in directory.glob("thu_ngat_gps_*.json")
                          if re.fullmatch(r"thu_ngat_gps_\d{8}_\d{6}_\d{6}\.json", path.name)]
            if not candidates:
                raise ValueError("Khong tim thay tep ket qua thu_ngat_gps_*.json")
            path = max(candidates, key=lambda value: value.stat().st_mtime)
        journal = json.loads(path.read_text(encoding="utf-8"))
        if not journal.get("samples"):
            raise ValueError("Ban ghi khong co mau native")
        ulog, method = (args.ulog, "duong dan chi dinh") if args.ulog else find_ulog()
        start = journal.get("gps_off_start_ros", journal["samples"][0]["ros_time"])
        end = journal["samples"][-1]["ros_time"]
        print("DANG DOC:", ulog, "|", method, flush=True)
        print("CUA SO: %.3f -> %.3f giay PX4" % (start-2, end+3), flush=True)
        parsed = read_ulog(ulog, start-2, end+3)
        result = summarize(parsed, journal)
        result.update(ulog=str(ulog), native_journal=str(path), scope="Read-only diagnosis; no new flight")
        output = directory / (path.stem + "_ulog_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f") + ".json")
        output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        print("KHOP ULOG VOI NATIVE:", result["exact_native_matches"], "mau")
        print("\nNATIVE FLAGS VA AID SOURCE:")
        for row in result["native_snapshots"]:
            print(row)
        print("\nCAC LAN DOI CO EV/GPS TRONG ULOG:")
        for row in result["EV_GPS_transitions"]:
            print(row)
        print("\nVAN TOC PYTHON PX4 THUC SU NHAN TRONG 3 GIAY CUOI:")
        print(result["FCU_visual_odometry_last_3s"])
        print("\nTHONG BAO PX4:")
        for row in result["logged_messages"]:
            if any(key in row["text"].lower() for key in ("vision", "velocity", "time", "ekf")):
                print(row)
        for row in result["vision_events"][-5:]:
            print(row)
        for warning in result["warnings"]:
            print("LUU Y:", warning)
        assessment = result["interval_verification"]
        print("\nDOI CHIEU TOAN KHOANG NGAT GPS:", assessment["verdict"])
        if "duration_s" in assessment:
            print("Khoang [%.6f, %.6f): %.3f giay" %
                  (assessment["start_s"], assessment["end_exclusive_s"], assessment["duration_s"]))
            print("Flags: %s; EV aid: %s; fused: %s" %
                  (assessment["flags_checked"], assessment["ev_aid_rows"], assessment["fused_rows"]))
        for reason in assessment["failures"] + assessment["missing_evidence"]:
            print("CAN DOI CHIEU:", reason)
        if assessment["verdict"] == "PASS_LOGGED_INTERVAL":
            print("ULog khong ghi nhan mat EV, hop nhat GPS hay optical flow co san trong khoang da kiem tra.")
            print("Pham vi: ngat GPS sau khoi dau co GPS; chua phai toan bo chuyen bay khong GPS.")
        print("TEP PHAN TICH:", output)
        print("Da doc du lieu cu. Khong chay bay hay thay doi dieu kien pass cua phep thu.")
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        print("CHUA DOC DUOC:", str(exc) or "Ctrl+C")
        return 2


if __name__ == "__main__":
    sys.exit(main())
