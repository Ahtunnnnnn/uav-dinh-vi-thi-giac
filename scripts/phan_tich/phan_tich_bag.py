#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Doc rosbag NGOAI TUYEN; khong can ROS master, khong phat topic hay ra lenh bay.

python3 phan_tich_bag.py /duong/dan/kiem_tra_giu_vi_tri_....bag
Thu vien can co trong Ubuntu ROS Noetic: numpy, rosbag.
Gazebo chi dung lam du lieu doi chieu. Khong fit he so, doi dau, xoay truc
hay tu dong dich thoi gian de lam giam sai so.
"""
import argparse
from collections import Counter
import csv
import datetime
import json
from pathlib import Path
import sys

import numpy as np

ODOM = "/uav_kiem_chung/odometry"
STATUS = "/uav_kiem_chung/status"
LINKS = "/gazebo/link_states"
MODELS = "/gazebo/model_states"


def body_rotation(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(q).all() or not 0.9 < norm < 1.1:
        raise ValueError("Quaternion Gazebo khong hop le")
    x, y, z, w = q/norm
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def vector(v):
    return [v.x,v.y,v.z]


def choose_link(names, requested=None):
    if requested:
        return requested if requested in names else None
    candidates = [name for name in names if name.endswith("::base_link") and "iris" in name.lower()]
    return candidates[0] if len(candidates) == 1 else None


def clean_times(rows):
    """Giu mau cuoi cung khi cung timestamp; khong che giau clock quay lui."""
    result, duplicates = [], 0
    for row in rows:
        if result and row[0] < result[-1][0]:
            raise ValueError("Dau thoi gian quay lui trong ban ghi; can tach luot thu truoc khi so sanh")
        if result and row[0] == result[-1][0]:
            result[-1] = row
            duplicates += 1
        else:
            result.append(row)
    return np.asarray(result,dtype=float), duplicates


def rate_summary(stamps):
    stamps = np.asarray(stamps,float)
    if len(stamps) < 2:
        return {"samples":len(stamps)}
    dt = np.diff(stamps)
    positive = dt[dt>0]
    result = {"samples":int(len(stamps)),"duplicate_stamps":int(np.sum(dt==0)),
              "backward_stamps":int(np.sum(dt<0))}
    if len(positive):
        result.update(hz=(float((len(stamps)-1)/(stamps[-1]-stamps[0]))
                          if stamps[-1]>stamps[0] and not np.any(dt<0) else None),
                      max_gap_seconds=float(positive.max()),
                      p95_gap_seconds=float(np.percentile(positive,95)))
    return result


def match_reference(times, reference, max_gap=0.05):
    """Noi suy dung timestamp, chi khi co mau Gazebo hai ben du gan."""
    if len(reference) < 2:
        raise ValueError("Qua it mau Gazebo de doi chieu")
    times = np.asarray(times,float)
    rt = reference[:,0]
    index = np.searchsorted(rt,times,side="right")
    inside = (times>=rt[0]) & (times<=rt[-1])
    index = np.clip(index,1,len(rt)-1)
    left, right = index-1,index
    valid = inside & ((times-rt[left])<=max_gap) & ((rt[right]-times)<=max_gap)
    span = rt[right]-rt[left]
    if np.any(span<=0):
        raise ValueError("Timestamp Gazebo khong tang")
    fraction = (times-rt[left])/span
    values = reference[left,1:4]*(1-fraction[:,None])+reference[right,1:4]*fraction[:,None]
    return valid,values


def error_metrics(estimate, reference):
    if not len(estimate):
        raise ValueError("Khong co mau phu hop de tinh sai so")
    error = np.asarray(estimate)-np.asarray(reference)
    return {"samples":int(len(error)), "bias":np.mean(error,axis=0).tolist(),
            "rmse":np.sqrt(np.mean(error*error,axis=0)).tolist(),
            "p95_absolute_error":np.percentile(np.abs(error),95,axis=0).tolist(),
            "reference_rms":np.sqrt(np.mean(reference*reference,axis=0)).tolist(),
            "estimate_rms":np.sqrt(np.mean(estimate*estimate,axis=0)).tolist()}


def read_bag(path, requested_link=None, requested_model=None):
    import rosbag
    data = {"odom":[],"reference":[],"image_times":[],"range":[],"status":[],
            "flight":Counter(),"modes":Counter(),"counts":Counter(),"links":[],
            "models":[],"selected":None,"errors":Counter()}
    topics = [ODOM,STATUS,LINKS,MODELS,"/downward_cam/camera/image",
              "/mavros/px4flow/ground_distance","/mavros/state","/mavros/extended_state"]
    with rosbag.Bag(str(path),"r") as bag:
        data["bag_duration"] = bag.get_end_time()-bag.get_start_time()
        for topic,msg,received in bag.read_messages(topics=topics):
            t = received.to_sec()
            data["counts"][topic] += 1
            if topic == ODOM:
                if msg.child_frame_id != "base_link":
                    raise ValueError("Odometry khong o he than base_link: " + msg.child_frame_id)
                data["odom"].append([msg.header.stamp.to_sec(),t,*vector(msg.twist.twist.linear)])
            elif topic == STATUS:
                try:
                    content = json.loads(msg.data)
                    content["received_time"] = t
                    data["status"].append(content)
                except (ValueError,TypeError):
                    data["errors"]["invalid_status"] += 1
            elif topic == "/downward_cam/camera/image":
                data["image_times"].append(msg.header.stamp.to_sec())
            elif topic == "/mavros/px4flow/ground_distance":
                if np.isfinite(msg.range) and msg.min_range < msg.range < msg.max_range:
                    data["range"].append([msg.header.stamp.to_sec(),msg.range])
            elif topic == "/mavros/state":
                data["modes"]["armed="+str(msg.armed)+", mode="+msg.mode] += 1
            elif topic == "/mavros/extended_state":
                data["flight"][str(msg.landed_state)] += 1
            elif topic in (LINKS,MODELS):
                data["links" if topic==LINKS else "models"] = list(msg.name)
                if requested_model:
                    selected = requested_model if topic==MODELS and requested_model in msg.name else None
                else:
                    selected = choose_link(msg.name,requested_link) if topic==LINKS else None
                if selected is None:
                    continue
                index = msg.name.index(selected)
                pose,twist = msg.pose[index],msg.twist[index]
                q = [pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w]
                try:
                    R = body_rotation(q)
                except ValueError:
                    data["errors"]["invalid_reference_quaternion"] += 1
                    continue
                velocity_body = R.T @ np.asarray(vector(twist.linear),float)
                if not np.isfinite(velocity_body).all():
                    data["errors"]["invalid_reference_velocity"] += 1
                    continue
                data["selected"] = selected
                data["reference"].append([t,*velocity_body,*vector(pose.position)])
    return data


def analyse(data):
    if not data["odom"]:
        raise ValueError("Khong co ban tin " + ODOM)
    odom, odom_duplicates = clean_times(data["odom"])
    finite = np.isfinite(odom).all(axis=1) & (odom[:,0]>0)
    odom = odom[finite]
    if len(odom)<2:
        raise ValueError("Qua it mau van toc hop le")
    image = rate_summary(data["image_times"])
    result = {"comparison_axes":"base_link FLU: x truoc, y trai, z len",
              "duration_seconds":data["bag_duration"],"topics":dict(data["counts"]),
              "images":image,"odometry":rate_summary(odom[:,0]),
              "duplicate_odometry":odom_duplicates,"invalid_odometry":int(np.sum(~finite)),
              "mode_samples":dict(data["modes"]),"landed_state_samples":dict(data["flight"]),
              "age_to_recorder_seconds":{"median":float(np.median(odom[:,1]-odom[:,0])),
                                         "p95":float(np.percentile(odom[:,1]-odom[:,0],95)),
                                         "negative":int(np.sum(odom[:,1]<odom[:,0]))},
              "status_counts":dict(Counter(s.get("status","missing") for s in data["status"])),
              "send_to_px4_counts":dict(Counter(str(s.get("send_to_px4","missing")) for s in data["status"])),
              "notes":["Gazebo LinkStates/ModelStates khong co header: thoi gian doi chieu la luc rosbag nhan.",
                       "Khong tu dong bu tre, fit he so hay doi dau/truc de giam sai so.",
                       "Sai so nay la van toc; khong phai sai so vi tri ATE/RPE.",
                       "Ban ghi ROS nay khong tu chung minh EKF2 hop nhat du lieu hay bay khong GPS."]}
    if data["range"]:
        ranges, duplicate_range = clean_times(data["range"])
        result["range"] = {**rate_summary(ranges[:,0]),"min":float(ranges[:,1].min()),
                           "max":float(ranges[:,1].max()),"duplicate_records":duplicate_range}
    result["matched_samples"] = 0
    comparison = None
    if not data["reference"]:
        result["reference_error"] = "Khong tu chon duoc duy nhat lien ket than UAV"
        result["available_links"] = data["links"]
        result["available_models"] = data["models"]
        return result,comparison
    reference, duplicates = clean_times(data["reference"])
    valid,expected = match_reference(odom[:,0],reference)
    if not valid.any():
        result["reference_error"] = "Khong co mau Gazebo dung khoang thoi gian (nguong 0.05s)"
        return result,comparison
    estimate,truth = odom[valid,2:5],expected[valid]
    metrics = error_metrics(estimate,truth)
    result.update(reference_link=data["selected"],reference_duplicate_stamps=duplicates,
                  matched_samples=int(valid.sum()), unmatched_samples=int((~valid).sum()), metrics=metrics)
    comparison = np.column_stack([odom[valid,0],estimate,truth,estimate-truth,odom[valid,1]-odom[valid,0]])
    positions = reference[:,4:7]
    displacement = positions-positions[0]
    result["true_displacement_from_first_sample"] = {
        "max_horizontal_m":float(np.linalg.norm(displacement[:,:2],axis=1).max()),
        "vertical_peak_to_peak_m":float(np.ptp(positions[:,2]))}
    if max(metrics["reference_rms"][:2]) < 0.1:
        result["notes"].append("Chuyen dong ngang nho: chua du de ket luan dung dau truc va dung ty le khi bay ngang.")
    if data["flight"].get("2",0) == 0:
        result["notes"].append("Khong co mau landed_state=2 (IN_AIR): chua xac nhan doan UAV dang bay.")
    return result,comparison


def print_result(report):
    print("\nKET QUA DOC BAN GHI (don vi van toc: m/s)")
    print("Thoi luong: %.3f giay mo phong" % report["duration_seconds"])
    for label,key in [("Anh dau vao","images"),("Van toc Python","odometry"),("Cam bien khoang cach","range")]:
        row = report.get(key,{})
        print("%s: %s mau; tan so = %s Hz; khoang cach mau lon nhat = %s s" %
              (label,row.get("samples",0),round(row["hz"],3) if row.get("hz") else "?",
               round(row["max_gap_seconds"],4) if row.get("max_gap_seconds") else "?"))
    age = report["age_to_recorder_seconds"]
    print("Do tre toi bo ghi: trung vi %.4f s; P95 %.4f s" % (age["median"],age["p95"]))
    print("Trang thai bay:",report["mode_samples"])
    print("landed_state (1=mat dat, 2=dang bay):",report["landed_state_samples"])
    print("send_to_px4:",report["send_to_px4_counts"])
    if "metrics" in report:
        print("Nguon doi chieu:",report["reference_link"])
        print("So mau doi chieu: %d; khong ghep duoc: %d" %
              (report["matched_samples"],report["unmatched_samples"]))
        print("Truc      Lech TB       RMSE       P95|sai so|       RMS Gazebo")
        for i,name in enumerate(["X-truoc","Y-trai","Z-len"]):
            m = report["metrics"]
            print("%-8s %10.4f %10.4f %14.4f %16.4f" %
                  (name,m["bias"][i],m["rmse"][i],m["p95_absolute_error"][i],m["reference_rms"][i]))
    else:
        print("CHUA DOI CHIEU DUOC:",report.get("reference_error"))
        print("Ten link:",report.get("available_links",[]))
        print("Ten model:",report.get("available_models",[]))
    print("Ghi chu:")
    for note in report["notes"]:
        print("-",note)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag",type=Path)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--link",help="Ten link than UAV chinh xac neu khong tu chon duoc")
    group.add_argument("--model",help="Chi dung khi da xac nhan goc model trung goc than UAV")
    args = parser.parse_args()
    path = args.bag.expanduser().resolve()
    if not path.is_file() or path.suffix != ".bag":
        parser.error("Can tep .bag da ghi xong")
    try:
        data = read_bag(path,args.link,args.model)
        report,comparison = analyse(data)
    except (ImportError,ValueError,OSError) as exc:
        print("LOI:",exc)
        print("Hay chay bang python3 trong Ubuntu sau: source /opt/ros/noetic/setup.bash")
        return 2
    print_result(report)
    output = path.parent/(path.stem+"_phan_tich_"+datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    output.mkdir(exist_ok=False)
    report["bag_path"] = str(path)
    (output/"ket_qua.json").write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf-8")
    if comparison is not None:
        with (output/"doi_chieu_van_toc.csv").open("w",newline="",encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(["time_ros_s","python_vx","python_vy","python_vz","gazebo_vx","gazebo_vy",
                             "gazebo_vz","error_x","error_y","error_z","age_to_recorder_s"])
            writer.writerows(comparison.tolist())
    print("\nTHU MUC KET QUA:",output)
    return 0


if __name__ == "__main__":
    sys.exit(main())
