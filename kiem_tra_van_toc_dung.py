#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Thu NGOAI TUYEN cach tinh van toc dung tren rosbag da ghi.

Khong ket noi ROS master, khong phat van toc, khong doi tham so.
Chi dung range + tu the IMU de uoc luong. Gazebo chi dung cham sai so.
Cua so 0.8s duoc chon truoc khi doc du lieu; khong tu tim cua so hay
dich thoi gian sao cho sai so voi Gazebo nho nhat.
"""
import argparse
import bisect
import csv
import datetime
import json
import math
from pathlib import Path
import sys

import numpy as np

RANGE_OFFSET = np.array([0.0,0.0,-0.05])


def rotation(q):
    q = np.asarray(q,float)
    norm = np.linalg.norm(q)
    if not np.isfinite(q).all() or not 0.9 < norm < 1.1:
        raise ValueError("Quaternion IMU khong hop le")
    x,y,z,w = q/norm
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def quaternion_at(history, stamp, tolerance=0.08):
    if not history:
        raise ValueError("Khong co IMU")
    times = [row[0] for row in history]
    index = bisect.bisect_left(times,stamp)
    if 0 < index < len(history):
        t0,a = history[index-1]
        t1,b = history[index]
        if max(stamp-t0,t1-stamp) <= tolerance and t1 > t0:
            a,b = np.asarray(a,float),np.asarray(b,float)
            a,b = a/np.linalg.norm(a),b/np.linalg.norm(b)
            dot = float(a@b)
            if dot < 0:
                b,dot = -b,-dot
            fraction = (stamp-t0)/(t1-t0)
            dot = float(np.clip(dot,-1,1))
            if dot > 0.9995:
                q = a+fraction*(b-a)
            else:
                angle = math.acos(dot)
                q = (math.sin((1-fraction)*angle)*a+math.sin(fraction*angle)*b)/math.sin(angle)
            return q/np.linalg.norm(q)
    candidates = history[max(0,index-1):min(len(history),index+1)]
    if not candidates:
        raise ValueError("IMU khong phu hop")
    nearest = min(candidates,key=lambda row:abs(row[0]-stamp))
    if abs(nearest[0]-stamp)>tolerance:
        raise ValueError("IMU qua xa moc do khoang cach")
    return np.asarray(nearest[1],float)


def fit_vertical_velocity(imu, ranges, stamp, window=0.8):
    """Fit do cao bac hai tren cac mau range co timestamp KHONG SAU stamp.

Dao ham da thuc tai chinh stamp; khong gan van toc uoc luong o giua
cua so vao mot timestamp moi. Mo hinh chuyen dong co gia toc gan hang
trong cua so: can kiem tra them do tre/sai so khi chuyen dong nhanh.
"""
    heights = []
    for t,distance in ranges:
        if not stamp-window <= t <= stamp or not np.isfinite(distance):
            continue
        try:
            R = rotation(quaternion_at(imu,t))
        except ValueError:
            continue
        cosine = R[2,2]
        if cosine < math.cos(math.radians(20)):
            continue
        # Do cao goc body so voi mat phang; goc cao tuyet doi khong can biet.
        height = distance*cosine-(R@RANGE_OFFSET)[2]
        heights.append([t,height])
    if len(heights)<6:
        raise ValueError("Chua du 6 mau range/IMU cho cua so tinh van toc dung")
    rows = np.asarray(heights,float)
    if np.any(np.diff(rows[:,0])<=0):
        raise ValueError("Timestamp range khong tang")
    if rows[-1,0]-rows[0,0]<0.45 or stamp-rows[-1,0]>0.15:
        raise ValueError("Cua so range qua ngan hoac mau cuoi qua cu")
    if np.max(np.diff(rows[:,0]))>0.22:
        raise ValueError("Khoang trong du lieu range qua lon")
    x = rows[:,0]-stamp
    A = np.column_stack([np.ones(len(x)),x,0.5*x*x])
    y = rows[:,1]
    keep = np.ones(len(x),dtype=bool)
    for _ in range(2):
        coefficients,_,rank,_ = np.linalg.lstsq(A[keep],y[keep],rcond=None)
        if rank<3:
            raise ValueError("Khong du thong tin de fit do cao")
        residual = y-A@coefficients
        center = np.median(residual[keep])
        scale = max(0.02,1.4826*float(np.median(np.abs(residual[keep]-center))))
        updated = np.abs(residual-center)<=3*scale
        if int(updated.sum())<6:
            raise ValueError("Qua it mau range dong thuan")
        if np.array_equal(updated,keep):
            break
        keep = updated
    coefficients,_,rank,_ = np.linalg.lstsq(A[keep],y[keep],rcond=None)
    kept_times = rows[keep,0]
    if rank<3 or np.ptp(kept_times)<0.45 or stamp-kept_times[-1]>0.15:
        raise ValueError("Cua so sau loc range khong hop le")
    residual = y[keep]-A[keep]@coefficients
    variance_height = max(0.02**2,float(residual@residual)/max(1,len(residual)-3))
    parameter_covariance = variance_height*np.linalg.pinv(A[keep].T@A[keep])
    variance_velocity = max(0.1**2,float(parameter_covariance[1,1]))
    velocity = float(coefficients[1])
    if not np.isfinite(velocity) or abs(velocity)>3:
        raise ValueError("Van toc dung uoc luong bat thuong")
    return velocity,variance_velocity,{"samples":int(keep.sum()),"span":float(np.ptp(kept_times)),
                                       "range_age":float(stamp-kept_times[-1])}


def read_recording(path,link):
    import rosbag
    imu,ranges,odometry,reference = [],[],[],[]
    topics = ["/mavros/imu/data","/mavros/px4flow/ground_distance",
              "/uav_kiem_chung/odometry","/gazebo/link_states"]
    names = []
    with rosbag.Bag(str(path),"r") as bag:
        for topic,msg,received in bag.read_messages(topics=topics):
            if topic == topics[0]:
                if msg.header.frame_id != "base_link" or msg.orientation_covariance[0]<0:
                    continue
                q = [msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w]
                try:
                    rotation(q)
                except ValueError:
                    continue
                imu.append((msg.header.stamp.to_sec(),np.asarray(q,float)))
            elif topic == topics[1]:
                if np.isfinite(msg.range) and msg.min_range<msg.range<msg.max_range:
                    ranges.append((msg.header.stamp.to_sec(),float(msg.range)))
            elif topic == topics[2]:
                if msg.child_frame_id != "base_link":
                    raise ValueError("Odometry khong o he than base_link")
                v = msg.twist.twist.linear
                odometry.append((msg.header.stamp.to_sec(),np.array([v.x,v.y,v.z])))
            else:
                names = list(msg.name)
                if link in names:
                    reference.append([received.to_sec(),msg.twist[names.index(link)].linear.z])
    if not reference:
        raise ValueError("Khong tim thay link doi chieu. Cac link: "+str(names))
    return imu,ranges,odometry,reference


def ordered_unique(rows):
    result = []
    for row in rows:
        if result and row[0]<result[-1][0]:
            raise ValueError("Dong ho quay lui: can tach luot thu")
        if result and row[0]==result[-1][0]:
            result[-1] = row
        else:
            result.append(row)
    return result


def metrics(values,truth):
    error = np.asarray(values)-np.asarray(truth)
    return {"bias":float(np.mean(error)),"rmse":float(np.sqrt(np.mean(error**2))),
            "p95":float(np.percentile(np.abs(error),95))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag",type=Path)
    parser.add_argument("--link",default="iris_opt_flow::iris::base_link")
    args = parser.parse_args()
    path = args.bag.expanduser().resolve()
    try:
        imu,ranges,odometry,reference = read_recording(path,args.link)
        imu,ranges,odometry,reference = [ordered_unique(rows) for rows in (imu,ranges,odometry,reference)]
        if min(len(imu),len(ranges),len(odometry),len(reference))<2:
            raise ValueError("Thieu du lieu trong bag")
        rt = np.array([row[0] for row in reference])
        rv = np.array([row[1] for row in reference])
        output,skipped = [],0
        for stamp,body_velocity in odometry:
            index = int(np.searchsorted(rt,stamp,side="right"))
            if index==0 or index>=len(rt) or max(stamp-rt[index-1],rt[index]-stamp)>0.05:
                skipped += 1
                continue
            try:
                corrected,variance,details = fit_vertical_velocity(imu,ranges,stamp)
                R = rotation(quaternion_at(imu,stamp))
            except ValueError:
                skipped += 1
                continue
            old_world_z = float((R@body_velocity)[2])
            truth = float(np.interp(stamp,rt,rv))
            if not np.isfinite([old_world_z,corrected,truth]).all():
                skipped += 1
                continue
            output.append([stamp,old_world_z,corrected,truth,old_world_z-truth,
                           corrected-truth,variance,details["samples"],details["span"]])
        if len(output)<10:
            raise ValueError("Qua it mau doi chieu sau kiem tra timestamp/range")
        array = np.asarray(output,float)
        old,new = metrics(array[:,1],array[:,3]),metrics(array[:,2],array[:,3])
        result = {"bag":str(path),"reference_link":args.link,"matched":len(output),"skipped":skipped,
                  "window_seconds":0.8,"old_world_vertical":old,"new_world_vertical":new,
                  "reference_vertical_rms":float(np.sqrt(np.mean(array[:,3]**2))),
                  "limitations":["Chi kiem tra ngoai tuyen; chua thay doi van toc dang phat.",
                                 "So sanh cung phuong thang dung the gioi, don vi m/s.",
                                 "Z cu doi tu body sang world bang IMU tai timestamp ban tin, co sai khac noi suy nho.",
                                 "LinkStates khong co header; dung timestamp nhan cua rosbag, khong tu bu tre.",
                                 "Fit chi lay range co timestamp khong sau moc do. IMU duoc noi suy tu bag day du.",
                                 "Can kiem tra lai truc tiep va khi tang/giam do cao; khong chung minh fusion EKF2."]}
        print("\nKIEM TRA VAN TOC DUNG NGOAI TUYEN (m/s)")
        print("So mau doi chieu: %d; bo qua: %d" % (len(output),skipped))
        print("Cua so xu huong do cao: 0.8 s; danh gia tai timestamp van toc")
        print("Cach tinh                 Lech TB        RMSE       P95|sai so|")
        for label,values in [("Chenh lech hai anh (cu)",old),("Xu huong nhieu mau (moi)",new)]:
            print("%-26s %9.4f %11.4f %14.4f" % (label,values["bias"],values["rmse"],values["p95"]))
        print("RMS van toc dung Gazebo: %.4f m/s" % result["reference_vertical_rms"])
        print("Chua thay doi chuong trinh dang chay; chua gui PX4.")
        if new["rmse"]>=old["rmse"]:
            print("CHUA CAI THIEN RMSE: can kiem tra du lieu truoc khi ap dung.")
        print("Can thu truc tiep va thu doi do cao de danh gia them do tre.")
        folder = path.parent/(path.stem+"_kiem_tra_z_"+datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        folder.mkdir(exist_ok=False)
        (folder/"ket_qua.json").write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding="utf-8")
        with (folder/"doi_chieu_z.csv").open("w",newline="",encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(["time_ros_s","old_world_vz","new_world_vz","gazebo_world_vz",
                             "old_error","new_error","new_variance","fit_samples","fit_span_s"])
            writer.writerows(output)
        print("THU MUC KET QUA:",folder)
        return 0
    except (ImportError,ValueError,OSError) as exc:
        print("LOI:",exc)
        return 2


if __name__ == "__main__":
    sys.exit(main())

