#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BAN V2 cho iris_opt_flow: bo sung fit van toc dung tu range 0.8s.

Mac dinh CHI xuat /uav_kiem_chung/odometry, khong gui PX4, khong arm,
khong doi tham so. Chi dung tren mo phong mat dat phang cua de tai.
Khong doc vi tri/van toc PX4 hay Gazebo de tao phep do.

Lap dat can KIEM CHUNG: theo cac SDF da doc, truc anh sang base_link
FLU la diag(1,-1,-1); camera o (0.05,0,-0.05)m, lidar o (0,0,-0.05)m.
Sai lap dat se lam sai van toc. Kiem tra chieu bang du lieu doi chung
truoc khi bat send_to_px4. Khong phai he VIO day du hay SLAM.
"""
import bisect
from collections import deque
import json
import math
import threading

import numpy as np
from kiem_tra_van_toc_dung import fit_vertical_velocity


R_OPTICAL_TO_BODY = np.diag([1.0, -1.0, -1.0])
CAMERA_OFFSET = np.array([0.05, 0.0, -0.05])
RANGE_OFFSET = np.array([0.0, 0.0, -0.05])


def rotation(q):
    """Quaternion ROS [x,y,z,w] -> ma tran quay body FLU sang ENU."""
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(q).all() or not 0.9 < norm < 1.1:
        raise ValueError("Quaternion IMU khong hop le")
    x, y, z, w = q / norm
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def slerp(a, b, fraction):
    a, b = np.asarray(a, float), np.asarray(b, float)
    a, b = a/np.linalg.norm(a), b/np.linalg.norm(b)
    dot = float(a @ b)
    if dot < 0:
        b, dot = -b, -dot
    dot = np.clip(dot, -1.0, 1.0)
    if dot > 0.9995:
        q = a + fraction*(b-a)
        return q/np.linalg.norm(q)
    angle = math.acos(dot)
    return (math.sin((1-fraction)*angle)*a + math.sin(fraction*angle)*b)/math.sin(angle)


def sample(history, stamp, tolerance, quaternion=False):
    rows = list(history)
    if not rows:
        raise ValueError("Chua co du lieu " + ("IMU" if quaternion else "khoang cach"))
    times = [row[0] for row in rows]
    index = bisect.bisect_left(times, stamp)
    if 0 < index < len(rows):
        t0, a = rows[index-1]
        t1, b = rows[index]
        if max(stamp-t0, t1-stamp) <= tolerance and t1 > t0:
            fraction = (stamp-t0)/(t1-t0)
            value = slerp(a, b, fraction) if quaternion else a + fraction*(b-a)
            return value, max(stamp-t0, t1-stamp)
    nearest = min(rows, key=lambda row: abs(row[0]-stamp))
    skew = abs(nearest[0]-stamp)
    if skew > tolerance:
        raise ValueError("Du lieu " + ("IMU" if quaternion else "khoang cach") + " khong cung thoi diem anh")
    return nearest[1], skew


def camera_height(distance, body_to_world):
    # Cam bien do doc theo -Z cua body; bu nghieng va lech vi tri camera/lidar.
    cosine = body_to_world[2, 2]
    if cosine < math.cos(math.radians(20)):
        raise ValueError("Goc nghieng vuot 20 do: bo phep do")
    height = float(distance*cosine + (body_to_world @ (CAMERA_OFFSET-RANGE_OFFSET))[2])
    if height < 0.2:
        raise ValueError("Camera qua gan mat dat")
    return height


def ground_vectors(normalized_points, body_to_world, height):
    rays = np.column_stack([normalized_points, np.ones(len(normalized_points))])
    rays_world = rays @ (body_to_world @ R_OPTICAL_TO_BODY).T
    if np.any(rays_world[:, 2] > -0.2):
        raise ValueError("Tia camera khong huong xuong mat dat")
    return rays_world * (-height/rays_world[:, 2:3])


def estimate_velocity(old_points, new_points, old_q, new_q, old_range, new_range, dt):
    old_R, new_R = rotation(old_q), rotation(new_q)
    old_h = camera_height(old_range, old_R)
    new_h = camera_height(new_range, new_R)
    old_ground = ground_vectors(old_points, old_R, old_h)
    new_ground = ground_vectors(new_points, new_R, new_h)
    # Cung mot diem dat: cam_old + vector_old = cam_new + vector_new.
    # Tru chuyen dong do lech tam camera de lay van toc tai goc body.
    offset_change = (new_R-old_R) @ CAMERA_OFFSET
    velocities = (old_ground-new_ground-offset_change)/dt
    velocity_world = np.median(velocities, axis=0)
    # Thanh phan dung duoc tinh tu do cao/range, khong gan bang 0.
    velocity_world[2] = (new_h-old_h-offset_change[2])/dt
    middle_R = rotation(slerp(old_q, new_q, 0.5))
    velocity_body = middle_R.T @ velocity_world
    scatter = 1.4826*np.median(np.abs(velocities-velocity_world), axis=0)
    # Gia tri khoi dau de thu nghiem, CHUA phai hiep phuong sai da hieu chuan.
    sigma = np.maximum(scatter, [0.20, 0.20, max(0.30, math.sqrt(2)*0.03/dt)])
    covariance_body = middle_R.T @ np.diag(sigma*sigma) @ middle_R
    return velocity_body, covariance_body, old_h, new_h



def replace_vertical_component(velocity_body, covariance_body, old_q, new_q, vz_world, variance):
    """Thay phep do phuong dung, giu nguyen hai thanh phan ngang THE GIOI.

    Khi UAV nghieng, Z the gioi khong trung Z than: phai quay ca vector
    va covariance, khong chi gan lai truong twist.linear.z.
    """
    if not np.isfinite([vz_world,variance]).all() or variance <= 0:
        raise ValueError("Phep do van toc dung khong hop le")
    R = rotation(slerp(old_q,new_q,0.5))
    velocity_world = R @ velocity_body
    covariance_world = R @ covariance_body @ R.T
    velocity_world[2] = vz_world
    covariance_world[2,:] = 0.0
    covariance_world[:,2] = 0.0
    covariance_world[2,2] = variance
    return R.T @ velocity_world, R.T @ covariance_world @ R


class CameraVelocity:
    def __init__(self):
        import cv2
        import rospy
        from cv_bridge import CvBridge
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Image, CameraInfo, Imu, Range
        from std_msgs.msg import String
        self.cv, self.ros = cv2, rospy
        self.Odometry, self.String = Odometry, String
        self.bridge = CvBridge()
        self.lock = threading.RLock()
        self.processing = threading.Lock()
        self.imu, self.ranges = deque(maxlen=1200), deque(maxlen=300)
        self.calibration = None
        self.previous = None
        self.side = 500  # Giu kich thuoc xu ly cu; K duoc ty le hoa dung.
        self.max_age = float(rospy.get_param("~max_age", 0.4))
        self.send = bool(rospy.get_param("~send_to_px4", False))
        self.feature = dict(maxCorners=100, qualityLevel=0.3, minDistance=7, blockSize=7)
        self.lk = dict(winSize=(15,15), maxLevel=2,
                       criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT,10,0.03))
        self.status_pub = rospy.Publisher("/uav_kiem_chung/status", String, queue_size=1)
        self.output = "/mavros/odometry/out" if self.send else "/uav_kiem_chung/odometry"
        if self.send:
            self.check_px4_configuration()
        self.pub = rospy.Publisher(self.output, Odometry, queue_size=1)
        rospy.Subscriber("/mavros/imu/data", Imu, self.on_imu, queue_size=200)
        rospy.Subscriber("/mavros/px4flow/ground_distance", Range, self.on_range, queue_size=50)
        rospy.Subscriber("/downward_cam/camera/camera_info", CameraInfo, self.on_info, queue_size=1)
        rospy.Subscriber("/downward_cam/camera/image", Image, self.on_image,
                         queue_size=1, buff_size=4*1024*1024)
        rospy.loginfo("KENH XUAT: %s | send_to_px4=%s", self.output, self.send)
        rospy.loginfo("BAN V2: van toc dung tu cua so range 0.8s; camera + IMU + range.")

    def check_px4_configuration(self):
        from mavros_msgs.srv import ParamGet
        import tf2_ros
        ros = self.ros
        ros.wait_for_service("/mavros/param/get", timeout=8)
        get = ros.ServiceProxy("/mavros/param/get", ParamGet)
        for name, accepted in [("EKF2_EV_CTRL", {4}), ("EKF2_HGT_REF", {0,2})]:
            result = get(param_id=name)
            if not result.success or result.value.integer not in accepted:
                raise RuntimeError("Chua du dieu kien gui PX4: kiem tra " + name)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        for target, source in [("odom_ned","odom"), ("base_link_frd","base_link")]:
            self.tf_buffer.lookup_transform(target, source, ros.Time(0), ros.Duration(5))
        # Khong sua tham so o day; can kiem tra la nguoi dung da chon dung frames.
        if ros.get_param("/mavros/odometry/fcu/odom_parent_id_des", "odom") != "odom":
            raise RuntimeError("Khac cau hinh odom da kiem tra")
        if ros.get_param("/mavros/odometry/fcu/odom_child_id_des", "base_link") != "base_link":
            raise RuntimeError("Khac cau hinh base_link da kiem tra")

    def report(self, reason, **values):
        content = {"status": reason, "send_to_px4": self.send, "version": "v2_vertical_fit"}
        content.update(values)
        self.status_pub.publish(self.String(data=json.dumps(content, ensure_ascii=False)))
        if reason == "OK":
            self.ros.loginfo_throttle(1.0, json.dumps(content, ensure_ascii=False))
        else:
            self.ros.logwarn_throttle(1.0, reason)

    def on_info(self, msg):
        if msg.width <= 0 or msg.height <= 0 or msg.K[0] <= 0 or msg.K[4] <= 0:
            return
        if msg.distortion_model not in ("plumb_bob", "rational_polynomial"):
            return
        with self.lock:
            self.calibration = (msg.width, msg.height,
                                np.asarray(msg.K, float).reshape(3,3), np.asarray(msg.D, float))

    def on_imu(self, msg):
        if msg.header.frame_id != "base_link" or msg.orientation_covariance[0] < 0:
            return
        q = np.array([msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w])
        try:
            rotation(q)
        except ValueError:
            return
        self.add(self.imu, msg.header.stamp.to_sec(), q)

    def on_range(self, msg):
        if not math.isfinite(msg.range) or not msg.min_range < msg.range < msg.max_range:
            return
        self.add(self.ranges, msg.header.stamp.to_sec(), float(msg.range))

    def add(self, history, stamp, value):
        if stamp <= 0:
            return
        with self.lock:
            if history and stamp < history[-1][0]:
                # Clock quay lui: loai bo du lieu truoc reset.
                self.imu.clear()
                self.ranges.clear()
                self.previous = None
            if history and stamp == history[-1][0]:
                history[-1] = (stamp,value)
            else:
                history.append((stamp,value))

    def reset(self, gray, stamp, quaternion, distance):
        points = self.cv.goodFeaturesToTrack(gray, mask=None, **self.feature)
        self.previous = (gray, points, stamp, quaternion, distance)

    def on_image(self, msg):
        if not self.processing.acquire(blocking=False):
            return
        try:
            self.process(msg)
        except (ValueError, self.cv.error) as exc:
            self.previous = None
            self.report(str(exc))
        except Exception as exc:
            self.previous = None
            self.ros.logerr_throttle(1.0, "Loi xu ly anh: %s", str(exc))
        finally:
            self.processing.release()

    def process(self, msg):
        stamp = msg.header.stamp.to_sec()
        age = self.ros.Time.now().to_sec()-stamp
        if stamp <= 0 or age < -0.05 or age > self.max_age:
            raise ValueError("Anh tre hoac khac dong ho ROS")
        with self.lock:
            if self.calibration is None:
                raise ValueError("Dang cho camera_info")
            width, height, native_K, distortion = self.calibration
            q, imu_skew = sample(self.imu, stamp, 0.08, quaternion=True)
            distance, range_skew = sample(self.ranges, stamp, 0.15)
            imu_rows, range_rows = list(self.imu), list(self.ranges)
        if (msg.width,msg.height) != (width,height):
            raise ValueError("camera_info khong khop kich thuoc anh")
        frame = self.bridge.imgmsg_to_cv2(msg, "mono8")
        gray = self.cv.resize(frame, (self.side,self.side))
        K = native_K.copy()
        K[0,:] *= self.side/float(width)
        K[1,:] *= self.side/float(height)
        if self.previous is None:
            self.reset(gray, stamp, q, distance)
            self.report("Khoi tao diem theo doi")
            return
        old_gray, old_points, old_stamp, old_q, old_range = self.previous
        dt = stamp-old_stamp
        if not 0.005 <= dt <= 0.3:
            self.reset(gray, stamp, q, distance)
            self.report("Khoang thoi gian hai anh khong phu hop")
            return
        if old_points is None or len(old_points) < 8:
            self.reset(gray, stamp, q, distance)
            self.report("Khong du 8 diem de tinh van toc")
            return
        tracked, status, _ = self.cv.calcOpticalFlowPyrLK(old_gray,gray,old_points,None,**self.lk)
        if tracked is None or status is None:
            raise ValueError("Khong theo doi duoc diem")
        a = old_points.reshape(-1,2)[status.ravel()==1]
        b = tracked.reshape(-1,2)[status.ravel()==1]
        finite = np.isfinite(a).all(axis=1) & np.isfinite(b).all(axis=1)
        a, b = a[finite], b[finite]
        if len(a) < 8:
            raise ValueError("Con duoi 8 diem theo doi hop le")
        _, inliers = self.cv.findHomography(a,b,self.cv.RANSAC,3.0)
        if inliers is None:
            raise ValueError("RANSAC khong tim duoc mo hinh")
        keep = inliers.ravel().astype(bool)
        count, ratio = int(keep.sum()), float(keep.mean())
        if count < 8 or ratio < 0.5:
            raise ValueError("Qua it diem dong thuan RANSAC")
        a, b = a[keep], b[keep]
        an = self.cv.undistortPoints(a.reshape(-1,1,2),K,distortion).reshape(-1,2)
        bn = self.cv.undistortPoints(b.reshape(-1,1,2),K,distortion).reshape(-1,2)
        velocity, cov, old_h, new_h = estimate_velocity(an,bn,old_q,q,old_range,distance,dt)
        output_stamp = (stamp+old_stamp)/2.0
        vz_fit, vz_variance, vz_details = fit_vertical_velocity(imu_rows,range_rows,output_stamp)
        velocity, cov = replace_vertical_component(velocity,cov,old_q,q,vz_fit,vz_variance)
        if not np.isfinite(velocity).all() or np.linalg.norm(velocity) > 3.0:
            raise ValueError("Van toc bat thuong: bo phep do")
        measurement_age = self.ros.Time.now().to_sec()-output_stamp
        if not 0 <= measurement_age <= self.max_age:
            raise ValueError("Ket qua xu ly da qua tre")
        odom = self.Odometry()
        odom.header.stamp = self.ros.Time.from_sec(output_stamp)
        odom.header.frame_id, odom.child_frame_id = "odom", "base_link"
        # Chi la phep do van toc: khong cung cap vi tri hoac huong tu thi giac.
        odom.pose.pose.position.x = float("nan")
        odom.pose.pose.position.y = float("nan")
        odom.pose.pose.position.z = float("nan")
        odom.pose.pose.orientation.w = 1.0  # Placeholder KHONG duoc bat fusion yaw/pose.
        for index in (0,7,14,21,28,35):
            odom.pose.covariance[index] = 1e6
        odom.twist.twist.linear.x = float(velocity[0])
        odom.twist.twist.linear.y = float(velocity[1])
        odom.twist.twist.linear.z = float(velocity[2])
        for i in range(3):
            for j in range(3):
                odom.twist.covariance[i*6+j] = float(cov[i,j])
        for index in (21,28,35):
            odom.twist.covariance[index] = 1e3
        self.pub.publish(odom)
        self.report("OK", vx=round(float(velocity[0]),3), vy=round(float(velocity[1]),3),
                    vz=round(float(velocity[2]),3), height=round(new_h,3), dt=round(dt,4),
                    inliers=count, ratio=round(ratio,2), age=round(measurement_age,3),
                    imu_skew=round(imu_skew,4), range_skew=round(range_skew,4),
                    focal=round(float(K[0,0]),2), measurement_stamp=round(output_stamp,6),
                    vz_fit_world=round(vz_fit,3), vz_fit_sigma=round(math.sqrt(vz_variance),3),
                    vz_fit_samples=vz_details["samples"], vz_fit_span=round(vz_details["span"],3))
        if count < 15:
            self.reset(gray,stamp,q,distance)
        else:
            self.previous = (gray,b.reshape(-1,1,2),stamp,q,distance)


def main():
    import rospy
    rospy.init_node("camera_velocity_check", anonymous=False)
    CameraVelocity()
    rospy.spin()


if __name__ == "__main__":
    main()

