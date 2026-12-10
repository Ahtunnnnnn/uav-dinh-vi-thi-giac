#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped, TwistWithCovarianceStamped
from std_msgs.msg import Float64
from cv_bridge import CvBridge
import cv2
import numpy as np
import tf.transformations
import time

bridge = CvBridge()

# --- BIẾN TOÀN CỤC ---
old_gray = None
p0 = None
color = np.random.randint(0, 255, (100, 3)) 
mask = None 
focal_length = 433.0 
last_time = 0.0

current_altitude = 1.0 # Giá trị dự phòng tránh chia/nhân 0
current_roll = 0.0
current_pitch = 0.0
last_roll = 0.0
last_pitch = 0.0

feature_params = dict(maxCorners=100, qualityLevel=0.3, minDistance=7, blockSize=7)
lk_params = dict(winSize=(15, 15), maxLevel=2, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 10, 0.03))

# Khởi tạo Publisher gửi vận tốc cho bộ lọc EKF2
vision_pub = rospy.Publisher('/mavros/vision_speed/speed_twist', TwistWithCovarianceStamped, queue_size=10)

def pose_callback(msg):
    global current_roll, current_pitch
    quaternion = (msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w)
    euler = tf.transformations.euler_from_quaternion(quaternion)
    current_roll = euler[0]
    current_pitch = euler[1]

def alt_callback(msg):
    global current_altitude
    # Lấy độ cao tương đối (chuẩn xác hơn khi không có GPS)
    if msg.data > 0.1:
        current_altitude = msg.data

def image_callback(msg):
    global old_gray, p0, mask, color, last_time, last_roll, last_pitch
    
    try:
        cv2_img = bridge.imgmsg_to_cv2(msg, "mono8")
        frame_gray = cv2.resize(cv2_img, (500, 500))
        frame_color = cv2.cvtColor(frame_gray, cv2.COLOR_GRAY2BGR)
        current_time = time.time()

        if old_gray is None:
            old_gray = frame_gray.copy()
            p0 = cv2.goodFeaturesToTrack(old_gray, mask=None, **feature_params)
            mask = np.zeros_like(frame_color)
            last_time = current_time
            last_roll = current_roll
            last_pitch = current_pitch
        else:
            dt = current_time - last_time
            if p0 is not None and len(p0) > 0 and dt > 0:
                p1, st, err = cv2.calcOpticalFlowPyrLK(old_gray, frame_gray, p0, None, **lk_params)
                good_new = p1[st == 1]
                good_old = p0[st == 1]
                
                # --- TÍCH HỢP BỘ LỌC RANSAC TẠI ĐÂY ---
                if len(good_new) >= 4:
                    # Tính ma trận Homography để tìm các điểm đồng nhất (inliers)
                    H, inliers = cv2.findHomography(good_old, good_new, cv2.RANSAC, 3.0)
                    if inliers is not None:
                        good_new_ransac = good_new[inliers.flatten() == 1]
                        good_old_ransac = good_old[inliers.flatten() == 1]
                    else:
                        good_new_ransac = good_new
                        good_old_ransac = good_old
                else:
                    good_new_ransac = good_new
                    good_old_ransac = good_old
                # --------------------------------------

                if len(good_new_ransac) > 0:
                    dx_pixel = np.mean(good_new_ransac[:, 0] - good_old_ransac[:, 0])
                    dy_pixel = np.mean(good_new_ransac[:, 1] - good_old_ransac[:, 1])
                    
                    omega_x = (current_roll - last_roll) / dt
                    omega_y = (current_pitch - last_pitch) / dt
                    
                    # Phương trình động học quy đổi Pixel sang m/s (có bù trừ góc quay IMU)
                    flow_rate_x = (dx_pixel / focal_length) / dt
                    flow_rate_y = (dy_pixel / focal_length) / dt
                    
                    v_x = (flow_rate_x - omega_y) * current_altitude
                    v_y = (flow_rate_y + omega_x) * current_altitude
                    
                    print(f"Vx: {v_x: .2f} m/s | Vy: {v_y: .2f} m/s | Alt: {current_altitude:.2f} m")
                    
                    # Đóng gói và gửi dữ liệu vào MAVROS EKF2
                    twist_msg = TwistWithCovarianceStamped()
                    twist_msg.header.stamp = rospy.Time.now()
                    # Chuyển đổi hệ tọa độ Ảnh sang hệ tọa độ Drone (Forward-Left-Up)
                    twist_msg.twist.twist.linear.x = -v_y  
                    twist_msg.twist.twist.linear.y = -v_x  
                    vision_pub.publish(twist_msg)
                    
                    # Vẽ các vector quỹ đạo đã được lọc sạch nhiễu
                    for i, (new, old) in enumerate(zip(good_new_ransac, good_old_ransac)):
                        a, b = new.ravel()
                        c, d = old.ravel()
                        # Xử lý an toàn để không bị lỗi tràn mảng màu (index out of bounds)
                        color_idx = i % 100 
                        mask = cv2.line(mask, (int(a), int(b)), (int(c), int(d)), color[color_idx].tolist(), 2)
                        frame_color = cv2.circle(frame_color, (int(a), int(b)), 5, color[color_idx].tolist(), -1)
                    
                    img_out = cv2.add(frame_color, mask)
                    old_gray = frame_gray.copy()
                    p0 = good_new_ransac.reshape(-1, 1, 2)
                    last_time = current_time
                    last_roll = current_roll
                    last_pitch = current_pitch
                    
                    if len(p0) < 10:
                        p0 = cv2.goodFeaturesToTrack(old_gray, mask=None, **feature_params)
                        mask = np.zeros_like(frame_color) 
                        
                    cv2.imshow("Camera UAV (Optical Flow)", img_out)
            else:
                p0 = cv2.goodFeaturesToTrack(old_gray, mask=None, **feature_params)
                mask = np.zeros_like(frame_color)
                cv2.imshow("Camera UAV (Optical Flow)", frame_color)

        cv2.waitKey(1)
        
    except Exception as e:
        pass

def main():
    rospy.init_node('camera_viewer', anonymous=True)
    rospy.Subscriber("/downward_cam/camera/image", Image, image_callback)
    rospy.Subscriber('/mavros/local_position/pose', PoseStamped, pose_callback)
    rospy.Subscriber('/mavros/global_position/rel_alt', Float64, alt_callback)
    
    print("Thuật toán Vận tốc & Publisher EKF2 đã chạy! Đang gửi dữ liệu xuống MAVROS...")
    rospy.spin()

if __name__ == '__main__':
    main()
