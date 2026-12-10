#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Tao camera_velocity_check_v2.py tu ban v1, giu nguyen tep goc.

Dat tep nay cung thu muc camera_velocity_check.py va kiem_tra_van_toc_dung.py.
Chay: python3 ~/uav_kiem_chung/tao_ban_v2.py
Khong chay ROS, khong sua tham so, khong gui du lieu vao PX4.
"""
import ast
from pathlib import Path
import sys


REFINEMENT = '''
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


'''


def build_v2(source):
    replacements = [
        ("import numpy as np\n", "import numpy as np\nfrom kiem_tra_van_toc_dung import fit_vertical_velocity\n"),
        ("class CameraVelocity:\n", REFINEMENT+"class CameraVelocity:\n"),
        ('content = {"status": reason, "send_to_px4": self.send}',
         'content = {"status": reason, "send_to_px4": self.send, "version": "v2_vertical_fit"}'),
        ('rospy.loginfo("Ban thu moi: camera + IMU + range. Khong doc van toc/vi tri PX4 de tao phep do.")',
         'rospy.loginfo("BAN V2: van toc dung tu cua so range 0.8s; camera + IMU + range.")'),
        ('            distance, range_skew = sample(self.ranges, stamp, 0.15)\n',
         '            distance, range_skew = sample(self.ranges, stamp, 0.15)\n'
         '            imu_rows, range_rows = list(self.imu), list(self.ranges)\n'),
        ('        velocity, cov, old_h, new_h = estimate_velocity(an,bn,old_q,q,old_range,distance,dt)\n'
         '        if not np.isfinite(velocity).all() or np.linalg.norm(velocity) > 3.0:\n'
         '            raise ValueError("Van toc bat thuong: bo phep do")\n'
         '        output_stamp = (stamp+old_stamp)/2.0\n',
         '        velocity, cov, old_h, new_h = estimate_velocity(an,bn,old_q,q,old_range,distance,dt)\n'
         '        output_stamp = (stamp+old_stamp)/2.0\n'
         '        vz_fit, vz_variance, vz_details = fit_vertical_velocity(imu_rows,range_rows,output_stamp)\n'
         '        velocity, cov = replace_vertical_component(velocity,cov,old_q,q,vz_fit,vz_variance)\n'
         '        if not np.isfinite(velocity).all() or np.linalg.norm(velocity) > 3.0:\n'
         '            raise ValueError("Van toc bat thuong: bo phep do")\n'),
        ('                    focal=round(float(K[0,0]),2))\n',
         '                    focal=round(float(K[0,0]),2), measurement_stamp=round(output_stamp,6),\n'
         '                    vz_fit_world=round(vz_fit,3), vz_fit_sigma=round(math.sqrt(vz_variance),3),\n'
         '                    vz_fit_samples=vz_details["samples"], vz_fit_span=round(vz_details["span"],3))\n'),
    ]
    for old,new in replacements:
        if source.count(old) != 1:
            raise ValueError("Tep v1 khac ban da kiem tra; dung lai de tranh sua nham: "+old[:90])
        source = source.replace(old,new,1)
    source = source.replace('"""Ban thu moi cho iris_opt_flow: camera + IMU + cam bien khoang cach.',
                            '"""BAN V2 cho iris_opt_flow: bo sung fit van toc dung tu range 0.8s.',1)
    ast.parse(source)
    return source


def main():
    directory = Path(__file__).resolve().parent
    original = directory/"camera_velocity_check.py"
    helper = directory/"kiem_tra_van_toc_dung.py"
    output = directory/"camera_velocity_check_v2.py"
    if not original.is_file() or not helper.is_file():
        print("LOI: Can co camera_velocity_check.py va kiem_tra_van_toc_dung.py cung thu muc.")
        return 2
    if output.exists():
        print("Tep v2 da ton tai:",output)
        print("Khong ghi de. Neu da tao thanh cong truoc do, co the dung tep nay de chay.")
        return 2
    try:
        content = build_v2(original.read_text(encoding="utf-8-sig"))
        with output.open("x",encoding="utf-8",newline="\n") as stream:
            stream.write(content)
    except (OSError,ValueError,SyntaxError) as exc:
        print("LOI:",exc)
        return 2
    print("DA TAO:",output)
    print("Da kiem tra cu phap. Tep v1 duoc giu nguyen.")
    print("Chua khoi chay ROS; chua gui PX4.")
    print("Lenh chay kiem tra:")
    print("python3",output,"_send_to_px4:=false")
    return 0


if __name__ == "__main__":
    sys.exit(main())
