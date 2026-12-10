#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""V2 voi hang doi anh cho IMU/range den muon, toi da 0.06 giay ROS.

Giu nguyen thuat toan, timestamp phep do, cac nguong va covariance cua V2.
Chi giu anh moi nhat; khong phat lai van toc cu, khong doi tham so PX4.
Mac dinh _send_to_px4:=false nhu V2. Can cac tep V2 va helper cung thu muc.
"""
import math
import threading
import time

import camera_velocity_check_v2 as v2


class SensorFrameQueue:
    """Hang doi mot anh; caller giu lock khi truy cap tu nhieu thread.

Thay anh khong keo dai han cho cua dot hien tai. Het han van tra anh
de V2 tu kiem tra va bao loi, khong chuyen du lieu thieu thanh OK.
"""
    def __init__(self, ros_limit=0.06, wall_limit=0.75):
        if not math.isfinite(ros_limit) or not 0 < ros_limit <= 0.1:
            raise ValueError("Gioi han cho cam bien ROS khong hop le")
        if not math.isfinite(wall_limit) or not 0 < wall_limit <= 2.0:
            raise ValueError("Gioi han cho cam bien wall khong hop le")
        self.ros_limit, self.wall_limit = ros_limit, wall_limit
        self.pending = None

    def put(self, frame, ros_time, wall_time):
        if self.pending is None:
            self.pending = (frame, ros_time, wall_time)
        else:
            _, start_ros, start_wall = self.pending
            self.pending = (frame, start_ros, start_wall)

    def take(self, ros_time, wall_time, ready):
        if self.pending is None:
            return None
        frame, start_ros, start_wall = self.pending
        elapsed_ros, elapsed_wall = ros_time - start_ros, wall_time - start_wall
        clock_reset = elapsed_ros < -1e-6
        expired = (clock_reset or elapsed_ros >= self.ros_limit
                   or elapsed_wall >= self.wall_limit)
        if not ready(frame) and not expired:
            return None
        self.pending = None
        return frame, max(0.0, elapsed_ros), expired


class CameraVelocitySync(v2.CameraVelocity):
    def __init__(self):
        # Subscribers cua lop cha co the goi callback ngay khi khoi tao.
        self._condition = threading.Condition()
        self._frames = SensorFrameQueue()
        self._stopped = False
        self._wait_ros = 0.0
        self._wait_expired = False
        super().__init__()
        self.ros.on_shutdown(self.stop)
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()
        self.ros.loginfo("DONG BO CAM BIEN: hang doi anh moi nhat; cho toi da 0.06s ROS")

    def on_image(self, msg):
        with self._condition:
            if not self._stopped:
                self._frames.put(msg, self.ros.Time.now().to_sec(), time.monotonic())
                self._condition.notify()

    def on_imu(self, msg):
        super().on_imu(msg)
        with self._condition:
            self._condition.notify()

    def on_range(self, msg):
        super().on_range(msg)
        with self._condition:
            self._condition.notify()

    def _inputs_ready(self, msg):
        stamp = msg.header.stamp.to_sec()
        age = self.ros.Time.now().to_sec() - stamp
        if stamp <= 0 or age < -0.05 or age > self.max_age:
            # Anh sai/qua cu phai qua bo kiem tra V2 ngay, khong cho them.
            return True
        with self.lock:
            try:
                v2.sample(self.imu, stamp, 0.08, quaternion=True)
                v2.sample(self.ranges, stamp, 0.15)
            except ValueError:
                return False
        return True

    def _run(self):
        while not self.ros.is_shutdown():
            with self._condition:
                if self._stopped:
                    return
                item = self._frames.take(self.ros.Time.now().to_sec(),
                                         time.monotonic(), self._inputs_ready)
                if item is None:
                    self._condition.wait(timeout=0.02)
                    continue
            frame, self._wait_ros, self._wait_expired = item
            # Dung lai toan bo process va xu ly loi cua V2. Neu van thieu
            # range/IMU sau han cho, V2 loai mau va bao loi nhu truoc.
            v2.CameraVelocity.on_image(self, frame)

    def report(self, reason, **values):
        values.update(pipeline="v2_sensor_queue",
                      sensor_wait_ros=round(self._wait_ros, 4),
                      sensor_wait_expired=self._wait_expired)
        super().report(reason, **values)

    def stop(self):
        with self._condition:
            self._stopped = True
            self._frames.pending = None
            self._condition.notify_all()
        worker = getattr(self, "_worker", None)
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=1.0)


def main():
    import rospy
    rospy.init_node("camera_velocity_check", anonymous=False)
    CameraVelocitySync()
    rospy.spin()


if __name__ == "__main__":
    main()
