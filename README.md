# Nghiên cứu cải tiến thuật toán định vị cho UAV dựa trên hình ảnh

Kho mã nguồn đối chiếu cho **Phụ lục B** của Đồ án tốt nghiệp đại học:
- **Đề tài:** *Nghiên cứu cải tiến thuật toán định vị cho UAV dựa trên hình ảnh*
- **Sinh viên thực hiện:** Trương Anh Tuấn — Khóa 19, Khoa Điện tử - Vi mạch, Học viện Kỹ thuật Mật mã
- **Người hướng dẫn:** PGS.TS. Phạm Minh Triển
- **Năm thực hiện:** 2026

---

## 1. Các tệp mã nguồn cốt lõi (đối chiếu trực tiếp với báo cáo)

| Tệp | Vai trò trong báo cáo |
| --- | --- |
| [`camera_viewer.py`](camera_viewer.py) | Mã nền lịch sử phân tích ở mục 2.2–2.4 (chọn điểm Shi–Tomasi, theo dõi Lucas–Kanade, RANSAC và quy đổi vận tốc ban đầu). |
| [`camera_velocity_check_sync.py`](camera_velocity_check_sync.py) | Nút ROS vận hành trong các phép thử chính ở mục 2.5; ghép đồng bộ ảnh camera với hàng đợi IMU và lidar, phát bản tin `nav_msgs/Odometry` sang MAVROS/PX4 EKF2. |
| [`camera_velocity_check_v2.py`](camera_velocity_check_v2.py) | Phiên bản hoàn thiện V2: sử dụng dấu thời gian ảnh (`header.stamp`), ma trận nội tại chuẩn từ `CameraInfo`, bù tư thế 3D bằng quaternion IMU, hợp nhất độ cao lidar và ghi lỗi an toàn. |
| [`kiem_tra_van_toc_dung.py`](kiem_tra_van_toc_dung.py) | Mô-đun ước lượng vận tốc thẳng đứng và công cụ kiểm chứng kênh lidar trên dữ liệu `rosbag`. |
| [`patches/PX4_v1_14_3_EV_buffer.patch`](patches/PX4_v1_14_3_EV_buffer.patch) | Bản vá trên `PX4 v1.14.3` (`estimator_interface.cpp`) đảm bảo bộ đệm EV tối thiểu 300 ms khi hợp nhất vận tốc thị giác ngoài. |

> Toàn bộ 4 tệp Python cốt lõi và bản vá PX4 giữ nguyên nội dung của gói minh chứng; có thể kiểm tra toàn vẹn qua [`SHA256SUMS.txt`](SHA256SUMS.txt).

---

## 2. Cấu trúc thư mục kho mã nguồn

```text
uav-dinh-vi-thi-giac/
├── camera_viewer.py                  # Mã nền lịch sử (Mục 2.2–2.4)
├── camera_velocity_check_sync.py     # Nút ROS đồng bộ cảm biến (Mục 2.5)
├── camera_velocity_check_v2.py       # Thuật toán ước lượng vận tốc V2 (Mục 2.5)
├── kiem_tra_van_toc_dung.py          # Ước lượng vận tốc đứng & kiểm tra lidar
├── SHA256SUMS.txt                    # Mã kiểm tra toàn vẹn SHA-256
├── patches/
│   └── PX4_v1_14_3_EV_buffer.patch   # Bản vá bộ đệm EV cho PX4 v1.14.3
├── scripts/
│   ├── khong_gps/                    # Kịch bản cấu hình, ngắt GPS 30 s và bay toàn chuyến không GPS
│   ├── phan_tich/                    # Công cụ phân tích rosbag, ULog và đối chứng 3 cấu hình thuật toán
│   ├── camera_compare/               # Kịch bản đối chứng song song hai camera 64×64 và 500×500
│   ├── mission/                      # Kế hoạch bay Mission hình vuông 20×20 m cao 3 m
│   └── demo/                         # Tập lệnh khởi chạy trình diễn hệ thống trên Ubuntu
└── tests/                            # Bộ kiểm thử đơn vị (hình học 3D, đồng bộ hàng đợi, EV buffer, ULog)
```

---

## 3. Môi trường thử nghiệm & lưu ý tái kiểm tra

- **Môi trường:** Ubuntu 20.04, ROS Noetic, OpenCV, MAVROS 1.20.1, PX4 Autopilot v1.14.3 (SITL), Gazebo Classic 11 và QGroundControl.
- Giữ ba tệp `camera_velocity_check_sync.py`, `camera_velocity_check_v2.py` và `kiem_tra_van_toc_dung.py` trong cùng thư mục khi chạy trên ROS để Python nạp đúng các mô-đun phụ thuộc.
- Hướng dẫn tái kiểm tra dữ liệu thực nghiệm (`rosbag` và `ULog`) được trình bày chi tiết tại **Phụ lục A** của báo cáo đồ án.
