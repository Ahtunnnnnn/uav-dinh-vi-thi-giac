#!/usr/bin/env bash
# Trinh khoi chay tong hop demo Do an tot nghiep UAV tren Ubuntu 20.04 (ROS Noetic)
# Chay menu vong lap lien tuc, hien trang thai thuc te PX4 / Gazebo / ROS / QGC.

ROS_SETUP="/opt/ros/noetic/setup.bash"
CATKIN_SETUP="$HOME/catkin_ws/devel/setup.bash"
SIM_DUAL_CAM="$HOME/uav_kiem_chung/Thu_camera_64_500/mo_phong_camera_64_500.sh"
SIM_NO_GPS="$HOME/uav_kiem_chung/Bo_sua_range_khong_GPS/mo_phong_khong_gps_range.sh"
CAM_NO_GPS="$HOME/uav_kiem_chung/Bo_sua_range_khong_GPS/camera_khong_gps_range.sh"
CAM_SYNC_PY="$HOME/uav_kiem_chung/camera_velocity_check_sync.py"
QGC_BIN="$HOME/QGroundControl.AppImage"

if [ ! -f "$ROS_SETUP" ]; then
  echo "[LOI] Khong tim thay $ROS_SETUP. Hay chay tep nay trong Ubuntu (ROS Noetic)."
  exit 1
fi

# shellcheck disable=SC1090
source "$ROS_SETUP"
if [ -f "$CATKIN_SETUP" ]; then
  # shellcheck disable=SC1090
  source "$CATKIN_SETUP"
fi

open_term() {
  local title="$1"
  local cmd="$2"
  if command -v gnome-terminal >/dev/null 2>&1; then
    gnome-terminal --title="$title" -- bash -c "source '$ROS_SETUP'; [ -f '$CATKIN_SETUP' ] && source '$CATKIN_SETUP'; $cmd; echo ''; echo '--- Da dung. Nhan Enter de dong cua so ---'; read -r" &
  elif command -v xterm >/dev/null 2>&1; then
    xterm -T "$title" -e bash -c "source '$ROS_SETUP'; [ -f '$CATKIN_SETUP' ] && source '$CATKIN_SETUP'; $cmd; echo ''; echo '--- Da dung. Nhan Enter de dong cua so ---'; read -r" &
  else
    echo "[CANH BAO] Khong tim thay gnome-terminal/xterm; chay nen: $title"
    bash -c "source '$ROS_SETUP'; [ -f '$CATKIN_SETUP' ] && source '$CATKIN_SETUP'; $cmd" &
  fi
}

wait_for_mavros() {
  local max_wait="${1:-90}"
  local elapsed=0
  echo "Dang cho ROS master, Gazebo va MAVROS khoi dong (toi da ${max_wait}s)..."
  while [ "$elapsed" -lt "$max_wait" ]; do
    if rostopic list 2>/dev/null | grep -qx "/mavros/state"; then
      echo "Da ket noi duoc /mavros/state sau ${elapsed}s."
      sleep 4
      return 0
    fi
    sleep 2
    elapsed=$((elapsed + 2))
  done
  echo "[CANH BAO] Qua ${max_wait}s chua thay /mavros/state. Hay kiem tra cua so mo phong."
  return 1
}

enable_lidar_20hz() {
  echo "Dang bat tan so Lidar (DISTANCE_SENSOR id=132) = 20 Hz..."
  timeout 8s rosservice call /mavros/set_message_interval "{message_id: 132, message_rate: 20.0}" >/dev/null 2>&1 || \
    echo "[LUU Y] Khong goi duoc set_message_interval (co the MAVROS chua san sang hoac da bat san)."
}

launch_qgc_if_needed() {
  if pgrep -fi "QGroundControl" >/dev/null 2>&1; then
    echo "QGroundControl dang mo san."
    return 0
  fi
  if [ -f "$QGC_BIN" ]; then
    chmod +x "$QGC_BIN" 2>/dev/null || true
    echo "Dang mo QGroundControl..."
    nohup env LIBGL_ALWAYS_SOFTWARE=true "$QGC_BIN" >/tmp/qgc_demo.log 2>&1 &
  else
    echo "[CANH BAO] Khong tim thay $QGC_BIN. Hay mo QGroundControl thu cong."
  fi
}

open_camera_windows() {
  local topics
  topics="$(rostopic list 2>/dev/null || true)"
  local has_img_view=0
  if rospack find image_view >/dev/null 2>&1; then
    has_img_view=1
  fi

  if echo "$topics" | grep -qx "/camera_compare_64/image" && echo "$topics" | grep -qx "/camera_compare_500/image"; then
    echo "Phat hien 2 camera doi chung (64x64 va 500x500). Dang mo cua so anh..."
    if [ "$has_img_view" -eq 1 ]; then
      nohup rosrun image_view image_view __name:=demo_cam_64 image:=/camera_compare_64/image _window_name:="Camera_64x64" >/dev/null 2>&1 &
      nohup rosrun image_view image_view __name:=demo_cam_500 image:=/camera_compare_500/image _window_name:="Camera_500x500" >/dev/null 2>&1 &
    else
      nohup rosrun rqt_image_view rqt_image_view /camera_compare_64/image >/dev/null 2>&1 &
      nohup rosrun rqt_image_view rqt_image_view /camera_compare_500/image >/dev/null 2>&1 &
    fi
  elif echo "$topics" | grep -qx "/downward_cam/camera/image"; then
    echo "Phat hien camera huong xuong (/downward_cam/camera/image). Dang mo cua so anh..."
    if [ "$has_img_view" -eq 1 ]; then
      nohup rosrun image_view image_view __name:=demo_cam_down image:=/downward_cam/camera/image _window_name:="Downward_Camera_PX4Flow" >/dev/null 2>&1 &
    else
      nohup rosrun rqt_image_view rqt_image_view /downward_cam/camera/image >/dev/null 2>&1 &
    fi
  else
    echo "[CANH BAO] Chua thay topic camera nao. Bo qua mo cua so anh."
  fi
}

open_demo_overlays() {
  local send_to_px4="$1"
  enable_lidar_20hz
  open_camera_windows

  if pgrep -f "camera_velocity_check_sync.py" >/dev/null 2>&1; then
    echo "Node camera_velocity_check_sync.py dang chay san."
  else
    if [ "$send_to_px4" = "true" ]; then
      if [ -f "$CAM_NO_GPS" ]; then
        echo "Dang mo Terminal node van toc V2 (send_to_px4=true -> EKF2)..."
        open_term "Node Van Toc V2 (EV -> PX4 EKF2)" "bash '$CAM_NO_GPS'"
      else
        echo "[LOI] Khong tim thay $CAM_NO_GPS"
      fi
    else
      if [ -f "$CAM_SYNC_PY" ]; then
        echo "Dang mo Terminal node van toc V2 (che do quan sat an toan, send_to_px4=false)..."
        open_term "Node Van Toc V2 (Quan sat)" "python3 '$CAM_SYNC_PY' _send_to_px4:=false /mavros/px4flow/ground_distance:=/mavros/distance_sensor/lidar_down"
      else
        echo "[LOI] Khong tim thay $CAM_SYNC_PY"
      fi
    fi
  fi

  sleep 2

  echo "Dang mo Terminal theo doi thong so /uav_kiem_chung/status..."
  open_term "Thong so uoc luong van toc (/uav_kiem_chung/status)" "rostopic echo /uav_kiem_chung/status"

  local odom_topic="/uav_kiem_chung/odometry"
  if [ "$send_to_px4" = "true" ]; then
    odom_topic="/mavros/odometry/out"
  fi
  if command -v rqt_plot >/dev/null 2>&1; then
    echo "Dang mo do thi so sanh van toc (rqt_plot)..."
    nohup rqt_plot \
      "${odom_topic}/twist/twist/linear/x" \
      "${odom_topic}/twist/twist/linear/y" \
      "/mavros/local_position/velocity_body/twist/linear/x" \
      "/mavros/local_position/velocity_body/twist/linear/y" >/dev/null 2>&1 &
  fi

  if command -v rqt_graph >/dev/null 2>&1; then
    echo "Dang mo so do kien truc ROS (rqt_graph)..."
    nohup rqt_graph >/dev/null 2>&1 &
  fi

  if command -v xdg-open >/dev/null 2>&1 && [ -d "$HOME/uav_kiem_chung" ]; then
    echo "Dang mo thu muc du an ~/uav_kiem_chung..."
    nohup xdg-open "$HOME/uav_kiem_chung" >/dev/null 2>&1 &
  fi

  echo ""
  echo "============================================================"
  echo "DA GOI XONG CAC CUA SO TRINH DIEN!"
  echo "- Cua so anh camera (64x64 / 500x500 hoac downward_cam)"
  echo "- Node uoc luong van toc V2 (send_to_px4=${send_to_px4})"
  echo "- Terminal thong so /uav_kiem_chung/status"
  echo "- Do thi thoi gian thuc rqt_plot & So do ROS rqt_graph"
  echo "- Thu muc ma nguon & du lieu ~/uav_kiem_chung"
  echo "============================================================"
}

stop_demo_overlays() {
  echo "Dang dong cac cua so demo phu..."
  pkill -f "demo_cam_64" >/dev/null 2>&1 || true
  pkill -f "demo_cam_500" >/dev/null 2>&1 || true
  pkill -f "demo_cam_down" >/dev/null 2>&1 || true
  pkill -f "rqt_image_view" >/dev/null 2>&1 || true
  pkill -f "rqt_plot" >/dev/null 2>&1 || true
  pkill -f "rqt_graph" >/dev/null 2>&1 || true
  pkill -f "camera_velocity_check_sync.py" >/dev/null 2>&1 || true
  pkill -f "rostopic echo /uav_kiem_chung/status" >/dev/null 2>&1 || true
  echo "Da dong cac cua so demo phu (Gazebo/PX4/QGC van giu nguyen)."
}

stop_all_sim() {
  stop_demo_overlays
  echo "Dang dung PX4, Gazebo va MAVROS..."
  pkill -f "roslaunch" >/dev/null 2>&1 || true
  pkill -x px4 >/dev/null 2>&1 || true
  pkill -x gzserver >/dev/null 2>&1 || true
  pkill -x gzclient >/dev/null 2>&1 || true
  sleep 2
  echo "Da dung toan bo phien mo phong."
}

ensure_no_old_sim() {
  if pgrep -x px4 >/dev/null 2>&1 || pgrep -x gzserver >/dev/null 2>&1; then
    echo "[LUU Y] PX4/Gazebo cu dang chay."
    read -r -p "Ban co muon tat phien cu de khoi dong lai khong? (y/N): " ans
    if [[ "$ans" =~ ^[Yy]$ ]]; then
      stop_all_sim
      return 0
    else
      echo "Giu nguyen phien cu."
      return 1
    fi
  fi
  return 0
}

print_status() {
  local s_ros="TAT" s_px4="TAT" s_gz="TAT" s_qgc="TAT"
  rostopic list >/dev/null 2>&1 && s_ros="DANG CHAY"
  pgrep -x px4 >/dev/null 2>&1 && s_px4="DANG CHAY"
  pgrep -x gzserver >/dev/null 2>&1 && s_gz="DANG CHAY"
  pgrep -fi "QGroundControl" >/dev/null 2>&1 && s_qgc="DANG CHAY"
  echo "Trang thai: ROS=[$s_ros] | PX4=[$s_px4] | Gazebo=[$s_gz] | QGC=[$s_qgc]"
}

while true; do
  echo ""
  echo "============================================================"
  echo "  TRINH GOI TOAN BO HE THONG DEMO UAV TREN UBUNTU"
  echo "============================================================"
  print_status
  echo "------------------------------------------------------------"
  echo "1) Goi tat ca cua so trinh dien ngay tren mo phong DANG CHAY"
  echo "2) Khoi dong tu dau: 2 Camera (64x64 & 500x500) + QGC + Demo"
  echo "3) Khoi dong tu dau: Khong GPS (Lidar + EV -> EKF2) + QGC + Demo"
  echo "4) Dong cac cua so demo phu (giu Gazebo & QGC)"
  echo "5) Tat toan bo mo phong (PX4, Gazebo, MAVROS va cua so demo)"
  echo "0) Thoat menu"
  echo "------------------------------------------------------------"
  read -r -p "Chon che do [0-5]: " choice

  case "$choice" in
    1)
      if ! rostopic list >/dev/null 2>&1; then
        echo "[LOI] ROS master hien chua chay (ROS_MASTER_URI=${ROS_MASTER_URI:-mac dinh})."
        echo "Hay chon muc 2 (2 camera) hoac 3 (Khong GPS) de khoi dong mo phong truoc."
      else
        open_demo_overlays "false"
      fi
      ;;
    2)
      if [ ! -f "$SIM_DUAL_CAM" ]; then
        echo "[LOI] Khong tim thay $SIM_DUAL_CAM"
      elif ensure_no_old_sim; then
        echo "Dang khoi dong mo phong 2 camera (64x64 & 500x500)..."
        open_term "PX4 + Gazebo (2 Camera 64x64 & 500x500)" "bash '$SIM_DUAL_CAM'"
        wait_for_mavros 90
        launch_qgc_if_needed
        open_demo_overlays "false"
      fi
      ;;
    3)
      if [ ! -f "$SIM_NO_GPS" ]; then
        echo "[LOI] Khong tim thay $SIM_NO_GPS"
      elif ensure_no_old_sim; then
        echo "Dang khoi dong mo phong Khong GPS + Lidar..."
        open_term "PX4 + Gazebo (Khong GPS + Lidar)" "bash '$SIM_NO_GPS'"
        wait_for_mavros 90
        launch_qgc_if_needed
        open_demo_overlays "true"
      fi
      ;;
    4)
      stop_demo_overlays
      ;;
    5)
      stop_all_sim
      ;;
    0)
      echo "Da thoat menu."
      break
      ;;
    *)
      echo "Lua chon khong hop le. Hay nhap so tu 0 den 5."
      ;;
  esac
done
