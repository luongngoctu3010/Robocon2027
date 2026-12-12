# Checklist điều kiện chạy full chiến thuật BR Robocon

Danh sách này tổng hợp các điều kiện đang chặn `python3 Robocon.py` chạy mission trên robot. Các cờ commissioning chỉ nên bật sau khi phần cứng tương ứng đã được lắp và kiểm chứng.

## 1. Model nhận diện

- [ ] Huấn luyện và đặt checkpoint Sky tại `br_robot/br_vision/models/sky.pt`.
- [ ] Huấn luyện và đặt checkpoint Mustika tại `br_robot/br_vision/models/mustika.pt`.
- [ ] Huấn luyện và đặt checkpoint khu đặt block tại `br_robot/br_vision/models/block_placement.pt`.
- [ ] Huấn luyện và đặt checkpoint trụ trung tâm tại `br_robot/br_vision/models/central_pillar.pt`.
- [ ] Xác nhận nhãn đầu ra đúng lần lượt: `sky_blue`, `mustika`, `block_placement_area`, `central_pillar`.
- [ ] Kiểm tra model Earth hiện có tại `br_robot/br_vision/best.pt`.
- [ ] Kiểm tra ảnh/video thật để xác nhận model nhận diện ổn định. File ZIP là dữ liệu huấn luyện, không thay thế checkpoint `.pt`.

## 2. Astra RGB-D và hiệu chuẩn camera

- [ ] Cài OpenNI SDK Linux cùng Orbbec driver Astra Pro: `libOpenNI2.so`, `OpenNI2/Drivers/liborbbec.so`, `OpenNI2/Drivers/orbbec.ini`.
- [ ] Xác nhận camera RGB và luồng depth cùng hoạt động trên máy chạy robot.
- [ ] Đo và hiệu chuẩn intrinsics, extrinsics, depth scale và đăng ký RGB-depth.
- [ ] Xác nhận TF/vị trí camera khớp với camera lắp giữa phía trước, cao 50 cm.
- [ ] Kiểm tra tọa độ mục tiêu Earth, Sky, Mustika theo các độ lệch đã thống nhất.
- [ ] Xác nhận servo camera quét trong giới hạn cơ khí 0–180°; cờ `CAMERA_SCAN_LIMITS_CONFIRMED` hiện chưa xác nhận.

## 3. Bản đồ và waypoint Nav2

Đo waypoint trong map SLAM thực tế, điền tọa độ và hướng quay vào `ros2_ws/src/br_navigation/config/waypoints.yaml`:

- [ ] `waypoint_ramp_entry`
- [ ] `waypoint_transfer`
- [ ] `waypoint_l1_earth_staging`
- [ ] `waypoint_tower1`
- [ ] `waypoint_level_transition_l1` (điểm chờ/tập kết trên L1)
- [ ] `waypoint_level_transition_l2` (điểm chờ/tập kết trên L2)
- [ ] `waypoint_l2_earth_staging`
- [ ] `waypoint_tower2`
- [ ] `waypoint_central_pillar`

Hiện các waypoint trên đang để trống. Bản đồ sân thi đấu không tự cung cấp gốc tọa độ map của robot; cần khảo sát và ghi waypoint theo map robot thực tế.

## 4. LiDAR, định vị và Nav2

- [ ] Cài/chạy driver đúng loại LiDAR và xác nhận `/scan` có dữ liệu hợp lệ, tươi.
- [ ] Xác nhận transform LiDAR–robot và các TF `map`, `odom`, `base_link`.
- [ ] Hiệu chuẩn encoder hoverboard và odometry.
- [ ] Xác nhận BNO08x phát IMU với đơn vị, dấu chiều quay và covariance đúng.
- [ ] Đo footprint/kích thước robot và xác nhận vùng quét/collision Nav2.
- [ ] Kiểm chứng E-stop và cầu nối vận tốc MiniPC–STM32.
- [ ] Sau commissioning thực tế, đặt đúng bốn cờ trong `nav2_params.yaml`: `robot_footprint_confirmed`, `localization_and_tf_confirmed`, `lidar_scan_confirmed`, `velocity_bridge_and_estop_confirmed`.
- [ ] Chạy thử Nav2/A* trên bản đồ và waypoint thật, kiểm tra dừng khi mất localization, LiDAR hoặc E-stop.

## 5. STM32, van và xy lanh

- [ ] Lắp mạch MOSFET 12 ngõ ra điều khiển sáu van 5/2 hai cuộn 24 V.
- [ ] Xác nhận thứ tự van: Earth grip, Earth lift, Sky grip, Sky lift, Mustika grip, Mustika lift; mỗi van có cuộn A thu vào và B nhả/đẩy ra.
- [ ] Đấu và kiểm tra 12 công tắc hành trình xy lanh theo thứ tự đã thống nhất.
- [ ] Xác nhận mức tác động/cực tính công tắc, trạng thái an toàn khi mất nguồn và E-stop.
- [ ] Kiểm tra từng chu trình gắp: đóng grip rồi nâng; từng chu trình thả: hạ rồi nhả.
- [ ] Kiểm tra ACK hoàn tất chỉ xuất hiện sau khi công tắc hành trình tương ứng xác nhận.
- [ ] Chỉ sau khi lắp và kiểm tra mạch driver, đổi `PNEUMATIC_IO_COMMISSIONED` trong `Core/Inc/actuator.h` khỏi `0U`.

## 6. Stepper, chuyển tầng L1-L2 và nâng thân

- [ ] Kiểm tra hai TB6600, hai step motor, chiều quay và hai motor quay ngược chiều cơ khí theo lắp đặt.
- [ ] Đấu bốn công tắc: dưới/trên stepper trước (motor 1), dưới/trên stepper sau (motor 2).
- [ ] Kiểm chứng nâng/hạ thân đến công tắc trên/dưới; kiểm tra dừng khi chạm hành trình và khi có lỗi.
- [ ] Thiết kế/kiểm chứng cơ cấu đi từ L1 lên L2 (+300 mm) tại vị trí được phép trên L1; luật V1.1 không quy định cầu thang L1-L2.
- [ ] Xác nhận profile hành trình, độ ổn định và giới hạn an toàn cho cả hai chiều; công tắc trên/dưới hiện chỉ báo điểm cuối, không xác nhận cao độ L2 (+300 mm).
- [ ] Chỉ nối LEO_CAU_THANG/XUONG với chuyển tầng sau khi cơ cấu thật và profile đã được xác minh; thuật toán hiện giữ khóa `STEPPER_LEVEL_TRANSITION_COMMISSIONED = False`.
- [ ] Xác nhận chiều tiến 60 mm/s, thời gian tiến và các khoảng chờ an toàn trên robot được kê/chặn phù hợp.
- [ ] Chỉ bật `STEPPER_LEVEL_TRANSITION_COMMISSIONED` sau khi thử chu trình trên cơ cấu thật.
- [ ] Xác nhận cảm biến đo tầng hoạt động trong cơ cấu đã chọn và bị tắt trong chu trình nâng thân để đặt block.

## 7. Servo Sky và độ cao Mustika

- [ ] Hiệu chuẩn `SKY_RED_UP_ANGLE_DEG` để mặt đỏ Sky quay lên trên.
- [ ] Kiểm tra góc servo trong giới hạn 0–180° và không va chạm cơ cấu.
- [ ] Đo hành trình xy lanh Mustika cộng nâng thân để xác nhận điểm đặt cao 800 mm tính từ mặt đất.
- [ ] Chỉ bật `MUSTIKA_HEIGHT_800MM_CONFIRMED` sau khi đo và thử đặt an toàn.

## 8. Nối mission MiniPC với ROS 2 và STM32

- [x] Chọn một luồng mission duy nhất: `python3 Robocon.py` điều phối chiến thuật qua ROS 2 Task Manager/Nav2 và UDP bridge. Script camera chỉ là wrapper; `ros2 launch br_bringup` chỉ dùng phát triển/chẩn đoán.
- [ ] Đồng bộ giao thức lệnh, ACK, fault và timeout trên MiniPC với firmware STM32.
- [ ] Nối action gắp/thả/nâng/hạ và cầu thang với phản hồi hoàn tất vật lý; ACK nhận gói không chứng minh cơ cấu đã chuyển động.
- [ ] Nối feedback xác nhận đặt Earth/Sky, xác nhận Tower 1/2 và xác nhận Mustika vào trụ trung tâm.
- [ ] Nối nguồn sự kiện khởi động mission và kiểm tra tự chạy sau self-check như cấu hình.
- [ ] Kiểm tra IP MiniPC/STM32, UDP control port 5005, servo port 5006, status port 5002 và đường trả ACK.
- [x] Executor mission, multi-model loader và các đường action/feedback phần mềm đã có. Nghiệm thu chuyển động, van, cảm biến và địa điểm vẫn còn chờ commissioning phần cứng.

## 9. Build lại sau khi dọn file sinh tự động

Tạo lại build ROS 2 từ thư mục gốc checkout:

```bash
cd <miniPC-project>/ros2_ws
source /opt/ros/lyrical/setup.bash
export ROS_HOME=/tmp/br-ros-home
colcon build --base-paths src
source install/setup.bash
```

Build STM32 trong STM32CubeIDE hoặc từ Makefile với toolchain ARM đã cài. Sau đó kiểm tra offline:

```bash
cd <miniPC-project>
python3 Robocon.py --preflight-only
```

Chỉ chạy `python3 Robocon.py` trên robot sau khi preflight không còn blocker và từng phần cứng đã được commissioning.
