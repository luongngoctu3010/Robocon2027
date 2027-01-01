<div align="center">

# 🤖 ABU ROBOCON 2027
## AUTONOMOUS ROBOTICS & INTELLIGENT CONTROL SYSTEM

### BR × TR — TWO ROBOTS · ONE MISSION · ONE ENGINEERING VISION

![Season](https://img.shields.io/badge/SEASON-2027-1565C0?style=for-the-badge)
![Robots](https://img.shields.io/badge/ROBOTS-BR%20%2B%20TR-673AB7?style=for-the-badge)
![Embedded](https://img.shields.io/badge/EMBEDDED-STM32%20%7C%20ESP32%20%7C%20MEGA-00897B?style=for-the-badge)
![ROS2](https://img.shields.io/badge/ROBOTICS-ROS%202-22314E?style=for-the-badge)
![AI](https://img.shields.io/badge/AI-COMPUTER%20VISION-FF6F00?style=for-the-badge)
![Status](https://img.shields.io/badge/STATUS-ACTIVE%20DEVELOPMENT-orange?style=for-the-badge)

**A MULTI-ROBOT ENGINEERING PROJECT FOR ABU ROBOCON 2027**

*Mechanical Engineering · Electronics · Embedded Systems · Robotics · Artificial Intelligence · Autonomous Navigation · Control Engineering*

</div>

---

# 01. PROJECT INTRODUCTION

**ABU Robocon 2027** là dự án nghiên cứu, thiết kế và phát triển hệ thống robot thi đấu gồm hai nền tảng robot phối hợp thực hiện nhiệm vụ theo chiến thuật của cuộc thi.

Dự án được xây dựng theo định hướng **Modular Robotics Architecture**, kết hợp giữa điều khiển nhúng thời gian thực, thị giác máy tính, định vị, điều hướng tự động và hệ thống cơ cấu chấp hành.

Hai robot đảm nhiệm hai vai trò khác nhau:

| Robot | Tên hệ thống | Vai trò chính |
|---|---|---|
| **BR** | Autonomous Robot | Robot tự hành, nhận diện vật thể, định vị, điều hướng và thực hiện nhiệm vụ tự động |
| **TR** | Teleoperated Robot | Robot điều khiển bằng tay cầm, di chuyển đa hướng và thao tác cơ cấu khí nén |

### Project Vision

Xây dựng một hệ thống robot có khả năng:

- Nhận biết môi trường và vật thể bằng camera RGB-D.
- Xây dựng bản đồ và xác định vị trí robot.
- Điều hướng tự động theo waypoint.
- Điều khiển động cơ bằng vi điều khiển và phản hồi encoder.
- Điều khiển cơ cấu khí nén, servo và động cơ bước.
- Quản lý nhiệm vụ bằng State Machine.
- Giao tiếp ổn định giữa máy tính và các bộ điều khiển nhúng.
- Phát hiện lỗi, kiểm soát trạng thái và chuyển hệ thống về chế độ an toàn.

---

# 02. SYSTEM OVERVIEW

Pin assignments follow the [EasyEDA source files](hardware/easyeda/) and the [pin mapping record](BR/RoboconSTM32/Documentation/EASYEDA_PIN_MAPPING.md). Run `python3 hardware/easyeda/check_sources.py` to compare the schematic and PCB nets.

```mermaid
flowchart TB
    ROOT["ABU ROBOCON 2027"]

    ROOT --> BR["BR — AUTONOMOUS ROBOT"]
    ROOT --> TR["TR — TELEOPERATED ROBOT"]

    BR --> BR_PC["Mini PC / Ubuntu"]
    BR_PC --> BR_ROS["ROS 2 / Vision / SLAM / Nav2"]
    BR_ROS --> BR_UDP["Ethernet / UDP Bridge"]
    BR_UDP --> BR_MCU["STM32F767ZIT6"]
    BR_MCU --> BR_DRIVE["2 Hoverboard Controllers"]
    BR_MCU --> BR_ACT["Servo / Stepper / Pneumatic"]
    BR_DRIVE --> BR_MOTORS["4 BLDC Motors"]

    TR --> TR_PC["Ubuntu Mini PC"]
    TR_PC --> TR_WIFI["Wi-Fi / UDP"]
    TR_WIFI --> TR_ESP["ESP32"]
    TR_ESP --> TR_UART["UART2"]
    TR_UART --> TR_MEGA["Arduino Mega 2560"]
    TR_MEGA --> TR_DRIVERS["4 × IBT-2"]
    TR_MEGA --> TR_PNEU["3 × 5/2 Pneumatic Valves"]
    TR_DRIVERS --> TR_WHEELS["4 Mecanum Motors"]
```

### System Design Principles

| Principle | Description |
|---|---|
| Modular Architecture | Chia hệ thống thành các module độc lập |
| Distributed Processing | Phân chia xử lý giữa Mini PC và MCU |
| Real-Time Control | Vi điều khiển đảm nhiệm các tác vụ điều khiển trực tiếp |
| Sensor Feedback | Sử dụng cảm biến để xác nhận trạng thái thực tế |
| Fault Handling | Phát hiện lỗi và xử lý trạng thái bất thường |
| Fail-Closed Design | Không cho phép chuyển động khi điều kiện an toàn chưa được xác nhận |
| System Integration | Tích hợp phần mềm, điện tử và cơ khí thành một hệ thống thống nhất |

---

# 03. BR — AUTONOMOUS ROBOT

## 3.1. Overview

BR là robot tự hành sử dụng kiến trúc điều khiển phân cấp:

- **Mini PC:** Xử lý dữ liệu cảm biến, thị giác máy tính, SLAM, định vị, điều hướng và quản lý chiến thuật.
- **STM32F767ZIT6:** Điều khiển phần cứng, giao tiếp Ethernet, động cơ, servo, stepper, cảm biến và cơ cấu khí nén.
- **Hoverboard Controllers:** Điều khiển bốn động cơ BLDC thông qua hai bo điều khiển độc lập.

Kiến trúc này tách biệt xử lý cấp cao với điều khiển phần cứng, giúp hệ thống dễ phát triển, kiểm thử và bảo trì.

## 3.2. Hardware Architecture

| Component | Hardware | Responsibility |
|---|---|---|
| Main Computer | ASUS Mini PC PN63-S1 | ROS 2, Vision, SLAM, Navigation, Mission |
| Main MCU | STM32F767ZIT6 | Embedded control and communication |
| RGB-D Camera | Orbbec Astra | RGB and depth acquisition |
| LiDAR | Model integration pending | Environment scanning |
| IMU | BNO08x | Orientation and motion sensing |
| Ultrasonic | HC-SR04 | Distance measurement |
| Front Motor Controller | STM32F103 Hoverboard Board | Front BLDC pair |
| Rear Motor Controller | GD32F103 Hoverboard Board | Rear BLDC pair |
| Drive Motors | 4 × BLDC | Robot propulsion |
| Servo Motors | MG995 | Camera and Sky orientation |
| Stepper Drivers | 2 × TB6600 | Rack-and-pinion body lift |
| Pneumatic System | 6 × double-coil 5/2 valves | Grip and lift mechanisms |

### BR Actuation System

Hệ thống cơ cấu được chia thành ba nhóm:

**1. BLDC Drive System**

- Bốn động cơ BLDC.
- Hai bo điều khiển Hoverboard.
- Một bo điều khiển cặp động cơ phía trước.
- Một bo điều khiển cặp động cơ phía sau.
- STM32F767 gửi lệnh qua hai đường UART độc lập.

**2. Rack-and-Pinion Body Lift**

- Hai động cơ bước.
- Hai driver TB6600.
- Hai cơ cấu bánh răng – thanh răng.
- Bốn công tắc hành trình trên/dưới.
- Điều khiển nâng và hạ thân robot.

Hai động cơ bước đảm nhiệm nâng hạ thân robot, không phải động cơ truyền động để robot chạy lên dốc L0–L1.

**3. Pneumatic System**

- Sáu xy lanh.
- Sáu van điện từ 5/2 hai cuộn.
- Mười hai ngõ ra điều khiển cuộn van.
- Mười hai công tắc hành trình xy lanh.

Các van được điều khiển theo nguyên tắc liên động: không kích hoạt đồng thời hai cuộn của cùng một van; chỉ xác nhận hoàn thành khi có phản hồi hành trình phù hợp.

> Lưu ý: GPIO STM32 chỉ điều khiển tầng driver công suất. Cuộn van 24 V phải sử dụng MOSFET driver phù hợp, cầu chì và mạch dập xung.

## 3.3. BR Software Architecture

Phần mềm BR sử dụng Ubuntu và ROS 2 Lyrical, được chia thành các package độc lập.

| ROS 2 Package | Main Responsibility |
|---|---|
| `br_interfaces` | Custom messages, services and interfaces |
| `br_udp_bridge` | UDP communication with STM32 |
| `br_task_manager` | Mission planning and Finite State Machine |
| `br_camera` | RGB-D camera acquisition |
| `br_vision` | Object detection and RGB-D processing |
| `br_lidar` | LiDAR scan validation and monitoring |
| `br_localization` | EKF-based localization |
| `br_navigation` | Nav2 and waypoint navigation |
| `br_description` | Robot description and TF publishing |
| `br_slam` | SLAM Toolbox integration |
| `br_bringup` | System launch and integration |

**Tổng cộng: 11 ROS 2 packages.**

## 3.4. Computer Vision

Hệ thống thị giác máy tính sử dụng Orbbec Astra RGB-D kết hợp YOLO và dữ liệu Depth.

Các chức năng chính:

- Thu nhận ảnh RGB.
- Thu nhận ảnh chiều sâu Depth.
- Phát hiện vật thể bằng YOLO.
- Theo dõi mục tiêu qua nhiều frame.
- Ước lượng khoảng cách từ dữ liệu Depth.
- Xây dựng thông tin vị trí vật thể.
- Cung cấp dữ liệu nhận diện cho Mission Manager.

Các lớp mục tiêu được định hướng tích hợp:

| Target | Class Name | Current Asset |
|---|---|---|
| Earth | `earth_red` | `best.pt` hiện có |
| Sky | `sky_blue` | Checkpoint cần bổ sung |
| Mustika | `mustika` | Checkpoint cần bổ sung |
| Stairs | `stairs` | Checkpoint cần bổ sung |
| Block Placement Area | `block_placement_area` | Checkpoint cần bổ sung |
| Central Pillar | `central_pillar` | Checkpoint cần bổ sung |

**Important:** Model hiện có được ghi nhận là Earth-only. Các checkpoint bổ sung và dữ liệu huấn luyện tương ứng vẫn là công việc cần hoàn thiện. Tọa độ robot-frame chỉ được sử dụng sau khi hiệu chuẩn RGB-D và camera-to-robot transform.

## 3.5. SLAM, Localization & Navigation

BR được thiết kế theo chuỗi xử lý:

```mermaid
flowchart TD
    A["LiDAR / IMU / Wheel Odometry"]
    B["Sensor Processing"]
    C["SLAM Toolbox"]
    D["Map Generation"]
    E["Robot Localization EKF"]
    F["Nav2"]
    G["Global / Local Planning"]
    H["Waypoint Navigation"]
    I["/cmd_vel"]
    J["ROS 2 UDP Bridge"]
    K["STM32F767"]
    L["Hoverboard Controllers"]

    A --> B --> C --> D
    B --> E
    D --> F
    E --> F
    F --> G --> H --> I --> J --> K --> L
```

Các thành phần phần mềm:

- SLAM Toolbox.
- Robot Localization EKF.
- Navigation2.
- SmacPlanner2D.
- Costmap.
- Waypoint Navigation.
- TF2.
- UDP Motion Bridge.

Các topic và dữ liệu quan trọng:

| Topic / Frame | Purpose |
|---|---|
| `/scan` | LiDAR scan đầu vào |
| `/br/lidar/scan` | LiDAR scan đã kiểm tra |
| `/br/odom/wheel` | Wheel odometry |
| `/br/imu/data` | IMU data |
| `/br/vision/detections` | Object detections |
| `/cmd_vel` | Motion command |
| `map` | Bản đồ môi trường |
| `odom` | Hệ tọa độ odometry |
| `base_link` | Hệ tọa độ thân robot |

**Integration requirements:** Cần bổ sung và hiệu chuẩn nguồn wheel odometry, IMU, LiDAR driver, robot TF, footprint, bản đồ, waypoint và thông số Nav2 trước khi sử dụng điều hướng tự hành trên sân.

## 3.6. Mission Manager — Finite State Machine

`br_task_manager` là bộ điều phối nhiệm vụ của BR.

Kiến trúc FSM quản lý các giai đoạn:

1. Khởi tạo và kiểm tra điều kiện sẵn sàng.
2. Di chuyển đến khu vực Transfer.
3. Nhận và staging Earth.
4. Xây dựng Tower 1.
5. Nhận và staging Earth tại L2.
6. Xây dựng Tower 2.
7. Kiểm tra điều kiện Sanctuary.
8. Nhận Mustika.
9. Đưa Mustika đến Central Pillar.
10. Kết thúc nhiệm vụ hoặc chuyển sang trạng thái lỗi.

Các nguyên tắc:

- Chuyển trạng thái dựa trên sự kiện và phản hồi.
- Mỗi giai đoạn có timeout.
- Có xử lý lỗi từ STM32 và ROS 2 bridge.
- Có cơ chế dừng và khóa chuyển động.
- Có cơ chế recovery sau khi đối chiếu trạng thái thực tế.

**Một lệnh ACK không đồng nghĩa với việc cơ cấu đã hoạt động thành công.** Việc gắp, thả, đặt block hoặc hoàn thành nhiệm vụ cần có bằng chứng phản hồi phù hợp.

---

# 04. BR — STM32F767 EMBEDDED FIRMWARE

## 4.1. Firmware Architecture

Firmware được phát triển bằng C trên STM32CubeIDE, sử dụng STM32F767ZIT6.

Các module chính:

| Module | Source |
|---|---|
| Main Application | `Core/Src/main.c` |
| Robot Application | `Core/Src/robot_app.c` |
| UDP Communication | `Core/Src/udp.c` |
| Protocol | `Core/Src/protocol.c` |
| Safety Manager | `Core/Src/safety.c` |
| Actuator Control | `Core/Src/actuator.c` |
| Stepper Control | `Core/Src/stepper.c` |
| Servo Control | `Core/Src/servo_manager.c` |
| I/O Manager | `Core/Src/io_manager.c` |
| BNO08x Driver | `Core/Src/bno08x.c` |
| HC-SR04 Driver | `Core/Src/hcsr04.c` |
| Encoder | `Core/Src/encoder.c` |
| UART Manager | `Core/Src/uart_manager.c` |

## 4.2. STM32 Communication

Mạng Ethernet giữa Mini PC và STM32:

| Device | IP Address |
|---|---|
| STM32F767 | `192.168.10.1` |
| Mini PC | `192.168.10.2` |

UDP endpoints:

| Direction | Port | Purpose |
|---|---:|---|
| Mini PC → STM32 | `5005` | Typed command |
| STM32 → Mini PC | `5001` | Telemetry |
| STM32 → Mini PC | `5002` | ACK / FAULT / actuator events |
| Mini PC → STM32 | `5006` | Legacy servo endpoint |

### Protocol V1

Giao thức truyền thông sử dụng:

- Magic header `BR`.
- Protocol version.
- Message type.
- Sequence number.
- Command ID.
- Payload length.
- Flags.
- CRC-16/CCITT-FALSE.

Các loại message:

| Message Type | Purpose |
|---|---|
| COMMAND | Lệnh điều khiển |
| TELEMETRY | Dữ liệu trạng thái |
| ACK | Xác nhận tiếp nhận lệnh |
| FAULT | Thông báo lỗi |

Giao thức có kiểm tra độ dài, CRC, sequence, command range và xử lý lệnh trùng lặp.

Watchdog giao tiếp được thiết kế để dừng chuyển động khi mất lệnh/heartbeat hợp lệ.

### STM32 Pin Map

Tài liệu cấu hình chân hiện tại:

- `BR/Robocon/Documentation/STM32_PIN_MAP_105.md`
- `BR/Robocon/Documentation/STM32_PIN_CONFLICTS.md`
- `BR/Robocon/Robocon.ioc`

Các giao tiếp quan trọng:

| Function | STM32 Interface |
|---|---|
| Front Hoverboard | USART1 — PA9 / PA10 |
| Rear Hoverboard | USART3 — PD8 / PD9 |
| Ethernet | RMII |
| BNO08x | I2C1 — PB8 / PB9 |
| Camera Servo | TIM12 CH2 — PB15 |
| Sky Servo | TIM5 CH1 — PA0 |
| HC-SR04 | PC2 / PC3 |
| Stepper Motor 1 | PE4 / PE5 / PE6 |
| Stepper Motor 2 | PE7 / PE8 / PE9 |

Pin map là cấu hình phần mềm. Cần kiểm tra lại dây dẫn, mức logic, tầng công suất và solder bridge trên bo Nucleo trước khi cấp nguồn cho cơ cấu.

---

# 05. TR — TELEOPERATED ROBOT

## 5.1. Overview

TR là robot điều khiển bằng tay cầm PS2 thông qua máy tính Ubuntu.

Lệnh điều khiển được truyền không dây đến ESP32, sau đó ESP32 chuyển tiếp qua UART đến Arduino Mega 2560.

Arduino Mega đảm nhiệm:

- Giải mã lệnh điều khiển.
- Tính toán động học Mecanum.
- Điều khiển bốn động cơ qua IBT-2.
- Đọc encoder.
- Điều khiển PID tốc độ từng động cơ.
- Điều khiển ba van khí nén.
- Giám sát watchdog và trạng thái mất kết nối.

## 5.2. Communication Architecture

```mermaid
flowchart LR
    A["PS2 Controller"]
    B["Ubuntu Mini PC"]
    C["Wi-Fi UDP"]
    D["ESP32"]
    E["UART2 / 115200"]
    F["Arduino Mega 2560"]

    A --> B --> C --> D --> E --> F

    F --> G["4 × IBT-2"]
    G --> H["4 Mecanum Motors"]
    H --> I["Encoder Feedback"]
    I --> F

    F --> J["3 Double-Coil 5/2 Valves"]
```

## 5.3. Hardware Configuration

| Component | Hardware |
|---|---|
| Input Controller | PS2-compatible USB Controller |
| Host Computer | Ubuntu Mini PC |
| Wireless Controller | ESP32 |
| Main MCU | Arduino Mega 2560 |
| Motor Drivers | 4 × IBT-2 |
| Drive System | 4 × Mecanum Wheels |
| Feedback | 4 × Encoders |
| Pneumatic | 3 × double-coil 5/2 valves |

## 5.4. Ubuntu Controller

Source:

`TR/Ubuntu26.04/ps2_wifi.py`

Chức năng:

- Đọc tay cầm bằng thư viện `pygame`.
- Đọc bốn trục joystick.
- Áp dụng deadzone.
- Đọc trạng thái nút nhấn.
- Đóng gói dữ liệu điều khiển.
- Gửi UDP đến ESP32 với tần số 50 Hz.
- Gửi lệnh STOP khi thoát chương trình.

UDP endpoint:

```text
ESP32 IP   : 192.168.1.100
UDP PORT   : 5000
SEND RATE  : 50 Hz
```

Packet format:

```text
LX,LY,RX,RY,BUTTONS
```

## 5.5. ESP32 Wireless Bridge

Source:

`TR/TR_ESP32/TR_ESP32.ino`

ESP32 đảm nhiệm:

- Tạo Wi-Fi Access Point.
- Nhận UDP packet.
- Kiểm tra cấu trúc dữ liệu.
- Chuyển tiếp packet qua UART2.
- Giám sát thời gian nhận lệnh.
- Gửi lệnh failsafe STOP khi mất kết nối.

UART configuration:

| Parameter | Value |
|---|---|
| UART | UART2 |
| Baud rate | 115200 |
| TX | GPIO17 |
| RX | GPIO16 |
| Mega RX | D17 / RX2 |

## 5.6. Arduino Mega 2560

Source:

`TR/ArduinoMega2560/ArduinoMega2560.ino`

### Motor Driver Pin Mapping

| Motor | Position | RPWM | LPWM | RE | LE |
|---|---|---:|---:|---:|---:|
| M1 | Front Right | 5 | 6 | 22 | 23 |
| M2 | Front Left | 7 | 8 | 24 | 25 |
| M3 | Rear Left | 9 | 10 | 26 | 27 |
| M4 | Rear Right | 11 | 12 | 28 | 29 |

### Encoder Mapping

| Motor | Encoder A | Encoder B |
|---|---:|---:|
| M1 | D2 | D4 |
| M2 | D3 | D13 |
| M3 | D18 | D31 |
| M4 | D19 | D33 |

### Mecanum Drive

Robot sử dụng bốn bánh Mecanum để tạo khả năng di chuyển:

- Tiến / lùi.
- Di chuyển ngang.
- Quay tại chỗ.
- Kết hợp tịnh tiến và quay.

Mô hình vận tốc tổng quát:

```text
M1 = Vy + Vx + W
M2 = Vy - Vx - W
M3 = Vy + Vx - W
M4 = Vy - Vx + W
```

Trong đó:

- `Vx`: Vận tốc ngang.
- `Vy`: Vận tốc tiến/lùi.
- `W`: Vận tốc quay.

Dấu vận tốc cuối cùng cần được hiệu chuẩn theo chiều lắp bánh, chiều motor và encoder thực tế.

### PID Speed Control

Mỗi động cơ có vòng điều khiển tốc độ độc lập:

```mermaid
flowchart LR
    A["Joystick Input"]
    B["Mecanum Kinematics"]
    C["Target RPM"]
    D["PID Controller"]
    E["IBT-2"]
    F["Motor"]
    G["Encoder"]
    H["Measured RPM"]

    A --> B --> C --> D --> E --> F --> G --> H
    H --> D
```

Các tham số khởi tạo trong firmware:

| Parameter | Initial Value |
|---|---:|
| Counts per Revolution | 600 |
| Kp | 1.5 |
| Ki | 0.5 |
| Kd | 0.0 |
| PID Interval | 20 ms |
| Maximum Target RPM | 100 |
| Watchdog Timeout | 300 ms |

Các thông số này là giá trị khởi tạo trong mã nguồn, cần hiệu chuẩn với encoder, hộp số, động cơ và tải thực tế.

## 5.7. TR Pneumatic System

TR sử dụng ba van điện từ 5/2 hai cuộn:

| Mechanism | Coil A | Coil B |
|---|---:|---:|
| Upper | D34 | D35 |
| Middle | D36 | D37 |
| Lower | D38 | D39 |

Button masks:

| Action | Button Mask |
|---|---:|
| Upper Grip | 1 |
| Upper Release | 2 |
| Middle Grip | 8 |
| Middle Release | 16 |
| Lower Grip | 64 |
| Lower Release | 128 |

Firmware có cơ chế xung điều khiển van, không kích hoạt đồng thời hai cuộn cùng một van và giám sát thời gian mất lệnh.

---

# 06. SOFTWARE & TECHNOLOGY STACK

| Category | Technology |
|---|---|
| Operating System | Ubuntu |
| Robotics Middleware | ROS 2 Lyrical |
| Programming Languages | C, C++, Python |
| Embedded Development | STM32CubeIDE |
| Microcontrollers | STM32F767, ESP32, Arduino Mega 2560 |
| Computer Vision | YOLO, OpenCV |
| RGB-D Processing | Orbbec SDK, OpenNI2 |
| Mapping | SLAM Toolbox |
| Localization | Robot Localization EKF |
| Navigation | Nav2 |
| Path Planning | SmacPlanner2D |
| Communication | Ethernet, UDP, UART, Wi-Fi |
| Motor Control | PWM, Encoder, PID |
| Pneumatic Control | 5/2 Double-Solenoid Valves |
| Mechanical Design | SolidWorks |
| Version Control | Git, GitHub |

---

# 07. REPOSITORY STRUCTURE

```text
Robocon2027/
│
├── BR/
│   │
│   ├── Robocon/
│   │   ├── Core/
│   │   │   ├── Inc/
│   │   │   └── Src/
│   │   ├── Drivers/
│   │   ├── Middlewares/
│   │   ├── LWIP/
│   │   ├── Hardware/
│   │   ├── Documentation/
│   │   ├── Tests/
│   │   ├── Robocon.ioc
│   │   └── README.md
│   │
│   └── RoboconminiPC/
│       ├── Robocon.py
│       ├── Documentation/
│       ├── br_robot/
│       │   └── br_vision/
│       ├── br_vision_v3/
│       │   └── br_vision/
│       ├── delivery_robot/
│       └── ros2_ws/
│           └── src/
│               ├── br_interfaces/
│               ├── br_udp_bridge/
│               ├── br_task_manager/
│               ├── br_camera/
│               ├── br_vision/
│               ├── br_lidar/
│               ├── br_localization/
│               ├── br_navigation/
│               ├── br_description/
│               ├── br_slam/
│               └── br_bringup/
│
├── TR/
│   ├── Ubuntu26.04/
│   │   └── ps2_wifi.py
│   │
│   ├── ESP32/
│   │   ├── ESP32.ino
│   │   └── wifi_secrets.example.h
│   │
│   └── Arduinomega2560/
│       └── Arduinomega2560.ino
│
└── README.md
```

**Repository notes:**

- `BR/Robocon/` là project firmware STM32F767.
- `BR/RoboconminiPC/ros2_ws/` là ROS 2 workspace hiện tại của BR.
- `BR/RoboconminiPC/br_robot/br_vision/` là vị trí vision source được full mission sử dụng.
- `br_vision_v3/` và `delivery_robot/` chứa các phần mềm/snapshot được giữ lại, không nên mặc định coi là entry point của chiến thuật BR hiện tại.
- `TR/` chứa ba thành phần điều khiển độc lập: Ubuntu, ESP32 và Arduino Mega.

---

# 08. BUILD & DEVELOPMENT GUIDE

## 8.1. BR — ROS 2 Workspace

Từ thư mục repository:

```bash
cd BR/RoboconminiPC/ros2_ws
```

Nạp ROS 2:

```bash
source /opt/ros/lyrical/setup.bash
```

Cài dependencies:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

Build:

```bash
colcon build --base-paths src
```

Test:

```bash
colcon test --base-paths src
colcon test-result --verbose
```

## 8.2. BR — Mission Strategy

```bash
cd BR/RoboconminiPC
```

Hiển thị chiến thuật:

```bash
python3 Robocon.py --show-strategy
```

Kiểm tra điều kiện sẵn sàng:

```bash
python3 Robocon.py --preflight-only
```

Chạy mission entry point:

```bash
python3 Robocon.py
```

`Robocon.py` là entry point duy nhất được thiết kế cho full mission. Chương trình có preflight fail-closed và sẽ không cho phép chạy full mission khi các điều kiện bắt buộc chưa được đáp ứng.

## 8.3. BR — STM32F767 Firmware

Mở project:

```text
BR/Robocon/Robocon.ioc
```

Sử dụng STM32CubeIDE để:

1. Kiểm tra cấu hình MCU và ngoại vi.
2. Đối chiếu pin map.
3. Build Debug hoặc Release.
4. Kiểm tra file ELF được tạo.
5. Nạp firmware vào NUCLEO-F767ZI.
6. Kiểm tra giao tiếp Ethernet và UART.
7. Kiểm thử từng cơ cấu riêng biệt trước khi tích hợp.

Chạy host-side tests từ thư mục firmware:

```bash
cd BR/Robocon

for test in Tests/run_*test.sh; do
    bash "$test"
done
```

Các bài kiểm thử host không thay thế việc build target bằng STM32CubeIDE và kiểm tra phần cứng thực tế.

## 8.4. TR — ESP32

Trong thư mục:

```bash
cd TR/ESP32
```

Tạo file cấu hình Wi-Fi:

```bash
cp wifi_secrets.example.h wifi_secrets.h
```

Cập nhật SSID và password trong file `wifi_secrets.h`, sau đó nạp `ESP32.ino` bằng Arduino IDE.

Không commit mật khẩu Wi-Fi thật lên repository.

## 8.5. TR — Arduino Mega 2560

Mở:

```text
TR/Arduinomega2560/Arduinomega2560.ino
```

Cấu hình:

```text
Board: Arduino Mega 2560
Processor: ATmega2560
```

Kiểm tra UART, IBT-2, encoder và hệ thống van trước khi thử chuyển động.

## 8.6. TR — Ubuntu Controller

Cài pygame:

```bash
python3 -m pip install pygame
```

Chạy:

```bash
python3 TR/Ubuntu26.04/ps2_wifi.py
```

Kết nối máy tính với Wi-Fi Access Point của ESP32 trước khi vận hành.

---

# 09. TESTING & VALIDATION

Dự án áp dụng quy trình kiểm thử theo từng cấp độ để giảm rủi ro khi tích hợp.

| Level | Test | Objective |
|---|---|---|
| 01 | Power & Electrical | Kiểm tra nguồn và đấu nối |
| 02 | GPIO | Kiểm tra tín hiệu điều khiển |
| 03 | UART / UDP | Kiểm tra truyền thông |
| 04 | Encoder | Kiểm tra chiều và số xung |
| 05 | Motor Control | Kiểm tra chiều quay và tốc độ |
| 06 | PID | Hiệu chỉnh vòng điều khiển |
| 07 | Camera / Vision | Kiểm tra nhận diện và Depth |
| 08 | LiDAR / IMU | Kiểm tra dữ liệu cảm biến |
| 09 | SLAM / Navigation | Kiểm tra bản đồ và điều hướng |
| 10 | Pneumatic | Kiểm tra van và xy lanh |
| 11 | Mission FSM | Kiểm tra trình tự nhiệm vụ |
| 12 | System Integration | Kiểm thử toàn hệ thống |

### Existing Software Tests

Tài liệu dự án ghi nhận các nhóm kiểm thử:

- STM32 protocol framing và CRC.
- Sequence handling và ACK serialization.
- Safety Manager policy.
- I/O map consistency.
- Pneumatic actuator FSM.
- ROS 2 Mission Manager.
- UDP bridge và telemetry.
- Camera framing.
- Vision message contracts.
- LiDAR scan validation.
- Localization configuration.
- Navigation action integration.
- SLAM và bringup launch contracts.

Các tài liệu audit ghi nhận 53 bài kiểm thử phần mềm trong một lần chạy workspace. Cần chạy lại build/test trên commit hiện tại để xác nhận trạng thái mới nhất.

### Continuous Integration

Repository có các workflow cấu hình cho kiểm thử firmware và ROS 2 trong thư mục con của hai project BR. Nếu muốn GitHub Actions tự động nhận diện workflow, cần đưa các file workflow vào đúng vị trí `.github/workflows/` ở cấp repository.

---

# 10. SAFETY & RELIABILITY

An toàn là yêu cầu bắt buộc đối với robot tự hành và robot có cơ cấu công suất lớn.

### Software Safety

- Command validation.
- Communication watchdog.
- CRC and sequence validation.
- Duplicate command protection.
- Motion enable gate.
- Fail-closed behavior.
- Fault latching.
- Actuator timeout.
- Limit-switch monitoring.
- Emergency STOP handling.

### Hardware Safety

- Emergency Stop độc lập.
- Bảo vệ quá dòng và ngắn mạch.
- Cầu chì cho các nhánh nguồn.
- Driver công suất phù hợp.
- Mạch dập xung cho cuộn van.
- Kiểm tra mức logic và cực tính công tắc.
- Cơ chế ngắt năng lượng nguy hiểm.

### Commissioning Warning

Trong cấu hình hiện tại:

```text
PNEUMATIC_IO_COMMISSIONED = 0
SAFETY_IO_COMMISSIONED   = 0
```

Các cờ này mặc định khóa chức năng tương ứng cho đến khi kiểm tra phần cứng, cực tính tín hiệu, driver MOSFET, công tắc hành trình và mạch an toàn.

**Không bật các cờ commissioning chỉ để thử chạy phần mềm.** Việc nghiệm thu phải dựa trên kiểm tra điện, cơ khí và thử nghiệm có kiểm soát.

---

# 11. PROJECT DEVELOPMENT STATUS

Bảng dưới đây phân biệt giữa việc đã có mã nguồn và việc đã nghiệm thu trên robot.

| Subsystem | Software Status | Physical Validation |
|---|---|---|
| BR STM32 firmware | Có các module điều khiển chính | Cần nghiệm thu phần cứng |
| BR UDP protocol | Có framing, CRC, ACK và telemetry | Cần kiểm tra trên liên kết thật |
| BR ROS 2 workspace | Có 11 packages | Cần tích hợp runtime đầy đủ |
| BR Task Manager | Có FSM và recovery logic | Cần kiểm thử nhiệm vụ thực |
| BR Computer Vision | Có pipeline và Earth checkpoint | Thiếu các model mục tiêu còn lại |
| BR RGB-D calibration | Có cấu hình và calibration gate | Chưa xác nhận hiệu chuẩn |
| BR LiDAR | Có monitor/scan validation | Driver đúng model chưa xác nhận |
| BR Localization | Có EKF wrapper | Thiếu nguồn odometry/IMU đã hiệu chuẩn |
| BR SLAM | Có SLAM Toolbox integration | Cần TF và dữ liệu cảm biến thực |
| BR Navigation | Có Nav2 integration | Waypoint và thông số sân còn cần commissioning |
| BR Pneumatic | Có actuator FSM | MOSFET và van chưa được commissioning |
| TR Ubuntu Controller | Có chương trình đọc tay cầm và gửi UDP | Cần thử nghiệm kết nối thực |
| TR ESP32 | Có UDP-to-UART bridge | Cần kiểm tra hệ thống thật |
| TR Arduino Mega | Có Mecanum, encoder, PID và pneumatic source | Cần hiệu chuẩn tải và cơ cấu |
| Full System | Đang tích hợp | Chưa có xác nhận nghiệm thu full mission |

### Current BR Integration Blockers

Các hạng mục quan trọng cần hoàn thiện:

1. Bổ sung checkpoint cho Sky, Mustika, stairs, placement area và Central Pillar.
2. Hiệu chuẩn RGB-D, intrinsics và camera-to-robot transform.
3. Xác nhận LiDAR model, driver, serial configuration.
4. Hoàn thiện wheel odometry và IMU data producers.
5. Hoàn thiện robot URDF/Xacro và TF.
6. Đo waypoint map-frame trên sân.
7. Hiệu chuẩn footprint, costmap và Nav2 parameters.
8. Kiểm tra thực tế UART Hoverboard và encoder.
9. Nghiệm thu driver MOSFET, van khí nén và limit switches.
10. Nghiệm thu E-stop phần cứng.
11. Tích hợp phản hồi cơ cấu vào full mission executor.
12. Chạy thử toàn bộ chiến thuật với robot có tải.

---

# 12. ENGINEERING DOCUMENTATION

Tài liệu kỹ thuật quan trọng được lưu trực tiếp trong repository.

### BR — STM32 Documentation

```text
BR/Robocon/Documentation/
├── BR_ARCHITECTURE.md
├── BR_FIELD_AUTONOMY.md
├── BR_MECHANISM_PROFILE.md
├── BR_SYSTEM_AUDIT.md
├── FULL_STRATEGY_READINESS.md
├── STM32_PIN_MAP_105.md
├── STM32_PIN_CONFLICTS.md
├── TASK_MANAGER_PROTOCOL.md
└── UDP_PROTOCOL.md
```

### BR — Mini PC Documentation

```text
BR/RoboconminiPC/
├── README.md
├── Documentation/
└── ros2_ws/
    └── README.md
```

### TR — Firmware Sources

```text
TR/
├── Ubuntu26.04/ps2_wifi.py
├── ESP32/ESP32.ino
└── Arduinomega2560/Arduinomega2560.ino
```

---

# 13. DEVELOPMENT WORKFLOW

Dự án sử dụng Git và GitHub để quản lý mã nguồn, đồng bộ các module và theo dõi lịch sử phát triển.

```mermaid
flowchart TD
    A["Engineering Requirements"]
    B["System Architecture"]
    C["Module Assignment"]
    D["Implementation"]
    E["Module Testing"]
    F["System Integration"]
    G["Robot Validation"]
    H["Code Review"]
    I["Git Commit"]
    J["GitHub Repository"]

    A --> B --> C --> D --> E
    E --> F --> G --> H --> I --> J
    G -->|Issue Found| D
```

### Development Rules

1. Mỗi module phải có phạm vi và trách nhiệm rõ ràng.
2. Không tự ý thay đổi giao thức chung giữa Mini PC và MCU.
3. Mọi thay đổi pin phải cập nhật `.ioc`, firmware và tài liệu pin map.
4. Không tích hợp code chưa qua kiểm thử module.
5. Không sử dụng ACK thay cho xác nhận hoàn thành cơ cấu.
6. Không commit mật khẩu, token hoặc thông tin nhạy cảm.
7. Mọi thay đổi quan trọng cần có mô tả và lịch sử commit.
8. Kiểm tra trạng thái thực tế trước khi đánh dấu một chức năng hoàn thành.

---

# 14. FUTURE DEVELOPMENT ROADMAP

| Phase | Objective |
|---|---|
| Phase 1 | Hoàn thiện firmware và kiểm tra phần cứng BR |
| Phase 2 | Hoàn thiện các model và calibration thị giác |
| Phase 3 | Hoàn thiện LiDAR, IMU, odometry và SLAM |
| Phase 4 | Hoàn thiện Nav2 và waypoint sân đấu |
| Phase 5 | Tích hợp Task Manager với các cơ cấu thực |
| Phase 6 | Hoàn thiện điều khiển TR và hiệu chuẩn PID |
| Phase 7 | Tích hợp BR và TR theo chiến thuật |
| Phase 8 | Kiểm thử tải, độ ổn định và thời gian thi đấu |
| Phase 9 | Nghiệm thu toàn hệ thống |

---

# 15. PROJECT TEAM & ENGINEERING DOMAINS

**ABU Robocon 2027 — Robotics Engineering Team**

Các lĩnh vực chuyên môn:

- Mechanical Design & Manufacturing.
- Electrical & Power Systems.
- Embedded Firmware.
- Motor Control & PID.
- Computer Vision & AI.
- ROS 2 & Autonomous Navigation.
- SLAM & Localization.
- Pneumatic Actuation.
- System Integration & Testing.

Dự án được phát triển theo phương pháp chia module, phối hợp liên ngành và tích hợp từng bước.

---

# 16. FINAL VISION

<div align="center">

## ENGINEERING THE FUTURE OF ROBOTICS

### AUTONOMY · INTELLIGENCE · PRECISION · INTEGRATION

**BR — Autonomous Intelligence**

**TR — Human-Controlled Precision**

Hai nền tảng robot với hai kiến trúc điều khiển khác nhau, cùng được phát triển trong một hệ thống kỹ thuật thống nhất.

Từ cơ khí, điện tử, firmware, điều khiển động cơ đến trí tuệ nhân tạo và điều hướng tự động — mỗi module là một phần của một mục tiêu lớn hơn.

# ROBOCON 2027

### BUILT TO ENGINEER. DESIGNED TO COMPETE.

**Repository:** `luongngoctu3010/Robocon2027`

</div>
