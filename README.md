<div align="center">

# 🤖 ABU ROBOCON 2027
## AUTONOMOUS ROBOTICS & INTELLIGENT CONTROL SYSTEM

### BR × TR | ROBOTICS ENGINEERING | AUTONOMOUS NAVIGATION | REAL-TIME CONTROL

**TWO ROBOTS — ONE INTEGRATED MISSION — ONE ENGINEERING VISION**

[![Season](https://img.shields.io/badge/SEASON-2027-1565C0?style=for-the-badge)](https://github.com/luongngoctu3010/Robocon2027)
[![Platforms](https://img.shields.io/badge/PLATFORMS-BR%20%2B%20TR-673AB7?style=for-the-badge)](https://github.com/luongngoctu3010/Robocon2027)
[![ROS2](https://img.shields.io/badge/ROS-2-22314E?style=for-the-badge&logo=ros)](https://www.ros.org/)
[![STM32](https://img.shields.io/badge/STM32-F767-03234B?style=for-the-badge&logo=stmicroelectronics)](https://www.st.com/)
[![Arduino](https://img.shields.io/badge/Arduino-Mega%202560-00979D?style=for-the-badge&logo=arduino)](https://www.arduino.cc/)
[![Python](https://img.shields.io/badge/Python-3.x-3776AB?style=for-the-badge&logo=python)](https://www.python.org/)
[![Status](https://img.shields.io/badge/PROJECT-UNDER%20DEVELOPMENT-orange?style=for-the-badge)](https://github.com/luongngoctu3010/Robocon2027)

**A ROBOTICS ENGINEERING PROJECT FOR ABU ROBOCON 2027**

*Designed to combine autonomous intelligence, embedded control, computer vision, mechanical engineering and multi-robot coordination.*

</div>

---

# 🌌 01. PROJECT OVERVIEW

**Robocon 2027** là dự án nghiên cứu, thiết kế và phát triển hệ thống robot thi đấu ABU Robocon 2027, bao gồm hai nền tảng robot phối hợp thực hiện nhiệm vụ trên sân đấu:

- **BR – Autonomous Robot:** Robot tự hành, tích hợp thị giác máy tính, SLAM, định vị, điều hướng và hệ thống điều khiển cơ cấu chấp hành.
- **TR – Teleoperated Robot:** Robot điều khiển bằng tay cầm, sử dụng hệ truyền động Mecanum, điều khiển tốc độ vòng kín PID và hệ thống gắp vật thể bằng khí nén.

Dự án được xây dựng theo định hướng thiết kế hệ thống robot tích hợp, trong đó phần mềm cấp cao, bộ điều khiển nhúng, cảm biến, truyền thông và cơ cấu cơ khí được phân chia thành những module độc lập.

### Core Engineering Objectives

| Lĩnh vực | Mục tiêu |
|---|---|
| Autonomous Robotics | Phát triển robot BR có khả năng tự hành |
| Computer Vision | Nhận diện và xác định vị trí vật thể |
| SLAM & Localization | Xây dựng bản đồ và xác định vị trí robot |
| Navigation | Điều hướng theo bản đồ và waypoint |
| Embedded Systems | Thiết kế firmware STM32 và Arduino |
| Motion Control | Điều khiển động cơ và PID encoder |
| Pneumatic Systems | Điều khiển van điện từ và xy lanh |
| System Integration | Tích hợp phần cứng và phần mềm |
| Mission Planning | Điều phối trình tự nhiệm vụ thi đấu |
| Safety Engineering | Kiểm soát lỗi và bảo vệ hệ thống |

---

# 🏆 02. SYSTEM ARCHITECTURE

Hệ thống gồm hai robot có kiến trúc điều khiển độc lập nhưng cùng hướng đến mục tiêu hoàn thành chiến thuật Robocon 2027.

```mermaid
flowchart TB

    subgraph PROJECT["ABU ROBOCON 2027"]
        direction LR

        subgraph BR["BR - AUTONOMOUS ROBOT"]
            B1["RGB-D Camera / LiDAR"]
            B2["Mini PC - Ubuntu"]
            B3["ROS 2 / SLAM / Nav2"]
            B4["Mission Manager"]
            B5["UDP Ethernet"]
            B6["STM32F767"]
            B7["Hoverboard Controllers"]
            B8["BLDC Motors / Actuators"]

            B1 --> B2
            B2 --> B3
            B3 --> B4
            B4 --> B5
            B5 --> B6
            B6 --> B7
            B6 --> B8
        end

        subgraph TR["TR - TELEOPERATED ROBOT"]
            T1["PS2 Controller"]
            T2["Ubuntu Mini PC"]
            T3["Wi-Fi / UDP"]
            T4["ESP32"]
            T5["UART"]
            T6["Arduino Mega 2560"]
            T7["IBT-2 / Encoder"]
            T8["4 Mecanum Motors"]
            T9["Pneumatic System"]

            T1 --> T2
            T2 --> T3
            T3 --> T4
            T4 --> T5
            T5 --> T6
            T6 --> T7
            T7 --> T8
            T6 --> T9
        end
    end
```

### Engineering Philosophy

- Modular Architecture: Phân chia hệ thống thành các module độc lập.
- Distributed Control: Phân cấp xử lý giữa máy tính và vi điều khiển.
- Real-Time Response: Ưu tiên khả năng phản hồi nhanh và ổn định.
- Fault Handling: Phát hiện lỗi và chuyển hệ thống về trạng thái an toàn.
- Expandability: Cho phép phát triển và thay thế từng module.
- Hardware–Software Integration: Thiết kế phần mềm gắn liền với cấu hình phần cứng thực tế.

---

# 🤖 03. BR – AUTONOMOUS ROBOT

## 3.1. System Description

BR là nền tảng robot tự hành sử dụng Mini PC kết hợp STM32F767ZIT6.

Mini PC đảm nhiệm xử lý dữ liệu cảm biến, nhận diện vật thể, xây dựng bản đồ, định vị, điều hướng và quản lý chiến thuật.

STM32F767 đảm nhiệm giao tiếp Ethernet, xử lý lệnh điều khiển, điều khiển động cơ, servo, động cơ bước, cảm biến và các cơ cấu chấp hành.

## 3.2. Hardware Architecture

| Thành phần | Thiết bị | Chức năng |
|---|---|---|
| Main Computer | ASUS Mini PC PN63-S1 | Xử lý ROS 2 và chiến thuật |
| Main Controller | STM32F767ZIT6 | Điều khiển thời gian thực |
| RGB-D Camera | Orbbec Astra Pro | Thu nhận hình ảnh và chiều sâu |
| LiDAR | YDLIDAR A10 (dự kiến) | Đo khoảng cách môi trường |
| IMU | BNO08x | Đo hướng và chuyển động |
| Ultrasonic | HC-SR04 | Đo khoảng cách an toàn |
| Motor Controller | STM32F103 + GD32F103 Hoverboard | Điều khiển BLDC |
| Drive Motors | 4 BLDC Motors | Truyền động robot |
| Servo | MG995 | Điều khiển góc camera và Sky |
| Stepper Driver | TB6600 | Điều khiển nâng hạ |
| Pneumatic | 6 van 5/2 hai cuộn | Điều khiển cơ cấu khí nén |

## 3.3. Software Architecture

BR được phát triển trên nền tảng Ubuntu và ROS 2, sử dụng kiến trúc package độc lập.

| ROS 2 Package | Chức năng |
|---|---|
| `br_interfaces` | Định nghĩa message và interface |
| `br_udp_bridge` | Giao tiếp UDP với STM32 |
| `br_task_manager` | Quản lý chiến thuật và trạng thái nhiệm vụ |
| `br_camera` | Thu nhận dữ liệu camera |
| `br_vision` | Xử lý ảnh và nhận diện vật thể |
| `br_lidar` | Xử lý và giám sát LiDAR |
| `br_localization` | Định vị robot bằng EKF |
| `br_navigation` | Điều hướng bằng Nav2 |
| `br_description` | Mô hình robot và TF |
| `br_slam` | Xây dựng bản đồ bằng SLAM Toolbox |
| `br_bringup` | Khởi chạy và tích hợp hệ thống |

### 3.4. Computer Vision

Hệ thống thị giác máy tính sử dụng camera Orbbec Astra Pro kết hợp YOLO và dữ liệu Depth.

Các chức năng được phát triển:

- Thu nhận ảnh RGB.
- Thu nhận dữ liệu Depth.
- Nhận diện vật thể bằng YOLO.
- Xác định vị trí vật thể trong ảnh.
- Ước lượng khoảng cách bằng Depth.
- Xây dựng tọa độ không gian 3D.
- Theo dõi và hỗ trợ tiếp cận vật thể.

Dữ liệu nhận diện được đóng gói thành các message ROS 2 để phục vụ điều phối nhiệm vụ.

### 3.5. SLAM & Autonomous Navigation

Hệ thống điều hướng BR được thiết kế theo chuỗi:

```text
LiDAR + IMU + Wheel Odometry
              |
              v
       SENSOR PROCESSING
              |
              v
        SLAM TOOLBOX
              |
              v
       MAP GENERATION
              |
              v
       LOCALIZATION
              |
              v
          NAV2
              |
              v
       PATH PLANNING
              |
              v
          /cmd_vel
              |
              v
         UDP BRIDGE
              |
              v
          STM32F767
              |
              v
       HOVERBOARD DRIVE
```

Các thành phần chính:

- SLAM Toolbox.
- Robot Localization EKF.
- Nav2.
- SmacPlanner2D.
- Costmap.
- Waypoint Navigation.
- Motion Command Bridge.

Lưu ý: Việc vận hành tự hành trên sân thật còn phụ thuộc vào bản đồ, TF, hiệu chuẩn cảm biến, waypoint đo thực tế và kiểm thử hệ thống.

### 3.6. Mission Management

BR có module `br_task_manager` sử dụng Finite State Machine (FSM) để quản lý trình tự nhiệm vụ.

Các nguyên tắc thiết kế:

- Quản lý trạng thái nhiệm vụ.
- Kiểm tra điều kiện trước khi chuyển trạng thái.
- Theo dõi thời gian thực hiện từng giai đoạn.
- Xử lý timeout.
- Tiếp nhận phản hồi từ các module.
- Chuyển sang trạng thái Emergency Stop khi phát hiện lỗi.
- Yêu cầu xác nhận thực tế trước khi ghi nhận hoàn thành nhiệm vụ.

Hệ thống không coi việc gửi lệnh thành công là bằng chứng cơ cấu đã thực hiện thành công.

---

# 🦾 04. TR – TELEOPERATED ROBOT

## 4.1. System Description

TR là robot điều khiển bằng tay cầm PS2 thông qua máy tính Ubuntu, truyền lệnh không dây đến ESP32 và Arduino Mega 2560.

Hệ thống sử dụng bốn bánh Mecanum để tạo khả năng di chuyển đa hướng.

Arduino Mega thực hiện điều khiển tốc độ vòng kín PID dựa trên dữ liệu encoder và điều khiển ba cơ cấu khí nén.

## 4.2. Communication Architecture

```mermaid
flowchart LR

    A["PS2 Controller"]
    B["Ubuntu Mini PC"]
    C["Wi-Fi UDP"]
    D["ESP32"]
    E["UART2"]
    F["Arduino Mega 2560"]

    G["IBT-2 Drivers"]
    H["4 Mecanum Motors"]
    I["Encoder Feedback"]
    J["3 Pneumatic Mechanisms"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G
    G --> H
    H --> I
    I --> F
    F --> J
```

### 4.3. Hardware Configuration

| Thành phần | Thiết bị |
|---|---|
| Input Device | PS2 USB Controller |
| Main Computer | Ubuntu Mini PC |
| Wireless Controller | ESP32 |
| Main MCU | Arduino Mega 2560 |
| Motor Driver | 4 × IBT-2 |
| Drive System | 4 × Mecanum Wheels |
| Feedback | 4 × Encoder |
| Pneumatic | 3 × Double-solenoid 5/2 valves |

### 4.4. Mecanum Drive System

Robot sử dụng bốn bánh Mecanum bố trí theo cấu hình:

| Motor | Vị trí |
|---|---|
| M1 | Front Right |
| M2 | Front Left |
| M3 | Rear Left |
| M4 | Rear Right |

Mô hình điều khiển:

```text
M1 = Vy + Vx + W
M2 = Vy - Vx - W
M3 = Vy + Vx - W
M4 = Vy - Vx + W
```

Trong đó:

- `Vx`: Thành phần vận tốc ngang.
- `Vy`: Thành phần vận tốc tiến/lùi.
- `W`: Thành phần vận tốc quay.

Hệ thống sử dụng thuật toán chuẩn hóa tốc độ để hạn chế lệnh vượt giới hạn điều khiển.

### 4.5. PID Speed Control

Mỗi động cơ có vòng điều khiển PID độc lập.

```text
Joystick Command
       |
       v
Mecanum Kinematics
       |
       v
Target RPM
       |
       v
PID Controller
       |
       v
PWM Output
       |
       v
IBT-2 Driver
       |
       v
DC Motor
       |
       v
Encoder Feedback
       |
       +------> PID
```

Các thông số được cấu hình độc lập cho từng động cơ:

- Target RPM.
- Measured RPM.
- PID Error.
- Integral.
- Derivative.
- PWM Output.

### 4.6. Pneumatic Control

TR sử dụng ba cơ cấu khí nén, mỗi cơ cấu điều khiển bằng một van điện từ 5/2 hai cuộn.

Các chức năng:

- Điều khiển gắp.
- Điều khiển nhả.
- Điều khiển độc lập từng cơ cấu.
- Chống kích đồng thời hai cuộn trên cùng van.
- Điều khiển theo cạnh nhấn nút.
- Tự động ngắt xung điều khiển theo thời gian cấu hình.

### 4.7. Communication Protocol

| Thành phần | Cấu hình |
|---|---|
| ESP32 IP | 192.168.1.100 |
| UDP Port | 5000 |
| UART Baudrate | 115200 |
| ESP32 TX | GPIO17 |
| ESP32 RX | GPIO16 |
| Mega RX1 | D19 |
| Mega TX1 | D18 |

Gói dữ liệu điều khiển:

```text
LX,LY,RX,RY,BUTTONS
```

Arduino Mega kiểm tra tính hợp lệ của gói tin trước khi cập nhật lệnh điều khiển.

Watchdog được sử dụng để dừng động cơ và ngắt các cuộn van khi mất kết nối.

---

# ⚡ 05. EMBEDDED SYSTEMS

## STM32F767ZIT6 – BR

Firmware được phát triển bằng C và STM32CubeIDE.

Các chức năng chính:

- Ethernet RMII.
- UDP communication.
- Motion command processing.
- Hoverboard UART communication.
- Servo PWM.
- Stepper motor control.
- Pneumatic control.
- Sensor acquisition.
- Limit switch monitoring.
- Telemetry.
- ACK / FAULT handling.
- Motion timeout.

### Hoverboard Communication

```text
STM32F767
    |
    +---- UART 1 ---- STM32F103 ---- Front Left / Front Right
    |
    +---- UART 3 ---- GD32F103 ---- Rear Left / Rear Right
```

### Actuator Control

Firmware quản lý các nhóm cơ cấu:

- 4 BLDC drive motors.
- 2 stepper motors.
- 2 MG995 servos.
- 6 double-coil pneumatic valves.
- Sensor and limit-switch interfaces.

Các chân GPIO, timer, UART và Ethernet được quản lý trong tài liệu cấu hình STM32 riêng.

**Lưu ý:** Không kết nối trực tiếp tải động cơ hoặc cuộn van công suất vào GPIO STM32. Phải sử dụng driver công suất phù hợp.

## Arduino Mega 2560 – TR

Firmware được phát triển bằng Arduino C/C++.

Các chức năng chính:

- UART communication.
- Command parser.
- Mecanum kinematics.
- Encoder interrupt.
- Four-channel PID.
- IBT-2 PWM control.
- Pneumatic pulse control.
- Communication watchdog.
- Serial diagnostics.

---

# 🧠 06. MISSION & CONTROL ENGINEERING

Dự án sử dụng kiến trúc điều khiển phân tầng.

| Layer | Thành phần | Vai trò |
|---|---|---|
| Strategic Layer | Mission Manager | Quản lý chiến thuật |
| Perception Layer | Camera / YOLO / LiDAR | Nhận thức môi trường |
| Navigation Layer | SLAM / EKF / Nav2 | Định vị và điều hướng |
| Communication Layer | UDP / UART | Truyền lệnh |
| Control Layer | STM32 / Mega | Điều khiển thời gian thực |
| Actuation Layer | Motor / Servo / Pneumatic | Thực thi cơ cấu |

Kiến trúc này giúp phân chia trách nhiệm rõ ràng, thuận tiện cho việc phát triển, kiểm thử và tích hợp.

---

# 🛠️ 07. TECHNOLOGY STACK

| Nhóm | Công nghệ |
|---|---|
| Operating System | Ubuntu |
| Robotics Middleware | ROS 2 |
| Programming | C, C++, Python |
| Computer Vision | OpenCV, YOLO |
| RGB-D Processing | Orbbec SDK |
| Mapping | SLAM Toolbox |
| Localization | Robot Localization EKF |
| Navigation | Nav2 |
| Path Planning | SmacPlanner2D |
| Embedded Development | STM32CubeIDE |
| Microcontrollers | STM32F767, ESP32, Arduino Mega |
| Motor Control | PWM, Encoder, PID |
| Communication | Ethernet, UDP, UART |
| Mechanical Design | SolidWorks |
| Version Control | Git, GitHub |

---

# 📂 08. REPOSITORY STRUCTURE

```text
Robocon2027/
│
├── BR/
│   │
│   ├── Robocon/
│   │   ├── Core/
│   │   ├── Drivers/
│   │   ├── Middlewares/
│   │   ├── STM32CubeIDE/
│   │   ├── Documentation/
│   │   ├── Robocon.ioc
│   │   └── MINIPC_PROTOCOL.md
│   │
│   └── RoboconminiPC/
│       │
│       ├── Robocon.py
│       ├── Documentation/
│       ├── br_robot/
│       ├── br_vision/
│       ├── ros2_ws/
│       │   └── src/
│       │       ├── br_interfaces/
│       │       ├── br_udp_bridge/
│       │       ├── br_task_manager/
│       │       ├── br_camera/
│       │       ├── br_vision/
│       │       ├── br_lidar/
│       │       ├── br_localization/
│       │       ├── br_navigation/
│       │       ├── br_description/
│       │       ├── br_slam/
│       │       └── br_bringup/
│       │
│       └── FULL_MISSION_READINESS_CHECKLIST.md
│
├── TR/
│   │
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

*Đây là sơ đồ các thành phần chính, không phải danh sách đầy đủ mọi tệp trong repository.*

---

# 🚀 09. DEVELOPMENT & BUILD

## BR – ROS 2

Đi đến workspace:

```bash
cd BR/RoboconminiPC/ros2_ws
```

Nạp môi trường ROS 2:

```bash
source /opt/ros/lyrical/setup.bash
```

Build:

```bash
colcon build --base-paths src
```

Test:

```bash
colcon test --base-paths src
```

## BR – Mission Strategy

Đi đến thư mục:

```bash
cd BR/RoboconminiPC
```

Xem chiến thuật:

```bash
python3 Robocon.py --show-strategy
```

Kiểm tra cấu hình:

```bash
python3 Robocon.py --preflight-only
```

Chạy chế độ kiểm tra tiếp cận Earth:

```bash
python3 Robocon.py --mode earth-approach
```

Chạy mission đầy đủ:

```bash
python3 Robocon.py
```

Chỉ vận hành mission đầy đủ sau khi toàn bộ điều kiện preflight, phần cứng và an toàn được nghiệm thu.

## BR – STM32

1. Mở project bằng STM32CubeIDE.
2. Kiểm tra cấu hình `.ioc`.
3. Build firmware.
4. Kiểm tra các ngoại vi và cấu hình chân.
5. Nạp firmware xuống NUCLEO-F767ZI.
6. Kiểm tra Ethernet, UDP và telemetry.
7. Kiểm tra từng cơ cấu riêng biệt trước khi tích hợp.

## TR – ESP32

Cấu hình Wi-Fi:

```bash
cp wifi_secrets.example.h wifi_secrets.h
```

Chỉnh SSID và mật khẩu trong `wifi_secrets.h`.

Nạp `ESP32.ino` bằng Arduino IDE.

## TR – Arduino Mega

Mở:

```text
TR/Arduinomega2560/Arduinomega2560.ino
```

Chọn:

```text
Board: Arduino Mega 2560
Processor: ATmega2560
```

Kiểm tra kết nối UART, encoder và driver trước khi thử chuyển động.

## TR – Ubuntu Controller

Cài thư viện:

```bash
python3 -m pip install pygame
```

Chạy:

```bash
python3 TR/Ubuntu26.04/ps2_wifi.py
```

---

# 🧪 10. TESTING & VALIDATION

Dự án áp dụng quy trình kiểm thử theo từng module trước khi tích hợp toàn hệ thống.

| Cấp độ | Nội dung |
|---|---|
| Level 1 | Kiểm tra linh kiện và nguồn |
| Level 2 | Kiểm tra tín hiệu GPIO |
| Level 3 | Kiểm tra UART và UDP |
| Level 4 | Kiểm tra động cơ và encoder |
| Level 5 | Kiểm tra PID |
| Level 6 | Kiểm tra camera và cảm biến |
| Level 7 | Kiểm tra SLAM và Navigation |
| Level 8 | Kiểm tra cơ cấu khí nén |
| Level 9 | Kiểm tra Mission Manager |
| Level 10 | Tích hợp và thử nghiệm toàn hệ thống |

### Software Verification

Workspace ROS 2 hiện ghi nhận:

- 11 package.
- 53 automated tests passing.
- Kiểm thử giao thức UDP.
- Kiểm thử Mission FSM.
- Kiểm thử fault routing.
- Kiểm thử camera và vision interfaces.
- Kiểm thử LiDAR.
- Kiểm thử localization.
- Kiểm thử navigation.
- Kiểm thử SLAM và bringup.

Các kết quả này là kiểm thử phần mềm, không thay thế kiểm nghiệm phần cứng và chạy thử trên sân.

### Safety Engineering

Các nguyên tắc an toàn:

- Fail-closed motion gate.
- Communication watchdog.
- Command validation.
- Emergency Stop.
- Limit switch monitoring.
- Pneumatic output protection.
- Hardware driver isolation.
- Physical reset and safety verification.

Không chạy thử robot khi chưa có phương án dừng khẩn cấp, giám sát nguồn và vùng thử nghiệm an toàn.

---

# 📋 11. PROJECT DEVELOPMENT STATUS

Trạng thái được phân biệt giữa phần mềm đã triển khai và phần cứng đã nghiệm thu.

| Module | Trạng thái |
|---|---|
| BR ROS 2 package architecture | Implemented |
| BR Task Manager FSM | Implemented |
| BR UDP Bridge | Implemented |
| BR STM32 firmware | Under development |
| BR Computer Vision | Partially implemented |
| BR LiDAR integration | Pending commissioning |
| BR SLAM | Integration pending |
| BR Localization | Integration pending |
| BR Nav2 | Integration pending |
| BR Physical Mission Execution | Pending integration |
| TR ESP32 communication | Implemented in source |
| TR Arduino Mega firmware | Implemented in source |
| TR Mecanum control | Implemented in source |
| TR Encoder PID | Implemented in source |
| TR Pneumatic control | Implemented in source |
| Full Robot Validation | Pending |

*Trạng thái trên phản ánh tài liệu và mã nguồn được lưu trong repository, không phải kết quả nghiệm thu độc lập tại sân đấu.*

---

# 📚 12. ENGINEERING DOCUMENTATION

Tài liệu kỹ thuật được lưu trữ trực tiếp trong repository.

### BR Documentation

- `BR/Robocon/Documentation/BR_ARCHITECTURE.md`
- `BR/Robocon/Documentation/BR_SYSTEM_AUDIT.md`
- `BR/Robocon/Documentation/BR_FIELD_AUTONOMY.md`
- `BR/Robocon/Documentation/BR_MECHANISM_PROFILE.md`
- `BR/Robocon/Documentation/TASK_MANAGER_PROTOCOL.md`
- `BR/Robocon/MINIPC_PROTOCOL.md`
- `BR/RoboconminiPC/ros2_ws/README.md`
- `BR/RoboconminiPC/FULL_MISSION_READINESS_CHECKLIST.md`

### TR Documentation & Firmware

- `TR/ESP32/ESP32.ino`
- `TR/Arduinomega2560/Arduinomega2560.ino`
- `TR/Ubuntu26.04/ps2_wifi.py`

---

# 🔧 13. DEVELOPMENT WORKFLOW

Dự án sử dụng Git và GitHub để quản lý mã nguồn.

```mermaid
flowchart TD
    A["Engineering Requirements"]
    B["System Architecture"]
    C["Module Development"]
    D["Local Testing"]
    E["Integration"]
    F["System Validation"]
    G["Git Commit"]
    H["GitHub Repository"]
    I["Continuous Development"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G
    G --> H
    H --> I
    I --> C
```

Quy tắc phát triển:

1. Mỗi module có trách nhiệm rõ ràng.
2. Không tự ý thay đổi giao thức truyền thông chung.
3. Mọi thay đổi GPIO phải cập nhật tài liệu.
4. Kiểm thử trước khi tích hợp.
5. Sử dụng Git để theo dõi lịch sử phát triển.
6. Không lưu mật khẩu, token hoặc thông tin truy cập trong repository.

---

# 🔮 14. FUTURE DEVELOPMENT

Các hướng phát triển tiếp theo:

- Hoàn thiện SLAM và bản đồ sân đấu.
- Hiệu chuẩn camera RGB-D.
- Hoàn thiện nhận diện các lớp vật thể cần thiết.
- Hoàn thiện định vị bằng LiDAR, IMU và encoder.
- Tích hợp Nav2 với waypoint thực tế.
- Hoàn thiện giao tiếp Mini PC và STM32.
- Tích hợp phản hồi hoàn thành cơ cấu vào Mission Manager.
- Nghiệm thu hệ thống van khí nén.
- Hoàn thiện cơ chế Emergency Stop phần cứng.
- Tối ưu chiến thuật và thời gian hoàn thành nhiệm vụ.
- Kiểm thử toàn bộ robot trong điều kiện sân đấu thực tế.

Mục tiêu cuối cùng là xây dựng một hệ thống robot có khả năng phối hợp chính xác, ổn định, an toàn và có thể tái hiện nhiệm vụ một cách tin cậy.

---

# 👨‍💻 15. PROJECT TEAM

**ABU Robocon 2027 – Robotics Engineering Team**

Project scope:

- Mechanical Engineering.
- Electrical Engineering.
- Embedded Systems.
- Autonomous Robotics.
- Computer Vision.
- Artificial Intelligence.
- Control Engineering.
- System Integration.

Mỗi thành viên phụ trách một hoặc nhiều module chuyên môn, phối hợp thông qua quy trình phát triển và tích hợp chung.

---

# 🏁 16. FINAL VISION

<div align="center">

## ENGINEERING THE FUTURE OF ROBOTICS

**AUTONOMY. INTELLIGENCE. PRECISION. INTEGRATION.**

Hai robot với hai kiến trúc điều khiển khác nhau.

Một nền tảng tự hành thông minh.

Một nền tảng điều khiển linh hoạt.

Một hệ thống kỹ thuật tích hợp được xây dựng từ cơ khí, điện tử, điều khiển và trí tuệ nhân tạo.

**ROBOCON 2027 — BUILT TO ENGINEER. DESIGNED TO COMPETE.**

---

[![GitHub](https://img.shields.io/badge/GitHub-ROBOCON2027-181717?style=for-the-badge&logo=github)](https://github.com/luongngoctu3010/Robocon2027)

**Repository:** `luongngoctu3010/Robocon2027`

</div>
