<div align="center">

# 🤖 ROBOCON 2027
### BR × TR · Nền tảng robot thi đấu đa cơ cấu

**Từ điều khiển tự hành và xử lý nhiệm vụ đến vận hành Mecanum, gắp và đặt vật thể.**

![Season](https://img.shields.io/badge/Season-2027-174EA6?style=for-the-badge)
![Robots](https://img.shields.io/badge/Platforms-BR%20%2B%20TR-6A3DAA?style=for-the-badge)
![Firmware](https://img.shields.io/badge/Firmware-STM32%20%7C%20Mega-00979D?style=for-the-badge&logo=arduino&logoColor=white)
![Software](https://img.shields.io/badge/Software-Python%20%7C%20ROS%202-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Status](https://img.shields.io/badge/Status-Đang%20phát%20triển-orange?style=for-the-badge)

*Hai nền tảng robot. Một mục tiêu: phối hợp chính xác trên sân Robocon 2027.*

</div>

---

## 🌟 Dự án

**Robocon2027** lưu trữ mã nguồn và tài liệu của hai nền tảng trong cùng một repository:

- **BR** — nền tảng robot dùng Mini PC và STM32F767. Phần mềm gồm điều phối chiến thuật, ROS 2, thị giác máy tính, giao tiếp UDP, điều khiển động cơ và các cơ cấu chấp hành.
- **TR** — nền tảng điều khiển Mecanum bằng tay cầm, Mini PC, ESP32 và Arduino Mega 2560; hỗ trợ ba xy lanh gắp khí nén.

BR và TR có cấu hình điều khiển, giao thức và phần cứng riêng. Hãy chọn đúng thư mục nền tảng trước khi build, nạp firmware hoặc đấu dây.

## 🧭 Bản đồ repository

```text
Robocon2027/
├── BR/
│   ├── Robocon/                 # STM32F767 · firmware, CubeIDE, tài liệu
│   └── RoboconminiPC/           # Mini PC · chiến thuật Python và ROS 2
├── TR/
│   ├── Arduinomega2560/         # Mecanum, PID encoder, UART và điều khiển van
│   ├── ESP32/                   # Wi‑Fi AP, UDP → UART
│   └── Ubuntu26.04/             # Đọc tay cầm và gửi gói UDP
└── README.md                    # Tổng quan BR + TR
```

### BR · Mini PC và STM32

```mermaid
flowchart LR
    C[RGB-D camera] --> V[Python vision · nhận diện vật thể]
    L[LiDAR] --> R[ROS 2 · localization / SLAM / Nav2]
    V --> T[Mission & task manager]
    R --> T
    T --> P[Mini PC · Robocon.py]
    P -->|UDP · motion / servo / actuator| S[STM32F767]
    S --> H[Hoverboard motor controllers]
    S --> A[Stepper · servo · I/O cơ cấu]
```

BR tổ chức các gói ROS 2 cho camera, vision, LiDAR, localization, navigation, SLAM, giao tiếp UDP và quản lý nhiệm vụ. Firmware STM32F767 xử lý chuyển động, telemetry, servo và giao tiếp phần cứng. Các giới hạn commissioning, giao thức và sơ đồ chân chi tiết nằm trong `BR/Robocon/Documentation/` và `BR/Robocon/MINIPC_PROTOCOL.md`.

**Khởi động từ Mini PC:** xem hướng dẫn tại [`BR/RoboconminiPC/ros2_ws/README.md`](BR/RoboconminiPC/ros2_ws/README.md). Tệp `Robocon.py` có các chế độ xem chiến thuật, preflight và chạy thử riêng. Luồng nhiệm vụ đầy đủ có các cổng kiểm tra phần cứng, hiệu chuẩn camera, waypoint, navigation và cơ cấu; không bỏ qua các cổng này khi chạy robot thật.

### TR · Điều khiển tay cầm và Mecanum

```mermaid
flowchart LR
    J[🎮 Tay cầm] -->|pygame · 50 Hz| M[Mini PC Ubuntu]
    M -->|Wi‑Fi · UDP 5000| E[ESP32 AP · 192.168.1.100]
    E -->|UART2 · 115200| A[Arduino Mega 2560]
    A -->|PWM + encoder| W[4 bánh Mecanum]
    A -->|D30–D35| P[3 van 5/2 hai cuộn]
```

Mega dùng LX/LY/RX để điều khiển chuyển động Mecanum và encoder để hồi tiếp tốc độ. Mỗi lần nhấn nút gắp hoặc nhả kích hoạt cuộn van tương ứng bằng xung mặc định 200 ms; có watchdog để dừng động cơ và ngắt cuộn van khi mất gói điều khiển.

| Xy lanh | Cuộn A · gắp | Bit nút | Cuộn B · nhả | Bit nút |
|---|---:|---:|---:|---:|
| Trên | D30 | 1 | D31 | 2 |
| Giữa | D32 | 8 | D33 | 16 |
| Dưới | D34 | 64 | D35 | 128 |

Thời gian xung được đặt bởi `VALVE_PULSE_MS` trong sketch Mega. Xác nhận yêu cầu cuộn van và chỉnh giá trị theo datasheet trước khi vận hành.

**Khởi động TR:** tạo `TR/ESP32/wifi_secrets.h` từ `wifi_secrets.example.h`, cấu hình SSID/mật khẩu, nạp `ESP32.ino` và `Arduinomega2560.ino`, nối GPIO17 ESP32 sang D19 Mega cùng GND chung; trên Mini PC cài `pygame`, kết nối vào Wi‑Fi của ESP32 và chạy:

```bash
python3 -m pip install pygame
python3 TR/Ubuntu26.04/ps2_wifi.py
```

## 🧰 Công nghệ

| Lớp | BR | TR |
|---|---|---|
| Máy tính điều khiển | Mini PC · Python · ROS 2 | Mini PC · Python · pygame |
| Bộ điều khiển | STM32F767 · STM32CubeIDE | Arduino Mega 2560 |
| Mạng / giao tiếp | UDP và UART tới bộ điều khiển động cơ | ESP32 SoftAP · UDP · UART2 |
| Cơ cấu chính | Bánh truyền động, nâng hạ, servo và cơ cấu nhiệm vụ | 4 bánh Mecanum, 3 xy lanh khí nén |
| Mã nguồn bắt đầu | `BR/RoboconminiPC/` và `BR/Robocon/` | `TR/` |

## 🛠️ Bắt đầu phát triển

1. Clone repository và chọn nền tảng cần làm việc.
2. Đọc README và tài liệu trong thư mục thành phần trước khi thay đổi giao thức hoặc pin.
3. Với **BR**, build workspace ROS 2 từ `BR/RoboconminiPC/ros2_ws` theo distro có trên máy; mở project STM32 từ `BR/Robocon/` bằng STM32CubeIDE.
4. Với **TR**, nạp sketch tương ứng trong Arduino IDE và cấu hình Wi‑Fi riêng trước khi chạy bộ điều khiển Mini PC.
5. Thử với robot được kê an toàn, nguồn động cơ/khí nén có thể ngắt nhanh và người vận hành đứng ngoài vùng chuyển động.

Không commit mật khẩu Wi‑Fi, khóa truy cập, log có dữ liệu nhạy cảm hoặc cấu hình máy cá nhân. Các thông số phần cứng cần đo và hiệu chỉnh phải được xác nhận trên robot trước khi dùng trong trận.

## 📚 Tài liệu nhanh

- [Giao thức Mini PC ↔ STM32 và sơ đồ lệnh](BR/Robocon/MINIPC_PROTOCOL.md)
- [Tài liệu kiến trúc BR](BR/Robocon/Documentation/BR_ARCHITECTURE.md)
- [Bản đồ chân STM32](BR/Robocon/Documentation/STM32_PIN_MAP_105.md)
- [Workspace ROS 2 BR](BR/RoboconminiPC/ros2_ws/README.md)
- [Firmware Arduino Mega TR](TR/Arduinomega2560/Arduinomega2560.ino)
- [Firmware cầu nối ESP32 TR](TR/ESP32/ESP32.ino)
- [Bộ điều khiển tay cầm TR](TR/Ubuntu26.04/ps2_wifi.py)

## 📍 Trạng thái dự án

Repository kết hợp mã nguồn BR và TR để tiện phát triển chung. Mức độ hoàn thiện và khả năng vận hành khác nhau giữa từng phân hệ; cấu hình trong mã không tự xác nhận phần cứng đã lắp đặt, hiệu chuẩn hoặc nghiệm thu. Xem trạng thái từng gói và điều kiện commissioning trong tài liệu tương ứng trước khi bật chuyển động, navigation hay van.

<div align="center">

### ROBOCON 2027
**Thiết kế · Tích hợp · Hiệu chỉnh · Chinh phục sân đấu**

</div>
