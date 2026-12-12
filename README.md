<div align="center">

# 🤖 ROBOCON 2027 · TR
### Hệ thống điều khiển xe Mecanum và ba cơ cấu gắp khí nén

**Mini PC + tay điều khiển → ESP32 Wi‑Fi → Arduino Mega 2560 → động cơ & van điện từ**

![Platform](https://img.shields.io/badge/Platform-Robocon%202027-1266F1?style=for-the-badge)
![Controller](https://img.shields.io/badge/Controller-Arduino%20Mega%202560-00979D?style=for-the-badge&logo=arduino&logoColor=white)
![Wireless](https://img.shields.io/badge/Link-ESP32%20Wi--Fi-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![Status](https://img.shields.io/badge/Status-Đang%20phát%20triển-orange?style=for-the-badge)

*Điều khiển rõ ràng. Phản hồi nhanh. Cơ cấu khí nén có liên động và watchdog.*

</div>

---

## ✨ Tổng quan

TR là bộ điều khiển robot sử dụng **4 bánh Mecanum**, **4 driver IBT‑2**, encoder hồi tiếp tốc độ, tay điều khiển tương thích PS2 qua Mini PC, và **3 xy lanh** điều khiển bằng **3 van 5/2 hai cuộn**. Mini PC gửi lệnh không dây đến ESP32; ESP32 chuyển gói lệnh qua UART cho Mega để xử lý chuyển động và cơ cấu gắp.

```mermaid
flowchart LR
    P[🎮 Tay điều khiển USB] -->|pygame · 50 Hz| M[💻 Mini PC Ubuntu]
    M -->|Wi‑Fi UDP · port 5000| E[📡 ESP32 Access Point]
    E -->|UART2 · 115200| A[🧠 Arduino Mega 2560]
    A -->|PWM + encoder| D[⚙️ 4 × IBT‑2 · 4 bánh Mecanum]
    A -->|D30–D35| V[🫧 3 van 5/2 hai cuộn]
    V --> C[🦾 3 xy lanh gắp]
```

## 🧭 Cấu trúc repository

```text
TR/
├── Arduinomega2560/
│   └── Arduinomega2560.ino    # Mecanum, PID encoder, UART, watchdog, 3 van
├── ESP32/
│   ├── ESP32.ino              # Wi‑Fi AP, kiểm tra UDP, chuyển tiếp UART
│   ├── wifi_secrets.example.h # Mẫu cấu hình Wi‑Fi
│   └── .gitignore             # Không đưa mật khẩu thật lên Git
└── Ubuntu26.04/
    └── ps2_wifi.py            # Đọc tay cầm và phát lệnh UDP
```

## 🕹️ Điều khiển chuyển động

Bộ điều khiển đọc bốn trục analog thành các giá trị **0–255**, với **128 là vị trí giữa**. Mega dùng LX, LY và RX để tính lệnh Mecanum, chuẩn hóa tốc độ bánh và điều chỉnh tốc độ bằng PID dựa trên encoder. RY được truyền trong gói dữ liệu để giữ nguyên giao thức tay cầm.

| Kênh | Vai trò trong firmware |
|---|---|
| LX | Di chuyển ngang |
| LY | Tiến / lùi |
| RX | Xoay trái / phải |
| RY | Được truyền và hiển thị chẩn đoán; chưa tham gia công thức Mecanum |

### Chân driver và encoder Mega 2560

| Bánh | RPWM | LPWM | RE | LE | Encoder A/B |
|---|---:|---:|---:|---:|---|
| M1 · trước phải | 5 | 6 | 22 | 23 | A2 / 38 |
| M2 · trước trái | 7 | 8 | 24 | 25 | A3 / 39 |
| M3 · sau trái | 9 | 10 | 26 | 27 | A20 / 40 |
| M4 · sau phải | 11 | 12 | 28 | 29 | A21 / 41 |

## 🦾 Ba xy lanh · ba van 5/2

Mỗi van dùng một cuộn cho chiều **A / gắp** và một cuộn cho chiều **B / nhả**. Một lần nhấn tạo cạnh nhấn và kích hoạt cuộn tương ứng trong một xung; giữ nút không lặp lệnh. Hai cuộn của cùng van không được bật đồng thời.

| Cơ cấu | Cuộn A · gắp | Nút / bitmask | Cuộn B · nhả | Nút / bitmask |
|---|---:|---:|---:|---:|
| Gắp trên | D30 | 1 | D31 | 2 |
| Gắp giữa | D32 | 8 | D33 | 16 |
| Gắp dưới | D34 | 64 | D35 | 128 |

Độ dài xung mặc định là **200 ms**, đặt tại `VALVE_PULSE_MS` trong sketch Mega. Hãy đối chiếu thông số cuộn van và hiệu chỉnh thời gian phù hợp với phần cứng thực tế trước khi vận hành.

## 📡 Giao thức điều khiển

Mini PC gửi UDP đến `192.168.1.100:5000` ở tốc độ 50 Hz. Một gói ASCII có dạng:

```text
LX,LY,RX,RY,BUTTONS\n
```

Ví dụ lệnh trung tâm, không nhấn nút:

```text
128,128,128,128,0
```

`BUTTONS` là bitmask 32 bit. ESP32 kiểm tra đúng 5 trường, giới hạn bốn trục trong 0–255 rồi chuyển tiếp qua UART2 ở 115200 baud theo UART1 của Mega.

### Đấu nối ESP32 ↔ Mega

| ESP32 | Arduino Mega 2560 |
|---|---|
| GPIO17 · UART2 TX | D19 · RX1 |
| GND | GND chung |

Firmware dùng AP `192.168.1.100/24`, UDP port `5000`. GPIO16 được khai báo RX nhưng không cần nối để điều khiển một chiều. Đảm bảo hai bo mạch có **GND chung** và mức điện áp UART tương thích.

## 🚀 Cài đặt

### 1. Nạp ESP32

1. Cài Arduino IDE và gói board ESP32 phù hợp.
2. Trong `TR/ESP32`, sao chép `wifi_secrets.example.h` thành `wifi_secrets.h`.
3. Đặt SSID và mật khẩu riêng trong file mới; file thật được `.gitignore` loại khỏi Git.
4. Mở `ESP32.ino`, chọn đúng board ESP32 và cổng nạp, rồi nạp firmware.

### 2. Nạp Arduino Mega

1. Mở `TR/Arduinomega2560/Arduinomega2560.ino`.
2. Chọn **Arduino Mega 2560** và nạp chương trình.
3. Nối GPIO17 ESP32 sang D19 Mega; nối GND chung.
4. Kiểm tra lại dây PWM, encoder, driver, van và nguồn theo sơ đồ chân ở trên.

### 3. Chạy bộ điều khiển trên Mini PC

Ubuntu 26.04 cần Python 3 và pygame:

```bash
python3 -m pip install pygame
python3 TR/Ubuntu26.04/ps2_wifi.py
```

Kết nối Mini PC vào Wi‑Fi đã cấu hình trong `wifi_secrets.h`, kết nối tay cầm rồi chạy chương trình. Nhấn `Ctrl+C` để dừng; chương trình gửi gói trung tâm nhiều lần khi thoát.

## 🛡️ An toàn và hiệu chỉnh

- Mega bắt đầu với tất cả đầu ra van ở mức LOW. Mất lệnh điều khiển quá **300 ms** sẽ dừng động cơ và ngắt mọi cuộn van.
- Sau watchdog, cần thả hết nút để tái kích hoạt nhận lệnh van; thao tác này tránh tự chạy cơ cấu khi tay cầm đang giữ nút.
- Chỉ thử van khi robot được kê an toàn, nguồn khí có thể ngắt nhanh và khu vực chuyển động đã thông thoáng.
- Kiểm tra đúng điện áp cuộn, driver công suất, diode/bảo vệ ngược áp, cầu chì và dòng nguồn. Không cấp cuộn van trực tiếp từ chân GPIO.
- Thời gian xung 200 ms là giá trị cấu hình ban đầu, cần xác nhận theo datasheet van và thử nghiệm thực tế.
- Mật khẩu trong file ví dụ chỉ là mẫu; thay bằng mật khẩu riêng trước khi vận hành.

## 📍 Trạng thái

Firmware và tài liệu đang được tổ chức cho hệ thống TR theo sơ đồ và ánh xạ nút mô tả ở đây. Repository chưa khẳng định đã biên dịch hoặc chạy thử trên phần cứng; cần kiểm tra đấu nối và chạy thử an toàn trước khi thi đấu.

<div align="center">

**ROBOCON 2027 · Điều khiển chính xác, phối hợp nhịp nhàng.**

</div>
