# BR Vision v3.1 – Nhận diện khối hộp đỏ, đo khoảng cách và vẽ khối hộp 3D (Astra Pro)

Tài liệu này hướng dẫn cài đặt, chạy, chỉnh cấu hình và xử lý lỗi cho chương trình nhận diện khối hộp đỏ bằng YOLO, đo **khoảng cách từ camera đến khối** bằng depth thật của Orbbec Astra Pro, và xuất tọa độ 3D (hệ robot) cho khâu điều hướng. Từ v3.0, thay vì khung chữ nhật dán nhãn, chương trình **vẽ hình hộp 3D (12 cạnh) bám theo khối và xác định hướng xoay của khối** (mục 6.3).

---

## 0. Tóm tắt nhanh (cho người chạy lần đầu)

1. Giải nén `br_vision.zip` vào một thư mục **đường dẫn ngắn, không dấu, không khoảng trắng**, ví dụ `C:\br_vision`.
2. Mở cmd trong thư mục đó, chạy `pip install -r requirements.txt`.
3. Tải và **giải nén** Orbbec OpenNI SDK (mục 3.3). Cắm Astra Pro vào cổng **USB 3.0**.
4. Bấm đúp **`run_check.bat`**. Mọi dòng phải là `[OK]`; nếu có `[LOI]` thì làm theo dòng gợi ý bên dưới nó.
5. Bấm đúp **`run_astra.bat`** (nếu cần, sửa `set CAM=` trong file này cho đúng số camera màu). Bấm **ESC** để thoát.


> **Lưu ý quan trọng:** luôn chạy bằng `run_astra.bat`, hoặc `cd /d C:\br_vision` rồi mới gõ lệnh. Nếu cmd đang ở `C:\Users\<tên>` mà gõ `python run_demo.py ...`, máy sẽ chạy nhầm một bản `run_demo.py` cũ nằm ở đó và báo `unrecognized arguments: --astra`. Nên đổi tên hoặc xóa mọi bản `run_demo.py` cũ ở chỗ khác. Chạy đúng bản khi dòng đầu tiên in ra là `BR vision v3.1`.

---

## 1. Chương trình làm gì

Mỗi khung hình đi qua chuỗi xử lý:

1. **YOLO** (`best.pt`) tìm khối đỏ, trả về khung bao và độ tin cậy.
2. **Khoảng cách và vị trí 3D:** lấy trung vị các điểm bề mặt đỏ đã lọc nền (không tính được thì dùng vùng giữa khung; chỉ nhận 0,1 – 5 m), đổi pixel + depth sang tọa độ camera bằng intrinsics, rồi sang hệ robot bằng vị trí lắp camera (`mount`).
3. **Tư thế 3D của khối (hướng + tâm):** lấy các điểm bề mặt khối (pixel màu đỏ trong khung có depth), đổi sang hệ robot, chiếu xuống mặt phẳng nằm ngang rồi khớp hình chữ nhật để ra góc `yaw`; tâm khối suy ra từ phần nhìn thấy cộng phần khuất (dựa vào kích thước thật `block_size_m`). Cần depth.
4. **Bộ lọc theo thời gian:** bám theo từng khối, làm mượt bằng EMA (góc `yaw` được lọc theo vòng tròn chu kỳ 90°, không bị nhảy ở ±45°), và chỉ đánh dấu **LOCK** sau 5 khung liên tiếp (mất dấu thì đếm lại). Mất depth tối đa `hold_frames` khung thì giữ giá trị cũ (`held`).
5. **Vẽ khối hộp 3D** từ `yaw`, tâm và kích thước, chiếu lại lên ảnh màu.
   Không có depth thì không tính được tư thế 3D: chương trình vẽ khung chữ nhật, không có `yaw`.

**Hệ tọa độ**

| Hệ | x | y | z |
|---|---|---|---|
| Camera (OpenCV) | sang phải | xuống dưới | ra phía trước |
| Robot | ra phía trước | sang trái | lên trên |

Với `mount` mặc định (toàn số 0), hệ robot trùng hướng với hệ camera: `x` robot = khoảng cách theo trục nhìn của camera.

**`dist` và `x`** khác nhau: `dist` là khoảng cách **thẳng** từ camera đến bề mặt khối nhìn thấy, `x` robot là thành phần **dọc theo hướng nhìn**. Khối lệch sang bên thì `dist` lớn hơn `x` một chút.

---

## 2. Yêu cầu

| Hạng mục | Yêu cầu |
|---|---|
| Hệ điều hành | Windows 10/11 |
| Python | 3.10 – 3.12, **bản 64-bit** |
| Camera | Orbbec Astra Pro, cắm cổng **USB 3.0** (cổng xanh), cáp tốt |
| Phần mềm | Orbbec OpenNI SDK (bản Windows, `Win64-Release`) |
| GPU | Không bắt buộc. Có GPU NVIDIA thì tự dùng, FPS cao hơn nhiều |

---

## 3. Cài đặt lần đầu

### 3.1. Đặt thư mục chương trình
Giải nén zip ra, ví dụ `C:\br_vision`. Tránh đặt trong OneDrive, "Tài liệu", hoặc thư mục có dấu tiếng Việt và khoảng trắng, vì thư viện native đôi khi không nạp được DLL từ đường dẫn như vậy.

### 3.2. Cài thư viện Python
Mở cmd trong thư mục chương trình (vào thư mục, bấm vào thanh địa chỉ, gõ `cmd`, Enter):
```
pip install -r requirements.txt
```
Lệnh này cài `ultralytics` (kèm `torch` bản CPU), `opencv-python`, `numpy`, `pyyaml`, `openni`.

Máy có GPU NVIDIA muốn chạy nhanh: cài `torch` bản CUDA theo hướng dẫn trên pytorch.org, chương trình tự nhận GPU (`device: auto`).

> `pip install openni` chỉ cài **thư viện Python**, không có driver cho camera. Driver ở bước 3.3.

### 3.3. Cài driver Orbbec OpenNI (để lấy depth)
1. Tải **Orbbec OpenNI SDK** bản Windows (tên dạng `Orbbec_OpenNI_v2.3.0.86-beta6_windows_release`) từ trang Orbbec (orbbec3d.com, mục SDK).
2. **Giải nén ra ổ đĩa.** Không chạy thẳng trong file zip (trong Explorer, nếu thanh công cụ có nút *Extract all* nghĩa là bạn đang xem bên trong zip). Bên trong còn **một file zip nữa** (`OpenNI_2.3.0.86_...`), giải nén tiếp.
3. Vào thư mục `...\Win64-Release\tools\NiViewer\`. Thư mục này có `OpenNI2.dll` và thư mục con `OpenNI2` (chứa `Drivers`).
4. Cắm Astra Pro, mở `NiViewer.exe`. Thấy cửa sổ hai nửa (ảnh depth vàng/đen bên trái, ảnh hồng ngoại có chấm laser bên phải) là driver ổn. **Đóng NiViewer** trước khi chạy chương trình.

> **Chọn bản Win64.** Trong gói SDK có cả `Win32-Release`, `arm`, `linux`. Python 64-bit chỉ nạp được DLL 64-bit; chương trình tự bỏ qua các bản không phù hợp khi tự tìm.

### 3.4. Chương trình tìm thư mục OpenNI2 như thế nào
Thứ tự ưu tiên:
1. Tham số dòng lệnh `--openni-path "..."`
2. `openni_path:` trong `config.yaml`
3. Biến môi trường `OPENNI2_REDIST`
4. **Tự tìm** (tối đa ~25 giây) trong: thư mục chương trình, `C:\OpenNI`, `C:\Program Files\OpenNI2`, Downloads, Desktop, Documents, rồi thư mục người dùng. Ưu tiên thư mục `Win64-Release\tools\NiViewer`.

Thư mục hợp lệ phải chứa **cả** `OpenNI2.dll` **và** thư mục con `OpenNI2\Drivers`. Nếu tự tìm không ra, xem mục 7.2 để lấy đường dẫn bằng tay, rồi ghi vào `config.yaml`:
```yaml
openni_path: "C:\\OpenNI\\...\\Win64-Release\\tools\\NiViewer"   # dùng \\ trong yaml
```

---

## 4. Kiểm tra môi trường (nên làm trước khi chạy)

Bấm đúp **`run_check.bat`** (hoặc `python check_setup.py`). Chương trình kiểm tra:

| Mục | Nội dung |
|---|---|
| 1 | Python có 64-bit, đúng phiên bản |
| 2 | Các thư viện đã cài, có GPU CUDA hay không |
| 3 | Có đủ `run_demo.py`, `block_detector.py`, `config.yaml`, `best.pt`; in phiên bản chương trình |
| 4 | Tự tìm thư mục OpenNI2 |
| 5 | Mở thử thiết bị depth (cần cắm Astra Pro, đóng NiViewer) |
| 6 | Thử mở camera số 0 – 5 và **chụp mỗi camera một ảnh** vào thư mục `check_cameras\` |

Mục 6 giúp tìm số `--source` đúng: mở các ảnh `cam_0.jpg`, `cam_1.jpg`, ... ảnh nào là góc nhìn của Astra Pro (ảnh màu thường) thì dùng số đó. Mỗi dòng `[LOI]` đều kèm gợi ý cách sửa.

---

## 5. Chạy chương trình

### 5.1. Chế độ chính: Astra Pro có depth
Cắm Astra Pro, đóng NiViewer, rồi:
```
python run_demo.py --astra --source 2
```
hoặc bấm đúp **`run_astra.bat`** (số camera đặt ở dòng `set CAM=2`).

- `--source` là số thứ tự **camera màu** của Astra Pro (0, 1 hoặc 2, tùy máy). Nếu hiện ảnh webcam laptop, đổi số khác.
- Dòng đầu tiên in ra phải là `BR vision v3.1`. Nếu không thấy, bạn đang chạy file cũ (xem 7.1).
- Đặt khối đỏ cách camera **khoảng 0,6 – 2 m**, vào trong khung hình, nhìn ngang.
- Phím **ESC** để thoát.

Nếu tự tìm OpenNI không ra, chỉ đường dẫn bằng tay:
```
python run_demo.py --astra --source 2 --openni-path "C:\...\Win64-Release\tools\NiViewer"
```

### 5.2. Không có Astra Pro (webcam thường, ảnh, video)
```
python run_demo.py --source 0            # webcam, chỉ nhận diện (xem 9)
python run_demo.py --source test.jpg     # chạy trên một ảnh
python run_demo.py --source video.mp4    # chạy trên video
```
Cách này **không có depth**, nên không hiện khoảng cách thật. Muốn ước lượng khoảng cách thì dùng mục 9.

### 5.3. Tham số dòng lệnh

| Tham số | Ý nghĩa |
|---|---|
| `--astra` | Astra Pro: ảnh màu (UVC) + depth (OpenNI2) |
| `--source N` | Số camera, hoặc đường dẫn ảnh/video |
| `--openni-path "..."` | Thư mục OpenNI2 (mặc định tự tìm) |
| `--width / --height` | Độ phân giải ảnh màu (mặc định 640x480). `--astra` bắt buộc tỉ lệ 4:3 |
| `--config file.yaml` | Dùng file cấu hình khác |
| `--udp IP:PORT` | Gửi JSON mỗi khung qua UDP |
| `--no-show` | Không hiện cửa sổ (nhanh hơn) |
| `--show-align` | Xem độ khớp depth–màu |
| `--print-hz N` | Số lần in JSON mỗi giây (0 = tắt) |
| `--realsense` | Dùng Intel RealSense thay cho Astra |
| `-h` | Xem danh sách tham số |

---

## 6. Đọc kết quả

### 6.1. Trên màn hình
| Dòng | Ý nghĩa |
|---|---|
| `#3 earth_red 0.91 LOCK` | ID theo dõi, lớp, độ tin cậy. **LOCK** = đã bám ổn định (hình hộp xanh lá; chưa lock là màu cam) |
| Hình hộp 3D | Khối hộp 12 cạnh bám theo khối thật (xem 6.3) |
| `yaw +12.5deg` | **Hướng xoay của khối** quanh trục thẳng đứng so với trục x robot, trong khoảng -45° đến +45° (xem 6.3). Có thêm `(giu)` nghĩa là đang giữ giá trị của khung trước |
| `dist 1.02 m` | **Khoảng cách thẳng từ camera đến khối** (depth thật). Có dấu `~` là chỉ ước lượng theo kích thước khung |
| `x1.01 y-0.08 z0.05 m` | Tọa độ hệ robot (x trước, y trái, z lên) |
| `NN.N FPS` | Tốc độ xử lý hiện tại |

### 6.2. JSON cho khâu điều hướng
Mỗi khung gửi một gói qua UDP (`--udp 127.0.0.1:5005`), **kể cả khi không thấy khối**:
```json
{"t": 1796093918.1, "seq": 120, "status": "ok", "target": {...}, "blocks": [{...}]}
```
- `target`: khối đã LOCK được ưu tiên (đo bằng depth trước, rồi gần nhất), hoặc `null`.
- `status`: `"stopped"` khi chương trình dừng. Phía robot vẫn **phải tự dừng nếu quá 0,5 s không nhận được gói** (chương trình có thể bị tắt đột ngột).
- Mỗi khối: `id, cls, conf, dist_m, xyz_robot, yaw_deg, center_robot, size_m, pose_src, dist_source, dist_held`.
- `pose_src`: `"depth"` (đo ở khung này), `"held"` (giữ từ khung trước), `"none"` (`yaw_deg`, `center_robot`, `size_m` là `null`).
- Điều hướng đến khối nên dùng `center_robot`; `xyz_robot` là điểm trên bề mặt. Cả hai chỉ đúng khi đã khai báo `mount`.

Terminal chỉ in `target`, tối đa 5 lần/giây (`--print-hz`).

### 6.3. Hình hộp 3D và hướng của khối

Khối hộp không phải lúc nào cũng nằm thẳng mặt với camera, nên khung chữ nhật dán nhãn không cho biết khối đang xoay thế nào. Từ v3.0 chương trình vẽ **hình hộp 12 cạnh** bám theo khối:

| Thành phần | Ý nghĩa |
|---|---|
| Cạnh đậm | Cạnh nhìn thấy từ camera (cạnh trên dày hơn) |
| Cạnh mờ | Cạnh bị che khuất (mặt sau của khối) |
| Mặt được tô màu | Mặt của khối quay về phía camera nhiều nhất |
| Mũi tên vàng | Hướng pháp tuyến của mặt đó (mặt khối đang "nhìn" về đâu) |
| `yaw` | Góc xoay của các cạnh khối so với trục x của robot |

**Cách hiểu `yaw`:**
- `yaw = 0°`: một mặt khối vuông góc với hướng nhìn (trục x) của robot, khối "thẳng mặt".
- `yaw = ±45°`: khối xoay chéo, camera nhìn thấy một cạnh (góc nhọn) hướng về phía trước.
- Khối hộp giống nhau sau mỗi 90° nên chỉ xác định được `yaw` trong khoảng [-45°, +45°); không phân biệt được mặt này với mặt kia.
- Dương là ngược chiều kim đồng hồ khi nhìn từ trên xuống (trục y robot hướng sang trái).

**Điều kiện và thiết lập:**
1. Cần **depth** (`--astra`). Không có depth thì không tính được tư thế 3D, chương trình vẽ khung chữ nhật như cũ.
2. **Đo kích thước khối bằng thước** rồi ghi vào `block_size_m: [rộng, sâu, cao]` trong `config.yaml` (mét). Kích thước sai thì hình hộp bị lệch và vị trí tâm bị sai.
3. Chạy với `--source` đúng và khối trong khoảng 0,6 – 2 m, nằm trên mặt phẳng nằm ngang (sàn, bàn).
4. Camera lắp nghiêng so với mặt đất thì khai báo góc nghiêng trong `mount.pitch` (độ), nếu không hình hộp sẽ bị nghiêng theo.

**Kiểm tra hình hộp có đúng không:** xoay khối khoảng 0°, 20°, 45° so với hướng camera, quan sát:
- Hình hộp trùng với khối thật, `yaw` thay đổi theo góc xoay.
- Chạy thêm `--show-align` để xem depth chồng lên ảnh màu. Hình hộp lệch sang **ngang** so với khối thật: chỉnh `depth_shift_px: [dx, dy]` (bù lệch giữa ảnh màu và depth của Astra Pro, thử `dx` từ -40 đến 40, mỗi lần vài chục pixel).
- Hình hộp lệch **lên xuống** hoặc nghiêng: kiểm tra `mount.pitch`, và `intrinsics` đúng độ phân giải đang chạy.
- Hình hộp **cao hoặc thấp** hơn khối: sửa chiều cao trong `block_size_m`.

> Phần ước lượng tư thế đã được kiểm tra trên cảnh giả lập (khối xoay 0° – 45°, có nhiễu depth): sai số `yaw` dưới 1°, sai số tâm khoảng 1 cm. Với Astra Pro thật, sai số sẽ lớn hơn (nhiễu depth, màu và depth lệch nhau), nên cần chạy kiểm tra như trên.

---

## 7. Xử lý lỗi (các lỗi đã gặp thực tế)

Cách chắc chắn nhất để chẩn đoán: chạy `run_check.bat`.

### 7.1. Lỗi chạy nhầm file cũ / sai thư mục
| Thông báo | Nguyên nhân và cách xử lý |
|---|---|
| `error: unrecognized arguments: --astra --openni-path ...` | Đang chạy `run_demo.py` **bản cũ** (thường là một bản nằm ở `C:\Users\<tên>` vì cmd mở ở đó). Vào đúng thư mục chương trình: `cd /d C:\br_vision`, rồi `python run_demo.py -h`: phải thấy `--astra` và `BR vision v3.1`. Nên đổi tên hoặc xóa bản cũ ở chỗ khác |
| `The system cannot find the path specified.` khi gõ `cd` | Sai cú pháp. Sang ổ khác phải có `/d`: `cd /d D:\br_vision`. Cách chắc chắn: vào thư mục trong Explorer, gõ `cmd` vào thanh địa chỉ, Enter |
| `ValueError: invalid literal for int() with base 10: '`'` | Gõ nhầm ký tự lạ (dấu backtick) vào `--source`. `--source` chỉ nhận số hoặc đường dẫn |
| Dán nguyên `...` trong đường dẫn | Dấu `...` trong hướng dẫn là chỗ viết tắt, phải thay bằng đường dẫn thật |

### 7.2. Lỗi OpenNI / driver
| Thông báo | Cách xử lý |
|---|---|
| `OpenNI2 could not be loaded: ...: Directory does not exist` | Đường dẫn bạn gõ không tồn tại (sai một tầng thư mục hoặc sai tên). Bỏ `--openni-path` để tự tìm, hoặc lấy đường dẫn thật như bên dưới |
| `Found no files matching '...\OpenNI2\Drivers\*.dll'` | Thư mục trỏ tới **thiếu thư mục con `OpenNI2\Drivers`** đi kèm `OpenNI2.dll` (ví dụ bạn chép riêng `OpenNI2.dll` ra thư mục khác). Dùng thư mục `NiViewer` nguyên bản trong SDK |
| `Duong dan OpenNI2 khong dung` | Như trên; thư mục phải tồn tại, chứa `OpenNI2.dll` và `OpenNI2\Drivers` |
| `Khong tu tim thay OpenNI2` | Chưa giải nén SDK, hoặc để ở chỗ chương trình không quét. Giải nén SDK vào `C:\OpenNI`, hoặc chỉ đường dẫn bằng `--openni-path` / `config.yaml` |
| Lỗi nạp DLL, `not a valid Win32 application` | Dùng nhầm DLL bản `Win32` với Python 64-bit. Dùng thư mục `Win64-Release` |
| Thư mục nằm trong file zip | Chưa giải nén. Giải nén ra ổ đĩa trước |
| `Device.open_any` lỗi, không tìm thấy thiết bị | Chưa cắm Astra Pro, hoặc cắm nhầm cổng USB 2.0, hoặc NiViewer đang mở. Cắm lại vào USB 3.0, đóng NiViewer, kiểm tra Device Manager không có dấu chấm than vàng |

**Lấy đường dẫn OpenNI bằng tay** (khi tự tìm không ra):
```
dir %USERPROFILE%\Drivers /s /b /ad
```
Lệnh liệt kê mọi thư mục `Drivers` dưới thư mục người dùng. Chọn dòng có `Win64-Release\tools\NiViewer\OpenNI2\Drivers`, **bỏ phần `\OpenNI2\Drivers` ở cuối**, phần còn lại là đường dẫn cần dùng.

### 7.3. Lỗi camera màu
| Hiện tượng | Cách xử lý |
|---|---|
| `Khong mo duoc camera so N` | Thử `--source` khác (0 / 1 / 2). Đóng app đang dùng camera (Zoom, Camera của Windows) |
| Ra ảnh webcam laptop thay vì Astra | Đổi `--source`. Dùng `run_check.bat` để xem ảnh của từng số |
| `CANH BAO: yeu cau 1280x720 - khac voi luc hieu chuan` | Camera không hỗ trợ độ phân giải yêu cầu. Kiểm tra lại `--source` |
| Không đọc được ảnh màu | Camera đang bị chương trình khác giữ, hoặc cáp lỏng |

### 7.4. Lỗi kết quả
| Hiện tượng | Cách xử lý |
|---|---|
| Không hiện `dist` | Khối chưa được nhận diện; hoặc quá gần (< 0,6 m) hay quá xa (> 5 m); hoặc vùng giữa khung không có depth (bề mặt bóng, ánh nắng mạnh) |
| `dist` nhảy hoặc lệch nhiều | Xem mục "Giới hạn" (11). Đặt khối ở giữa khung, trong 0,6 – 2 m, tránh ánh nắng trực tiếp |
| Không thấy hình hộp, chỉ có khung chữ nhật | Chưa chạy với `--astra`, hoặc khối quá xa/gần, hoặc ít pixel đỏ có depth. Thử đưa khối vào 0,6 – 2 m, giữa khung hình, ánh sáng tốt |
| Hình hộp bị lệch/nghiêng so với khối thật | Xem mục 6.3 (kiểm tra `block_size_m`, `depth_shift_px`, `mount.pitch`) |
| Hình hộp nhảy giữa các hướng khi khối xoay gần 45° | Bình thường: ở ±45° hai cách hiểu hướng giống nhau (đối xứng 90°). `yaw` đã được lọc để không nhảy giá trị, nhưng mặt tô màu/mũi tên có thể đổi sang mặt khác |
| Khung YOLO bắt nhầm vật khác | Tăng `conf` trong `config.yaml` (ví dụ 0.5) |
| `FutureWarning: torch.load ...` | Cảnh báo của torch, đã được tắt, không ảnh hưởng |
| `ModuleNotFoundError` | Chưa cài thư viện: `pip install -r requirements.txt` |

---

## 8. Cấu hình (`config.yaml`)

| Mục | Ý nghĩa và gợi ý |
|---|---|
| `weights` | File trọng số YOLO (`best.pt`), tính từ thư mục chứa config |
| `imgsz` | Kích thước ảnh đưa vào YOLO. mặc định `416`; `320` nhanh hơn, `640` nhận vật xa tốt hơn |
| `conf` | Ngưỡng tin cậy (0.4). Tăng để bớt nhận nhầm, giảm để bớt bỏ sót |
| `device` | `auto` (GPU nếu có), hoặc `cpu`, hoặc `0` |
| `half` | FP16, chỉ có tác dụng khi chạy GPU |
| `max_det` | Số khối tối đa mỗi khung |
| `roi` | `[x, y, w, h]` chỉ cho YOLO xem vùng này. Ít pixel hơn nên nhanh hơn. Ví dụ `[200, 100, 880, 520]` |
| `openni_path` | Thư mục OpenNI2, `null` = tự tìm |
| `intrinsics` | `fx, fy, cx, cy` của **ảnh màu** theo độ phân giải đang chạy |
| `mount` | Vị trí (m) và góc (độ) lắp camera trên robot, hệ robot x trước, y trái, z lên |
| `draw_cube` | `true`: vẽ hình hộp 3D khi có depth; `false`: luôn vẽ khung chữ nhật |
| `block_size_m` | `[rộng, sâu, cao]` của khối thật (m). **Đo bằng thước.** Khối vuông thì ghi 3 số bằng nhau cho nền |
| `red_hsv` | Ngưỡng chọn pixel đỏ để lấy điểm bề mặt (`sat_min`, `val_min`). Khối nhạt màu hoặc thiếu sáng thì giảm `sat_min` |
| `depth_shift_px` | `[dx, dy]` bù lệch giữa ảnh màu và depth (pixel), mặc định `[0, 0]` |
| `tracker` | `lock_frames` (số khung liên tiếp để LOCK), `hold_frames`, `jump_m`, `max_miss`, `gate_px`, `alpha` (EMA: cao = nhanh nhưng nhiễu) |
| `size_distance` | Ước lượng khoảng cách khi không có depth (mục 9) |

**Intrinsics:** ghi kèm `width`, `height` lúc đo. Cùng tỉ lệ khung hình thì tự đổi; khác tỉ lệ thì chỉ là ước lượng (có cảnh báo). Giá trị mặc định (640x480) là **ước lượng**, nên hiệu chuẩn bằng bàn cờ.

### Tăng FPS / giảm lag
Hiện tượng "hình trễ so với thực tế" đã được xử lý: camera được đọc ở luồng riêng và luôn lấy khung mới nhất. Nếu FPS vẫn thấp (thường do YOLO chạy CPU):

1. Kiểm tra GPU: `python -c "import torch; print(torch.cuda.is_available())"`. Nếu `True`, chương trình tự dùng GPU.
2. Giảm `imgsz` xuống 320 (thử trước ở khoảng cách xa nhất cần dùng). Chạy `--no-show` trên robot.
3. Đặt `roi` thu hẹp vùng quét.
4. Giữ độ phân giải 640x480.
5. CPU Intel: `yolo export model=best.pt format=openvino imgsz=416` (đúng `imgsz` trong config), rồi đổi `weights:` thành `best_openvino_model`.
6. Đóng các chương trình nặng đang chạy (trình duyệt nhiều tab, NiViewer...).

---

## 9. Kiểm tra độ chính xác khoảng cách

1. Đặt khối ở **0,5 / 1,0 / 1,5 m**, đo bằng thước từ mặt camera đến **mặt trước** khối.
2. So với `dist` trên màn hình (chờ khung có chữ LOCK).
3. Lệch vài cm là bình thường: khoảng cách lấy theo trung vị các điểm **bề mặt** nhìn thấy, nên có thể hơi khác khoảng cách đến mặt trước.
4. Lệch nhiều hoặc nhảy số: xem mục 11.

**Khi không có depth** (webcam thường): ước lượng theo kích thước khung, công thức `Z = f × H_thật / h_pixel`.
```
python calibrate_distance.py --camera 1 --distance 1.0 --real-height 0.35 --width 640 --height 480
```
- Đặt khối đỏ cách camera đúng `D` m, nhìn ngang, nằm trọn trong khung hình. Bấm SPACE lấy mẫu, Q để tính.
- Chép 3 dòng in ra vào `config.yaml` (bỏ dấu `#` ở mục `size_distance`). Nên làm ở 2 – 3 khoảng cách để kiểm tra độ ổn định.
- Chạy lại: `python run_demo.py --source 1`. Khoảng cách hiện kèm dấu `~`.
- `--real-height` là chiều cao **thật** của khối, đo bằng thước.

---

## 10. Cấu trúc thư mục

| File | Chức năng |
|---|---|
| `run_demo.py` | Chương trình chính (đọc camera, hiển thị, in JSON) |
| `block_detector.py` | YOLO + khoảng cách + 3D + bộ theo dõi + vẽ khối hộp |
| `cuboid.py` | Ước lượng hướng/tâm khối từ depth, tính và chiếu hình hộp 3D |
| `config.yaml` | Toàn bộ cấu hình |
| `best.pt` | Trọng số YOLO đã train |
| `check_setup.py`, `run_check.bat` | Kiểm tra môi trường, tìm số camera |
| `run_astra.bat` | Bấm đúp để chạy với Astra Pro |
| `calibrate_distance.py` | Hiệu chuẩn khoảng cách khi không có depth |
| `auto_label.py` | Tự gán nhãn dataset theo màu (khi train lại) |
| `requirements.txt` | Danh sách thư viện |

---

## 11. Giới hạn đã biết

- **Ghép màu với depth.** Chương trình bật D2C nếu driver hỗ trợ, nhưng trên Astra Pro vẫn có thể lệch; kiểm tra bằng `--show-align`. Khối nhỏ, ở xa hoặc gần mép khung dễ lấy nhầm depth của nền. Đặt khối gần giữa khung và trong 0,6 – 2 m.
- **Vùng đo:** depth chỉ nhận 0,1 – 5 m; Astra Pro thường không có depth khi gần hơn khoảng 0,6 m.
- **Bề mặt bóng, đen hoặc ánh nắng mạnh** làm depth bị lỗ hoặc nhiễu.
- **Hướng khối (`yaw`)** chỉ xác định quanh trục thẳng đứng, trong [-45°, +45°) (khối đối xứng 90°). Giả định khối đặt trên mặt phẳng nằm ngang, không nghiêng/lật. Khối chồng lên nhau hoặc hai khối đỏ sát nhau có thể bị gộp thành một.
- **Tư thế 3D phụ thuộc kích thước khối khai báo** (`block_size_m`) và độ chính xác depth. Vật khác màu đỏ nằm trong khung YOLO có thể làm nhiễu.
- **Intrinsics** mặc định là ước lượng.
- Mỗi lần chỉ nên có **một chương trình dùng camera** (đóng NiViewer, `check_setup.py`, Zoom... khi chạy `run_demo.py`).

---

## 12. Lịch sử thay đổi

**v3.1**
- Không còn kéo méo depth (mặc định 640x480, tỉ lệ 4:3), bật D2C nếu được; intrinsics tự đổi theo độ phân giải.
- Bỏ yaw 2D; chỉ lọc yaw từ depth, mất depth thì giữ vài khung.
- Khoảng cách lấy từ điểm bề mặt đã lọc, có áp dụng `depth_shift_px`.
- Tracker ghép cặp gần nhất, LOCK cần khung liên tiếp.
- Phát hiện mất tín hiệu camera; khớp yaw nhanh hơn; thêm `--udp`, `--no-show`, `--show-align`, `--print-hz`.

**v3.0**
- Vẽ **hình hộp 3D** (12 cạnh, mặt trước tô màu, mũi tên hướng) thay cho khung chữ nhật dán nhãn; xác định hướng xoay `yaw` và tâm khối từ depth (module mới `cuboid.py`).
- Bộ lọc `yaw` theo vòng tròn chu kỳ 90° (không nhảy ở ±45°).
- JSON thêm `center_robot`, `size_m`, `pose_src`; `config.yaml` thêm `draw_cube`, `block_size_m`, `red_hsv`, `depth_shift_px`.
- Không có depth: quay về khung chữ nhật như cũ.

**v2.1**
- Tự tìm OpenNI2 ưu tiên bản Win64, bỏ qua Win32/ARM/Linux, giới hạn thời gian tìm 25 giây.
- Thêm `check_setup.py` / `run_check.bat` (kiểm tra môi trường, chụp thử các camera).
- In phiên bản khi chạy; thông báo lỗi OpenNI rõ ràng hơn.

**v2**
- Thêm chế độ `--astra` (màu UVC + depth OpenNI2), hiển thị `dist` và `dist_m` trong JSON.
- Đọc camera ở luồng riêng (hết trễ hình), `imgsz` mặc định 320, tự dùng GPU, khởi động YOLO trước (warm-up).
- Đường dẫn `best.pt` và `config.yaml` tính từ thư mục chương trình, chạy được từ thư mục khác.

## 10. Huấn luyện detector BR đủ ba lớp

Checkpoint hiện tại `best.pt` chỉ có `earth_red`. Vision ROS yêu cầu thêm `sky_blue` và `mustika`, vì vậy cần bộ dữ liệu đã gán nhãn thủ công/đã rà soát trước khi chạy. Bộ gán nhãn theo màu trong `auto_label.py` không tạo nhãn `mustika` và không thay thế việc kiểm duyệt nhãn.

Chuẩn bị `data.yaml` YOLO với `names: [earth_red, sky_blue, mustika]`, `train` và `val`; mỗi split phải có ảnh cùng file nhãn YOLO tương ứng, và từng lớp phải xuất hiện ở cả hai split. Sau đó chạy từ thư mục `br_vision`:

```bash
python3 train_detector.py --data /duong/dan/data.yaml --init best.pt --output weights/br_multiclass_best.pt --epochs 100 --imgsz 640
```

Công cụ dừng trước khi train nếu thiếu lớp, ảnh, nhãn, hoặc bbox YOLO sai định dạng. Nó kiểm tra tên lớp trong checkpoint mới và không ghi đè `best.pt` hay file `--output` đã tồn tại. Khi checkpoint đa lớp được xác nhận, mới đổi `weights:` trong `config.yaml` sang `weights/br_multiclass_best.pt`.

Kiểm tra validator mà không cần GPU hoặc ảnh thật:

```bash
python3 -m unittest -v test_train_detector.py
```

