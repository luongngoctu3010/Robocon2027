# MG995 quét camera và tiếp cận Earth block

## Mục tiêu

Khi chạy chiến thuật, camera gắn MG995 quét trái/phải. Khi detector khóa ổn định nhãn `earth_red`, servo giữ nguyên góc lệnh, chương trình ghi góc đó, tính hướng block so với thân xe, rồi điều khiển xe tiếp cận và dừng khi depth đo còn 0,80 m.

## Phạm vi và ràng buộc

- Firmware và phần mềm Python được sửa đồng bộ; các module detector, Astra depth, điều khiển bánh và telemetry sẵn có được tái sử dụng.
- Gói chuyển động bánh trên UDP 5005 giữ nguyên định dạng và watchdog hiện tại.
- Thêm UDP 5006 riêng cho lệnh góc servo. Firmware áp dụng lệnh trong vòng lặp chính, không xử lý PWM trong callback mạng.
- MG995 không cung cấp phản hồi vị trí; góc được ghi lại là góc lệnh đã gửi. Cần kiểm tra chiều servo và vùng quét thực tế trên cơ cấu.
- PB15/TIM12_CH2 dùng PWM 50 Hz với bộ đếm 1 µs; vùng quét mặc định giới hạn 30°–150° để tránh ép cơ khí.
- Chạy tự động hoàn toàn khi khởi động chương trình; không yêu cầu SPACE. Khi chưa khóa `earth_red`, robot đứng yên và servo tiếp tục quét; khi khóa mục tiêu, xe tự tiếp cận.
- Q/ESC hoặc Ctrl+C dừng bánh và thoát; lỗi camera/depth hoặc dữ liệu quá cũ cũng phải gửi lệnh dừng bánh.
- Không triển khai gắp/thả block hoặc tránh vật cản trong thay đổi này.

## Các phương án

1. **UDP servo riêng ở cổng 5006 (được chọn):** tách lệnh servo khỏi gói bánh 5005, giảm nguy cơ làm hỏng giao thức đang chạy và cho phép triển khai theo từng phần.
2. **Gộp servo vào cổng 5005:** ít cổng hơn nhưng phải thay đổi định dạng điều khiển bánh ở cả máy tính và firmware, tăng rủi ro tương thích.

## Luồng chiến thuật

1. Khi khởi động, khởi tạo PWM MG995 ở vị trí giữa và bắt đầu quét theo nấc giữa giới hạn 30°–150°. Mỗi nấc chờ servo ổn định 150 ms rồi xử lý ít nhất 5 khung mới trước khi chuyển nấc, để bộ tracker có thể khóa mục tiêu. Bánh đứng yên trong lúc tìm mục tiêu.
2. Chạy detector trên các khung hình mới; chỉ chấp nhận detection có nhãn `earth_red` và trạng thái LOCK ổn định. Nếu chưa thấy, tiếp tục quét qua lại.
3. Khi khóa được mục tiêu, gửi góc dừng và giữ servo; ghi lại góc lệnh. Kết hợp góc pan tương đối với vị trí block trong ảnh để tính bearing trái/phải của robot.
4. Tự dùng depth và controller hiện tại để quay/tiến về mục tiêu, giảm tốc khi gần và dừng khi khoảng cách depth ≤ 0,80 m. Nếu depth mất hoặc ảnh/depth quá cũ, gửi lệnh dừng bánh.
5. Khi Ctrl+C, cửa sổ đóng, hoặc có lỗi, gửi lệnh dừng bánh; servo giữ góc cuối cùng. Không tự gắp/thả.

## Các điểm triển khai còn lại

- Chọn khung gói nhỏ, có header/range/checksum cho angle command trên UDP 5006; trả trạng thái qua UDP 5002. Python chỉ coi góc mới có hiệu lực sau khi nhận `SERVO_APPLIED:<angle>` khớp; thiếu xác nhận thì thử lại rồi dừng an toàn.
- Đồng bộ timer TIM12 về 1 MHz/chu kỳ 20 ms và khởi động PWM trên PB15.
- Tích hợp quét/khóa/bám mục tiêu trong `Robocon.py`, gọi lại camera, detector và depth APIs hiện có; không nhân bản detector.
- Giữ tốc độ tiếp cận thấp theo controller hiện có (25–45 mm/s) và hiệu chỉnh dấu góc bằng hằng số cấu hình chiến thuật.

## Kiểm chứng dự kiến

- Biên dịch firmware và kiểm tra gói servo không làm thay đổi giải mã chuyển động 5005.
- Kiểm tra Python import/syntax và chạy chế độ không phát lệnh bánh nếu luồng hiện có hỗ trợ.
- Trên robot, xác nhận PB15 phát PWM 50 Hz, servo quét đúng chiều/giới hạn; sau đó kiểm tra khởi động tự động, khóa `earth_red`, bearing trái/phải, dừng khi còn 80 cm và dừng an toàn khi mất depth hoặc nhấn Ctrl+C.
