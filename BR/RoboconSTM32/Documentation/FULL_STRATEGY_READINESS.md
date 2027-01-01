# Checklist nghiệm thu chạy full chiến thuật BR

Tài liệu này tổng hợp các kết quả cần đạt để MiniPC và STM32F767 chạy chiến thuật BR liên tục, không dừng vì thiếu cấu hình hoặc lỗi giao tiếp. Đây là tiêu chí nghiệm thu; không khẳng định robot hiện đã đạt các mục này. Bốn file ZIP mô hình Sky, Mustika, cầu thang và khu đặt block được loại khỏi phạm vi checklist theo yêu cầu.

## Trạng thái hiện tại

- `Robocon.py` đã có bộ điều phối full mission và bộ nạp/ghép nhiều model; ROS 2 Task Manager cung cấp FSM có điều kiện và `br_navigation` thực thi action Nav2. Đây là trạng thái phần mềm, chưa phải nghiệm thu phần cứng. Chạy `python3 Robocon.py --preflight-only` để xem blockers hiện thời.
- Waypoint map-frame chưa được đo và điền. Các cờ an toàn Nav2 còn tắt.
- ROS2 chưa có nguồn odometry bánh xe/IMU đã hiệu chuẩn và driver LiDAR đúng model được xác nhận.
- Hiệu chuẩn hình học RGB-D chưa xác nhận. Model hiện tại không đại diện cho toàn bộ các lớp của nhiệm vụ.
- Firmware STM32 có các module actuator/stepper/sensor, nhưng đầu ra khí nén vẫn bị khóa bằng `PNEUMATIC_IO_COMMISSIONED=0U`; hành vi thật chưa được xác nhận trên robot.
- STM32 đã có chu trình leo: nâng cả hai tới công tắc trên, tiến 60 mm/s trong 2 s, hạ trước tới công tắc dưới, đợi 2 s rồi hạ sau. Chu trình xuống tự động: HC-SR04 xác nhận >35 cm ba lần, nâng trước tới công tắc trên, tiến 60 mm/s trong 2 s, nâng sau tới công tắc trên, rồi đảo cả hai tới công tắc dưới. Tốc độ/quãng tiến theo thời gian cần hiệu chuẩn trên sân.
- Có thể build thành công không đồng nghĩa với việc cảm biến, mạng, motor hay cơ cấu đã chạy đúng ngoài thực tế.

## A. MiniPC và phần mềm chiến thuật

- [ ] `python3 Robocon.py --show-strategy` in đủ thứ tự nhiệm vụ đã thống nhất, không mở thiết bị và không gửi lệnh.
- [ ] Có bộ điều phối trạng thái trong `Robocon.py`: mỗi bước chỉ chuyển tiếp sau khi nhận đúng ACK, `ACT_DONE`, waypoint arrival hoặc xác nhận thị giác; timeout/fault phải dừng robot và báo rõ bước lỗi.
- [ ] Có xử lý khởi động, dừng khẩn cấp, mất mạng, tiến trình bị ngắt, khởi động lại giữa trận và lệnh STOP an toàn.
- [ ] Tích hợp detector cho các lớp Earth đỏ, Sky, Mustika, cầu thang và khu đặt block; mỗi lớp được xác nhận đúng tên lớp, độ tin cậy và vị trí 2D/3D hợp lệ. Việc đổi tên file model không thay metadata lớp.
- [ ] Với mỗi checkpoint dùng trong chiến thuật, xác nhận metadata lớp, phiên bản, kích thước input, tốc độ inference và kết quả trên ảnh thật của sân.
- [ ] Xác nhận camera Astra RGB và depth đồng bộ, không mất khung; depth được đăng ký với ảnh màu và đơn vị mét/mm đúng.
- [ ] Đặt `calibration.confirmed: true` chỉ sau khi đo intrinsics, depth scale, RGB-depth registration, transform camera-robot và kiểm tra bằng vật chuẩn.
- [ ] Hiệu chuẩn góc MG995 camera và MG995 xoay mặt Sky; chứng minh chiều trái/phải, điểm giữa và góc giới hạn đúng.
- [ ] Ghi tọa độ map-frame đo thực tế cho waypoint xuất phát, chân dốc, Transfer, điểm staging Earth L1/L2, Tower 1/2 và trụ trung tâm; kiểm tra hướng yaw và hệ tọa độ.
- [ ] Cấu hình footprint, inflation, tốc độ, gia tốc, costmap, planner A* và recovery phù hợp kích thước robot, ramp và tải block; chỉ bật cờ safety sau nghiệm thu.
- [ ] `python3 Robocon.py` là entrypoint trận đấu duy nhất; wrapper camera gọi lại entrypoint này. ROS bringup riêng chỉ dùng phát triển/chẩn đoán. Mọi dependency ngoài checkout phải cấu hình qua biến môi trường hoặc launch argument tường minh.

## B. Cảm biến, định vị và ROS2

- [ ] Xác định chính xác model LiDAR, cổng serial, baud rate, nguồn và driver tương thích; nhận `/scan` mới liên tục với frame ID và góc/quãng đo hợp lệ.
- [ ] Có TF đầy đủ và đo thực tế: `map -> odom -> base_link -> camera/lidar`; không có transform thiếu, sai chiều hoặc lệch đơn vị.
- [ ] Encoder bốn bánh: xác định thứ tự bánh/chiều quay, số xung mỗi vòng, đường kính bánh 16 cm, tỉ số truyền và dấu; đối chiếu quãng đường đo bằng thước.
- [ ] BNO08x: xác nhận đúng module, giao tiếp/I2C, địa chỉ, hướng lắp, dấu trục, yaw và độ trễ; kiểm tra drift khi robot đứng yên và khi quay.
- [ ] Xác nhận topic đo thực sự chạy: `/scan`, `/br/odom/wheel`, `/br/imu/data`, `/br/vision/detections`, TF và trạng thái Nav2; không stale và timestamp đồng bộ.
- [ ] EKF chỉ hợp nhất nguồn đã hiệu chuẩn; kiểm tra log khi lần lượt làm sai lệch/gián đoạn một nguồn để xác nhận nguồn còn lại không làm pose nhảy nguy hiểm.
- [ ] HC-SR04 đo đúng khoảng cách và hướng lắp; xác nhận logic tự xuống dốc/tầng theo ngưỡng đã thống nhất, chống kích hoạt giả.
- [ ] Khi nâng thân hoặc chạy quy trình nâng/hạ stepper, HC-SR04 phải bị tắt theo yêu cầu và được bật lại đúng trạng thái sau khi hoàn tất.

## C. STM32F767, giao thức và cơ cấu

- [ ] Build firmware sạch bằng cấu hình phát hành; lưu ELF/map và xác nhận đúng MCU, clock, pin map, địa chỉ IP `192.168.10.1`.
- [ ] Thống nhất MiniPC `192.168.10.2`, UDP lệnh `5005`, telemetry `5001`, ACK/trạng thái `5002`; kiểm tra checksum/CRC, sequence, ACK, timeout, duplicate và lệnh STOP.
- [ ] Kiểm tra thực tế mất heartbeat làm dừng bánh trong giới hạn watchdog; khởi động lại tiến trình không tự làm robot chuyển động.
- [ ] Nghiệm thu E-stop, safety chain, polarity tín hiệu lỗi driver và cách clear fault; đường dừng phần cứng hoạt động cả khi MiniPC/ROS treo.
- [ ] Xác nhận BNO08x và encoder có dữ liệu hợp lệ trong telemetry; xác nhận cờ validity không đánh dấu hợp lệ khi sensor stale hoặc chưa khởi tạo.
- [ ] Nghiệm thu chiều quay, tốc độ thấp, dừng, gia tốc/PID, phanh và tải của hai bộ Hoverboard trên giá kê trước khi chạy dưới đất.
- [ ] Nghiệm thu hai TB6600 riêng: chiều quay đối nghịch theo cơ cấu, đồng bộ, tốc độ, dòng, giữ tải và dừng độc lập tại bốn công tắc trước dưới/trước trên/sau dưới/sau trên.
- [ ] Xác nhận loại tiếp điểm NO/NC, active level, pull-up/pull-down, debounce và trạng thái khi đứt dây cho cả 16 công tắc hành trình.
- [ ] Đo hành trình cơ cấu bằng thước; chuẩn hóa đầu hết cỡ/đầu thu hết và kiểm tra lặp lại. Mọi cao độ trong chiến thuật tính từ mặt đất. Chỉ dùng vị trí giữa hành trình sau khi có cách xác nhận/hiệu chuẩn lặp lại; hai công tắc đầu mút tự chúng không đo vị trí trung gian.
- [ ] Xác nhận 6 xy lanh theo thứ tự: gắp Earth, nâng Earth, gắp Sky, nâng Sky, gắp Mustika, nâng Mustika; mỗi xy lanh có hai công tắc đầu hành trình (12 công tắc). Mỗi van 5/2 hai cuộn có hai output MOSFET (12 output tổng); cuộn A thu vào, cuộn B nhả/duỗi theo đấu dây thực tế.
- [ ] Đấu MOSFET đúng định mức 24 V, dòng cuộn, diode/TVS dập xung, cầu chì, mass/tách nguồn; không nối cuộn van trực tiếp vào GPIO STM32.
- [ ] Nghiệm thu từng xy lanh ở chế độ an toàn: không bật đồng thời hai cuộn một van; timeout, công tắc mâu thuẫn, đứt dây và STOP đều tắt output, phát fault; chỉ báo hoàn tất sau khi công tắc đích xác nhận.
- [ ] Sau nghiệm thu điện và cơ khí, mới bật `PNEUMATIC_IO_COMMISSIONED`; build lại và kiểm tra đúng firmware đã nạp.
- [ ] Hiệu chuẩn các servo không có phản hồi vị trí bằng góc thực/giới hạn cơ khí; không để tay gắp va vào camera, block hoặc khung.

## D. Cao độ và trình tự chuyển tầng đã thống nhất

- [ ] Mọi cao độ ghi trong chiến thuật đều tính từ mặt đất.
- [ ] Xác nhận cơ cấu bước tầng dùng hai step motor thanh răng nâng thân và các bánh phụ trước/giữa/sau thụ động để kê đỡ. Hai motor không phải động cơ di chuyển tiến/lùi; Hoverboard thực hiện chuyển động tiến.
- [ ] Lên tầng: nâng thân đến mức đã hiệu chuẩn → tiến để bánh phụ trước kê lên tầng trên → nâng cụm trước tới công tắc → tiến để bánh giữa kê/đỡ trọng tâm → nâng cụm sau tới công tắc. Chỉ chuyển bước khi đủ tín hiệu hành trình và trạng thái ổn định.
- [ ] Xuống tầng: hạ cụm trước trước → tiến đến khi bánh giữa kê/đỡ trọng tâm → hạ cụm sau. Có điều kiện dừng/STOP nếu bất kỳ công tắc hoặc cảm biến xác nhận sai trình tự.
- [ ] Trước khi chạy tự động, chứng minh thực tế cơ cấu bánh phụ và thanh răng thực hiện được chuyển tầng với robot có tải; không suy ra thành công chỉ từ mô phỏng thời gian.
- [ ] Kiểm tra các mức nâng liên quan Earth/Sky/Mustika trên cơ cấu thật. Theo yêu cầu, xy lanh nâng Earth có hành trình danh định 200 mm, xy lanh nâng Sky 300 mm; thân được nâng thêm khi stacking cần cao hơn hành trình xy lanh.
- [ ] Xác nhận cách đạt/đo các mức tổng 400, 700 và 800 mm so với mặt đất. Công tắc hết hành trình chỉ xác nhận hai đầu; nếu cần dừng ở điểm giữa phải có encoder/thước đo tuyến tính/công tắc vị trí bổ sung hoặc cơ chế định vị đã kiểm chứng.
- [ ] Mustika nhận tại cao độ 500 mm và đặt tại 800 mm so với mặt đất; kiểm tra khoảng hở cơ khí, tải, độ vươn và khả năng giữ vật.

## E. Chiến thuật và nghiệm thu end-to-end

- [ ] Xác nhận số lượng vật, thứ tự chuyển giao và điều kiện bắt đầu từng lượt với trạng thái thực của nhiệm vụ; không lấy riêng kết quả detector làm bằng chứng đã gắp/thả.
- [ ] Gắp: đóng xy lanh gắp → đợi công tắc → nâng xy lanh nâng → đợi công tắc. Thả: hạ xy lanh nâng → đợi công tắc → mở xy lanh gắp → đợi công tắc.
- [ ] Chạy từng thao tác riêng ở tốc độ thấp và có người giữ E-stop; lưu log lệnh, ACK, sensor validity, công tắc, vị trí và trạng thái FSM.
- [ ] Chạy lần lượt các đoạn: khởi động và lên L1; giao dịch Earth đầu; Tower 1; nhận Earth và lên L2; Tower 2; nhận/đặt Mustika. Mỗi đoạn phải có checkpoint xác nhận, timeout và quy trình khôi phục.
- [ ] Chạy thử toàn nhiệm vụ trên robot có tải, khu vực an toàn, E-stop hoạt động và người giám sát; chạy lặp lại nhiều lần mà không có lỗi mất kết nối, sai tầng, nhả vật sớm, quá hành trình hoặc trạng thái FSM kẹt.
- [ ] Lưu bộ bằng chứng phát hành: commit/phiên bản MiniPC, ELF firmware, cấu hình waypoint/Nav2/camera, pin map, calibration, sơ đồ đấu dây, log thử nghiệm và danh sách lỗi đã xử lý.

## Tiêu chí được phép chạy full

Chỉ đánh dấu **SẴN SÀNG** khi toàn bộ mục bắt buộc ở A–E có bằng chứng PASS trên phần cứng tương ứng, không còn blocker trong preflight, mọi fault đã được xử lý và có người vận hành E-stop. Nếu chỉ có build hoặc test giả lập đạt, trạng thái vẫn là **CHƯA NGHIỆM THU PHẦN CỨNG**.
