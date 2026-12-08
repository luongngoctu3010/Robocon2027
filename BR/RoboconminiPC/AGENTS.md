# Quy tắc chỉnh sửa project Robocon

## Phạm vi làm việc mặc định

- Chỉ chỉnh sửa thuật toán/chiến thuật trong file `/home/codientu/Robocon/Robocon.py`.
- Được đọc các file còn lại trong hai project để hiểu giao thức và tái sử dụng chức năng hiện có; không sửa chúng.
- Không thay đổi firmware STM32, giao thức mạng, node/bridge ROS2, cấu hình, launch, URDF, bản đồ, model, thư viện, file build hoặc tài liệu trong các tác vụ chiến thuật.
- Không chuyển hoặc sao chép mã nguồn hỗ trợ sang file khác. Nếu cần tích hợp, đặt phần điều phối/chiến thuật trong `Robocon.py` và gọi các giao diện hiện có.
- Nếu một yêu cầu không thể hoàn thành chỉ bằng `Robocon.py`, giải thích giới hạn cụ thể trước khi đề xuất đổi phạm vi.
- Quy tắc này giữ nguyên cho các lượt sau, trừ khi người dùng trực tiếp yêu cầu đổi phạm vi.

`Robocon.py` hiện rỗng; chỉ thêm chiến thuật khi người dùng nêu yêu cầu cụ thể.
