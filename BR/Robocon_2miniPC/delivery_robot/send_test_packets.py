import socket
import struct
import time

# Cấu hình địa chỉ đích (STM32F767)
STM32_IP = "192.168.10.1"
STM32_PORT = 5005

def main():
    # Khởi tạo UDP socket
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    
    print(f"[*] Bắt đầu gửi 10 gói tin tới STM32 tại {STM32_IP}:{STM32_PORT}...")

    for i in range(1, 11):
        # Gửi gói chuyển động hợp lệ với lệnh dừng an toàn.
        start = 0xABCD
        angular_mrad_s = 0
        linear_mm_s = 0
        checksum = (start + angular_mrad_s + linear_mm_s) & 0xFFFF
        message = struct.pack("<HhhH", start, angular_mrad_s, linear_mm_s, checksum)
        
        # Gửi gói tin qua UDP
        sock.sendto(message, (STM32_IP, STM32_PORT))
        print(f"[ĐÃ GỬI] Gói số {i}: {message}")
        
        # Chờ 0.5 giây giữa mỗi lần gửi để bên STM32 kịp xử lý
        time.sleep(0.5)

    print("[*] Đã gửi xong 10 gói tin!")
    sock.close()

if __name__ == '__main__':
    main()
