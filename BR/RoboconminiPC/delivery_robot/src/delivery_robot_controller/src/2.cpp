#include <chrono>
#include <memory>
#include <string>
#include <cstring>
#include <mutex>
#include <cstdint>
#include <functional>
#include <algorithm>
#include <limits>

#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

using namespace std::chrono_literals;

#define START_FRAME 0xABCDU

#define STM32_DEFAULT_IP   "192.168.10.1"
#define STM32_DEFAULT_PORT 5005

#define UDP_SEND_PERIOD_MS 20

struct __attribute__((packed)) HoverboardPacket
{
    uint16_t start;
    int16_t  steer;
    int16_t  speed;
    uint16_t checksum;
};

static_assert(sizeof(HoverboardPacket) == 8,
              "HoverboardPacket must be exactly 8 bytes");


class HoverboardUdpNode : public rclcpp::Node
{
public:

    HoverboardUdpNode()
        : Node("hoverboard_udp_node"),
          sock_fd_(-1)
    {
        // Parameters
        this->declare_parameter<std::string>(
            "stm32_ip", STM32_DEFAULT_IP);

        this->declare_parameter<int>(
            "stm32_port", STM32_DEFAULT_PORT);

        std::string ip =
            this->get_parameter("stm32_ip").as_string();

        int port =
            this->get_parameter("stm32_port").as_int();

        // Initialize UDP
        if (!initUdpSocket(ip, port))
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Cannot initialize UDP socket to %s:%d",
                ip.c_str(), port);

            return;
        }

        RCLCPP_INFO(
            this->get_logger(),
            "UDP initialized: STM32F767 %s:%d",
            ip.c_str(), port);

        // Subscribe to ROS2 velocity command
        cmd_vel_sub_ =
            this->create_subscription<geometry_msgs::msg::Twist>(
                "/cmd_vel",
                10,
                std::bind(
                    &HoverboardUdpNode::cmdVelCallback,
                    this,
                    std::placeholders::_1
                )
            );

        // Send command every 20 ms
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(UDP_SEND_PERIOD_MS),
            std::bind(
                &HoverboardUdpNode::sendPacketCallback,
                this
            )
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Subscribed to /cmd_vel. UDP period = %d ms",
            UDP_SEND_PERIOD_MS);
    }


    ~HoverboardUdpNode()
    {
        if (sock_fd_ != -1)
        {
            sendStopCommand();

            close(sock_fd_);

            RCLCPP_INFO(
                this->get_logger(),
                "UDP socket closed");
        }
    }


private:

    // -------------------------------------------------
    // Initialize UDP socket
    // -------------------------------------------------

    bool initUdpSocket(
        const std::string& ip,
        int port)
    {
        sock_fd_ = socket(AF_INET, SOCK_DGRAM, 0);

        if (sock_fd_ < 0)
        {
            return false;
        }

        std::memset(
            &dest_addr_,
            0,
            sizeof(dest_addr_));

        dest_addr_.sin_family = AF_INET;
        dest_addr_.sin_port = htons(port);

        if (inet_pton(
                AF_INET,
                ip.c_str(),
                &dest_addr_.sin_addr) <= 0)
        {
            close(sock_fd_);
            sock_fd_ = -1;

            return false;
        }

        return true;
    }


    // -------------------------------------------------
    // Convert ROS2 Twist to Hoverboard command
    // -------------------------------------------------

    void cmdVelCallback(
        const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);

        double speed =
            msg->linear.x * 1000.0; // m/s -> mm/s

        double steer =
            msg->angular.z * 1000.0; // rad/s -> mrad/s

        // Protect int16_t range
        speed = std::clamp(
            speed,
            static_cast<double>(-600),
            static_cast<double>(600));

        steer = std::clamp(
            steer,
            static_cast<double>(-1500),
            static_cast<double>(1500));

        raw_speed_ =
            static_cast<int16_t>(speed);

        raw_steer_ =
            static_cast<int16_t>(steer);
    }


    // -------------------------------------------------
    // Create and transmit 8-byte command packet
    // -------------------------------------------------

    void sendPacketCallback()
    {
        std::lock_guard<std::mutex> lock(mutex_);

        if (sock_fd_ == -1)
        {
            return;
        }

        HoverboardPacket pkt;

        pkt.start = START_FRAME;

        pkt.steer = raw_steer_;

        pkt.speed = raw_speed_;

        pkt.checksum = static_cast<uint16_t>(
            static_cast<uint32_t>(pkt.start) +
            static_cast<uint16_t>(pkt.steer) +
            static_cast<uint16_t>(pkt.speed));

        ssize_t sent = sendto(
            sock_fd_,
            &pkt,
            sizeof(pkt),
            0,
            reinterpret_cast<struct sockaddr*>(&dest_addr_),
            sizeof(dest_addr_)
        );

        if (sent != sizeof(pkt))
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "UDP transmission failed");
        }
    }


    // -------------------------------------------------
    // Send STOP command
    // -------------------------------------------------

    void sendStopCommand()
    {
        HoverboardPacket stop_pkt;

        stop_pkt.start = START_FRAME;
        stop_pkt.steer = 0;
        stop_pkt.speed = 0;

        stop_pkt.checksum = static_cast<uint16_t>(
            static_cast<uint32_t>(stop_pkt.start) +
            static_cast<uint16_t>(stop_pkt.steer) +
            static_cast<uint16_t>(stop_pkt.speed));

        sendto(
            sock_fd_,
            &stop_pkt,
            sizeof(stop_pkt),
            0,
            reinterpret_cast<struct sockaddr*>(&dest_addr_),
            sizeof(dest_addr_)
        );
    }


    // -------------------------------------------------
    // Variables
    // -------------------------------------------------

    int sock_fd_;

    struct sockaddr_in dest_addr_;

    rclcpp::Subscription<
        geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;

    rclcpp::TimerBase::SharedPtr timer_;

    std::mutex mutex_;

    int16_t raw_speed_ = 0;

    int16_t raw_steer_ = 0;
};


// -----------------------------------------------------
// MAIN
// -----------------------------------------------------

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<HoverboardUdpNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
