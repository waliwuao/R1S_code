#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp" // 用于速度控制

#include "ares_protocol.hpp" // 来自 ares_comm/ARES_bulk_library
#include "ares_usb_comm/helpers.hpp"

#include <array>
#include <mutex>
#include <vector>

// ----------------- 协议定义 (基于 main.c) -----------------
// 下位机定义的接收 ID
static const uint16_t DATAID_SET_ANGULAR_VEL = 0x0001; // 对应 angle_vel
static const uint16_t DATAID_SET_LINEAR_X    = 0x0101; // 对应 linear_x_vel
static const uint16_t DATAID_SET_LINEAR_Y    = 0x0201; // 对应 linear_y_vel
// ---------------------------------------------------------

namespace ares_usb_comm
{

class UsbBridgeNode : public rclcpp::Node
{
public:
    UsbBridgeNode() : Node("usb_bridge_node")
    {
        RCLCPP_INFO(this->get_logger(), "UsbBridgeNode (Split Velocity Control) starting...");
        
        // 订阅 cmd_vel 话题
        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10,
            std::bind(&UsbBridgeNode::cmd_vel_callback, this, std::placeholders::_1));

        // 连接 USB
        if (!protocol_.connect()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to connect USB device.");
        } else {
            RCLCPP_INFO(this->get_logger(), "USB device connected. Ready to send commands.");
        }

        // 注意：根据提供的 main.c，下位机目前似乎没有配置发送数据回电脑的代码
        // (没有 dual_sync_send 或对应的 TX 定义)，所以这里暂时不注册接收回调。
    }

    ~UsbBridgeNode() override
    {
        protocol_.disconnect();
    }

private:
    // 将单个 float 打包为 4 字节 (小端序)
    void pack_float(float value, uint8_t *dst)
    {
        const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&value);
        dst[0] = bytes[0];
        dst[1] = bytes[1];
        dst[2] = bytes[2];
        dst[3] = bytes[3];
    }

    /**
     * @brief 收到 ROS 速度指令，拆分为三个包发送给下位机
     */
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        // 1. 获取数据
        float linear_x = static_cast<float>(msg->linear.x);
        float linear_y = static_cast<float>(msg->linear.y);
        float angular_z = static_cast<float>(msg->angular.z);

        uint8_t payload[4]; // 每次只发一个 float (4字节)

        // 2. 发送角速度 (ID: 0x0100)
        pack_float(angular_z, payload);
        protocol_.send_sync(DATAID_SET_ANGULAR_VEL, payload, 4);

        // 3. 发送线速度 X (ID: 0x0101)
        pack_float(linear_x, payload);
        protocol_.send_sync(DATAID_SET_LINEAR_X, payload, 4);

        // 4. 发送线速度 Y (ID: 0x0102)
        pack_float(linear_y, payload);
        protocol_.send_sync(DATAID_SET_LINEAR_Y, payload, 4);

        // 打印日志方便调试 (频率较高，仅用于调试阶段)
        // RCLCPP_INFO(this->get_logger(), "Sent: Vx=%.2f, Vy=%.2f, W=%.2f", linear_x, linear_y, angular_z);
    }

    ares::Protocol protocol_{};
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
};

} // namespace ares_usb_comm

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ares_usb_comm::UsbBridgeNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}