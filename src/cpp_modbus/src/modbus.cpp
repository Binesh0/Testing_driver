#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include <tf2_ros/transform_broadcaster.h>

#include <modbus/modbus.h>
#include <array>
#include <cstring>
#include <cmath>

class BWIMUNode : public rclcpp::Node
{
public:
    BWIMUNode() : Node("bw_mins57_node")
    {
        // Publisher
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);

        // TF broadcaster
        tf_broadcaster_ =
            std::make_shared<tf2_ros::TransformBroadcaster>(this);

        // Modbus setup
        ctx_ = modbus_new_rtu("/dev/ttyUSB0", 9600, 'N', 8, 1);
        if (!ctx_) {
            RCLCPP_FATAL(this->get_logger(), "Failed to create Modbus context");
            rclcpp::shutdown();
            return;
        }

        modbus_set_slave(ctx_, 1);

        if (modbus_connect(ctx_) == -1) {
            RCLCPP_FATAL(this->get_logger(), "Modbus connection failed: %s",
                         modbus_strerror(errno));
            modbus_free(ctx_);
            rclcpp::shutdown();
            return;
        }

        modbus_set_debug(ctx_, TRUE);

        RCLCPP_INFO(this->get_logger(), "Connected to BW-MINS57 IMU");

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&BWIMUNode::publish_imu_data, this));
    }

    ~BWIMUNode()
    {
        if (ctx_) {
            modbus_close(ctx_);
            modbus_free(ctx_);
        }
    }

private:

    // ================= FLOAT CONVERSION =================
    float convert_float(uint16_t reg1, uint16_t reg2, int mode)
    {
        uint8_t b[4];

        switch(mode)
        {
            case 0: // ABCD
                b[0] = reg1 >> 8;
                b[1] = reg1 & 0xFF;
                b[2] = reg2 >> 8;
                b[3] = reg2 & 0xFF;
                break;

            case 1: // BADC
                b[0] = reg1 & 0xFF;
                b[1] = reg1 >> 8;
                b[2] = reg2 & 0xFF;
                b[3] = reg2 >> 8;
                break;

            case 2: // CDAB (common)
                b[0] = reg2 >> 8;
                b[1] = reg2 & 0xFF;
                b[2] = reg1 >> 8;
                b[3] = reg1 & 0xFF;
                break;

            case 3: // DCBA
                b[0] = reg2 & 0xFF;
                b[1] = reg2 >> 8;
                b[2] = reg1 & 0xFF;
                b[3] = reg1 >> 8;
                break;
        }

        float value;
        std::memcpy(&value, b, 4);
        return value;
    }

    bool is_valid_quaternion(const std::array<float,4>& q)
    {
        float norm = std::sqrt(q[0]*q[0] +
                               q[1]*q[1] +
                               q[2]*q[2] +
                               q[3]*q[3]);

        return std::isfinite(norm) && norm > 0.5 && norm < 1.5;
    }

    std::array<float,4> read_quaternion()
    {
        std::array<float,4> quat{0,0,0,0};
        uint16_t regs[8];

        int rc = modbus_read_registers(ctx_, 0x3A, 8, regs);
        if (rc == -1) {
            RCLCPP_ERROR(this->get_logger(), "Modbus read failed: %s",
                         modbus_strerror(errno));
            return quat;
        }

        // Try endian modes
        for (int mode = 0; mode < 4; mode++)
        {
            std::array<float,4> test_q;

            for (int i = 0; i < 4; i++)
                test_q[i] = convert_float(regs[i*2],
                                          regs[i*2+1], mode);

            if (is_valid_quaternion(test_q))
            {
                RCLCPP_INFO_ONCE(this->get_logger(),
                                 "Using endian mode %d", mode);
                return test_q;
            }
        }

        RCLCPP_WARN(this->get_logger(),
                    "No valid quaternion detected");
        return quat;
    }

    // ================= MAIN PUBLISH FUNCTION =================
    void publish_imu_data()
    {
        auto quat = read_quaternion();

        // ---- IMU message ----
        sensor_msgs::msg::Imu imu_msg;

        imu_msg.header.stamp = this->now();
        imu_msg.header.frame_id = "imu_link";

        imu_msg.orientation.w = quat[0];
        imu_msg.orientation.x = quat[1];
        imu_msg.orientation.y = quat[2];
        imu_msg.orientation.z = quat[3];

        imu_pub_->publish(imu_msg);

        // ---- TF ----
        geometry_msgs::msg::TransformStamped t;

        t.header.stamp = this->now();
        t.header.frame_id = "world";
        t.child_frame_id = "imu_link";

        t.transform.translation.x = 0.0;
        t.transform.translation.y = 0.0;
        t.transform.translation.z = 0.0;

        t.transform.rotation = imu_msg.orientation;

        tf_broadcaster_->sendTransform(t);
    }

    // ================= MEMBERS =================
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    modbus_t* ctx_;
};

// ================= MAIN =================
int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<BWIMUNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
