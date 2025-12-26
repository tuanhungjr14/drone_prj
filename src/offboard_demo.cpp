#include "rclcpp/rclcpp.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include <rclcpp/qos.hpp>

using std::placeholders::_1;

class OffboardNode : public rclcpp::Node
{
public:
    OffboardNode() : Node("offboard_demo_node")
    {
        using namespace std::chrono_literals;

        // ---- Subscribers ----
        auto qos = rclcpp::SensorDataQoS();  // ROS2 preset cho sensor
        qos.best_effort();                   // khớp PX4
        qos.keep_last(1);

        odom_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
        "/fmu/out/vehicle_odometry",
        qos,
        std::bind(&OffboardNode::odomCallback, this, _1));

        
        // ---- Publishers ----
        offboard_mode_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
            "/fmu/in/offboard_control_mode", 10);

        traj_pub_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
            "/fmu/in/trajectory_setpoint", 10);

        // ---- Timer ----
        timer_ = this->create_wall_timer(
            50ms, std::bind(&OffboardNode::timerCallback, this));

        RCLCPP_INFO(this->get_logger(), "Offboard demo node started ✈️");
    }

private:
    void odomCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
    {
        RCLCPP_INFO_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "Current position -> x: %.2f y: %.2f z: %.2f",
            msg->position[0],
            msg->position[1],
            msg->position[2]);
    }

    void timerCallback()
    {
        // ---- Offboard mode message ----
        px4_msgs::msg::OffboardControlMode mode{};
        mode.position = true;
        mode.velocity = false;
        mode.acceleration = false;
        mode.attitude = false;
        mode.body_rate = false;
        offboard_mode_pub_->publish(mode);

        // ---- Send a hovering setpoint ----
        px4_msgs::msg::TrajectorySetpoint sp{};
        sp.position = {0.0, 0.0, -2.0};   // hover at 2m
        sp.yaw = 0.0;
        traj_pub_->publish(sp);
    }

    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_pub_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr traj_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OffboardNode>());
    rclcpp::shutdown();
    return 0;
}

