#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <Eigen/Dense>
#include <chrono>

using namespace std::chrono_literals;

class RobotSimulator : public rclcpp::Node
{
public:
    RobotSimulator() : Node("robot_simulator")
    {
        state_.setZero();

        state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/robot_state", 10);

        control_sub_ = create_subscription<std_msgs::msg::Float64>(
                "/control_input", 10,
                [this](std_msgs::msg::Float64::SharedPtr msg)
                {
                    u_ = msg->data;
                });

        timer_ = create_wall_timer(
            10ms,
            std::bind(&RobotSimulator::step, this)
        );
    }

private:
    Eigen::Vector2d state_;

    double u_ = 0.0;
    double dt_ = 0.01;

    void step()
    {
        Eigen::Vector2d dx;
        dx << state_(1), u_;
        state_ += dt_ * dx;

        std_msgs::msg::Float64MultiArray msg;
        msg.data = {state_(0), state_(1)};
        state_pub_->publish(msg);
    }

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr state_pub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr control_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotSimulator>());
    rclcpp::shutdown();

    return 0;
}