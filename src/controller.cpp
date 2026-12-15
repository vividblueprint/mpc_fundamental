#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

class Controller : public rclcpp::Node
{
public:
    Controller() : Node("controller")
    {
        control_pub_ = create_publisher<std_msgs::msg::Float64>(
                "/control_input", 10
            );

        target_sub_ = create_subscription<std_msgs::msg::Float64>(
                "/target_position", 10,
                [this](std_msgs::msg::Float64::SharedPtr msg)
                {
                    target_ = msg->data;
                });

        state_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
                "/robot_state", 10,
                std::bind(&Controller::computeControl, this, std::placeholders::_1)
            );
    }

private:
    double target_ = 0.0;

    double kp_ = 2.0;
    double kd_ = 3.0;

    void computeControl(std_msgs::msg::Float64MultiArray::SharedPtr msg)
    {
        if (msg->data.size() < 2) return;

        double position = msg->data[0];
        double velocity = msg->data[1];

        double u = kp_ * (target_ - position) - kd_ * velocity;

        std_msgs::msg::Float64 control_msg;
        control_msg.data = u;

        control_pub_->publish(control_msg);
    }

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr control_pub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr state_sub_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Controller>());
    rclcpp::shutdown();

    return 0;
}