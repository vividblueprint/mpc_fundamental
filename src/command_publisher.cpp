#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <chrono>

using namespace std::chrono_literals;

class CommandPublisher : public rclcpp::Node
{
public:
    CommandPublisher()
        : Node("command_publisher")
    {
        declare_parameter<double>("target", 5.0);

        publisher_ =
            create_publisher<std_msgs::msg::Float64>(
                "/target_position", 10);

        timer_ = create_wall_timer(
            100ms,
            [this]()
            {
                std_msgs::msg::Float64 msg;

                msg.data = get_parameter("target").as_double();

                publisher_->publish(msg);
            });
    }

private:
    rclcpp::Publisher<
        std_msgs::msg::Float64>::SharedPtr publisher_;

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<CommandPublisher>());

    rclcpp::shutdown();

    return 0;
}