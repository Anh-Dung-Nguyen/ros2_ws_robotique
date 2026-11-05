#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "robot/LineFollower.hpp"
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/u_int16_multi_array.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

class LineServoingFront : public rclcpp::Node
{
public:
    LineServoingFront()
    : Node("line_servoing_front")
    {
        wheels_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/RoverC/cmd_vel", 1);
        rgbc_sub_ = this->create_subscription<std_msgs::msg::UInt16MultiArray>(
            "/RoverC/rgbc", 1, std::bind(&LineServoingFront::rgbcCallback, this, _1));

        line_follower_.init();

        declare_parameter<int>("state", INIT);
        declare_parameter<double>("kp_front", 1.5);
        declare_parameter<double>("target_v", 0.50);
        declare_parameter<double>("linear_vel", 0.045);
        declare_parameter<double>("dist_sensor", 0.0);
        declare_parameter<int>("direction", 1);
        declare_parameter<double>("r_min_f", 0.0);
        declare_parameter<double>("r_max_f", 1.0);
        declare_parameter<double>("g_min_f", 0.0);
        declare_parameter<double>("g_max_f", 1.0);
        declare_parameter<double>("b_min_f", 0.0);
        declare_parameter<double>("b_max_f", 1.0);

        state_ = state_t(this->get_parameter("state").as_int());
    }

    void stopRobot() {
        wheels_pub_->publish(geometry_msgs::msg::Twist());
    }

private:
    void pullParams()
    {
        line_follower_.setGains(
            get_parameter("kp_front").as_double(),
            0.0,
            get_parameter("target_v").as_double(),
            get_parameter("linear_vel").as_double(),
            get_parameter("dist_sensor").as_double()
        );
        line_follower_.setDirection(get_parameter("direction").as_int());
        line_follower_.setCalibrationsFront(
            get_parameter("r_min_f").as_double(), get_parameter("r_max_f").as_double(),
            get_parameter("g_min_f").as_double(), get_parameter("g_max_f").as_double(),
            get_parameter("b_min_f").as_double(), get_parameter("b_max_f").as_double()
        );
    }

    void stateMachine_advance() {
        pullParams();
        switch (state_) {
            case INIT:
                if (line_follower_.readyFront()) {
                    RCLCPP_INFO(get_logger(), "INIT -> LINE_SERVO (Boucle infinie)");
                    state_ = LINE_SERVO;
                }
                break;
            case LINE_SERVO:
                wheels_pub_->publish(line_follower_.compute_twist_front_only());
                break;
            case END:
                wheels_pub_->publish(geometry_msgs::msg::Twist());
                break;
            default:
                break;
        }
    }

    void rgbcCallback(const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
        pullParams();
        line_follower_.updateFrontSensor(msg);
        if (msg->data.size() >= 4) {
            RCLCPP_INFO(
                get_logger(),
                "RGBC [%u %u %u %u] HSV H=%.1f S=%.2f V=%.2f",
                msg->data[0], msg->data[1], msg->data[2], msg->data[3],
                line_follower_.getFrontH(), line_follower_.getFrontS(), line_follower_.getFrontV()
            );
        }
        stateMachine_advance();
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr wheels_pub_;
    rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr rgbc_sub_;
    LineFollower line_follower_;
    typedef enum {INIT, LINE_SERVO, END} state_t;
    state_t state_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LineServoingFront>();
    rclcpp::spin(node);
    
    node->stopRobot();
    rclcpp::shutdown();
    return 0;
}

// 215 265 144
// 73 86 70
// ros2 run robot line_servoing_front --ros-args -p kp_front:=-1.5 -p target_v:=0.50 -p linear_vel:=0.07 -p dist_sensor:=0.0 -p r_min_f:=73.0 -p r_max_f:=215.0 -p g_min_f:=86.0 -p g_max_f:=265.0 -p b_min_f:=70.0 -p b_max_f:=144.0