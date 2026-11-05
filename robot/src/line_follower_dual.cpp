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

class LineServoingDual : public rclcpp::Node
{
public:
    LineServoingDual()
    : Node("line_servoing_dual")
    {
        wheels_pub_ = create_publisher<geometry_msgs::msg::Twist>("/RoverC/cmd_vel", 1);
        front_sub_ = create_subscription<std_msgs::msg::UInt16MultiArray>("/RoverC/rgbc", 1, std::bind(&LineServoingDual::frontCb, this, _1));
        back_sub_ = create_subscription<std_msgs::msg::UInt16MultiArray>("/RoverC/rgbc2", 1, std::bind(&LineServoingDual::backCb, this, _1));
        line_follower_.init();

        declare_parameter<int>("state", INIT);
        declare_parameter<double>("kp_front", 1.6);
        declare_parameter<double>("kp_back", 1.6);
        declare_parameter<double>("target_v", 0.50);
        declare_parameter<double>("linear_vel", 0.05);
        declare_parameter<double>("dist_sensor", 0.04);
        declare_parameter<int>("direction", 1);
        declare_parameter<double>("r_min_f", 0.0);
        declare_parameter<double>("r_max_f", 1.0);
        declare_parameter<double>("g_min_f", 0.0);
        declare_parameter<double>("g_max_f", 1.0);
        declare_parameter<double>("b_min_f", 0.0);
        declare_parameter<double>("b_max_f", 1.0);
        declare_parameter<double>("r_min_b", 0.0);
        declare_parameter<double>("r_max_b", 1.0);
        declare_parameter<double>("g_min_b", 0.0);
        declare_parameter<double>("g_max_b", 1.0);
        declare_parameter<double>("b_min_b", 0.0);
        declare_parameter<double>("b_max_b", 1.0);
        state_ = static_cast<state_t>(get_parameter("state").as_int());
    }

    void stopRobot() {
        wheels_pub_->publish(geometry_msgs::msg::Twist());
    }

private:
    void pullParams() {
        line_follower_.setGains(
            get_parameter("kp_front").as_double(),
            get_parameter("kp_back").as_double(),
            get_parameter("target_v").as_double(),
            get_parameter("linear_vel").as_double(),
            get_parameter("dist_sensor").as_double()
        );
        line_follower_.setDirection(get_parameter("direction").as_int());
        line_follower_.setCalibrationsFront(
            get_parameter("r_min_f").as_double(),
            get_parameter("r_max_f").as_double(),
            get_parameter("g_min_f").as_double(),
            get_parameter("g_max_f").as_double(),
            get_parameter("b_min_f").as_double(),
            get_parameter("b_max_f").as_double()
        );
        line_follower_.setCalibrationsBack(
            get_parameter("r_min_b").as_double(),
            get_parameter("r_max_b").as_double(),
            get_parameter("g_min_b").as_double(),
            get_parameter("g_max_b").as_double(),
            get_parameter("b_min_b").as_double(),
            get_parameter("b_max_b").as_double()
        );
    }

    void stateMachine_advance() {
        pullParams();
        switch(state_) {
            case INIT:
                if (line_follower_.ready()) {
                    RCLCPP_INFO(this->get_logger(), "Capteurs prêts -> Démarrage DUAL_SERVO (Boucle infinie)");
                    state_ = DUAL_SERVO;
                }
                break;

            case DUAL_SERVO:
            {
                auto cmd = line_follower_.compute_twist();
                wheels_pub_ -> publish(cmd);
                RCLCPP_INFO(
                    get_logger(),
                    "Vav=%.2f Var=%.2f vx=%.3f vy=%.3f wz=%.3f",
                    line_follower_.getFrontV(), line_follower_.getBackV(),
                    cmd.linear.x, cmd.linear.y, cmd.angular.z
                );
                break;
            }

            case END:
                wheels_pub_->publish(geometry_msgs::msg::Twist());
                break;

            default:
                break;
        }
    }

    void frontCb(const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
        line_follower_.updateFrontSensor(msg);
        stateMachine_advance();
    }

    void backCb(const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
        line_follower_.updateBackSensor(msg);
        stateMachine_advance();
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr wheels_pub_;
    rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr front_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr back_sub_;
    LineFollower line_follower_;
    typedef enum {INIT, DUAL_SERVO, END} state_t;
    state_t state_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LineServoingDual>();
    rclcpp::spin(node);
    
    node->stopRobot();
    rclcpp::shutdown();
    return 0;
}

// front: 
// 210 264 158
// 95 116 83
// back: 
// 182 246 148
// 78 104 74
// ros2 run robot line_servoing_dual --ros-args -p kp_front:=-1.4 -p kp_back:=-1.4 -p target_v:=0.50 -p linear_vel:=0.08 -p dist_sensor:=0.04 -p r_min_f:=95.0 -p r_max_f:=210.0 -p g_min_f:=116.0 -p g_max_f:=264.0 -p b_min_f:=83.0 -p b_max_f:=158.0 -p r_min_b:=78.0 -p r_max_b:=182.0 -p g_min_b:=104.0 -p g_max_b:=246.0 -p b_min_b:=74.0 -p b_max_b:=148.0