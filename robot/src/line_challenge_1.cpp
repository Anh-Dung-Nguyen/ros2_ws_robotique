#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "robot/LineFollower.hpp"
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/u_int16_multi_array.hpp"
#include "std_msgs/msg/float32.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

class LineChallenge1 : public rclcpp::Node
{
public:
    LineChallenge1()
    : Node("line_challenge_1"), distance_(1.0f), last_wz_(0.4f), lost_(false)
    {
        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/RoverC/cmd_vel", 1);
        front_sub_ = create_subscription<std_msgs::msg::UInt16MultiArray>("/RoverC/rgbc", 10, std::bind(&LineChallenge1::frontCb, this, _1));
        back_sub_ = create_subscription<std_msgs::msg::UInt16MultiArray>("/RoverC/rgbc2", 10, std::bind(&LineChallenge1::backCb, this, _1));
        dist_sub_ = create_subscription<std_msgs::msg::Float32>("/RoverC/distance", 10, std::bind(&LineChallenge1::distCb, this, _1));

        follower_.init();

        declare_parameter<double>("kp_front", 1.8);
        declare_parameter<double>("kp_back", 1.8);
        declare_parameter<double>("target_v", 0.50);
        declare_parameter<double>("linear_vel", 0.055);
        declare_parameter<double>("boost_vel", 0.09);
        declare_parameter<double>("dist_sensor", 0.04);
        declare_parameter<double>("duration", 75.0); 
        declare_parameter<double>("catch_min", 0.06);
        declare_parameter<double>("catch_max", 0.30);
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

        state_ = INIT;
    }

    void stopRobot() {
        cmd_pub_->publish(geometry_msgs::msg::Twist());
    }

private:
    void pullParams()
    {
        follower_.setGains(
            get_parameter("kp_front").as_double(),
            get_parameter("kp_back").as_double(),
            get_parameter("target_v").as_double(),
            get_parameter("linear_vel").as_double(),
            get_parameter("dist_sensor").as_double()
        );
        follower_.setDirection(get_parameter("direction").as_int());
        follower_.setCalibrationsFront(
            get_parameter("r_min_f").as_double(),
            get_parameter("r_max_f").as_double(),
            get_parameter("g_min_f").as_double(),
            get_parameter("g_max_f").as_double(),
            get_parameter("b_min_f").as_double(),
            get_parameter("b_max_f").as_double()
        );
        follower_.setCalibrationsBack(
            get_parameter("r_min_b").as_double(),
            get_parameter("r_max_b").as_double(),
            get_parameter("g_min_b").as_double(),
            get_parameter("g_max_b").as_double(),
            get_parameter("b_min_b").as_double(),
            get_parameter("b_max_b").as_double()
        );
    }

    bool offLine() const
    {
        const float vf = follower_.getFrontV();
        const float vb = follower_.getBackV();
        const bool both_white = (vf >= 0.85f && vb >= 0.85f);
        const bool both_black = (vf <= 0.15f && vb <= 0.15f);
        return both_white || both_black;
    }

    void state_machine()
    {
        pullParams();
        geometry_msgs::msg::Twist cmd;

        switch (state_) {
            case INIT:
                if (follower_.ready()) {
                    RCLCPP_INFO(get_logger(), "DEPART CHALLENGE 1 (Boucle infinie)");
                    state_ = RUN;
                    t0_ = get_clock() -> now();
                    lost_since_ = t0_;
                }
                break;
            
            case RUN: {
                if (offLine()) {
                    if (!lost_) {
                        lost_ = true;
                        RCLCPP_WARN(get_logger(), "Sortie de ligne, recherche active...");
                    }

                    cmd.linear.x = 0.02 * ((get_parameter("direction").as_int() >= 0) ? 1.0 : -1.0);
                    cmd.linear.y = 0.0;
                    cmd.angular.z = last_wz_;
                    
                } else {
                    if (lost_) {
                        RCLCPP_INFO(get_logger(), "Ligne retrouvee !");
                        lost_ = false;
                    }
                    
                    cmd = follower_.compute_twist();
                    
                    if (std::abs(cmd.angular.z) > 0.05) {
                        last_wz_ = (cmd.angular.z > 0.f) ? 0.5f : -0.5f;
                    }
                    
                    float dmin = static_cast<float>(get_parameter("catch_min").as_double());
                    float dmax = static_cast<float>(get_parameter("catch_max").as_double());

                    if (distance_ > dmin && distance_ < dmax) {
                        double boost = get_parameter("boost_vel").as_double();
                        double sign = (get_parameter("direction").as_int() >= 0) ? 1.0 : -1.0;
                        cmd.linear.x = sign * boost;
                    }
                }
                
                cmd_pub_->publish(cmd);
                break;
            }
            
            case STOP:
                cmd_pub_ -> publish(geometry_msgs::msg::Twist());
                break;

            default:
                break;
        }
    }

    void frontCb(const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
        follower_.updateFrontSensor(msg);
        state_machine();
    }

    void backCb(const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
        follower_.updateBackSensor(msg);
        state_machine();
    }

    void distCb(const std_msgs::msg::Float32::SharedPtr msg) {
        distance_ = msg -> data;
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr front_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr back_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr dist_sub_;
    LineFollower follower_;

    typedef enum {INIT, RUN, STOP} state_t;
    state_t state_;
    rclcpp::Time t0_;
    rclcpp::Time lost_since_;
    float distance_;
    float last_wz_;
    bool lost_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<LineChallenge1>();
    rclcpp::spin(node);
    
    node->stopRobot();
    
    rclcpp::shutdown();
    return 0;
}

// front
// 226 311 255
// 126 161 102
// back
// 192 284 232
// 84 113 78
// ros2 run robot line_challenge_1 --ros-args -p kp_front:=-1.5 -p kp_back:=-1.5 -p target_v:=0.50 -p linear_vel:=0.07 -p boost_vel:=1.0 -p dist_sensor:=0.04 -p duration:=75.0 -p r_min_f:=126.0 -p r_max_f:=226.0 -p g_min_f:=161.0 -p g_max_f:=311.0 -p b_min_f:=102.0 -p b_max_f:=255.0 -p r_min_b:=84.0 -p r_max_b:=192.0 -p g_min_b:=113.0 -p g_max_b:=284.0 -p b_min_b:=78.0 -p b_max_b:=232.0