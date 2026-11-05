#include <functional>
#include <memory>
#include <string>

#include "robot/LineFollower.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int16_multi_array.hpp"

using std::placeholders::_1;

class ColorProbe : public rclcpp::Node {
    public:
        ColorProbe() : Node("color_probe") {
            line_follower_.init();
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

            front_sub_ = create_subscription<std_msgs::msg::UInt16MultiArray>("/RoverC/rgbc", 1, std::bind(&ColorProbe::frontCb, this, _1));
            back_sub_ = create_subscription<std_msgs::msg::UInt16MultiArray>("/RoverC/rgbc2", 1, std::bind(&ColorProbe::backCb, this, _1));
        }
    
    private:
        void applyCalib() {
            line_follower_.setCalibrationsFront(
                get_parameter("r_min_f").as_double(), get_parameter("r_max_f").as_double(),
                get_parameter("g_min_f").as_double(), get_parameter("g_max_f").as_double(),
                get_parameter("b_min_f").as_double(), get_parameter("b_max_f").as_double()
            );

            line_follower_.setCalibrationsBack(
                get_parameter("r_min_b").as_double(), get_parameter("r_max_b").as_double(),
                get_parameter("g_min_b").as_double(), get_parameter("g_max_b").as_double(),
                get_parameter("b_min_b").as_double(), get_parameter("b_max_b").as_double()
            );
        }

        void frontCb(const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
            applyCalib();
            line_follower_.updateFrontSensor(msg);

            if (msg -> data.size() < 4) {
                return;
            }

            RCLCPP_INFO(
                get_logger(), 
                "AVANT brut R=%u G=%u B=%u C=%u | H=%.1f S=%.2f V=%.2f",
                msg->data[0], msg->data[1], msg->data[2], msg->data[3],
                line_follower_.getFrontH(), line_follower_.getFrontS(), line_follower_.getFrontV()
            );
        }

        void backCb(const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
            applyCalib();
            line_follower_.updateBackSensor(msg);

            if (msg -> data.size() < 4) {
                return;
            }

            RCLCPP_INFO(
                get_logger(), 
                "ARRIERE brut R=%u G=%u B=%u C=%u | H=%.1f S=%.2f V=%.2f",
                msg->data[0], msg->data[1], msg->data[2], msg->data[3],
                line_follower_.getBackH(), line_follower_.getBackS(), line_follower_.getBackV()
            );
        }

        LineFollower line_follower_;
        rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr front_sub_;
        rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr back_sub_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ColorProbe>());
    rclcpp::shutdown();
    return 0;
}