#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "robot/TofServo.hpp"

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/float32.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

class TofServoing : public rclcpp::Node
{
  public:
    TofServoing()
    : Node("tof_servoing")
    {
      wheels_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("RoverC/cmd_vel", 1);
      dist_sub_ = this->create_subscription<std_msgs::msg::Float32>("/RoverC/distance", 1, std::bind(&TofServoing::distanceCallback, this, _1));
      tof_servo_.init();
      this->declare_parameter<int>("state", INIT);
      this->declare_parameter<double>("kp", 0.6);
      this->declare_parameter<double>("distance_target", 0.15);
      state_ = state_t(this->get_parameter("state").as_int());
    }

  private:
    //StateMachine
    void stateMachine_advance() {
      tof_servo_.setGains(
        static_cast<float>(this->get_parameter("kp").as_double()),
        static_cast<float>(this->get_parameter("distance_target").as_double())
      );
      switch(state_){
        case INIT:
          if(tof_servo_.ready()){
            RCLCPP_INFO(this->get_logger(), "INIT -> TOF_SERVO");
            state_ = TOF_SERVO;
            timestamp_ = this->get_clock()->now();
          }
          break;

        case TOF_SERVO:
          if((this->get_clock()->now() - timestamp_) < rclcpp::Duration(100s)){
            wheels_pub_->publish(tof_servo_.compute_twist());
          } else {
            state_ = END;
            RCLCPP_INFO(this->get_logger(), "END");
          }
          break;
        
        case END:
        wheels_pub_ -> publish(geometry_msgs::msg::Twist());
          break;

        default:
          break;
      }
    }

    //Callbacks
    void distanceCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        tof_servo_.updateSensor(msg);
        RCLCPP_INFO(this->get_logger(), "Distance: [%f]", msg->data);
        stateMachine_advance();
    }   

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr wheels_pub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr dist_sub_;

    TofServo tof_servo_;
    typedef enum {INIT, TOF_SERVO, END} state_t;
    state_t state_ = INIT;
    rclcpp::Time timestamp_;

};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TofServoing>());
  rclcpp::shutdown();
  return 0;
}
