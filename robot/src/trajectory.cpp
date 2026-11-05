#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

class Trajectory : public rclcpp::Node
{
  public:
    Trajectory()
    : Node("algo_node")
    {
      timer_ = this->create_wall_timer(40ms, std::bind(&Trajectory::timer_callback, this));
      wheels_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("RoverC/cmd_vel", 1);
    }

  private:
    void stateMachine_advance(){
        geometry_msgs::msg::Twist twist;
        
        switch(state_){
            case INIT:
              RCLCPP_INFO(this->get_logger(), "INIT");
              timestamp_ = this->get_clock()->now();
              state_ = FORWARD;
              break;

            case FORWARD:
              RCLCPP_INFO(this->get_logger(), "FORWARD");
              if((this->get_clock()->now() - timestamp_) < rclcpp::Duration(1s)){
                twist.linear.x = 0.5;
                wheels_pub_->publish(twist);
              } else {
                timestamp_ = this->get_clock()->now();
                state_ = TURN_RIGHT;
                RCLCPP_INFO(this->get_logger(), "FORWARD -> TURN_RIGHT");
              }
              break;
            case TURN_RIGHT:
              if((this->get_clock()->now() - timestamp_) < rclcpp::Duration(2s)){
                twist.angular.z = -1;
                wheels_pub_->publish(twist);
              } else {
                timestamp_ = this->get_clock()->now();
                state_ = TURN_LEFT;
                RCLCPP_INFO(this->get_logger(), "TURN_RIGHT -> TURN_LEFT");
              }
              break;

            case TURN_LEFT:
              if((this->get_clock()->now() - timestamp_) < rclcpp::Duration(2s)){
                twist.angular.z = 1;
                wheels_pub_->publish(twist);
              } else {
                timestamp_ = this->get_clock()->now();
                state_ = BACKWARD;
                RCLCPP_INFO(this->get_logger(), "TURN_LEFT -> BACKWARD");
              }
              break;

            case BACKWARD:
              if((this->get_clock()->now() - timestamp_) < rclcpp::Duration(1s)){
                twist.linear.x = -0.5;
                wheels_pub_->publish(twist);
              } else {
                timestamp_ = this->get_clock()->now();
                state_ = END;
                RCLCPP_INFO(this->get_logger(), "BACKWARD -> END");
              }
              break;

            case END:
              wheels_pub_->publish(twist);
              break;

            default:
              break;
        }
    }

    //Callbacks
    void timer_callback()
    {
      stateMachine_advance();
    } 

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr wheels_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    typedef enum {INIT, FORWARD, TURN_RIGHT, TURN_LEFT, BACKWARD, END} state_t;
    state_t state_ = INIT;
    rclcpp::Time timestamp_;


};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Trajectory>());
  rclcpp::shutdown();
  return 0;
}

