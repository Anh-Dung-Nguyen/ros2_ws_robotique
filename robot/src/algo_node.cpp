#include <chrono>
#include <functional>
#include <memory>
#include <string>


#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/float32.hpp"


using namespace std::chrono_literals;
using std::placeholders::_1;

class AlgoNode : public rclcpp::Node
{
  public:
    AlgoNode()
    : Node("algo_node")
    {
      timer_ = this->create_wall_timer(40ms, std::bind(&AlgoNode::timer_callback, this));
      dist_sub_ = this->create_subscription<std_msgs::msg::Float32>("/RoverC/distance", 1, std::bind(&AlgoNode::distanceCallback, this, _1));
      wheels_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("RoverC/cmd_vel", 1);

      this->declare_parameter<int>("state", INIT);
      state_ = state_t(this->get_parameter("state").as_int());
    }

  private:
    void stateMachine_advance(){
        geometry_msgs::msg::Twist twist;

        switch(state_){
            case INIT:
              RCLCPP_INFO(this->get_logger(), "INIT");
              state_ = FORWARD;
              timestamp_ = this->get_clock()->now();
              break;

            case FORWARD:
              RCLCPP_INFO(this->get_logger(), "FORWARD");
              if((this->get_clock()->now() - timestamp_) < rclcpp::Duration(10s)){
                twist.linear.x = 0.05;
                wheels_pub_->publish(twist);
              } else {
                state_ = END;
              }
              break;
            case END:
              RCLCPP_INFO(this->get_logger(), "END");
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

    void distanceCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "Distance: [%f]", msg->data);
    }   

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr wheels_pub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr dist_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    typedef enum {INIT, FORWARD, END} state_t;
    state_t state_ = INIT;
    rclcpp::Time timestamp_;


};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AlgoNode>());
  rclcpp::shutdown();
  return 0;
}

