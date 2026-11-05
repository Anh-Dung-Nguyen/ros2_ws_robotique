#include "robot/TofServo.hpp"
#include "rclcpp/rclcpp.hpp"

TofServo::TofServo():isInit(false), isReady(false), distance(0.0f), kp_(0.6f), distance_target_(0.15f) {}
TofServo::~TofServo(){}

void TofServo::init(){
    isInit = true;
}

void TofServo::setGains(float kp, float distance_target) {
    kp_ = kp;
    distance_target_ = distance_target;
}

void TofServo::updateSensor(const std_msgs::msg::Float32::SharedPtr msg){
    if(!isInit) {
        return;
    }
    distance = msg -> data;
    isReady = true;
}

geometry_msgs::msg::Twist TofServo::compute_twist(){
    geometry_msgs::msg::Twist twist;

    if(!isInit || !isReady) {
        return twist;
    }

    float error = distance - distance_target_;
    float vx = kp_ * error;

    if (vx > 0.08f) {
        vx = 0.08f;
    }

    if (vx < -0.08) {
        vx = -0.08f;
    }

    if (error > -0.01f && error < 0.01f) {
        vx = 0.0f;
    }

    twist.linear.x = vx;
    return twist;
}