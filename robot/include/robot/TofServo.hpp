#ifndef TOF_SERVO_HPP
#define TOF_SERVO_HPP

#include "std_msgs/msg/float32.hpp"
#include "geometry_msgs/msg/twist.hpp"

class TofServo {
    protected:
        bool isInit;
        bool isReady;
        float distance;
        float kp_;
        float distance_target_;

    public:
        TofServo();
        ~TofServo();
        void init();
        geometry_msgs::msg::Twist compute_twist();
        void updateSensor(const std_msgs::msg::Float32::SharedPtr msg);
        bool ready() const {return isReady;} 
        void setGains(float kp, float distance_target);
};

#endif