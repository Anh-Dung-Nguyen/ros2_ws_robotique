#ifndef LINE_FOLLOWER_HPP_
#define LINE_FOLLOWER_HPP_

#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/u_int16_multi_array.hpp"
#include <algorithm>

class LineFollower
{
public:
    LineFollower();
    ~LineFollower();

    void init();
    bool ready() const { return isReadyFront_ && isReadyBack_; }
    bool readyFront() const { return isReadyFront_; }

    void updateFrontSensor(const std_msgs::msg::UInt16MultiArray::SharedPtr msg);
    void updateBackSensor(const std_msgs::msg::UInt16MultiArray::SharedPtr msg);

    geometry_msgs::msg::Twist compute_twist_front_only();
    geometry_msgs::msg::Twist compute_twist();

    void setGains(float kp_front, float kp_back, float target_v, float linear_vel, float dist_sensor);
    void setCalibrations(float r_min, float r_max, float g_min, float g_max, float b_min, float b_max);
    void setCalibrationsFront(float r_min, float r_max, float g_min, float g_max, float b_min, float b_max);
    void setCalibrationsBack(float r_min, float r_max, float g_min, float g_max, float b_min, float b_max);
    
    bool onLine() const;
    bool onWhite() const;
    bool onBlack() const;
    void setDirection(int dir);

    float getFrontH() const { return h_front_; }
    float getFrontS() const { return s_front_; }
    float getFrontV() const { return v_front_; }
    float getBackH() const { return h_back_; }
    float getBackS() const { return s_back_; }
    float getBackV() const { return v_back_; }

private:
    float norm(float raw, float mn, float mx) const;
    void convert(float r, float g, float b, float &h, float &s, float &v) const;
    static float clamp(float x, float lo, float hi);

    bool isInit_;
    bool isReadyFront_;
    bool isReadyBack_;

    float h_front_, s_front_, v_front_;
    float h_back_, s_back_, v_back_;

    float r_min_f_, r_max_f_, g_min_f_, g_max_f_, b_min_f_, b_max_f_;
    float r_min_b_, r_max_b_, g_min_b_, g_max_b_, b_min_b_, b_max_b_;

    float kp_front_;
    float kp_back_;
    float target_v_;
    float linear_vel_;
    float dist_sensor_;
    int direction_;
};

#endif