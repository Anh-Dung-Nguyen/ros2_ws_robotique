#include "robot/LineFollower.hpp"
#include "robot/tools.hpp"

LineFollower::LineFollower() 
  : isInit_(false), isReadyFront_(false), isReadyBack_(false),
    h_front_(0.f), s_front_(0.f), v_front_(0.f),
    h_back_(0.f), s_back_(0.f), v_back_(0.f),
    r_min_f_(0.f), r_max_f_(1.f), g_min_f_(0.f), g_max_f_(1.f), b_min_f_(0.f), b_max_f_(1.f),
    r_min_b_(0.f), r_max_b_(1.f), g_min_b_(0.f), g_max_b_(1.f), b_min_b_(0.f), b_max_b_(1.f),
    kp_front_(1.5f), kp_back_(1.5f), target_v_(0.50f), linear_vel_(0.05f),
    dist_sensor_(0.04f), direction_(1)
    {}

LineFollower::~LineFollower() {}

void LineFollower::init() {
    isInit_ = true;
}

void LineFollower::setGains(float kp_front, float kp_back, float target_v, float linear_vel, float dist_sensor) {
    kp_front_ = kp_front;
    kp_back_ = kp_back;
    target_v_ = target_v;
    linear_vel_ = linear_vel;
    dist_sensor_ = dist_sensor;
}

void LineFollower::setCalibrations(float r_min, float r_max, float g_min, float g_max, float b_min, float b_max) {
    setCalibrationsFront(r_min, r_max, g_min, g_max, b_min, b_max);
    setCalibrationsBack(r_min, r_max, g_min, g_max, b_min, b_max);
}

void LineFollower::setCalibrationsFront(float r_min, float r_max, float g_min, float g_max, float b_min, float b_max) {
    r_min_f_ = r_min;
    r_max_f_ = r_max;
    g_min_f_ = g_min;
    g_max_f_ = g_max;
    b_min_f_ = b_min;
    b_max_f_ = b_max;
}

void LineFollower::setCalibrationsBack(float r_min, float r_max, float g_min, float g_max, float b_min, float b_max) {
    r_min_b_ = r_min;
    r_max_b_ = r_max;
    g_min_b_ = g_min;
    g_max_b_ = g_max;
    b_min_b_ = b_min;
    b_max_b_ = b_max;
}

void LineFollower::setDirection(int dir) {
    direction_ = (dir >= 0) ? 1 : -1;
}

bool LineFollower::onLine() const {
    return (v_front_ > 0.15f && v_front_ < 0.85f);
}

bool LineFollower::onWhite() const {
    return (v_front_ >= 0.85f);
}

bool LineFollower::onBlack() const {
    return (v_front_ <= 0.15f);
}

float LineFollower::clamp(float x, float lo, float hi) {
    return std::max(lo, std::min(hi, x));
}

float LineFollower::norm(float raw, float mn, float mx) const {
    if (mx <= mn + 1.0f) {
        return 0.0f;
    }

    return clamp((raw - mn) / (mx - mn), 0.0f, 1.0f);
}

void LineFollower::convert(float r, float g, float b, float &h, float &s, float &v) const {
    rgb2hsv(r, g, b, h, s, v);
}

void LineFollower::updateFrontSensor(const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
    if (!isInit_ || msg->data.size() < 3) {
        return;
    }

    float r = norm(static_cast<float>(msg->data[0]), r_min_f_, r_max_f_);
    float g = norm(static_cast<float>(msg->data[1]), g_min_f_, g_max_f_);
    float b = norm(static_cast<float>(msg->data[2]), b_min_f_, b_max_f_);

    convert(r, g, b, h_front_, s_front_, v_front_);
    isReadyFront_ = true;
}

void LineFollower::updateBackSensor(const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
    if (!isInit_ || msg->data.size() < 3) {
        return;
    }

    float r = norm(static_cast<float>(msg->data[0]), r_min_b_, r_max_b_);
    float g = norm(static_cast<float>(msg->data[1]), g_min_b_, g_max_b_);
    float b = norm(static_cast<float>(msg->data[2]), b_min_b_, b_max_b_);

    convert(r, g, b, h_back_, s_back_, v_back_);
    isReadyBack_ = true;
}

geometry_msgs::msg::Twist LineFollower::compute_twist_front_only() {
    geometry_msgs::msg::Twist twist;
    if (!isInit_ || !isReadyFront_) {
        return twist;
    }

    float err_front = target_v_ - v_front_;
    float wz = clamp(kp_front_ * err_front, -1.2f, 1.2f);

    // Robot holonome : vy et wz corrigent dans le repère du robot.
    // Seul vx change de signe en marche arrière.
    twist.linear.x = direction_ * linear_vel_;
    twist.angular.z = wz;
    twist.linear.y = dist_sensor_ * wz;

    return twist;
}

geometry_msgs::msg::Twist LineFollower::compute_twist() {
    geometry_msgs::msg::Twist twist;
    if (!isInit_ || !isReadyFront_ || !isReadyBack_) {
        return twist;
    }

    float err_front = target_v_ - v_front_;
    float wz1 = clamp(kp_front_ * err_front, -1.2f, 1.2f);
    float vy1 = dist_sensor_ * wz1;

    float err_back = target_v_ - v_back_;
    float wz2 = clamp(-kp_back_ * err_back, -1.2f, 1.2f);
    float vy2 = -dist_sensor_ * wz2;

    // Holonome : vy et wz restent ceux de l'aller. Seul vx change de signe.
    // Couper un capteur, ou annuler wz, fait quitter la ligne en reculant.
    float vx = direction_ * linear_vel_;
    float vy = clamp(vy1 + vy2, -0.08f, 0.08f);
    float wz = clamp(wz1 + wz2, -1.5f, 1.5f);

    twist.linear.x = vx;
    twist.linear.y = vy;
    twist.angular.z = wz;

    return twist;
}