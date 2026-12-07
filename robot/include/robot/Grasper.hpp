#ifndef GRASPER_HPP_
#define GRASPER_HPP_

#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include <algorithm>
#include <chrono>

class Grasper
{
public:
    Grasper();

    void init(float kp_x, float distance_target, float kp_z,
              float margin, float abs_max,
              float d_blind, float align_max,
              float open_speed, float open_time);

    void updateSensor(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
    void accumulateCalibration();
    void setLowGrasp(float trigger, float speed, float duration, float delta, int row0);
    void computeCalibration();
    bool isCalibrated() const { return calibrated_; }
    bool isObject() const;

    void observe();
    geometry_msgs::msg::Twist compute_twist();
    bool objectCanBeGrasped() const { return objectCanBeGrasped_; }
    bool committed() const { return phase_ != SERVO; }
    bool lowObject() const { return low_object_; }
    void resetGrasp();

    float getMinDistance() const { return d_min_; }
    float getLateral() const { return lateral_; }
    const float * lineLimits() const { return max_value_line_; }
    const float * columnMins() const { return min_col_; }

private:
    static float clamp(float x, float lo, float hi);
    bool pixelIsObject(int row, int col) const;
    bool pixelIsLowObject(int row, int col) const;
    void computeGeometry();

    float data_[64];
    float floor_px_[64];
    float floor_line_[8];
    float max_value_line_[8];
    float min_col_[8];
    bool col_valid_[8];

    bool has_frame_;
    bool calibrated_;
    bool objectCanBeGrasped_;

    float d_min_;
    float lateral_;

    float kp_x_;
    float distance_target_;
    float kp_z_;
    float margin_;
    float abs_max_;
    float d_blind_;
    float align_max_;
    float open_speed_;
    float open_time_;
    bool low_object_;
    float open_speed_now_;
    float open_time_now_;
    float low_trigger_;
    float low_open_speed_;
    float low_open_time_;
    float low_delta_;
    int low_row0_;

    enum Phase { SERVO, OPEN_LOOP, READY };
    Phase phase_;
    int close_count_;
    std::chrono::steady_clock::time_point open_start_;
};

#endif