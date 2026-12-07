#include "robot/Grasper.hpp"
#include <cmath>

Grasper::Grasper()
: has_frame_(false), calibrated_(false), objectCanBeGrasped_(false),
  d_min_(1.0f), lateral_(0.0f),
  kp_x_(0.70f), distance_target_(0.10f), kp_z_(1.0f),
  margin_(0.20f), abs_max_(0.90f),
  d_blind_(0.105f), align_max_(0.22f),
  open_speed_(0.045f), open_time_(0.45f),
  low_object_(false), open_speed_now_(0.045f), open_time_now_(0.45f),
  low_trigger_(0.16f), low_open_speed_(0.08f), low_open_time_(0.80f),
  low_delta_(0.025f), low_row0_(4),
  phase_(SERVO), close_count_(0)
{
    for (int i = 0; i < 64; ++i) {
        data_[i] = 1.0f;
        floor_px_[i] = 10.0f;
    }
    for (int i = 0; i < 8; ++i) {
        floor_line_[i] = 1.0f;
        max_value_line_[i] = abs_max_;
        min_col_[i] = 1.0f;
        col_valid_[i] = false;
    }
}

void Grasper::init(float kp_x, float distance_target, float kp_z,
                   float margin, float abs_max,
                   float d_blind, float align_max,
                   float open_speed, float open_time)
{
    kp_x_ = kp_x;
    distance_target_ = distance_target;
    kp_z_ = kp_z;
    margin_ = margin;
    abs_max_ = abs_max;
    d_blind_ = d_blind;
    align_max_ = align_max;
    open_speed_ = open_speed;
    open_time_ = open_time;
}

float Grasper::clamp(float x, float lo, float hi)
{
    return std::max(lo, std::min(hi, x));
}

void Grasper::updateSensor(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
{
    if (msg->data.size() < 64) return;
    for (int i = 0; i < 64; ++i) data_[i] = msg->data[i];
    has_frame_ = true;
}

void Grasper::accumulateCalibration()
{
    if (!has_frame_ || calibrated_) return;
    for (int i = 0; i < 64; ++i) {
        float v = data_[i];
        if (v > 0.02f && v < floor_px_[i]) floor_px_[i] = v;
    }
}

void Grasper::setLowGrasp(float trigger, float speed, float duration, float delta, int row0)
{
    low_trigger_ = trigger;
    low_open_speed_ = speed;
    low_open_time_ = duration;
    low_delta_ = delta;
    if (row0 < 0) row0 = 0;
    if (row0 > 7) row0 = 7;
    low_row0_ = row0;
}

void Grasper::computeCalibration()
{
    accumulateCalibration();
    for (int row = 0; row < 8; ++row) {
        float mn = 10.0f;
        bool any = false;
        for (int col = 0; col < 8; ++col) {
            float v = floor_px_[row * 8 + col];
            if (v < 9.0f && v < mn) {
                mn = v;
                any = true;
            }
        }
        if (!any) mn = abs_max_;
        floor_line_[row] = mn;
        float limit = mn * (1.0f - margin_);
        if (limit > abs_max_) limit = abs_max_;
        if (limit < 0.04f) limit = 0.04f;
        max_value_line_[row] = limit;
    }
    calibrated_ = true;
}

bool Grasper::pixelIsObject(int row, int col) const
{
    float v = data_[row * 8 + col];
    return v > 0.03f && v < max_value_line_[row];
}

bool Grasper::pixelIsLowObject(int row, int col) const
{
    // Grille 8x8 : l'objet de 2-3 cm n'est vu que dans les 4 lignes
    // du bas (zone 4x8, lignes 4 à 7). On compare chaque case à
    // sa distance à vide, pas au minimum de la ligne : le sol ou
    // le châssis sur une seule case ne masque pas les autres.
    if (row < low_row0_) return false;
    int i = row * 8 + col;
    float base = floor_px_[i];
    if (base > 9.0f) return false;
    float v = data_[i];
    return v > 0.03f && (base - v) > low_delta_;
}

bool Grasper::isObject() const
{
    if (!calibrated_) return false;
    int tall = 0;
    int low = 0;
    for (int row = 0; row < 8; ++row) {
        for (int col = 0; col < 8; ++col) {
            if (pixelIsObject(row, col)) ++tall;
            if (pixelIsLowObject(row, col)) ++low;
        }
    }
    return tall >= 4 || low >= 4;
}

void Grasper::computeGeometry()
{
    d_min_ = 1.0f;
    lateral_ = 0.0f;
    for (int col = 0; col < 8; ++col) {
        min_col_[col] = 1.0f;
        col_valid_[col] = false;
    }
    if (!calibrated_) return;

    int tall = 0;
    int low = 0;
    for (int row = 0; row < 8; ++row) {
        for (int col = 0; col < 8; ++col) {
            if (pixelIsObject(row, col)) ++tall;
            if (pixelIsLowObject(row, col)) ++low;
        }
    }
    // Bâton : 4 cases n'importe où, ancienne détection.
    // Petit objet : 4 cases dans la zone 4x8 du bas.
    low_object_ = (tall < 4 && low >= 4);

    for (int row = 0; row < 8; ++row) {
        for (int col = 0; col < 8; ++col) {
            bool hit = low_object_ ? pixelIsLowObject(row, col)
                                    : pixelIsObject(row, col);
            if (!hit) continue;
            float v = data_[row * 8 + col];
            if (v < d_min_) d_min_ = v;
            if (!col_valid_[col] || v < min_col_[col]) {
                min_col_[col] = v;
                col_valid_[col] = true;
            }
        }
    }

    float sum_w = 0.0f;
    float sum_wx = 0.0f;
    for (int col = 0; col < 8; ++col) {
        if (!col_valid_[col]) continue;
        float x = (static_cast<float>(col) - 3.5f) / 3.5f;
        float w = 1.0f / std::max(min_col_[col], 0.05f);
        sum_w += w;
        sum_wx += w * x;
    }
    if (sum_w > 0.0f) lateral_ = sum_wx / sum_w;
}

void Grasper::observe()
{
    if (!calibrated_ || !has_frame_) return;
    computeGeometry();
}

geometry_msgs::msg::Twist Grasper::compute_twist()
{
    geometry_msgs::msg::Twist twist;
    if (!calibrated_ || !has_frame_) return twist;

    if (phase_ == READY) return twist;

    if (phase_ == OPEN_LOOP) {
        auto now = std::chrono::steady_clock::now();
        float elapsed = std::chrono::duration<float>(now - open_start_).count();
        if (elapsed < open_time_now_) {
            twist.linear.x = open_speed_now_;
            return twist;
        }
        objectCanBeGrasped_ = true;
        phase_ = READY;
        return twist;
    }

    computeGeometry();
    if (!isObject()) {
        close_count_ = 0;
        return twist;
    }

    float e_x = d_min_ - distance_target_;
    float vx = kp_x_ * e_x;
    // Loin de la consigne, on garde une vitesse proche du suivi de ligne.
    // On ne ralentit que dans les derniers centimètres.
    if (e_x > 0.025f && vx < 0.10f) vx = 0.10f;
    vx = clamp(vx, -0.05f, 0.12f);
    float wz = clamp(kp_z_ * (-lateral_), -1.2f, 1.2f);

    bool near;
    bool aligned;
    int need;
    if (low_object_) {
        // L'objet bas disparaît sous le capteur vers 12-16 cm.
        // On avance à l'aveugle avant de le perdre, sans exiger
        // un centrage précis (2 pixels seulement).
        near = d_min_ < low_trigger_ && d_min_ > 0.03f;
        aligned = true;
        need = 1;
        open_speed_now_ = low_open_speed_;
        open_time_now_ = low_open_time_;
    } else {
        near = d_min_ < d_blind_ && d_min_ > 0.03f;
        aligned = std::fabs(lateral_) < align_max_;
        need = 4;
        open_speed_now_ = open_speed_;
        open_time_now_ = open_time_;
    }
    if (near && aligned) {
        ++close_count_;
    } else {
        close_count_ = 0;
    }

    if (close_count_ >= need) {
        phase_ = OPEN_LOOP;
        open_start_ = std::chrono::steady_clock::now();
        twist.linear.x = open_speed_now_;
        twist.angular.z = 0.0f;
        return twist;
    }

    twist.linear.x = vx;
    twist.angular.z = wz;
    return twist;
}

void Grasper::resetGrasp()
{
    objectCanBeGrasped_ = false;
    phase_ = SERVO;
    close_count_ = 0;
    low_object_ = false;
}