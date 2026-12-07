#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "robot/Grasper.hpp"
#include "robot/LineFollower.hpp"
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/u_int16_multi_array.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

class ObjectGraspingNode : public rclcpp::Node
{
public:
    ObjectGraspingNode()
    : Node("object_grasping_node"),
      traveled_fwd_(0.0), traveled_back_(0.0), lost_count_(0)
    {
        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/RoverC/cmd_vel", 10);

        declare_parameter<std::string>("gripper_topic", "/RoverC/servo1");
        declare_parameter<std::string>("mode", "approach");
        declare_parameter<int>("grip_open", 90);
        declare_parameter<int>("grip_close", 10);
        declare_parameter<int>("calib_frames", 12);
        declare_parameter<double>("kp_x", 0.70);
        declare_parameter<double>("distance_target", 0.10);
        declare_parameter<double>("kp_z", 1.0);
        declare_parameter<double>("margin", 0.20);
        declare_parameter<double>("abs_max", 0.90);
        declare_parameter<double>("d_blind", 0.105);
        declare_parameter<double>("align_max", 0.22);
        declare_parameter<double>("open_speed", 0.045);
        declare_parameter<double>("open_time", 0.45);
        declare_parameter<double>("low_trigger", 0.16);
        declare_parameter<double>("low_open_speed", 0.08);
        declare_parameter<double>("low_open_time", 0.80);
        declare_parameter<double>("low_delta", 0.025);
        declare_parameter<int>("low_row0", 4);
        declare_parameter<double>("see_object_dist", 0.40);
        declare_parameter<double>("grasp_trigger", 0.20);
        declare_parameter<double>("grasp_crawl", 0.16);
        declare_parameter<double>("clear_speed", 0.08);
        declare_parameter<double>("clear_time", 0.80);

        declare_parameter<double>("kp_front", -1.4);
        declare_parameter<double>("kp_back", -1.4);
        declare_parameter<double>("target_v", 0.50);
        declare_parameter<double>("line_vel", 0.09);
        declare_parameter<double>("back_vel", 0.10);
        declare_parameter<double>("return_scale", 1.80);
        declare_parameter<double>("return_extra", 0.20);
        declare_parameter<double>("dist_sensor", 0.04);
        declare_parameter<double>("r_min_f", 95.0);
        declare_parameter<double>("r_max_f", 210.0);
        declare_parameter<double>("g_min_f", 116.0);
        declare_parameter<double>("g_max_f", 264.0);
        declare_parameter<double>("b_min_f", 83.0);
        declare_parameter<double>("b_max_f", 158.0);
        declare_parameter<double>("r_min_b", 78.0);
        declare_parameter<double>("r_max_b", 182.0);
        declare_parameter<double>("g_min_b", 104.0);
        declare_parameter<double>("g_max_b", 246.0);
        declare_parameter<double>("b_min_b", 74.0);
        declare_parameter<double>("b_max_b", 148.0);

        std::string grip_topic = get_parameter("gripper_topic").as_string();
        grip_pub_ = create_publisher<std_msgs::msg::UInt8>(grip_topic, 10);

        dcam_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
            "/RoverC/dcam", 10, std::bind(&ObjectGraspingNode::dcamCb, this, _1));
        front_sub_ = create_subscription<std_msgs::msg::UInt16MultiArray>(
            "/RoverC/rgbc", 10, std::bind(&ObjectGraspingNode::frontCb, this, _1));
        back_sub_ = create_subscription<std_msgs::msg::UInt16MultiArray>(
            "/RoverC/rgbc2", 10, std::bind(&ObjectGraspingNode::backCb, this, _1));

        follower_.init();
        applyGrasperParams();
        mode_ = get_parameter("mode").as_string();
        state_ = CALIB;
        calib_count_ = 0;
        stamp_ = now();
        line_stamp_ = stamp_;
        approach_stamp_ = stamp_;
        back_start_ = stamp_;
        crawl_stamp_ = stamp_;
        return_time_ = 0.0;
        return_goal_ = 0.0;
        publishGrip(true);

        timer_ = create_wall_timer(40ms, std::bind(&ObjectGraspingNode::onTimer, this));

        RCLCPP_INFO(get_logger(),
            "mode=%s gripper=%s . Calibration : ne bouge pas, pince ouverte, rien devant.",
            mode_.c_str(), grip_topic.c_str());
    }

    void stopRobot()
    {
        cmd_pub_->publish(geometry_msgs::msg::Twist());
    }

private:
    rclcpp::Time now() { return get_clock()->now(); }

    void applyGrasperParams()
    {
        grasper_.init(
            get_parameter("kp_x").as_double(),
            get_parameter("distance_target").as_double(),
            get_parameter("kp_z").as_double(),
            get_parameter("margin").as_double(),
            get_parameter("abs_max").as_double(),
            get_parameter("d_blind").as_double(),
            get_parameter("align_max").as_double(),
            get_parameter("open_speed").as_double(),
            get_parameter("open_time").as_double());
        grasper_.setLowGrasp(
            get_parameter("low_trigger").as_double(),
            get_parameter("low_open_speed").as_double(),
            get_parameter("low_open_time").as_double(),
            get_parameter("low_delta").as_double(),
            get_parameter("low_row0").as_int());
    }

    void applyLineParams(double speed, int direction)
    {
        follower_.setGains(
            get_parameter("kp_front").as_double(),
            get_parameter("kp_back").as_double(),
            get_parameter("target_v").as_double(),
            speed,
            get_parameter("dist_sensor").as_double());
        follower_.setDirection(direction);
        follower_.setCalibrationsFront(
            get_parameter("r_min_f").as_double(), get_parameter("r_max_f").as_double(),
            get_parameter("g_min_f").as_double(), get_parameter("g_max_f").as_double(),
            get_parameter("b_min_f").as_double(), get_parameter("b_max_f").as_double());
        follower_.setCalibrationsBack(
            get_parameter("r_min_b").as_double(), get_parameter("r_max_b").as_double(),
            get_parameter("g_min_b").as_double(), get_parameter("g_max_b").as_double(),
            get_parameter("b_min_b").as_double(), get_parameter("b_max_b").as_double());
    }

    void publishGrip(bool open)
    {
        std_msgs::msg::UInt8 msg;
        int value = open ? get_parameter("grip_open").as_int()
                         : get_parameter("grip_close").as_int();
        if (value < 0) value = 0;
        if (value > 90) value = 90;
        msg.data = static_cast<uint8_t>(value);
        grip_pub_->publish(msg);
    }

    void logCalibration()
    {
        const float * L = grasper_.lineLimits();
        RCLCPP_INFO(get_logger(),
            "Seuils par ligne (m) : %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f",
            L[0], L[1], L[2], L[3], L[4], L[5], L[6], L[7]);
    }

    void finishCalibIfReady()
    {
        int need = get_parameter("calib_frames").as_int();
        if (calib_count_ < need) return;
        grasper_.computeCalibration();
        logCalibration();
        stamp_ = now();
        lost_count_ = 0;
        if (mode_ == "detect") state_ = DETECT_WAIT;
        else if (mode_ == "approach") state_ = APPROACH;
        else state_ = FOLLOW_FWD;
        traveled_fwd_ = 0.0;
        traveled_back_ = 0.0;
        RCLCPP_INFO(get_logger(), "Calibration figée -> %d", static_cast<int>(state_));
    }

    void runDetect()
    {
        publishGrip(grip_open_);
        if (!grasper_.isObject()) {
            grip_open_ = true;
            return;
        }
        if (grip_open_ && (now() - stamp_).seconds() > 2.0) {
            grip_open_ = false;
            stamp_ = now();
            RCLCPP_INFO(get_logger(), "Objet vu -> pince fermée");
        } else if (!grip_open_ && (now() - stamp_).seconds() > 1.0) {
            grip_open_ = true;
            stamp_ = now();
            RCLCPP_INFO(get_logger(), "Pince rouverte");
        }
    }

    // Avance vers l'objet SANS quitter la ligne : vx vient du ToF,
    // vy et wz viennent du suivi de ligne (le même que l'aller).
    geometry_msgs::msg::Twist blendApproach()
    {
        auto grasp = grasper_.compute_twist();
        if (!follower_.ready()) return grasp;

        double spd = std::abs(grasp.linear.x);
        if (spd < 0.03) spd = 0.03;
        applyLineParams(spd, +1);
        auto line = follower_.compute_twist();
        if (std::abs(line.angular.z) > 0.05) last_wz_ = static_cast<float>(line.angular.z);

        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = grasp.linear.x;
        cmd.linear.y = line.linear.y;
        cmd.angular.z = line.angular.z;
        return cmd;
    }

    void runApproach()
    {
        if (state_ != APPROACH) return;
        if (grasper_.objectCanBeGrasped()) {
            stopRobot();
            publishGrip(false);
            state_ = GRASP;
            stamp_ = now();
            RCLCPP_INFO(get_logger(), "objectCanBeGrasped -> pince fermée, recul dans 0,5 s");
            return;
        }
        auto cmd = blendApproach();
        if (!grasper_.isObject() && !grasper_.committed()) {
            ++lost_count_;
            if (lost_count_ > 8) cmd = geometry_msgs::msg::Twist();
        } else {
            lost_count_ = 0;
        }
        cmd_pub_->publish(cmd);
        RCLCPP_INFO(get_logger(), "d_min=%.3f lateral=%.2f vx=%.3f wz=%.3f",
            grasper_.getMinDistance(), grasper_.getLateral(),
            cmd.linear.x, cmd.angular.z);
    }

    // Même boucle que line_servoing_dual : compute_twist() utilise
    // le capteur avant ET le capteur arrière, à chaque message couleur.
    void driveDual(int direction, double speed, bool forward)
    {
        if (!follower_.ready()) return;
        if (state_ != FOLLOW_FWD && state_ != FOLLOW_BACK) return;

        applyLineParams(speed, direction);
        auto cmd = follower_.compute_twist();
        cmd_pub_->publish(cmd);

        double dt = (now() - line_stamp_).seconds();
        line_stamp_ = now();
        if (dt > 0.0 && dt < 0.25) {
            double step = std::abs(cmd.linear.x) * dt;
            if (forward) traveled_fwd_ += step;
            else traveled_back_ += step;
        }

        if ((back_log_++ % 20) == 0) {
            RCLCPP_INFO(get_logger(),
                "DUAL %s Vav=%.2f Var=%.2f vx=%.3f vy=%.3f wz=%.3f",
                forward ? "AVANT" : "ARRIERE",
                follower_.getFrontV(), follower_.getBackV(),
                cmd.linear.x, cmd.linear.y, cmd.angular.z);
        }
    }

    void runChallenge()
    {
        geometry_msgs::msg::Twist cmd;

        switch (state_) {
            case FOLLOW_FWD: {
                double see = get_parameter("see_object_dist").as_double();
                if (grasper_.isObject()) {
                    grasper_.compute_twist();
                    bool low = grasper_.lowObject();
                    float dmin = grasper_.getMinDistance();
                    bool keep = grasper_.committed();
                    if (dmin < see) {
                        state_ = APPROACH;
                        if (!keep) grasper_.resetGrasp();
                        approach_stamp_ = now();
                        stopRobot();
                        RCLCPP_INFO(get_logger(),
                            "Objet %s à %.2f m, distance ligne %.2f m -> approche",
                            low ? "bas (4x8)" : "haut", dmin, traveled_fwd_);
                    }
                }
                break;
            }
            case APPROACH: {
                grasper_.observe();
                double trigger = get_parameter("grasp_trigger").as_double();
                if (!grasp_latched_ && grasper_.isObject()
                    && grasper_.getMinDistance() < trigger) {
                    grasp_latched_ = true;
                    crawl_done_ = 0.0;
                    crawl_stamp_ = now();
                    RCLCPP_INFO(get_logger(),
                        "Objet à %.2f m : %.0f cm sur la ligne, puis fermeture",
                        grasper_.getMinDistance(),
                        get_parameter("grasp_crawl").as_double() * 100.0);
                }

                // L'objet de 2-3 cm sort de l'image avant la pince.
                // On ne l'abandonne plus : on reste sur la ligne jusqu'à la pince.
                if (grasp_latched_) {
                    if (!follower_.ready()) {
                        stopRobot();
                        break;
                    }
                    double speed = get_parameter("line_vel").as_double();
                    applyLineParams(speed, +1);
                    cmd = follower_.compute_twist();
                    rclcpp::Time t = now();
                    double dt = (t - crawl_stamp_).seconds();
                    crawl_stamp_ = t;
                    if (dt > 0.0 && dt < 0.5 && cmd.linear.x > 0.0) {
                        crawl_done_ += cmd.linear.x * dt;
                        traveled_fwd_ += cmd.linear.x * dt;
                    }
                    if (crawl_done_ >= get_parameter("grasp_crawl").as_double()) {
                        stopRobot();
                        publishGrip(false);
                        state_ = GRASP;
                        stamp_ = now();
                        RCLCPP_INFO(get_logger(),
                            "Saisie après %.2f m sur la ligne", crawl_done_);
                        break;
                    }
                    cmd_pub_->publish(cmd);
                    break;
                }

                cmd = blendApproach();
                {
                    rclcpp::Time t = now();
                    double dt_real = (t - approach_stamp_).seconds();
                    approach_stamp_ = t;
                    if (cmd.linear.x > 0.0 && dt_real > 0.0 && dt_real < 0.5) {
                        traveled_fwd_ += cmd.linear.x * dt_real;
                    }
                }
                if (!grasper_.isObject() && !grasper_.committed()) {
                    ++lost_count_;
                    if (lost_count_ > 10) {
                        state_ = FOLLOW_FWD;
                        grasper_.resetGrasp();
                        grasp_latched_ = false;
                        RCLCPP_INFO(get_logger(), "Objet perdu, retour au suivi");
                    }
                } else {
                    lost_count_ = 0;
                }
                cmd_pub_->publish(cmd);
                break;
            }
            case GRASP:
                stopRobot();
                publishGrip(false);
                if ((now() - stamp_).seconds() > 0.50) {
                    if (traveled_fwd_ < 0.20) traveled_fwd_ = 0.20;
                    double scale = get_parameter("return_scale").as_double();
                    if (scale < 1.0) scale = 1.0;
                    double extra = get_parameter("return_extra").as_double();
                    if (extra < 0.0) extra = 0.0;
                    double back_vel = get_parameter("back_vel").as_double();
                    if (back_vel < 0.05) back_vel = 0.05;
                    return_goal_ = traveled_fwd_ * scale + extra;
                    return_time_ = return_goal_ / back_vel;
                    traveled_back_ = 0.0;
                    line_stamp_ = now();
                    back_start_ = now();
                    state_ = FOLLOW_BACK;
                    RCLCPP_INFO(get_logger(),
                        "DUAL marche arrière, aller %.2f m, cible %.2f m, durée %.1f s",
                        traveled_fwd_, return_goal_, return_time_);
                }
                break;
            case FOLLOW_BACK: {
                publishGrip(false);
                if (!follower_.ready()) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                        "Les 2 capteurs couleur ne sont pas prêts");
                    break;
                }
                if ((now() - back_start_).seconds() >= return_time_) {
                    state_ = DROP;
                    stamp_ = now();
                    stopRobot();
                    RCLCPP_INFO(get_logger(),
                        "Zone de dépôt (recul compté %.2f m)", traveled_back_);
                }
                break;
            }
            case DROP:
                stopRobot();
                publishGrip(true);
                if ((now() - stamp_).seconds() > 0.40) {
                    state_ = DONE;
                    RCLCPP_INFO(get_logger(), "Déposé. STOP.");
                }
                break;
            case DONE:
                stopRobot();
                publishGrip(!keep_grip_);
                break;
            default:
                break;
        }
    }

    void dcamCb(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        grasper_.updateSensor(msg);
        if (state_ == CALIB) {
            grasper_.accumulateCalibration();
            ++calib_count_;
            stopRobot();
            publishGrip(true);
            finishCalibIfReady();
            return;
        }
        if (mode_ == "challenge") return;
        if (mode_ == "detect" && state_ == DETECT_WAIT) runDetect();
        if (mode_ == "approach") runApproach();
    }

    void frontCb(const std_msgs::msg::UInt16MultiArray::SharedPtr msg)
    {
        follower_.updateFrontSensor(msg);
        onColor();
    }
    void backCb(const std_msgs::msg::UInt16MultiArray::SharedPtr msg)
    {
        follower_.updateBackSensor(msg);
        onColor();
    }
    void onColor()
    {
        if (state_ == FOLLOW_FWD) {
            driveDual(+1, get_parameter("line_vel").as_double(), true);
        } else if (state_ == FOLLOW_BACK) {
            driveDual(-1, get_parameter("back_vel").as_double(), false);
        }
    }
    void onTimer()
    {
        if (state_ == CALIB) return;
        if (mode_ == "challenge") {
            runChallenge();
            return;
        }
        if (mode_ == "approach" &&
            (state_ == GRASP || state_ == FOLLOW_BACK || state_ == DROP || state_ == DONE)) {
            runChallenge();
        }
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr grip_pub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr dcam_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr front_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr back_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    Grasper grasper_;
    LineFollower follower_;
    std::string mode_;

    enum State {
        CALIB, DETECT_WAIT, APPROACH, GRASP, CLEAR,
        FOLLOW_FWD, FOLLOW_BACK, DROP, DONE
    };
    State state_;
    int calib_count_;
    int lost_count_;
    bool grip_open_ = true;
    bool keep_grip_ = false;
    bool grasp_latched_ = false;
    double crawl_done_ = 0.0;
    int back_log_ = 0;
    float last_wz_ = 0.5f;
    rclcpp::Time stamp_;
    rclcpp::Time line_stamp_;
    rclcpp::Time approach_stamp_;
    rclcpp::Time back_start_;
    rclcpp::Time crawl_stamp_;
    double traveled_fwd_;
    double traveled_back_;
    double return_goal_;
    double return_time_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ObjectGraspingNode>();
    rclcpp::spin(node);
    node->stopRobot();
    rclcpp::shutdown();
    return 0;
}