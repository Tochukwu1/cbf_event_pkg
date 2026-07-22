#include <chrono>
#include <memory>
#include <cmath>
#include <algorithm>
#include <fstream>
#include <filesystem>
#include <string>
#include <vector>
#include <limits>
#include <iomanip>  // Added for std::setprecision
#include <sstream>  // Added for std::stringstream

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <Eigen/Dense>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

// Custom messages for dynamic perception
#include "cbf_event_pkg/msg/obstacle.hpp"
#include "cbf_event_pkg/msg/obstacle_array.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

// Define a struct for managing multiple obstacles cleanly
struct Obstacle {
    Eigen::Vector2d center;
    double radius;
};

class MultiObstacleCBFNode : public rclcpp::Node
{
public:
    MultiObstacleCBFNode() : Node("multi_obstacle_cbf_node"), state_received_(false)
    {
        declare_all_parameters();
        load_parameters();
        
        // --- Dynamic CSV Filename Generation ---
        std::string log_dir = this->get_parameter("log_dir").as_string();
        bool is_baseline = this->get_parameter("is_baseline").as_bool();
        
        if (is_baseline) {
            base_log_path_ = log_dir + "sim_data_baseline.csv";
        } else {
            std::stringstream ss;
            ss << std::fixed << std::setprecision(2) << epsilon_;
            base_log_path_ = log_dir + "sim_data_eps_" + ss.str() + ".csv";
        }
        
        csv_file_.open(base_log_path_);
        if (csv_file_.is_open()) {
            csv_file_ << "time,x,y,theta,u_x,u_y,u_nom_x,u_nom_y,mode,min_h,max_r\n";
            RCLCPP_INFO(this->get_logger(), "Logging data to: %s", base_log_path_.c_str());
        } else {
            RCLCPP_ERROR(this->get_logger(), "Failed to open CSV for logging at: %s", base_log_path_.c_str());
        }
        
        // Publisher
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        
        // Subscribers
        state_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>("/pose_stamped", 10,
                            std::bind(&MultiObstacleCBFNode::state_callback, this, _1));

        obs_sub_ = this->create_subscription<cbf_event_pkg::msg::ObstacleArray>(
            "/detected_obstacles", 10, std::bind(&MultiObstacleCBFNode::obstacle_callback, this, _1));

        auto timer_period = std::chrono::milliseconds(timer_period_ms_);
        trigger_timer_ = this->create_wall_timer(timer_period, std::bind(&MultiObstacleCBFNode::trigger_loop, this));

        q_current_ = Eigen::Vector3d::Zero(); 
        u_held_ = Eigen::Vector2d::Zero();
        u_nom_ = Eigen::Vector2d::Zero();

        RCLCPP_INFO(this->get_logger(), "Dynamic Multi-Obstacle CBF Node Initialized. Awaiting state and perception data...");
    }

    ~MultiObstacleCBFNode() {
        if (csv_file_.is_open()) {
            csv_file_.close();
        }
        
        // Generate a companion CSV for the dynamic obstacles
        std::string obs_path = base_log_path_.substr(0, base_log_path_.find_last_of('.')) + "_obstacles.csv";
        std::ofstream obs_file(obs_path);
        if (obs_file.is_open()) {
            obs_file << "x,y,radius\n";
            for(const auto& obs : obstacles_) {
                obs_file << obs.center(0) << "," << obs.center(1) << "," << obs.radius << "\n";
            }
            obs_file.close();
            RCLCPP_INFO(this->get_logger(), "Saved dynamic obstacle map to: %s", obs_path.c_str());
        }
    }

private:
    enum class ControlMode { INIT, NOMINAL, CBF_ACTIVE, GOAL_REACHED };
    ControlMode current_mode_ = ControlMode::INIT;

    std::ofstream csv_file_; 
    std::string base_log_path_;

    std::string mode_to_string(ControlMode mode) {
        switch (mode) {
            case ControlMode::INIT: return "INIT";
            case ControlMode::NOMINAL: return "NOMINAL";
            case ControlMode::CBF_ACTIVE: return "CBF_ACTIVE";
            case ControlMode::GOAL_REACHED: return "GOAL_REACHED";
            default: return "UNKNOWN";
        }
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr state_sub_;
    rclcpp::Subscription<cbf_event_pkg::msg::ObstacleArray>::SharedPtr obs_sub_;
    rclcpp::TimerBase::SharedPtr trigger_timer_;

    bool state_received_;
    Eigen::Vector3d q_current_;
    Eigen::Vector2d u_held_;
    Eigen::Vector2d u_nom_;

    std::vector<Obstacle> obstacles_;

    Eigen::Vector2d goal_;

    double robot_radius_;
    double epsilon_; 
    double k_p_; 
    double max_v_; 
    double goal_tolerance_; 
    int timer_period_ms_; 

    double last_min_h_ = 0.0;
    double last_max_r_ = 0.0;

    void declare_all_parameters()
    {
        //
        this->declare_parameter<std::string>("log_dir", "/home/hen/tochi_ws/src/hybrid_cbf/data/");
        this->declare_parameter<bool>("is_baseline", false);
        
        this->declare_parameter("robot_radius", 0.18);
        this->declare_parameter("goal_x", 4.0);
        this->declare_parameter("goal_y", 0.0);
        this->declare_parameter("goal_tolerance", 0.05);
        this->declare_parameter("epsilon", 0.01);
        this->declare_parameter("k_p", 0.5);
        this->declare_parameter("max_v", 1.0);
        this->declare_parameter("timer_period_ms", 10);
    }

    void load_parameters()
    {
        robot_radius_ = this->get_parameter("robot_radius").as_double();
        goal_ = Eigen::Vector2d(
                this->get_parameter("goal_x").as_double(),
                this->get_parameter("goal_y").as_double()
        );
        goal_tolerance_ = this->get_parameter("goal_tolerance").as_double();
        epsilon_ = this->get_parameter("epsilon").as_double();
        k_p_ = this->get_parameter("k_p").as_double();
        max_v_ = this->get_parameter("max_v").as_double();
        timer_period_ms_ = this->get_parameter("timer_period_ms").as_int();
    }

    void obstacle_callback(const cbf_event_pkg::msg::ObstacleArray::SharedPtr msg)
    {
        if (!state_received_ || msg->obstacles.empty()) return; 

        double theta = q_current_(2);
        double cos_th = std::cos(theta);
        double sin_th = std::sin(theta);
        double rx = q_current_(0);
        double ry = q_current_(1);

        const double UPDATE_THRESHOLD = 0.15; 
        const double ASSOCIATION_GATE = 1.0;  

        if (obstacles_.empty()) {
            for (const auto& obs : msg->obstacles) {
                double global_x = rx + obs.x * cos_th - obs.y * sin_th;
                double global_y = ry + obs.x * sin_th + obs.y * cos_th;
                obstacles_.push_back({Eigen::Vector2d(global_x, global_y), obs.radius});
            }
            RCLCPP_INFO(this->get_logger(), "INITIAL LATCH: Obstacle(s) recorded in global frame.");
            return;
        }

        for (const auto& obs : msg->obstacles) {
            double global_x = rx + obs.x * cos_th - obs.y * sin_th;
            double global_y = ry + obs.x * sin_th + obs.y * cos_th;
            Eigen::Vector2d new_pos(global_x, global_y);

            bool is_new_obstacle = true;
            double min_dist = std::numeric_limits<double>::max();
            Obstacle* closest_obs = nullptr;

            for (auto& stored_obs : obstacles_) {
                double dist = (stored_obs.center - new_pos).norm();
                if (dist < min_dist) {
                    min_dist = dist;
                    closest_obs = &stored_obs;
                }
            }

            if (closest_obs != nullptr && min_dist < ASSOCIATION_GATE) {
                is_new_obstacle = false; 
                
                if (min_dist > UPDATE_THRESHOLD) {
                    closest_obs->center = new_pos;
                    closest_obs->radius = obs.radius;
                    RCLCPP_INFO(this->get_logger(), 
                        ">> OBSTACLE ESTIMATE UPDATED: Shifted by %.2f m based on closer sensor data.", min_dist);
                }
            }

            if (is_new_obstacle) {
                obstacles_.push_back({new_pos, obs.radius});
                RCLCPP_INFO(this->get_logger(), 
                    ">> NEW OBSTACLE LATCHED: [X: %.2f, Y: %.2f]", global_x, global_y);
            }
        }
    }

    void state_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        q_current_(0) = msg->pose.position.x;
        q_current_(1) = msg->pose.position.y;

        tf2::Quaternion q(
            msg->pose.orientation.x,
            msg->pose.orientation.y,
            msg->pose.orientation.z,
            msg->pose.orientation.w
        );

        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);

        q_current_(2) = std::remainder(yaw, 2.0 * M_PI);
        state_received_ = true; 
    }

    void trigger_loop()
    {
        if (!state_received_) return;

        Eigen::Vector2d p = q_current_.head<2>();
        double dist_to_goal = (p - goal_).norm();

        if (dist_to_goal < goal_tolerance_)
        {
            u_held_ = Eigen::Vector2d::Zero();
            publish_control(u_held_);
            
            if (current_mode_ != ControlMode::GOAL_REACHED) {
                RCLCPP_INFO(this->get_logger(), "=== GOAL REACHED! Idling. ===");
                current_mode_ = ControlMode::GOAL_REACHED;
            }
            log_to_csv(); 
            return;
        }

        u_nom_ = -k_p_ * (p - goal_);

        size_t n_obs = obstacles_.size();
        
        if (n_obs == 0) {
            u_held_ = u_nom_;
            
            double speed = u_held_.norm();
            if (speed > max_v_) {
                u_held_ = (u_held_ / speed) * max_v_;
            }
            
            if (current_mode_ == ControlMode::CBF_ACTIVE) {
                RCLCPP_INFO(this->get_logger(), ">> OBSTACLES CLEARED! Recovering to nominal trajectory.");
                current_mode_ = ControlMode::NOMINAL;
            } else if (current_mode_ == ControlMode::INIT) {
                current_mode_ = ControlMode::NOMINAL;
            }

            publish_control(u_held_);
            log_to_csv();
            return;
        }

        bool is_cbf_trigger = false;
        bool is_cbf_intervening = false;
        double min_h = std::numeric_limits<double>::max();
        double max_r = -std::numeric_limits<double>::max(); 

        Eigen::MatrixXd A(n_obs, 2);
        Eigen::VectorXd B(n_obs);

        for (size_t i = 0; i < n_obs; ++i) {
            double h = h_barrier(q_current_, obstacles_[i]);
            min_h = std::min(min_h, h);

            Eigen::RowVector2d Lgh_val = Lg_h(q_current_, obstacles_[i]);
            double b = -alpha_fun(h); 
            double b_tight = b + epsilon_;

            double r = b - Lgh_val.dot(u_held_); 
            max_r = std::max(max_r, r);

            if (r >= 0.0) is_cbf_trigger = true;

            A.row(i) = Lgh_val;
            B(i) = b_tight;

            if (Lgh_val.dot(u_nom_) < b_tight) {
                is_cbf_intervening = true;
            }
        }
        
        last_min_h_ = min_h;
        last_max_r_ = max_r;
        
        double update_thresh = std::min(0.05, 0.2 * dist_to_goal);
        double nom_error = (u_held_ - u_nom_).norm();

        bool is_startup = (u_held_.norm() < 0.01 && current_mode_ == ControlMode::INIT);
        bool is_nominal_update = (nom_error > update_thresh);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "\n TELEMETRY SNAPSHOT \n"
            " Mode      : %s\n"
            " Dist2Goal : %.3f m\n"
            " Min h     : %.3f (Collision if < 0)\n"
            " Max r     : %.3f (Triggers CBF if >= 0.000)\n"
            " Nom Error : %.3f (Triggers Update if > %.3f)\n"
            " u_held    : [%.3f, %.3f]",
            mode_to_string(current_mode_).c_str(), dist_to_goal, min_h, 
            max_r, nom_error, update_thresh, u_held_(0), u_held_(1));

        if (is_cbf_trigger || is_nominal_update || is_startup)
        {
            u_held_ = solve_cbf_qp_hildreth(u_nom_, A, B); 

            if (is_cbf_intervening)
            {
                if (current_mode_ != ControlMode::CBF_ACTIVE) {
                    RCLCPP_WARN(this->get_logger(), ">> SAFETY BOUNDARY REACHED! Executing Multi-Constraint Robust Jump Map.");
                    current_mode_ = ControlMode::CBF_ACTIVE;
                }
            }
            else
            {
                if (current_mode_ == ControlMode::CBF_ACTIVE) {
                    RCLCPP_INFO(this->get_logger(), ">> OBSTACLES CLEARED! Recovering to nominal trajectory.");
                    current_mode_ = ControlMode::NOMINAL;
                } else if (is_startup) {
                    RCLCPP_INFO(this->get_logger(), ">> SYSTEM STARTUP. Moving on nominal trajectory.");
                    current_mode_ = ControlMode::NOMINAL;
                }
            }

            double speed = u_held_.norm();
            if (speed > max_v_) {
                u_held_ = (u_held_ / speed) * max_v_;
            }
        }

        publish_control(u_held_);
        log_to_csv(); 
    }

    void publish_control(const Eigen::Vector2d& u_global)
    {
        double theta = q_current_(2); 

        double vx_local = u_global(0) * std::cos(theta) + u_global(1) * std::sin(theta);
        double vy_local = -u_global(0) * std::sin(theta) + u_global(1) * std::cos(theta);

        vx_local = std::clamp(vx_local, -max_v_, max_v_);
        vy_local = std::clamp(vy_local, -max_v_, max_v_);

        auto cmd = geometry_msgs::msg::Twist();
        cmd.linear.x = vx_local; 
        cmd.linear.y = vy_local; 
        cmd.angular.z = 0.0;
        cmd_pub_->publish(cmd);
    }

    void log_to_csv()
    {
        if (csv_file_.is_open()) {
            csv_file_ << this->now().seconds() << ","
                      << q_current_(0) << ","
                      << q_current_(1) << ","
                      << q_current_(2) << ","
                      << u_held_(0) << ","
                      << u_held_(1) << ","
                      << u_nom_(0) << ","
                      << u_nom_(1) << ","
                      << mode_to_string(current_mode_) << ","
                      << last_min_h_ << ","
                      << last_max_r_ << "\n";
        }
    }

    double h_barrier(const Eigen::Vector3d& q, const Obstacle& obs)
    {
        Eigen::Vector2d p = q.head<2>(); 
        double safe_radius = robot_radius_ + obs.radius + 0.05;
        return (p - obs.center).squaredNorm() - (safe_radius * safe_radius);
    }

    Eigen::RowVector2d Lg_h(const Eigen::Vector3d& q, const Obstacle& obs)
    {
        Eigen::Vector2d p = q.head<2>();
        Eigen::Vector2d diff = p - obs.center;
        return 2.0 * diff.transpose(); 
    }

    double alpha_fun(double h)
    {
        return 1.0 * h; 
    }

    Eigen::Vector2d solve_cbf_qp_hildreth(const Eigen::Vector2d& u_nom, const Eigen::MatrixXd& A, const Eigen::VectorXd& B)
    {
        int n_cons = A.rows();
        if (n_cons == 0) return u_nom;

        Eigen::MatrixXd H = A * A.transpose();
        H += 1e-6 * Eigen::MatrixXd::Identity(n_cons, n_cons); 
        
        Eigen::VectorXd C = A * u_nom - B;

        Eigen::VectorXd lambda = Eigen::VectorXd::Zero(n_cons);
        Eigen::VectorXd lambda_prev = lambda;

        int max_iter = 100;
        double tol = 1e-4;

        for (int iter = 0; iter < max_iter; ++iter) {
            for (int i = 0; i < n_cons; ++i) {
                double w = C(i);
                for (int j = 0; j < n_cons; ++j) {
                    if (i != j) {
                        w += H(i, j) * lambda(j);
                    }
                }
                lambda(i) = std::max(0.0, -w / H(i, i));
            }
            if ((lambda - lambda_prev).norm() < tol) {
                break;
            }
            lambda_prev = lambda;
        }

        return u_nom + A.transpose() * lambda;
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MultiObstacleCBFNode>());
    rclcpp::shutdown();
    return 0;
}