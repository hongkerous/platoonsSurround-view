#pragma once

#include <rclcpp/rclcpp.hpp>
#include <ros2_msg/msg/gnss.hpp>
#include <ros2_msg/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <GeographicLib/LocalCartesian.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <ros2_msg/msg/truck_command.hpp>

#include <vector>
#include <string>
#include <cmath>
#include <limits>
#include <array>

// 컨트롤러 상태 정의
enum class ControllerState {
    INITIALIZING_HEADING,
    RUNNING
};

struct Point2D { double x, y; };

struct Waypoint {
    double x, y, z;
};

struct Missionidx
{
    int start_idx;
    int finish_idx;   
};

class TruckController : public rclcpp::Node
{
public:
    TruckController(int argu_id);
    int actor_id_ = 99;

private:
    // 상수 정의

    const double max_steer_angle_rad = 0.7;
    const double min_dist_threshold_sq = 0.01 * 0.01;
    const double TRUCK_LENGTH = 16.8;
    const double TRUCK_WIDTH = 2.5;
    const double SENSOR_TO_FRONT = 4.0;
    const double SENSOR_TO_REAR = 12.0;
    const double dist_threshold_ = 5.0;


    
    
    // 멤버 변수

    // 위치 관련 변수
    double cur_x_, cur_y_, cur_z_;    // 현재 위치
    double now_steer_, now_brake_, now_throttle_, now_heading_; // 현재 조향각, 브레이크, 쓰로틀, 헤딩
    
    // 성능 측정 변수들
    long long loop_computation_time_us_;  // 반복문 연산 시간 (마이크로초)
    double loop_memory_usage_kb_;         // 반복문 메모리 사용량 (KB)

    double init_dist_;
    double acc_speed_;
    double slow_speed_;
    double stable_speed_;
    double wheel_base_;
    double min_gap_;
    double desired_gap_;
    double emergency_gap_;
    double curve_lookahead_dist_;
    double straight_lookahead_dist_;

    ControllerState current_state_;
    
    double prev_x_, prev_y_;          // 이전 위치
    double start_x_, start_y_;        // 시작 위치
    double current_yaw_;              // 현재 방향
    double prev_steer_;               // 이전 조향각
    double prev_velocity_;            // 이전 속도
    double prev_error_;               // PID 이전 오차
    double integral_;                 // PID 적분값
    double dt_;                       // PID 시간 간격
    double prev_velocity_error_;      // 속도 제어 이전 오차
    double integral_velocity_error_;  // 속도 제어 적분값

    double lookahead_dist_;
    int current_wp_idx_;
    int formation_id_;
    double velocity_;

    int current_lane_idx_ = 0;
    // 파라미터

    // 차선변경 관련 플래그 
    bool _scenario_flag_     = false;// set-scenario

    // 웨이포인트 관련
    std::vector<Waypoint> _waypoints_0;
    std::vector<Waypoint> waypoints_;
    std::vector<Waypoint> _waypoints_1;
    std::vector<Waypoint> _waypoints_2;
    std::vector<Waypoint> _waypoints_3;
    
    
    // Publishers
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_vel_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_steer_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_ENU_;
    rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr pub_ready_;
    
    // Subscribers
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr sub_server_enu_;
    rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr sub_frame_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub__scenario_flag_; //set-scenario
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_steer_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_brake_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_throttle_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_heading_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr sub_truck0_pos_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr sub_truck1_pos_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr sub_truck2_pos_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_current_velocity_;

    // 타이머 (주기적 제어용)
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr control_timer_;
    double control_timer_period_sec_;

    std::array<geometry_msgs::msg::Point, 3> truck_positions_;

    // Callback 함수들
    void server_enu_callback(const geometry_msgs::msg::Point::SharedPtr msg);
    void _scenario_flag_callback(const std_msgs::msg::Bool::SharedPtr msg);// set-scenario
    
    void current_velocity_callback(const std_msgs::msg::Float32::SharedPtr msg);
    void on_frame_tick(const std_msgs::msg::UInt32::SharedPtr msg);
    void run_control_cycle();

    // 유틸리티 함수들
    void compute_manual();
    void load_waypoints_0(const std::string &csv_path);
    void load_waypoints_1(const std::string &csv_path);
    void load_waypoints_2(const std::string &csv_path);
    void load_waypoints_3(const std::string &csv_path);
    void publish_odom(double cur_x_, double cur_y_, double cur_z_, double yaw);

    void steer_callback(const std_msgs::msg::Float32::SharedPtr msg);
    void brake_callback(const std_msgs::msg::Float32::SharedPtr msg);
    void throttle_callback(const std_msgs::msg::Float32::SharedPtr msg);
    void heading_callback(const std_msgs::msg::Float32::SharedPtr msg);

    void truck0_pos_callback(const geometry_msgs::msg::Point::SharedPtr msg);
    void truck1_pos_callback(const geometry_msgs::msg::Point::SharedPtr msg);
    void truck2_pos_callback(const geometry_msgs::msg::Point::SharedPtr msg);
    



    // compute_control 관련 함수들
    void compute_control();
    bool handle_initializing_heading_state();
    double update_heading_from_movement();
    void find_nearest_waypoint();
    Point2D find_lookahead_point(double heading);
    double calculate_steering_angle(const Point2D& lookahead_point, double heading);
    float apply_steering_deadband(float raw_steer);
    void publish_running_control_commands(float steer_value, double throttle_value, double heading);
    double get_distance_to_leader();
    double calculate_platoon_velocity(int current_fid_, double distance_to_leader_, double current_velocity_, double current_steering_);
    double get_reference_velocity(int fid, double distance_to_leader);
    double adjust_velocity_for_steering(double base_velocity, double abs_steering);
    double calculate_pid_output(double current_vel, double target_vel, double kp, double ki, double kd);
    double normalize_control_output(double pid_output);
    void update_current_lane_idx();

};