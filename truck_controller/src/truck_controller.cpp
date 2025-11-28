#include "truck_controller.hpp"
#include <fstream>
#include <sstream>
#include <cmath>      // atan2, sqrt, isnan, M_PI 등
#include <limits>     // quiet_NaN, infinity
#include <algorithm>  // clamp, max, min
#include <stdexcept>
#include <string>
#include <array>
#include <chrono>

#include <unistd.h>   // getpid()를 위해 추가

TruckController::TruckController(int argu_id)
: Node("truck_controller_node_" + std::to_string(argu_id)),
  actor_id_(argu_id),
  now_steer_(0.0),
  now_brake_(0.0),
  now_throttle_(0.0),
  now_heading_(std::numeric_limits<double>::quiet_NaN()),
  current_yaw_(std::numeric_limits<double>::quiet_NaN()),
  cur_x_(std::numeric_limits<double>::quiet_NaN()),
  cur_y_(std::numeric_limits<double>::quiet_NaN()),
  cur_z_(std::numeric_limits<double>::quiet_NaN()),
  current_state_(ControllerState::INITIALIZING_HEADING),
  current_wp_idx_(0),
  prev_x_(std::numeric_limits<double>::quiet_NaN()),
  prev_y_(std::numeric_limits<double>::quiet_NaN()),
  start_x_(std::numeric_limits<double>::quiet_NaN()),
  start_y_(std::numeric_limits<double>::quiet_NaN()),
  prev_steer_(0.0),
  prev_velocity_(0.0),
  prev_error_(0.0),
  integral_(0.0),
  dt_(0.02),
  prev_velocity_error_(0.0),
  integral_velocity_error_(0.0),
  truck_positions_(),
  velocity_(0.0),
  control_timer_period_sec_(0.02)
{


  // --- 파라미터 선언 및 값 가져오기 ---
  this->declare_parameter<std::string>("csv_path", "");
  this->declare_parameter<double>("CURVE_LOOKAHEAD_DIST"); 
  this->declare_parameter<double>("STRAIGHT_LOOKAHEAD_DIST"); 

  this->declare_parameter<double>("ACC_SPEED");     
  this->declare_parameter<double>("SLOW_SPEED");     
  this->declare_parameter<double>("STABLE_SPEED");     

  this->declare_parameter<double>("WHEEL_BASE");    
  this->declare_parameter<double>("MIN_GAP");
  this->declare_parameter<double>("DESIRED_GAP");
  this->declare_parameter<double>("EMERGENCY_GAP");
  this->declare_parameter<double>("INIT_DIST");

  // 군집 주행 관련 파라미터 선언
  std::string csv_path;

  this->get_parameter("csv_path", csv_path);
  this->get_parameter("INIT_DIST", init_dist_);
  this->get_parameter("ACC_SPEED", acc_speed_);
  this->get_parameter("SLOW_SPEED", slow_speed_);
  this->get_parameter("STABLE_SPEED", stable_speed_);
  this->get_parameter("WHEEL_BASE", wheel_base_);
  this->get_parameter("MIN_GAP", min_gap_);
  this->get_parameter("DESIRED_GAP", desired_gap_);
  this->get_parameter("EMERGENCY_GAP", emergency_gap_);
  this->get_parameter("CURVE_LOOKAHEAD_DIST", curve_lookahead_dist_);
  this->get_parameter("STRAIGHT_LOOKAHEAD_DIST", straight_lookahead_dist_);




  // 웨이포인트 로드 (이 함수는 waypoints_ 멤버 변수를 ENU 좌표로 채운다고 가정)
  load_waypoints_0(csv_path);
  load_waypoints_1(csv_path);
  load_waypoints_2(csv_path);
  load_waypoints_3(csv_path);
  waypoints_ = _waypoints_0;
  
  lookahead_dist_ = straight_lookahead_dist_;
  formation_id_ = actor_id_;

  std::string ns = "/truck" + std::to_string(actor_id_);


  // ROS 통신 설정 (namespace 덕분에 /truck0/gnss 등으로 구독합니다)

  pub_vel_ = this->create_publisher<std_msgs::msg::Float64>(ns + "/velocity_control", 10);
  pub_steer_ = this->create_publisher<std_msgs::msg::Float32>(ns + "/steer_control", 10);
  pub_ENU_ = this->create_publisher<nav_msgs::msg::Odometry>(ns + "/ENU", 10 );


  // *changed


  pub_ready_ = this->create_publisher<std_msgs::msg::UInt32>(ns + "/control_ready", 10);

  // 자신의 위치 업데이트를 위한 구독
  sub_server_enu_ = this->create_subscription<geometry_msgs::msg::Point>(
    ns + "/server/enu", 10,
    std::bind(&TruckController::server_enu_callback, this, std::placeholders::_1));
  sub_current_velocity_ = this->create_subscription<std_msgs::msg::Float32>(
    ns + "/velocity", 10,
    std::bind(&TruckController::current_velocity_callback, this, std::placeholders::_1));
  sub_truck0_pos_ = this->create_subscription<geometry_msgs::msg::Point>(
    "/truck0/server/enu", 10,
    std::bind(&TruckController::truck0_pos_callback, this, std::placeholders::_1));
  sub_truck1_pos_ = this->create_subscription<geometry_msgs::msg::Point>(
    "/truck1/server/enu", 10,
    std::bind(&TruckController::truck1_pos_callback, this, std::placeholders::_1));
  sub_truck2_pos_ = this->create_subscription<geometry_msgs::msg::Point>(
    "/truck2/server/enu", 10,
    std::bind(&TruckController::truck2_pos_callback, this, std::placeholders::_1));

  // 모든 트럭의 위치 구독
  std::string truck0_topic = "/truck0/server/enu";


  // *changed


      
  // 현재 속도 구독 추가
  sub_heading_ = this->create_subscription<std_msgs::msg::Float32>(
      ns + "/heading", 10,
      std::bind(&TruckController::heading_callback, this, std::placeholders::_1));

  sub_frame_ = this->create_subscription<std_msgs::msg::UInt32>("/sim/frame_id", 10, std::bind(&TruckController::on_frame_tick, this, std::placeholders::_1));

  //control_timer_ = this->create_wall_timer(
   //   std::chrono::duration<double>(control_timer_period_sec_),
   //   std::bind(&TruckController::run_control_cycle, this));


  // set-scenario
  sub__scenario_flag_ = this->create_subscription<std_msgs::msg::Bool>("/_scenario_flag", 10, std::bind(&TruckController::_scenario_flag_callback, this, std::placeholders::_1));

  sub_steer_ = this->create_subscription<std_msgs::msg::Float32>("/cockpit_steer", 10, std::bind(&TruckController::steer_callback, this, std::placeholders::_1));
  sub_brake_ = this->create_subscription<std_msgs::msg::Float32>("/cockpit_brake", 10, std::bind(&TruckController::brake_callback, this, std::placeholders::_1));
  sub_throttle_ = this->create_subscription<std_msgs::msg::Float32>("/cockpit_throttle", 10, std::bind(&TruckController::throttle_callback, this, std::placeholders::_1));
  
} // 생성자 끝

void TruckController::current_velocity_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
    velocity_ = msg->data * 3.6;  // m/s를 km/h로 변환
}


void TruckController::steer_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
    now_steer_ = msg->data;
}

void TruckController::brake_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
    now_brake_ = msg->data;
}

void TruckController::throttle_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
    now_throttle_ = msg->data;
}

void TruckController::heading_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
    now_heading_ = msg->data;
}

void TruckController::on_frame_tick(const std_msgs::msg::UInt32::SharedPtr msg)
{
    uint32_t frame_id = msg->data;

    //로그로 프레임 확인
    RCLCPP_DEBUG(this->get_logger(), "Frame %u tick received", frame_id);

    // tick마다 제어 함수 1회 실행
    run_control_cycle();
}

void TruckController::run_control_cycle()
{
    if(formation_id_ == 0) {
        this->compute_manual();
    }
    else {
        this->compute_control();
        //std::cout<<"formation_id_ : "<<formation_id_<<std::endl;
    }
}

// ENU 위치 수신 콜백: 위치 업데이트 후 제어 함수 호출
void TruckController::server_enu_callback(const geometry_msgs::msg::Point::SharedPtr msg)
{
    if (!msg || std::isnan(msg->x) || std::isnan(msg->y) || std::isnan(msg->z)) {
        //RCLCPP_ERROR(this->get_logger(), "Received invalid ENU position data");
        return;
    }

    // 급격한 위치 변화 감지
    if (!std::isnan(cur_x_)) {  // 첫 데이터가 아닌 경우
        double dx = msg->x - cur_x_;
        double dy = msg->y - cur_y_;
        double dist = std::sqrt(dx*dx + dy*dy);

    }

    // 현재 위치 업데이트
    cur_x_ = msg->x;
    cur_y_ = msg->y;
    cur_z_ = msg->z;

    // 최초 콜백 시 시작 위치 기록 및 prev_pos 초기화
    if (std::isnan(start_x_)) {
        start_x_ = cur_x_;
        start_y_ = cur_y_;
        prev_x_ = cur_x_;
        prev_y_ = cur_y_;
       // RCLCPP_INFO(this->get_logger(), "Stored starting position: (%.2f, %.2f)", start_x_, start_y_);
    }

    // 제어 로직은 별도 타이머에서 50Hz로 실행됨
}

// 각 트럭의 위치 업데이트 콜백
void TruckController::truck0_pos_callback(const geometry_msgs::msg::Point::SharedPtr msg) {
    if (!msg || std::isnan(msg->x) || std::isnan(msg->y) || std::isnan(msg->z)) {
        //RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
         //   "Received invalid position data for truck0");
        return;
    }
    
    // 급격한 위치 변화 감지 (예: 100m 이상의 순간 이동)
    if (truck_positions_[0].x != 0.0) {  // 첫 데이터가 아닌 경우
        double dx = msg->x - truck_positions_[0].x;
        double dy = msg->y - truck_positions_[0].y;
        double dist = std::sqrt(dx*dx + dy*dy);
        if (dist > 100.0) {
           // RCLCPP_WARN(this->get_logger(), 
               // "Detected suspicious position jump for truck0: %.2f meters", dist);
            return;
        }
    }
    
    truck_positions_[0].x = msg->x;
    truck_positions_[0].y = msg->y;
    truck_positions_[0].z = msg->z;
}

void TruckController::truck1_pos_callback(const geometry_msgs::msg::Point::SharedPtr msg) {
    if (!msg || std::isnan(msg->x) || std::isnan(msg->y) || std::isnan(msg->z)) {
       // RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
          //  "Received invalid position data for truck1");
        return;
    }
    
    // 급격한 위치 변화 감지
    if (truck_positions_[1].x != 0.0) {
        double dx = msg->x - truck_positions_[1].x;
        double dy = msg->y - truck_positions_[1].y;
        double dist = std::sqrt(dx*dx + dy*dy);
        if (dist > 100.0) {
          //  RCLCPP_WARN(this->get_logger(), 
               // "Detected suspicious position jump for truck1: %.2f meters", dist);
            return;
        }
    }
    
    truck_positions_[1].x = msg->x;
    truck_positions_[1].y = msg->y;
    truck_positions_[1].z = msg->z;
}

void TruckController::truck2_pos_callback(const geometry_msgs::msg::Point::SharedPtr msg) {
    if (!msg || std::isnan(msg->x) || std::isnan(msg->y) || std::isnan(msg->z)) {
      //  RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
           // "Received invalid position data for truck2");
        return;
    }
    
    // 급격한 위치 변화 감지
    if (truck_positions_[2].x != 0.0) {
        double dx = msg->x - truck_positions_[2].x;
        double dy = msg->y - truck_positions_[2].y;
        double dist = std::sqrt(dx*dx + dy*dy);
        if (dist > 100.0) {
          //  RCLCPP_WARN(this->get_logger(), 
              //  "Detected suspicious position jump for truck2: %.2f meters", dist);
            return;
        }
    }
    
    truck_positions_[2].x = msg->x;
    truck_positions_[2].y = msg->y;
    truck_positions_[2].z = msg->z;
}

// set-scenario
void TruckController::_scenario_flag_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    
    if(msg->data == true)
    {
        _scenario_flag_ = msg->data;
        //std::cout<<"_scenario_flag_ : "<<_scenario_flag_<<std::endl;
    }
    else {_scenario_flag_ = false;}

}

void TruckController::compute_manual()
{
    // 명령 발행 (부호 확인!)
    if(std::isnan(cur_x_) || std::isnan(cur_y_) || std::isnan(cur_z_) || std::isnan(now_heading_))
    {
        std::cout << "cur_x_: " << cur_x_ << " cur_y_: " << cur_y_ << " cur_z_: " << cur_z_ << " now_heading_: " << now_heading_ << std::endl;
        return;
    }
    // === 상태 머신 ===
    if (current_state_ == ControllerState::INITIALIZING_HEADING)
    {
        if (!handle_initializing_heading_state()) {
            RCLCPP_INFO(this->get_logger(), "Not handle_initializing_heading_state");
            return; // 상태 처리 완료 또는 오류로 인한 종료
        }

    }

    std_msgs::msg::Float32 steer_msg;
    steer_msg.data = static_cast<float>(now_steer_ * -30); /* <<< 부호 확인! */
    pub_steer_->publish(steer_msg);

    // throttle_value 명령 발행
    std_msgs::msg::Float64 vel_msg;
    
    if(now_brake_ > 0.0) now_throttle_ = -1.0*now_brake_;
    vel_msg.data = now_throttle_ ;
    pub_vel_->publish(vel_msg);

    // Odometry 발행 및 로깅
    publish_odom(cur_x_, cur_y_, cur_z_, now_heading_);


}



void TruckController::load_waypoints_0(const std::string &csv_path)
{
    std::ifstream ifs(csv_path+"0.csv");
    if (!ifs.is_open()) 
    {
        //RCLCPP_ERROR(this->get_logger(), "Failed to open waypoint file: %s0.csv", csv_path.c_str());
        rclcpp::shutdown(); // 또는 다른 오류 처리 로직
        return;
    }

    _waypoints_0.clear(); // 기존 웨이포인트 비우기
    std::string line;
    std::getline(ifs, line); // 헤더 라인 스킵

    Waypoint wp;
    int line_count = 1;
    while (std::getline(ifs, line))
    {
        line_count++;
        std::istringstream ss(line);
        char comma; // 콤마 무시용

        // CSV 형식이 "x,y,z" 라고 가정 (쉼표로 구분)
        if (ss >> wp.x >> comma >> wp.y >> comma >> wp.z ) {
            _waypoints_0.push_back(wp);
        } 
        else 
        {
            //RCLCPP_WARN(this->get_logger(), "Failed to parse waypoint line %d: %s", line_count, line.c_str());
        }
    }
}

void TruckController::load_waypoints_1(const std::string &csv_path)
{
    std::ifstream ifs(csv_path+"1.csv");
    if (!ifs.is_open()) 
    {
        
        rclcpp::shutdown(); // 또는 다른 오류 처리 로직
        return;
    }

    _waypoints_1.clear(); // 기존 웨이포인트 비우기
    std::string line;
    std::getline(ifs, line); // 헤더 라인 스킵

    Waypoint wp;
    int line_count = 1;
    while (std::getline(ifs, line))
    {
        line_count++;
        std::istringstream ss(line);
        char comma; // 콤마 무시용

        // CSV 형식이 "x,y,z" 라고 가정 (쉼표로 구분)
        if (ss >> wp.x >> comma >> wp.y >> comma >> wp.z )
        {
            _waypoints_1.push_back(wp);
        } 
        else 
        {
            
        }
    }
}

void TruckController::load_waypoints_2(const std::string &csv_path)
{
    std::ifstream ifs(csv_path+"2.csv");
    if (!ifs.is_open()) 
    {
        
        rclcpp::shutdown(); // 또는 다른 오류 처리 로직
        return;
    }

    _waypoints_2.clear(); // 기존 웨이포인트 비우기
    std::string line;
    std::getline(ifs, line); // 헤더 라인 스킵

    Waypoint wp;
    int line_count = 1;
    while (std::getline(ifs, line))
    {
        line_count++;
        std::istringstream ss(line);
        char comma; // 콤마 무시용

        // CSV 형식이 "x,y,z" 라고 가정 (쉼표로 구분)
        if (ss >> wp.x >> comma >> wp.y >> comma >> wp.z )
        {
            _waypoints_2.push_back(wp);
        } 
        else 
        {
            
        }
    }
}

void TruckController::load_waypoints_3(const std::string &csv_path)
{
    std::ifstream ifs(csv_path+"3.csv");
    if (!ifs.is_open()) 
    {
        
        rclcpp::shutdown(); // 또는 다른 오류 처리 로직
        return;
    }

    _waypoints_3.clear(); // 기존 웨이포인트 비우기
    std::string line;
    std::getline(ifs, line); // 헤더 라인 스킵

    Waypoint wp;
    int line_count = 1;
    while (std::getline(ifs, line))
    {
        line_count++;
        std::istringstream ss(line);
        char comma; // 콤마 무시용

        // CSV 형식이 "x,y,z" 라고 가정 (쉼표로 구분)
        if (ss >> wp.x >> comma >> wp.y >> comma >> wp.z )
        {
            _waypoints_3.push_back(wp);
        } 
        else 
        {
            
        }
    }
}





// publish_odom 함수 구현 (기존과 동일)
void TruckController::publish_odom(double cur_x_, double cur_y_, double cur_z_, double yaw) {
    auto msg = nav_msgs::msg::Odometry();
    msg.header.stamp = this->now();
    msg.header.frame_id = "map"; // or "odom"
    msg.pose.pose.position.x = cur_x_;
    msg.pose.pose.position.y = cur_y_;
    msg.pose.pose.position.z = cur_z_;
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    msg.pose.pose.orientation = tf2::toMsg(q);
    pub_ENU_->publish(msg);
}



// 상태 기반 제어 로직
void TruckController::compute_control()
{
    if (std::isnan(cur_x_) || waypoints_.empty()) {
        //RCLCPP_WARN_ONCE(this->get_logger(), "Waiting for valid position or waypoints.");
        return;
    }
    RCLCPP_INFO(this->get_logger(), "compute_control");

    // === 상태 머신 ===
    if (current_state_ == ControllerState::INITIALIZING_HEADING)
    {
        if (!handle_initializing_heading_state()) {
            //RCLCPP_INFO(this->get_logger(), "Not handle_initializing_heading_state");
            return; // 상태 처리 완료 또는 오류로 인한 종료
        }
        // 상태가 RUNNING으로 변경되었으면 아래 로직 계속 진행
        //RCLCPP_INFO(this->get_logger(), "Switching state to RUNNING.");
    }

    // === RUNNING 상태 로직 ===
    if (current_state_ == ControllerState::RUNNING)
    {
        RCLCPP_INFO(this->get_logger(), "RUNNING state");
        // 헤딩 추정
        double heading = update_heading_from_movement();
        if (std::isnan(heading)) {
            //RCLCPP_INFO(this->get_logger(), "Not update_heading_from_movement");
            return;
        }

        // 가장 가까운 웨이포인트 찾기
        find_nearest_waypoint();
        

        // Lookahead point 찾기
        Point2D lookahead_point = find_lookahead_point(heading);

        // 조향각 계산
        double raw_steer = calculate_steering_angle(lookahead_point, heading);
        //RCLCPP_INFO(this->get_logger(), "Raw steer: %f", raw_steer);
        
        // 조향각 스무딩
        double smooth_factor = 0.8;
        double now_steer = smooth_factor * prev_steer_ + (1.0 - smooth_factor) * raw_steer;
        prev_steer_ = now_steer;

        // 조향각 deadband 적용
        float steer_value = static_cast<float>(now_steer * -30);
        steer_value = apply_steering_deadband(steer_value);
        //RCLCPP_INFO(this->get_logger(), "Steer value: %f", steer_value);
        // 속도 제어 계산
        double distance_to_leader = get_distance_to_leader();
        //RCLCPP_INFO(this->get_logger(), "Distance to leader: %f", distance_to_leader);
        double throttle_value = calculate_platoon_velocity(
            formation_id_, 
            distance_to_leader,
            velocity_, 
            steer_value
        );
        //RCLCPP_INFO(this->get_logger(), "Throttle value: %f", throttle_value);
        // 제어 명령 발행
        publish_running_control_commands(steer_value, throttle_value, heading);
    }
}

// INITIALIZING_HEADING 상태 처리
bool TruckController::handle_initializing_heading_state()
{
    // 시작 위치가 기록되었는지 확인
    if (std::isnan(start_x_)) {
        // 안전 명령 발행
        std_msgs::msg::Float32 steer_msg;
        steer_msg.data = 0.0f;
        pub_steer_->publish(steer_msg);
        std_msgs::msg::Float64 vel_msg; 
        vel_msg.data = 0.6; 
        pub_vel_->publish(vel_msg);
        //std::cout<<"not start_x"<<std::endl;
        return false;
    }

    // 시작점으로부터 실제 이동 거리 계산
    double dx_from_start = cur_x_ - start_x_;
    double dy_from_start = cur_y_ - start_y_;
    double dist_from_start = std::sqrt(dx_from_start * dx_from_start + dy_from_start * dy_from_start);

    // 목표 초기 이동 거리(init_dist_) 미만이면 계속 직진
    if (dist_from_start < init_dist_)
    {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                            "Driving straight for heading init (%.2f / %.2f m). Publishing vel=%.2f, steer=0.0",
                             dist_from_start, init_dist_, 0.6);

        std_msgs::msg::Float32 steer_msg;
        steer_msg.data = 0.0f;
        pub_steer_->publish(steer_msg);
        
        std_msgs::msg::Float64 vel_msg;
        vel_msg.data = 0.6;
        pub_vel_->publish(vel_msg);

        // Odometry 발행
        if (!std::isnan(current_yaw_)) { 
            publish_odom(cur_x_, cur_y_, cur_z_, current_yaw_); 
        }

        // 다음 계산 위해 이전 위치 업데이트
        prev_x_ = cur_x_;
        prev_y_ = cur_y_;
        return false; // 상태 유지
    } 
    else 
    {
        // 목표 거리 도달: RUNNING 상태로 전환
        if (std::isnan(current_yaw_)) {
            //RCLCPP_ERROR(this->get_logger(), "Initial yaw from constructor was NaN! Setting to 0.");
        }

        current_state_ = ControllerState::RUNNING;
        RCLCPP_INFO(this->get_logger(), "Switching state to RUNNING.");

        // 첫 RUNNING 계산을 위해 prev_pos 업데이트
        prev_x_ = cur_x_;
        prev_y_ = cur_y_;
        return true; // RUNNING 상태로 전환됨
    }
}

// 헤딩 추정 (이동량 기반)
double TruckController::update_heading_from_movement()
{
    if (!std::isnan(prev_x_) && !std::isnan(prev_y_)) 
    {
        double dx_move = cur_x_ - prev_x_;
        double dy_move = cur_y_ - prev_y_;
        double dist_moved_sq = dx_move * dx_move + dy_move * dy_move;

        if (dist_moved_sq > min_dist_threshold_sq)
        {
            current_yaw_ = std::atan2(dy_move, dx_move);
        }
    }

    // 다음 계산 위해 이전 위치 업데이트
    prev_x_ = cur_x_;
    prev_y_ = cur_y_;

    // 헤딩 유효성 확인
    if (std::isnan(current_yaw_)) {
        //RCLCPP_WARN_ONCE(this->get_logger(), "Current yaw is NaN in RUNNING state. Skipping control.");
        return std::numeric_limits<double>::quiet_NaN();
    }

    return current_yaw_;
}

// 가장 가까운 웨이포인트 찾기
void TruckController::find_nearest_waypoint()
{
    int max_iterations = 10;
    int iteration_count = 0;
    
    while(iteration_count < max_iterations)
    {
        if(current_wp_idx_ > (int)waypoints_.size() - 2)
        {
            current_wp_idx_ = 0;
        }

        // 간이 거리 탐색
        double temp_dx = waypoints_[current_wp_idx_].x - cur_x_;
        double temp_dy = waypoints_[current_wp_idx_].y - cur_y_;
        double temp_d2 = temp_dx * temp_dx + temp_dy * temp_dy;
        
        if(std::sqrt(temp_d2) > 200)
        {   
            current_wp_idx_ = (current_wp_idx_ + 100) % waypoints_.size();
            iteration_count++;
            continue;
        } 

        int window_pp = 10;
        int start_pp = std::max<int>(current_wp_idx_ - window_pp, 0); 
        int end_pp = std::min<int>(current_wp_idx_ + window_pp, (int)waypoints_.size() - 1);
        int nearest_idx_pp = current_wp_idx_;

        if (start_pp <= end_pp && start_pp < (int)waypoints_.size() && end_pp >= 0) 
        { 
            double min_d2_pp = std::numeric_limits<double>::infinity(); 
            for (int i = start_pp; i <= end_pp; ++i)
            { 
                double dx_wp = waypoints_[i].x - cur_x_;
                double dy_wp = waypoints_[i].y - cur_y_;
                double d2 = dx_wp * dx_wp + dy_wp * dy_wp;

                if (d2 < min_d2_pp)
                { 
                    min_d2_pp = d2; 
                    nearest_idx_pp = i;
                }
            } 

            if(std::sqrt(min_d2_pp) > dist_threshold_)
            {
                current_wp_idx_ = (current_wp_idx_ + 10) % waypoints_.size();
                iteration_count++;
                continue;
            }  
            else 
            {
                current_wp_idx_ = nearest_idx_pp;
                //RCLCPP_INFO(this->get_logger(), "Found nearest waypoint: %d", current_wp_idx_);
                break;
            }
        }
        iteration_count++;
    }

    if (iteration_count >= max_iterations) {
        RCLCPP_WARN(this->get_logger(), "Failed to find suitable waypoint after %d iterations", max_iterations);
        // 현재 위치에서 가장 가까운 웨이포인트를 찾아서 설정
        double min_dist = std::numeric_limits<double>::infinity();
        int closest_idx = 0;
        
        for (size_t i = 0; i < waypoints_.size(); ++i) {
            double dx = waypoints_[i].x - cur_x_;
            double dy = waypoints_[i].y - cur_y_;
            double dist = dx * dx + dy * dy;
            
            if (dist < min_dist) {
                min_dist = dist;
                closest_idx = i;
            }
        }
        current_wp_idx_ = closest_idx;
    }
}

// Lookahead point 찾기
Point2D TruckController::find_lookahead_point(double heading)
{
    Point2D lookahead_point = {0, 0};
    bool found_lookahead = false;
    double lookahead_dist_sq = lookahead_dist_ * lookahead_dist_;

    size_t search_idx = current_wp_idx_;

    for (size_t i = 0; i < waypoints_.size(); ++i) 
    {
        size_t p1_idx = search_idx;
        size_t p2_idx = (search_idx + 1) % waypoints_.size();
        Point2D p1 = {waypoints_[p1_idx].x, waypoints_[p1_idx].y};
        Point2D p2 = {waypoints_[p2_idx].x, waypoints_[p2_idx].y};
        Point2D segment_vec = {p2.x - p1.x, p2.y - p1.y};

        Point2D d_vec = {p1.x - cur_x_, p1.y - cur_y_};
        double a = segment_vec.x * segment_vec.x + segment_vec.y * segment_vec.y;
        double b = 2 * (d_vec.x * segment_vec.x + d_vec.y * segment_vec.y);
        double c = d_vec.x * d_vec.x + d_vec.y * d_vec.y - lookahead_dist_sq;
        double discriminant = b * b - 4 * a * c;

        if (discriminant >= 0 && a > 1e-9) {
            double sqrt_discriminant = std::sqrt(discriminant);
            double t1 = (-b - sqrt_discriminant) / (2 * a);
            double t2 = (-b + sqrt_discriminant) / (2 * a);

            double t_intersect = -1.0;
            
            if (t2 >= 0.0 && t2 <= 1.0) {
                t_intersect = t2;
            }
            else if (t1 >= 0.0 && t1 <= 1.0) {
                t_intersect = t1;
            }

            if (t_intersect >= 0.0) {
                lookahead_point.x = p1.x + t_intersect * segment_vec.x;
                lookahead_point.y = p1.y + t_intersect * segment_vec.y;
                found_lookahead = true;
                break;
            }
        }
        search_idx = p2_idx;
    }

    if (!found_lookahead) 
    {
        // 대체 로직 사용
        size_t next_idx_fb = (current_wp_idx_ + 1) % waypoints_.size();
        Point2D seg_start_fb = { waypoints_[current_wp_idx_].x, waypoints_[current_wp_idx_].y };
        Point2D seg_end_fb = { waypoints_[next_idx_fb].x, waypoints_[next_idx_fb].y };
        Point2D seg_dir_fb = { seg_end_fb.x - seg_start_fb.x, seg_end_fb.y - seg_start_fb.y };
        double seg_mag_fb = std::sqrt(seg_dir_fb.x * seg_dir_fb.x + seg_dir_fb.y * seg_dir_fb.y);
        if (seg_mag_fb > 1e-6)
        {
            seg_dir_fb.x /= seg_mag_fb; 
            seg_dir_fb.y /= seg_mag_fb;
        }
        else 
        {
            seg_dir_fb = { std::cos(heading), std::sin(heading) };
        }
        lookahead_point = { cur_x_ + lookahead_dist_ * seg_dir_fb.x, cur_y_ + lookahead_dist_ * seg_dir_fb.y };
    }

    //RCLCPP_INFO(this->get_logger(), "Found lookahead point: %f, %f", lookahead_point.x, lookahead_point.y);

    return lookahead_point;
}

// 조향각 계산 (Pure Pursuit 스타일)
double TruckController::calculate_steering_angle(const Point2D& lookahead_point, double heading)
{
    double dx_target = lookahead_point.x - cur_x_;
    double dy_target = lookahead_point.y - cur_y_;
    double path_angle = std::atan2(dy_target, dx_target);

    double alpha = path_angle - heading;

    // alpha 정규화 [-pi, pi]
    while (alpha > M_PI)   alpha -= 2 * M_PI;
    while (alpha < -M_PI)  alpha += 2 * M_PI;

    // 곡률 및 원시 조향각 계산
    double actual_lookahead_dist = std::sqrt(dx_target * dx_target + dy_target * dy_target);

    double kappa = 0.0;
    if (actual_lookahead_dist > 0.1) 
    {
        kappa = 2.0 * std::sin(alpha) / actual_lookahead_dist;

    }



    double raw_steer = std::atan(wheel_base_ * kappa);

    return raw_steer;
}

// 조향각 deadband 적용
float TruckController::apply_steering_deadband(float raw_steer)
{
    if(raw_steer < 0.02 && raw_steer > -0.02) {
        return 0.00f;
    }
    return raw_steer;
}

// RUNNING 상태 제어 명령 발행
void TruckController::publish_running_control_commands(float steer_value, double throttle_value, double heading)
{
    RCLCPP_INFO(this->get_logger(), "Publish running control commands: %f, %f, %f", steer_value, throttle_value, heading);
    std_msgs::msg::Float32 steer_msg;
    steer_msg.data = steer_value;
    pub_steer_->publish(steer_msg);

    std_msgs::msg::Float64 vel_msg;
    vel_msg.data = throttle_value;
    pub_vel_->publish(vel_msg);

    publish_odom(cur_x_, cur_y_, cur_z_, heading);
}

double TruckController::get_distance_to_leader() {
    if (formation_id_ == 0) {
        return std::numeric_limits<double>::infinity();  // 선두 차량은 무한대 거리 반환
    }

    // 선행 차량의 actor_id 찾기 (formation_id가 1 작은 차량)
    int leader_formation_id_actor_id = ( formation_id_ + 2  ) % 3;
    


    if (!std::isnan(truck_positions_[leader_formation_id_actor_id].x) && !std::isnan(truck_positions_[leader_formation_id_actor_id].y))
    {
        const auto& leader_pos = truck_positions_[leader_formation_id_actor_id];
        
        double dx = truck_positions_[leader_formation_id_actor_id].x - cur_x_;
        double dy = truck_positions_[leader_formation_id_actor_id].y - cur_y_;

        double distance_from_sensor = std::sqrt(dx*dx + dy*dy);
        double distance_to_leader = distance_from_sensor - TRUCK_LENGTH;

        return distance_to_leader;

    }

    
    // 선행 차량을 찾지 못하거나 위치가 유효하지 않은 경우
    return std::numeric_limits<double>::infinity();
}

double TruckController::calculate_platoon_velocity(
    int current_fid_, 
    double distance_to_leader_,
    double current_velocity_,
    double current_steering_) 
{

    // 2. 기준 속도 계산
    double ref_velocity = get_reference_velocity(current_fid_, distance_to_leader_);
    
    // 3. 조향각 기반 속도 조정
    double adjusted_velocity = adjust_velocity_for_steering(ref_velocity, current_steering_);

    // 4. PID 제어 (현재 속도는 m/s를 km/h로 변환)
    double pid_output = calculate_pid_output(
    current_velocity_,
    adjusted_velocity,
    1.0,    // kp
    0.1,    // ki
    0.2     // kd
    );

    // 4. PID 출력을 throttle 값으로 변환
    double throttle = normalize_control_output(pid_output);

  
    return throttle;
}


// 2. FID와 거리에 따른 기준 속도 계산 (km/h)
double TruckController::get_reference_velocity(int fid, double distance_to_leader) {
    std_msgs::msg::Float64 msg;
;
    if (fid == 0) {
        return stable_speed_;  
    } 
    
    if (std::isinf(distance_to_leader) || std::isnan(distance_to_leader)) {
        return stable_speed_;
    }
    
    if(distance_to_leader < emergency_gap_) 
    {   

        return -100.0;
    }

    if (distance_to_leader < min_gap_) 
    {

        return  slow_speed_;  
    } 
    else if (distance_to_leader < desired_gap_)  
    {

        return stable_speed_;  
    } 
    else 
    {   

        return acc_speed_;  
    }
}

// 3. 조향각에 따른 속도 감소
double TruckController::adjust_velocity_for_steering(double base_velocity, double steering) 
{
    std_msgs::msg::Float64 msg;
    double abs_steering = std::abs(steering);
    double adjusted_velocity = base_velocity;

    // 1️⃣ 비상정지 신호 유지
    if (base_velocity < -50.0) 
    {
        adjusted_velocity = -100.0;
        msg.data = adjusted_velocity;
        //pub_reference_velocity_->publish(msg);

        return adjusted_velocity;
    }

    // 2️⃣ Deadband(직선 또는 안정 구간) → 감속 적용 안 함


    // 3️⃣ 조향각 기반 감속
    if (abs_steering >= 0.15)
    {
        adjusted_velocity = base_velocity * 0.7;
        msg.data = adjusted_velocity;
        //pub_reference_velocity_->publish(msg);
        return adjusted_velocity;
    }
    else if (abs_steering >= 0.10)
    {
        adjusted_velocity = base_velocity * 0.8;
        msg.data = adjusted_velocity;
        //pub_reference_velocity_->publish(msg);
        return adjusted_velocity;
    }
    else if (abs_steering >= 0.05)
    {
        adjusted_velocity = base_velocity * 0.9;
        msg.data = adjusted_velocity;
        //pub_reference_velocity_->publish(msg);
        return adjusted_velocity;
    }
    else
    {
        adjusted_velocity = base_velocity;
        msg.data = adjusted_velocity;
        //pub_reference_velocity_->publish(msg);
        return adjusted_velocity;
    }
}

// 4. PID 제어
double TruckController::calculate_pid_output(double current_vel, double target_vel,
                                           double kp, double ki, double kd) {

    // emergency stop 신호인 경우 그대로 유지 (범위 확인으로 정밀도 문제 해결)
    if(target_vel < -50.0) {

        
        return -100.0;
    }

    double error = target_vel - current_vel;
    integral_ += error * dt_;
    
    // 적분항 제한
    const double integral_limit = 10.0;  // 적분항 제한
    integral_ = std::clamp(integral_, -integral_limit, integral_limit);
    
    double derivative = (error - prev_error_) / dt_;
    prev_error_ = error;
    
    // PID 출력 계산
    double output = kp * error + ki * integral_ + kd * derivative;
    if(output > 10.0) output = 10.0;
    if(output < -10.0) output = -10.0;

    return output;
}

// 5. 제어값 정규화 (-1 ~ 1)
double TruckController::normalize_control_output(double pid_output) {
    // emergency stop 신호인 경우 그대로 유지 (범위 확인으로 정밀도 문제 해결)
    if(pid_output < -50.0){

        
        return -100.0;
    
    }
    
    // -1.0 ~ 1.0 사이로 클리핑
    double clamped_output = std::clamp(pid_output, -1.0, 1.0);

    return clamped_output;
}

// 현재 위치 기준으로 가장 가까운 lane 인덱스 찾기 (최적화)
void TruckController::update_current_lane_idx()
{
    // 현재 위치가 유효한지 확인
    if (std::isnan(cur_x_) || std::isnan(cur_y_)) {
        return;
    }
    
    // 각 lane의 웨이포인트 벡터
    std::vector<std::vector<Waypoint>*> waypoint_vectors = {
        &_waypoints_0,
        &_waypoints_1,
        &_waypoints_2,
        &_waypoints_3
    };
    
    double min_dist_sq = std::numeric_limits<double>::infinity();
    int nearest_lane = 0;
    
    // current_wp_idx_를 기준으로 각 lane에서 가장 가까운 거리 찾기
    int window_size = 50;
    
    for (int lane_idx = 0; lane_idx < 4; ++lane_idx) {
        const auto& waypoints = *waypoint_vectors[lane_idx];
        
        if (waypoints.empty()) {
            continue;
        }
        
        // current_wp_idx_를 기준으로 검색 시작
        int start_idx = current_wp_idx_;
        if (start_idx >= static_cast<int>(waypoints.size())) {
            start_idx = start_idx % waypoints.size();
        }
        
        // 윈도우 내에서 가장 가까운 점 찾기
        int start_search = std::max(0, start_idx - window_size);
        int end_search = std::min(static_cast<int>(waypoints.size()) - 1, start_idx + window_size);
        
        double lane_min_dist_sq = std::numeric_limits<double>::infinity();
        
        for (int i = start_search; i <= end_search; ++i) {
            double dx = waypoints[i].x - cur_x_;
            double dy = waypoints[i].y - cur_y_;
            double dist_sq = dx * dx + dy * dy;
            
            if (dist_sq < lane_min_dist_sq) {
                lane_min_dist_sq = dist_sq;
            }
        }
        
        // 윈도우에서 찾지 못한 경우 전체 벡터에서 검색
        if (lane_min_dist_sq > 200.0 * 200.0) {
            lane_min_dist_sq = std::numeric_limits<double>::infinity();
            for (size_t i = 0; i < waypoints.size(); ++i) {
                double dx = waypoints[i].x - cur_x_;
                double dy = waypoints[i].y - cur_y_;
                double dist_sq = dx * dx + dy * dy;
                
                if (dist_sq < lane_min_dist_sq) {
                    lane_min_dist_sq = dist_sq;
                }
            }
        }
        
        // 가장 가까운 lane 업데이트
        if (lane_min_dist_sq < min_dist_sq) {
            min_dist_sq = lane_min_dist_sq;
            nearest_lane = lane_idx;
        }
    }
    
    current_lane_idx_ = nearest_lane;
}