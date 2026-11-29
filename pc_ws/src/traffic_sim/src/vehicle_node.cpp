// vehicle_node : 차량 1대 = 노드 1개
//
//  [11/30 구현]  ⑦ 목표점 생성 + ⑪ 경로 추종 제어(P 제어)
//  [12/2 추가]   ④ 신호 상태 수신, ⑧ 교차점 접근 판단, ⑨ 차간 거리 판단, ⑩ 주행·정지 결정
//               → can_move() 안에 판단을 넣으면 된다. 지금은 항상 true(계속 주행).
//
//  동작
//   - 미리 만든 8자 경로(path_)에서 목표점 인덱스(target_)를 매 주기 1칸씩 앞으로 옮긴다.
//   - 차량은 목표점을 향해 P 제어로 따라간다.
//       선속도 = kp_lin * 거리,  각속도 = kp_ang * 각도오차
//   - 정지 명령이면 목표점을 멈춘다 → 차량이 목표점에 다가가며 속도가 0이 되어 멈춘다.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "turtlesim/msg/pose.hpp"
#include "traffic_sim/figure8_path.hpp"

using namespace std::chrono_literals;

class VehicleNode : public rclcpp::Node
{
public:
  VehicleNode()
  : Node("vehicle_node")
  {
    car_ = declare_parameter<std::string>("car_name", "car1");
    kp_lin_ = declare_parameter<double>("kp_lin", 1.5);
    kp_ang_ = declare_parameter<double>("kp_ang", 6.0);
    max_lin_ = declare_parameter<double>("max_lin", 2.0);
    max_ang_ = declare_parameter<double>("max_ang", 6.0);
    lookahead_ = declare_parameter<int>("lookahead", 8);         // 목표점이 차량보다 앞선 칸 수
    max_lead_ = declare_parameter<double>("max_lead", 0.9);      // 목표점이 이만큼 멀어지면 기다림
    const int start = declare_parameter<int>("start_index", 0);
    const double rate = declare_parameter<double>("rate_hz", 20.0);

    path_ = traffic_sim::make_figure8(declare_parameter<int>("path_points", 400));
    n_ = static_cast<int>(path_.size());
    target_ = (start + lookahead_) % n_;

    pose_sub_ = create_subscription<turtlesim::msg::Pose>(
      "/" + car_ + "/pose", 10,
      [this](turtlesim::msg::Pose::SharedPtr msg) {pose_ = *msg; have_pose_ = true;});
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/" + car_ + "/cmd_vel", 10);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), std::bind(&VehicleNode::on_timer, this));

    RCLCPP_INFO(get_logger(), "%s 시작: 경로 %d점, 목표점 %d", car_.c_str(), n_, target_);
  }

private:
  // ⑩ 주행·정지 결정 (12/2에 신호·차간 거리 판단 추가 예정)
  bool can_move() const
  {
    return true;
  }

  void on_timer()
  {
    if (!have_pose_) {return;}   // 차량이 아직 생성되지 않음

    // ⑦ 목표점 생성: 주행 가능하고, 차량이 목표점을 잘 따라오고 있으면 1칸 전진
    const auto & tp = path_[target_];
    const double dist = std::hypot(tp.x - pose_.x, tp.y - pose_.y);
    if (can_move() && dist < max_lead_) {
      target_ = (target_ + 1) % n_;
    }

    // ⑪ 경로 추종 제어 (P 제어)
    const auto & t = path_[target_];
    const double dx = t.x - pose_.x, dy = t.y - pose_.y;
    const double d = std::hypot(dx, dy);
    const double err = std::atan2(std::sin(std::atan2(dy, dx) - pose_.theta),
      std::cos(std::atan2(dy, dx) - pose_.theta));   // -π ~ π

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = std::clamp(kp_lin_ * d, 0.0, max_lin_) * std::max(0.0, std::cos(err));
    cmd.angular.z = std::clamp(kp_ang_ * err, -max_ang_, max_ang_);
    cmd_pub_->publish(cmd);
  }

  std::string car_;
  double kp_lin_, kp_ang_, max_lin_, max_ang_, max_lead_;
  int lookahead_, n_, target_;
  std::vector<traffic_sim::Point> path_;

  turtlesim::msg::Pose pose_;
  bool have_pose_ = false;

  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VehicleNode>());
  rclcpp::shutdown();
  return 0;
}
