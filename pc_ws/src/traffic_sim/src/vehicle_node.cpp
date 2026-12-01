// vehicle_node : 차량 1대 = 노드 1개
//
//  [11/30 구현]  ⑦ 목표점 생성 + ⑪ 경로 추종 제어(P 제어)
//  [12/2 구현]   ④ 신호 상태 수신, ⑧ 교차점 접근 판단, ⑨ 차간 거리 판단, ⑩ 주행·정지 결정
//
//  동작
//   - 미리 만든 8자 경로(path_)에서 목표점 인덱스(target_)를 매 주기 1칸씩 앞으로 옮긴다.
//   - 차량은 목표점을 향해 P 제어로 따라간다.
//       선속도 = kp_lin * 거리,  각속도 = kp_ang * 각도오차
//   - 정지 명령이면 목표점을 멈춘다 → 차량이 목표점에 다가가며 속도가 0이 되어 멈춘다.
//
//  정지 판단 (can_move)
//   ④ /traffic_light 를 받아 신호 A/B의 현재 색을 기억한다.
//   ⑧ 교차점마다 정지선(교차점 stop_offset 칸 앞)이 있다.
//      목표점이 정지선에 닿으려 할 때, 그 교차점의 신호가 초록이 아니면 정지한다.
//      (정지선 위치는 fig8_sim이 그리는 선과 같은 stop_offset 을 쓴다.)
//   ⑨ 내 목표점과 앞차 사이의 경로 위 거리(칸 수)가 min_gap 보다 작으면 정지한다.
//      8자의 교차점에서 서로 다른 방향의 차를 앞차로 착각하지 않도록 직선 거리가 아니라
//      "경로 위 칸 수"로 잰다.
//   ⑩ 위 두 조건 중 하나라도 걸리면 정지, 아니면 주행.
//   신호가 없거나 signal_timeout 초 넘게 끊기면 안전하게 정지한다 (stop_without_signal=true).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "turtlesim/msg/pose.hpp"
#include "traffic_sim/figure8_path.hpp"

using namespace std::chrono_literals;

class VehicleNode : public rclcpp::Node
{
  enum class Hold {NONE, SIGNAL, GAP};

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

    speed_scale_ = declare_parameter<double>("speed_scale", 1.0);   // 차량별 속도 배율 (1.0 = 기본, 목표점이 가는 빠르기)
    num_cars_ = declare_parameter<int>("num_cars", 4);           // ⑨ 앞차 확인용: 전체 차량 수
    stop_offset_ = declare_parameter<int>("stop_offset", 18);    // ⑧ 정지선: 교차점 몇 칸 앞 (fig8_sim과 같게)
    min_gap_ = declare_parameter<int>("min_gap", 14);            // ⑨ 목표점이 앞차와 이 칸 수보다 가까우면 정지
    stop_margin_ = declare_parameter<int>("stop_margin", 6);     // ⑧ 차 앞부분이 선을 밟지 않게 선 앞 몇 칸에서 멈출지
    signal_timeout_ = declare_parameter<double>("signal_timeout", 3.0);
    stop_without_signal_ = declare_parameter<bool>("stop_without_signal", true);

    path_ = traffic_sim::make_figure8(declare_parameter<int>("path_points", 400));
    n_ = static_cast<int>(path_.size());
    target_ = (start + lookahead_) % n_;

    // ⑧ 교차점마다 정지선 인덱스 계산
    crossings_ = traffic_sim::crossings(path_);
    for (const auto & c : crossings_) {
      stops_.push_back(((c.index - stop_offset_ - stop_margin_) % n_ + n_) % n_);
    }

    // ⑥ 내 위치 (pose) 와 ⑨ 다른 차 위치
    idx_.assign(num_cars_ + 1, -1);   // 차량 번호 1~N 의 경로 위 위치 (아직 모르면 -1)
    for (int k = 1; k <= num_cars_; ++k) {
      const std::string name = "car" + std::to_string(k);
      if (name == car_) {
        my_no_ = k;
        pose_sub_ = create_subscription<turtlesim::msg::Pose>(
          "/" + name + "/pose", 10,
          [this](turtlesim::msg::Pose::SharedPtr msg) {
            pose_ = *msg;
            have_pose_ = true;
            idx_[my_no_] = locate(pose_.x, pose_.y, idx_[my_no_]);
          });
      } else {
        other_subs_.push_back(create_subscription<turtlesim::msg::Pose>(
          "/" + name + "/pose", 10,
          [this, k](turtlesim::msg::Pose::SharedPtr msg) {
            idx_[k] = locate(msg->x, msg->y, idx_[k]);
          }));
      }
    }

    // ④ 신호 상태 수신 (signal_node 와 같은 QoS: 늦게 켜도 마지막 신호를 받음)
    signal_sub_ = create_subscription<std_msgs::msg::String>(
      "/traffic_light", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::SharedPtr m) {
        last_signal_ = now();
        // "A_GREEN,B_RED" → sig_[0]='G', sig_[1]='R'
        for (const char k : {'A', 'B'}) {
          const auto pos = m->data.find(std::string(1, k) + "_");
          if (pos != std::string::npos && pos + 2 < m->data.size()) {sig_[k - 'A'] = m->data[pos + 2];}
        }
      });

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/" + car_ + "/cmd_vel", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/" + car_ + "/status", 10);   // 화면 표시용
    target_pub_ = create_publisher<std_msgs::msg::Int32>("/" + car_ + "/target", 10);    // 목표점 인덱스 (화면 표시용)
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), std::bind(&VehicleNode::on_timer, this));

    RCLCPP_INFO(get_logger(), "%s 시작: 경로 %d점, 목표점 %d, 교차점 %zu곳, 정지선 칸 앞 %d",
      car_.c_str(), n_, target_, crossings_.size(), stop_offset_);
  }

private:
  // 좌표 → 경로 위 가장 가까운 칸. 이전 위치(prev)를 알면 그 근처만 찾는다.
  // (교차점은 경로가 두 번 지나가므로, 전체에서 찾으면 엉뚱한 쪽으로 잡힐 수 있다.)
  int locate(double x, double y, int prev) const
  {
    int best = -1;
    double best_d = 1e9;
    auto check = [&](int i) {
        const double d = std::hypot(path_[i].x - x, path_[i].y - y);
        if (d < best_d) {best_d = d; best = i;}
      };
    if (prev < 0) {
      for (int i = 0; i < n_; ++i) {check(i);}
    } else {
      for (int off = -10; off <= 40; ++off) {check(((prev + off) % n_ + n_) % n_);}
    }
    return best;
  }

  // ④ 신호가 살아 있고 해당 신호등이 초록인가
  bool is_green(char name) const
  {
    const bool alive = last_signal_.nanoseconds() > 0 &&
      (now() - last_signal_).seconds() < signal_timeout_;
    if (!alive) {return !stop_without_signal_;}
    return sig_[name - 'A'] == 'G';
  }

  // ⑧ 목표점이 이번에 정지선에 닿을 수 있는 교차점이 있으면 그 교차점을 돌려준다
  //   speed_scale > 1 이면 목표점이 한 번에 2칸 이상 갈 수 있으므로, 갈 수 있는 칸을 모두 확인한다.
  //   (다음 1칸만 보면 정지 칸을 건너뛰어 신호를 보지 않고 지나갈 수 있다.)
  const traffic_sim::Crossing * approaching() const
  {
    const int reach = std::max(1, static_cast<int>(std::ceil(speed_scale_)));
    for (int s = 1; s <= reach; ++s) {
      const int next = (target_ + s) % n_;
      for (size_t i = 0; i < stops_.size(); ++i) {
        if (stops_[i] == next) {return &crossings_[i];}
      }
    }
    return nullptr;
  }

  // ⑨ 내 목표점에서 앞차까지의 경로 칸 수 (앞차가 없으면 n_)
  //   차는 목표점까지 가서 멈추므로, 차 위치가 아니라 목표점을 기준으로 재야 앞차와 겹치지 않는다.
  int front_gap() const
  {
    const int me = idx_[my_no_];
    int gap = n_;
    if (me < 0) {return gap;}
    const int lead = ((target_ - me) % n_ + n_) % n_;   // 목표점이 차보다 앞선 칸 수
    for (int k = 1; k <= num_cars_; ++k) {
      if (k == my_no_ || idx_[k] < 0) {continue;}
      const int d = ((idx_[k] - me) % n_ + n_) % n_;    // 앞차까지 (차 기준)
      if (d > 0) {gap = std::min(gap, d - lead);}
    }
    return gap;
  }

  // ⑩ 주행·정지 결정
  bool can_move()
  {
    Hold h = Hold::NONE;
    if (const auto * cr = approaching()) {
      if (!is_green(cr->name)) {h = Hold::SIGNAL; hold_name_ = cr->name;}
    }
    if (h == Hold::NONE && front_gap() < min_gap_) {h = Hold::GAP;}

    if (h != hold_) {   // 상태가 바뀔 때만 로그
      hold_ = h;
      if (h == Hold::SIGNAL) {
        RCLCPP_INFO(get_logger(), "%s 정지: 신호 %c 가 초록이 아님", car_.c_str(), hold_name_);
      } else if (h == Hold::GAP) {
        RCLCPP_INFO(get_logger(), "%s 정지: 앞차와 가까움 (%d칸)", car_.c_str(), front_gap());
      } else {
        RCLCPP_INFO(get_logger(), "%s 주행", car_.c_str());
      }
    }
    return h == Hold::NONE;
  }

  void on_timer()
  {
    if (!have_pose_) {return;}   // 차량이 아직 생성되지 않음

    // ⑦ 목표점 생성: 주행 가능하고, 차량이 목표점을 잘 따라오고 있으면 1칸 전진
    const auto & tp = path_[target_];
    const double dist = std::hypot(tp.x - pose_.x, tp.y - pose_.y);
    const bool go = can_move();
    std_msgs::msg::String st;
    st.data = hold_ == Hold::SIGNAL ? "SIGNAL" : hold_ == Hold::GAP ? "GAP" : "GO";
    status_pub_->publish(st);
    if (go && dist < max_lead_) {
      step_acc_ += speed_scale_;          // 배율만큼 모았다가 1 이상이면 그만큼 칸 전진
      const int steps = static_cast<int>(step_acc_);
      step_acc_ -= steps;
      target_ = (target_ + steps) % n_;
    }

    std_msgs::msg::Int32 tg;
    tg.data = target_;
    target_pub_->publish(tg);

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
  double speed_scale_ = 1.0, step_acc_ = 0.0;
  double kp_lin_, kp_ang_, max_lin_, max_ang_, max_lead_, signal_timeout_;
  int lookahead_, n_, target_, num_cars_, stop_offset_, min_gap_, stop_margin_, my_no_ = 0;
  bool stop_without_signal_;
  std::vector<traffic_sim::Point> path_;
  std::vector<traffic_sim::Crossing> crossings_;
  std::vector<int> stops_;   // 교차점별 정지선 인덱스
  std::vector<int> idx_;     // 차량 번호별 경로 위 위치

  char sig_[2] = {'?', '?'};
  rclcpp::Time last_signal_{0, 0, RCL_ROS_TIME};
  Hold hold_ = Hold::NONE;
  char hold_name_ = '?';

  turtlesim::msg::Pose pose_;
  bool have_pose_ = false;

  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
  std::vector<rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr> other_subs_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr signal_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr target_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VehicleNode>());
  rclcpp::shutdown();
  return 0;
}
