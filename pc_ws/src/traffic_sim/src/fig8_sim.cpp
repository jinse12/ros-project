// fig8_sim : turtlesim을 대신하는 8자 교차로 시뮬레이터 (OpenCV 창)
//
//  ⑤ 도로·신호등 표시 : 8자 도로, 정지선, 신호등 A/B를 처음부터 그린다.
//                      /traffic_light 를 받아 신호등·정지선 색을 바꾼다.
//  ⑥ 차량 생성        : 파라미터(num_cars, start_index)로 car1 ~ carN 을 만든다.
//  ⑫ 차량 시뮬레이션  : turtlesim과 같은 토픽 규칙
//                        구독  /carN/cmd_vel  (geometry_msgs/Twist)
//                        발행  /carN/pose     (turtlesim/msg/Pose)
//                      → vehicle_node 는 수정 없이 그대로 사용한다.
//
//  좌표계도 turtlesim과 같다: 0 ~ 11, 왼쪽 아래가 원점, θ=0 이 오른쪽.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "turtlesim/msg/pose.hpp"
#include "traffic_sim/figure8_path.hpp"

using namespace std::chrono_literals;
using traffic_sim::Point;

namespace
{
constexpr double Y_TOP = 9.2;     // 화면에 보이는 세로 범위 (도로가 있는 부분만)
constexpr double Y_BOTTOM = 1.8;
constexpr int BAR = 64;           // 위쪽 정보 표시줄 높이(px)

const cv::Scalar COLORS[] = {
  {94, 197, 34}, {22, 115, 249}, {72, 29, 225}, {247, 85, 168}};   // BGR

cv::Scalar lamp_color(char c)
{
  if (c == 'R') {return {68, 68, 239};}
  if (c == 'Y') {return {21, 204, 250};}
  if (c == 'G') {return {94, 197, 34};}
  return {110, 110, 110};
}
}  // namespace

class Fig8Sim : public rclcpp::Node
{
  struct Car
  {
    std::string name;
    double x, y, th, v = 0.0, w = 0.0;
    std::string status = "GO";   // vehicle_node 가 알려 주는 상태 (GO/SIGNAL/GAP)
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub;
    int target = -1;   // 차량의 현재 목표점 인덱스
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr target_sub;
    rclcpp::Time last_cmd;
    rclcpp::Publisher<turtlesim::msg::Pose>::SharedPtr pose_pub;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub;
  };

public:
  Fig8Sim()
  : Node("fig8_sim")
  {
    const int num_cars = declare_parameter<int>("num_cars", 4);
    const auto starts = declare_parameter<std::vector<int64_t>>("start_index", {50, 150, 250, 350});
    scale_ = declare_parameter<double>("scale", 70.0);
    stop_offset_ = declare_parameter<int>("stop_offset", 18);   // 정지선: 교차점 몇 칸 앞
    show_window_ = declare_parameter<bool>("show_window", true);
    path_ = traffic_sim::make_figure8(declare_parameter<int>("path_points", 400));
    crossings_ = traffic_sim::crossings(path_);
    const int n = static_cast<int>(path_.size());

    // ⑥ 차량 생성
    cars_.resize(num_cars);
    for (int i = 0; i < num_cars; ++i) {
      Car & c = cars_[i];
      const int idx = static_cast<int>(starts.at(i % starts.size())) % n;
      const Point & p = path_[idx];
      const Point & q = path_[(idx + 1) % n];
      c.name = "car" + std::to_string(i + 1);
      c.x = p.x;
      c.y = p.y;
      c.th = std::atan2(q.y - p.y, q.x - p.x);
      c.last_cmd = now();
      c.pose_pub = create_publisher<turtlesim::msg::Pose>("/" + c.name + "/pose", 10);
      c.cmd_sub = create_subscription<geometry_msgs::msg::Twist>(
        "/" + c.name + "/cmd_vel", 10,
        [this, i](geometry_msgs::msg::Twist::SharedPtr m) {
          cars_[i].v = m->linear.x;
          cars_[i].w = m->angular.z;
          cars_[i].last_cmd = now();
        });
      c.status_sub = create_subscription<std_msgs::msg::String>(
        "/" + c.name + "/status", 10,
        [this, i](std_msgs::msg::String::SharedPtr m) {cars_[i].status = m->data;});
      c.target_sub = create_subscription<std_msgs::msg::Int32>(
        "/" + c.name + "/target", 10,
        [this, i](std_msgs::msg::Int32::SharedPtr m) {cars_[i].target = m->data;});
      RCLCPP_INFO(get_logger(), "%s 생성 (index %d)", c.name.c_str(), idx);
    }

    // 신호 상태 구독 (signal_node 가 transient_local 로 발행 → 늦게 켜도 마지막 신호를 받음)
    signal_sub_ = create_subscription<std_msgs::msg::String>(
      "/traffic_light", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::SharedPtr m) {
        signal_text_ = m->data;
        last_signal_ = now();
        // "A_GREEN,B_RED" → sig_['A']='G', sig_['B']='R'
        for (const char k : {'A', 'B'}) {
          const auto pos = m->data.find(std::string(1, k) + "_");
          if (pos != std::string::npos && pos + 2 < m->data.size()) {sig_[k - 'A'] = m->data[pos + 2];}
        }
      });

    if (show_window_) {cv::namedWindow("fig8_sim", cv::WINDOW_AUTOSIZE | cv::WINDOW_GUI_NORMAL);}
    timer_ = create_wall_timer(16ms, std::bind(&Fig8Sim::on_timer, this));
    RCLCPP_INFO(get_logger(), "fig8_sim 시작: 교차점 %zu곳, 차량 %d대", crossings_.size(), num_cars);
  }

private:
  // ⑫ 차량 시뮬레이션: turtlesim과 같은 방식 (명령이 1초 끊기면 정지)
  void on_timer()
  {
    const double dt = 0.016;
    const auto t = now();
    for (auto & c : cars_) {
      if ((t - c.last_cmd).seconds() > 1.0) {c.v = 0.0; c.w = 0.0;}
      c.th = std::atan2(std::sin(c.th + c.w * dt), std::cos(c.th + c.w * dt));
      c.x = std::clamp(c.x + c.v * std::cos(c.th) * dt, 0.0, 11.0);
      c.y = std::clamp(c.y + c.v * std::sin(c.th) * dt, 0.0, 11.0);

      turtlesim::msg::Pose p;
      p.x = c.x;
      p.y = c.y;
      p.theta = c.th;
      p.linear_velocity = c.v;
      p.angular_velocity = c.w;
      c.pose_pub->publish(p);
    }
    if (show_window_) {draw();}
  }

  cv::Point px(double x, double y) const
  {
    return {static_cast<int>(std::lround(x * scale_)),
      BAR + static_cast<int>(std::lround((Y_TOP - y) * scale_))};
  }

  // ⑤ 도로·신호등 표시
  void draw()
  {
    const int W = static_cast<int>(11.0 * scale_);
    const int H = BAR + static_cast<int>((Y_TOP - Y_BOTTOM) * scale_);
    cv::Mat img(H, W, CV_8UC3, cv::Scalar(52, 74, 46));   // 잔디
    const int n = static_cast<int>(path_.size());
    const bool connected = last_signal_.nanoseconds() > 0 && (now() - last_signal_).seconds() < 3.0;

    // 도로 + 가장자리 + 중앙 점선
    std::vector<cv::Point> pts;
    for (const auto & p : path_) {pts.push_back(px(p.x, p.y));}
    const int road = static_cast<int>(0.62 * scale_);
    cv::polylines(img, pts, true, cv::Scalar(235, 235, 235), road + 4, cv::LINE_AA);
    cv::polylines(img, pts, true, cv::Scalar(70, 70, 72), road, cv::LINE_AA);
    for (int i = 0; i < n; i += 8) {
      cv::line(img, pts[i], pts[(i + 4) % n], cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
    }

    // 정지선 + 신호등
    for (const auto & cr : crossings_) {
      const char s = connected ? sig_[cr.name - 'A'] : '?';
      const int si = (cr.index - stop_offset_ + n) % n;
      const Point & a = path_[(si - 1 + n) % n];
      const Point & b = path_[(si + 1) % n];
      const double dx = b.x - a.x, dy = b.y - a.y, len = std::hypot(dx, dy);
      const double nx = -dy / len, ny = dx / len;   // 진행 방향의 왼쪽
      const Point & p = path_[si];
      const double half = 0.31;
      cv::line(img, px(p.x + nx * half, p.y + ny * half), px(p.x - nx * half, p.y - ny * half),
        lamp_color(s), 6, cv::LINE_AA);

      // 신호등 몸체 (도로 바깥쪽)
      const cv::Point c = px(p.x + nx * 0.8, p.y + ny * 0.8);
      const int r = static_cast<int>(0.09 * scale_);
      cv::rectangle(img, {c.x - r - 5, c.y - 3 * r - 9}, {c.x + r + 5, c.y + 3 * r + 9},
        cv::Scalar(30, 30, 30), cv::FILLED, cv::LINE_AA);
      const char lamps[3] = {'R', 'Y', 'G'};
      for (int k = 0; k < 3; ++k) {
        const cv::Point lc{c.x, c.y + (k - 1) * (2 * r + 3)};
        cv::circle(img, lc, r, s == lamps[k] ? lamp_color(lamps[k]) : cv::Scalar(60, 60, 60),
          cv::FILLED, cv::LINE_AA);
      }
      cv::putText(img, std::string(1, cr.name), {c.x + r + 9, c.y + 7},
        cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
    }

    // 경로 추종 오버레이 (p 키): 경로 400점 + 차량별 목표점
    if (show_path_) {
      for (int i = 0; i < n; ++i) {cv::circle(img, pts[i], 2, cv::Scalar(255, 255, 0), cv::FILLED);}
      for (size_t i = 0; i < cars_.size(); ++i) {
        const auto & car = cars_[i];
        if (car.target < 0 || car.target >= n) {continue;}
        const cv::Point tp = pts[car.target];
        cv::line(img, px(car.x, car.y), tp, COLORS[i % 4], 2, cv::LINE_AA);
        cv::circle(img, tp, 7, COLORS[i % 4], cv::FILLED, cv::LINE_AA);
        cv::circle(img, tp, 7, cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
      }
    }

    // 차량
    for (size_t i = 0; i < cars_.size(); ++i) {
      const auto & car = cars_[i];
      const double L = 0.42, Wd = 0.26, ct = std::cos(car.th), st = std::sin(car.th);
      std::vector<cv::Point> body;
      for (const auto & [u, v] : std::vector<std::pair<double, double>>{
          {L / 2, Wd / 2}, {L / 2, -Wd / 2}, {-L / 2, -Wd / 2}, {-L / 2, Wd / 2}})
      {
        body.push_back(px(car.x + u * ct - v * st, car.y + u * st + v * ct));
      }
      cv::fillConvexPoly(img, body, COLORS[i % 4], cv::LINE_AA);
      cv::polylines(img, body, true, cv::Scalar(20, 20, 20), 1, cv::LINE_AA);
      cv::circle(img, px(car.x + 0.14 * ct, car.y + 0.14 * st), 4, cv::Scalar(255, 255, 255),
        cv::FILLED, cv::LINE_AA);   // 앞쪽 표시
      const cv::Point lp = px(car.x, car.y);
      cv::putText(img, car.name, {lp.x - 18, lp.y - 18}, cv::FONT_HERSHEY_SIMPLEX, 0.5,
        cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
      // 정지 이유 표시: 신호 때문에 서면 빨강, 앞차가 가까워서 서면 주황
      // 정지 판단이 걸려도 차는 목표점까지 감속하며 간다 → 실제로 거의 섰을 때만 표시
      if (car.status != "GO" && car.v < 0.4) {
        const bool sig = car.status == "SIGNAL";
        cv::putText(img, sig ? "STOP:SIGNAL" : "STOP:TOO CLOSE", {lp.x - 30, lp.y + 26},
          cv::FONT_HERSHEY_SIMPLEX, 0.45, sig ? cv::Scalar(90, 90, 255) : cv::Scalar(0, 165, 255), 2,
          cv::LINE_AA);
      }
    }

    // 위쪽 정보 표시줄
    cv::rectangle(img, {0, 0}, {W, BAR}, cv::Scalar(36, 30, 24), cv::FILLED);
    cv::putText(img, "fig8_sim", {14, 26}, cv::FONT_HERSHEY_SIMPLEX, 0.7,
      cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
    const std::string info = connected ? "/traffic_light : " + signal_text_ :
      "/traffic_light : waiting for signal_node...";
    cv::putText(img, info, {14, 52}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
      connected ? cv::Scalar(180, 230, 180) : cv::Scalar(120, 170, 250), 1, cv::LINE_AA);

    cv::putText(img, show_path_ ? "[p] path overlay ON" : "[p] path overlay OFF", {W - 190, 26},
      cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(200, 200, 200), 1, cv::LINE_AA);
    cv::imshow("fig8_sim", img);
    const int key = cv::waitKey(1);
    if (key == 'p' || key == 'P') {show_path_ = !show_path_;}
    if (key == 27) {rclcpp::shutdown();}   // ESC 로 종료
  }

  double scale_;
  int stop_offset_;
  bool show_window_;
  bool show_path_ = false;
  std::vector<Point> path_;
  std::vector<traffic_sim::Crossing> crossings_;
  std::vector<Car> cars_;
  char sig_[2] = {'?', '?'};
  std::string signal_text_;
  rclcpp::Time last_signal_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr signal_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Fig8Sim>());
  rclcpp::shutdown();
  cv::destroyAllWindows();
  return 0;
}
