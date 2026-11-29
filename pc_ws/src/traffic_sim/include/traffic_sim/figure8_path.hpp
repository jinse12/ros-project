// 8자(렘니스케이트) 경로를 미리 생성한다.
//  - 곡선: x = cx + a*cos t / (1 + sin^2 t),  y = cy + a*sin t*cos t / (1 + sin^2 t)
//  - 점 사이 거리가 모두 같도록(호 길이 기준) N개로 다시 나눈다.
//    → 목표점 인덱스를 1칸씩 넘기면 어느 구간에서나 같은 속도로 움직인다.
#pragma once

#include <cmath>
#include <vector>

namespace traffic_sim
{

struct Point
{
  double x;
  double y;
};

inline Point lemniscate(double t, double a, double cx, double cy)
{
  const double s = std::sin(t), c = std::cos(t), d = 1.0 + s * s;
  return {cx + a * c / d, cy + a * s * c / d};
}

inline std::vector<Point> make_figure8(int n = 400, double a = 4.5, double cx = 5.5, double cy = 5.5)
{
  // 1) 촘촘하게 계산
  const int dense = n * 20;
  std::vector<Point> p(dense + 1);
  std::vector<double> len(dense + 1, 0.0);
  for (int i = 0; i <= dense; ++i) {
    p[i] = lemniscate(2.0 * M_PI * i / dense, a, cx, cy);
    if (i > 0) {
      len[i] = len[i - 1] + std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
    }
  }
  // 2) 같은 거리 간격으로 n개 뽑기
  const double total = len[dense];
  std::vector<Point> out;
  out.reserve(n);
  int j = 0;
  for (int k = 0; k < n; ++k) {
    const double target = total * k / n;
    while (j < dense && len[j + 1] < target) {++j;}
    const double seg = len[j + 1] - len[j];
    const double r = seg > 0 ? (target - len[j]) / seg : 0.0;
    out.push_back({p[j].x + r * (p[j + 1].x - p[j].x), p[j].y + r * (p[j + 1].y - p[j].y)});
  }
  return out;
}

// 교차점(곡선 중심)을 지나는 두 인덱스. 12/2 신호 정지 구현에서 사용.
inline std::vector<int> crossing_indices(const std::vector<Point> & path, double cx = 5.5, double cy = 5.5)
{
  std::vector<int> idx;
  const int n = static_cast<int>(path.size());
  for (int i = 0; i < n; ++i) {
    const auto & a = path[(i - 1 + n) % n];
    const auto & b = path[i];
    const auto & c = path[(i + 1) % n];
    const double db = std::hypot(b.x - cx, b.y - cy);
    if (db <= std::hypot(a.x - cx, a.y - cy) && db < std::hypot(c.x - cx, c.y - cy) && db < 0.2) {
      idx.push_back(i);
    }
  }
  return idx;
}

// 교차점 정보: 인덱스 + 이름(A/B)
//  A = 교차점을 ↘ 방향(오른쪽 아래)으로 지나는 흐름, B = ↙ 방향(왼쪽 아래)으로 지나는 흐름
struct Crossing
{
  int index;
  char name;
};

inline std::vector<Crossing> crossings(const std::vector<Point> & path)
{
  std::vector<Crossing> out;
  const int n = static_cast<int>(path.size());
  for (int i : crossing_indices(path)) {
    const auto & p = path[(i - 1 + n) % n];
    const auto & q = path[(i + 1) % n];
    out.push_back({i, (q.x - p.x) < 0 ? 'B' : 'A'});
  }
  return out;
}

}  // namespace traffic_sim
