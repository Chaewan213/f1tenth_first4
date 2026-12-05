// gap_core.hpp
// ROS 의존성이 없는 Follow the Gap 핵심 로직.
// 기반 코드(reactive_node.py)의 전처리·Bubble·최대 Gap·최원점 선택·속도 결정을
// 동일한 규칙으로 옮겼다. 차이점은 조향각 대신 "목표 방향(heading)"을 돌려준다는 것.
// 조향각 계산은 race_control/tracker가 담당한다.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace gap_planner
{

inline double deg2rad(double d) {return d * M_PI / 180.0;}

struct GapParams
{
  double field_of_view = deg2rad(180.0);   // 탐색에 쓰는 전방 시야 [rad]
  double max_range = 10.0;                 // 거리 상한 [m]
  int smoothing_window = 5;                // 이동평균 빔 개수
  double bubble_radius = 0.45;             // 최근접 장애물 주변 안전 반경 [m]
  double front_half_angle = deg2rad(5.0);  // 전방 대표거리 계산 범위 ±[rad]

  // 속도 상한 (기반 코드 determine_speed와 동일 규칙)
  double straight_speed = 1.5;
  double corner_speed = 1.0;
  double sharp_corner_speed = 0.5;
  double front_slowdown_distance = 2.5;
  double front_stop_distance = 0.7;
  double corner_angle = deg2rad(10.0);
  double sharp_corner_angle = deg2rad(20.0);

  // 통로(파이프 벽) 검출: 좌우 측면 창 안에 벽이 있으면 통로로 판단
  double side_window_min = deg2rad(60.0);
  double side_window_max = deg2rad(90.0);
  double corridor_side_max = 1.5;          // 이 거리 안에 벽이 있으면 "벽 있음" [m] (확인필요)

  // --- 튜닝 옵션 (기본값 = 기존 동작과 동일) ---
  // 최원점이 여러 빔에 걸쳐 평탄하면(예: max_range로 잘린 구간) 그 구간의 가운데를 고른다.
  // false면 기존처럼 가장 오른쪽(인덱스가 작은) 빔을 고른다.
  bool center_tiebreak = false;
  double tie_tolerance = 0.05;             // 최댓값과 이 거리 이내면 같은 값으로 본다 [m]
  // Disparity extender: 인접 빔 거리 차가 disparity_threshold보다 크면 모서리(박스 끝, 파이프 이음새)로 보고,
  // 먼 쪽 빔들에 가까운 거리를 extender_half_width 폭만큼 덮어쓴다. 박스 모서리 스침과 이음새 틈을 막는다.
  bool use_disparity_extender = false;
  double disparity_threshold = 0.3;        // [m]
  double extender_half_width = 0.25;       // 차폭/2 + 여유 [m]
  // 방향 연속성(히스테리시스): 0보다 크면 직전 목표 방향에서 멀어질수록 점수를 깎는다.
  // 점수 = 거리 - continuity_weight × |각도 차|. 좌우 통로를 번갈아 고르는 흔들림을 줄인다. [m/rad]
  double continuity_weight = 0.0;

  // --- 하이브리드: 깨끗한 통로는 Wall Following(양쪽 벽 중앙 추종), 통로 안에 물체가 있으면 Follow the Gap ---
  bool use_wall_follow = false;
  double wall_beam_angle = 45.0 * M_PI / 180.0;  // 두 빔 사이 각 θ: b=옆(±90°), a=옆에서 θ만큼 앞
  double wall_beam_window = 4.0 * M_PI / 180.0;  // 각 빔 주변 ±창에서 하위 20% 거리를 씀(이음새 틈의 먼 값 무시)
  double wall_max_dist = 1.5;                    // 옆 빔이 이보다 멀면 그쪽 벽 없음 [m]
  double corridor_half_width = 0.6;              // 한쪽 벽만 보일 때 목표 거리 [m] (확인필요: 통로 폭/2)
  double wf_blend_dist = 1.0;                    // 중앙으로 붙는 거리 [m]. 클수록 부드럽게 복귀
  double obs_check_dist = 1.2;                   // 통로 안 장애물 검사 거리(전방) [m]
  double obs_wall_margin = 0.15;                 // 벽에서 이만큼 안쪽부터 장애물로 봄 [m]
  int obs_min_points = 5;                        // 이 개수 이상 빔이 통로 안에 있으면 장애물
};

// ---------- 하이브리드(Wall Following) ----------
struct WallEstimate
{
  bool left_ok = false, right_ok = false;
  double beta = 0.0;     // 통로 진행 방향(차 기준, 왼쪽 +) [rad]
  double e = 0.0;        // 통로 중앙의 횡방향 위치(차 기준, 왼쪽 +) [m]
  double half = 0.0;     // 통로 반폭 추정 [m]
  bool ok() const {return left_ok || right_ok;}
};

// angle ± half_win 안의 유효 거리 중 하위 20% 값. 없으면 NaN.
// 이음새 틈으로 새는 빔은 실제 벽보다 멀게 읽히므로, 중앙값 대신 낮은 쪽 값을 써서 벽을 놓치지 않게 한다.
inline double beam_low(
  const std::vector<double> & scan, double angle, double half_win,
  double angle_min, double angle_inc, double max_range)
{
  const int n = static_cast<int>(scan.size());
  int s = static_cast<int>(std::ceil((angle - half_win - angle_min) / angle_inc));
  int e = static_cast<int>(std::floor((angle + half_win - angle_min) / angle_inc));
  s = std::max(s, 0); e = std::min(e, n - 1);
  std::vector<double> v;
  for (int i = s; i <= e; ++i) {
    const double r = scan[i];
    if (std::isfinite(r) && r > 0.0 && r <= max_range) {v.push_back(r);}
  }
  if (v.empty()) {return std::numeric_limits<double>::quiet_NaN();}
  const std::size_t k = v.size() / 5;
  std::nth_element(v.begin(), v.begin() + k, v.end());
  return v[k];
}

// 강의 Wall Following 식: b=옆 빔, a=옆에서 θ만큼 앞 빔.
// tanβ = (a cosθ - b)/(a sinθ), 벽까지 수직거리 D = b cosβ. side=+1 왼쪽, -1 오른쪽
inline bool side_wall(
  const std::vector<double> & scan, int side, double angle_min, double angle_inc,
  const GapParams & p, double & beta, double & dist)
{
  const double th = p.wall_beam_angle;
  const double b = beam_low(scan, side * M_PI / 2, p.wall_beam_window, angle_min, angle_inc, p.max_range);
  const double a = beam_low(scan, side * (M_PI / 2 - th), p.wall_beam_window, angle_min, angle_inc, p.max_range);
  if (!std::isfinite(a) || !std::isfinite(b) || b > p.wall_max_dist) {return false;}
  const double bb = std::atan2(a * std::cos(th) - b, a * std::sin(th));
  dist = b * std::cos(bb);
  beta = side * bb;
  return true;
}

inline WallEstimate estimate_walls(
  const std::vector<double> & scan, double angle_min, double angle_inc, const GapParams & p)
{
  WallEstimate w;
  double bl = 0, dl = 0, br = 0, dr = 0;
  w.left_ok = side_wall(scan, +1, angle_min, angle_inc, p, bl, dl);
  w.right_ok = side_wall(scan, -1, angle_min, angle_inc, p, br, dr);
  if (w.left_ok && w.right_ok) {
    w.beta = 0.5 * (bl + br); w.e = 0.5 * (dl - dr); w.half = 0.5 * (dl + dr);
  } else if (w.left_ok) {
    w.beta = bl; w.e = dl - p.corridor_half_width; w.half = p.corridor_half_width;
  } else if (w.right_ok) {
    w.beta = br; w.e = p.corridor_half_width - dr; w.half = p.corridor_half_width;
  }
  return w;
}

// 통로 중앙선을 따라가는 경로점. 횡오프셋은 wf_blend_dist에 걸쳐 서서히 반영
inline std::vector<std::pair<double, double>> wall_follow_path(
  const WallEstimate & w, double step, double max_len, double blend)
{
  std::vector<std::pair<double, double>> pts;
  const double cb = std::cos(w.beta), sb = std::sin(w.beta);
  for (double s = step; s <= max_len + 1e-9; s += step) {
    const double off = w.e * std::min(1.0, s / std::max(blend, 1e-3));
    pts.emplace_back(s * cb - off * sb, s * sb + off * cb);
  }
  return pts;
}

// 벽 모델 기준으로 통로 안쪽(벽에서 margin 이상 떨어진 곳), 전방 obs_check_dist 이내에 찍힌 빔 수
inline int obstacle_points_in_corridor(
  const std::vector<double> & scan, const WallEstimate & w,
  double angle_min, double angle_inc, const GapParams & p)
{
  const int n = static_cast<int>(scan.size());
  const double cb = std::cos(w.beta), sb = std::sin(w.beta);
  const double lim = w.half - p.obs_wall_margin;
  int cnt = 0;
  for (int i = 0; i < n; ++i) {
    const double a = angle_min + i * angle_inc;
    if (std::abs(a) > M_PI / 2) {continue;}
    const double r = scan[i];
    if (!std::isfinite(r) || r <= 0.0 || r > p.obs_check_dist + w.half + 0.5) {continue;}
    const double x = r * std::cos(a), y = r * std::sin(a);
    const double xc = x * cb + y * sb, yc = -x * sb + y * cb;  // 통로 좌표
    if (xc > 0.0 && xc < p.obs_check_dist && std::abs(yc - w.e) < lim) {++cnt;}
  }
  return cnt;
}

struct GapResult
{
  bool valid = false;
  double heading = 0.0;              // 목표 방향 [rad], 좌측 +
  double target_range = 0.0;         // 목표 빔의 거리 [m]
  double front_distance = 0.0;       // 정면 ±front_half_angle 중앙값 [m]
  double speed_limit = 0.0;          // [m/s]
  double corridor_confidence = 0.0;  // 0, 0.5, 1.0
  int gap_start = 0;
  int gap_end = 0;
  int best_index = 0;                // 원본 scan 기준 인덱스
  int fov_start = 0;                 // free_space[0]에 해당하는 원본 scan 인덱스
  std::vector<double> free_space;    // 전처리·extender·버블을 거친 뒤 플래너가 본 거리 (디버그용)
};

// NaN·inf 처리, [0, max_range] 제한, 'same' 이동평균 (numpy.convolve(mode='same')와 동일)
inline std::vector<double> preprocess(const std::vector<double> & ranges, const GapParams & p)
{
  std::vector<double> out(ranges.size());
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    double r = ranges[i];
    if (std::isnan(r)) {r = 0.0;} else if (std::isinf(r)) {r = (r > 0) ? p.max_range : 0.0;}
    out[i] = std::clamp(r, 0.0, p.max_range);
  }
  const int w = p.smoothing_window;
  if (w > 1 && static_cast<int>(out.size()) >= w) {
    const int n = static_cast<int>(out.size());
    const int offset = (w - 1) / 2;
    std::vector<double> sm(out.size(), 0.0);
    for (int i = 0; i < n; ++i) {
      double s = 0.0;
      for (int k = 0; k < w; ++k) {
        const int j = i + offset - k;
        if (j >= 0 && j < n) {s += out[j];}
      }
      sm[i] = s / w;
    }
    out.swap(sm);
  }
  return out;
}

// 0보다 큰 연속 구간 중 가장 긴 것. [start, end) 반환, 없으면 (0, 0). 동률이면 앞쪽.
inline std::pair<int, int> find_max_gap(const std::vector<double> & free_space)
{
  int best_s = 0, best_e = 0, cur_s = -1;
  const int n = static_cast<int>(free_space.size());
  for (int i = 0; i <= n; ++i) {
    const bool free_i = (i < n) && free_space[i] > 0.0;
    if (free_i && cur_s < 0) {cur_s = i;}
    if (!free_i && cur_s >= 0) {
      if (i - cur_s > best_e - best_s) {best_s = cur_s; best_e = i;}
      cur_s = -1;
    }
  }
  return {best_s, best_e};
}

// Gap 안에서 가장 먼 빔 (동률이면 앞쪽)
// 1e-9 허용오차: 이동평균 덧셈 순서 차이로 생기는 부동소수점 동률을 numpy.argmax와 같게 처리
inline int find_best_point(int s, int e, const std::vector<double> & ranges)
{
  if (e <= s) {return s;}
  int best = s;
  for (int i = s; i < e; ++i) {
    if (ranges[i] > ranges[best] + 1e-9) {best = i;}
  }
  return best;
}

// 최원점 주변에서 최댓값과 tol 이내로 이어지는 평탄 구간의 가운데 빔
inline int find_best_point_centered(int s, int e, const std::vector<double> & ranges, double tol)
{
  if (e <= s) {return s;}
  const int best = find_best_point(s, e, ranges);
  const double floor_v = ranges[best] - tol;
  int l = best, r = best;
  while (l - 1 >= s && ranges[l - 1] >= floor_v) {--l;}
  while (r + 1 < e && ranges[r + 1] >= floor_v) {++r;}
  return (l + r) / 2;
}

// Disparity extender. detect(평활화 전 거리)에서 인접 빔 거리 차를 보고, 결과는 out에 min으로 덮어쓴다.
// 평활화한 값으로 판단하면 단차가 여러 빔에 퍼져 빔당 차이가 임계값 아래로 내려가 모서리를 놓친다
// (smoothing_window를 키우거나 라이다 분해능이 촘촘할수록 심해짐). 0(무효) 빔이 낀 경계는 건너뛴다.
inline void extend_disparities(
  std::vector<double> & out, const std::vector<double> & detect, double angle_inc, const GapParams & p)
{
  const int n = static_cast<int>(std::min(out.size(), detect.size()));
  if (n < 2 || angle_inc <= 0.0) {return;}
  for (int i = 0; i + 1 < n; ++i) {
    const double a = detect[i], b = detect[i + 1];
    if (a <= 0.0 || b <= 0.0 || std::abs(a - b) < p.disparity_threshold) {continue;}
    const double near = std::min(a, b);
    const int cnt = static_cast<int>(std::ceil(std::atan2(p.extender_half_width, near) / angle_inc));
    if (a < b) {
      for (int j = i + 1; j <= std::min(n - 1, i + cnt); ++j) {out[j] = std::min(out[j], near);}
    } else {
      for (int j = std::max(0, i + 1 - cnt); j <= i; ++j) {out[j] = std::min(out[j], near);}
    }
  }
}

// 같은 배열에서 판단·덮어쓰기 (원본 기준으로 판단해 연쇄 확장 방지)
inline void extend_disparities(std::vector<double> & r, double angle_inc, const GapParams & p)
{
  const std::vector<double> src = r;
  extend_disparities(r, src, angle_inc, p);
}

inline double median_positive(const std::vector<double> & v)
{
  std::vector<double> pos;
  for (double x : v) {if (x > 0.0) {pos.push_back(x);}}
  if (pos.empty()) {return 0.0;}
  std::sort(pos.begin(), pos.end());
  const std::size_t m = pos.size() / 2;
  return (pos.size() % 2) ? pos[m] : 0.5 * (pos[m - 1] + pos[m]);
}

inline double determine_speed(double front_distance, double heading, const GapParams & p)
{
  const double a = std::abs(heading);
  if (front_distance < p.front_stop_distance) {return p.sharp_corner_speed;}
  if (front_distance < p.front_slowdown_distance || a > p.sharp_corner_angle) {
    return p.sharp_corner_speed;
  }
  if (a > p.corner_angle) {return p.corner_speed;}
  return p.straight_speed;
}

// 각도 [a0, a1] 에 해당하는 scan 인덱스 [s, e)
inline std::pair<int, int> angle_slice(
  double a0, double a1, double angle_min, double angle_inc, int n)
{
  int s = static_cast<int>(std::ceil((a0 - angle_min) / angle_inc));
  int e = static_cast<int>(std::floor((a1 - angle_min) / angle_inc)) + 1;
  s = std::clamp(s, 0, n);
  e = std::clamp(e, s, n);
  return {s, e};
}

inline double side_min_range(
  const std::vector<double> & scan, double a0, double a1,
  double angle_min, double angle_inc, const GapParams & p)
{
  auto [s, e] = angle_slice(a0, a1, angle_min, angle_inc, static_cast<int>(scan.size()));
  double m = std::numeric_limits<double>::infinity();
  for (int i = s; i < e; ++i) {
    const double r = scan[i];
    if (std::isfinite(r) && r > 0.0 && r <= p.max_range) {m = std::min(m, r);}
  }
  return m;
}

// 직전 방향과의 연속성을 반영한 최선 빔. [s, e) 안에서 free_space > 0인 빔만 본다.
inline int find_best_point_continuous(
  int s, int e, const std::vector<double> & ranges, double first_angle, double angle_inc,
  double prev_heading, double weight)
{
  int best = -1;
  double best_score = -std::numeric_limits<double>::infinity();
  for (int i = s; i < e; ++i) {
    if (ranges[i] <= 0.0) {continue;}
    const double a = first_angle + i * angle_inc;
    const double score = ranges[i] - weight * std::abs(a - prev_heading);
    if (score > best_score + 1e-9) {best_score = score; best = i;}
  }
  return best < 0 ? s : best;
}

// prev_heading: 직전 목표 방향 [rad]. NaN이면(첫 스캔) 연속성 항을 쓰지 않는다.
inline GapResult compute(
  const std::vector<double> & scan, double angle_min, double angle_max,
  double angle_inc, const GapParams & p,
  double prev_heading = std::numeric_limits<double>::quiet_NaN())
{
  GapResult res;
  const int n = static_cast<int>(scan.size());
  if (n == 0 || angle_inc <= 0.0) {return res;}

  // 1) 전방 FOV 선택
  const double half = p.field_of_view / 2.0;
  auto [si, ei] = angle_slice(
    std::max(angle_min, -half), std::min(angle_max, half), angle_min, angle_inc, n);
  std::vector<double> front(scan.begin() + si, scan.begin() + ei);
  std::vector<double> proc = preprocess(front, p);
  if (proc.empty()) {return res;}
  if (p.use_disparity_extender) {
    GapParams raw_p = p;
    raw_p.smoothing_window = 1;  // 단차 판단은 평활화 전 거리로
    extend_disparities(proc, preprocess(front, raw_p), angle_inc, p);
  }

  // 2) 최근접 장애물
  int closest = -1;
  double closest_d = std::numeric_limits<double>::infinity();
  for (int i = 0; i < static_cast<int>(proc.size()); ++i) {
    if (proc[i] > 0.0 && proc[i] < closest_d) {closest_d = proc[i]; closest = i;}
  }

  // 3) Bubble
  std::vector<double> free_space = proc;
  if (closest >= 0) {
    const double bubble_angle = std::atan2(p.bubble_radius, std::max(closest_d, 1e-3));
    const int r = static_cast<int>(std::ceil(bubble_angle / angle_inc));
    const int bs = std::max(0, closest - r);
    const int be = std::min(static_cast<int>(free_space.size()), closest + r + 1);
    for (int i = bs; i < be; ++i) {free_space[i] = 0.0;}
  }

  // 4) 최대 Gap과 목표점
  res.fov_start = si;
  res.free_space = free_space;
  auto [gs, ge] = find_max_gap(free_space);
  if (ge <= gs) {return res;}  // 주행 가능한 공간 없음
  const double first_angle = angle_min + si * angle_inc;  // free_space[0]의 각도
  int best;
  if (p.continuity_weight > 0.0 && std::isfinite(prev_heading)) {
    best = find_best_point_continuous(
      gs, ge, free_space, first_angle, angle_inc, prev_heading, p.continuity_weight);
  } else if (p.center_tiebreak) {
    best = find_best_point_centered(gs, ge, free_space, p.tie_tolerance);
  } else {
    best = find_best_point(gs, ge, free_space);
  }

  res.gap_start = si + gs;
  res.gap_end = si + ge;
  res.best_index = si + best;
  res.heading = angle_min + res.best_index * angle_inc;
  res.target_range = free_space[best];

  // 5) 정면 대표거리와 속도 상한
  auto [fs, fe] = angle_slice(-p.front_half_angle, p.front_half_angle, angle_min, angle_inc, n);
  std::vector<double> fr(scan.begin() + fs, scan.begin() + fe);
  res.front_distance = median_positive(preprocess(fr, p));
  res.speed_limit = determine_speed(res.front_distance, res.heading, p);

  // 6) 통로 검출 신뢰도 (좌우 각각 벽이 있으면 0.5씩)
  const double left = side_min_range(
    scan, p.side_window_min, p.side_window_max, angle_min, angle_inc, p);
  const double right = side_min_range(
    scan, -p.side_window_max, -p.side_window_min, angle_min, angle_inc, p);
  res.corridor_confidence =
    0.5 * (left < p.corridor_side_max ? 1.0 : 0.0) + 0.5 * (right < p.corridor_side_max ? 1.0 : 0.0);

  res.valid = true;
  return res;
}

// 목표 방향으로 일정 간격 경로점 생성 (차량 기준 x 전방, y 좌측)
inline std::vector<std::pair<double, double>> heading_path(
  double heading, double target_range, double step, double max_len, double min_len)
{
  const double len = std::max(min_len, std::min(max_len, target_range));
  std::vector<std::pair<double, double>> pts;
  for (double s = step; s < len + 1e-9; s += step) {
    pts.emplace_back(s * std::cos(heading), s * std::sin(heading));
  }
  if (pts.empty()) {pts.emplace_back(len * std::cos(heading), len * std::sin(heading));}
  return pts;
}

// 각도 저역통과 (wrap 안전)
inline double filter_heading(double prev, double cur, double alpha)
{
  const double d = std::atan2(std::sin(cur - prev), std::cos(cur - prev));
  return prev + alpha * d;
}

}  // namespace gap_planner
