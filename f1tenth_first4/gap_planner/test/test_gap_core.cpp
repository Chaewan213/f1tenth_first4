// ROS 없이 g++만으로 빌드되는 gap_core 단위 테스트
#include <cmath>
#include <cstdio>
#include <vector>

#include "gap_planner/gap_core.hpp"

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); ++failures; } } while (0)

using namespace gap_planner;

int main()
{
  GapParams p;

  // preprocess: NaN->0, +inf->max, 음수->0, 이동평균(numpy same과 동일)
  {
    GapParams q; q.smoothing_window = 1;
    auto o = preprocess({NAN, INFINITY, -1.0, 3.0}, q);
    CHECK(o[0] == 0.0 && o[1] == 10.0 && o[2] == 0.0 && o[3] == 3.0);
    auto s = preprocess({5, 5, 5, 5, 5}, p);  // [3,4,5,4,3]
    CHECK(std::abs(s[0] - 3.0) < 1e-9 && std::abs(s[2] - 5.0) < 1e-9 && std::abs(s[4] - 3.0) < 1e-9);
  }
  // find_max_gap: [start, end), 동률이면 앞쪽
  {
    auto g = find_max_gap({0, 1, 1, 0, 1, 1, 1, 0});
    CHECK(g.first == 4 && g.second == 7);
    auto t = find_max_gap({1, 1, 0, 1, 1});
    CHECK(t.first == 0 && t.second == 2);
    auto z = find_max_gap({0, 0});
    CHECK(z.first == 0 && z.second == 0);
  }
  // 좁은 통로(좌우 벽 0.8m) + 정면 장애물이 오른쪽에 있을 때 왼쪽으로 향해야 함
  {
    const int n = 1081;
    const double amin = -3 * M_PI / 4, amax = 3 * M_PI / 4, inc = (amax - amin) / (n - 1);
    std::vector<double> scan(n);
    for (int i = 0; i < n; ++i) {
      const double th = amin + i * inc;
      double r = 10.0;
      if (std::abs(std::sin(th)) > 1e-6) {r = std::min(r, 0.8 / std::abs(std::sin(th)));}
      // 정면 우측 1.5m 지점에 장애물(폭 0.3m, y=-0.3~0)
      const double x = 1.5;
      if (std::cos(th) > 0) {
        const double y = x * std::tan(th);
        if (y > -0.3 && y < 0.0) {r = std::min(r, x / std::cos(th));}
      }
      scan[i] = r;
    }
    auto r = compute(scan, amin, amax, inc, p);
    CHECK(r.valid);
    CHECK(r.heading > 0.0);                    // 왼쪽(+)으로 피함
    CHECK(r.corridor_confidence == 1.0);       // 좌우 벽 모두 검출
    auto path = heading_path(r.heading, r.target_range, 0.25, 2.0, 0.5);
    CHECK(!path.empty() && path.back().second > 0.0);
  }
  // 벽이 없는 열린 공간: 통로 신뢰도 0
  {
    std::vector<double> scan(1081, 10.0);
    auto r = compute(scan, -3 * M_PI / 4, 3 * M_PI / 4, (1.5 * M_PI) / 1080, p);
    CHECK(r.valid && r.corridor_confidence == 0.0);
  }
  // 모든 빔이 0(무효): 갭 없음
  {
    std::vector<double> scan(100, 0.0);
    auto r = compute(scan, -M_PI / 2, M_PI / 2, M_PI / 99, p);
    CHECK(!r.valid);
  }
  // heading 필터: wrap 안전
  CHECK(std::abs(filter_heading(0.0, 1.0, 0.5) - 0.5) < 1e-9);

  // --- 튜닝 옵션 ---
  // 평탄한 최댓값 구간: 기본은 첫(오른쪽) 빔, center_tiebreak는 가운데 빔
  {
    std::vector<double> r = {1, 2, 5, 5, 5, 5, 5, 2};
    CHECK(find_best_point(0, 8, r) == 2);
    CHECK(find_best_point_centered(0, 8, r, 0.05) == 4);
  }
  // disparity extender: 가까운 쪽(1.0m) 값이 먼 쪽 빔으로 extender 폭만큼 번진다
  {
    GapParams q; q.extender_half_width = 0.25; q.disparity_threshold = 0.3;
    const double inc = 0.01;  // atan2(0.25, 1.0)/0.01 = 24.5 -> 25빔
    std::vector<double> r(60, 5.0);
    for (int i = 0; i < 10; ++i) {r[i] = 1.0;}  // 0~9: 장애물(1m), 10~: 먼 공간(5m)
    extend_disparities(r, inc, q);
    CHECK(r[10] == 1.0 && r[34] == 1.0);  // 10~34 덮어씀 (25빔)
    CHECK(r[35] == 5.0);
    // 0(무효) 빔 경계는 건너뜀
    std::vector<double> z = {0.0, 5.0, 5.0};
    extend_disparities(z, inc, q);
    CHECK(z[1] == 5.0);
  }
  // 좁은 틈(파이프 이음새): 벽 1m 사이 3빔짜리 10m 틈이 extender로 닫힌다
  {
    GapParams q;
    std::vector<double> r(40, 1.0);
    r[20] = r[21] = r[22] = 10.0;
    extend_disparities(r, 0.01, q);
    CHECK(r[20] == 1.0 && r[21] == 1.0 && r[22] == 1.0);
  }
  // 평활화로 단차가 퍼져도(빔당 차이 < 임계값) 평활화 전 값으로 판단하면 모서리를 잡는다
  {
    GapParams q; q.smoothing_window = 11; q.disparity_threshold = 0.3; q.max_range = 10.0;
    std::vector<double> raw(80, 3.0);
    for (int i = 0; i < 40; ++i) {raw[i] = 1.0;}      // 1m 박스 -> 3m 뒤쪽, 단차 2m
    std::vector<double> sm = preprocess(raw, q);         // 평활화 후 빔당 차이는 약 0.18m
    std::vector<double> only_sm = sm;
    extend_disparities(only_sm, 0.01, q);                // 평활화 값만 보면 못 잡음
    CHECK(only_sm[45] > 2.9);
    extend_disparities(sm, raw, 0.01, q);                // 평활화 전 값으로 판단
    CHECK(sm[45] <= 1.0 + 1e-9);
  }
  // 하이브리드: 폭 1.2m 직선 통로 중앙, 진행 방향과 평행 -> beta≈0, e≈0, 장애물 없음
  {
    const int n = 2501;
    const double amin = -150.0 * M_PI / 180.0, inc = 0.12 * M_PI / 180.0;
    std::vector<double> scan(n);
    for (int i = 0; i < n; ++i) {
      const double th = amin + i * inc;
      scan[i] = std::abs(std::sin(th)) > 1e-6 ? std::min(10.0, 0.6 / std::abs(std::sin(th))) : 10.0;
    }
    GapParams q;
    auto w = estimate_walls(scan, amin, inc, q);
    CHECK(w.left_ok && w.right_ok);
    CHECK(std::abs(w.beta) < 0.02 && std::abs(w.e) < 0.02 && std::abs(w.half - 0.6) < 0.02);
    CHECK(obstacle_points_in_corridor(scan, w, amin, inc, q) < q.obs_min_points);
    // 정면 1m에 폭 0.3m 박스를 놓으면 장애물로 잡힌다
    for (int i = 0; i < n; ++i) {
      const double th = amin + i * inc;
      if (std::cos(th) > 0 && std::abs(std::tan(th)) * 1.0 < 0.15) {scan[i] = std::min(scan[i], 1.0 / std::cos(th));}
    }
    CHECK(obstacle_points_in_corridor(scan, w, amin, inc, q) >= q.obs_min_points);
    // 중앙선 경로: 왼쪽 벽에 0.2m 붙어 있으면(e<0이 아니라 중앙이 오른쪽) 경로가 오른쪽으로 휜다
    WallEstimate off; off.left_ok = off.right_ok = true; off.beta = 0.0; off.e = -0.2; off.half = 0.6;
    auto pts = wall_follow_path(off, 0.25, 2.0, 1.0);
    CHECK(pts.size() == 8 && pts.back().second < -0.19 && pts.front().second > -0.06);
  }
  // 방향 연속성: 비슷한 거리의 두 후보 중 직전 방향에 가까운 쪽을 고른다
  {
    std::vector<double> r(21, 1.0);
    r[2] = 5.0;   // 오른쪽 후보
    r[18] = 5.1;  // 왼쪽 후보(조금 더 멂)
    const double a0 = -1.0, inc = 0.1;  // r[i]의 각도 = -1.0 + 0.1 i
    CHECK(find_best_point(0, 21, r) == 18);
    CHECK(find_best_point_continuous(0, 21, r, a0, inc, -0.8, 1.0) == 2);  // 직전이 오른쪽
    CHECK(find_best_point_continuous(0, 21, r, a0, inc, 0.8, 1.0) == 18);
  }
  // compute(): 옵션을 꺼 두면 기존 결과와 같다 (prev_heading을 넘겨도 continuity_weight=0이면 무시)
  {
    const int n = 1081;
    const double amin = -3 * M_PI / 4, amax = 3 * M_PI / 4, inc = (amax - amin) / (n - 1);
    std::vector<double> scan(n);
    for (int i = 0; i < n; ++i) {
      const double th = amin + i * inc;
      scan[i] = std::abs(std::sin(th)) > 1e-6 ? std::min(10.0, 0.6 / std::abs(std::sin(th))) : 10.0;
    }
    auto a = compute(scan, amin, amax, inc, p);
    auto b = compute(scan, amin, amax, inc, p, 0.3);
    CHECK(a.valid && b.valid && a.best_index == b.best_index);
    CHECK(!a.free_space.empty() && a.fov_start > 0);
  }

  std::printf(failures ? "gap_core: %d FAIL\n" : "gap_core: all passed\n", failures);
  return failures ? 1 : 0;
}
