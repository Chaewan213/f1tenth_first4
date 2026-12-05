// gap_sim.cpp — ROS 없이 gap_planner + tracker + AEB를 타원 파이프 트랙에서 폐루프로 돌려 보는 간이 시뮬레이터.
// 실제 gap_core.hpp / tracker_core.hpp / safety_core.hpp를 그대로 include 하므로, 코드나 파라미터를 바꾸면 바로 비교된다.
//
// 빌드 (레포의 f1tenth_first4/ 폴더에서):
//   g++ -std=c++17 -O2 -Igap_planner/include -Irace_control/include tools/gap_sim.cpp -o /tmp/gap_sim
// 실행:
//   /tmp/gap_sim <통로폭m> <라이다x오프셋m> <시드수>                 예) /tmp/gap_sim 1.2 0.255 5
//   라이다 주기: SIM_LIDAR_HZ=10|20|30 (YDLIDAR TEA: 300°, 10 Hz 0.12° / 20 Hz 0.24° / 30 Hz 0.36°, 기본 10)
//   /tmp/gap_sim <통로폭m> <라이다x오프셋m> 1 <설정번호> <시나리오번호>  -> 0.2초마다 상태 출력(실패 원인 추적)
// 비교할 설정은 main()의 cfgs 목록을 고친다. 시나리오: 0 빈 트랙, 1 박스 4개, 2 +중앙 박스, 3 +파이프 이음새 틈.
//
// 주의: 트랙 치수(직선 6 m, 중심 반경 1.6 m), 박스 0.3 m, 이음새 틈 5 cm, 차체(휠베이스 0.33 m, 폭 0.30 m)는
// 가정값이다. 라이다는 YDLIDAR TEA 사양, 라이다 오프셋은 실측 25.5 cm를 넣어 돌렸다. 실측값으로 바꿔 쓸 것. 결과는 "어느 설정이 상대적으로 나은가"를 보는 용도이고,
// 절대 수치를 실차에 그대로 옮기는 용도가 아니다.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "gap_planner/gap_core.hpp"
#include "race_control/safety_core.hpp"
#include "race_control/tracker_core.hpp"

struct V2 {double x, y;};
struct Seg {V2 a, b;};

static double cross(V2 a, V2 b) {return a.x * b.y - a.y * b.x;}
static V2 sub(V2 a, V2 b) {return {a.x - b.x, a.y - b.y};}
static double dot(V2 a, V2 b) {return a.x * b.x + a.y * b.y;}

// ---------- track ----------
struct Track
{
  double Ls, Rc, W;  // straight length, centerline radius, corridor width
  double L() const {return 2 * Ls + 2 * M_PI * Rc;}
  // pose on centerline at arc length s (CCW). Returns point, heading.
  void pose(double s, V2 & p, double & h) const
  {
    s = std::fmod(std::fmod(s, L()) + L(), L());
    if (s < Ls) {p = {-Ls / 2 + s, -Rc}; h = 0; return;}
    s -= Ls;
    double arc = M_PI * Rc;
    if (s < arc) {double a = -M_PI / 2 + s / Rc; p = {Ls / 2 + Rc * std::cos(a), Rc * std::sin(a)}; h = a + M_PI / 2; return;}
    s -= arc;
    if (s < Ls) {p = {Ls / 2 - s, Rc}; h = M_PI; return;}
    s -= Ls;
    double a = M_PI / 2 + s / Rc; p = {-Ls / 2 + Rc * std::cos(a), Rc * std::sin(a)}; h = a + M_PI / 2;
  }
  V2 offset(double s, double d) const  // d>0 = left (toward inside for CCW)
  {
    V2 p; double h; pose(s, p, h);
    return {p.x - d * std::sin(h), p.y + d * std::cos(h)};
  }
};

struct World
{
  std::vector<Seg> segs;   // obstacles (walls + boxes)
};

static void add_wall(World & w, const Track & t, double d, double ds,
  const std::vector<std::pair<double, double>> & holes)
{
  int n = static_cast<int>(std::ceil(t.L() / ds));
  for (int i = 0; i < n; ++i) {
    double s0 = i * ds, s1 = (i + 1) * ds, sm = 0.5 * (s0 + s1);
    bool hole = false;
    for (auto & h : holes) {if (sm > h.first && sm < h.first + h.second) {hole = true;}}
    if (hole) {continue;}
    w.segs.push_back({t.offset(s0, d), t.offset(s1, d)});
  }
}

static void add_box(World & w, const Track & t, double s, double d, double len, double wid)
{
  V2 c = t.offset(s, d); V2 p; double h; t.pose(s, p, h);
  double ch = std::cos(h), sh = std::sin(h);
  auto P = [&](double u, double v) {return V2{c.x + u * ch - v * sh, c.y + u * sh + v * ch};};
  V2 q[4] = {P(-len / 2, -wid / 2), P(len / 2, -wid / 2), P(len / 2, wid / 2), P(-len / 2, wid / 2)};
  for (int i = 0; i < 4; ++i) {w.segs.push_back({q[i], q[(i + 1) % 4]});}
}

// ---------- geometry helpers ----------
static double ray_seg(V2 o, V2 d, const Seg & s)
{
  V2 e = sub(s.b, s.a);
  double den = cross(d, e);
  if (std::abs(den) < 1e-12) {return INFINITY;}
  V2 ao = sub(s.a, o);
  double t = cross(ao, e) / den, u = cross(ao, d) / den;
  if (t > 1e-6 && u >= 0 && u <= 1) {return t;}
  return INFINITY;
}
static double pt_seg(V2 p, const Seg & s)
{
  V2 e = sub(s.b, s.a); double l2 = dot(e, e);
  double u = l2 > 0 ? std::clamp(dot(sub(p, s.a), e) / l2, 0.0, 1.0) : 0.0;
  V2 q{s.a.x + u * e.x, s.a.y + u * e.y};
  return std::hypot(p.x - q.x, p.y - q.y);
}
static bool seg_x(const Seg & a, const Seg & b)
{
  V2 r = sub(a.b, a.a), s = sub(b.b, b.a);
  double den = cross(r, s);
  if (std::abs(den) < 1e-12) {return false;}
  V2 qp = sub(b.a, a.a);
  double t = cross(qp, s) / den, u = cross(qp, r) / den;
  return t >= 0 && t <= 1 && u >= 0 && u <= 1;
}
static double seg_seg(const Seg & a, const Seg & b)
{
  if (seg_x(a, b)) {return 0.0;}
  return std::min(std::min(pt_seg(a.a, b), pt_seg(a.b, b)), std::min(pt_seg(b.a, a), pt_seg(b.b, a)));
}

// ---------- config ----------
struct Cfg
{
  std::string name;
  gap_planner::GapParams gp;
  double heading_alpha = 0.7, path_step = 0.25, path_max = 2.0, path_min = 0.5;
  double la_k = 0.2, la_l0 = 0.4, la_min = 0.4, la_max = 1.5, v_max = 1.5;
  double snap_deg = 0.0;     // heading filter: jumps larger than this are not averaged (0 = off)
  bool comp_offset = false;  // add lidar x offset to path points (laser -> base_link)
  double ftg_hold = 0.5;     // hybrid: stay in FTG this long after the last obstacle [s]
};

static int g_lidar_hz = 10;

struct Result
{
  bool lap = false, crash = false, stall = false;
  double lap_time = 0, min_clear = 1e9;
  int aeb_events = 0, nogap = 0;
  double steer_rate_rms = 0;
  double wf_frac = 0;  // fraction of scans planned by wall following
};

static Result run(const Track & t, const World & w, const Cfg & c, unsigned seed, double noise,
  double dropout, double lidar_x, bool verbose = false)
{
  // lidar: YDLIDAR TEA 300 deg; resolution by scan rate (10 Hz 0.12 deg, 20 Hz 0.24 deg, 30 Hz 0.36 deg)
  const int HZ = g_lidar_hz;
  const double res = (HZ >= 30 ? 0.36 : HZ >= 20 ? 0.24 : 0.12) * M_PI / 180.0;
  const int NB = static_cast<int>(std::round(300.0 * M_PI / 180.0 / res)) + 1;
  const double amin = -150.0 * M_PI / 180.0, inc = res;
  const int scan_every = std::max(1, static_cast<int>(std::round(50.0 / HZ)));  // tracker 50 Hz
  const double amax = amin + (NB - 1) * inc;
  // car (ASSUMED): wheelbase 0.33, footprint x in [-0.08, 0.42], y in [-0.15, 0.15]
  const double WB = 0.33, maxst = 0.4189, maxrate = 3.0, a_lat = 3.0, a_brk = 3.0, stopm = 0.3;
  const double fx0 = -0.08, fx1 = 0.42, fy = 0.15;
  std::mt19937 rng(seed);
  std::normal_distribution<double> nz(0.0, noise);
  std::uniform_real_distribution<double> uni(0.0, 1.0);

  Result R;
  V2 p0; double h0; t.pose(0.3, p0, h0);
  double x = p0.x, y = p0.y, yaw = h0, v = 0, steer = 0, steer_cmd = 0, speed_cmd = 0;
  const double dt = 0.02;
  std::vector<race_control::Point2> plan; double plan_speed = 0, plan_free = 0; bool plan_ok = false;
  double heading_f = 0; bool has_prev = false;
  race_control::AebLatch latch(0.5);
  bool aeb_prev = false;
  double progress = 0, s_prev = 0.3, stall_t = 0, sr2 = 0; int nsr = 0;
  double ftg_until = -1.0; int nscan = 0, nwf = 0;
  // centerline lookup for progress
  const double cs = 0.02; const int NC = static_cast<int>(t.L() / cs);
  std::vector<V2> cl(NC); for (int i = 0; i < NC; ++i) {double hh; t.pose(i * cs, cl[i], hh);}
  int ci = static_cast<int>(0.3 / cs);

  for (int k = 0; k < static_cast<int>(130.0 / dt); ++k) {
    const double tnow = k * dt;
    if (k % scan_every == 0) {
      // ---- scan ----
      V2 o{x + lidar_x * std::cos(yaw), y + lidar_x * std::sin(yaw)};
      std::vector<double> sc(NB);
      for (int i = 0; i < NB; ++i) {
        double a = yaw + amin + i * inc; V2 d{std::cos(a), std::sin(a)};
        double r = INFINITY;
        for (auto & s : w.segs) {r = std::min(r, ray_seg(o, d, s));}
        if (std::isfinite(r)) {r += nz(rng);}
        if (r > 12.0) {r = INFINITY;}
        if (uni(rng) < dropout) {r = 0.0;}  // YDLidar-style invalid = 0
        sc[i] = r;
      }
      // ---- gap_planner node ----
      auto g = gap_planner::compute(sc, amin, amax, inc, c.gp, has_prev ? heading_f : NAN);
      plan.clear();
      bool wf = false;
      if (c.gp.use_wall_follow) {
        auto wl = gap_planner::estimate_walls(sc, amin, inc, c.gp);
        bool obs = !wl.ok() ||
          gap_planner::obstacle_points_in_corridor(sc, wl, amin, inc, c.gp) >= c.gp.obs_min_points;
        if (obs) {ftg_until = tnow + c.ftg_hold;}
        wf = wl.ok() && tnow >= ftg_until;
        ++nscan; if (wf) {++nwf;}
        if (wf) {
          auto pts = gap_planner::wall_follow_path(wl, c.path_step, c.path_max, c.gp.wf_blend_dist);
          for (auto & xy : pts) {plan.push_back({xy.first + (c.comp_offset ? lidar_x : 0.0), xy.second});}
          const auto & tp = pts.at(std::min<size_t>(2, pts.size() - 1));
          heading_f = std::atan2(tp.second, tp.first); has_prev = true;
          plan_ok = true;
          plan_speed = gap_planner::determine_speed(g.front_distance, heading_f, c.gp);
          plan_free = g.front_distance > 0 ? g.front_distance : c.path_max;
        }
      }
      if (wf) {}
      else if (!g.valid) {plan_ok = false; plan_speed = 0; ++R.nogap;}
      else {
        if (has_prev && c.snap_deg > 0 && std::abs(std::remainder(g.heading - heading_f, 2 * M_PI)) > c.snap_deg * M_PI / 180) {heading_f = g.heading;}
        else {heading_f = has_prev ? gap_planner::filter_heading(heading_f, g.heading, c.heading_alpha) : g.heading;}
        has_prev = true;
        for (auto & xy : gap_planner::heading_path(heading_f, g.target_range, c.path_step, c.path_max, c.path_min)) {
          plan.push_back({xy.first + (c.comp_offset ? lidar_x : 0.0), xy.second});
        }
        plan_ok = true; plan_speed = g.speed_limit; plan_free = g.target_range;
      }
      // ---- safety_filter AEB ----
      double ttc = race_control::min_ttc_straight(sc, amin, inc, v, 0.15 + 0.05, 5.0);
      bool a = latch.update(ttc < 0.4, tnow);
      if (a && !aeb_prev) {++R.aeb_events;}
      aeb_prev = a;
    }
    // ---- tracker (50 Hz) ----
    double out_speed = 0;
    if (plan_ok && !plan.empty()) {
      double ld = race_control::compute_lookahead(v, c.la_k, c.la_l0, c.la_min, c.la_max);
      auto r = race_control::pure_pursuit(plan, ld, WB, maxst);
      if (r.valid) {
        double prev = steer_cmd;
        steer_cmd = race_control::rate_limit(steer_cmd, r.steering, maxrate, dt);
        sr2 += std::pow((steer_cmd - prev) / dt, 2); ++nsr;
        double vt = race_control::compute_speed(r.curvature, plan_free, plan_speed, c.v_max, a_lat, a_brk, stopm);
        speed_cmd = race_control::accel_limit(speed_cmd, vt, 2.0, dt);
        out_speed = speed_cmd;
      } else {speed_cmd = 0;}
    } else {speed_cmd = 0;}
    if (latch.active()) {out_speed = 0;}
    // ---- vehicle ----
    double dv = out_speed - v;
    v += std::clamp(dv, -3.0 * dt, 2.0 * dt);
    steer = steer_cmd;
    x += v * std::cos(yaw) * dt; y += v * std::sin(yaw) * dt; yaw += v / WB * std::tan(steer) * dt;
    // ---- clearance ----
    double ch = std::cos(yaw), sh = std::sin(yaw);
    auto P = [&](double u, double vv) {return V2{x + u * ch - vv * sh, y + u * sh + vv * ch};};
    V2 q[4] = {P(fx0, -fy), P(fx1, -fy), P(fx1, fy), P(fx0, fy)};
    for (auto & s : w.segs) {
      if (pt_seg({x, y}, s) > 1.2) {continue;}
      for (int e = 0; e < 4; ++e) {R.min_clear = std::min(R.min_clear, seg_seg({q[e], q[(e + 1) % 4]}, s));}
    }
    if (verbose && k % 10 == 0) {std::printf("t=%5.2f x=%6.2f y=%6.2f yaw=%6.1f v=%4.2f hf=%6.1f st=%6.1f prog=%5.2f clr=%5.3f aeb=%d plan=%d\n", tnow, x, y, yaw*57.3, v, heading_f*57.3, steer*57.3, progress, R.min_clear, (int)latch.active(), (int)plan_ok);}
    if (R.min_clear <= 0.0) {R.crash = true; R.lap_time = tnow; break;}
    // ---- progress ----
    int best = ci; double bd = 1e9;
    for (int j = -60; j <= 60; ++j) {
      int id = ((ci + j) % NC + NC) % NC; double dd = std::hypot(cl[id].x - x, cl[id].y - y);
      if (dd < bd) {bd = dd; best = id;}
    }
    double sn = best * cs; double ds = sn - s_prev;
    if (ds < -t.L() / 2) {ds += t.L();} if (ds > t.L() / 2) {ds -= t.L();}
    progress += ds; s_prev = sn; ci = best;
    if (progress >= t.L()) {R.lap = true; R.lap_time = tnow; break;}
    stall_t = (v < 0.02) ? stall_t + dt : 0;
    if (stall_t > 4.0 && tnow > 2.0) {R.stall = true; R.lap_time = tnow; break;}
  }
  if (!R.lap && !R.crash && !R.stall) {R.lap_time = 130;}
  R.steer_rate_rms = nsr ? std::sqrt(sr2 / nsr) : 0;
  R.wf_frac = nscan ? static_cast<double>(nwf) / nscan : 0;
  if (verbose) {std::printf("  end x=%.2f y=%.2f progress=%.2f/%.2f\n", x, y, progress, t.L());}
  return R;
}

int main(int argc, char ** argv)
{
  // ASSUMED track: straights 6 m, centerline radius 1.6 m, corridor 1.2 m wide (확인필요: 실측)
  double W = argc > 1 ? std::atof(argv[1]) : 1.2;
  Track t{6.0, 1.6, W};

  // box_mode: 0 none, 1 four boxes leaving 0.75 m passages (1.2 m corridor), 2 adds a center box
  auto make_world = [&](int box_mode, bool holes) {
    World w;
    std::vector<std::pair<double, double>> hin, hout;
    if (holes) {  // 5 cm pipe joints every ~2 m on both walls
      for (double s = 1.0; s < t.L(); s += 2.1) {hout.push_back({s, 0.05}); hin.push_back({s + 1.0, 0.05});}
    }
    add_wall(w, t, W / 2, 0.05, hin);
    add_wall(w, t, -W / 2, 0.05, hout);
    const double off = W / 2 - 0.30;  // box 0.3 m spans off-0.15..off+0.15 (0.15 m gap to its wall)
    const double back = 6.0 + M_PI * 1.6;
    if (box_mode >= 1) {
      add_box(w, t, 3.0, off, 0.3, 0.3);           // straight, left
      add_box(w, t, 6.2, -off, 0.3, 0.3);          // curve entry, outer
      add_box(w, t, back + 2.5, -off, 0.3, 0.3);   // back straight, right
      add_box(w, t, back + 4.5, off, 0.3, 0.3);    // slalom 2 m later, left
    }
    if (box_mode >= 2) {add_box(w, t, 4.6, 0.0, 0.3, 0.3);}  // center box: two passages of (W-0.3)/2
    return w;
  };

  std::vector<Cfg> cfgs;
  Cfg base; base.name = "P0 current defaults"; base.comp_offset = false; cfgs.push_back(base);
  Cfg R0 = base; R0.name = "FTG-REC (ext.25+cont1+off)"; R0.gp.center_tiebreak = true; R0.gp.use_disparity_extender = true;
  R0.gp.extender_half_width = 0.25; R0.gp.continuity_weight = 1.0; R0.comp_offset = true; cfgs.push_back(R0);
  Cfg R1 = R0; R1.name = "FTG-REC smooth11"; R1.gp.smoothing_window = 11; cfgs.push_back(R1);
  Cfg H = R0; H.name = "HYB WF+FTG"; H.gp.use_wall_follow = true; H.gp.corridor_half_width = W / 2; cfgs.push_back(H);
  Cfg H2 = H; H2.name = "HYB obs1.6"; H2.gp.obs_check_dist = 1.6; cfgs.push_back(H2);
  Cfg H3 = H; H3.name = "HYB hold1.0"; H3.ftg_hold = 1.0; cfgs.push_back(H3);
  Cfg WF = H; WF.name = "WF only (never switch)"; WF.gp.obs_min_points = 1000000; cfgs.push_back(WF);

  struct Sc {std::string name; int boxes; bool holes;};
  std::vector<Sc> scs = {{"T0 empty", 0, false}, {"T1 4 boxes", 1, false}, {"T2 T1+center box", 2, false}, {"T3 T2+pipe joints", 2, true}};
  double lidar_x = argc > 2 ? std::atof(argv[2]) : 0.0;
  if (const char * hz = std::getenv("SIM_LIDAR_HZ")) {g_lidar_hz = std::atoi(hz);}
  if (argc > 4) {  // trace mode: argv[4]=config index, argv[5]=scenario index
    int ci = std::atoi(argv[4]), si = argc > 5 ? std::atoi(argv[5]) : 0;
    World w = make_world(scs[si].boxes, scs[si].holes);
    auto r = run(t, w, cfgs[ci], 1000, 0.01, 0.01, lidar_x, true);
    std::printf("lap=%d crash=%d stall=%d t=%.1f minclear=%.3f\n", r.lap, r.crash, r.stall, r.lap_time, r.min_clear);
    return 0;
  }
  int seeds = argc > 3 ? std::atoi(argv[3]) : 5;
  std::printf("track: straights %.1f m, Rc %.1f m, width %.2f m, lap %.1f m, lidar_x %.3f, lidar %d Hz, seeds %d\n",
    t.Ls, t.Rc, W, t.L(), lidar_x, g_lidar_hz, seeds);
  for (auto & sc : scs) {
    World w = make_world(sc.boxes, sc.holes);
    std::printf("\n== %s ==\n%-31s %5s %5s %5s %8s %9s %6s %7s\n", sc.name.c_str(), "config", "lap", "crash", "stall", "laptime", "minclear", "aeb", "strRMS");
    std::printf("%-31s %s\n", "", "(+ wf%: share of scans planned by wall following)");
    for (auto & c : cfgs) {
      int laps = 0, crashes = 0, stalls = 0, aeb = 0; double lt = 0, mc = 1e9, srr = 0, wff = 0;
      for (int sd = 0; sd < seeds; ++sd) {
        auto r = run(t, w, c, 1000 + sd, 0.01, 0.01, lidar_x);
        laps += r.lap; crashes += r.crash; stalls += r.stall; aeb += r.aeb_events;
        if (r.lap) {lt += r.lap_time;}
        mc = std::min(mc, r.min_clear); srr += r.steer_rate_rms; wff += r.wf_frac;
      }
      std::printf("%-31s %2d/%-2d %5d %5d %8.1f %9.3f %6d %7.2f %5.0f%%\n", c.name.c_str(), laps, seeds, crashes, stalls,
        laps ? lt / laps : 0.0, mc, aeb, srr / seeds, 100.0 * wff / seeds);
    }
  }
  return 0;
}
