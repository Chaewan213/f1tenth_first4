// gap_planner_node.cpp
// /scan -> Follow the Gap -> /plan/gap (race_msgs/LocalPlan)
// 이 노드는 /drive를 직접 발행하지 않는다. 조향은 tracker 몫이다.
//
// 튜닝 편의:
//  - 아래 파라미터는 주행 중에도 `ros2 param set /gap_planner <이름> <값>`으로 즉시 바뀐다
//    (노드 재시작 불필요). 좋은 값을 찾으면 race_params.yaml에 옮겨 적고 커밋할 것.
//  - publish_debug_scan: true 이면 플래너가 실제로 본 거리(전처리·extender·버블 적용 후)를
//    /gap_planner/debug_scan 으로 발행한다. RViz에서 /scan과 겹쳐 보면 어디가 지워졌는지 보인다.
//  - use_wall_follow: true 이면 하이브리드. 통로 안(벽에서 obs_wall_margin 이상 안쪽, 전방 obs_check_dist 이내)에
//    물체가 없으면 양쪽 벽 중앙을 따라가는 Wall Following 경로를, 물체가 있으면 Follow the Gap 경로를 낸다.
//    물체가 사라진 뒤에도 ftg_hold_time 동안은 FTG를 유지한다. 모드가 바뀔 때 로그에 [WF]/[FTG]가 찍힌다.
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gap_planner/gap_core.hpp"
#include "race_msgs/msg/local_plan.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using race_msgs::msg::LocalPlan;
using sensor_msgs::msg::LaserScan;

class GapPlannerNode : public rclcpp::Node
{
public:
  GapPlannerNode()
  : Node("gap_planner")
  {
    namespace gc = gap_planner;
    p_.field_of_view = gc::deg2rad(declare_parameter<double>("field_of_view_deg", 180.0));
    p_.max_range = declare_parameter<double>("max_range", 10.0);
    p_.smoothing_window = declare_parameter<int>("smoothing_window", 5);
    p_.bubble_radius = declare_parameter<double>("bubble_radius", 0.45);
    p_.front_half_angle = gc::deg2rad(declare_parameter<double>("front_half_angle_deg", 5.0));
    p_.straight_speed = declare_parameter<double>("straight_speed", 1.5);
    p_.corner_speed = declare_parameter<double>("corner_speed", 1.0);
    p_.sharp_corner_speed = declare_parameter<double>("sharp_corner_speed", 0.5);
    p_.front_slowdown_distance = declare_parameter<double>("front_slowdown_distance", 2.5);
    p_.front_stop_distance = declare_parameter<double>("front_stop_distance", 0.7);
    p_.corner_angle = gc::deg2rad(declare_parameter<double>("corner_angle_deg", 10.0));
    p_.sharp_corner_angle = gc::deg2rad(declare_parameter<double>("sharp_corner_angle_deg", 20.0));
    p_.side_window_min = gc::deg2rad(declare_parameter<double>("side_window_min_deg", 60.0));
    p_.side_window_max = gc::deg2rad(declare_parameter<double>("side_window_max_deg", 90.0));
    p_.corridor_side_max = declare_parameter<double>("corridor_side_max", 1.5);
    // 튜닝 옵션 (코드 기본값 = 기존 동작)
    p_.center_tiebreak = declare_parameter<bool>("center_tiebreak", false);
    p_.tie_tolerance = declare_parameter<double>("tie_tolerance", 0.05);
    p_.use_disparity_extender = declare_parameter<bool>("use_disparity_extender", false);
    p_.disparity_threshold = declare_parameter<double>("disparity_threshold", 0.3);
    p_.extender_half_width = declare_parameter<double>("extender_half_width", 0.25);
    p_.continuity_weight = declare_parameter<double>("continuity_weight", 0.0);
    // 하이브리드 (코드 기본값 = 꺼짐)
    p_.use_wall_follow = declare_parameter<bool>("use_wall_follow", false);
    p_.wall_beam_angle = gc::deg2rad(declare_parameter<double>("wall_beam_angle_deg", 45.0));
    p_.wall_beam_window = gc::deg2rad(declare_parameter<double>("wall_beam_window_deg", 4.0));
    p_.wall_max_dist = declare_parameter<double>("wall_max_dist", 1.5);
    p_.corridor_half_width = declare_parameter<double>("corridor_half_width", 0.6);
    p_.wf_blend_dist = declare_parameter<double>("wf_blend_dist", 1.0);
    p_.obs_check_dist = declare_parameter<double>("obs_check_dist", 1.2);
    p_.obs_wall_margin = declare_parameter<double>("obs_wall_margin", 0.15);
    p_.obs_min_points = declare_parameter<int>("obs_min_points", 5);
    ftg_hold_time_ = declare_parameter<double>("ftg_hold_time", 0.5);

    path_step_ = declare_parameter<double>("path_step", 0.25);
    path_max_len_ = declare_parameter<double>("path_max_len", 2.0);
    path_min_len_ = declare_parameter<double>("path_min_len", 0.5);
    heading_alpha_ = declare_parameter<double>("heading_filter_alpha", 0.7);
    laser_x_offset_ = declare_parameter<double>("laser_x_offset", 0.0);
    debug_scan_ = declare_parameter<bool>("publish_debug_scan", false);
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "/scan");

    param_cb_ = add_on_set_parameters_callback(
      std::bind(&GapPlannerNode::on_params, this, std::placeholders::_1));

    pub_ = create_publisher<LocalPlan>("/plan/gap", 10);
    pub_debug_ = create_publisher<LaserScan>("/gap_planner/debug_scan", 10);
    sub_ = create_subscription<LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      std::bind(&GapPlannerNode::on_scan, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "gap_planner started (scan: %s)", scan_topic.c_str());
  }

private:
  // ros2 param set 으로 바뀐 값을 즉시 반영 (scan_topic은 재시작 필요)
  rcl_interfaces::msg::SetParametersResult on_params(const std::vector<rclcpp::Parameter> & params)
  {
    namespace gc = gap_planner;
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    for (const auto & q : params) {
      const std::string & n = q.get_name();
      if (n == "field_of_view_deg") {p_.field_of_view = gc::deg2rad(q.as_double());}
      else if (n == "max_range") {p_.max_range = q.as_double();}
      else if (n == "smoothing_window") {p_.smoothing_window = static_cast<int>(q.as_int());}
      else if (n == "bubble_radius") {p_.bubble_radius = q.as_double();}
      else if (n == "front_half_angle_deg") {p_.front_half_angle = gc::deg2rad(q.as_double());}
      else if (n == "straight_speed") {p_.straight_speed = q.as_double();}
      else if (n == "corner_speed") {p_.corner_speed = q.as_double();}
      else if (n == "sharp_corner_speed") {p_.sharp_corner_speed = q.as_double();}
      else if (n == "front_slowdown_distance") {p_.front_slowdown_distance = q.as_double();}
      else if (n == "front_stop_distance") {p_.front_stop_distance = q.as_double();}
      else if (n == "corner_angle_deg") {p_.corner_angle = gc::deg2rad(q.as_double());}
      else if (n == "sharp_corner_angle_deg") {p_.sharp_corner_angle = gc::deg2rad(q.as_double());}
      else if (n == "side_window_min_deg") {p_.side_window_min = gc::deg2rad(q.as_double());}
      else if (n == "side_window_max_deg") {p_.side_window_max = gc::deg2rad(q.as_double());}
      else if (n == "corridor_side_max") {p_.corridor_side_max = q.as_double();}
      else if (n == "center_tiebreak") {p_.center_tiebreak = q.as_bool();}
      else if (n == "tie_tolerance") {p_.tie_tolerance = q.as_double();}
      else if (n == "use_disparity_extender") {p_.use_disparity_extender = q.as_bool();}
      else if (n == "disparity_threshold") {p_.disparity_threshold = q.as_double();}
      else if (n == "extender_half_width") {p_.extender_half_width = q.as_double();}
      else if (n == "continuity_weight") {p_.continuity_weight = q.as_double();}
      else if (n == "use_wall_follow") {p_.use_wall_follow = q.as_bool();}
      else if (n == "wall_beam_angle_deg") {p_.wall_beam_angle = gc::deg2rad(q.as_double());}
      else if (n == "wall_beam_window_deg") {p_.wall_beam_window = gc::deg2rad(q.as_double());}
      else if (n == "wall_max_dist") {p_.wall_max_dist = q.as_double();}
      else if (n == "corridor_half_width") {p_.corridor_half_width = q.as_double();}
      else if (n == "wf_blend_dist") {p_.wf_blend_dist = q.as_double();}
      else if (n == "obs_check_dist") {p_.obs_check_dist = q.as_double();}
      else if (n == "obs_wall_margin") {p_.obs_wall_margin = q.as_double();}
      else if (n == "obs_min_points") {p_.obs_min_points = static_cast<int>(q.as_int());}
      else if (n == "ftg_hold_time") {ftg_hold_time_ = q.as_double();}
      else if (n == "path_step") {path_step_ = q.as_double();}
      else if (n == "path_max_len") {path_max_len_ = q.as_double();}
      else if (n == "path_min_len") {path_min_len_ = q.as_double();}
      else if (n == "heading_filter_alpha") {heading_alpha_ = q.as_double();}
      else if (n == "laser_x_offset") {laser_x_offset_ = q.as_double();}
      else if (n == "publish_debug_scan") {debug_scan_ = q.as_bool();}
      else {continue;}
      RCLCPP_INFO(get_logger(), "param updated: %s = %s", n.c_str(), q.value_to_string().c_str());
    }
    return res;
  }

  void on_scan(const LaserScan::SharedPtr msg)
  {
    std::vector<double> ranges(msg->ranges.begin(), msg->ranges.end());
    const double prev = has_prev_ ? heading_f_ : std::numeric_limits<double>::quiet_NaN();
    auto r = gap_planner::compute(
      ranges, msg->angle_min, msg->angle_max, msg->angle_increment, p_, prev);

    if (debug_scan_ && !r.free_space.empty()) {
      LaserScan d;
      d.header = msg->header;
      d.angle_increment = msg->angle_increment;
      d.angle_min = msg->angle_min + static_cast<float>(r.fov_start) * msg->angle_increment;
      d.angle_max = d.angle_min +
        static_cast<float>(r.free_space.size() - 1) * msg->angle_increment;
      d.time_increment = msg->time_increment;
      d.scan_time = msg->scan_time;
      d.range_min = msg->range_min;
      d.range_max = static_cast<float>(p_.max_range);
      d.ranges.assign(r.free_space.begin(), r.free_space.end());
      pub_debug_->publish(d);
    }

    LocalPlan plan;
    plan.header.stamp = msg->header.stamp;
    plan.header.frame_id = "base_link";  // 라이다 x 오프셋은 laser_x_offset으로 보정(실측 필요)
    plan.source = LocalPlan::SOURCE_GAP;
    plan.free_distance = static_cast<float>(r.target_range);

    // ---- 하이브리드: 통로가 깨끗하면 Wall Following ----
    bool wf = false;
    if (p_.use_wall_follow) {
      const double t = rclcpp::Time(msg->header.stamp).seconds();
      const auto w = gap_planner::estimate_walls(ranges, msg->angle_min, msg->angle_increment, p_);
      const bool obstacle = !w.ok() ||
        gap_planner::obstacle_points_in_corridor(
        ranges, w, msg->angle_min, msg->angle_increment, p_) >= p_.obs_min_points;
      if (obstacle) {ftg_until_ = t + ftg_hold_time_;}
      wf = w.ok() && t >= ftg_until_;
      if (wf) {
        const auto pts = gap_planner::wall_follow_path(w, path_step_, path_max_len_, p_.wf_blend_dist);
        for (const auto & xy : pts) {
          geometry_msgs::msg::Point pt;
          pt.x = xy.first + laser_x_offset_;
          pt.y = xy.second;
          plan.points.push_back(pt);
        }
        // FTG로 돌아갈 때 방향 연속성이 이어지도록 WF 목표 방향(약 0.75 m 앞 점)을 기억
        const auto & tp = pts.at(std::min<std::size_t>(2, pts.size() - 1));
        heading_f_ = std::atan2(tp.second, tp.first);
        has_prev_ = true;
        plan.speed_limit = static_cast<float>(
          gap_planner::determine_speed(r.front_distance, heading_f_, p_));
        plan.free_distance = static_cast<float>(
          r.front_distance > 0.0 ? r.front_distance : path_max_len_);
        plan.confidence = static_cast<float>(r.corridor_confidence);
      }
    }
    if (wf != last_wf_) {
      RCLCPP_INFO(get_logger(), "mode -> %s", wf ? "[WF] wall following" : "[FTG] follow the gap");
      last_wf_ = wf;
    }
    if (wf) {
      pub_->publish(plan);
      return;
    }

    if (!r.valid) {
      // 주행 가능한 갭이 없음: 점 없이 신뢰도 0 + 속도 0 으로 알린다
      plan.confidence = 0.0f;
      plan.speed_limit = 0.0f;
      pub_->publish(plan);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "no drivable gap");
      return;
    }

    heading_f_ = has_prev_ ? gap_planner::filter_heading(heading_f_, r.heading, heading_alpha_)
                           : r.heading;
    has_prev_ = true;

    // 경로점은 라이다 기준으로 만들어지므로 뒷바퀴 축(base_link) 기준으로 x만큼 옮긴다
    for (const auto & xy : gap_planner::heading_path(
        heading_f_, r.target_range, path_step_, path_max_len_, path_min_len_))
    {
      geometry_msgs::msg::Point pt;
      pt.x = xy.first + laser_x_offset_;
      pt.y = xy.second;
      plan.points.push_back(pt);
    }
    plan.speed_limit = static_cast<float>(r.speed_limit);
    plan.confidence = static_cast<float>(r.corridor_confidence);
    pub_->publish(plan);
  }

  gap_planner::GapParams p_;
  double path_step_{}, path_max_len_{}, path_min_len_{}, heading_alpha_{};
  double laser_x_offset_{0.0};
  bool debug_scan_{false};
  double ftg_hold_time_{0.5};
  double ftg_until_{-1.0};
  bool last_wf_{false};
  double heading_f_{0.0};
  bool has_prev_{false};
  rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::Publisher<LocalPlan>::SharedPtr pub_;
  rclcpp::Publisher<LaserScan>::SharedPtr pub_debug_;
  rclcpp::Subscription<LaserScan>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GapPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
