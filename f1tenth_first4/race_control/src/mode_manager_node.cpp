// mode_manager_node.cpp
// /plan/lane, /plan/gap -> 상태머신 -> /plan/active, /mode, /plan/active_path(RViz)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "race_control/mode_core.hpp"
#include "race_control/plan_receipt.hpp"
#include "race_msgs/msg/local_plan.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using race_msgs::msg::LocalPlan;
using race_control::Mode;

class ModeManagerNode : public rclcpp::Node
{
public:
  ModeManagerNode()
  : Node("mode_manager"), sm_(race_control::ModeParams{})
  {
    race_control::ModeParams p;
    p.lane_conf_high = declare_parameter<double>("lane_conf_high", 0.6);
    p.lane_conf_low = declare_parameter<double>("lane_conf_low", 0.3);
    p.gap_conf_high = declare_parameter<double>("gap_conf_high", 0.75);
    p.gap_conf_low = declare_parameter<double>("gap_conf_low", 0.25);
    p.confirm_frames = declare_parameter<int>("confirm_frames", 5);
    const auto initial = declare_parameter<std::string>("initial_mode", "LANE");
    const auto force = declare_parameter<std::string>("force_mode", "AUTO");
    plan_timeout_ = declare_parameter<double>("plan_timeout", 0.3);
    transition_hold_ = declare_parameter<double>("transition_hold_time", 0.5);
    transition_speed_ = declare_parameter<double>("transition_speed_limit", 0.8);
    const double rate = declare_parameter<double>("rate_hz", 50.0);

    bool ok = true;
    p.initial_mode = race_control::parse_mode(initial, ok);
    if (!ok || p.initial_mode == Mode::SAFE) {
      RCLCPP_WARN(get_logger(), "initial_mode '%s' invalid, using LANE", initial.c_str());
      p.initial_mode = Mode::LANE;
    }
    if (!force.empty() && force != "AUTO") {
      p.force_mode = race_control::parse_mode(force, ok);
      p.force_enabled = ok && p.force_mode != Mode::SAFE;
      if (p.force_enabled) {
        RCLCPP_WARN(get_logger(), "force_mode=%s (테스트용 고정 모드)", force.c_str());
      }
    }
    sm_ = race_control::ModeStateMachine(p);

    sub_lane_ = create_subscription<LocalPlan>(
      "/plan/lane", 10, [this](LocalPlan::SharedPtr m) {
        if (lane_receipt_.accept(m->header.stamp.sec, m->header.stamp.nanosec, now_s())) {
          lane_ = m; lane_new_ = true;
        }
      });
    sub_gap_ = create_subscription<LocalPlan>(
      "/plan/gap", 10, [this](LocalPlan::SharedPtr m) {
        if (gap_receipt_.accept(m->header.stamp.sec, m->header.stamp.nanosec, now_s())) {
          gap_ = m; gap_new_ = true;
        }
      });
    pub_plan_ = create_publisher<LocalPlan>("/plan/active", 10);
    pub_mode_ = create_publisher<std_msgs::msg::String>("/mode", 10);
    pub_path_ = create_publisher<nav_msgs::msg::Path>("/plan/active_path", 10);

    timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / rate)),
      std::bind(&ModeManagerNode::tick, this));
    param_cb_ = add_on_set_parameters_callback(
      std::bind(&ModeManagerNode::on_params, this, std::placeholders::_1));
  }

private:
  // 실행 중 파라미터 변경 (rate_hz, initial_mode 는 재시작 필요).
  // force_mode 도 바로 바뀐다: AUTO | LANE | GAP. 바뀌어도 현재 모드는 유지하고 다음 틱부터 새 규칙으로 판단한다.
  rcl_interfaces::msg::SetParametersResult on_params(const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    race_control::ModeParams p = sm_.params();
    double plan_timeout = plan_timeout_, hold = transition_hold_, tspeed = transition_speed_;
    for (const auto & q : params) {
      const std::string & n = q.get_name();
      if (n == "rate_hz" || n == "initial_mode") {
        res.successful = false;
        res.reason = n + " 은(는) 노드 재시작이 필요합니다";
        return res;
      }
      if (n == "lane_conf_high") {p.lane_conf_high = q.as_double();}
      else if (n == "lane_conf_low") {p.lane_conf_low = q.as_double();}
      else if (n == "gap_conf_high") {p.gap_conf_high = q.as_double();}
      else if (n == "gap_conf_low") {p.gap_conf_low = q.as_double();}
      else if (n == "confirm_frames") {p.confirm_frames = static_cast<int>(q.as_int());}
      else if (n == "plan_timeout") {plan_timeout = q.as_double();}
      else if (n == "transition_hold_time") {hold = q.as_double();}
      else if (n == "transition_speed_limit") {tspeed = q.as_double();}
      else if (n == "force_mode") {
        const std::string f = q.as_string();
        if (f.empty() || f == "AUTO") {
          p.force_enabled = false;
        } else {
          bool ok = true;
          const Mode m = race_control::parse_mode(f, ok);
          if (!ok || m == Mode::SAFE) {
            res.successful = false;
            res.reason = "force_mode 는 AUTO, LANE, GAP 중 하나";
            return res;
          }
          p.force_mode = m;
          p.force_enabled = true;
        }
      }
    }
    std::string err = race_control::validate_mode_params(p);
    if (err.empty() && (plan_timeout <= 0.0 || hold < 0.0 || tspeed < 0.0)) {
      err = "plan_timeout > 0, transition_hold_time >= 0, transition_speed_limit >= 0";
    }
    if (!err.empty()) {
      res.successful = false;
      res.reason = err;
      return res;
    }
    sm_.set_params(p);
    plan_timeout_ = plan_timeout; transition_hold_ = hold; transition_speed_ = tspeed;
    for (const auto & q : params) {
      RCLCPP_INFO(get_logger(), "param updated: %s = %s", q.get_name().c_str(), q.value_to_string().c_str());
    }
    return res;
  }

  double now_s()
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  bool valid_plan(const LocalPlan::SharedPtr & plan)
  {
    if (!plan || plan->points.empty() || plan->header.frame_id != "base_link" ||
      !std::isfinite(plan->confidence) || plan->confidence < 0.0 || plan->confidence > 1.0 ||
      !std::isfinite(plan->speed_limit) || plan->speed_limit < 0.0 ||
      !std::isfinite(plan->free_distance)) {return false;}
    return std::all_of(plan->points.begin(), plan->points.end(), [](const auto & pt) {
      return std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z);
    });
  }

  void tick()
  {
    const double t = now_s();
    race_control::ModeInputs in;
    in.lane_fresh = valid_plan(lane_) && lane_receipt_.fresh(t, plan_timeout_);
    in.gap_fresh = valid_plan(gap_) && gap_receipt_.fresh(t, plan_timeout_);
    in.lane_conf = lane_ ? lane_->confidence : 0.0;
    in.gap_conf = gap_ ? gap_->confidence : 0.0;
    in.lane_new = lane_new_;
    in.gap_new = gap_new_;
    lane_new_ = gap_new_ = false;

    bool transitioned = false;
    const Mode m = sm_.step(in, transitioned);
    if (transitioned) {
      last_transition_ = t;
      RCLCPP_INFO(
        get_logger(), "mode -> %s (lane_conf=%.2f fresh=%d, gap_conf=%.2f fresh=%d, L->G=%d, G->L=%d)",
        race_control::mode_name(m), in.lane_conf, in.lane_fresh, in.gap_conf, in.gap_fresh,
        sm_.lane_to_gap_count(), sm_.gap_to_lane_count());
    }

    std_msgs::msg::String mode_msg;
    mode_msg.data = race_control::mode_name(m);
    pub_mode_->publish(mode_msg);

    if (m == Mode::SAFE) {return;}  // 계획을 내지 않음 -> tracker가 정지

    LocalPlan out = (m == Mode::LANE) ? *lane_ : *gap_;
    if (t - last_transition_ < transition_hold_) {
      out.speed_limit = std::min(out.speed_limit, static_cast<float>(transition_speed_));
    }
    pub_plan_->publish(out);

    nav_msgs::msg::Path path;
    path.header = out.header;
    for (const auto & pt : out.points) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = out.header;
      ps.pose.position = pt;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    pub_path_->publish(path);
  }

  race_control::ModeStateMachine sm_;
  LocalPlan::SharedPtr lane_, gap_;
  race_control::PlanReceipt lane_receipt_, gap_receipt_;
  bool lane_new_{false}, gap_new_{false};
  double last_transition_{-1e9};
  double plan_timeout_{}, transition_hold_{}, transition_speed_{};
  rclcpp::Subscription<LocalPlan>::SharedPtr sub_lane_, sub_gap_;
  rclcpp::Publisher<LocalPlan>::SharedPtr pub_plan_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_mode_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ModeManagerNode>());
  rclcpp::shutdown();
  return 0;
}
