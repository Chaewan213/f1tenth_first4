// mode_core.hpp
// ROS 의존성 없는 모드 상태머신: SAFE / LANE / GAP
// 3바퀴 반복을 위해 LANE <-> GAP 쌍방향 전이를 지원한다.
#pragma once

#include <algorithm>
#include <cmath>
#include <string>

namespace race_control
{

enum class Mode { SAFE, LANE, GAP };

inline const char * mode_name(Mode m)
{
  switch (m) {
    case Mode::LANE: return "LANE";
    case Mode::GAP: return "GAP";
    default: return "SAFE";
  }
}

struct ModeParams
{
  double lane_conf_high = 0.6;   // 이 이상이면 차선 "좋음"
  double lane_conf_low = 0.3;    // 이 미만이면 차선 "나쁨"
  double gap_conf_high = 0.75;   // 이 이상이면 통로 "검출" (좌우 벽 모두 = 1.0)
  double gap_conf_low = 0.25;    // 이 미만이면 통로 "없음"
  int confirm_frames = 5;        // 서로 다른 입력 관측 N회 확인 후 전환
  Mode initial_mode = Mode::LANE;
  Mode force_mode = Mode::SAFE;  // SAFE가 아니면 해당 모드로 고정 (시뮬·단독 테스트용)
  bool force_enabled = false;
};

struct ModeInputs
{
  bool lane_fresh = false;
  bool gap_fresh = false;
  double lane_conf = 0.0;
  double gap_conf = 0.0;
  // ROS 어댑터는 새 timestamp의 입력을 받았을 때만 true로 설정한다.
  bool lane_new = true;
  bool gap_new = true;
};

class ModeStateMachine
{
public:
  explicit ModeStateMachine(const ModeParams & p)
  : p_(p) {}

  // 한 틱 진행. 전이가 일어나면 transitioned=true
  Mode step(const ModeInputs & in, bool & transitioned)
  {
    const Mode before = mode_;
    const bool lane_ok = in.lane_fresh && std::isfinite(in.lane_conf) &&
      in.lane_conf >= p_.lane_conf_high && in.lane_conf <= 1.0;
    const bool lane_bad = !in.lane_fresh || in.lane_conf < p_.lane_conf_low;
    const bool gap_ok = in.gap_fresh && std::isfinite(in.gap_conf) &&
      in.gap_conf >= p_.gap_conf_high && in.gap_conf <= 1.0;
    const bool gap_bad = !in.gap_fresh || in.gap_conf < p_.gap_conf_low;

    if (p_.force_enabled) {
      const bool fresh = (p_.force_mode == Mode::LANE) ? in.lane_fresh : in.gap_fresh;
      mode_ = fresh ? p_.force_mode : Mode::SAFE;
    } else {
      // 선택된 입력이 만료되면 확인 대기 중에도 그 경로를 재발행하지 않는다.
      if ((mode_ == Mode::LANE && !in.lane_fresh) ||
        (mode_ == Mode::GAP && !in.gap_fresh))
      {
        mode_ = Mode::SAFE;
        reset_pending();
      }
      switch (mode_) {
        case Mode::SAFE: {
          Mode cand = Mode::SAFE;
          if (lane_ok && gap_ok) {cand = p_.initial_mode;}
          else if (lane_ok) {cand = Mode::LANE;}
          else if (gap_ok) {cand = Mode::GAP;}
          consider(cand, in, false);
          break;
        }
        case Mode::LANE:
          consider((lane_bad && gap_ok) ? Mode::GAP : Mode::SAFE, in, true);
          break;
        case Mode::GAP:
          consider((gap_bad && lane_ok) ? Mode::LANE : Mode::SAFE, in, true);
          break;
      }
    }
    transitioned = (mode_ != before);
    if (transitioned && mode_ != Mode::SAFE) {reset_pending();}
    return mode_;
  }

  // 실행 중 파라미터 변경: 현재 모드와 전환 횟수는 유지하고, 진행 중이던 전환 확인은 처음부터 다시 센다
  void set_params(const ModeParams & p) {p_ = p; reset_pending();}
  const ModeParams & params() const {return p_;}

  Mode mode() const {return mode_;}
  int lane_to_gap_count() const {return lane_to_gap_;}
  int gap_to_lane_count() const {return gap_to_lane_;}

private:
  void reset_pending()
  {
    pending_ = Mode::SAFE;
    counter_ = 0;
    lane_seen_ = gap_seen_ = false;
  }

  void consider(Mode candidate, const ModeInputs & in, bool need_both)
  {
    if (candidate == Mode::SAFE) {reset_pending(); return;}
    if (candidate != pending_) {reset_pending(); pending_ = candidate;}
    lane_seen_ = lane_seen_ || in.lane_new;
    gap_seen_ = gap_seen_ || in.gap_new;
    const bool new_evidence = need_both ? (lane_seen_ && gap_seen_) :
      ((candidate == Mode::LANE) ? lane_seen_ : gap_seen_);
    if (!new_evidence) {return;}
    lane_seen_ = gap_seen_ = false;
    if (++counter_ >= std::max(1, p_.confirm_frames)) {
      if (mode_ == Mode::LANE && candidate == Mode::GAP) {++lane_to_gap_;}
      if (mode_ == Mode::GAP && candidate == Mode::LANE) {++gap_to_lane_;}
      mode_ = candidate;
    }
  }

  ModeParams p_;
  Mode pending_{Mode::SAFE};
  bool lane_seen_{false}, gap_seen_{false};
  Mode mode_{Mode::SAFE};
  int counter_{0};
  int lane_to_gap_{0};
  int gap_to_lane_{0};
};

// 파라미터 조합 검사. 문제가 없으면 빈 문자열, 있으면 이유
inline std::string validate_mode_params(const ModeParams & p)
{
  auto in01 = [](double v) {return v >= 0.0 && v <= 1.0;};
  if (!in01(p.lane_conf_low) || !in01(p.lane_conf_high) || !in01(p.gap_conf_low) ||
    !in01(p.gap_conf_high))
  {
    return "confidence 임계값은 0~1 범위여야 합니다";
  }
  if (p.lane_conf_low > p.lane_conf_high) {return "lane_conf_low <= lane_conf_high 이어야 합니다";}
  if (p.gap_conf_low > p.gap_conf_high) {return "gap_conf_low <= gap_conf_high 이어야 합니다";}
  if (p.confirm_frames < 1) {return "confirm_frames 는 1 이상이어야 합니다";}
  return "";
}

inline Mode parse_mode(const std::string & s, bool & ok)
{
  ok = true;
  if (s == "LANE") {return Mode::LANE;}
  if (s == "GAP") {return Mode::GAP;}
  if (s == "SAFE") {return Mode::SAFE;}
  ok = false;
  return Mode::SAFE;
}

}  // namespace race_control
