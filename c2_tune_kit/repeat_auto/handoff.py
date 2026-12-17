"""GAP -> LANE 인계 보호 (ROS 없이 시험 가능).

1) 인계 조건: GAP 에서 LANE 으로 넘어갈 조건(차선 신뢰도, 양옆 통로)이 맞아도
   v4 조향과 카메라 조향 차이가 max_diff 를 넘으면 기다린다.
   timeout 초 동안 계속 안 맞으면 그때는 넘긴다(대신 아래 2)가 적용됨).
2) 인계 직후: 조향은 카메라 값에 닿을 때까지 변화 속도를 blend_rate(rad/s) 이하로,
   속도는 blend_time 초 동안 blend_speed(m/s) 이하로 제한한다. LANE -> GAP 인계와 정지 명령에는 손대지 않는다.

환경변수 (없으면 기본값)
  C2_HANDOFF_GUARD=0          보호 끄기 (원본 repeat_auto 와 같은 동작)
  C2_HANDOFF_MAX_DIFF=0.20    rad  (약 11.5도)
  C2_HANDOFF_TIMEOUT=1.0      s
  C2_HANDOFF_BLEND_TIME=0.8   s
  C2_HANDOFF_BLEND_RATE=1.2   rad/s
  C2_HANDOFF_BLEND_SPEED=0.7  m/s
"""
from dataclasses import dataclass
import math
import os

LIMITS = {
    'max_diff': ('C2_HANDOFF_MAX_DIFF', 0.05, 0.60),
    'timeout': ('C2_HANDOFF_TIMEOUT', 0.0, 3.0),
    'blend_time': ('C2_HANDOFF_BLEND_TIME', 0.0, 2.0),
    'blend_rate': ('C2_HANDOFF_BLEND_RATE', 0.3, 10.0),
    'blend_speed': ('C2_HANDOFF_BLEND_SPEED', 0.3, 2.0),
}


@dataclass
class HandoffSettings:
    max_diff: float = 0.20
    timeout: float = 1.0
    blend_time: float = 0.8
    blend_rate: float = 1.2
    blend_speed: float = 0.7

    @classmethod
    def from_env(cls, env=None):
        env = os.environ if env is None else env
        if env.get('C2_HANDOFF_GUARD', '1').strip() == '0':
            return None
        settings = cls()
        for name, (key, low, high) in LIMITS.items():
            if key in env:
                value = float(env[key])
                if not (math.isfinite(value) and low <= value <= high):
                    raise ValueError(f'{key} must be {low}-{high}, got {env[key]}')
                setattr(settings, name, value)
        return settings


class HandoffGuard:
    def __init__(self, settings):
        self.s = settings
        self.waiting_since = None
        self.blend_until = None
        self.last_steer = 0.0
        self.last_time = None
        self.state = ''

    def lane_entry_allowed(self, now, current_mode, would_enter, gap_steer, lane_steer):
        """GAP->LANE 후보를 인정할지. 인계 조건이 아닐 때는 항상 True (다른 판단은 ModeSelection)."""
        if current_mode != 'GAP' or not would_enter:
            self.waiting_since = None
            if self.state in ('wait', 'fallback', 'aligned'):
                self.state = ''
            return True
        if (gap_steer is not None and lane_steer is not None
                and abs(lane_steer - gap_steer) <= self.s.max_diff):
            self.waiting_since = None
            self.state = 'aligned'
            return True
        if self.waiting_since is None:
            self.waiting_since = now
        if now - self.waiting_since >= self.s.timeout - 1e-6:
            self.state = 'fallback'
            return True
        self.state = 'wait'
        return False

    def shape(self, now, selected, previous_active, steer, speed):
        """출력 직전 명령 조정. 반환 (steer, speed, changed)."""
        dt = 0.0 if self.last_time is None else min(max(now - self.last_time, 0.0), 0.1)
        self.last_time = now
        if selected == 'LANE' and previous_active == 'GAP':
            self.blend_until = now + self.s.blend_time
        if selected != 'LANE':
            self.blend_until = None
        changed = False
        if self.blend_until is not None:
            step = self.s.blend_rate * dt
            limited = min(max(steer, self.last_steer - step), self.last_steer + step)
            in_time = now <= self.blend_until
            slowed = min(speed, self.s.blend_speed) if (in_time and speed > 0) else speed
            if in_time or limited != steer:          # 조향은 카메라 값에 닿을 때까지 제한
                changed = limited != steer or slowed != speed
                steer, speed = limited, slowed
                self.state = 'blend'
            else:
                self.blend_until = None
                self.state = ''
        self.last_steer = steer
        return steer, speed, changed
