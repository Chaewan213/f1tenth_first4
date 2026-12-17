"""막힘 복구(짧은 후진) — ROS 없이 시험 가능.

막힘 판정: RB 데드맨이 유효하고 그래프 문제가 없을 때, /odom 속도가 still_speed 미만인 채로
stuck_time 초 이상 지속되고, 그동안 차가 "가려고 하는" 상태
  - 팀 safety_filter AEB 로 멈춤, 또는
  - 선택된 명령이 전진(>0.2 m/s)인데 차가 안 움직임(벽에 붙음), 또는
  - GAP 에서 v4 가 정지(범퍼 3 cm 이내) 명령
이면 후진한다. (카메라가 차선을 못 봐서 선 경우는 후진하지 않음)

후진: reverse_speed 로 reverse_time 초 또는 reverse_dist m 중 먼저 닿을 때까지,
조향은 v4 가 빠져나가려던 방향의 반대(후진하면 앞코가 v4 가 원하던 쪽으로 돌아감).
그다음 pause_time 초 정지 후 원래 주행으로 복귀. window 초 안에 max_attempts 번까지만.
라이다 뒤쪽 60도가 안 보이므로 짧게만 후진한다.

환경변수: C2_REVERSE=1 켜기(기본 꺼짐), C2_REVERSE_SPEED(0.45), C2_REVERSE_TIME(0.8),
         C2_REVERSE_DIST(0.25), C2_REVERSE_STUCK_TIME(1.0), C2_REVERSE_STEER(0.30)
"""
from dataclasses import dataclass
import math
import os

LIMITS = {
    'reverse_speed': ('C2_REVERSE_SPEED', 0.3, 0.8),
    'reverse_time': ('C2_REVERSE_TIME', 0.2, 2.0),
    'reverse_dist': ('C2_REVERSE_DIST', 0.05, 0.5),
    'stuck_time': ('C2_REVERSE_STUCK_TIME', 0.5, 5.0),
    'reverse_steer': ('C2_REVERSE_STEER', 0.0, 0.40),
}


@dataclass
class ReverseSettings:
    stuck_time: float = 1.0
    still_speed: float = 0.05
    reverse_speed: float = 0.45
    reverse_time: float = 0.8
    reverse_dist: float = 0.25
    reverse_steer: float = 0.30
    pause_time: float = 0.3
    max_attempts: int = 3
    window: float = 20.0

    @classmethod
    def from_env(cls, env=None):
        env = os.environ if env is None else env
        if env.get('C2_REVERSE', '0').strip() != '1':      # 기본 꺼짐 (12/13 팀 결정), C2_REVERSE=1 로 켬
            return None
        settings = cls()
        for name, (key, low, high) in LIMITS.items():
            if key in env:
                value = float(env[key])
                if not (math.isfinite(value) and low <= value <= high):
                    raise ValueError(f'{key} must be {low}-{high}, got {env[key]}')
                setattr(settings, name, value)
        return settings


class ReverseRecovery:
    def __init__(self, settings):
        self.s = settings
        self.state = 'idle'
        self.stuck_since = None
        self.attempts = []
        self.started = self.paused = None
        self.distance = 0.0
        self.steer = 0.0
        self.last_time = None

    def update(self, now, eligible, odom_v, pushing, gap_steer):
        """반환: None(원래 명령 그대로) 또는 (speed, steering) 덮어쓰기."""
        dt = 0.0 if self.last_time is None else min(max(now - self.last_time, 0.0), 0.1)
        self.last_time = now
        if not eligible or odom_v is None:
            # RB 놓음·그래프 문제·odom 끊김: 후진 중이어도 즉시 중단 (정지는 router/safety 가 처리)
            if self.state in ('reverse', 'pause'):
                self.state = 'idle'
            self.stuck_since = None
            return None

        if self.state == 'reverse':
            self.distance += abs(odom_v) * dt
            if now - self.started >= self.s.reverse_time or self.distance >= self.s.reverse_dist:
                self.state, self.paused = 'pause', now
                return 0.0, 0.0
            return -self.s.reverse_speed, self.steer
        if self.state == 'pause':
            if now - self.paused >= self.s.pause_time:
                self.state, self.stuck_since = 'idle', None
                return None
            return 0.0, 0.0

        self.attempts = [t for t in self.attempts if now - t < self.s.window]
        still = abs(odom_v) < self.s.still_speed
        if still and pushing:
            if self.stuck_since is None:
                self.stuck_since = now
            if now - self.stuck_since >= self.s.stuck_time:
                if len(self.attempts) >= self.s.max_attempts:
                    self.state = 'giveup'
                    return None
                self.attempts.append(now)
                self.state, self.started, self.distance = 'reverse', now, 0.0
                g = gap_steer if gap_steer is not None and math.isfinite(gap_steer) else 0.0
                self.steer = -math.copysign(self.s.reverse_steer, g) if abs(g) > 0.05 else 0.0
                return -self.s.reverse_speed, self.steer
        else:
            self.stuck_since = None
            if self.state == 'giveup' and not still:
                self.state = 'idle'
        return None
