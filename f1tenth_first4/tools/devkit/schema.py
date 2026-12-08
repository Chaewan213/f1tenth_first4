"""튜너에 노출할 파라미터 허용 목록 (allowlist).

여기에 없는 파라미터는 웹에서 바꿀 수 없다. 새 파라미터를 열려면 항목을 하나 추가한다.

항목 키
- node: 대상 노드 (config.json 의 nodes 중 하나)
- key: ROS 2 파라미터 이름 (점 포함 가능, 예: lane.v_max)
- type: float | int | bool | enum
- min / max / step: float·int 의 범위. 이 범위를 벗어나면 거부한다
- options: enum 의 선택지
- live: True = 노드가 실행 중 변경을 반영함(콜백 있음). False = 재시작해야 반영 (웹은 노드에 보내지 않고 YAML 에만 넣음)
- group, label, unit, hint: 화면 표시용

live 값은 2026-12-08 레포 기준이다:
- gap_planner: d7447ff 의 콜백이 받는 항목 + 12/6 swath 판(레포 미반영)의 새 항목
- tracker / mode_manager / safety_filter: feat/devkit 에서 추가한 콜백
- lane_planner: 콜백 없음 → 전부 live False
노드가 실제로 반영했는지는 /rosout 의 "param updated" 로그로 웹이 따로 확인해 표시한다.
"""

import math

GAP = "/gap_planner"
LANE = "/lane_planner"
MODE = "/mode_manager"
TRK = "/tracker"
SAFE = "/safety_filter"


def F(node, key, label, lo, hi, step, group, unit="", hint="", live=True, type="float"):
    return dict(node=node, key=key, label=label, type=type, min=lo, max=hi, step=step,
                group=group, unit=unit, hint=hint, live=live)


def B(node, key, label, group, hint="", live=True):
    return dict(node=node, key=key, label=label, type="bool", group=group, unit="", hint=hint, live=live)


def E(node, key, label, options, group, hint="", live=True):
    return dict(node=node, key=key, label=label, type="enum", options=options, group=group,
                unit="", hint=hint, live=live)


FIELDS = [
    # ---------------- 라이다: gap_planner ----------------
    F(GAP, "straight_speed", "직선 속도", 0.3, 3.0, 0.05, "라이다 · 속도", "m/s"),
    F(GAP, "corner_speed", "코너 속도", 0.2, 2.5, 0.05, "라이다 · 속도", "m/s"),
    F(GAP, "sharp_corner_speed", "급코너 속도", 0.2, 2.0, 0.05, "라이다 · 속도", "m/s"),
    F(GAP, "front_slowdown_distance", "감속 시작 정면거리", 0.5, 5.0, 0.1, "라이다 · 속도", "m",
      "정면이 이 거리보다 가까우면 감속"),
    F(GAP, "front_stop_distance", "급감속 정면거리", 0.2, 2.0, 0.05, "라이다 · 속도", "m"),
    B(GAP, "smooth_speed", "연속 속도 보간", "라이다 · 속도",
      "12/6 판: 각도·정면거리로 속도를 부드럽게 보간 (구버전 노드에는 없음)"),

    F(GAP, "bubble_radius", "안전 버블 반경", 0.1, 1.0, 0.01, "라이다 · 갭 선택", "m",
      "차폭/2 + 여유. 크면 좁은 곳을 못 지나감"),
    F(GAP, "swath_half_width", "차폭 검사 반폭", 0.12, 0.45, 0.01, "라이다 · 갭 선택", "m",
      "12/6 판. 벽·박스에 가깝게 지나가면 +0.03"),
    F(GAP, "swath_squeeze_half_width", "좁은 틈 재탐색 반폭", 0.12, 0.40, 0.01, "라이다 · 갭 선택", "m",
      "12/6 판. 차폭/2(0.15)보다 작게 하지 말 것"),
    F(GAP, "swath_min_free", "차폭 검사 최소 여유", 0.1, 1.5, 0.05, "라이다 · 갭 선택", "m", "12/6 판"),
    F(GAP, "continuity_weight", "방향 연속성 가중치", 0.0, 3.0, 0.1, "라이다 · 갭 선택", "m/rad",
      "좌우로 갈팡질팡하면 +0.5. 2.0 이상은 반응이 둔해짐"),
    B(GAP, "use_disparity_extender", "모서리 확장 사용", "라이다 · 갭 선택"),
    F(GAP, "extender_half_width", "모서리 확장 반폭", 0.1, 0.45, 0.01, "라이다 · 갭 선택", "m"),
    F(GAP, "disparity_threshold", "모서리 판정 거리차", 0.05, 1.0, 0.05, "라이다 · 갭 선택", "m"),
    B(GAP, "center_tiebreak", "평탄 구간 가운데 선택", "라이다 · 갭 선택"),
    F(GAP, "heading_filter_alpha", "방향 평활화 α", 0.1, 1.0, 0.05, "라이다 · 갭 선택", "",
      "작을수록 부드럽지만 반응이 늦음. 1.0 = 필터 없음"),
    F(GAP, "field_of_view_deg", "탐색 시야", 90.0, 270.0, 5.0, "라이다 · 갭 선택", "°",
      "시뮬에서 180° 가 가장 좋았음 (120° 는 크게 나빠짐)"),

    B(GAP, "use_wall_follow", "Wall Following 하이브리드", "라이다 · 벽 추종",
      "꺼면 FTG 만 사용"),
    B(GAP, "wf_require_both_walls", "양쪽 벽일 때만 WF", "라이다 · 벽 추종", "12/6 판"),
    F(GAP, "corridor_half_width", "통로 반폭", 0.3, 1.2, 0.01, "라이다 · 벽 추종", "m",
      "한쪽 벽만 보일 때 목표 거리. 확인필요: 실측 통로 폭/2"),
    F(GAP, "wall_max_dist", "벽 인식 최대 거리", 0.5, 3.0, 0.05, "라이다 · 벽 추종", "m"),
    F(GAP, "wf_blend_dist", "중앙 복귀 거리", 0.3, 3.0, 0.05, "라이다 · 벽 추종", "m",
      "작을수록 급하게 복귀"),
    F(GAP, "obs_check_dist", "장애물 감지 거리", 0.4, 3.0, 0.05, "라이다 · 벽 추종", "m",
      "이 거리 안 통로 안쪽에 물체가 있으면 FTG 로 전환"),
    F(GAP, "obs_wall_margin", "장애물 판정 벽 여유", 0.0, 0.5, 0.01, "라이다 · 벽 추종", "m"),
    F(GAP, "obs_min_points", "장애물 최소 빔 수", 1, 30, 1, "라이다 · 벽 추종", "", type="int"),
    F(GAP, "ftg_hold_time", "FTG 유지 시간", 0.0, 3.0, 0.1, "라이다 · 벽 추종", "s"),

    F(GAP, "corridor_side_max", "통로 신뢰도 벽 거리", 0.3, 3.0, 0.05, "라이다 · 모드 전환용", "m",
      "옆 창 안에 이 거리보다 가까운 벽이 있으면 통로 신뢰도 +0.5"),
    F(GAP, "side_window_min_deg", "옆 창 시작 각도", 10.0, 90.0, 5.0, "라이다 · 모드 전환용", "°",
      "작게 하면 앞쪽 벽도 봐서 통로 진입을 더 일찍 감지"),
    F(GAP, "side_window_max_deg", "옆 창 끝 각도", 30.0, 120.0, 5.0, "라이다 · 모드 전환용", "°"),

    F(GAP, "min_valid_range", "최소 유효 거리", 0.0, 0.5, 0.01, "라이다 · 전처리", "m",
      "12/6 판. 차체 반사를 지움"),
    F(GAP, "median_window", "중앙값 필터 창", 1, 9, 2, "라이다 · 전처리", "빔", "12/6 판", type="int"),
    F(GAP, "fill_gap_beams", "구멍 메우기 빔 수", 0, 10, 1, "라이다 · 전처리", "빔", "12/6 판", type="int"),
    B(GAP, "publish_debug", "디버그 JSON 발행", "라이다 · 디버그", "12/6 판. 대회 때는 끔"),
    B(GAP, "publish_debug_scan", "디버그 스캔 발행", "라이다 · 디버그"),

    # ---------------- 카메라: lane_planner (재시작 필요) ----------------
    F(LANE, "speed_limit", "차선 구간 속도 상한", 0.2, 3.0, 0.05, "카메라 · 재시작 필요", "m/s", live=False),
    F(LANE, "conf_stop_below", "신뢰도 정지 기준", 0.0, 0.9, 0.05, "카메라 · 재시작 필요", "",
      "C-1 판: 차선 신뢰도가 이보다 낮으면 속도 0", live=False),
    F(LANE, "single_side_penalty", "한쪽 차선 신뢰도 배율", 0.3, 1.0, 0.05, "카메라 · 재시작 필요", "", live=False),
    F(LANE, "lane_width_m", "차선 폭", 0.4, 1.5, 0.01, "카메라 · 재시작 필요", "m", live=False),
    F(LANE, "min_pixels", "윈도우 최소 픽셀", 5, 200, 5, "카메라 · 재시작 필요", "px", type="int", live=False),

    # ---------------- 모드 전환: mode_manager ----------------
    E(MODE, "force_mode", "모드 고정", ["AUTO", "LANE", "GAP"], "모드 전환",
      "대회는 AUTO. 바꾸면 다음 판단부터 적용"),
    F(MODE, "lane_conf_high", "차선 좋음 기준", 0.0, 1.0, 0.05, "모드 전환"),
    F(MODE, "lane_conf_low", "차선 나쁨 기준", 0.0, 1.0, 0.05, "모드 전환"),
    F(MODE, "gap_conf_high", "통로 검출 기준", 0.0, 1.0, 0.05, "모드 전환",
      hint="통로 신뢰도는 0 / 0.5 / 1.0 세 값이라 0.75 = 양쪽 벽"),
    F(MODE, "gap_conf_low", "통로 없음 기준", 0.0, 1.0, 0.05, "모드 전환"),
    F(MODE, "confirm_frames", "연속 확인 틱", 1, 50, 1, "모드 전환", "틱", "50 Hz 기준 5틱 = 0.1 s", type="int"),
    F(MODE, "transition_hold_time", "전환 후 감속 시간", 0.0, 3.0, 0.1, "모드 전환", "s"),
    F(MODE, "transition_speed_limit", "전환 후 속도 상한", 0.2, 3.0, 0.05, "모드 전환", "m/s"),

    # ---------------- 추종: tracker ----------------
    F(TRK, "lane.v_max", "차선 최고 속도", 0.2, 3.0, 0.05, "추종 · 차선 모드", "m/s"),
    F(TRK, "lane.lookahead_l0", "차선 lookahead 기본", 0.2, 2.0, 0.05, "추종 · 차선 모드", "m"),
    F(TRK, "lane.lookahead_k", "차선 lookahead 속도계수", 0.0, 1.0, 0.05, "추종 · 차선 모드", "s"),
    F(TRK, "lane.lookahead_min", "차선 lookahead 최소", 0.2, 2.0, 0.05, "추종 · 차선 모드", "m"),
    F(TRK, "lane.lookahead_max", "차선 lookahead 최대", 0.5, 4.0, 0.05, "추종 · 차선 모드", "m"),
    F(TRK, "gap.v_max", "라이다 최고 속도", 0.2, 3.0, 0.05, "추종 · 라이다 모드", "m/s"),
    F(TRK, "gap.lookahead_l0", "라이다 lookahead 기본", 0.2, 2.0, 0.05, "추종 · 라이다 모드", "m",
      "직선에서 흔들리면 0.5~0.6"),
    F(TRK, "gap.lookahead_k", "라이다 lookahead 속도계수", 0.0, 1.0, 0.05, "추종 · 라이다 모드", "s"),
    F(TRK, "gap.lookahead_min", "라이다 lookahead 최소", 0.2, 2.0, 0.05, "추종 · 라이다 모드", "m"),
    F(TRK, "gap.lookahead_max", "라이다 lookahead 최대", 0.5, 4.0, 0.05, "추종 · 라이다 모드", "m"),
    F(TRK, "a_lat_max", "횡가속 한계", 0.5, 8.0, 0.1, "추종 · 공통", "m/s²", "커브 감속 정도"),
    F(TRK, "a_brake", "제동 감속 한계", 0.5, 8.0, 0.1, "추종 · 공통", "m/s²"),
    F(TRK, "max_accel", "가속 한계", 0.2, 6.0, 0.1, "추종 · 공통", "m/s²"),
    F(TRK, "max_steering_rate", "조향 변화 한계", 0.5, 10.0, 0.1, "추종 · 공통", "rad/s"),
    F(TRK, "stop_margin", "정지 여유 거리", 0.0, 1.0, 0.05, "추종 · 공통", "m"),

    # ---------------- 안전: safety_filter (AEB 끄기는 일부러 열지 않음) ----------------
    F(SAFE, "ttc_threshold", "AEB 충돌시간 기준", 0.1, 1.5, 0.05, "안전", "s",
      "크면 일찍 멈춤. 커브 입구 오작동이 잦으면 조금씩 낮춤"),
    F(SAFE, "lateral_margin", "AEB 좌우 여유", 0.0, 0.3, 0.01, "안전", "m"),
    F(SAFE, "laser_to_front", "라이다→앞범퍼 거리", 0.0, 0.4, 0.005, "안전", "m",
      "넣으면 범퍼 기준 TTC (0.165 넣으면 박스 구간이 많이 느려졌음)"),
    F(SAFE, "max_speed", "전체 속도 상한", 0.3, 4.0, 0.05, "안전", "m/s", "모든 모드에 걸리는 최종 상한"),
]

for _f in FIELDS:
    _f["id"] = f"{_f['node']}:{_f['key']}"

FIELD_BY_ID = {f["id"]: f for f in FIELDS}


def nodes_in_schema():
    seen = []
    for f in FIELDS:
        if f["node"] not in seen:
            seen.append(f["node"])
    return seen


def coerce(spec, raw):
    """웹에서 온 값을 파라미터 타입으로 바꾸고 범위를 검사한다."""
    t = spec["type"]
    if t == "bool":
        if isinstance(raw, str):
            return raw.strip().lower() in ("1", "true", "yes", "on")
        return bool(raw)
    if t == "enum":
        val = str(raw)
        if val not in spec["options"]:
            raise ValueError(f"{spec['label']}: {', '.join(spec['options'])} 중 하나여야 합니다.")
        return val
    val = float(raw)
    if not math.isfinite(val):
        raise ValueError(f"{spec['label']} 값이 숫자가 아닙니다.")
    if t == "int":
        val = int(round(val))
    if val < spec["min"] or val > spec["max"]:
        raise ValueError(f"{spec['label']}: {val} → 허용 범위 {spec['min']} ~ {spec['max']} {spec['unit']}".rstrip())
    return val


def _get(merged, node, key, default=None):
    return merged.get(f"{node}:{key}", default)


def cross_check(merged):
    """조합 규칙. merged 는 {id: 값} (현재값 + 바꿀 값)."""
    errs = []

    def le(a_id, b_id, msg):
        a, b = merged.get(a_id), merged.get(b_id)
        if a is not None and b is not None and a > b:
            errs.append(msg)

    for mode in ("lane", "gap"):
        le(f"{TRK}:{mode}.lookahead_min", f"{TRK}:{mode}.lookahead_max",
           f"{mode} lookahead 최소가 최대보다 큽니다.")
    le(f"{MODE}:lane_conf_low", f"{MODE}:lane_conf_high", "차선 나쁨 기준이 좋음 기준보다 큽니다.")
    le(f"{MODE}:gap_conf_low", f"{MODE}:gap_conf_high", "통로 없음 기준이 검출 기준보다 큽니다.")
    le(f"{GAP}:sharp_corner_speed", f"{GAP}:corner_speed", "급코너 속도가 코너 속도보다 큽니다.")
    le(f"{GAP}:corner_speed", f"{GAP}:straight_speed", "코너 속도가 직선 속도보다 큽니다.")
    le(f"{GAP}:front_stop_distance", f"{GAP}:front_slowdown_distance", "급감속 거리가 감속 시작 거리보다 큽니다.")
    le(f"{GAP}:swath_squeeze_half_width", f"{GAP}:swath_half_width", "좁은 틈 반폭이 차폭 검사 반폭보다 큽니다.")
    le(f"{GAP}:side_window_min_deg", f"{GAP}:side_window_max_deg", "옆 창 시작 각도가 끝 각도보다 큽니다.")
    sq = merged.get(f"{GAP}:swath_squeeze_half_width")
    if sq is not None and sq < 0.15:
        errs.append("좁은 틈 반폭은 차폭/2(0.15 m)보다 작게 할 수 없습니다.")
    return errs


def validate_changes(current, changes):
    """changes: {id: 값}. 반환: (정리된 changes, 합친 전체 값). 문제가 있으면 ValueError."""
    if not isinstance(changes, dict) or not changes:
        raise ValueError("바꿀 파라미터가 없습니다.")
    cleaned = {}
    for fid, raw in changes.items():
        spec = FIELD_BY_ID.get(fid)
        if spec is None:
            raise ValueError(f"허용 목록에 없는 파라미터입니다: {fid}")
        cleaned[fid] = coerce(spec, raw)
    merged = dict(current)
    merged.update(cleaned)
    errs = cross_check(merged)
    if errs:
        raise ValueError(" / ".join(errs))
    return cleaned, merged
