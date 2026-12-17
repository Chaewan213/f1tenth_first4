# V5 제어 구조와 파일별 역할

[실행 안내](../README.md) · [소스 폴더](../C2_V5_gate30_lane_early_curve_v2/) · [실험 기록](experiments.md)

```mermaid
flowchart LR
  S[LiDAR] --> V[Fast Disparity V5] --> R[명령 선택과 속도 제한]
  S --> G[GAP 통로 점수] --> M[AUTO 전환 판단]
  C[카메라] --> P[ONNX 목표점과 차선 신뢰도]
  P --> M
  P --> T[Tracker] --> A[LANE AEB 필터] --> R
  M --> R
  J[RB 및 차량 연결 상태] --> R
  R --> O[차량 mux 또는 관찰용 토픽]
```

## 1. 두 주행기가 만드는 명령

**GAP** · [Fast Disparity V5](../C2_V5_gate30_lane_early_curve_v2/fast_disparity_node_v5.py)는 스캔 거리의 불연속 지점 주변에서 차량 폭을 고려해 통과 가능한 영역을 좁힌다. 측면 장애물을 지날 때 후륜이 충분히 빠져나갈 공간을 고려하고, 전방 여유와 조향량으로 속도를 조정한다. AUTO의 별도 `gap_planner_node`는 전환에 쓸 통로 점수를 제공한다. 실제 GAP 조향은 V5에서 나온다.

**LANE** · [카메라 노드](../C2_V5_gate30_lane_early_curve_v2/trial_camera.py)는 영상을 위에서 내려다본 시점(BEV)으로 변환하고 ONNX 모델의 목표점과 차선 가시성을 결합한다. 차량 모델의 단일 목표점, 300×380 해상도, 1 cm/px 등 조건이 맞으면 노란 선을 추적한다. 양쪽 선으로 폭을 추정한 뒤 한쪽만 남으면 최근 중심과 폭을 이용해 좌우 위치를 보정한다. 갑작스러운 이동을 줄이기 위해 보정량과 변화율을 제한한다. Tracker가 조향을 계산하고 안전 필터가 LANE 명령을 검사한다.

## 2. AUTO 전환 조건

| 방향 | 필요한 관측 | 확정 조건 |
|---|---|---|
| GAP → LANE | GAP에서 양의 속도를 먼저 출력했고, 두 계획이 유효하며 LANE 신뢰도 ≥ 0.30, GAP 점수 = 0, 카메라 명령과 필터 출력이 준비됨 | 두 수신 시각이 모두 새로워진 관측 쌍 3개 이상과 최초 후보부터 150 ms 이상을 만족하는 새 관측 |
| LANE → GAP | LiDAR 명령이 준비되고 GAP 점수 ≥ 0.50, 차선 계획이 유효하지 않거나 신뢰도 < 0.30 | 기본 5회 갱신 확인. LANE AEB 제동 중에는 복귀 차단 |

[전환 확장 코드](../C2_V5_gate30_lane_early_curve_v2/switch3.py)는 AUTO의 GAP → LANE을 담당한다. 진입 확인 중 차선 신뢰도만 0.20 이상 0.30 미만으로 떨어지면 최대 120 ms 동안 누적 횟수를 보존한다. 이때 새 횟수를 더하지 않는다. 다른 조건까지 깨지면 초기화한다. 고정 모드와 복귀는 [기본 선택기](../C2_V5_gate30_lane_early_curve_v2/mode_selection.py)가 담당한다.

## 3. 출력 결정

[명령 라우터](../C2_V5_gate30_lane_early_curve_v2/command_router.py)는 25 ms마다 입력을 확인한다. 기본 유효 시간은 계획 0.30초, 명령 0.20초다. 선택된 명령이 만료되거나 실차에서 RB 허용이 사라지면 정지 명령을 만든다.

커브 판정은 진입과 복귀에 서로 다른 각도를 사용한다. 예를 들어 LANE에서 3.6°가 되면 커브 상한 1.0 m/s가 적용된다. 2.1°까지 내려와도 유지하고 1.9°가 되면 직선 상한 1.6 m/s로 돌아간다. 전환 제한까지 활성화되면 원래 속도와 두 상한 중 가장 낮은 값을 사용한다.

## 4. 원본 파일 찾아보기

| 파일 | 역할 |
|---|---|
| `run_c2_four_speed.sh`, `run_c2.py` | ROS 환경 로드, 네 속도 인자 검증, 실행 잠금, 점검과 종료 처리 |
| `preflight.py`, `standalone_profile.py` | 모델 파일·ROS 노드·패키지 검사, YAML과 로컬 LiDAR 경로 확인 |
| `c2.launch.py` | 모드별 노드 구성, 토픽 연결, 속도 파라미터 주입 |
| `fast_disparity_node_v5.py` | LiDAR 장애물 회피, 조향과 속도 산출 |
| `trial_camera.py`, `c2_shadow.py` | 차선 목표점 생성과 단일 차선 보정 |
| `gate_tools.py` | 연속 관측의 안정성 평가와 진입 취소 시 영상 기록 |
| `switch3.py`, `mode_selection.py` | AUTO 진입·복귀와 고정 모드 선택 |
| `command_router.py`, `relay_core.py` | 입력 시각·수치 검사, 명령 선택, 속도 상한, 상태 기록 |
| `driving_policy.py`, `driving_tuning.yaml`, `vehicle_graph.py` | 조이스틱 4번 수동·5번 자율 입력, 통신 만료와 mux 연결 확인 |
| `test_driving_policy.py`, `test_relay.py` | 조이스틱, 그래프, 명령 전달, 필터, launch 구성 검사 |
| `test_gate.py`, `test_switch3.py`, `test_mode_selection.py` | 전환 지연, 중복 입력, 신뢰도 하락과 모드 복귀 검사 |
| `install.sh`, `patch.py`, `patch_router.py` | 실험 당시 복사·소스 치환 도구. 특정 임시 경로나 이전 코드 형태를 전제로 하며 최종 실행 과정에서는 사용하지 않는다. |
