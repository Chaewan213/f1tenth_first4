# devkit — 튜닝 · 출발 전 점검 · 주행 기록 · AI 리포트

Jetson 에서 웹 서버를 하나 띄우고, 같은 Wi-Fi 의 노트북·폰 브라우저로 씁니다.

| 탭 | 하는 일 |
|---|---|
| **상태·점검** | 토픽 주기, `/drive` 발행 노드 수, safety 상태, 배터리, 디스크, force_mode 를 한눈에 (출발 전 체크리스트). 실시간 값, 랩 타이머, 최근 경고 로그 |
| **튜닝** | 허용 목록(`schema.py`)의 파라미터를 슬라이더로 바꾸고 노드에 바로 적용. 노드가 `param updated` 로그를 남겼는지까지 확인해 "반영 확인" 표시. 프리셋 저장·불러오기, YAML 생성, 변경 이력 |
| **기록** | 기록 시작/정지 (bag + 텔레메트리 + 이벤트 + 파라미터 스냅샷 + git 커밋), 주행 중 마커, 저장된 run 목록, **AI 리포트 zip** 생성, run 비교 |

```
tools/devkit/
├── start_site.py      실행 진입점 (--mock / --port / --runs-dir)
├── run_site.sh        Jetson 용: ROS 2 + 워크스페이스 source 후 실행
├── config.json        노드 목록, 포트, 기록 폴더, 녹화 프리셋(토픽 목록)
├── schema.py          튜닝 허용 목록 (범위·단위·설명·live 여부) + 조합 검사
├── core.py            Hub: 파라미터 적용·프리셋·점검·랩 타이머·기록
├── ros_adapter.py     rclpy: 파라미터 서비스, 텔레메트리 구독, ros2 bag record
├── mock_adapter.py    ROS 없이 화면 시험용 가짜 데이터
├── server.py          HTTP JSON API (표준 라이브러리)
├── run_report.py      run 폴더/rosbag → AI 리포트 (summary.md, CSV, 그림, what-if)
├── compare_runs.py    run 여러 개 비교 (지표 + 다른 파라미터)
└── web/               index.html · app.js · style.css
```

## 1. 설치 (한 번)

```bash
# Jetson (Ubuntu 22.04 + Humble). 웹 서버 자체는 추가 설치 없음.
pip3 install rosbags numpy matplotlib     # AI 리포트용
sudo apt install fonts-nanum              # 그림의 한글이 네모로 나오면
```

리포트는 노트북에서 만들어도 됩니다: run 폴더를 통째로 복사한 뒤 같은 명령을 실행하세요 (ROS 불필요).

## 2. 실행

```bash
# 먼저 차 스택을 띄운 상태에서 (bringup + 우리 launch), 새 터미널:
# 레포 안에 f1tenth_first4/ 폴더가 한 번 더 있으므로 경로가 두 번 겹칩니다. 모르겠으면: find ~/skeleton/src -name run_site.sh
cd ~/skeleton/src/f1tenth_first4/f1tenth_first4/tools/devkit
bash run_site.sh                        # 워크스페이스가 ~/skeleton 이 아니면 DEVKIT_WS=~/다른곳 bash run_site.sh
# → 노트북/폰 브라우저: http://<Jetson IP>:8770
```

ROS 없이 화면만 보고 싶으면 노트북에서 `python3 start_site.py --mock`.

> `race_msgs` 를 빌드한 워크스페이스를 source 해야 `/plan/*` 값이 보입니다 (`run_site.sh` 가 해 줌).
> 다른 팀과 같은 Wi-Fi 면 `ROS_DOMAIN_ID` 를 차 스택과 같은 값으로 맞추세요 (`run_site.sh` 안 주석).

## 3. 튜닝 흐름

1. **튜닝** 탭에서 값 변경 → 노란색 "변경됨" → **바뀐 값 적용**.
2. 결과 배지
   - `반영 확인` — 노드가 실행 중에 값을 받아 썼다는 로그(`param updated`)까지 확인됨
   - `반영 로그 없음` — 서비스는 성공했지만 노드가 그 값을 실행 중에 안 쓸 수 있음 (콜백 없는 파라미터)
   - `YAML 저장` / `재시작` — 카메라 노드처럼 재시작해야 반영되는 값. 노드에 보내지 않고 "재시작 대기"로 모아 YAML 에만 넣음
   - `실패` — 범위·조합 검사 또는 노드가 거부 (마우스를 올리면 이유)
3. 좋은 조합은 **프리셋 저장** (이름 + 무엇을 바꿨는지 메모).
4. 실험이 끝나면 **YAML 생성** → `race_bringup/config/race_params.yaml` 의 같은 키만 바꿔 커밋.
   웹에서 바꾼 값은 노드를 재시작하면 사라집니다 (YAML 이 원본).

안전 규칙 (`schema.py`)
- 허용 목록에 없는 파라미터는 바꿀 수 없음. `enable_aeb` 는 일부러 열지 않음.
- 범위 밖, 조합 오류(예: lookahead 최소 > 최대, 코너 속도 > 직선 속도, 좁은 틈 반폭 < 차폭/2)는 서버가 거부.
- 차가 달리는 중에도 값이 즉시 바뀝니다. 속도 계열은 작은 단계로.

## 4. 기록 → AI 리포트

1. **기록** 탭: 라벨, 녹화 프리셋, 이번 시도의 목적(가설)을 쓰고 **기록 시작**.
   - `light`: 라이다·오도·계획·명령·모드·로그 (분당 수십 MB, 기본)
   - `lane_debug`: + `/lane/debug_bev`
   - `full_camera`: + 원본 카메라 (매우 큼, 20초 안팎만)
2. 주행 중 이상한 순간에 마커 버튼 (`❗ 이상 동작`, `💥 충돌`, `🏁 랩` …). 폰으로 누르기 좋게 크게 되어 있음.
3. **기록 정지** → bag 마무리(최대 20초) → 목록에 run 이 생김.
4. **AI 리포트 만들기** → `ai_report_<시각>.zip` 링크 → 받아서 AI 에게 그대로 첨부하고 질문.

터미널에서:
```bash
python3 run_report.py ~/devkit_runs/<run> --zip
python3 run_report.py ~/bags/아무_bag_폴더 --zip          # devkit 없이 녹화한 bag 도 됨
python3 run_report.py <run> --whatif confirm_frames=10 --whatif lane_conf_low=0.2,gap_conf_high=0.5
python3 compare_runs.py --last 3                          # 최근 3개 run 비교
```

### 리포트에 들어가는 것

| 파일 | 내용 |
|---|---|
| `summary.md` | 핵심 지표(랩·속도·모드 시간·전환·안전 개입), **정지 구간과 추정 원인**, 안전 개입 상세, 모드 구간, **속도 제한 요인 분포**, 토픽 주기·끊김, `/rosout` 경고 묶음, 주행 중 파라미터 변경, 이벤트 타임라인, 시작 파라미터, 열 설명, **차량 구조 설명(AI 용)**, 질문 예시 |
| `timeseries.csv` | 모든 토픽을 10 Hz 한 표로 (계획 신선도 `*_age`, `speed_limiter` 포함) |
| `events.csv` | 모드 전환·안전·정지·마커·파라미터 변경·토픽 끊김 |
| `mode_replay.md` | mode_manager 상태머신을 Python 으로 다시 돌려 실제 `/mode` 와 일치율 확인 + what-if |
| `plots/` | 전체 시계열(모드 배경색), 오도메트리 궤적 |
| `snapshots/` | 이벤트 전후 장면: 위에서 본 라이다 + 계획점 + 목표점 + (있으면) BEV/카메라 프레임 |

`speed_limiter` 는 tracker 의 `compute_speed` 식을 시작 파라미터로 다시 계산해 "무엇이 속도를 묶었나"를 추정한 값입니다
(v_max / plan_speed_limit / transition_hold / curvature / free_distance / accel_ramp / +safety_clip / plan_stale / mode_SAFE).

### 이런 걸 찾는 데 씁니다
- "박스 앞에서 멈췄다" → 정지 원인이 AEB 인지, 정면 여유거리 제동인지, 계획이 끊긴 건지 표로 나옴
- "통로 들어갈 때 비틀거린다" → 모드 구간의 짧은 깜빡임, what-if 로 confirm_frames 비교
- "왜 이렇게 느리지" → 속도 제한 요인 분포 (예: transition_hold 30% 면 전환 감속이 길다)
- "가끔 멈칫한다" → 토픽 끊김 표 (라이다/카메라 주기 저하)

## 5. 파라미터 추가하는 법

1. 노드에 `declare_parameter` + 실행 중 반영 콜백(`add_on_set_parameters_callback`)을 넣고, 반영할 때
   `param updated: <이름> = <값>` 로그를 남긴다 (웹이 이 로그로 반영을 확인).
2. `schema.py` 의 `FIELDS` 에 한 줄 추가 (범위는 실제로 안전한 값으로). 콜백이 없으면 `live=False`.
3. 필요하면 `cross_check()` 에 조합 규칙 추가.
4. `python3 start_site.py --mock` 으로 화면 확인 → 실차.

## 6. 자체 시험

```bash
python3 tools/devkit/selftest.py     # 합성 bag 으로 리포트 생성 + schema 범위가 race_params.yaml 과 맞는지
bash tools/run_core_tests.sh         # C++ 코어 + lane_planner + (패키지가 있으면) devkit selftest
```

## 7. 문제 해결

| 증상 | 확인 |
|---|---|
| 노드 "연결 안 됨" | 노드 이름이 `config.json` 의 `nodes` 와 같은지 (`ros2 node list`), `ROS_DOMAIN_ID` |
| `/plan/*` 값이 안 보임 | 워크스페이스 source 여부 (`DEVKIT_WS`) |
| "이 노드 버전에는 없는 파라미터" | 레포 버전과 차에 올라간 노드 버전이 다름 (예: 12/6 swath 판 gap_planner 미반영) |
| bag 이 안 생김 | run 폴더의 `bag_record.log`. `ros2` 명령이 PATH 에 있는지 |
| 리포트 그림의 한글이 네모 | `sudo apt install fonts-nanum` 후 다시 생성 |
| 리포트에 "metadata.yaml 이 없습니다" | 녹화 중 전원 차단·강제 종료. 기록은 꼭 **기록 정지**로 끝내기 |

API (스크립트에서 쓰고 싶으면): `GET /api/state · /api/telemetry · /api/yaml · /api/runs`,
`POST /api/apply {"changes":{"/tracker:gap.v_max":1.5}} · /api/record/start · /api/record/stop · /api/marker · /api/runs/report · /api/runs/compare`.
