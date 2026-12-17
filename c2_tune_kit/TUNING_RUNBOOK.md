# c2 속도 튜닝 실행 안내서

기준 2026-12-13 · 출발점: 설치 원본(기본 `c2_repeat_auto_1ms` 권장, 12/13 새벽 기록은 `c2_gap_direct_1ms` — GitHub 태그 `lap-ok-1213`)
일정: 12/13 기준선~G1 → 12/14 나머지 단계 → **12/15 동결** → 12/16 리허설 → 12/17 시연

---

## 0. 한눈에 보기

모든 단계는 **같은 4줄**이에요. 바꾸는 건 `prep` 줄의 라벨과 값뿐이에요.

```
bash ~/c2_tune/step.sh prep <라벨> <바꿀 값>   ① 후보 만들기 + 점검      → PASS 두 줄 확인
bash ~/c2_tune/step.sh run  <라벨>             ② 주행 (RB 유지 3바퀴)     → RB 놓고 Ctrl+C
bash ~/c2_tune/step.sh sum                     ③ 요약 보기               → 아래 판정표로 판단
bash ~/c2_tune/step.sh ok <라벨> "랩 xx.x초"    ④-A 채택 (다음 단계는 이 설정에서 출발)
bash ~/c2_tune/step.sh no <라벨> "이유"         ④-B 불채택 (채택 설정 그대로)
```

- 후보는 항상 **"지금까지 채택된 설정"에서 값 하나만** 바꿔 만들어져요. 이전 결과를 손으로 이어 붙일 필요가 없어요.
- 지금 채택된 설정과 결정 기록은 언제든 `bash ~/c2_tune/step.sh show`로 볼 수 있어요.
- 랩 타임은 폰 스톱워치로 재서 `ok`나 `no` 뒤의 메모에 적어요.

---

## 1. 준비 (처음 한 번)

**PC PowerShell** (zip을 받은 폴더에서)
```powershell
cd $env:USERPROFILE\Downloads
Test-NetConnection 172.16.64.131 -Port 22
scp c2_tune_kit.zip hyu@172.16.64.131:/tmp/
```
`TcpTestSucceeded : False`이면 IP가 바뀐 거예요. Jetson에서 `ip -br -4 addr`로 확인하고 IP 자리를 바꿔요.

**Jetson** (`ssh hyu@172.16.64.131`)
```bash
unzip -o /tmp/c2_tune_kit.zip -d ~
bash ~/c2_tune_kit/make_c2_tune.sh ~/c2_repeat_auto_1ms
bash ~/c2_tune/step.sh init --force
```
- **원본 선택 (12/13 16:46 갱신)**: 오늘 실차에서 잘 달린 `c2_repeat_auto_1ms`를 원본으로 설치. 인자를 빼면 `c2_gap_direct_1ms`(12/13 02:11 기록 원본)로 설치됨.
  - repeat_auto 는 장애물 구간 명령도 팀 safety_filter(AEB)를 거침 → G1·G4·G5·G2 에서 속도를 올리면 AEB 정지가 늘 수 있음 (`sum` 의 `stops` 에 `safety_AEB`)
- `22 passed`와 `INSTALL OK: /home/hyu/c2_tune`이 나와야 해요.
- `init` 뒤에 `[채택] 차선 속도 상한 1.0 m/s / v4 기본값`이 나와야 해요.
- 예전 `~/c2_tune`이 있으면 `~/c2_tune_old_<시각>`으로 옮겨지고 새로 설치돼요. 완주판 `~/c2_gap_direct_1ms`는 건드리지 않아요.

---

## 2. 매번 주행 전: 창 4개

PowerShell 창 4개에서 각각 `ssh hyu@172.16.64.131`로 접속해요.

| 창 | 하는 일 | 명령 |
|---|---|---|
| A | 차량 (켜 두기) | 아래 A |
| B | 카메라 (켜 두기) | 아래 B |
| C | **튜닝 명령** (`step.sh`) | 0장의 4줄 |
| D | 확인용 | 아래 D |

**A. 차량 bringup**
```bash
source /opt/ros/humble/setup.bash
source ~/f1tenth_ws/install/setup.bash
source ~/ydlidar_ws/install/setup.bash
source ~/skeleton/install/setup.bash
ros2 launch f1tenth_stack bringup_launch.py
```

**B. 카메라**
```bash
source /opt/ros/humble/setup.bash
ros2 launch spinnaker_camera_driver driver_node.launch.py camera_name:=flir_camera camera_type:=blackfly_s serial:="'25322047'"
```

**D. 남아 있는 주행 프로세스 확인** (아무것도 안 나와야 함)
```bash
ps -eo pid,cmd | grep -E "run_c2|c2.launch|fast_disparity|command_router|lane_planner_node|race.launch" | grep -v grep
```

- 배터리 3.7 V/cell 이상에서 돌려요.
- 주행 사이에는 A·B는 그대로 두고 C에서 다음 단계만 실행해요.

---

## 3. 판정표 (③ `sum` 결과 + 현장 관찰)

`sum` 출력 예: `run=… drive_s=… G>L=… L>G=… gap_v=… lane_v=… gap_sat%=… aeb=… stops=…`

| 항목 | 채택 조건 |
|---|---|
| 3바퀴 | RB를 유지한 채 **연속 3바퀴**, 손 개입 없음 |
| 충돌·접촉 | 없음 (벽, 파이프, 장애물) |
| `stops` | `-` (RB를 놓아서 멈춘 것은 집계에서 빠짐) |
| `aeb` | `0` |
| 전환 | 현장에서 잘못 전환하는 것(장애물 구간에서 차선 모드)이 안 보임. `G>L`과 `L>G`가 바퀴 수에 맞게 늘어남 |
| 랩 타임 | 지금 채택된 값보다 **같거나 빠름** |

**결정**
- **모두 만족** → `ok`
- **충돌, 차선 이탈, 오전환** → `no` (재시도하지 않음)
- **한 번 멈췄는데 원인이 애매함** (예: 사람이 RB를 늦게 누름) → `run`만 한 번 더 해요(`prep`은 다시 안 해도 됨). 두 번째도 실패하면 `no`
- **안전하지만 랩 타임이 안 줄었음** → `no` (바꾼 게 없는 쪽을 유지)

---

## 4. 단계표 (위에서부터 차례대로)

| 단계 | ① prep 명령 (창 C) | 바뀌는 것 | `ok`이면 | `no`이면 |
|---|---|---|---|---|
| **0 기준선** | `bash ~/c2_tune/step.sh prep base` | 없음 (설치 원본 그대로) | 1로 | **튜닝 중단**. 환경 문제(배터리, 센서, 트랙)부터 확인 |
| **1 L12** | `bash ~/c2_tune/step.sh prep l12 lane=1.2` | 차선 상한 1.0 → 1.2 | 2로 | 3으로 (2 건너뜀) |
| **2 L15** | `bash ~/c2_tune/step.sh prep l15 lane=1.5` | 차선 상한 1.2 → 1.5 | 3으로 | 3으로 |
| **3 G1** | `bash ~/c2_tune/step.sh prep g1 v4.fast_erpm=9000` | 장애물 구간 최고속 1.73 → 1.95 m/s | 4로 | 4로 |
| **4 G4** | `bash ~/c2_tune/step.sh prep g4 v4.boost_front_dist=1.2` | 감속 뒤 최고속으로 돌아가는 조건 1.35 → 1.2 m | **5A**로 | **5B**로 |
| **5A G5** | `bash ~/c2_tune/step.sh prep g5 v4.brake_start_dist=1.3` | 감속 시작 거리 1.5 → 1.3 m | 6으로 | 6으로 |
| **5B G5** | `bash ~/c2_tune/step.sh prep g5 v4.brake_start_dist=1.4` | 감속 시작 거리 1.5 → 1.4 m | 6으로 | 6으로 |
| **6 G2** | `bash ~/c2_tune/step.sh prep g2 v4.avoid_erpm=3600` | 회피·코너 하한 0.67 → 0.78 m/s | 7로 | 7로 |
| 7 G3 (선택) | `bash ~/c2_tune/step.sh prep g3 v4.max_steer_rad=0.40` | 장애물 구간 조향 한계 0.36 → 0.40 rad | 8로 | 8로 |
| 8 T1 (조건) | `bash ~/c2_tune/step.sh prep t1 team.tracker.a_lat_max=4.0` | 차선 커브 횡가속 한계 3.0 → 4.0 | 끝 | 끝 |

- **5A와 5B**: 감속 시작 거리는 늘 "다시 가속하는 거리"보다 커야 해요. 그래서 4단계 결과에 따라 값이 달라요. 규칙을 어기면 `prep`이 `STOP`으로 막아요.
- **7 G3**: 완주 기록에서 장애물 구간 조향이 한계에 붙은 시간이 29%였어요. 시간이 있으면 해 보세요. 오른쪽은 실측 21°가 한계라서 효과는 왼쪽 커브에서만 나와요.
- **8 T1**: 2단계(L15)를 채택했고, 그때 `sum`의 `lane_v`가 1.4보다 낮게 나왔을 때만 해요. 커브에서 속도 제한이 걸리고 있다는 뜻이에요.
- 각 단계는 `prep` → `run` → `sum` → `ok`/`no` 순서예요(0장).

### 증상이 보일 때만 끼워 넣는 단계

| 증상 | prep 명령 |
|---|---|
| 차선 구간에서 좌우로 흔들림 (속도를 올린 뒤) | `bash ~/c2_tune/step.sh prep t2 team.tracker.lane.lookahead_l0=0.7` |
| 장애물 구간 조향이 좌우로 급하게 뒤집힘 | `bash ~/c2_tune/step.sh prep g6 v4.inertia_bonus=0.30` |
| g6 뒤에도 계속 뒤집힘 | `bash ~/c2_tune/step.sh prep g7 v4.alpha_counter=0.70` |

### 건드리지 않는 것
v4 `safety_margin`, `stop_bumper_dist`, `car_width`, safety_filter `ttc_threshold`, 전환 임계값(0.55 / 0.30 / 5회 확인). 안전 여유를 줄이거나, 지금 정상인 전환을 흔드는 값들이에요.

---

## 5. 점검(prep)이 실패할 때

| 메시지 | 조치 |
|---|---|
| `STOP: existing driving/test nodes: …` | 다른 주행이 떠 있어요. 창 D 명령으로 찾아서, 그 창에서 Ctrl+C |
| `Vehicle graph preflight failed: missing_or_duplicate_mux` (또는 `/odom` 2개) | 창 A의 bringup이 두 번 떠 있어요. 하나만 남기고 `ros2 topic info /drive -v`로 확인 |
| `unexpected_drive_publishers` | `/drive`에 명령을 내는 노드가 남아 있어요. 창 D로 확인하고 종료 |
| `check ['/scan']` 또는 `['/flir_camera/image_raw']` | 라이다(창 A)나 카메라(창 B)가 안 떠 있어요 |
| `STOP: 키 없음`, `v4 에 없는 파라미터` | 키 이름 오타. 위 표의 이름을 그대로 복사 |
| `STOP: boost_front_dist 는 brake_start_dist 보다 작아야 함` | 5A/5B 선택이 반대예요. 4단계 결과를 다시 확인 |
| ssh 접속 안 됨 | Jetson에서 `ip -br -4 addr`로 바뀐 IP 확인 |

---

## 6. 튜닝 이후: 검증 → 동결 → 리허설 → 시연

**A. 안전 세트 표시 (속도 올리기 전에)**: 충돌·전환 문제를 고친 값(c12, lh50/cs50 등)까지 채택한 뒤
```bash
bash ~/c2_tune/step.sh mark safe
```
속도 단계(L12, L15, G1…)는 그다음에. 안전 쪽 수정이 더 채택되면 `mark safe` 를 다시 실행(덮어씀).

**B. 검증 (12/14~15, 완충 배터리)**: `final` 로 두 명령을 뽑고 각각 **3바퀴 × 2회** 연속 성공해야 확정.
```bash
bash ~/c2_tune/step.sh final
cat ~/c2_tune/DEMO.md
```
`DEMO.md` 의 안전 세트 명령 → 3바퀴 ×2, 고속 세트 명령 → 3바퀴 ×2 (각각 `--preflight-only` 로 먼저 점검, 끝나면 `step.sh sum`). 랩 타임은 영상·스톱워치로 기록.
- 고속 세트가 한 번이라도 실패 → `step.sh show` 의 결정 기록에서 직전 채택을 하나 빼고 다시 확인 (예: L15 를 빼고 L12 까지만: `step.sh prep fast2 lane=1.2` → run → ok → final)
- 안전 세트가 실패 → 튜닝 중단, 원인부터 (배터리·센서·bringup 중복)

**C. 동결 (12/15)**: 아래 "레포에 보관" + 백업. 이후 코드·값 변경 금지 (팀 공지).
```bash
tar czf ~/c2_demo_backup_$(date +%m%d).tar.gz -C ~ c2_tune c2_repeat_auto_1ms fast_disparity_node_v4.py c2_tune_runs.log c2_tune_summary.csv
```

**D. 리허설 (12/16)**: 시연 순서 그대로 한 번 — 배터리 확인 → 창 A·B → `DEMO.md` 안전 세트 점검·주행 → 고속 세트 점검·주행. 준비부터 출발까지 걸린 시간 재기.

**E. 시연 (12/17)**: 1차 시도 = 안전 세트로 완주 점수 확보, 1차 완주 시에만 2차 = 고속 세트로 랩타임 도전.

**F. 발표 자료에 쓸 것**: `~/c2_tune/state/decisions.log`(무엇을 바꿔 무엇이 좋아졌나), `~/c2_tune_summary.csv`(전·후 수치), 구조도, 남은 과제(전환 보호, 후진, v4·팀 스택 통합).

### 레포에 보관 (12/15)
**창 C**
```bash
bash ~/c2_tune/step.sh final
```
→ **안전 세트**(`mark safe` 로 표시한 설정, 표시 안 했으면 원본 그대로)와 **고속 세트**(채택 누적) 실행 명령이 화면과 `~/c2_tune/DEMO.md`에 저장돼요. 결정 기록도 같이 남아요.

**레포에 보관**
```bash
cd ~/skeleton/src/f1tenth_first4
git switch release/lap-ok-1213
D=f1tenth_first4/c2_tune
mkdir -p $D
cp -r ~/c2_tune/. $D/
find $D -name __pycache__ -prune -exec rm -rf {} +
touch $D/COLCON_IGNORE
cp ~/c2_tune_runs.log ~/c2_tune_summary.csv $D/ 2>/dev/null
git add $D
git commit -m "tune(c2): demo safe/fast sets (2026-12-15)"
git tag demo-1215
git push origin release/lap-ok-1213
git push origin demo-1215
```

**시연 당일**: `DEMO.md`의 명령을 쓰고, 매번 `--preflight-only`로 먼저 점검해요. 1차는 안전 세트로 완주 점수를 확보하고, 2차는 고속 세트로 랩타임에 도전해요.

---

