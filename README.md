## 팀 소개

- 팀명: 갭나빠름
- 팀원: 박채완(팀장), 서현, 최동현, 박무진, 천현준

# F1TENTH First4 · C-2 자율주행 V5

LiDAR로 장애물 사이의 통로를 찾는 **GAP**과 카메라로 노란 차선을 추종하는 **LANE**을 한 차량에서 운용한다. AUTO는 GAP으로 출발하고, 두 센서의 관측과 카메라 제어 명령이 준비되면 LANE으로 전환한다. 차선 구간을 벗어나면 다시 GAP으로 돌아간다.

[최종 소스 24개](C2_V5_gate30_lane_early_curve_v2/) · [제어 알고리즘과 파일별 역할](docs/control.md) · [시행착오와 검증 기록](docs/experiments.md)

## 개발 도구

[c2_tune_kit · 속도 튜닝과 주행 로그 분석](c2_tune_kit/)은 설정 후보별 평균 명령 속도, 전환 횟수, 정지 사유와 조향 변화를 비교한다. V4 기반 실험용 도구로, 최종 V5 주행은 아래 절차만 사용한다.

### 실시간 주행 시각화

센서와 주행 노드가 실행 중인 Jetson에서 각 도구를 별도 터미널로 실행한다. 아래 명령은 저장소 루트 기준이며 자동 기록을 끈다. 같은 네트워크의 브라우저에서 `<Jetson-IP>`를 실제 주소로 바꿔 접속한다.

| 도구 | 실행 명령 | 접속 주소 |
|---|---|---|
| [c2_viz · LiDAR 스캔, 조향과 속도 비교](c2_viz/) | `bash c2_viz/c2_viz.sh --no-record` | `http://<Jetson-IP>:8090` |
| [c2_camviz · 카메라 영상, 차선 목표점과 조감도](c2_camviz/) | `bash c2_camviz/c2_camviz.sh --no-record` | `http://<Jetson-IP>:8091` |

두 화면은 동시에 열 수 있다. 화면을 멈춰도 차량은 정지하지 않는다. 서버는 인증 없이 모든 네트워크 인터페이스에서 요청을 받으므로 신뢰할 수 있는 네트워크에서만 사용한다.

- **V5 전환 확인** · 도구에 표시되는 V4용 신뢰도 기준과 V5의 진입 조건은 다르다. 실제 전환은 [V5 제어 로직](docs/control.md)과 `/c2_transition/status`를 기준으로 확인한다.
- **기록과 재생** · `--no-record`를 생략하면 LiDAR는 `~/c2_viz_rec/`에 JSONL 파일을, 카메라는 `~/c2_camviz_rec/`에 실행별 폴더를 만든다. 각 Python 프로그램에 `--replay`와 해당 파일 또는 폴더 경로를 지정하면 ROS 없이 재생할 수 있다. 차량 녹화 자료는 저장소에 포함하지 않았다.

## 최종 주행 설정

| 모드 | 직선 상한 | 커브 상한 | 커브 진입 | 직선 복귀 |
|---|---:|---:|---:|---:|
| LANE · 카메라 | 1.60 m/s | 1.00 m/s | 3.5° 이상 | 2.0° 미만 |
| GAP · LiDAR | 2.20 m/s | 1.35 m/s | 6.0° 이상 | 4.0° 미만 |

각도는 선택된 조향 명령의 절댓값이다. AUTO 전환 후보를 확인하는 동안과 전환 직후 0.40초 동안은 0.70 m/s 상한도 적용한다. 원래 명령이 더 느리면 그 속도를 유지한다. 표의 수치는 아래 실행 명령에서 지정하는 상한이며, 실측 속도와 다를 수 있다.

> [!WARNING]
> LANE은 팀 자동 긴급 제동 필터(AEB)를 거친다. **GAP 명령은 이 필터를 거치지 않는다.** 차량 출력 전에 통제된 환경에서 수동 제어 우선권, RB 해제 시 정지, 비상 정지 수단을 확인한다.

## 차량 없이 검증하기

저장소 루트에서 Python 3.10 이상과 가상환경을 사용한다. ROS 메시지는 테스트용 객체로 대체한다.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install pytest numpy PyYAML opencv-python-headless
python -m pytest -q
python c2_camviz/test_c2_camviz.py
```

Python 3.12에서 **46개 통과** · V5 원본 32개, [속도 상한 추가 검사 4개](checks/test_v5_profiles.py), [튜닝 도구 검사 10개](c2_tune_kit/repeat_auto/). 카메라 자체 시험은 pytest와 별도로 실행한다.

모의 데이터로 두 시각화 서버의 화면 HTML, 상태와 그래프 데이터, 카메라 및 조감도 이미지 응답을 확인했다. 카메라 자체 시험에 팀의 [lane_core.py](https://github.com/Chaewan213/f1tenth_first4/blob/lap-ok-1213/f1tenth_first4/lane_planner/lane_planner/lane_core.py) 경로를 인자로 추가한 검사도 18개 모두 통과했다. Jetson에서의 실시간 센서 연결과 주행 성능은 별도 검증 대상이다.

## Jetson에서 실행하기

### 1. 기존 차량 환경 확인

이 저장소는 차량 제어 프로그램을 담는다. 다음 항목은 차량에 별도로 설치되어 있어야 한다.

- ROS 2 Humble, 차량 bringup, 카메라 드라이버, Ackermann mux, VESC, 조이스틱
- 빌드된 `~/skeleton/install/setup.bash`와 ROS 패키지 `lane_planner`, `gap_planner`, `race_control`, `race_msgs` 및 메시지 의존성
- `~/venvs/lane_onnx/bin/python`에서 사용할 수 있는 ROS Python 모듈, cv_bridge, OpenCV, NumPy, PyYAML, ONNX Runtime, pytest
- 기본 설정 파일 `~/skeleton/src/f1tenth_first4/f1tenth_first4/race_bringup/config/race_params_lane_model.yaml`. 다른 경로라면 아래 각 명령에 `--camera-params "/실제/경로/파일.yaml"`을 추가한다.
- YAML의 `model_dir`에 있는 `model.onnx`, `checkpoint.json`, `H_i2g.npy`, `ost.yaml`. TensorRT 설정이면 엔진과 라이브러리도 필요하다.

카메라 YAML과 모델은 제출 ZIP에 포함되지 않았다. 차량 bringup과 카메라를 켜고 기존 주행 프로그램은 종료한다. 원본 폴더의 `install.sh`와 패치 파일은 과거 실험용이므로 실행할 필요가 없다.

### 2. 사전 점검

저장소 루트에서 아래 명령을 실행한다. 이미 Jetson 홈에 원본 폴더가 있다면 첫 줄에 `cd ~/C2_V5_gate30_lane_early_curve_v2`를 사용한다.

```bash
cd C2_V5_gate30_lane_early_curve_v2
bash run_c2_four_speed.sh --mode AUTO --drive --preflight-only \
  --lane-straight 1.6 --lane-curve 1.0 --gap-straight 2.2 --gap-curve 1.35
```

`--drive --preflight-only`는 패키지와 모델에 이어 차량 연결과 수동 우선권을 검사한 뒤 주행 노드를 띄우기 전에 종료한다. `VEHICLE PREFLIGHT PASS`를 확인한다. 차량 출력 없이 명령 흐름을 관찰하려면 두 옵션을 모두 빼고 실행한다. 이때 최종 출력은 `/c2_transition/filtered_cmd`에 발행된다.

### 3. 실차 주행

같은 폴더에서 점검 통과 후에만 실행한다. 이 명령은 차량의 `/drive` 출력을 활성화한다.

```bash
bash run_c2_four_speed.sh --mode AUTO --drive \
  --lane-straight 1.6 --lane-curve 1.0 \
  --gap-straight 2.2 --gap-curve 1.35
```

첫 시작과 조이스틱 통신 복구 시 RB를 놓은 상태로 입력을 보낸 뒤 다시 누른다. 종료할 때는 RB를 놓고 차량 정지를 확인한 후 Ctrl+C를 누른다. 종료 시 mux 출력에서 속도 0을 확인했는지 터미널 메시지를 확인한다.

### 4. 기록 확인

별도 터미널에서 `ros2 topic echo /c2_transition/status`로 선택 모드와 감속·정지 사유를 확인한다. 실행별 CSV는 `~/c2_transition_logs_*/transition.csv`에 저장된다. 전환 대기가 취소된 일부 사례의 영상과 상태는 `~/c2_gate30_events/`에 저장된다.

## 제출본 범위

원본 `C2_FINAL.zip`에서 Python 캐시를 제외한 파일 24개의 내용과 폴더 이름을 유지했다. 추가 문서와 테스트는 원본 폴더 밖에 두었다. 별도로 받은 `C2_TOOLS.zip`의 튜닝 도구는 `c2_tune_kit/`에 분리했다.

원본 ZIP SHA-256 · `669bf14bc16a58a1c819bc976dba2078411c1080337472c2afd809cc88938351`
