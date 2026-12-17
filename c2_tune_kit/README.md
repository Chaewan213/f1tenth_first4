# C-2 속도 튜닝 도구

[최종 V5 실행 안내](../README.md) · [당시 실험 절차와 판정표](TUNING_RUNBOOK.md)

반복 주행에서 설정을 하나씩 바꿔 보고, 전환 횟수와 정지 원인, 조향 변화량을 비교하기 위해 사용한 도구다. 각 후보의 채택 여부와 랩타임 메모를 남겨 다음 실험의 출발점을 정한다.

> **적용 범위** · 설치 스크립트는 V4 기반 `c2_gap_direct_1ms` 또는 `c2_repeat_auto_1ms`의 폴더 구조와 실행 코드를 전제로 한다. 최종 V5를 실행할 때는 이 도구를 설치하지 않는다. V5의 속도는 [네 가지 명령행 옵션](../README.md#최종-주행-설정)으로 설정한다.

## 로그만 분석하기

차량에 명령을 보내지 않고 Python 3으로 실행할 수 있다. 저장소 루트에서 다음 명령을 사용한다.

```bash
python3 c2_tune_kit/c2_summary.py -n 5
python3 c2_tune_kit/nolane.py /path/to/transition.csv
```

- [c2_summary.py](c2_summary.py)는 홈 디렉터리의 `c2_transition_logs_*/transition.csv`를 읽고 `~/c2_tune_summary.csv`에 실행별 요약을 누적한다. `G>L`과 `L>G`는 방향별 전환 횟수, `gap_v`와 `lane_v`는 평균 명령 속도, `GL_jump_max`는 GAP에서 LANE으로 넘어갈 때 최대 조향 변화량(도)이다. 주행 시간은 행당 25 ms로 추산한다. 랩타임은 별도로 측정한다.
- [nolane.py](nolane.py)는 20행 이상 이어진 GAP 구간을 분석한다. 경로를 생략하면 가장 최근 로그를 읽는다. 이 도구는 차선 신뢰도 0.55를 기준으로 원인을 추정한다. **V5는 0.30과 추가 시간 조건을 사용**하므로 V5 전환 문제는 [전환 진단 항목](../docs/experiments.md)과 함께 확인한다.

## 기존 실험 환경 재현

기존 Jetson의 ROS 2 환경과 원본 주행 폴더, `~/fast_disparity_node_v4.py`, 차량용 모델과 팀 YAML이 필요하다. 기본 원본의 보관 위치는 [lap-ok-1213 태그](https://github.com/Chaewan213/f1tenth_first4/tree/lap-ok-1213/f1tenth_first4/c2_supervisor)다. 아래 예시는 해당 원본이 이미 Jetson 홈에 설치되어 있는 경우다.

```bash
bash c2_tune_kit/make_c2_tune.sh ~/c2_gap_direct_1ms
# 처음 설치한 경우에만 초기화
bash ~/c2_tune/step.sh init
bash ~/c2_tune/step.sh show
```

기존 `~/c2_tune`이 있으면 설치기가 이름을 바꿔 보관한다. 같은 원본에서 이어받은 상태가 있으면 초기화를 생략하고 `show`로 확인한다. [당시 안내서](TUNING_RUNBOOK.md)의 IP와 설치 경로는 실험 당시 예시다.

| 파일 | 용도 |
|---|---|
| [make_c2_tune.sh](make_c2_tune.sh) | 별도 실험 폴더 생성, launch 설정 변경, 설치본 테스트 |
| [step.sh](step.sh) | 후보 준비, 주행, 요약, 채택·기각, 최종 설정 기록 |
| [yset.py](yset.py), [v4/](v4/) | YAML 값과 자료형 검사, 직선·회피 속도 및 조향 한계 예제 |
| [tune_run.sh](tune_run.sh) | 실행 옵션과 라벨을 `~/c2_tune_runs.log`에 기록하고 주행기 실행 |
| [repeat_auto/](repeat_auto/) | 특정 원본에 한해 선택적으로 적용하는 조향 전환 보호 및 후진 복구 실험 |

**실차 주의** · `step.sh run`은 차량 주행을 시작한다. `tune_run.sh`도 추가 실행 옵션을 생략하면 `--drive --mode AUTO`로 실행한다. 기본 설치에는 전환 보호와 후진 복구가 포함되지 않는다. 설치기는 `--with-guard` 옵션과 일치하는 원본 라우터 해시를 모두 요구하며 후진 기능은 기본으로 꺼져 있다.

## 검증 범위

저장소 루트에서 V5 테스트용 가상환경을 활성화하고 `python -m pytest -q c2_tune_kit`을 실행한다. [conftest.py](conftest.py)는 공통 테스트 객체를 V5 폴더에서 가져오고, 실험용 라우터는 이 폴더에서 읽도록 한다. 설치본에는 복사되지 않는다.

- 원본 15개 파일을 유지했다. 저장소에서 실험용 테스트 10개가 통과했다.
- 별도 임시 홈에서 `lap-ok-1213` 보관본으로 기본 설치 테스트 22개와 `init`, `show`를 확인했다.
- 모의 CSV로 요약, 중복 누적 방지와 전환 분석을 확인했다. 차량 주행과 실제 후진 복구는 시험하지 않았다.
