# AGENTS.md — devkit 을 고치는 AI·사람을 위한 규칙

1. **허용 목록 유지.** 웹에서 바꿀 수 있는 파라미터는 `schema.py` 의 `FIELDS` 뿐이다. 임의 파라미터를 받는 API 를 만들지 말 것.
2. **안전 관련 값은 보수적으로.** 속도·조향·AEB 계열은 실제로 안전한 min/max 를 둔다. `safety_filter:enable_aeb` 는 웹에 열지 않는다.
3. **live 표시는 사실대로.** 노드에 실행 중 반영 콜백이 없으면 `live=False`. 콜백이 있으면 반영 시 `param updated: <key> = <값>` 로그를 남겨야 웹이 "반영 확인"을 띄운다.
4. **조합 규칙은 `cross_check()` 에.** 서버가 거부해야 하는 조합(최소>최대 등)은 프론트가 아니라 서버에서 막는다.
5. **표준 라이브러리 우선.** 웹 서버는 외부 패키지 없이 돈다. 리포트(`run_report.py`)만 rosbags·numpy·matplotlib 을 쓴다.
6. **mock 으로 먼저 시험.** `python3 start_site.py --mock` 후 화면·API 확인, 그 다음 실차.
7. **리포트는 추정과 사실을 구분.** `summary.md` 의 원인·속도 제한 요인은 "추정"이다. 근거 열(시각·값)을 함께 남기고, 모르는 값은 지어내지 말고 "확인필요"로 둔다.
8. **토픽·메시지 이름은 `docs/interfaces.md` 와 일치.** 바뀌면 `run_report.py` 상단 상수, `ros_adapter.py`, `config.json` 의 녹화 프리셋을 같이 고친다.
9. **mode_manager 로직이 바뀌면** `run_report.py` 의 `ModeSM` 도 같이 고친다 (재연 일치율이 떨어지면 신호).
10. **tracker 의 compute_speed 가 바뀌면** `run_report.py` 의 `limiter()` 도 같이 고친다.
