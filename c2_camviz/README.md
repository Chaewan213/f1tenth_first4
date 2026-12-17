# c2_camviz — c2 카메라(차선) 주행 실시간 보기

차량에 명령을 내지 않고 구독만 함. 라이다용 c2_viz(8090)와 같이 띄워도 됨. 포트 8091.

## 설치 (한 번)
Mac 터미널:
    scp ~/Downloads/c2_camviz.zip hyu@<Jetson IP>:/tmp/
Jetson:
    unzip -o /tmp/c2_camviz.zip -d ~ && chmod +x ~/c2_camviz/c2_camviz.sh

## 실행 (c2 주행을 띄운 뒤, 새 창)
    bash ~/c2_camviz/c2_camviz.sh
Mac 브라우저: http://<Jetson IP>:8091
- 기록이 자동으로 ~/c2_camviz_rec/<시각>/ 에 쌓임 (숫자 0.1 s, 그림 0.5 s 마다). 끄려면 --no-record
- 화면의 "최근 60초 저장" → ~/c2_camviz_saves/
- /plan/lane 주기가 떨어지면 --rate 3 (그림 갱신을 줄여 Jetson 부담 감소)

## 다시 보기 (Mac, ROS 없이)
    scp -r hyu@<Jetson IP>:~/c2_camviz_rec/<시각> ~/Downloads/
    python3 c2_camviz.py --replay ~/Downloads/<시각>      # http://localhost:8091
(Mac 에 python3 + opencv-python + numpy + pyyaml 필요: pip3 install opencv-python numpy pyyaml)

## 화면
- 카메라: 빨강 = 모델 목표점, 노랑 X = 테이프(HSV)로 잰 1 m 앞 차선 가운데, 하늘색 = 카메라 명령 조향으로 갈 길,
  초록 = 실제 /drive 로 갈 길, 흰 점선 = 1 m, 보라 원 = tracker 목표
- BEV: 모델 입력 + 신뢰도 계산 창(초록 잡힘/빨강 못 잡음), HSV 마스크
- 패널: 모드 전환 조건 체크(지금 왜 안 넘어가는지), 코너 진단(모델 vs 테이프, 필요 조향 vs 명령, 한계 포화),
  신뢰도 창별 성공, 속도, 토픽 주기·영상→계획 지연, 실행 중인 노드에서 읽은 설정값
- 그래프(20 s): 좌우 목표, 조향, 신뢰도와 전환 기준선, 모드 띠

## 시험한 것
- test_c2_camviz.py: 신뢰도 계산이 팀 lane_core.lane_visibility 와 완전히 같음(직선·커브·한쪽 테이프),
  순수 추종 조향이 tracker_core.hpp 와 같음(C++ 결과와 1e-12 까지), 기록·다시 보기·저장
- 12/17 01:11 실차 기록(c2-lane-vision) 62장에 신뢰도 계산을 돌려 lane_planner 값과 거의 같음 확인
- 실차 ROS 에서 띄워 보지는 않음 (확인필요: raw 구독, 파라미터 읽기)
