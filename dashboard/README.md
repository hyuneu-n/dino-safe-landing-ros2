# 실시간 비행 대시보드

원본 `worlds/generated/metropolis_seed0.world`의 실제 충돌 형상과 ROS 2 실측 상태를 표시한다. 전체 지도와 기체 주변 확대 지도는 모두 world X/Y, m 단위를 쓴다. 전역 A*는 점선, 실제 이동은 파랑, 첫 0.5초 예측은 노랑, 다음 0.5초는 초록, 다음 위치 명령은 분홍 십자로 구별한다. 후보 계산 수·유효 수·표시 수는 별도 숫자다.

## 학교 모드 실행

```bash
cd /home/hyuneun/safe_landing
CITY_DESTINATION=campus_delivery WAIT_FOR_DESTINATION=1 ENABLE_INTRUDER_DEMO=0 SAVE_FRAMES=0 bash run_city_demo.sh 0 norviz
```

별도 터미널:

```bash
cd /home/hyuneun/safe_landing
bash dashboard/run_dashboard.sh --host 127.0.0.1 --port 8080
```

브라우저 `http://localhost:8080`에서 서경대학교 카드를 누른다. 시뮬레이터와 대시보드는 같은 `ROS_DOMAIN_ID`여야 한다. 검사 실행기는 별도 도메인189와 포트18082/11589를 쓴다.

캠퍼스 지면은 world Z=12m이며 준비된 경로·탐지기·컨트롤러를 모두 이 설정으로 실행해야 한다. 컨트롤러의 실제 `/planning/global_route` 보고와 맵 해시가 맞고 odom/미션 상태가 최신일 때만 목적지 카드가 활성화된다. 지상 모드에서는 캠퍼스가 잠기고 학교 모드에서는 지상 목적지가 잠긴다. 모든 고도 목적지를 일괄 허용하지 않는다. 이전 H2 정상 3회 성공 근거가 없는 목적지도 잠긴다.

맥도날드는 첫 명령의 `CITY_DESTINATION=mcdonalds_delivery`로 시작한다. Ctrl+C로 각 실행을 중지한 후 다른 모드로 재시작한다. 높은 목적지로 비행 중 모드를 바꾸는 기능은 제공하지 않는다. 도착 절차가 시작된 이후에는 목적지 변경이 잠긴다.

## 화면과 오류

- 지도 배경은 장식용 건물이 아니라 SDF 박스/원통의 투영과 메시 XY convex hull이다. 건물 위 마우스는 실제 z 범위를 표시한다. 진한 윤곽은 순항22m 높이와 겹치는 형상이다. 메시의 오목부는 채워질 수 있으므로 표시 지도 자체를 충돌 증명으로 사용하지 않는다.
- 주변 지도에서 관측 free 영역은 옅은 초록, 점유 영역은 붉은색이다. 관측 밖·모르는 영역과 알려진 도시 형상을 구분한다.
- 현재 위치·거리 영상은0.8초, 카메라는2초 기준으로 노후 상태를 표시한다. 새 메시지 수신 시각으로 계산하고, 반복/역행 source stamp는 freshness를 갱신하지 않는다. 오래된 영상에는 실시간 표시를 붙이지 않는다.
- 목적지 POST 성공은 접수(202)다. 컨트롤러의 실제 경로 수락/거절 응답을 따로 표시한다. 경로 계산은 제어 콜백을 막지 않고, 완료 시 현재 위치에서 새 경로로 연결 가능한지 다시 검사한다. 시작 전 같은 목적지는 이미 계산된 A* 경로를 재사용한다.
- 기체 제어는 Gazebo `SetEntityState` 기반 기하학적 위치·자세 제어다. PX4·실기체 동역학 검증으로 해석하지 않는다.

## 장애물 조작

장애물 배치를 켜고 전체/확대 지도 내부를 클릭한다. 실제 생성 성공한 3×3×32m 정적 박스만 채워 표시한다. 기존 배치 지원 범위 x=-260~240m, y=-130~120m, 최신 위치2초 이내·기체 외곽8m 여유·최대20개 규칙을 유지한다. 캠퍼스는 이 조작 범위 밖이므로 학교 주변 배치를 지원한다고 주장하지 않는다. 서버 세션 소유 모델만 삭제하며 timeout/삭제 실패 모델은 불확실 상태로 남긴다. 생성물을 지운 뒤 서버를 재시작한다.

계획기는 생성 API의 장애물 좌표를 입력으로 받지 않는다. 실제 전방 Depth 관측으로 대응한다.

## 연결

ROS 입력: `/drone/odom`, 전방/하방 Depth, `/mission/status`, `/mission/setpoint`, `/planning/global_route`, `/planning/goal_response`, `/planning/status`, `/planning/candidates`, `/planning/selected_path`, `/planning/local_costmap`, `/landing/target`, `/landing/status`, `/drone/chase_cam/image_raw`, `/landing/overlay`.

출력: 목적지 `/clicked_point`, Gazebo `/spawn_entity`·`/delete_entity` 서비스. 브라우저는 `/api/map`, `/api/state`, `/api/destinations`, `/api/chase.jpg`, `/api/landing.jpg`를 GET하고 기존 목적지/장애물 POST API를 사용한다. JSON은100ms, 카메라 조회는 약15Hz를 목표로 하며 지연 시 요청을 겹치지 않는다. WebSocket/RViz 화면 재생이 아니다.

## 검사와 시연

```bash
python3 -m pytest -q eval/test_dashboard_telemetry.py eval/test_dashboard_obstacles.py eval/test_geometric_planning.py eval/test_motion_feedback.py eval/test_async_planner_guards.py eval/test_mission_policy_guards.py
```

실제 비행/브라우저 자동 검사는 `eval/run_dashboard_session.py`를 사용한다. 이 도구는 기존 포트가 사용 중이면 종료하고 다른 프로세스를 죽이지 않는다. 새 회차 이름으로 실행하며 기존 산출물을 덮어쓰지 않는다. 브라우저 의존성/정확한 재현 명령·최종 결과는 `docs/DASHBOARD_FINALIZATION_20261102.md`에 기록한다.

```bash
python3 eval/run_dashboard_session.py <새_학교검사_이름>
python3 eval/run_dashboard_session.py <새_학교녹화_이름> --record --verified artifacts/dashboard_finalization_20261102/<통과한검사>/validation_summary.json
```

외부 모니터는 `artifacts/dashboard_finalization_20261102/progress.md`와 `progress.json`을 읽는다. PID는 실행 환경 namespace 기준이고 전체 경로·회차·로그를 함께 기록한다. 최초 sandbox 환경의 HTTP bind 실패, 개발 중 실패, 최종 검증 회차를 합산하지 않는다.
\n\n## 추가 장애물 우회 (2026-11-06)\nUI로 생성한 장애물은 알려진 시나리오 입력으로 /scenario/obstacles에 전달하며, 높이가 순항면과 겹치면 A* 격자에 반영합니다. 비행 중 배치가 바뀌면 현재 위치에서 전체 경로를 재계산합니다. 실제 이동의 전방 Depth 충돌 검사는 유지합니다. 이는 미지 장애물의 전역 SLAM 구현을 뜻하지 않습니다. 8초간 1m 미만 이동하면 재계획하며, 재계획 2회 후에도 정체되면 명시적으로 중단합니다.\n