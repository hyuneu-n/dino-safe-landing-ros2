# 관람객용 실시간 대시보드

ROS 2 토픽을 브라우저 화면으로 중계한다. 영상이나 가짜 수치를 재생하지 않고 실제
`/mission/status`, `/planning/status`, `/drone/odom`, chase camera, landing overlay를 표시한다.
목적지 카드를 누르면 `/clicked_point`를 발행하며 미션 컨트롤러와 착륙 탐지기가 같은
목적지를 받는다.

```bash
# 터미널 1: 목적지 선택 전 대기 모드로 시뮬레이터 실행
WAIT_FOR_DESTINATION=1 SAVE_FRAMES=0 bash run_city_demo.sh 0 norviz

# 터미널 2: 대시보드 실행
bash dashboard/run_dashboard.sh --host 0.0.0.0 --port 8080
```

브라우저에서 `http://localhost:8080`을 연다. 현재 종단 간 비행으로 검증한 목적지는
`mcdonalds_delivery` 한 곳이며 이 카드만 활성화된다. 다른 지상 목적지는 화면에
`EXPERIMENTAL`로 보이지만 선택할 수 없게 했다. 높은 목적지는 지면 높이 처리가 끝날
때까지 목록에서 제외한다.
# 실시간 장애물 배치

`장애물 배치: 켜짐`을 선택하고 지도 내부를 클릭하면 3×3×32m 정적 박스를 Gazebo에 생성한다. 표시된 지도 범위는 x=-260~240m, y=-130~120m다. 위치는 최신 odom(2초 이내) 기준이며, 장애물 외접원과 반경 0.45m 기체 외곽 사이 8m 이상 여유를 요구한다. 최대 20개를 생성한다. 이 숫자는 배치 보호 규칙이며 비행 회피 성공을 보장하는 수치는 아니다.

`임시 장애물 전체 삭제`는 현재 서버 세션이 생성한 모델만 삭제한다. 기존 월드 건물은 삭제하지 않는다. 서비스 실패는 화면에 표시하며, 응답 시간 초과 모델은 불확실 상태로 표시하고 삭제 재시도를 허용한다. 서버를 재시작하면 이전 세션 소유 목록은 복원되지 않으므로 생성물을 삭제한 뒤 재시작한다.

계획기는 API에서 장애물 좌표를 받지 않고 전방 Depth로 관측한다. `/api/obstacles`에 `{x,y}`를 POST하여 생성하고 `/api/obstacles/clear`에 `{}`를 POST하여 삭제한다. 대시보드와 시뮬레이터의 ROS_DOMAIN_ID가 같아야 한다.

검증: `python3 -m pytest -q eval/test_dashboard_obstacles.py`. 실제 비행은 `bash eval/run_dynamic_obstacle.sh artifacts/<새-결과-이름>`으로 먼저 확인한다. 통과한 `flight_check.json`을 지정해 `bash eval/run_dynamic_obstacle.sh artifacts/<새-영상-이름> record artifacts/<검증-결과>/flight_check.json`으로 녹화한다. 두 실행은 각각 감사한다. 직접 위치를 지정하는 Gazebo 제어이며 실기체 동역학 시험은 아니다.
