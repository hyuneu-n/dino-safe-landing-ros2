# 실시간 대시보드와 학교 시연 최종 검증 — 2026-11-02

## 범위

기존 D/F 계획에 따라 원본 도시·H2 비행을 실시간 대시보드와 연결하고 실제 비행 감사, 녹화 및 책자 이미지를 만든다. Gazebo SetEntityState로 위치·자세를 지정하는 기하학적 시뮬레이션이다. 실기체/PX4/바람·공력 검증이 아니다. 결과·진행 상태는 `artifacts/dashboard_finalization_20261102/`에 보존한다.

## 구현

- `dashboard/city_map.py`: 원본 SDF 박스/원통 투영·메시 XY convex footprint와 고도. 전체4851개 표시 형상, 메시110개·미지원0개. terrain convex hull 전체가 순항 장애물로 보이지 않도록 개별 삼각형을22±0.3m에 잘라 투영한다. 큰 지형을 먼저 그리고 실제 건물을 위에 그린다. 오목한 메시의 전체 윤곽은 convex hull이므로 표시 지도 자체가 충돌 인증은 아니다.
- `dashboard/telemetry.py`, `dashboard_server.py`: 전역 경로/요청 응답/주변 후보/선택 경로/비용지도/실제 odom/다음 명령/착륙 판단/영상 중계. 메시지 수신 나이와 원본 stamp를 구별하고 반복·역행 stamp는 freshness를 갱신하지 않는다. odom·거리 영상0.8초, 영상2초 기준으로 노후 자료를 표시/숨긴다.
- `dashboard/map.js`, `app.js`, `index.html`, `styles.css`: 동일 world XY 좌표의 전체 도시·비행 구역 보기와 현재 위치 확대 지도. 전체 A* 점선, 실제 궤적 파랑, 첫/둘째0.5초 예측 노랑/초록, 다음 명령 분홍을 구분한다. 알려진 도시 형상과 센서 관측 비용지도를 구분한다. 후보 계산100/표시최대64와 유효 수를 별도 표시한다. Noto Sans KR을 로컬 포함해 다른 컴퓨터의 폰트 설치에 의존하지 않는다.
- P3D twist가 위치 직접 제어에서0인 것을 실제 실행으로 확인했다. 화면의 측정 속도는 수신된 odom 위치·원본 시각 차분을 최근 약0.3초 범위에서 누적한 값이다. 목표 속도나 Gazebo twist를 실측 속도로 대신하지 않는다.
- 목적지의 H2 이전 정상3회 성공 근거와 원본 맵 해시를 확인한다. 학교는 controller가 보고한 지면12m 설정일 때만 활성화하고, 지상 모드에서는 잠근다. 스캔고도는24m다. 다른 높이를 우회 허용하지 않는다. 목적지 접수202와 실제 경로 수락/거절을 구분한다.
- `mission_controller.py`, `mission_goal.py`: 표시용 전역 경로·요청 응답·후보 곡선 telemetry 추가. 기존 대기 상태에서 A* 클릭 후 이륙 전이가 빠진 문제와 동기 A*가 service/odom 콜백을 막는 문제를 수정했다. 준비된 같은 목적지는 이미 계산한 경로로 출발하며, 다른 목적지는 별도 worker에서 계산하고 현재 위치의 연결 구간을 검사한 뒤 적용한다. H2 운동 적분·비용·관측 가드 함수는 기존 그대로 유지한다. 변경 범위는 AST 회귀와 실제 새 비행으로 확인한다.
- 기존 목적지·정적 장애물 생성/세션 소유 삭제 API를 보존했다. 장애물 배치 구역은 x=-260~240, y=-130~120m로 유지하므로 학교 주변 배치를 지원한다고 주장하지 않는다.

## 기준선·검사

최초 dirty 목록·diff·소스·맵 해시는 `baseline/`에 보존했다. 최초 sandbox에서는 HTTP bind가 PermissionError로 실패해51통과/1실패였고 원본 로그를 보존했다. network 허용 후 별도 `baseline_tests_network_enabled.log`에서52/52 통과했다. 캠퍼스 A* 경로는 기존 `final_v2/campus_1`과 경유점·목표·지면높이·알고리즘이 모두 같았다(`baseline_route_parity.json`).

최종 변경 관련 회귀/API/기하/목적지 전이·제어 검사70개가 통과했다(`dashboard_tests_final.log`). 합성 브라우저 검사에서는 실제 SDF 지도 로딩, 폰트 포함, 지도 모드 전환,390/900/1440/1920px 가로 넘침 없음, 카메라 전환, stale 숨김, 새 수신 복구, 서버 단절 표시를 확인했다(`browser_test_release/`). 의도한 네트워크 차단으로 발생한 console network error는 기록했고 JavaScript page error는0이다. 이 fixture 검사는 ROS 비행 근거로 세지 않는다. `SYNTHETIC_FIXTURE_layout.png`는 책자/실제 비행 이미지로 사용하지 않는다.

## 새 회차와 실패 보존

- `campus_check_v1`: 학교 클릭 후 동기 A* 계산이 서비스 응답 처리를 지연시켜 이륙 전에 안전 중단. runner/브라우저 종료1. CRUISE에 진입하지 않아 기존 검사기는 장애물 미주입으로 종료했고 전체 궤적 파일이 생성되지 않아 후속 감사도 입력 부족으로 실패했다. 충돌0/도착 성공으로 세지 않는다.
- 수정 후 `campus_check_v2`: 실제 학교 착륙, 목표 XY 오차0.667322m, 최종 Z12.420897m. 중심 최소 단순형상 표면거리2.146196m, 기체 반경0.45m와 표본 간 여유0.05m를 뺀 보수적 외곽 여유 하한1.646196m. 전체 궤적 충돌 표본0. runner/브라우저/mesh/motion/control 감사 모두 종료0, 원본 맵/회차 코드 해시 유지. UI 표시 보완 전 검증 회차이며 최종 책자 자료에는 사용하지 않는다.
- `campus_record_v1`: 정상 CRUISE 도중 외부 SIGTERM143으로 중단. 유발 주체는 확인되지 않았다. 보존된 마지막 계획/센서 기록은 정상이나 착륙 근거가 없어 완료 비행이나 성공 녹화로 세지 않는다. `interruption.json`에 기록했다.
- `campus_record_v2`: 최종 표시 코드로 실제 비행·브라우저 녹화 및 독립 감사 진행. 최종 판정은 회차 `validation_summary.json`을 기준으로 하며 아래 최종 결과표에 갱신한다.

기존 20261029 H2 `campus_1/2/3` 성공 및 H3 캠퍼스 시간 초과와 이번 회차를 합산하지 않는다. 본 시험은 같은 출발 조건·도시·목적지와 비행 중 배치한 정적 장애물의 지정 시나리오다. 모든 위치·이동 장애물·가중치 최적성을 증명하지 않는다.

## 재현과 중지

일반 학교 실행은 `dashboard/README.md`의 두 터미널 명령을 사용한다. 대시보드와 시뮬레이터의 ROS_DOMAIN_ID를 일치시킨다. 실행 터미널 Ctrl+C로 해당 실행의 소유 노드를 중지한다. `run_city_demo.sh` 및 신규 실행기는 다른 사용자 프로세스를 광범위 종료하지 않는다. 기존 맵 생성기를 실행하거나 다른 맵으로 바꾸지 않는다.

브라우저 자동화 의존성은 독립 경로에 준비했다. 재설치가 필요한 경우:

```bash
python3 -m pip install --target "$HOME/.cache/safe_landing_browser_deps" playwright
PYTHONPATH="$HOME/.cache/safe_landing_browser_deps" python3 -m playwright install chromium
```

매번 **새 회차 이름**을 사용한다. 포트11589/18082가 사용 중이면 기존 프로세스를 건드리지 않고 실행을 거부한다.

```bash
cd /home/hyuneun/safe_landing
python3 eval/run_dashboard_session.py campus_check_NEW
python3 eval/run_dashboard_session.py campus_record_NEW --record --verified artifacts/dashboard_finalization_20261102/campus_check_NEW/validation_summary.json
python3 eval/export_dashboard_booklet.py artifacts/dashboard_finalization_20261102/campus_record_NEW
```

`progress.md`/`progress.json`은 회차·진행 단계·현재 소유 PID·로그 경로를 주기적으로 갱신한다. PID는 실행 환경 namespace 기준이다. 로그/산출물 전체 경로로 외부 SSH에서도 회차를 식별할 수 있다. 녹화 webm 원본과 ffmpeg MP4 변환본을 보존하며 ffprobe/전체 디코딩 검사 결과를 남긴다. 생성형 이미지나 비행 프레임 보간은 사용하지 않는다.

## 최종 결과

녹화 회차의 감사·영상 검사 완료 후 실제 값으로 갱신한다. 책자 PNG는 합격한 실제 녹화 회차의 자료가 없으면 생성기가 거부한다.
