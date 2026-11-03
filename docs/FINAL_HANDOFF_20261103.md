# 졸업작품 피드백 반영 및 최종 점검
확인일: 2026-11-03 · 프로젝트: 연구실 PC /home/hyuneun/safe_landing

## 판정과 이번 작업 범위
기존 교수 피드백 대응 구현, 원본 도시의 학교 비행·시연 녹화, 제출 이미지 확보에 이어 마지막 실제 카메라 검사를 완료했다. 이번에는 새 비행·기능 확대·배포 작업을 하지 않았다. 시연용 웹 UI는 이미 존재하며, 다음 단계는 이를 사용자용 대시보드로 정리한 뒤 배포 형태를 만드는 것이다.

## 교수 요청 → 반영 내용
근거는 자동 전사문과 당시 분석 기록이다. 원본 음성 직접 청취나 문장 단위 공식 인용으로 취급하지 않는다.
최근 피드백: C:/Users/hyuneun/Downloads/종설3.txt. 2026-10-23 체크리스트 및 FINALIZATION_TASK_PLAN_20261029.md와 대조했다. 이전 구간 수 비교·인지 출력 설명은 PROFESSOR_FEEDBACK_AND_PATH_PLANNING.md의 2026-09-18 전사 분석을 참고했다.

| 요청·질문 | 어떻게 반영했는가 | 확인 근거·판정 |
|---|---|---|
| 장애물이 어떤 환경에 배치됐는지 보여 달라 (13:23, 25:46) | 원본 도시 SDF의 박스·원통·메시 형상과 고도를 추출해 표시. 도시 전체/비행 구역 및 기체 주변 확대를 구분 | city_map.py, map.js, 녹화 원본 화면. 구현·브라우저 확인 완료. 표시용 메시 윤곽은 충돌 인증과 다름 |
| A* 기본 경로와 현재 위치의 짧은 예측을 같이 보여 달라 (13:23) | A* 경로, 실제 odom 궤적, 후보·선택 경로, 첫/다음 구간, 다음 명령을 같은 world XY 좌표로 표시 | 녹화 회차 live_browser_report.json. 계산100개와 표시64개를 구별 |
| 예측 후 한 구간을 실행하고 다시 판단하라 (13:23 및 16:27~25:21 설명 흐름) | H2는 0.5초×2구간으로 예측. 선택 명령을 실제 위치·시간 간격에 따라 갱신하고 재계획. 오래된 관측·실행 불가 계획은 차단 | geometric_rollout_planner.py, mission_controller.py, motion_feedback.py 및 control audit |
| 현재 위치·속도·방향에서 다음 목표가 어떻게 정해지는지 설명하라 (16:27~25:21) | 센서 위치/계획 기준/명령 위치를 분리. 속도·회전율 명령을 적분해 다음 위치·자세를 보내고 실제 odom으로 피드백. 표시 속도도 odom 차분 사용 | 제어 보고서, 로그 및 대시보드. Gazebo SetEntityState 기하학적 제어이며 모터·PX4 제어가 아님 |
| 끊김 원인을 파악하고 부드럽게 움직이게 하라 (14:56, 25:46) | 센서·계획·명령/응답 지연을 분리 계측하고 계획 계산 비동기화. 이번에는 목적지 A* 계산의 제어 콜백 지연도 제거. 유효한 준비 경로 재사용 | v1 실패 로그 보존 후 check_v2·record_v2 도착 및 motion/control 감사 통과. 모든 정지 제거·모든 경로의 매끄러움 보장은 아님 |
| 한/두/여러 구간의 차이와 설정 이유를 보여 달라 (이전 피드백) | H1/H2/H3 비행 비교, 예측 시간·분할을 분리한 합성 비교와 가중치 민감도 기록. H2를 절충 기본값으로 유지 | CONTROL_VALIDATION_20261029.md. H1/H2 각17회 기대결과 통과; H3 캠퍼스 시간 초과를 보존. 최적성 입증은 아님 |
| DINO가 무엇을 출력하고 어디에 쓰이는지 명확히 하라 (이전 피드백) | 하방 DINOv2 특징·군집과 Depth 형상 검사를 착륙 후보/선택점으로 연결. 전방 회피는 Depth 기반으로 설명 | landing_detector.py, dino_seg.py, 실제 카메라 검사. 전방 DINO 기반 순항 인식은 적용하지 않았음 |
| 환경과 예측이 보이는 실제 시연을 하라 | 실제 ROS 데이터가 들어오는 웹 UI, 학교 목적지 선택·비행·착륙 녹화, 원본 대응 이미지 확보 | campus_record_v2의 검증·영상·source_frames·booklet metadata |

25:46 마지막 문장은 전사가 불명확하므로 고정 1:2 축척 요구로 단정하지 않았다. 환경·경로가 보이도록 하라는 취지로 반영했다.

## 검증 결과: 서로 다른 시험을 합산하지 않음
공통 산출물: artifacts/dashboard_finalization_20261102/

| 검사 | 결과 |
|---|---|
| 변경 전 관련 기준선 | 52개 통과. 초기 sandbox의 socket 오류 로그는 별도 보존 |
| 변경 후 관련 회귀 검사 | dashboard_tests_release_v2.log: 72개 통과 |
| 학교 실제 검증 회차 campus_check_v2 | LANDED, 목표 XY 오차 0.667m. 비행·브라우저·메시·연속성·제어 감사 종료0 |
| 별도 녹화 회차 campus_record_v2 | LANDED, 목표 XY 오차 0.316m. 위 감사 및 영상 인코딩·probe·전체 디코딩 종료0. 원본 지도 불변 |
| 마지막 실제 정지 카메라 검사 camera_live_20261103 | 실제 DINO overlay 촬영 시각 10.964→12.432 갱신, 중단 시 stale/실시간 표시 해제, 재시작 후 19.764로 갱신·새로고침 없이 복구. page error0, passed=true. 지도 해시 OK |

11월3일 카메라 검사는 정지 상태의 센서/UI 검사이며 추가 비행·착륙 횟수로 세지 않는다. 녹화 후 overlay/PCA 촬영시각 메타데이터를 보완했고, 기존 회귀검사와 이번 실제 센서 검사로 확인했다. 이 메타데이터 보완 후 전체 비행을 다시 실행한 것은 아니다.

실패 기록도 유지했다: campus_check_v1은 목적지 A* 동기 계산에 따른 응답 지연으로 이륙 전 중단; campus_record_v1은 외부 SIGTERM으로 중간 중단(발신 원인 미확정). 과거 camera_live_v1/v2는 미완료이며 이번 새 디렉터리의 검사 결과로 대체 확인했다.

## 실행 안내
환경: Windows 연구실 PC의 Ubuntu 22.04 WSL, ROS 2 Humble, Gazebo Classic. 기존 설치를 재사용한다.

첫 터미널: 원본 도시와 학교 모드를 준비하고 목적지 선택 전 대기한다.
```bash
cd /home/hyuneun/safe_landing
CITY_DESTINATION=campus_delivery WAIT_FOR_DESTINATION=1 ENABLE_INTRUDER_DEMO=0 SAVE_FRAMES=0 bash run_city_demo.sh 0 norviz
```

둘째 터미널: 같은 ROS_DOMAIN_ID 환경에서 웹 중계 서버를 실행한다.
```bash
cd /home/hyuneun/safe_landing
bash dashboard/run_dashboard.sh --host 127.0.0.1 --port 8080
```

동일 PC 브라우저에서 http://localhost:8080 을 열고 서경대학교 카드를 선택한다. 학교 지면은 world Z=12m이며 다른 고도 목적지는 현재 모드에서 잠긴다. 다른 목적지는 각 실행을 Ctrl+C로 종료한 뒤 CITY_DESTINATION을 바꿔 새로 시작한다. GUI/RViz가 필요하면 norviz 옵션을 생략한다. 외부 공개·포트 개방·배포 설정은 아직 하지 않는다.

자동 검증·녹화 재실행은 필요할 때만 dashboard/README.md의 새 회차 명령을 사용한다. 기존 성공 영상을 얻기 위해 전체 실험을 반복할 필요는 없다.

## 산출물
- 검증: campus_check_v2/validation_summary.json, campus_record_v2/validation_summary.json
- 마지막 센서 검사: camera_live_20261103/camera_live_report.json 및 map_unchanged.log
- 영상: campus_record_v2/campus_live_dashboard.mp4
- 원본·시점: campus_record_v2/source_frames/
- 제출 이미지: booklet/의 두 PNG와 image_metadata.json
- 라이트 이미지: booklet_light/의 두 PNG. 원본 지도 캡처의 색상/배치 변환이며 새 비행이 아님

## 남은 한계와 다음 단계
이번 범위는 여기서 종료한다. 실기체·바람/추력 동역학·이동 장애물·임의 경로 전체 안전성·실제 도시 SLAM은 검증하지 않았다. H3 캠퍼스 실패는 그대로 남아 있다. 학교 주변 장애물 수동 배치는 현재 지원 범위 밖이다. 전방 DINO 순항 적용이나 새로운 비교 실험을 이번 마무리에 추가하지 않는다.

다음 요청에서만 사용자용 대시보드 정리와 배포용 패키징을 진행한다. 현재 개발 UI를 배포 완료 제품으로 표현하지 않는다.

