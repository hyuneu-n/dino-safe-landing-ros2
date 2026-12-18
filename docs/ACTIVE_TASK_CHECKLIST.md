# 재개 작업 체크리스트 (최종 갱신 2026-11-03)

> 2026-11-03 최종 확인: D/F 시연·녹화 및 실제 카메라 단절/복구 검사를 완료했다. 최신 판정·교수 피드백 대응·재현 안내는 [FINAL_HANDOFF_20261103.md](FINAL_HANDOFF_20261103.md)를 기준으로 한다. 아래 이전 날짜의 미완료 표시는 당시 기록이다.


## D/F 대시보드·실제 학교 시연 마무리 (2026-11-03 확인 완료)

산출물: `artifacts/dashboard_finalization_20261102/`. 외부 모니터: `progress.md`, `progress.json`, `TODO.md`. 아래 결과는 기존 10월29일 H2 17회·H3 선별시험과 합산하지 않는다.

- [x] 최초 dirty 변경 목록/diff/대시보드·제어 소스/원본 맵 해시 보존: `baseline/`. 최초 HTTP 검사 실패(51통과/1실패)는 이전 sandbox socket PermissionError이며 원본 로그 보존. 네트워크 허용 후 별도 `baseline_tests_network_enabled.log`에서52/52 통과.
- [x] 기존 캠퍼스 A* 경로 재현: 경유점·목표·지면12m·알고리즘이 `final_v2/campus_1`과 일치. `baseline_route_parity.json`.
- [x] 실제 SDF 박스/원통 투영과 메시 convex footprint4851개·고도, 원본 메시110개·미지원0개 추출. 표시용 mesh convex hull은 오목부를 채울 수 있으며 충돌 인증과 구분.
- [x] 전역 A*·후보 곡선·선택 예측·실제 odom·다음 명령·관측 비용지도와 freshness를 동일 world XY로 연결. 전체/확대 지도, 고도별 목적지 잠금, stale 영상 숨김과 오류 표시 구현.
- [x] 초기 대기→A* 목적지 선택 후 이륙 전이가 누락된 기존 분기를 수정. H2 비용/운동 적분/센서 가드는 유지. 성공/실패 전이 회귀 포함60개 검사 통과(`dashboard_tests_v2.log`); 브라우저 fixture 검사는 실비행 근거와 분리(`browser_test_final/`).
- [x] 새 H2 학교 검증 campus_check_v2와 별도 녹화 campus_record_v2: 각각 XY 오차0.667m/0.316m, 비행·브라우저·형상·메시·연속성·제어 검사 종료0. v1 실패는 별도 보존.
- [x] 실제 녹화 MP4 인코딩/probe/전체 디코딩 종료0, 원본·책자 PNG2장·metadata 및 라이트 이미지 저장. 관련 회귀72통과. 11월3일 실제 정지 카메라4항목 통과·지도 불변. 최종 보고서/실행 안내 완료.

## 대시보드 이전 구현·검증 실행 (2026-10-29)

사용자 범위: A/B/C 및 대시보드와 독립적인 E 검증까지 수행. D 대시보드 수정·브라우저 검증·F 대시보드 녹화는 다음 사용자 요청으로 보류한다. 전체 계획의 UI 완료를 이번 코드 검증과 혼동하지 않는다.

- [x] 기존 변경/원본 맵/대시보드 해시 보존: `artifacts/finalization_20261029/baseline.sha256`, `baseline_worktree.diff`, `baseline_source/`. 기준선 기능 검사86개 통과, 기존 버전 지하철 종단 비행 통과(목표오차1.054m). 기존 결과와 신규 최종 반복 시험은 분리.
- [x] 제어 구현: `motion_feedback.py`로 유효한 실제 odom과 측정 간격을 사용하고 중복·역행·오래된 관측을 차단. 명령 위치가 측정 위치를 덮어쓰지 않음. 비동기 위치 서비스는 최대1개 outstanding, 실패/timeout/잘못된 좌표에서 중단. 기존 계획 실행 직전 관측 가드·센서 이상 정지는 유지.
- [x] 계측: 선택적 `CONTROL_LOG`에 odom/명령/응답/제어시간/대기 원인을 분리. worker 계산과 수신→적용/제출→적용 지연을 구분. 예측/실행 주기·속도/방향 단위를 코드와 대조.
- [x] 예측 시간과 분할을 분리한5설정 및 가중치6변형을 사전 지정한 합성102장면×초기속도2조건으로 비교: 총2244선택, 위험 선택0, 유한 후보 최소비용 선택 확인. `design_comparison/{protocol.json,results.json}`. 이전 holdout을 재사용한 설정 분석이며 새로운 미관측 검증집합/비행 성공률/최적성 입증이 아님.
- [x] 최적화: 후보 명령 조합 캐시, scalar motion_step의 작은 NumPy clip 호출 제거. 고정 난수1000상태에서 기존 출력과 최대절대오차0, 10000호출 미세벤치마크173.095→48.364ms. 전체 비행/계획이 같은 배율로 빨라졌다는 뜻은 아님. `motion_step_benchmark.json`.
- [x] 실패 보존: `feedback_subway/` 첫 실행은 SetEntityState 응답에 없는 status_message를 가정해 실패. `feedback_subway_v2/`는 최초 DDS odom 연결을 운항 중 센서손실과 같은0.8초로 처리해 실패. 각각 실제 응답 형식/초기5초 무이동 대기와 운항 중0.8초 타임아웃 분리로 수정, 회귀 검사 추가. `feedback_subway_v3/` 예비 비행은 도착오차1.040m, 명시형상·메시 감사 통과, 서비스 실패0. 최종 반복 시험과 합산하지 않음.
- [x] `final_v1/`은4회 통과·초기 서비스 지연 중단1회를 보존하고 소스 해시 변경 감지로 종료1. 캠퍼스 첫 서비스 응답0.950초가 운항 제한0.8초를 초과했음을 기록. 최초 제자리 서비스 확인(최대5초, 무이동) 후 운항 제한0.8초를 적용하도록 보완. 실제 ROS 인터페이스 success-only 확인, 회귀 검사115개 통과(`final_unit_tests_v2.log`).
- [x] 코드 고정 최종 반복 비행 `final_v2/` 재개 완료: 17/17 예상 결과 통과. 정상 목적지 12/12, 장애물 전방거리 18/22/26m 각 1회 통과, 전방 센서 오류 주입 후 정지·복구 1회 통과, 하방 센서 무효화 후 `ABORTED HOLD` 1회 통과. 총 16회 착륙, 1회 의도된 중단. 하방 센서 회차의 실행기 종료코드 1은 계획된 중단으로 인한 값이며 flight=1, geometry/motion/control 감사=0, fault-hold 감사 통과로 결과 원장에 별도 기록(정상 착륙 성공으로 세지 않음).
- [x] 계측 결과: 실제 착륙16회의 목표 오차 평균0.622m/최대1.249m(허용2m), 궤적 충돌표본0/17, 메쉬 표면 겹침0/17(회차당 메쉬110개·미지원0개), 명령 실패0. 명시 형상 기준 보수적 기체 여유 하한은 최소0.480m. 계획 p95는 16개 착륙 회차에서 71.489–92.385ms. 전방 센서 6종 오류와 하방 센서 고장 모두 fault-hold 통과, 측정창 최대 변위0m.
- [x] 사용 맵·코드 고정 확인: `worlds/generated/metropolis_seed0.world` SHA256 `9039ac7e019b4e0411a4988a18be3ea32a7223df854c09a72aef637f2e115f09`; 프로토콜에 고정된 비행 소스 및 맵 해시가 전체 재개 실행 전·후 일치. 완주한 16회는 회차별 map unchanged 검사도 통과. 의도된 중단 회차는 실행 시작 시 맵 해시를 기록했으며, 전체 종료 시 고정 해시가 유지됨을 확인. 근거: `artifacts/finalization_20261029/final_v2/{protocol.json,results.json}`, 각 회차 감사 산출물, `final_v2_resume.log`.
- [x] H1/H2/H3 실제 horizon 비교: H1, H2 각각 17/17 기대결과 통과(정상4코스×3, 장애물18/22/26m, 전방/하방 센서 고장). H3는 네 목적지 선별에서 3/4 도착; 캠퍼스 H3는 240초 제한에서 7.990m 오차로 실패했으며 궤적 충돌은0. H1은 착륙16회 목표오차 평균0.604m, 계획 p95 평균36.193ms, 최대 yaw 점프3.497°; H2는 각각0.622m,83.444ms,2.400°. 두 full campaign 모두 collision/mesh overlap0·여유 하한 양수·fault hold 통과. H1은 빠르고 유효한 대안, H2는 더 긴 1초 lookahead와 낮은 측정 방향 점프를 제공해 현재 기본값으로 유지한다. 어느 설정도 전역 최적이라고 주장하지 않는다. 세부: `docs/CONTROL_VALIDATION_20261029.md` 및 `artifacts/finalization_20261029/horizon_*`.
- [x] 비대시보드 회귀검사: 현재 경로·제어 관련 103개 pytest 통과. 전체38회 horizon 실험의 월드/waypoint manifest 해시 검사 및 프로토콜 소스 해시 대조 통과: `artifacts/finalization_20261029/pre_dashboard_logic_tests.log`, `pre_dashboard_map_hash_audit_final.json`.
- [ ] 남은 범위: 대시보드 수정·브라우저/실시간 센서 UI 검증·대시보드 동반 비행 녹화는 별도 단계. 실기체, 임의 시작점, 이동 장애물, 모든 지도에 대한 안전성과 전역 가중치 최적성은 이번 시험으로 증명하지 않는다. 형상 여유는 명시된 모델 기하·메쉬 감사 범위에 한정하며 센서 relay 고장은 물리 하드웨어 고장 시험이 아니다.

중단 정리(재개 전 상태): 사용자 요청으로 검증 부모/실행 스크립트와 소유 ROS 노드를 종료(부모 종료143). 감사 프로세스는 종료 시점에 이미 끝나 kill 대상에서 사라졌음을 확인. 소유 Gazebo PID223208은 TERM 직후 D상태였으나 후속 확인에서 이미 종료됨(ps 대상 없음, KILL 시도는 No such process로 적용되지 않음). 로그/결과 파일은 삭제하지 않음.

## 최종 마무리 실행 계획 (2026-10-29)

상세 태스크·완료 조건·시험 범위: [FINALIZATION_TASK_PLAN_20261029.md](FINALIZATION_TASK_PLAN_20261029.md). 아래 계획표는 2026-10-29 최초 작성 당시의 미완료 상태 기록이다. 이후 A/B/C와 대시보드 독립 E 검증은 위 실행 요약대로 완료했고, D 대시보드 및 F 시연·인계는 아직 남아 있다.

- [x] 교수 피드백과 기존 구현을 연결해 A~F 태스크 및 최종 완료 조건 확정. 기존 대시보드는 재사용하고 미검증 설정과 측정값을 분리한다.
- [ ] A. 원본 지도/소스/설정 기준선 보존, 센서·계획·실행·실제 위치 데이터 경로 감사.
- [ ] B1. 끊김 원인·계획/명령/센서/영상 시각 계측 및 수정 전 기준선 측정.
- [ ] B2. 실제 원인에 따른 현재 위치 기반 연속 명령 개선, 안전 정지 보존, 동일 조건 전후 비교.
- [ ] C. 전체 예측 시간과 분할 수를 분리한 5개 고유 설정 비교, 속도 정책·가중치 민감도와 한계 정리.
- [ ] D1. 원본 도시 장애물·A*·주변 예측·명령·실제 궤적의 전체/확대 지도 표시.
- [ ] D2. 기존 실시간 ROS 대시보드 연결·카메라·목적지/정적 장애물 조작·오류/노후 표시 및 브라우저 검사.
- [ ] E1. 제어·계획·API·UI 회귀/통합 검사. 실패·종료 코드 포함 전체 로그 보관.
- [ ] E2. 최종 버전 정상 4코스×3회=12회, 비행 중 정적 장애물 배치 3회, 전방 오류 회복/하방 손실 중단 각1회 이상 목표. 회차별 도착·궤적 여유·연속성·지연을 측정하며 결과는 미실행 상태다.
- [ ] F. 검증된 실시간 대시보드+비행 녹화, 녹화 비행 감사, 재현 리허설, 최종 기술/실행 문서와 한계 인계.

최종 판정: 화면 완성이나 LANDED만으로 끝내지 않는다. 원본 서경대·맥도날드 맵 보존, 최종 버전 측정 결과, 사용 가능한 대시보드, 재현 가능한 실행/영상 근거가 함께 필요하다. 기존 결과를 신규 12회와 합산하지 않는다.

## 10월23일 피드백 반영·대시보드 마무리 — 당시 미완료 기록

아래 체크 상태와 “이번 확인 단계” 문구는 2026-10-23 당시 기록이다. 이후 제어·계측·설정 비교·최종 비행 검증은 상단의 2026-11-02 요약과 `CONTROL_VALIDATION_20261029.md`로 완료 상태를 갱신했다. 대시보드 작업만 별도 단계로 남아 있다.

- [x] 원문 `/mnt/c/Users/hyuneun/Downloads/종설3.txt`(360줄, 26분10초 전사문) 검토. 13:23 장애물과 기본/주변 경로 동시 표시, 14:56 끊김 원인 근거, 16:27~25:21 제어 입력·현재 위치·속도에 따른 다음 목표 생성, 25:46 부드러운 동작과 환경 표시 요구를 추출. 음성 원본 청취가 아니라 전사문 검토임.
- [x] 초기 코드 대조: `mission_controller.py` RATE_HZ=30, 재계획 기본0.25초; velocity_rollout은 매 tick motion_step으로 다음 위치/방향 생성 후 SetEntityState pose를 전송. 전방 회피 입력은 front_depth 토픽임. 녹취의 0.025/0.0025초, 각도/회전속도 혼용, DINO 장애물 인식 설명은 확정 근거로 사용하지 않음.
- [ ] 제어 경로 감사: 실제 위치 수신과 명령 위치를 분리하고 갱신 시각·서비스 응답·계획 지연을 계측. `set_pose`가 비동기 전송 직후 self.pos를 명령값으로 갱신하는 점을 검토. 기존 구조가 이미 명령 보간을 하므로 무조건 보간 부재를 원인으로 단정하지 않음.
- [ ] 끊김 원인 측정·개선: 계획 중 정지 여부, NO_PATH/관측 가드 정지, 프레임·시뮬레이션 시간·명령 간격을 구분. 정상 주행 연속성 개선과 센서 이상 시 정지는 분리하고, 변경 전후 동일 조건으로 비교.
- [ ] 기존 dashboard의 사용자 변경을 보존해 확장: 원본 도시 장애물 윤곽/고도, A* 기본 경로, 후보·선택 경로, 실제 궤적, 다음 명령 좌표를 같은 좌표계에 표시. 전체 지도와 현재 주변 확대를 구분하고 실시간/오래된 자료 상태를 표시.
- [ ] 장애물 인식 출처 정정: 기존 지도와 전방 거리 영상, 착륙 인식 모델의 역할을 실제 토픽·소비 코드로 대조. 최종 문서에 데이터 흐름과 위치/이동/회전 단위를 명시.
- [ ] 원본 `worlds/generated/metropolis_seed0.world` 보존·SHA256 기록 후 종단 비행 재검증. 정상 코스별 시험 수·목표 오차·전체 궤적 여유와 장애물 배치/센서 이상 사례를 별도 보고. 단위 검사와 실제 센서/비행 시험을 혼합하지 않음.
- [ ] 검증 통과한 실제 대시보드·비행 녹화 및 실행 안내/최종 근거 문서 정리. 속도8m/s·예측1초·구간0.5초·가중치의 미검증 최적성은 유지하며 완료로 포장하지 않음.

이번 확인 단계: 비행/새 실험 0회, 비행 코드·대시보드 변경 없음. 남은 항목은 미완료이며 기존 dirty worktree를 보존한다.

## 대본05: 판정 기준·시간 통계·거리·기능 검사 설명 (2026-10-16)

- [x] 사용자 문체 맞춤으로 대본05를 쉬운 말로 수정. 미리 정한2m 합격선과 실제 측정 위치 오차를 분리. 기존 시험 지점4개는 통계적 대표 표본·최적 시험지 선정이 아님을 메모에 명시.
- [x] 기존 정상4회 로그 재집계(새 비행0회). 시간 기록970건/유효계획964건, 유효계획 평균51.921~55.405ms, 기존표p95 68.202~84.588ms, 전체 시간 기록 최대120.548ms,250ms 초과0건 확인. 재현 출력 `docs/presentation/slide05_timing_explanation_20261016.log`. p95는 status OK 대상이고, 계산시간은 전체 센서→동작 응답시간/항상 지연 상한 보장이 아님.
- [x] 거리 약0.483m의 근거: 명시 단순 도형 표면까지 중심 최소거리 약0.983m−반경0.45m−검사 간격 여유0.05m. 모든 건물 표면의 실측 최소거리라는 표현은 쓰지 않음. 센서/도착/코드 기능 검사의 서로 다른 분모 유지.
- [x] 기능 검사 예시는 실제 테스트 코드와 대조: A* 막힌 출발/모서리 관통 방지, 오래된 센서 정지·오래된 계획 폐기.83개는 당시 코드 기능 검사이며83회 비행이 아님. 제출한 슬라이드·PDF·PPTX·비행 코드는 변경하지 않음. 새 검증 숫자는 기존 기록 재집계이며 실험 추가로 세지 않는다.

## 대본04: 슬라이드 문구·그림 전체 해설 (2026-10-16)

- [x] 사용자 요청에 따라4번의 그림 축·시간 표시·주황/초록/분홍 의미, 선택된 예측1개와 실제 실행 기록의 차이,100후보 조합, 좋은 후보의 제외/평가 기준, 첫 명령 정의, 두 구간 예측과 부분 실행의 차이를 대본에 풀어 썼다.
- [x] 코드 대조: `MotionConfig`, `plan_rollout`의 후보 조합/진행·방향 개선 조건, `mission_controller.py`의30Hz `motion_step`과 실행 직전 관측영역 검사 확인. 첫 명령은 첫 구간의 속도/회전 속도 목표이며 실제 다음 좌표는 현재 상태에서 계산한다. 목표 재계획0.25초와 명령 갱신약0.033초·예측1초를 분리해 표로 설명.
- [x] 사용자 문체의 쉬운 표현을 유지하고 짧은 DWA 정의→명령 가정→예상 좌표 계산→제외/점수 비교→조금 실행/재관측→측정 근거 순서로 수정. 조건별 실제 간격 보장·물리 제동 안전 보장·새 알고리즘 발명으로 오해하지 않도록 한계 유지.
- [x] 제출한 슬라이드·PDF·PPTX·비행 코드·실험 결과는 변경하지 않음. 대본04와 체크리스트만 수정.

## 발표 대본04: DWA 참고 범위·추가 구현 구체화 (2026-10-16)

- [x] DWA 원논문과 `geometric_rollout_planner.py`/`mission_controller.py` 대조. 원 DWA의 단시간 도달 가능 속도·제동 가능 조건과, 이번 기하학적 후보 비교 구현을 구분했다. 원 논문의 물리 안전 보장을 구현했다고 말하지 않는다.
- [x] 사용자 문체로 대본04 보강: DWA 짧은 정의→참고 아이디어→두 구간100후보→관측 기반 제외/평가와 첫 구간 개선 조건→예측·실행 갱신 규칙 연결→계산량 비교 근거. 속도 목표1개는 두 구간 공통, 회전 목표는 구간별 조합임을 명시. 새 알고리즘 원리를 발명했다는 주장이 아니라 실제 구현 범위 설명이다.
- [x] 1·2·3스텝 각204회/중앙값10.50·25.13·109.64ms를 본문 말할 대본으로 이동하고4스텝 미시험·최적 비행 성능 미입증을 명시. 부드러운 실행은2스텝 수만이 아니라 속도/회전 속도 변화 제한과 같은 갱신 규칙 사용으로 설명한다.
- [x] 제출한 HTML·PDF·PPTX 및 비행 코드·실험 기록은 변경하지 않고 MD 대본과 체크리스트만 수정.

## A* 지도·경로 개념 설명 (2026-10-16)

- [x] 사용자 이해를 위한 별도 설명 PNG·재현 코드·입력/경로 JSON 생성: `docs/presentation/astar_지도와경로_설명.*`, `draw_astar_explanation.py`. 맵 정보→막힌 칸과 여유→A* 경유 위치 생성의3단계. 실제 비행 결과가 아닌 가상 배치임을 이미지에 명시.
- [x] 예시 배치에는 기존 프로젝트 A* 함수를 사용. 직선은 차단되고 생성 경로의 모든 선분은 빈 영역임을 assertion 확인(종료0), 로그 `astar_지도와경로_설명.log`. 실제 도시 실험 성공률·성능 수치에 합산하지 않는다.
- [x] 제출한 발표 HTML/PDF/PPTX와 비행 코드·원본 맵은 변경하지 않음.

## 고화질 슬라이드 이미지·PowerPoint 내보내기 (2026-10-14)

- [x] 기존 확정 HTML의 표지·본문·부록13장을 장당3840×2160 PNG로 출력. `docs/presentation/path_planning_20261016_4k/` 및 전체 ZIP 제공. 배율2.4로 글자·도형을 다시 렌더링하며 원본 사진·그래프의 새로운 세부 정보를 만들어내지는 않음.
- [x] PNG13장 기반16:9 PPTX·각 장의 간단 발표 노트 생성. 영상 미삽입이며 사용자가7번째 슬라이드(본문06)에 붙일 수 있도록 MP4 실제 파일 경로와 화면에 맞는cm 위치/크기 안내 작성. 이미지의 글자는 직접 수정 불가, 영상·도형 추가 가능.
- [x] 이미지13장 크기·SHA256, PPTX 재읽기13장/미디어13개/ZIP 무결성 검사 통과. 최종 PDF 불변, 기존 발표 내용·실험 수치 변경 없음. `path_planning_export_4k_20261016.log`, `path_planning_20261016_4k/export_check.json` 기록.
- [x] 첫 내보내기는 과거 이름의 PDF 부재로 종료1. 현재 최종 PDF `종합설계_서현은_261016.pdf` 존재 확인 후 선택적PDF/실제 경로 지원으로 수정. 초기 실패 `path_planning_export_4k_missing_pdf_20261016.log` 보존. 사용자 PDF는 재생성/변경하지 않는다.
- [ ] 사용자가 실제 PowerPoint에서 영상을 삽입·재생·저장하고 전송본에서도 동영상 포함 여부 확인. 새로운 비행 실험 없음.

## 최종 부록 표기·PDF·발표 대본 (사용자 승인, 2026-10-14)

- [x] 부록B1~B5→‘부록1~5’로 변경. 차분한 스타일·큰 굵은 번호·키 색상·본문01~07·발표일10/16 유지. 부록의 한글 라벨과 숫자를 두 줄로 배치해 제목 침범 방지.
- [x] 사용자 요청으로 최종 PDF13페이지 생성. 이전 초안 PDF는 `path_planning_seminar_20261012_previous_draft.pdf`로 보존. 이전 절의 PDF 보류는 이번 승인으로 해소되었으며 기본 검사에서는 자동 PDF 생성하지 않는다.
- [x] HTML/13장 검사와 PDF 변환 종료0·브라우저22항목 통과·넘침0. `path_planning_pdf_final_20261016.log`. PDF 자체 문자/글꼴 검사5항목 통과·종료0(13페이지·날짜·부록1~5·피드백 표현 제거·Noto 보통/굵은 글꼴 실제 포함), `path_planning_pdf_validation_20261016.log`, 상세 `path_planning_pdf_inspection_20261016.log`. PDF는 영상 정지 화면이며 HTML/MP4 별도 시연을 안내한다.
- [x] 전체 세미나 녹취 텍스트에서 질문자 발언을 다시 확인(다른 발표 질문 포함). 반복되는 목적/필요성→각 모듈의 입출력/연결→기존 도구와 직접 구현 범위→실제 동작/한계 확인 흐름을 근거로 대본을 구성했다. 특히00:00, 12:56~16:44, 17:52~18:03, 46:06~49:53, 53:54~1:07:39 대조. 사람의 성향을 단정하거나 실제 음성을 직접 청취했다고 주장하지 않는다.
- [x] PDF 변환 후 `docs/presentation/발표대본_경로설정_20261016.md` 작성. 쉬운 말·두괄식·화면 지시·다음 장 연결·본문8장·예상 질문 답변·PDF/HTML 시연 분기·부록 안내 포함. 실제 비행/가상 장면/센서 오류 분모와 설정 최적성 미입증 유지. 대본 본문에 교수/녹취/피드백 표현 없음.7~9분은 리허설 목표이며 실측 시간 아님. 문체 맞춤 스킬은 사용자 지정 스타일 적용에 사용했다.
- [ ] 실제 발표 PC의 PDF/HTML/MP4 재생 확인·본문 시간 측정·자기 말로 설명하는 리허설. 새 비행 실험은 진행하지 않음.

## 번호·핵심 강조 조정 (2026-10-14)

- [x] 승인된 구성과 차분한 스타일 유지. 본문01~07·부록B1~B5 번호를48px·굵기700으로 키우고 제목과 간격 확보.
- [x] 키 색상 `#245fa6` 하나로 A*·직접 구현·탐색 생성·2스텝/1초·첫 명령·반복 선택 핵심만 강조. 설계 흐름에 작은 화살표 적용. 색 배경 카드·그림자는 재도입하지 않음.
- [x] 생성 종료0, 브라우저22항목 통과(큰 굵은 번호·키 색상 추가), 13장 넘침0. 설계 흐름 슬라이드 직접 확인, diff 검사0. 로그 `path_planning_build_emphasis_20261014.log`, `path_planning_browser_check_emphasis_20261014.log`.
- [x] PDF 해시 불변. 내용·실험 수치·지도·비행 코드 변경 없음.
- [ ] 사용자 최종 확인·리허설 후 PDF 변환.

## 차분한 디자인·Noto Sans·목차·실제 상공 지도 (2026-10-14)

- [x] 사용자 지정 차분한 발표 스타일로 색 배경 카드·두꺼운 테두리·그림자 제거. 회색 선·네이비 글자 중심으로 변경. 표지 무번호, 본문01~07(표지 포함8장)·부록B1~B5 유지. 목차는 첫 본문에 문제정의→방법과 설계→선택 이유→검증으로 넣고, 기존 A*와 별도 구현 로직을 구분한다.
- [x] Noto Sans KR 보통·굵은 글꼴을 HTML 내부에 부분 포함. 그래프 글꼴도 동일 변경. 발표 PC의 별도 글꼴 설치·네트워크 글꼴 다운로드 불필요. 기존 한글 글꼴 CSS 이름 DeckKorean은 유지하되 실제 포함 소스를 Noto로 변경.
- [x] 원본 `metropolis_seed0.world`에서 새 상공 카메라 이미지1920×1080 촬영. 맵 생성기 미실행·원본 맵/모델 변경 없음. 렌더링 복사본의 배송 센서만 제거하고 카메라 추가/자산 경로 해석. 원본 SHA256 `9039ac7e019b4e0411a4988a18be3ea32a7223df854c09a72aef637f2e115f09` 불변. `artifacts/presentation_overhead_20261014/{capture.log,gazebo.log,map_projection.json,overhead_original_map.png}`에 로그·근거 보관. 촬영은 비행 검증이 아니다.
- [x] 실제 상공 카메라 영상 위 Matplotlib 경로 겹침 구현. 카메라 K·자세로 A* 높이22m 좌표와 실제 기록XYZ를 투영. 이미지/지도 해시·투영 조건을 발표 근거 JSON에 기록. 독립 지상 기준점 검증·실제 지리 항공사진은 아니며, 표시된 경로는 맥도날드 비행이고 캠퍼스 표시는 위치 안내다. 원시 좌표 CSV 유지.
- [x] 사용자 영상 질문 확인: 붉은 시험 기둥은 실행 중1회 배치한 고정 모델(`dashboard/obstacles.py:static=true`), 이동 장애물 시험이 아님. 우측은 RViz/실행 중 UI가 아니라 녹화 후 합성. 비행 중 실제 계획·위치 기록을 시점별로 저장해 사용한다. Candidates/valid/Replan/age/Plan ms/fps의 뜻을 README·발표 노트에 설명. 후보 그림은 일부 표시이고 계산 후보 수와 혼동하지 않는다.
- [x] 생성 종료0, 브라우저20항목 통과·13장 넘침0·구문/diff 검사0. 로그 `path_planning_build_design_20261014.log`, `path_planning_browser_check_design_20261014.log`. 처음 검사2회는 임시 Playwright 부재/브라우저 버전 불일치로 실패(종료1)했고 각각 missing_playwright/missing_browser 로그 보존. 새 임시 검사 패키지와 기존 로컬 Chromium을 `--browser-executable`로 사용해 통과. 프로젝트 패키지·인증·모델 변경 없음.
- [x] 촬영 전용 서버만 정리. 정상 종료 대기에서 멈춰 소유한 확인 PID3833을 강제 종료했고 촬영 이미지는 보존했다. PDF 해시 불변 검사 통과, 추가 비행 시험 없음.
- [ ] 사용자 디자인·내용 확인 및 실제 발표 PC 리허설 후 최종 PDF 변환.

## 10월16일 발표: 쉬운 설명·알고리즘 선정 이유 보강 (2026-10-14)

- [x] 표지·본문/부록 하단·전체 미리보기·근거 JSON의 발표 날짜를2026-10-16으로 통일. 실험 기록 날짜·기존 링크 파일명은 유지하여 발표일과 실험일을 혼동하지 않는다.
- [x] 사용자 지정 문체에 따라 본문3~5장 재구성: A*의 한두 문장 탐색 원리·선정 이유·입력/출력, DWA에서 착안한 자체 짧은 경로 후보 비교의 정의·사용 이유, 2스텝 선택의 절충과 한계 명시. 비교 알고리즘 RRT*도 선택 부록에서 간단히 정의.
- [x] 본문·대본·그래프에서 odom/velocity/yaw/Depth 등 표현을 실제 위치 기록·짧은 경로 후보·방향·거리 영상 등으로 풀어 쓴다. 알고리즘 이름은 정의와 함께 유지하며 원본 DWA를 완전히 구현했다고 주장하지 않는다. 코드 파일명·원자료 키·학술 출처는 정확성 때문에 변경하지 않는다. 자동 용어 치환이 '대기하다'까지 훼손한 것을 대본 검토에서 발견하고 단어 경계를 제한해 수정했다.
- [x] 본문8장·선택 부록5장·수식 제거·Matplotlib 원자료 그래프 유지. 95% 처리시간의 뜻, 목표 위치 오차, 비행·센서 시험 분모를 설명한다. 새 실험·비행 코드·맵 변경 없음.
- [x] 생성·브라우저 검사 종료0. 브라우저17항목(발표일/본문 쉬운 용어 추가), 13장 넘침0; PDF 해시 불변. 로그 `path_planning_build_20261014.log`, `path_planning_browser_check_20261014.log`; 최신 검사 JSON·근거 JSON은 기존 경로 갱신.
- [ ] 사용자 HTML 내용 확인·리허설 후 최종 PDF 변환. 아직 변환하지 않는다.

## 발표 그래프·수식·표지 수정 (2026-10-13)

- [x] 기존 SVG도 실제 기록에서 생성됨을 확인: `delivery_route.json:waypoints_xy`는 실제 A* 후처리 경유점, `flight_samples.json:positions`는 `/drone/odom`, `plans`는 `/planning/status` 수신 기록(`eval/check_dynamic_obstacle.py`). 기존 예측 그래프의 표시용 회전은 제거했다.
- [x] 그래프2개를 Matplotlib PNG로 교체. A*38점·odom6,340점 및 선택 예측31점을 원 World XY·m 단위·동일 축 척도로 출력. 평활화·회전·추가 궤적 점 생성 없음. 연결선은 기록점 간 선분이다. 예측 사례는 실제 실행 궤적이 아니며 회전 중 최초 조건 충족 계획1개를 선택했다(대표 통계 아님).
- [x] CSV5개 재읽기와 입력 배열의 완전 일치 assertion 통과. 생성기 및 `path_planning_evidence_20261012.json:plot_provenance`에 계획 인덱스2·선택 조건·원자료/CSV SHA256 기록. `plots_path_planning/`에 PNG·CSV 보관.
- [x] 본문·부록의 적분식·가중 비용식·후보 수 계산식을 기법 설명으로 교체. 알고리즘·예측범위·실측 수치와 한계는 유지. 표지는 차분한 네이비 `종합설계 / 경로설정`으로 축약, 본문8장 유지. 사용자 지정 문체의 두괄식 구성 유지.
- [x] 생성 종료0·브라우저15항목 통과·13장 넘침0·구문 및 diff 검사 종료0. `path_planning_build_20261013.log`, `path_planning_browser_check_20261013.log`; 검사 JSON은 기존 최신 경로 갱신. 표지·그래프 이미지도 직접 확인.
- [x] 기본 Python에서 NumPy2/시스템 Matplotlib 바이너리 불일치로 import 실패 확인(`_ARRAY_API not found`, `numpy.core.multiarray failed to import`). `/usr/bin/python3 -s`의 기존 NumPy1.21.5/Matplotlib3.5.1로 생성 성공. 프로젝트 패키지·설정 변경 없음. 환경 확인 로그 `path_planning_matplotlib_environment_20261013.log`.
- [x] PDF 해시 불변 검사 통과. 새 비행 시험·지도·비행 코드 변경 없음.
- [ ] 수정 HTML 내용 합의·발표 리허설 후 최종 PDF 변환.

## 이번 세미나 발표 구성 설계 (2026-10-12)

- [x] 이전 Compact HTML10장/약8~10분 구성과23장 V2의 역할 확인. 예전 수치·미완료 상태는 이번 자료에 그대로 복사하지 않는다.
- [x] 교수 질문→문헌 기반 선정→전역A*/N2 지역예측→실행·실패수정→동일코드 검증→영상→한계의 본문10장 초안 제안.
- [x] 사용자 승인: 이전 Compact 형식으로 명확한 정보전달·교수 피드백 대응 자료 제작 요청. 시간은 이전8~10분 기준의 가정이며 사용자 확인 후 축약 가능하다.
- [x] 이전 CSS를 재사용한 `path_planning_seminar_20261012.html`: 본문10장·질문용부록3장, 한글 글꼴·최신 비행영상 내장. 입력·판단·출력, N1/N2/N3 합성 비교, 정상4회/센서2회/추가녹화1회 분모 구분, 실패·정책값·미입증 범위 포함.
- [x] PDF13페이지·본문10장 미리보기·본문/부록 대본 생성. 기존 발표 파일은 덮어쓰지 않는다. PPTX는 이번 HTML 요청 범위에서 새로 만들지 않았다.
- [x] headless Chromium에서13장 글자넘침·footer침범0, 한글글꼴·1280×720화면맞춤·이동·부록·대본·내장영상metadata/구간재생/이탈정지 검사 통과. 초기 구간끝 검사는 timeupdate이벤트 이전의 판정으로 false였으며, 실제 정지까지 기다리도록 검사만 수정했다. 초기 실패 JSON/log 보존.
- [ ] 발표 PC에서 전체화면·음소거 영상 재생 최종 확인 및 발표시간에 따른 압축. 추가 비행 실험은 수행하지 않았다.

### 사용자 수정 요청 반영: 문제정의 → 답 중심 (2026-10-12)

- [x] 본문10장→8장, 비교·적분식 상세를 선택 부록으로 이동(부록5장). 과거10장/PDF 기록은 이전 초안의 이력이다.
- [x] 본문·부록·내장 노트·대본에서 교수/피드백/녹취/녹음/설명 위치 표현 제거. 자신의 의문에서 시작하며 각 장은 결론을 먼저 제시한다. 사용자 지정 양식·두괄식 문체 적용.
- [x] 주요 수치의 원자료 대조를 생성기 assertion과 `path_planning_evidence_20261012.json:numeric_audit`로 기록. 시험4회·센서2회·합성612회 분모, 기하 여유 하한과 표본 간 yaw의 한계 구분. 새 비행 실험이나 성능 개선 주장은 추가하지 않는다.
- [x] 수정본13장 넘침0, 본문8장·표현 제거·화면맞춤·영상·이동 등 브라우저12항목 통과(종료0). 로그 `docs/presentation/path_planning_browser_check_20261012.log` 및 JSON. 기존 초기 실패 로그는 보존.
- [x] PDF 기본 생성 중단, 명시적 `--pdf` 선택으로 변경. 브라우저 검사에서 기존 PDF 해시 불변 확인. 기존 PDF는 이전 초안으로 보존하며 최신 발표자료로 안내하지 않는다.
- [ ] HTML 내용 합의 및 발표 리허설 후 최종 PDF 변환. 현재는 변환하지 않는다.

## 문헌 기반 알고리즘 적용 (사용자 승인, 한정된 최종 v3 회귀 완료)

- [x] 범위: 바람·질량·추력·공기역학 제외. 기하 지도, 위치/yaw 운동학, 다음 좌표·명령 생성과 연속 실행을 설계한다.
- [x] 연구: 사용자 RRT* 논문, OMPL 최적계획 문서, CMU DWA 원논문과 state-lattice 문헌 대조. 원 DWA의 동역학/물리 제동 안전 보장을 재현했다고 주장하지 않는다.
- [x] 동일 정적 지도에서 전역 A*와 제한된 seeded RRT* 비교. 최종 비교 A*4/4, RRT*10/12(캠퍼스1/3), 탐색시간/길이 기록. A* 선택의 제한된 근거. 지형 전체 AABB의 출발점 차단과 초기 triangle clipping 입력 타입 오류는 실패자료 보존하고 수정했다.
- [x] 전역 A* 격자 탐색·충돌검사 pruning·새 경유점 생성 구현. 기존 하드코딩 목록의 자동 복사가 아닌 출발/목표와 SDF로 생성. 지역은 DWA에서 착안한 다중 구간 velocity-space rollout: 0.5s×N, 현재 속도/회전율에서 이어지는 곡선, 동일 적분기로 실행. 센서 시점 실제 odom으로 전방 비용지도 좌표 정합.
- [x] 동일 조건 H1/H2/H3 독립 기하 정답: 최종 `rollout_v4` 612선택, unsafe0·유한 후보 최소비용 일치。 전체 단위83/83 통과(`unit_final_v3.log`, 종료0)。 실제 ROS 센서 시험과 분리 집계한다.
- [x] 원 도시, 같은8개 핵심 소스의 최종N2 정상 네 목적지 각1회, 도착·전체 궤적·mesh·실제 yaw 연속성4/4 통과。 최대 도착오차1.249m(기준2m), 실제 최대yaw변화2.000°/odom표본。 개발·교체 전 성공과 합산하지 않는다.
- [x] 서경대 캠퍼스 목적지 최종 v3 통과: 도착오차0.725m, 최종origin z=12.410m, 관측표면 약12.060m, 전체 mesh겹침0。 개발 v3의 mesh5표본 실패는 보존하고 기체 감사 크기를 줄이지 않았다.
- [x] 실제 ROS 전방 센서 fault6종 후 정지/복구·도착1/1, 하방손실 약30s hover후 예상ABORT1/1。 정지 측정창 최대이동0m。 원래 down runner종료1은 그대로 보존, 기대결과6/6의 회귀 집계기만 종료0이다.
- [x] 최종6회 primitive56,591표본 관통0, 각110개 mesh표면 겹침0, primitive 보수적 기체 여유 하한 최소0.483m。 지도·manifest·8개소스×6회 +도시asset409개 =checksum469개 통과。 원본 맵 SHA256 `9039ac7e019b4e0411a4988a18be3ea32a7223df854c09a72aef637f2e115f09` 유지。
- [x] 일반 `run_city_demo.sh`가 기존 seed0를 재생성하지 않고 목적지별 A* 경로만 생성하도록 연결。 shell 문법 통과, GUI실행기 자체 새 E2E는 미수행이며 최종비행은 전용 평가 실행기로 확인했다.
- [x] Obsidian 노트 `경로생성_알고리즘선정과_N스텝_검증_20261011.md`에 선정·식·스텝·실패·최종실측·한계 반영。 이전 노트 상단에 교체 후 문서 링크를 추가했다.
- [x] 최신 고정 소스에서 H1/H2 전 목적지 반복, 장애물, 센서 오류 검증 및 H3 네 목적지 선별 비교 완료. H3 캠퍼스 도착 실패를 포함해 8회 전부 보존. H1/H2 반복 시험은 각17회이며 서로 합산하지 않았다. 다른 시작점·가중치 공동 최적화는 미실시/미주장.
- [x] 최종v3와 동일 비행 소스의 새 영상 재녹화·도착·전체궤적·mesh·회전·표시·디코딩 검사 완료(2026-10-12). `artifacts/metropolis_rollout_video_20261012/metropolis_planning_evidence.mp4`, 1280×720/131.167s, 도착오차0m, primitive/mesh겹침0, yaw최대1.267°/표본. 실제원본22.066fps/2,895개, 출력30fps CFR/hold1,223개·원본183개 출력미선택(원본보존), 전체디코딩오류0. 표시검사1,708개 불일치0·실제pose대응245/245. 최종회귀6회와 녹화1회는 분리한다. 기존20261009 영상은 이전 구현으로 유지.
- [ ] 사용자 장애물 배치 UI 확장·임의고도 클릭 목적지 시나리오。 미래 범위。

버전별 진행: `final_stack` H1은 직진 비용 편향으로 도착 실패(692.213m), raw runner1. 집계기 인자 오류도 보존. 방향 비용0.35→1.0과 반대 방향 목표 회귀 시험을 추가한 `final_stack_v2`는 정상5/6, 전방 fault복구1/1, 하방 예상ABORT1/1로 기대결과7/8·전체종료1. 써브웨이가263.492m 오차/시간 초과로 실패했다. 캠퍼스는0.962m/mesh겹침0으로 최초 최종스택 통과. v2 전체80개 map/source checksum 일치 기록을 소스 변경 전에 보존했다.

써브웨이 근처 합성 반례의 실패 회귀를 추가하고 `첫 실행 구간에서 목표 진행 또는 방향 개선`을 요구하는 비지연 조건을 적용했다. 전체 horizon의 나중 구간만 개선하고 첫 구간을 계속 정지시키는 receding-horizon 문제를 수정했다. `final_stack_v3 --default-only`의 같은최종코드6회 기대결과6/6 통과。 v2 N1/N3 실제 비교는 수정 전 참고자료이고 v3와 합산하지 않는다. v3 집계기 최초 문법 오류(비행 시작 전 종료1)는 `final_stack_v3.log`, 수정 재개/정상완료는 `final_stack_v3_resumed.log`에 보존。

## 발표 전 추가 확인: 예측 스텝·시험 목적지·실제 회전 연속성 (이하 일부 내용은 알고리즘 교체 전 이력)

- [x] 피드백 재대조: 다음 위치 명령·한/두 구간 앞 예측·실시간 갱신·부드러운 실행을 확인했다. 전역 A*는 known city map의 전체 경로를 맡고, velocity-space rollout은 현재 상태에서 짧은 이동/회전 명령을 재계획한다. 현재 모델은 운동학적이며 바람·힘 기반 동역학이나 이동 장애물 미래예측은 아니다.
- [x] 사용자 PDF 읽기: `C:\Users\hyuneun\Downloads\200000814356_20261011172937.pdf`, 박유림(한국항공대학교, 2024), 「RRTstar 알고리즘을 활용한 장애물 밀집 환경에서의 UAM 경로생성 연구」. 본문12~24쪽 RRT*·샘플링/재연결, 26~28쪽 pruning·선회반경 기반 원호 smoothing, 39~44쪽 결과·한계 확인. 고정300m 고도 경로 사례이며 상승/하강 3D RRT*는 향후 연구다. 트리 확장 거리와 시간 예측 horizon을 혼동하지 않는다. 논문의 UAM 속도·분리거리·선회반경을 소형 드론에 그대로 복사하지 않는다.
- [x] 알고리즘 역할·근거: 정적 known-city 전체 경로는 A*, 현재 odom/속도/회전율과 Depth 비용지도에 대한 짧은 N-step rollout은 자체 구현으로 분리했다. RRT*는 동일 지도 비교에서 A*보다 도착 신뢰도가 낮아 채택하지 않았다. 최종 selected settings는 H2(0.5초×2구간)이며 H1/H2 반복시험, H3 선별시험을 `CONTROL_VALIDATION_20261029.md`에 기록했다.
- [x] 최종 실행은 첫 명령만 적용하고 새 odom에서 재계획한다. H1/H2/H3 모두 실제 odom 방향 변화 감사 통과 사례에서 최대 3.497°/표본(H1), 2.400°/표본(H2/H3); H1/H2 full campaign은 각17/17 expected outcome 통과. 5° 기준은 시각적 점프 정책이지 실기체 yaw 가속도 인증이 아니다.
- [x] 목적지·도착 검증: H1/H2 각4개 목적지(맥도날드/civic/지하철/서경대 캠퍼스) 정상3회씩 수행. H1/H2 각각 16회 착륙, 목표 오차 최대1.249m(2m 기준), 추가 하방 고장1회는 기대 중단으로 분리. H3 캠퍼스는 7.990m 오차로 미도착 처리.

## 센서 누락·착륙 목표 범위 수정 및 재검증 (2026-10-11, 완료·범위 한정)

- [x] NaN/0/near-clip/전체Inf/유한 관측 없는 열과 미관측 경로의 안전 대기 정책. 반복 stamp는 source 나이를 갱신하지 않음. 새 무효 프레임은 캐시 목표 즉시 폐기.
- [x] 목적지 1.5m 내 실제 안전 픽셀 선택·관측된 목표 medoid·제어기 이중 범위 검사. Depth 표면 상대 거리와 Depth 시점 odom yaw로 픽셀→world 변환.
- [x] 유효 후보/센서가 없거나 오래되면 하강 중지, 연속30s 무유효 시 ABORTED (LANDED 금지). 저고도 중앙하강 fallback 제거.
- [x] 센서 실패·목표 밖 메시지·안전영역 구멍·캐시/오래된 목표·yaw·희소 near 반환의 회귀 단위 시험 구현. 실제 ROS 입력 오류/중단 검증은 아래 비행 항목과 별도.
- [x] 기존 맵에서 맥도날드/civic_plaza/써브웨이 각2회: 정상 도착·궤적6/6 통과. 오차0.000/1.249/1.054m, 기본 충돌체 외곽 여유 하한의 최솟값0.477m. 실제 Depth/odom과 110개 mesh 감사 분리.
- [x] 실제 ROS 입력 오류 시험: 전방6종 정지 평가창 변위0m, 복구 후 추가 비행 도착. 하향 센서 상실은 약30s 정지 후 ABORTED, z=12m 유지·착륙 아님. 의도된 원 비행 실패 종료1 보존.
- [x] 전체 단위63/63, 합성1,943개 unsafe0·gate종료0. 정상 합성1,938개 중 선택1,689/정지249, 후보 비용 최소 불일치0. 실제 센서/비행 시험과 분모 구분.
- [x] 8개 동일 비행 소스 manifest 및 맵/자산 총473개 해시 대조 통과. 원 도시 맵과409개 자산 유지. 전체8회 궤적 표본84,172개에서 감사 범위의 기본 충돌체 관통/mesh 표면 겹침0. 프로토콜 기대 결과8/8, 정상 도착 분모는6회로 별도.
- [x] 이전 실패 자료 보존, 최신 Obsidian 노트 `docs/경로생성_최종구현과_교수피드백_답변_20261011.md` 14절과 첫 판정 갱신. 전체 로그 `artifacts/path_policy_fix_20261011/final_v5/`, 종합 `policy_regression.json`, 해시 `integrity_check.json`.
- [ ] 미해결: 임의 도시/이동 장애물 일반화, 저고도 현재 FOV 밖 새 위험, 물·연약지면 의미 안전성, 센서 물리 교정·실기체 동역학/접지, 모든 설정의 공동·전역 최적성. 이번 승인 범위의 수정은 완료했지만 이 항목은 검증했다고 주장하지 않는다.

1.5m 후보 반경은 기존 도착 허용2m에서 0.5m를 남기는 정책 여유이며 최적값이라고 주장하지 않는다. 수정된 정책의 보수적 정지/중단도 실패 없이 도착한 비행과 구분한다.

개발 버전: `artifacts/path_policy_fix_20261011` 바로 아래 실행은 원자료를 보존하되 최종 동일 코드 반복 분모에 넣지 않는다. 첫 관찰 로거의 teardown ExternalShutdownException은 전용 예외 처리로 수정했으며 비행 판정 오류와 구분한다. 개발 버전 써브웨이는 두 번 안전 중단했지만 도착 실패다. DINO 질감 군집을 기하 안전성의 필수 조건으로 쓰던 문제를 수정: 관측된 지면 높이와 전체 원형 footprint의 Depth 평탄도를 필수 조건으로, DINO는 선호 점수로 사용한다. 지면 높이 제한·저고도 정적 표면 기억의 범위는 최종 노트에 명시한다.

`final_v3` 개발 회귀에서도 civic_plaza는 오차1.231m지만 저고도 정지 후 ABORTED로 실패했다. 맥도날드와 써브웨이는 도착했으나 서로 다른 후보 검증/실행 목표의 불일치를 발견하여 최종 성공률에는 합치지 않는다. 제어기가 실제 하강 목표를 `/landing/executed_target`으로 보내고 탐지기는 과거 전체 footprint 관측 증명에 속하는 그 좌표를 현재 Depth로 재검증하도록 보강했다. 임의 좌표 평균이나 검증되지 않은 anchor는 허용하지 않는다.

목표 공유 수정의 `final_v4` civic_plaza 확인 비행은 도착오차1.249m로 착륙 통과했다. 잘못 붙어 있던 반복 `[클릭]` 로그의 위치와 코드 설명을 정리하고 탐지기 callback 단위 시험을 추가한 최종 버전은 `artifacts/path_policy_fix_20261011/final_v5`에서 동일 코드 재검증을 완료했다. 프로토콜은 목적지 3곳×2회, 전방 입력 오류 6종을 한 비행에 주입, 하향 센서 상실 시 안전 중단 1회다. 안전 중단을 도착 성공에 포함하지 않는다. 종합 실행 종료0, 의도된 down_fault_abort 원 비행 종료1이며 로그를 보존했다.

## 안전성·수치 최적성 추가 검증 (2026-10-11, 검증 프로토콜 완료·결함 미해결)

- [x] 기존 도시 맵 유지, 실험용 설정 주입과 장애물 거리/목적지 옵션 추가. 기본 동작은 보존.
- [x] 도착 허용 오차 2m, 여러 장애물 거리와 목적지에서 실제 Depth/odom 비행 검증: 총 11회, 도착·궤적 9/11 통과. 맥도날드 9/9, civic_plaza 0/1 (3.016m), 써브웨이 0/1 (6.553m). 두 실패 runner 종료 코드 1, 원자료 보존.
- [x] 기하 합성 관측의 독립 정답으로 설정 sweep 및 센서 실패 사례 검증 (실비행과 분리): 19설정×22장면 + 별도 19×80장면 = 정상 1938개 선택 시험에서 unsafe 0. 기본 설정 센서 adversarial 5개 중 unsafe 4. 안전성 gate 종료 코드 1, 실패 은폐하지 않음.
- [x] 도시 mesh 110개를 포함하는 추가 기하 감사 및 감사기 자체 시험: 4개 단위 시험 통과, 기준 감사와 공간 bin 캐시 감사 결과 동일. 동일 도시 궤적 프로파일 58.071s→1.709s (비행/계획 알고리즘 변경 아님).
- [x] 동일 장애물 좌표 18/22/26m 조건에서 기본/팽창0.8/격자0.25의 9회 비교. 세 그룹 각3/3 통과. 경과 중앙값 120.216/120.671/124.234s, 최소 중심→표면 2.307/2.101/2.021m, 계획 중앙값 18.794/18.610/34.883ms. 기본값 유지의 제한적 근거, 전역 최적성 미입증.
- [x] 모든 원자료·실패·중단을 보존하고 최신 경로생성 노트 13절에 조건/수치/판정/실패 원인/후속 수정 범위 추가.
- [x] 마지막 궤적 끝점 누락·빈 궤적 통과를 감사기에서 보강. 원본 결과를 유지하고 `*_with_endpoint.json`으로 11회 재감사. 관련 단위 시험 총33개 통과(종료 코드0).
- [x] 센서 invalid/far-clip 및 미관측 안전 대기 정책: 이후 사용자 승인으로 수정·회귀 완료. 상단 2026-10-11 수정 후 결과 참조; 이 절의 반례/gate종료1은 수정 전 기록이다.
- [x] 착륙 후보 목표 범위/불가능 시 중단 정책: 이후 승인으로 1.5m 후보 범위·2m 도착 기준 적용, 세 목적지 각2회 재시험 완료. 상단 결과 참조.
- [ ] 무작위 순서·조건별 반복·여러 시작점·더 많은 목적지·설정 공동 탐색/통계 검증. 실기체/동역학/접촉 지지력은 검증 범위 밖.

원자료: `artifacts/path_validation_20261011/`. 전체 실행 로그는 파일에 저장한다. 이번 결과는 전역 안전성 증명이 아니며, 기본 파라미터 변경은 검증 결과를 보기 전에는 하지 않는다.

최종 판정: `validation_summary.json`의 `overall_validation_passed=false`. 끝점 포함 box/cylinder 114,743표본 관통0, 11회 mesh 표면 겹침0, 전체의 보수적 기체 여유 하한 최소1.521m. 그러나 도착 실패2회와 합성 센서 실패4개가 남아 **전체 안전성/도착 검증 통과가 아님**. 원본 맵·manifest·비행 코드 hash 및 409개 `.dae` asset 보존 확인. 기본 파라미터는 그대로 유지.

중단/재개 기록: 완료 도시 비행 `base_a22`, `base_a18`은 재실행하지 않고 보존한다. 결과가 없는 `base_a26`의 중단 자료는 `base_a26_interrupted_01`로 이동하고 새 시험을 실행한다. 중단 시 시뮬레이터/평가 프로세스는 남아 있지 않았음. 중단은 성공·실패 시험으로 집계하지 않고 별도로 보고한다.

## 경로생성 중심 Obsidian 최종 기록 (2026-10-11)

- [x] 최근 요청의 완료/미검증 범위와 수치 근거를 코드·원자료에 다시 대조.
- [x] 지정 녹취 `정릉동 2.txt` 확인: 드론 발표가 아닌 8분45초 이미지 검색 논의임을 명시.
- [x] 기존 출처 `새로운 녹음 25.txt`의 실제 드론 발표 후반부와 교수 질문을 타임스탬프로 대조.
- [x] Obsidian vault `docs/`에 단일 최신 노트 `경로생성_최종구현과_교수피드백_답변_20261011.md` 작성. 실제 p0/p1/p2 사례, 비용식, 파라미터 분류, 실패 2회/수정 후 동일 코스 4회 통과, 교수 답변, 미검증 항목 포함.
- [x] 예전 기술 문서·피드백 설계안에 최신 노트 안내를 추가하여 시점 혼동 방지.
- [x] 관련 테스트 25개 재실행 통과. 새 비행 시험을 수행한 것은 아님.

문체 참고 연결 도구는 현재 제공되지 않아 검색된 사용자 문체를 적용했다고 주장하지 않았다. 요청 목적에 맞는 명확한 한국어 기술 기록으로 작성했다. 교수 원문 출처 불일치는 해결하지 않은 것으로 숨기지 않고 문서에 명시했다.

## 영상 설명력·연속성 개선 요청 (완료)

- [x] 빨간 장애물: 시험 도중 생성한 3×3×32m 정적 박스. 이동 장애물이 아니며 비행 종료 후 삭제한다.
- [x] 기존 영상 원인 점검: 15fps, 실제 이동 0.267m/tick, 계획 간 yaw 변화 최대 97.8°(경유점 전환 포함). 붙박이 chase camera가 순간 yaw를 그대로 보여준다. 기존 H2 후보 15개 확인.
- [x] 드론 제어·계획기는 그대로 두고 관찰 카메라만 부드럽게 추적, 카메라 요청 30Hz. 실제 원본 수신 26.673fps 측정.
- [x] 실제 후보/선택 2스텝/첫 실행 목표/실제 궤적을 별도 패널에 표시. 회색/빨강 후보, 노랑 첫 실행 구간, 초록 점선 두 번째 예측 구간, 파랑 odom 궤적. 15개 후보를 실제 토픽에서 읽는다.
- [x] 드론을 가리는 HUD 제거. 왼쪽 카메라 전체 960×600 픽셀을 위/아래 자막과 오른쪽 패널 밖에 배치. 회피/도심/착륙 미리보기 직접 확인.
- [x] 실제 원본 수신 fps/중복·누락/계획 2스텝·실행 목표 대응을 수치로 검증: 원본 3310개, 센서 stamp 중복 0, writer drop 0. CRUISE 정상 계획이 들어간 1698개 원본에서 3개 경로점, 첫 실행 목표==경로점1, 구간 길이 4m+4m 불일치 0.
- [x] 도시 비행 사전 통과 후 개선 영상 녹화·감사·시각 확인·전달. 아래 결과.
- [ ] 사용자 장애물 배치 UI 확장은 미래 항목으로 유지 (이번 완료 조건 아님).

결과: `metropolis_evidence_check_20261009` 사전 시험 118.707s, 목표거리 0.653m, 전체 감사 관통 0. `metropolis_evidence_record_20261009` 녹화 시험 121.922s, 목표거리 0.533m, 최종 z=0.440m, 전체 감사 10325표본 관통 0, 감사 대상 수평 표면 최소 여유 4.239m. 두 실행 통과(동일 코스 2/2); 전체 도시 일반화는 미검증. 최초 관찰 카메라 노드의 정상 종료 시 ExternalShutdownException 로그는 처리 코드를 추가했다.

녹화 시험 계획 OK 258회, NO_SENSOR 대기 5회, 방향 전환 계획 8회, 계획시간 median 19.477ms/p95 25.290ms. H2는 움직이는 장애물의 미래 위치 예측이 아니라 현재 Depth 비용지도에 대한 짧은 기하 후보 평가와 첫 스텝 재계획이다. 드론 제어/비행 동역학을 보간하거나 바꾼 영상이 아니다. 추가 모델은 collision/visual이 없는 관찰 카메라뿐이다. 맵/manifest/비행 코드 sha256 검사 통과.

주 전달 영상: `artifacts/metropolis_evidence_record_20261009/metropolis_planning_evidence_native.mp4`. 1280×720, 123.990s, 42,086,808 bytes, 평균 약 26.67fps의 VFR. 저장된 3310 원본 모두 출력 포함(ffprobe nb_read_frames=3310). 센서 timestamp 간격을 10ms 정밀도로 사용, 인위적 중간 프레임 생성 없음. 원본 간격 p95=60ms이므로 항상 정확히 30fps인 센서라고 주장하지 않는다. H.264 level 4.2. 전체 디코딩 검사 `native_decode_precise.log` 오류 0 bytes.

보조 30fps CFR 파일 `metropolis_planning_evidence.mp4`도 정상/디코딩 오류 0. 고정 간격 변환에서 반복 출력 891프레임이 있어 주 전달은 모든 원본을 포함한 VFR 파일로 선택했다. `native_timing_metadata.json`의 cfr_reference_*는 보조 파일 수치이며 주 영상의 프레임률이 아니다.

인코딩 중 실패도 보존: 시스템 FFmpeg 4.4에서 fps_mode/concat option 미지원으로 2회 실패, FFmpeg 7에서 -r과 VFR의 상충 옵션으로 1회 실패. 원본 저장 프레임을 재사용해 해결, 비행을 반복하지 않았다. 최초 null 디코딩 검사 2회는 출력 timebase 반올림에 따른 DTS 경고가 발생했으며, -vsync 0 -enc_time_base -1로 원본 timestamp를 유지한 전체 디코딩 검사는 오류 0이다. FFmpeg 7.0.2는 imageio-ffmpeg 0.6.0을 `/tmp/safe_landing_video_deps`에만 설치해 사용했고 시스템 설치는 바꾸지 않았다. 참고: https://ffmpeg.org/ffmpeg-formats.html#concat

관련 테스트 25개 통과(카메라 방향 wrap/속도 제한, HUD가 카메라 하단 중앙을 가리지 않는 시험 포함). 새 프레임/토픽 데이터/미리보기/합성 원본 보존. 커밋/푸시 없음.

재현:

```bash
VIDEO_EVIDENCE=1 bash eval/run_metropolis_obstacle.sh artifacts/<새-관찰-검증-폴더>
VIDEO_EVIDENCE=1 bash eval/run_metropolis_obstacle.sh artifacts/<새-관찰-영상-폴더> record artifacts/<통과-폴더>/flight_check.json
python3 eval/encode_native_evidence.py artifacts/<관찰-영상-폴더> --ffmpeg <FFmpeg-7-실행파일>
```

## 사용자 정정: 기존 도시 맵에서 다시 검증 (2026-10-09 완료·초기 실패 기록 보존)

앞선 회랑 영상은 요청한 시연의 완료 결과가 아니다. 사용자 의도는 서경대학교·맥도날드가 있는 `worlds/generated/metropolis_seed0.world`다. 원본 맵을 재생성하거나 변경하지 않는다.

- [x] PlannerConfig의 수치 변경이 기존 HEAD 대비 없음 확인. 전방 FOV 1.5rad와 기체 규격은 두 맵 동일.
- [x] 비용함수·장애물 기억 변경은 회랑 실험에서 도입되어 도시 맵 재검증이 필요함을 명시.
- [x] 기존 맵/manifest hash를 기록하는 도시 전용 실행기 구현. 물류센터(-210,-88)→맥도날드(172,68).
- [x] 사용자가 지정한 `artifacts/metropolis_tour/contact_sheet.jpg` 직접 확인. tour/city.waypoints.json은 generated/metropolis_seed0.waypoints.json과 동일. 월드 XML도 mesh 폴더 경로를 정규화하면 동일.
- [x] 기존 도시에서 비행 중 장애물 배치·실제 Depth·재계획·착륙·궤적 검사: 시간 정합 수정 후 세 번째 도시 시험 통과. 121.849s, 최종 목적지 거리 0.759m, 최종 z=0.440m, 전체 감사 10249표본 관통 0. 원자료 `metropolis_obstacle_check_synced_20261009`.
- [x] 위 도시 비행 통과 후 도시 맵에서 재실행 녹화·검증·영상 전달: `artifacts/metropolis_obstacle_record_20261009/metropolis_mcdonalds_delivery.mp4`.
- [x] 도시 결과 및 한계 기록 (아래). 고도 12m 캠퍼스 착륙은 별도 미검증.

첫 도시 실행 `artifacts/metropolis_obstacle_check_20261009`: 착륙 상태/순항은 통과했지만 전체 고도 감사 14개 실패 표본, 따라서 전체 시험 실패로 기록한다. 맥도날드 앞 slab 상단 z=0.14m, 기체 중심 목표 z=0.30m, 발 최저점 -0.20m로 약 4cm 잠김. 하향 센서 z=-0.12m와 선택 픽셀 Depth에서 표면 z를 추정하여 표면+0.30m 목표를 발행하고 SCAN의 z 중앙값을 유지하도록 수정 중. 원본 도시 맵은 변경하지 않는다. 두 맵 메시 에셋 404쌍의 hash도 전부 동일.

전체 고도 감사의 수직 치수도 모델의 실제 시각 형상과 대조했다: 최저 발 -0.20m, 최고 canopy +0.085m. 대칭 반높이 0.20m에 z 양자화 여유 0.05m를 더한 0.25m를 사용한다. 기존 0.30m 감사 결과도 덮어쓰지 않고 보존한다. 수치 조정의 근거는 실제 SDF 형상이며 통과시키기 위한 임의 축소가 아니다.

두 번째 수정 검증 `metropolis_obstacle_check_fixed_20261009`도 최종 z=0.30m, 전체 감사 6개 실패 표본으로 실패했다. 별도 정지 센서 검증 `metropolis_depth_probe_20261009`: odom z=12m, 중앙 Depth=11.740m → 센서 오프셋 -0.12m를 반영한 표면 z=0.14m 확인. 하강 중 최신 odom과 과거 Depth를 혼합하는 문제를 제거하기 위해 Depth timestamp에 0.05초 이내인 odom 이력을 대응시키고, 대응이 없으면 목표 발행을 보류하도록 수정했다. 유효 후보가 없는 SCAN은 목적지 z=0.30m로 폴백하지 않고 대기를 유지하도록 수정했다.

`run_result.json`이 비행/순항 단계와 전체 고도 감사를 합친 최종 성공 판정이다. 앞선 두 실패 실행의 `flight_check.json`에는 순항 단계 passed=true가 있지만 전체 시험은 실패이며, 원본 JSON을 바꾸지 않고 별도 종합 판정을 저장했다.

## 수치의 근거와 적용 범위

| 값 | 근거 | 범위 |
|---|---|---|
| 전방 FOV 1.5rad | 두 맵 SDF의 같은 센서 | 기체 센서 규격 |
| 수평 감사 반경 0.45m | 모터 위치 ±0.21m, 프로펠러 반경 0.15m의 외접원 | 드론 시각 형상 외곽 |
| 격자 0.5m, 팽창 1.2m, 4m 스텝, 가중치 | 기존 HEAD와 동일한 설계 기본값 | 경험적 설정, 최적값/모든 도시 경로에 대한 보장 아님 |
| 순항 22m, 스캔 12m | 기존 지면 목적지 미션 설정 | 높은 캠퍼스 배송 미검증 |
| 착륙 중심 높이 표면+0.30m | 하향 센서 z=-0.12m와 Depth/odom 시점 정합. 발 최저 -0.20m에서 약 0.10m 여유 | 맥도날드 slab 높이 0.14m에서는 목표 0.44m |
| 배치 보호 8m | 임시 장애물 배치 제한 정책 | 회피 성공을 보장하는 수치 아님 |

## 지정 도시 맵 최종 결과

- 맵: 사용자의 metropolis_tour와 manifest/월드 형상/404 mesh 에셋 동일. 기존 generated 도시 맵/manifest의 실행 전후 sha256 동일, 재생성·수정 없음.
- 경로: 물류센터(-210,-88)→도심 경유점→맥도날드(172,68), 비행 중 초기 전방 22m에 3×3×32m 장애물 하나 배치. 근접 배치 거부·생성·Depth 관측·회피·본 서버 소유 장애물 삭제 모두 확인.
- 도시 전체 시험: 수정 전/첫 수정 2회 실패(착륙 바닥 관통), 시간 정합 수정 후 사전 검증 1회와 녹화 1회 통과. 전체 4회 결과와 수정 후 2/2 통과를 구분한다. 다른 노선 일반화 성공률이 아니다.
- 녹화 실행: 종합 판정 `run_result.json` overall_passed=true. 착륙 상태까지 121.013s, 최종 (171.954,68.408,0.440)m, 목적지 거리 0.410m. 바닥 z=0.14m·발 최저 -0.20m 기준 약 0.10m 발 여유. 순항/전체 고도 감사 수평 표면 최소 여유 2.683m, 10263표본 관통 0, 수평 감사 반경 0.45m. 기체 외곽을 빼면 감사 대상 수평 여유 약 2.23m.
- 계획 상태 OK 255회, 초기 NO_SENSOR 대기 7회. 방향 전환 계획 6회. 계획시간 median=19.305ms, p95=27.146ms.
- 영상 122.467s, 1280×720, 15fps, 18,253,496 bytes. 전체 ffmpeg 디코딩 오류 로그 0 bytes. 실제 도심과 맥도날드 프레임 시각 확인 완료.
- 코드 관련 pytest 22개 통과. JS/Python/shell 문법과 git diff 공백 검사 통과. 실패 실행 원본/종합 판정 보존. 커밋/푸시 하지 않음.
- 감사는 명시 SDF box/cylinder만 포함하며 mesh/model:// include 전체와 동역학적 접촉을 모두 증명한 것은 아니다. 위치 지정 제어의 기하 검사다. 캠퍼스는 같은 맵에 있으나 이번 목적지는 맥도날드이며 캠퍼스 배송·임의 장애물·모든 도시 노선은 미검증.

재현 (기존 맵 그대로):

```bash
bash eval/run_metropolis_obstacle.sh artifacts/<새-도시-검증-폴더>
bash eval/run_metropolis_obstacle.sh artifacts/<새-도시-영상-폴더> record artifacts/<통과-검증-폴더>/flight_check.json
```

record 모드는 도시 파일 경로와 비행 단계 passed, 전체 고도 collision_free를 모두 검사한다. 실행 중 shell 스크립트를 수정하지 않는다.

## 범위와 완료 조건

대시보드 지도 클릭으로 실제 Gazebo 장애물을 생성하고 본 서버가 생성한 장애물만 삭제한다. 기체 가까이 배치를 거부하고 센서·계획·비행 결과를 별도로 검증한다.

- [x] 중단 기록 확인: 기존 태스크의 마지막 요구는 실시간 장애물 배치 기능.
- [x] 활성 Goal 생성 및 체크리스트 기록.
- [x] 토큰 절약 작업 규칙을 루트 AGENTS.md에 기록.
- [x] Codex 공식 지원 출력 제한 3000 적용 (기존 사용자 설정 백업 후 설치; 다음 세션부터 적용).
- [x] 지도 배치 모드, 장애물 표시, 전체 삭제 버튼 구현.
- [x] Gazebo spawn/delete 연동, 유한 좌표·지도 범위 검사 구현.
- [x] 최신 odom 필수, 장애물과 기체 외곽 사이 최소 8m 배치 제한 구현 (보수적 외접원 사용).
- [x] API/안전 제한/실패 처리 시험: 관련 16개 pytest 통과. JS 문법·Python 컴파일·shell 문법·diff 공백 검사 통과.
- [x] 실제 Gazebo 생성·삭제와 Depth 변화 검증: 첫 실행 생성 후 중앙 Depth 99.7→20.3m, 가까운 배치 거부, 생성 모델 삭제 성공.
- [x] 실시간 배치 후 경로 재계획·목표 도달·궤적 관통 검사: 첫 실행 122.127s에 LANDED, 최종 목표거리 4.450m, 방향 전환 계획 9회, 표면 여유 3.413m, 반경 0.45m 관통표본 0.
- [x] 결과·한계·재현 명령 기록 (아래 및 dashboard/README.md).
- [x] 사용자의 조건: 먼저 비행 시험 통과 후 동일 조건 재실행 녹화, 녹화 실행도 감사. 아래 MP4 전달.

첫 실행 원자료: `artifacts/dynamic_obstacle_check_20261009/flight_check.json`, `flight_samples.json`, `audit_world.world`, `planner_summary.json`. 실행 중 스크립트 수정으로 마지막 shell 요약 단계는 구문 오류 종료했다. 비행 감사 JSON은 이미 저장되었고 요약은 별도 재실행했다. 녹화 실행에서는 실행 중 shell 파일을 수정하지 않는다.

## 완료 결과

| 측정 | 사전 검증 | 통과 후 녹화 실행 |
|---|---:|---:|
| 착륙 확인까지 측정시간 | 122.127s | 105.758s |
| 최종 목적지 거리 | 4.450m | 2.054m |
| 배치 뒤 방향 전환 계획 | 9회 | 9회 |
| 순항 표면 최소 여유 | 3.413m | 3.413m |
| 전체 고도 궤적 표면 최소 여유 | 3.413m | 3.209m |
| 전체 궤적 관통 표본 | 0/8658 | 0/7843 |
| 근접 배치 거부 / 생성 모델 삭제 | 통과 / 통과 | 통과 / 통과 |

녹화 실행 H2 계획 152회 모두 OK, 계획시간 중앙값 15.713ms, p95 19.927ms. 녹화 MP4는 `artifacts/dynamic_obstacle_record_20261009/dynamic_obstacle_delivery.mp4`: 107.467초, 1280×720, 15fps, 14,485,384 bytes. ffprobe 및 전체 ffmpeg 디코딩 검사 통과(오류 로그 0 bytes). 배치 후 비행 장면과 하강 장면을 시각 검토했다.

관련 pytest 17개 통과. Python 컴파일, JS 문법, shell 문법, git diff 공백 검사 통과. 커밋/푸시는 하지 않았다.

재현:

```bash
bash eval/run_dynamic_obstacle.sh artifacts/<새-검증-폴더>
bash eval/run_dynamic_obstacle.sh artifacts/<새-영상-폴더> record artifacts/<검증-폴더>/flight_check.json
python3 eval/audit_full_flight.py artifacts/<영상-폴더>
```

중요한 범위: 이번 2회는 동일 시작점·동일 회랑·전방 22m에 박스 1개를 API로 배치한 검증이다. 모든 목적지, 임의 위치/개수, 이동 장애물에 대한 성공률이 아니다. 검사 대상은 월드에 명시된 박스·원통이며 model:// include 메시 내부 충돌체와 착륙 표면 전체는 제외한다. 최소 표면 여유는 장애물 표면에서 기체 중심까지 거리다. 반경 0.45m를 빼면 녹화 실행에서 검사 대상 기체 외곽 여유는 약 2.76m다. 전체 고도 감사는 z 양자화 오차를 보수적으로 처리한 반높이 0.30m를 사용한다. Gazebo 위치 지정 제어이며 실기체 시험이 아니다.

토큰 설정은 `~/.codex/config.toml`의 `tool_output_token_limit=3000`; 백업은 `config.toml.before-token-efficiency-20261009`. 새 세션에 적용된다. 루트 AGENTS.md의 검색·중복 읽기·로그 요약 규칙은 이 프로젝트 후속 작업에도 적용된다. Claude 환경변수/ccusage 설치와 임의 MCP 비활성화는 하지 않았고, 절감률을 측정한 것으로 보고하지 않는다.

## 기존 근거 (새 실험 아님)

- `docs/results/path_planning_20261006/matrix_summary.md`: 동일 회랑 시작 y=-3,0,+3m. H1 0/3, H2 2/3, H3 2/3 안전 성공; 각 horizon 관통 없음 3/3. 다른 배치로의 일반화 미검증.
- `artifacts/obstacle_delivery_final_20261006/planner_summary.json`: H2 정상 계획 153회, 방향 전환 18회, 중앙값 20.408ms, p95 30.266ms. 목표거리 9.579m, SDF 명시 충돌체 17개에 대한 표면 여유 1.546m, 기체반경 0.45m, 관통표본 0개. 순항 궤적 감사와 최종 착륙은 별개.
- 이 프로젝트는 Gazebo odom + 위치 지정 제어다. 실기체 동역학·모든 목적지 성공을 입증한 것은 아니다.

## 2026-10-16 발표 HTML 하단 문구 삭제

- [x] `docs/presentation/종합설계_서현은_261016_html.html`의 05번 슬라이드에서 요청한 하단 세 줄(정상 4회·4개 코스 각 1회·95% 처리시간 설명)만 삭제.
- [x] 삭제 대상은 두 note 문단이며, 삭제 후 05번 하단 note 0개·전체 슬라이드 13개를 확인(검사 종료 코드 0). PDF·PPTX·대본은 수정하거나 재출력하지 않음.
- 검사 기록: 최초 전체 문자열 일치 검사는 실패(종료 코드 1). 패치 뒤 파일 끝 개행이 확인되었으며, 후속 검사에서 요청 문구 2개가 모두 제거되고 전체 슬라이드 수가 유지됨을 확인. 브라우저 시각 검사는 수행하지 않음.
- 미해결 사항: 이번 요청 범위 내 없음. 기존 검증 한계와 실험 결과는 그대로이며 삭제가 검증 범위를 확대하지 않음.

## 토큰 절약 적용 원칙

공식 문서: https://learn.chatgpt.com/docs/config-file/config-reference 및 https://learn.chatgpt.com/docs/hooks

`tool_output_token_limit`은 도구 결과의 이력 저장 예산이다. 원본 로그를 없애지 않는다. Claude 환경변수와 ccusage는 Codex 설정으로 복사하지 않는다. 읽기 차단 훅과 무조건 Error-only 필터는 최신 파일·성공 증거를 누락할 수 있어 설치하지 않는다. 필요한 도구만 호출하고 다른 커넥터를 임의로 비활성화하지 않는다. QMD 설치 없이 rg로 대상 범위를 줄인다. 캐시/절감률은 측정 전 수치화하지 않는다.


## 2026-11-03 Light ground-only dashboard complete
- [x] White original-city map, pan/zoom/follow, explicit preview+confirm.
- [x] Terrain-only landing goals, roofs/unsupported/sloped/blocked points rejected. School raised ground supported.
- [x] Sized static obstacle preview/place/individual or owned-session clear.
- [x] Related baseline72 -> full79 passed; final focused20 passed. Browser10 interactions, zero page errors.
- [x] Real Gazebo flights city(-180,-88) 1.118m and campus(310,340) 0.804m, both LANDED in same instance; actual obstacle spawn/delete. Explicit geometry0 overlap; mesh surface audit clear within documented limits.
- [x] World unchanged. Evidence artifacts/dashboard_light_20261103/completion.json and live_ground_v2.
- [x] Local demo run_ground_dashboard.sh; waiting for destination. No deployment, no real aircraft claim.


## Control room phase1 2026-11-03
- [x] Four panes and expand/restore, independent PCA/raw/overlay, phase/manual analysis switching.
- [x] Box/pillar presets, serialized latest click preview.
- [x] 22 related tests,14 browser cases,0 page errors; actual ROS static stream/PCA stamp advance. No new flight or flight logic changes.
- [ ] Bridge: deck34m exceeds fixed22m cruise, outside mission bounds; requires surface/approach work, not relaxed validation.
- [ ] Moving pedestrian and roofs not implemented.
Evidence artifacts/control_room_20261103. Local localhost18086, no deployment.

2026-11-03 user explicitly restored FIRST layout: original index.html/styles.css from control_room baseline, large left map + bottom-right local inset + right camera panel. Current backend/controller/serialized click handling retained. 6 layout checks passed, page errors0. Four-pane UI/theme controls no longer loaded. Evidence restore_checks.json/original_layout_restored.png.

2026-11-03 Official styling: original map/inset/sidebar layout retained; header dark toggle, local NotoSansKR, restrained typography/dividers/radii, independent theme.js. Layout6 and presentation7 checks passed, page errors0. No flight/backend changes or restart. Evidence official_checks.json/official_light.png/official_dark.png in control_room_20261103.

2026-11-03 Sidebar finishing complete: box/pillar presets, preview/confirm/owned delete; independent dual chase/landing, optional PCA/raw; actual regional_terrain 20m raster/10m contours display-only. Real spawn/delete + dual ROS streams + UI9 cases passed, page errors0; related22 passed. No new flight or flight policy changes. Current existing mission ABORTED NO_FRESH_GOAL_BOUNDED_TARGET retained, not called success. Evidence artifacts/sidebar_finish_20261103. Local weekly PPTX8 slides + notes rendered and validated. No deployment.

2026-11-03 Actual dashboard recording take2 complete: real pillar preview/spawn/delete, campus(310,340) UI-confirmed flight, dual views, LANDED XYerror0.561196m. 13242 odom samples; box/mesh audit pass, world unchanged, pageerrors0. Continuous1920x1080 MP4 210.96s, full decode pass. Evidence artifacts/dashboard_recording_20261103/take2. Local outputs/dashboard_recording_20261103/dashboard_campus_live.mp4. Current demo domain196/master11596/HTTP8080 LANDED. No controller/world changes.

2026-11-04 External HTTPS demo handed off: existing research PC, no paid VM. Operator/viewer authentication, real live video and route preview, viewer mutation blocked, actual reset-to-WAIT passed. Expires2026-11-10 23:07KST. QuickTunnel temporary URL may change after restart; no uptime guarantee. Access secrets only in private ~/.local/share/safe-landing-public, not repository. New local artifact outputs/public_demo_20261104/접속안내.md. Evidence artifacts/public_demo_20261104. Current healthy WAITING, no additional flight this check.
\n\n## 2026-11-04 관제 개선 완료\n- [x] 우측 조작·비행 레이아웃·로그·완료 알림·100개 후보\n- [x] 지면 주변 탐색·실제 terrain 경계·포장면 높이 일치\n- [x] 51개 검사·실제 동일 실패 목적지 재시험 LANDED·표본궤적감사·공개권한 확인\n- 근거: docs/dashboard_upgrade_20261104.md, artifacts/dashboard_upgrade_20261104. 전체구역보장/실기체/재부팅자동실행 아님.\n\n\n## 2026-11-06 추가 장애물 우회 검증\n- [x] 원래5개배치보존·전체경로반영·비행중변경·정체중단\n- [x] 37검사, 원래목적지118.15초LANDED,비행중추가삭제학교180.22초LANDED\n- [x] 두회차추가장애물포함box/mesh검사통과, 실패원인과검증범위기록\n- 결과: docs/obstacle_recovery_20261106.md 및 artifacts/obstacle_recovery_20261106\n
## 2026-11-09 — 최초 A* 고정 및 단기 우회 시연
- 최초 A* 유지, Depth 지역 우회·복귀, 순항 고도와 겹치는 장애물 표시, 착륙 근거 및 미션 결과 PNG/JSON 보관, 경로 앞 30m 기둥 출현 버튼과 설정값 표시.
- 학교 목표(310,340), 비행 중 2×2×30m 기둥 생성. A* 경로 좌표와 세대 1 유지, LOCAL_BYPASS_START/REJOIN 확인, 181.39초 LANDED, 수평 오차 0.68m. 실제 ROS 위치 9037개 기반 box/mesh 검사 통과. 관련 테스트 52개 통과. 초기 우회 이벤트 숫자 직렬화 오류 수정 후 재시험. 장애물 1개 배치에 대한 검증.
- 근거 artifacts/fixed_route_20261109/fixed 및 결과 ID 20261109-010537-f71e69cb.
