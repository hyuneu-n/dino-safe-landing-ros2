# 종합설계 발표 자료

## 고화질 이미지·영상 삽입용 PowerPoint (2026-10-16 발표)

- [4K PNG13장 ZIP](path_planning_slides_20261016_4k.zip): 장당3840×2160.
- [이미지 기반 PPTX](path_planning_seminar_20261016_4k.pptx): 표지·본문7장·부록5장, 16:9, 간단 노트 포함. 글자는 이미지에 포함되어 직접 수정할 수 없고 영상·도형을 추가할 수 있다. 영상은 아직 삽입하지 않았다.
- [영상 삽입 안내](path_planning_20261016_4k/영상_삽입_안내.md): PowerPoint7번째 슬라이드(본문06)에 원본 MP4를 넣을 정확한 위치·크기.
- 원본 MP4: `artifacts/metropolis_rollout_video_20261012/metropolis_planning_evidence.mp4`(약42MB). PNG·PPTX는 각각 약4.3MB이며 영상 삽입 후 용량이 커진다.
- [생성기](export_path_planning_4k.py), [확인 결과](path_planning_20261016_4k/export_check.json). 기존 HTML·최종 PDF·실험 수치는 변경하지 않았다. 그림 원본보다 새로운 세부 정보를 생성한 것이 아니라 글자·도형을 고해상도로 렌더링했다.

## 이번 세미나 — 경로생성 (발표 2026-10-16)

이전 Compact HTML의 흰 배경·남색 테두리·파란 강조색·1600×900 형식을 재사용했다. 본문8장, 선택 참조용 부록5장이다. 문제정의→답→입력/판단/출력→A* 경로→N2 예측·연속 실행→검증→영상→한계 순서다. 각 장은 결론부터 제시하고 슬라이드의 그림·수치로 설명하도록 구성했다. 실제 발표시간은 리허설로 확인한다.

- [발표 HTML](path_planning_seminar_20261012.html): 영상·한글 글꼴 내장, 약57MB. 이 파일 하나로 발표 가능.
- [최종 PDF](path_planning_seminar_20261012.pdf): 사용자 변환 승인 후 갱신한13페이지. 표지 포함 본문8장·부록5장, Noto Sans KR 포함. 영상은 정지 화면이며 HTML 또는 MP4로 따로 시연한다. 이전 PDF는 `path_planning_seminar_20261012_previous_draft.pdf`로 보존했다. 기본 검사는 PDF를 만들지 않고 `--pdf` 명시 시에만 변환한다.
- [전체 미리보기](overview_path_planning_20261012.jpg): 본문8장.
- [최종 발표 대본](발표대본_경로설정_20261016.md): 본문 발표 문장·화면 지시·다음 장 연결·예상 질문 답변. [HTML 내장 간단 노트](speaker_notes_path_planning_20261012.md)는 짧은 참고용이다.
- [생성 코드](build_path_planning_seminar.py), [브라우저 검사](path_planning_browser_check_20261012.json), [근거 목록](path_planning_evidence_20261012.json).

2026-10-14 수정: 표지·슬라이드 하단·미리보기의 발표 날짜를10월16일로 맞췄다. 파일명과 실험 자료 날짜는 기존 링크·실험 출처 유지를 위해 변경하지 않았다. 본문에서 위치 기록·거리 영상·방향·짧은 경로 후보 등 쉬운 말을 사용한다. 알고리즘 이름 A*와 DWA는 설명과 함께 유지하고, A*의 탐색 원리·고정 지도에서 선택한 이유, DWA에서 착안한 자체 후보 비교의 역할·2스텝 절충 이유를 본문3~5장에 명시했다. 수식·PDF 변환·새 실험은 추가하지 않았다.

추가 수정: 색깔 카드·두꺼운 테두리·그림자를 제거하고 얇은 회색 구분선·네이비 글자로 정리했다. Noto Sans KR 보통/굵은 글꼴을 필요한 글자만 HTML에 내장했으므로 발표 PC에 별도로 설치할 필요가 없다. 표지는 무번호, 본문01~07이며 총 표지 포함8장이다. 첫 본문에 문제정의→방법/설계→선택 이유→검증의 목차와 핵심 의문을 함께 넣었다.

최종 변환: 부록 표기를 B1~B5에서 ‘부록1~5’로 변경했다. PDF 문자 추출 검사에서13페이지·발표일·부록 표기·외부 피드백 표현 제거를 확인하고 PDF 안의 Noto Sans KR 보통/굵은 FontFile2 포함을 검사했다. 검사 로그 `path_planning_pdf_validation_20261016.log`, 브라우저/변환 로그 `path_planning_pdf_final_20261016.log`. 발표 준비의 마지막 확인은 실제 PC에서 영상 재생과 본문 리허설이다. 대본의7~9분은 목표 시간이며 실측 발화시간이 아니다.

맵 그래프는 `artifacts/presentation_overhead_20261014/overhead_original_map.png`의 실제 Gazebo 상공 카메라 영상 위에 Matplotlib으로 겹쳤다. 기존 원본 지도 해시 `9039ac7e019b4e0411a4988a18be3ea32a7223df854c09a72aef637f2e115f09` 보존. 원본을 재생성하지 않은 렌더링 복사본에서 배송 드론 센서만 제외하고 촬영 카메라를 추가했다. 렌즈 K·카메라 위치/각도로 계산 경로는 높이22m, 실제 기록은 원래XYZ를 투영한다. 독립 지상 기준점 검증을 했다는 의미는 아니며, 실제 지리 항공사진도 아니다. 캠퍼스 표시는 위치 안내이고 표시된 비행은 맥도날드1회다. 근거 JSON에 이미지·지도 해시와 투영 조건 기록.

녹화 우측 패널은 RViz 또는 실행 중 대시보드가 아니라 수신한 `/planning/status`·위치·후보 기록을 녹화 후 해당 시점의 영상에 합성한 것이다. 빨간 기둥은 비행 중1회 추가된 고정 장애물(`<static>true</static>`). Candidates/valid는 후보/유효 후보 수, Replan은 설정 주기, age는 최근 계획 수신 후 경과 시간, Plan ms는 계산 시간, fps는 실제 영상 수신 속도다. 이는 임의 장식 수치가 아니다. 회색/붉은 후보 선은 혼잡 방지를 위해 일부만 표시하지만 계산은100후보를 평가한다.

2026-10-13 수정: 표지는 차분한 네이비의 `종합설계 / 경로설정`으로 축약했다. 본문·부록의 적분·비용·후보 조합 수식은 기법 설명으로 교체했다. 그래프2개는 Matplotlib으로 원래 World XY 좌표를 회전·보간·평활화 없이 그렸다. A* 경유점38개와 실제 odom6,340표본, 선택 예측 궤적31점을 구분한다. 예측 그래프는 회전 중인 한 계획 기록의 사례이며 실제 실행 궤적이나 대표 통계가 아니다. [그래프·좌표 CSV](plots_path_planning/)와 근거 JSON의 `plot_provenance`에 원자료 해시·계획 기록 인덱스·선택 조건을 남겼다. CSV 재읽기와 원배열의 완전 일치를 검사한다. 생성은 시스템 NumPy/Matplotlib을 쓰는 `/usr/bin/python3 -s build_path_planning_seminar.py`로 실행한다(기본 Python의 사용자 NumPy2와 시스템 Matplotlib 바이너리는 호환되지 않음; 프로젝트 패키지를 변경하지 않음).

조작: 방향키/PageUp·Down 이동, F 전체화면, A 부록, N 대본, O 전체보기. End는 본문 마지막 장으로 이동한다. 영상은 구간 버튼으로 선택 재생하고 구간 끝이나 슬라이드 이탈 시 정지한다. 동영상 조작부에 초점이 있을 때는 플레이어가 키보드를 사용하므로 바깥 영역을 클릭한 뒤 슬라이드를 이동한다.

정상4회·센서2회·추가 녹화1회·단위/합성 검증의 분모를 구분했다. 가중치·horizon 최적성이나 모든 도시 경로의 안전성을 주장하지 않는다. 아래 기존 발표는 이전 시점의 자료이며 수치를 합산하지 않는다.

## 현재 검토본 — Compact HTML

사용자가 제공한 이전 발표 `종설_가장 마지막 진행상황.pptx`의 정보 밀도와 구성에 맞춰 만든 **10장 HTML 우선 편집본**이다.

- [Compact HTML](safe_landing_review_compact.html)
- [Compact PowerPoint](safe_landing_review_compact.pptx): 10장, 발표자 노트 내장
- [Compact 발표 대본](speaker_notes_compact.md): 약 8~10분
- [10장 전체 미리보기](overview_compact.jpg)
- 생성 코드: `build_html_deck_compact.py`, `build_pptx_compact.py`

표지는 `종합설계 / 서현은`으로 만들었다. 본문에는 반복되는 소속·이름 머리말을 두지 않았고 Part 1–5 전환 슬라이드와 환경 영상도 없다. PPTX는 확정된 HTML 렌더 화면을 사용한 레이아웃 고정형이며, 각 슬라이드의 발표자 노트에 대본을 넣었다.

## 이전 V2

새 지도교수님이 프로젝트를 처음 듣는 상황을 기준으로 다시 구성한 발표다. 중심은 맵 자체가 아니라 **문제 정의 → 기술과 구현 수준 → 시험 환경 → 최종 인터랙션 → 기술 발전 계획**이다. 사용자 제공 템플릿 `36_발표_시간축과confound.html`의 CSS와 화면 구성을 사용했다.

## 바로 사용할 파일

- [PowerPoint](safe_landing_first_review_v2.pptx): 23장, 화면 고정형
- [HTML 원본](safe_landing_first_review_v2.html): 키보드 방향키·Page Up/Down으로 진행
- [PDF](safe_landing_first_review_v2.pdf): 23페이지
- [전체 슬라이드 한눈에 보기](overview_v2.jpg)
- [발표 구성안](PRESENTATION_PLAN_V2.md): 주장 범위와 슬라이드별 근거
- [발표자 노트](speaker_notes_v2.md): 약 8~10분 기준

PPTX는 템플릿 화면이 PowerPoint에서 흐트러지지 않도록 렌더링 이미지 한 장을 슬라이드 한 장에 배치했다. 문구나 레이아웃은 `build_html_deck_v2.py` 또는 생성된 HTML에서 수정한 뒤 다시 렌더링한다.

## 발표 흐름

| 구간 | 내용 | 실제 슬라이드 |
|---|---|---:|
| 도입 | 좌표 도달과 안전 착륙의 차이 | 1–2 |
| Part 1 | 만들고자 하는 시스템과 범위 | 3–5 |
| Part 2 | 스택, 구조, 알고리즘, 제어, 구현·평가 상태 | 6–12 |
| Part 3 | 현재 맵 캡처와 목적지 조건 | 13–15 |
| Part 4 | 관람객 경험, 화면, 대표 시나리오 | 16–19 |
| Part 5 | 기술 우선순위와 개발 순서 | 20–22 |
| 결론 | 확보한 것과 다음 의사결정 | 23 |

맵은 내용 슬라이드 2장만 사용한다. 환경 투어 영상과 영상 링크는 포함하지 않았다.

## 발표 전에 바꿀 것

1. 표지의 `[이름 입력]`을 발표자 이름 또는 팀명으로 바꾼다.
2. 발표 시간이 5분이면 Part 구분 슬라이드는 빠르게 넘기고, 기술 세부와 기존 평가 설명을 줄인다.
3. HTML을 수정했다면 아래 순서로 23개 PNG, PPTX, PDF를 다시 만든다.
4. 최종 파일을 실제 발표 PC에서 전체 화면으로 한 번 확인한다.

## 기술 표현의 경계

- 위치는 Gazebo odom을 사용한다. 완전한 비전 자율비행이라고 표현하지 않는다.
- 22/24는 이전 단일 회랑의 정지 장면 착륙점 선택 결과다. 새 도시 배송 성공률이 아니다.
- DINO 군집은 사람이나 자동차의 이름을 판별하는 객체 검출이 아니다.
- 높이 있는 목적지 4곳과 도시 전체 코스는 아직 자동 비행 검증이 끝나지 않았다.
- 대시보드와 관람객 버튼은 최종 결과물 설계이며 현재 구현 완료 기능이 아니다.

## 재생성

```bash
python3 docs/presentation/build_html_deck_v2.py

# render_v2_html/slide_*.html을 1800×1080 PNG로 렌더링한 뒤
PYTHONPATH=/tmp/safe_landing_presentation_deps \
  python3 docs/presentation/build_pptx_v2.py
```

이번 산출물의 23개 렌더링 PNG는 `render_v2_png/`에 있다. `build_pptx_v2.py`는 여기에서 PPTX와 PDF를 함께 만든다. 패키지가 없으면 임시 경로에 설치한다.

```bash
python3 -m pip install --target /tmp/safe_landing_presentation_deps python-pptx
```

기존 `safe_landing_first_review.*`, `speaker_notes.md`, `overview.jpg`는 이전 16장 버전이다. V2 발표에는 사용하지 않는다.
