# Vision-Only Safe Landing System — Technical Architecture and Algorithms

> 2026-10-11 안내: 본문은 2026-10-06 기술 기록이다. 도시 비행의 착륙 고도·Depth/odom 시간 정합 수정, 실패를 포함한 최신 검증 수치, 교수 질문별 답변은 [[경로생성_최종구현과_교수피드백_답변_20261011]]을 기준으로 확인한다. 아래의 이전 결과를 최신 도시 성능으로 혼용하지 않는다.

> Last updated: 2026-10-06  
> Author: 서현은  
> Scope: ROS 2 + Gazebo Classic 기반 배송 드론의 비전 기반 순항 장애물 회피와 안전 착륙

## 1. 프로젝트 정의

사용자가 배송 목적지를 선택하면 드론이 목적지까지 이동하고, 비행 중에는 전방 카메라의 거리 영상으로 장애물을 피해 짧은 경로를 반복 생성한다. 목적지 상공에서는 하향 RGB·Depth 영상과 DINOv2 특징을 사용해 안전한 착륙 후보를 찾고, 하강 중 상황이 바뀌면 착륙점을 다시 평가한다.

현재 시스템의 핵심 질문은 다음 두 가지다.

1. **순항:** 지금 보이는 장애물 영역을 피하면서 다음에 이동할 좌표를 어떻게 생성할 것인가?
2. **착륙:** 목적지 주변에서 기체가 들어갈 수 있고 평평하며 장애물과 떨어진 지점을 어떻게 고를 것인가?

현재 기체 이동은 Gazebo의 물리 기반 비행 제어기가 아니라 `/gazebo/set_entity_state`를 이용한 **kinematic 위치 명령**이다. 따라서 본 프로젝트가 현재 평가하는 범위는 영상 인식, 경로 생성, 목표점 갱신, 착륙점 선택이다. 바람, 모터 추력, 자세 안정화 같은 동역학 제어 성능은 현재 범위에 포함되지 않는다.

---

## 2. 기술 스택

| 구분 | 기술 | 프로젝트에서의 역할 |
|---|---|---|
| 운영 환경 | Ubuntu 22.04 / WSL2 | ROS 2와 Gazebo 실행 환경 |
| 미들웨어 | ROS 2 Humble | 센서, 계획 결과, 미션 상태를 토픽과 서비스로 분리 |
| 시뮬레이터 | Gazebo Classic 11 | 도시 환경, 드론, 카메라, 충돌체와 보행자 시뮬레이션 |
| 언어 | Python 3 | 인식, 지역 경로 계획, 미션 제어, 평가 자동화 |
| 수치 계산 | NumPy | Depth 처리, 좌표 변환, 후보 경로와 비용 계산 |
| 비전 모델 | DINOv2 ViT-S/14 | 하향 RGB 영상의 패치별 자기지도 특징 추출 |
| 딥러닝 런타임 | PyTorch | DINOv2 추론과 PCA 계산 |
| 영상 처리 | Pillow | 영상 크기 변환, 마스크·오버레이 생성 |
| 군집화 | 자체 K-means 구현 | DINO 패치 특징을 5개 표면 군집으로 분리 |
| 시각화 | RViz 2 / 웹 대시보드 | 비용지도, 후보 경로, 선택 경로, 카메라와 상태 표시 |
| 영상 기록 | FFmpeg | 실제 ROS 카메라 스트림을 MP4로 인코딩 |
| 평가 | unittest + JSONL 로그 + SDF 궤적 감사 | 결정적 단위 시험, 실행시간·성공률·충돌 여부 계산 |

### 2.1 DINOv2의 정확한 역할

현재 사용하는 모델은 **DINOv2 ViT-S/14**다.

- 입력 RGB 영상을 `448 × 448`로 변환한다.
- 한 패치는 `14 × 14`픽셀이다.
- 패치 격자는 `32 × 32`, 총 1,024개 토큰이다.
- **각 토큰의 특징 차원은 384차원**이다.
- 따라서 “입력 벡터가 1,024차원”인 것이 아니라, `1,024개 패치 × 패치당 384차원 특징`이 출력된다.

DINOv2는 RGB를 Depth로 변환하는 모델이 아니다. 자기지도학습으로 일반 목적 시각 특징을 학습한 ViT이며, 이 프로젝트에서는 표면의 질감·색·경계가 반영된 특징을 얻는 용도로 쓴다. 공식 논문도 DINOv2를 별도 미세조정 없이 여러 영상 분포와 작업에 사용할 수 있는 범용 시각 특징으로 설명한다. [DINOv2 paper](https://arxiv.org/abs/2304.07193)

순항 장애물 회피는 현재 **전방 Depth-only 기준 구현**이다. DINOv2는 목적지 상공의 착륙 표면 분리에 사용된다. 따라서 “DINO가 순항 경로를 직접 만든다”거나 “DINO가 Depth map을 출력한다”는 설명은 현재 구현과 다르다.

---

## 3. 전체 시스템 구조

```mermaid
flowchart LR
    U[사용자 목적지 선택] --> M[Mission Controller]
    G[Gazebo Classic] -->|전방 Depth| P[Local Path Planner]
    G -->|하향 RGB| D[DINOv2 Feature Extractor]
    G -->|하향 Depth| L[Landing Detector]
    G -->|Odometry| M

    P -->|지역 비용지도| C[후보 경로 생성]
    C -->|충돌 제거·비용 계산| S[최적 경로 선택]
    S -->|첫 번째 지역 목표점| M

    D --> K[K-means 표면 군집]
    K --> L
    L -->|안전 착륙 목표점| M

    M -->|위치·yaw 명령| G
    M --> V[RViz / Dashboard / JSONL]
    P --> V
    L --> V
```

### 3.1 모듈별 입력과 출력

| 모듈 | 입력 | 처리 | 출력 |
|---|---|---|---|
| Gazebo | 월드 SDF, 드론 상태 | 센서 영상·위치 시뮬레이션 | RGB, Depth, Odometry |
| 전방 비용지도 생성기 | `320×240` 전방 Depth | 광선 투영, free/occupied/unknown 격자화, 장애물 팽창 | `0.5m` 해상도 지역 점유격자 |
| 지역 경로 계획기 | 비용지도, 현재 위치·방향, 목적지 | 1~3스텝 후보 생성, 충돌 제거, 비용 계산 | 선택 경로와 첫 목표 좌표 |
| 미션 제어기 | Odometry, 첫 목표 좌표, 착륙 목표 | 상태 전환과 Gazebo 위치 명령 | TAKEOFF/CRUISE/SCAN/DESCEND/LANDED |
| DINOv2 | 하향 RGB | 패치별 384차원 특징 추출 | `32×32×384` 특징 지도 |
| 착륙 탐지기 | DINO 특징, 하향 Depth, Odometry | 군집화, 장애물 제거, 후보 생성·채점 | world 좌표의 착륙 목표점 |
| 평가기 | 계획 JSONL, 월드 SDF | 궤적 보간, 충돌체 표면거리 계산 | 성공 여부, 최소 여유, 계산시간 |

### 3.2 주요 ROS 인터페이스

발표에서는 토픽 문자열보다 데이터의 의미를 설명하는 것이 중요하다.

| 데이터 | ROS 인터페이스 | 의미 |
|---|---|---|
| 전방 거리 영상 | `/drone/front_depth/depth/image_raw` | 순항 시 카메라 광선별 장애물 거리 |
| 하향 RGB | `/drone/down_cam/image_raw` | 착륙 표면의 시각 특징 입력 |
| 하향 거리 영상 | `/drone/down_depth/depth/image_raw` | 지면 높이와 돌출 장애물 판정 |
| 기체 위치 | `/drone/odom` | 현재 위치와 자세 |
| 지역 비용지도 | `/planning/local_costmap` | free / occupied / unknown 공간 |
| 후보 경로 | `/planning/candidates` | 유효 후보, 충돌 탈락 후보, 선택 경로 |
| 선택 경로 | `/planning/selected_path` | 이번 주기에 선택된 1~3스텝 좌표열 |
| 실행 목표 | `/planning/local_target` | 실제로 드론에 전달하는 첫 번째 좌표 |
| 계획 상태 | `/planning/status` | 비용 성분, 처리시간, 여유거리, 관측 상태 |
| 착륙 목표 | `/landing/target` | 최종 선택된 안전 착륙 world 좌표 |
| 미션 상태 | `/mission/status` | 현재 미션 단계와 안전 정지 상태 |

---

## 4. 순항 경로 생성 알고리즘

### 4.1 적용한 알고리즘의 계보

현재 구현은 한 논문의 알고리즘을 그대로 복제한 것이 아니다. 다음 원리를 조합한 지역 경로 계획기다.

| 관련 방법 | 원래 개념 | 현재 구현에 반영한 부분 | 현재 구현과의 차이 |
|---|---|---|---|
| A* | 그래프에서 휴리스틱을 사용해 최소비용 경로 탐색 | 목적지 비용으로 탐색을 유도한다는 일반 원리 | 완성된 전역 그래프를 탐색하지 않으므로 A*가 아님 |
| Occupancy Grid | 공간을 셀로 나누고 점유 상태를 표현 | Depth를 free/occupied/unknown 지역 격자로 변환 | 확률적 Bayesian 누적 지도가 아니라 짧은 지역 결정 지도 |
| Dynamic Window Approach | 여러 운동 후보를 평가해 목표·여유·동역학을 함께 고려 | 복수의 짧은 후보를 만들고 목표·여유·회전 비용으로 채점 | 속도 공간과 기체 동역학을 최적화하지 않으므로 DWA 자체는 아님 |
| State Lattice / Motion Primitive | 실행 가능한 지역 motion primitive를 미리 정의해 탐색 | `-40°,-20°,0°,20°,40°` 조향 스텝의 좌표열을 후보로 사용 | 격자 전체의 휴리스틱 탐색이나 동역학 제약은 없음 |
| Receding Horizon | 유한 horizon을 계획하고 첫 입력만 실행한 뒤 다시 계산 | H개의 좌표를 만들고 첫 좌표만 실행한 뒤 새 Depth로 재계획 | 동역학 모델·안정성 증명이 없으므로 정식 MPC라고 부르지 않음 |

A* 원 논문은 문제를 그래프의 최소비용 경로 탐색으로 정의한다. 현재 시스템은 미지 환경에서 매 프레임 지역 그래프 자체가 새로 생기므로 A*를 단독 적용하려면 전역 지도와 노드 정의가 먼저 필요하다. [Hart, Nilsson and Raphael, 1968](https://doi.org/10.1109/TSSC.1968.300136)

점유격자 표현은 Elfes의 Occupancy Grid에서 출발하지만, 현재 구현은 단일·단기 Depth 관측을 이용한 결정적 격자다. [Elfes, Occupancy Grids](https://arxiv.org/abs/1304.1098)

여러 지역 후보를 안전거리와 목표 방향으로 평가한다는 설계는 DWA와 유사하지만, DWA는 로봇 동역학에서 허용되는 속도 공간을 탐색한다. 현재 기체는 kinematic 제어이므로 이 구현을 DWA라고 부르지 않는다. [Fox, Burgard and Thrun, 1997](https://publications.ri.cmu.edu/the-dynamic-window-approach-to-collision-avoidance)

### 4.2 Depth를 지역 점유격자로 변환

전방 카메라 사양은 다음과 같다.

- 해상도: `320 × 240`
- 수평 시야각: `1.5rad ≈ 85.94°`
- 갱신률: `10Hz`
- 센서 측정 범위: `0.3~200m`
- 계획에 사용하는 최대 범위: `24m`

처리 순서는 다음과 같다.

1. 영상 높이의 25~75%만 사용해 하늘과 기체 바로 아래 영역을 줄인다.
2. 수평 열을 2픽셀 간격으로 샘플링한다.
3. 각 열에서 유효 거리의 5 percentile을 대표 거리로 사용한다.
4. 카메라 내부 파라미터와 픽셀 열 위치로 광선 각도를 계산한다.
5. 광선 원점부터 반환점 전까지는 `free`, 반환점은 `occupied`, 보지 못한 셀은 `unknown`으로 기록한다.
6. 관측된 장애물 셀을 안전 반경만큼 팽창한다.

픽셀 열 `u`의 수평 광선각은 다음과 같이 계산한다.

```text
fx = image_width / (2 · tan(horizontal_FOV / 2))
bearing(u) = -atan2(u - cx, fx)
x = depth · cos(bearing)
y = depth · sin(bearing)
```

격자는 드론 기준 `+x=전방`, `+y=좌측`이고 해상도는 `0.5m`다.

### 4.3 최근 장애물 기억

한 프레임만 사용하면 건물 옆을 지난 뒤 그 건물이 카메라 시야 밖으로 사라지고, 목적지 복귀 조향 중 다시 건물 쪽으로 들어갈 수 있다. 실제 반복 실험에서 계획기는 1.657m 여유라고 판단했지만 SDF 감사에서는 표면 여유가 0.170m이고 기체 외곽 관통 표본이 10개인 사례가 확인됐다.

이를 해결하기 위해 최근 장애물 점을 world 좌표의 `0.5m` 셀에 저장하고, 다음 계획에서 현재 드론 좌표계로 다시 변환해 비용지도에 합친다.

기억 시간은 고정된 임의값 대신 현재 계획 horizon의 실행시간으로 계산한다.

```text
memory_time = horizon × step_length / cruise_speed
H2 기본값 = 2 × 4m / 8m/s = 1.0s
```

비교 결과는 다음과 같다.

| 기억 설정 | 결과 |
|---|---|
| 없음 | 목표 도달, 측면 건물 관통 발생 |
| 3초 | 관통 없음, 과거 장애물을 오래 유지해 NO_PATH 반복 |
| H2 기준 1초 | 목표 9.11m 이내, 최소 표면 여유 1.98m, 관통 0 |

### 4.4 후보 경로 생성

한 스텝의 길이는 `4m`, 조향 후보는 다음 다섯 개다.

```text
{-40°, -20°, 0°, +20°, +40°}
```

Horizon이 `H`이면 최대 후보 수는 `5^H`다.

| Horizon | 최대 조향열 수 | 경로 길이 | 8m/s 기준 시간 범위 |
|---:|---:|---:|---:|
| 1 | 5 | 4m | 0.5초 |
| 2 | 25 | 8m | 1.0초 |
| 3 | 125 | 12m | 1.5초 |

연속 스텝에서 조향 부호가 바로 바뀌는 지그재그 후보와 누적 heading이 `±65°`를 넘는 후보는 생성 단계에서 제외한다. 각 선분은 `0.25m` 간격으로 다시 샘플링해 점유 셀과 겹치는지 검사한다.

`±40°`의 최대 조향은 카메라 반시야각 `±42.97°` 안에 있다. 따라서 첫 조향점은 현재 전방 카메라가 관측한 범위 안에 유지된다. `20°` 간격과 `±65°` 누적 제한은 현재 계산량과 회전 다양성을 맞춘 설계값이며 추가 민감도 분석 대상이다.

### 4.5 후보 비용함수

충돌 후보는 가중치로 감점하지 않고 즉시 제거한다.

```text
collision(candidate) = True  →  total_cost = ∞
```

충돌하지 않은 후보는 다음 비용으로 평가한다.

```text
J = 0.45·J_goal + 0.30·J_clearance + 0.15·J_turn + 0.10·J_unknown
```

#### 목적지 진척 비용

초기 구현은 `후보 끝점의 남은 거리 / 현재 남은 거리`를 사용했다. 목적지가 200m 이상 멀면 모든 4~8m 후보가 약 0.97 부근이 되어 방향 차이를 거의 구분하지 못했고, 회피 후 목적지 방향으로 복귀하지 않는 현상이 발생했다.

현재는 후보 길이 안에서 가능한 진척도를 기준으로 정규화한다.

```text
progress = distance(start, goal) - distance(candidate_end, goal)
path_length = 후보 선분 길이의 합
J_goal = clip((path_length - progress) / (2·path_length), 0, 1)
```

- 후보 길이만큼 목적지에 가까워짐: `J_goal ≈ 0`
- 목적지 거리가 거의 줄지 않음: `J_goal ≈ 0.5`
- 목적지 반대 방향으로 이동: `J_goal ≈ 1`

같은 9회 조건에서 진척 비용 수정 전에는 모든 horizon의 안전 성공이 `0/3`이었다. 수정과 장애물 기억 적용 후 H2와 H3는 각각 `2/3`으로 개선됐다.

#### 장애물 여유 비용

```text
J_clearance = max(0, (desired_clearance - minimum_clearance) / desired_clearance)
desired_clearance = 3m
```

후보와 가장 가까운 장애물이 3m 이상 떨어지면 0이고, 가까울수록 1에 접근한다.

#### 회전 비용

```text
J_turn = Σ|steering_i| / (max_steering × horizon)
```

불필요하게 큰 회전과 여러 번의 회전을 줄인다.

#### 미관측 비용

```text
J_unknown = unknown 상태에 놓인 후보 샘플 수 / 전체 후보 샘플 수
```

카메라가 확인하지 못한 공간을 통과하는 후보를 낮게 평가한다.

### 4.6 Receding-horizon 실행

계획기는 H개의 미래 좌표를 만들지만 실제로는 첫 좌표만 실행한다.

```text
Depth 수신 → H-step 후보 생성 → 최적 후보 선택
→ 첫 좌표 1개 실행 → 0.25초 뒤 새 Depth로 전체 계획 반복
```

유한 horizon의 계획 중 첫 입력만 적용하고 다음 관측에서 문제를 다시 푸는 구조는 receding-horizon 원리를 따른다. 다만 현재 구현은 기체 동역학 모델과 안정성 제약을 포함한 정식 MPC가 아니라 **receding-horizon local trajectory rollout**이라고 설명하는 것이 정확하다. [Mayne et al., 2000](https://www.sciencedirect.com/science/article/pii/S0005109899002149)

모든 후보가 막히면 이동하지 않는다. 이후 제자리에서 `20°`씩 회전해 새 Depth를 받고 다시 계획하며, 최대 재관측 횟수를 넘으면 계속 정지한다.

---

## 5. 안전 착륙 알고리즘

### 5.1 입력

- 하향 RGB: `640 × 480`, 15Hz, HFOV `1.396rad`
- 하향 Depth: `320 × 240`, 10Hz
- Odometry: 드론의 world 위치
- DINOv2 ViT-S/14 패치 특징

### 5.2 처리 순서

1. RGB를 `448 × 448`로 변환한다.
2. DINOv2에서 `32 × 32 × 384` 패치 특징을 얻는다.
3. 특징을 정규화한 뒤 K-means `k=5`로 군집화한다.
4. 하향 Depth를 같은 `32 × 32` 패치 격자로 median pooling한다.
5. 화면의 지면 거리 중앙값을 계산한다.
6. 지면보다 `0.45m` 이상 카메라에 가까운 패치를 돌출 장애물로 표시한다.
7. 장애물 비율과 깊이 표준편차로 평평한 군집을 고른다.
8. 가장 넓은 평지 군집과 색이 비슷한 군집을 착륙 가능 표면으로 합친다.
9. 안전 마스크를 기체 안전 반경만큼 침식한다.
10. 남은 연결요소의 중심을 착륙 후보로 만들고 채점한다.
11. 최고점 후보를 world 좌표로 변환해 미션 제어기에 전달한다.

### 5.3 장애물 높이 판정

```text
ground_distance = median(valid patch depths)
obstacle = (ground_distance - patch_depth) > 0.45m
```

카메라는 아래를 보기 때문에 지면보다 높이 솟은 물체가 카메라에 더 가깝게 측정된다. `0.45m`는 현재 경험적 초기값이다. 특정 논문에서 가져온 보편 임계값이 아니며, 장애물 높이별 재현율과 오탐률 실험으로 다시 정해야 한다.

### 5.4 착륙 후보가 들어갈 수 있는지 판정

기체 모델의 프로펠러 외곽 반경은 다음과 같다.

```text
motor center radius = sqrt(0.21² + 0.21²) ≈ 0.297m
propeller radius = 0.15m
physical envelope radius ≈ 0.447m → audit radius 0.45m
```

착륙 마스크에는 `1.0m` 안전 반경을 사용한다. 이는 물리 외곽 `0.45m`에 위치·분할 오차를 위한 `0.55m` 여유를 더한 값이다. 물리 외곽은 모델 치수로 계산되지만 추가 여유 `0.55m`는 아직 경험값이다.

고도 `h`에서 픽셀당 실제 길이는 다음과 같다.

```text
meters_per_pixel = 2·h·tan(HFOV/2) / image_width
erosion_radius_px = 1.0m / meters_per_pixel
```

### 5.5 착륙 후보 점수

```text
score = 0.40·near + 0.20·flat + 0.25·clear + 0.15·area
```

| 항목 | 계산 | 의미 |
|---|---|---|
| `near` | `exp(-목적지와 거리 / 6m)` | 사용자가 선택한 목적지와 가까운가 |
| `flat` | `1 / (1 + 후보 주변 Depth 표준편차)` | 표면 높이 변화가 작은가 |
| `clear` | 연결영역 면적을 3배 안전 원 면적으로 정규화 | 기체 주변에 여유 공간이 있는가 |
| `area` | 영역 면적을 영상의 15%로 정규화 | 넓고 안정적인 표면인가 |

현재 가중치와 `6m`, `15%`는 경험적 초기값이다. 다음 평가는 가중치 조합별 성공률, 최소 장애물 거리, 목적지 오차를 측정해야 한다.

### 5.6 하강 중 재평가

착륙점을 한 번 정한 뒤 고정하지 않는다. 하강 중 새 안전점이 기존 목표에서 `0.7m` 이상 이동하면 목표를 갱신한다. 고도 `0.7m` 이하에서는 급격한 수평 이동을 막기 위해 착륙점을 고정한다. 움직이는 보행자가 착륙 영역에 들어오는 시나리오를 이 구조로 처리한다.

---

## 6. 파라미터 근거 감사

수치는 출처에 따라 네 종류로 구분해야 한다.

- **모델·센서 사양:** SDF 또는 모델 치수에서 직접 얻음
- **수식 도출:** 사양과 실행 조건으로 계산함
- **실험 선택:** 비교 실험 결과로 선택함
- **경험 초기값:** 현재 동작값이며 추가 검증이 필요함

| 값 | 현재값 | 근거 분류 | 근거와 현재 판단 |
|---|---:|---|---|
| 기체 감사 반경 | 0.45m | 모델 사양·수식 | 모터 위치와 프로펠러 반경으로 0.447m 계산 후 올림 |
| 전방 HFOV | 1.5rad | 센서 사양 | SDF 카메라 설정 |
| 최대 조향 | ±40° | 수식 도출 | 반시야각 ±42.97° 안에 첫 스텝 유지 |
| 격자 해상도 | 0.5m | 경험 초기값 | 계산량과 공간 정밀도 절충, ablation 필요 |
| 계획 범위 | 24m | 경험 초기값 | 현재 계산량·도시 규모용, 속도별 검증 필요 |
| 스텝 길이 | 4m | 경험 초기값 | 8m/s에서 0.5초 이동, 민감도 분석 필요 |
| Horizon | 2 | 실험 선택 | H1/H2/H3 비교에서 H2가 H3와 같은 2/3 성공, 계산시간은 더 짧음 |
| H2 lookahead | 8m / 1초 | 수식 도출 | `2×4m`, `8m / 8m/s` |
| 장애물 기억 | 1초 | 수식+실험 | H2 시간 horizon; 없음은 충돌, 3초는 과잉 정지 |
| 장애물 팽창 | 1.2m | 일부 모델+경험 | 물리 반경 0.45m 포함, 나머지 여유는 추가 검증 필요 |
| 선호 여유거리 | 3m | 경험 초기값 | 비용 포화점, 정량 근거 추가 필요 |
| 비용 가중치 | .45/.30/.15/.10 | 경험 초기값 | 현재 결과를 만든 초기 조합, grid search 필요 |
| 재계획 주기 | 0.25초 | 시스템 설정 | 4Hz 계획, 현재 H2 중앙값 17.73ms로 시간 예산 안에 있음 |
| 순항 고도 | 22m | 맵·시연 조건 | 낮은 장애물보다 높고 고층 건물보다 낮아 회피가 보이는 고도 |
| 스캔 고도 | 12m | 맵·카메라 경험값 | 착륙 장애물이 충분한 픽셀 크기로 보이는 시연 고도 |
| 착륙 안전 반경 | 1.0m | 모델+경험 | 물리 반경 0.45m + 경험 여유 0.55m |
| 높이 임계값 | 0.45m | 경험 초기값 | 장애물 높이별 검증 필요 |
| 착륙 점수 가중치 | .40/.20/.25/.15 | 경험 초기값 | 목적지·평탄·여유·면적 균형, 검증 필요 |

`22m`와 `12m`는 실제 항공 규정이나 일반 드론의 표준 고도가 아니다. 시뮬레이션 맵 크기와 건물 높이, 카메라 해상도에 맞춘 **축소 환경의 시연 파라미터**다.

---

## 7. 검증 방법과 현재 결과

### 7.1 성공 판정

지역 계획 실행의 성공은 다음 두 조건을 모두 만족해야 한다.

1. 50초 안에 목표 10m 이내 도달
2. SDF 충돌체와 기체 외곽 반경 0.45m가 겹치는 궤적 표본 0개

Gazebo 기체가 kinematic 명령을 받기 때문에 실제 충돌체를 통과해도 시뮬레이션이 이동을 막지 않는다. 따라서 “목표에 도달했다”만으로 성공 처리하지 않고, 로그 궤적을 `0.1m` 간격으로 보간해 SDF 충돌체와 별도로 감사한다.

### 7.2 단위 시험

현재 11개 시험이 통과한다.

- 빈 장면에서 직진 선택
- 중앙 장애물에서 우회 선택
- 닫힌 벽에서 NO_PATH
- H1/H2/H3 후보 수 제한
- world/local 좌표 변환 왕복
- 비정상 Depth에서 안전 정지
- 회피 후 목적지 방향 복귀
- 기억된 측면 장애물의 비용지도 유지
- 로그 통계 계산
- 기체 외곽 반경 계산
- 충돌·비충돌 궤적 구분

### 7.3 Horizon 반복 실험

동일한 세 차단물 회랑에서 시작 y를 `-3m, 0m, +3m`로 바꿔 H1/H2/H3를 각각 실행했다.

| Horizon | 안전 성공 | 목표거리 중앙값 | 계획시간 중앙값 | 재관측 중앙값 | 최악 표면 여유 | 무관통 실행 |
|---:|---:|---:|---:|---:|---:|---:|
| H1 | 0/3 | 68.18m | 13.24ms | 13회 | 0.73m | 3/3 |
| H2 | 2/3 | 9.49m | 17.73ms | 6회 | 1.57m | 3/3 |
| H3 | 2/3 | 8.40m | 30.50ms | 5회 | 1.56m | 3/3 |

현재 기본값은 H2다. H3와 성공 수가 같고, 계획시간 중앙값은 H3보다 약 42% 짧다. 다만 H2도 3/3 성공이 아니므로 일반적인 최적값으로 확정할 수 없다. 장애물 배치와 실행 반복 수를 늘려야 한다.

원자료: [path_planning_20261006](results/path_planning_20261006/)

### 7.4 전체 자율 임무

최종 H2 코드로 다음 전체 과정을 실제 실행했다.

```text
TAKEOFF → 세 차단 구간 순항·우회 → ARRIVE
→ 12m SCAN → DINOv2·Depth 착륙점 선택 → DESCEND → LANDED
```

| 측정값 | 결과 |
|---|---:|
| 최종 상태 | LANDED |
| 전체 영상 길이 | 123.8초 |
| 방향 전환 계획 | 18회 |
| 목표까지 남은 거리 | 9.58m |
| 계획시간 median / p95 | 20.41 / 30.27ms |
| 실제 궤적 최소 표면 여유 | 1.546m |
| 기체 외곽 관통 표본 | 0개 |

영상: `artifacts/obstacle_delivery_final_20261006/obstacle_delivery.mp4`  
계획 요약: `artifacts/obstacle_delivery_final_20261006/planner_summary.json`

---

## 8. 데이터에서 발견한 문제와 알고리즘 변경

이번 개발에서 중요한 결과는 성공 영상 자체보다 **로그를 해석해 판단을 바꾼 과정**이다.

### 문제 1 — 목표 도달만 성공으로 세면 충돌을 놓침

- 현상: 목표에는 도달했지만 SDF 궤적 감사에서 건물 내부 표본 발견
- 판단: kinematic 제어에서는 물리 엔진이 충돌을 막아주지 않음
- 변경: 성공 조건을 `목표 도달 AND 0.45m 외곽 무관통`으로 강화

### 문제 2 — 장거리 목적지에서 기존 목표 비용의 차이가 사라짐

- 현상: 장애물을 피한 뒤 목적지로 돌아오지 않고 현재 heading으로 계속 이동
- 원인: `남은 거리 / 전체 거리`가 모든 짧은 후보에서 거의 같은 값
- 변경: 후보 길이 대비 실제 목적지 진척도로 정규화
- 결과: 수정 전 9회에서 전 horizon `0/3`, 수정 후 H2·H3 `2/3`

### 문제 3 — 시야 밖 측면 장애물을 잊음

- 현상: 계획 여유 1.657m였지만 실제 표면 여유 0.170m, 관통 10표본
- 원인: 단일 프레임 비용지도에서 지나간 측면 건물이 즉시 사라짐
- 변경: 최근 장애물을 world 좌표로 기억해 다음 비용지도에 재투영
- 선택 근거: 기억 없음은 충돌, 3초는 과잉 정지, H2 시간 horizon인 1초는 안전 도달

### 문제 4 — Gazebo 헤드리스 Depth 초기화 실패

- 현상: Depth 메시지는 오지만 모든 픽셀이 `+inf`인 실행 발생
- 위험: 빈 공간으로 오인해 장애물 관통
- 변경: 실행 전 10m 앞에 임시 보정 박스를 생성하고 유한 Depth 측정을 확인한 뒤 삭제
- 평가 정책: 보정에 실패한 시도는 성능 실험에 포함하지 않음

---

## 9. 현재 한계

1. **동역학 제어가 아니다.** 현재 결과는 경로 생성과 영상 판단 성능이며 실제 비행 안정성을 증명하지 않는다.
2. **H2 성공률은 2/3이다.** 초기 위치와 센서 타이밍 변화에 완전히 강건하지 않다.
3. **여러 수치가 경험값이다.** 비용 가중치, 24m 범위, 3m 여유, Depth percentile은 체계적인 민감도 분석이 필요하다.
4. **지역 계획만 수행한다.** 도시 waypoint는 전역 경로 역할을 하지만 영상에서 전역 지도를 새로 만드는 SLAM은 없다.
5. **순항 DINO 결합은 아직 없다.** 순항은 Depth 기하, 착륙은 DINOv2+Depth다.
6. **동적 순항 장애물 검증이 부족하다.** 착륙 중 보행자 재평가는 구현됐지만 순항 중 사용자가 생성한 장애물의 반복 평가는 다음 단계다.
7. **SDF 감사 범위가 제한된다.** world 파일에 직접 선언된 box/cylinder는 검사하지만 일부 `model://` 내부 충돌체는 포함하지 못한다.

---

## 10. 다음 기술 과제

우선순위는 다음과 같다.

1. H2 실패 조건을 재현하고 목표 복귀·NO_PATH 원인을 장면별로 분류한다.
2. 비용 가중치와 스텝 길이를 grid search하고 성공률·최소 여유·계산시간의 Pareto 결과를 만든다.
3. 고정 장애물 배치뿐 아니라 위치·폭이 다른 복수 회랑에서 반복한다.
4. 대시보드에서 사용자가 실시간 장애물을 배치하고 제거하는 기능을 만든다.
5. 비행 중 장애물을 생성해 탐지 지연, 최소 여유, 재계획 횟수를 측정한다.
6. Depth dropout과 noise를 주입해 DINO 특징 결합의 필요성을 검증한다.
7. 실제 기체로 확장하기 전에 PX4/SITL 또는 동역학 모델을 연결해 속도·가속도 제약을 포함한다.

---

## 11. 구현 파일 안내

| 파일 | 역할 |
|---|---|
| `local_path_planner.py` | Depth 비용지도, 후보 경로 생성, 비용 계산 |
| `mission_controller.py` | 미션 상태머신, 지역 목표 실행, 장애물 기억 |
| `landing_detector.py` | DINOv2·Depth 기반 착륙 후보 생성과 채점 |
| `dino_seg.py` | DINOv2 특징, PCA, K-means |
| `worlds/residential_delivery.world` | 세 차단물 검증 회랑과 센서 정의 |
| `eval/run_local_planner_gazebo.sh` | 단일 horizon Gazebo 평가 |
| `eval/run_planner_matrix.sh` | H1/H2/H3 × 세 초기 위치 반복 실행 |
| `eval/camera_stream_guard.py` | 헤드리스 카메라 보정과 유효 Depth 확인 |
| `eval/trajectory_clearance.py` | SDF 충돌체와 실제 궤적의 표면거리 감사 |
| `eval/summarize_planner_matrix.py` | 반복 실험 집계 |
| `eval/record_obstacle_delivery.sh` | 전체 자율 임무 녹화와 감사 |

## 12. 참고 문헌

1. P. E. Hart, N. J. Nilsson, B. Raphael, “A Formal Basis for the Heuristic Determination of Minimum Cost Paths,” 1968. [DOI](https://doi.org/10.1109/TSSC.1968.300136)
2. A. Elfes, “Occupancy Grids: A Stochastic Spatial Representation for Active Robot Perception.” [Paper](https://arxiv.org/abs/1304.1098)
3. D. Fox, W. Burgard, S. Thrun, “The Dynamic Window Approach to Collision Avoidance,” 1997. [CMU publication](https://publications.ri.cmu.edu/the-dynamic-window-approach-to-collision-avoidance)
4. M. Pivtoraiko, A. Kelly, “Efficient Constrained Path Planning via Search in State Lattices,” 2005. [CMU publication](https://publications.ri.cmu.edu/efficient-constrained-path-planning-via-search-in-state-lattices)
5. D. Q. Mayne et al., “Constrained Model Predictive Control: Stability and Optimality,” 2000. [Paper](https://www.sciencedirect.com/science/article/pii/S0005109899002149)
6. M. Oquab et al., “DINOv2: Learning Robust Visual Features without Supervision,” 2023. [Paper](https://arxiv.org/abs/2304.07193)
7. Nav2, “Inflation Layer Parameters.” [Official documentation](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/inflation/)
