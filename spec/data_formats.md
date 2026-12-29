# 언어 공용 데이터 계약 (single source of truth)

이 파일은 맵·시나리오·센서 모델·난수의 **계약**을 정의한다. 구현(Python/C++/TS)은 이 문서를
미러링할 뿐이고, 문서가 코드와 다르면 코드가 틀린 것이다. 계획(planning) 저장소와 달리 여기서는
알고리즘이 지도를 만드는 동시에 센서 스트림의 **소비자**이므로, 시뮬레이터 자체가 계약의 일부다.

## 공통 규칙

- world 좌표는 미터 단위 float `(x, y)` 와 라디안 `θ`. grid 인덱스는 `(row, col)` int이며 `row 0 = 이미지 최상단`.
- pose 합성과 역원은 고정 공식(양 언어 동일 연산 순서):
  - `⊕`: `x' = x_a + cos(θa)·dx − sin(θa)·dy`, `y' = y_a + sin(θa)·dx + cos(θa)·dy`, `θ' = wrap(θa + dθ)`
  - odometry 명령은 항상 **robot frame** `(dx, dy, dθ)`: `u_t = gt_{t−1}⁻¹ ⊕ gt_t` (아래 정의).
  - `wrap(a)` = 각도를 [−π, π) 로 접는다: `a − 2π·floor((a + π) / 2π)` — 양 언어 동일식. 식 자체가 a = π 에서 −π 을
    내므로 도달 범위는 **닫힌 −π, 열린 π** 다.
- 숫자는 parse 후 값으로 비교한다 (Python `5.0` 과 C++ `5` 는 같은 값; 정수는 양쪽 모두 정수 바이트).
- 초월함수도 비트 동일 계약의 일부다: Python 은 `math.sin/cos/atan2/log` (libSystem 스칼라), sqrt/floor 는 하드웨어
  명령(정확한 반올림)을 쓴다. C++ 는 sin/cos 를 **dlsym 으로 해석한 함수 포인터**로 호출한다 — Apple clang 이 같은 인자의
  `(sin, cos)` 호출 쌍을 SIMD 구현 `__sincos_stret` 로 접어 드문 입력에서 1 ulp 어긋나기 때문 (C++ `core/libm.hpp`).
  atan2/log 는 쌍 접기가 없어 직접 libcall 그대로, sqrt/floor 는 양쪽 모두 하드웨어 명령이라 그대로다.

## occupancy_grid (`maps/grid/`)

ROS map_server 스타일. yaml + 그레이스케일 이미지(P2 ASCII pgm — git diff 가 읽혀야 하므로 P5 금지).

```yaml
type: occupancy_grid
image: office01.pgm      # 0(검정)=occupied, 255(흰색)=free
resolution: 0.25         # meters / pixel
origin: [0.0, 0.0]       # 이미지 좌하단 픽셀의 world pose (x, y) — θ 는 쓰지 않는다
```

- 판정: `occ = 1 − pixel/255`; `occ > free_thresh(기본 0.65)` 이면 occupied. 애매값 없음(0 또는 255 만 쓴다).
- 좌표 변환(고정식): 셀 `(r, c)` 의 중심 world 점 = `(origin_x + (c+0.5)·res, origin_y + ((H−1−r)+0.5)·res)`,
  역변환 `c = floor((x−origin_x)/res)`, `r = (H−1) − floor((y−origin_y)/res)`.

## scenario (`maps/scenarios/`)

알고리즘이 소비하는 **입력 스트림**의 정의. 알고리즘은 `u_noisy` 와 측정 `z` 만 본다 —
GT pose는 시각화와 metric 의 몫이다.

```yaml
map: ../grid/office01.yaml   # scenario 파일 기준 상대 경로
path:                        # waypoint (world 좌표) 2개 이상 — trajectory의 폴리라인
  - [1.5, 1.5]
  - [10.5, 1.5]
step_meters: 0.5             # 등간격(arc length) resampling 간격 (m). 마지막 스텝은 잔여 거리(더 짧을 수 있다)
sensor:
  type: beam                 # beam | landmarks | detections — 알고리즘이 required_capabilities()로 선언하는 쪽과 일치해야 한다
  beams: 90                  # beam 만: 광선 수. 각도는 θ − fov/2 + i·fov/(beams−1), i=0..beams−1 (양끝 포함)
  fov_deg: 180               # beam 만: 부채꼴 개방각(도). 360 도 허용
  range_max: 6.0             # 광선 최대 거리(m) / landmark 관측 가시 범위(m)
  sigma_range: 0.05          # beam: 빔 방향 거리 Gaussian σ(m). landmarks: range σ(m)
  sigma_bearing: 0.03        # landmarks/detections 만: bearing Gaussian σ(rad)
  every: 10                  # 선택: 이 센서가 측정하는 스텝 간격 (아래 "서로 다른 주기"). 생략 = 1 (매 스텝)
  p_detect: 0.9              # 선택, landmarks/detections 만: 보이는 landmark가 관측될 확률. 생략 = 1
  false_rate: 1.0            # 선택, detections 만: 스텝당 false detection의 평균 개수(Poisson λ). 생략 = 0
landmarks:                   # 선택(양쪽 타입 모두): GT 점 landmark 목록 — id = 목록 순서(0부터).
  - [4.5, 1.5]             # landmarks 센서: 관측의 id 가 곧 이 순서. beam 시나리오: 측정·시각화
                           # 전용(알고리즘은 절대 읽지 않는다) — features 섹션은 알고리즘의 발견 순서가
                           # 이 목록 순서와 같도록 시나리오를 작성한다
odom_noise:                  # odometry 명령에 더하는 Gaussian (θ 는 rad)
  sigma_xy: 0.05
  sigma_theta: 0.035
seed: 42                     # core/rng splitmix64 시드 — 드로 순서가 계약의 일부다 (아래)
loop_closures:               # 선택: front end가 냈다고 가정하는 loop closure 제약 (아래 "loop closure 제약")
  radius: 0.75               # m — 두 pose의 거리가 이 안이면 올바른 loop closure의 후보
  min_gap: 20                # 스텝 — j − i ≥ min_gap 인 쌍만 loop closure로 본다
  sigma_xy: 0.05             # m   — relative pose의 Gaussian σ
  sigma_theta: 0.02          # rad — relative pose의 Gaussian σ
  p_detect: 0.3              # 선택: 후보가 실제로 제약이 될 확률. 생략 = 1
  p_false: 0.1               # 선택: 스텝마다 무관한 두 장소를 잇는 잘못된 제약이 생길 확률. 생략 = 0
  aliases:                   # 선택: 서로 구별되지 않는 두 장소의 목록. 생략 = 없음
    - {a: [1.875, 4.5, 90], b: [10.125, 4.5, -90], radius: 1.0, p: 0.3}   # pose는 [x, y, θ(도)]
points:                      # 선택: 3D 점. id = list, walls, box 순서로 0부터 (아래 "3D 점")
  list: [[1.0, 2.0, 0.5]]    # 직접 적은 점 [x, y, z] (m)
  walls: {count: 300, z_min: 0.1, z_max: 2.4}                 # 벽면 위에 무작위로 놓은 점
  box: {count: 50, min: [1, 1, 0], max: [3, 2, 1]}            # 상자 안에 무작위로 놓은 점
camera:                      # 선택: 3D 점을 보는 pinhole camera (아래 "camera 모델"). points가 있어야 한다
  width: 640                 # 픽셀
  height: 480
  fx: 420.0                  # 픽셀 단위 초점 거리
  fy: 420.0
  cx: 320.0                  # principal point (픽셀)
  cy: 240.0
  mount: [0.2, 0.0, 0.6, 0, 0, 0]   # body에서 본 카메라 [x, y, z (m), roll, pitch, yaw (도)]
  depth_min: 0.2             # m — 이보다 가깝거나 먼 점은 보이지 않는다
  depth_max: 8.0
  sigma_pixel: 1.0           # 픽셀 — u, v 각각의 Gaussian σ
  p_detect: 0.9              # 선택: 보이는 점이 관측될 확률. 생략 = 1
  p_outlier: 0.1             # 선택: 관측된 점의 픽셀이 엉뚱한 곳일 확률. 생략 = 0
  false_rate: 5.0            # 선택: frame 당 어느 점과도 무관한 feature의 평균 개수. 생략 = 0
  ids: given                 # 선택: given(기본) | hidden — feature에 점 id를 싣는지
  baseline: 0.12             # 선택: m — 있으면 stereo. 오른쪽 카메라가 이만큼 오른쪽에 있다
  descriptor_flip: 0.05      # 선택: 있으면 256 비트 descriptor를 싣고, 비트마다 이 확률로 뒤집는다 (0 … 0.5)
  every: 2                   # 선택: frame을 찍는 스텝 간격. 생략 = 1
imu:                         # 선택: body에 단 gyroscope와 accelerometer (아래 "IMU 모델"). spline이 있어야 한다
  per_tick: 20               # 스텝 사이의 sample 개수. sample 간격 dt = tick / per_tick
  sigma_gyro: 0.002          # rad/s/√Hz   — gyroscope의 noise density
  sigma_accel: 0.02          # m/s²/√Hz    — accelerometer의 noise density
  sigma_gyro_walk: 0.0001    # rad/s²/√Hz  — gyroscope bias의 random walk
  sigma_accel_walk: 0.001    # m/s³/√Hz    — accelerometer bias의 random walk
  gyro_bias: [0.01, 0, 0]    # 선택: rad/s — 첫 sample의 bias. 생략 = 0
  accel_bias: [0.1, 0, 0]    # 선택: m/s²  — 첫 sample의 bias. 생략 = 0
  gravity: 9.81              # 선택: m/s²  — 중력 가속도의 크기. 생략 = 9.81
world:                       # 선택: 3D world (아래 "3D world"). 세 목록 가운데 하나는 있어야 한다
  planes:                    # normal · p = offset 을 만족하는 무한 평면. normal의 길이는 1이 아니어도 된다
    - {normal: [0, 0, 1], offset: 0}
  boxes:                     # 축에 나란한 상자 (m)
    - {min: [5, 4, 0], max: [10, 7.5, 3]}
  poles:                     # 수직 원기둥의 옆면 (m)
    - {x: 6.0, y: 1.0, radius: 0.1, z_min: 0, z_max: 3}
lidar:                       # 선택: body에 단 회전하는 multi-ring LiDAR (아래 "LiDAR 모델"). spline과 world가 있어야 한다
  rings: 16
  columns: 180               # 한 바퀴의 방위각 개수
  elevation_deg: [-15, 15]   # 첫 ring과 마지막 ring의 고도각. 그 사이는 등간격
  range_min: 0.5             # m — 이보다 가깝거나 먼 표면은 재지 못한다
  range_max: 15.0
  sigma_range: 0.02          # m — 거리의 Gaussian σ
  resolution: 0.002          # m — 거리를 재는 최소 단위
  mount: [0.05, 0, 0.1, 0, 0, 0]    # 선택: body에서 본 LiDAR [x, y, z (m), roll, pitch, yaw (도)]. 생략 = 0
  every: 1                   # 선택: 한 바퀴를 도는 시간(스텝 수). 생략 = 1
```

`path`와 `step_meters` 대신 `poses3`를 쓸 수 있다. body의 SE(3) pose를 스텝마다 하나씩 직접 적은 목록으로, 각 항목은
`[x, y, z (m), roll, pitch, yaw (도)]`다. resampling 하지 않는다.

`path`와 `step_meters` 대신 `spline`을 쓸 수도 있다. 시각이 있는 매끄러운 SE(3) trajectory이고, IMU처럼 속도와 가속도가 필요한
센서는 이 선언이 있어야 한다(아래 "spline trajectory"). 세 선언 가운데 정확히 하나만 쓴다.

```yaml
spline:
  tick: 0.1                  # s — 스텝 사이의 시간
  knot: 0.5                  # s — 이웃한 control point 사이의 시간
  control:                   # control point 4개 이상, [x, y, z (m), roll, pitch, yaw (도)]
    - [1.0, 1.0, 0.4, 0, 0, 0]
    # …
```

### trajectory resampling (정확히)

1. waypoint 폴리라인을 호 길이 `step_meters` 로 균일 분할해 `p_0 … p_T` 를 만든다
   (`p_0` = 첫 waypoint, 마지막 스텝은 잔여 거리만큼만 이동 — 짧아져도 스텝으로 친다).
2. heading: `θ_k` = 구간 k(= `p_k → p_{k+1}`)의 방향 각. 마지막 점 `θ_T` 는 직전 구간의 방향을 유지한다.
   모서리에서는 해당 스텝의 `dθ` 에 회전 전체가 한 번에 실린다 (회전 스텝 분할 없음 — 계약).
3. odometry 명령: `u_t = gt_{t−1}⁻¹ ⊕ gt_t` (정확한 합성 역원, 노이즈 이전). noisy odometry는
   `u_noisy = (dx + εx, dy + εy, wrap(dθ + εθ))`, `εx, εy ~ N(0, sigma_xy)`, `εθ ~ N(0, sigma_theta)`.

### 드로 순서 (결정성 계약)

스텝 t 에서 **먼저 관측 노이즈, 그다음 다음 이동을 위한 odometry 노이즈**를 뽑는다. 관측 순서:
beam — 빔 0부터 beams−1 까지 순서대로 `gaussian(0, sigma_range)`; landmarks — id 오름차순으로
`range` 노이즈 후 `bearing` 노이즈 (가시적이지 않은 landmark는 드로를 소비하지 않는다). odometry는
`(εx, εy, εθ)` 순서로, 이 순서가 곧 스트림 순서다. 스텝 0 은 도착 명령이 없으므로 odom 필드를 생략하고,
마지막 스텝에서는 나갈 이동이 없으니 odometry 노이즈를 뽑지 않는다. Step(t) 의 `odom` 은 t 에 도달한
명령 u_t 이고, 그 노이즈는 직전 스텝 처리 때 뽑혔다.

particle filter의 particle 샘플링 드로는 알고리즘 내부(알고리즘 코드 소관)다. 무작위성이 필요한 알고리즘은
configs 에 자기 `seed` 파라미터(int)를 선언하고, demo 가 시나리오의 `seed` 값을 그 파라미터로
넘긴다. 알고리즘은 `substream(seed, ESTIMATOR)`에서 뽑으므로 시뮬레이션의 노이즈와 겹치지 않는다.

센서 파라미터도 같은 주입 계약으로 전달된다: 알고리즘이 `beams`(int), `fov_deg`, `range_max`,
`sigma_range`, `sigma_bearing`, `p_detect`, `false_rate`(float) 중 이름을 선언하면 demo는 시나리오 센서 블록의 해당 값을 그
파라미터로 그대로 옮긴다. 시나리오에 없는 필드(beam 시나리오의 `sigma_bearing` 등)를 선언한 알고리즘은
로드 시 오류 — 조용히 기본값으로 넘어가지 않는다. 카메라의 `width`, `height`(int), `fx`, `fy`, `cx`, `cy`, `sigma_pixel`,
`baseline`(float)도 같은 방법으로 `camera:` 블록에서 옮긴다. 알고리즘은 센서를 파라미터로만 보고, 시나리오 객체를
직접 읽지 않는다.

start pose는 안다고 가정하므로, 알고리즘이 `x0`, `y0`, `theta_deg`(float)를 선언하면 demo는 시나리오의 첫 GT
pose를 그 파라미터로 옮긴다(`theta_deg = θ·(180/π)`). config 하나로 출발점이 다른 시나리오를 돌릴 수 있다.

`fastslam_1` 의 드로 순서: t = 0 에는 드로가 없다(모든 particle이 start pose에서 출발한다). t ≥ 1 에서는 particle
오름차순으로 `(εx, εy, εθ)` 를 뽑고(Gaussian마다 uniform 두 번), 모든 관측을 처리한 뒤 그 스텝에 resampling을 할 때만
uniform 하나를 뽑는다. 관측 처리는 드로를 쓰지 않는다.

### beam 센서 모델 (DDA raycast)

광선 원점 = GT pose `(x,y)`, 각도 `φ_i`. grid DDA(Amanatides & Woo)로 첫 occupied 셀을 찾는다:
- 광선이 occupied 셀의 닫힌 정사각형 경계에 처음 들어서는 지점의까지 거리가 `r_hit < range_max` 이면
  **hit**: 관측 거리 = 그 진입 거리 (+ 노이즈). miss(범위 초과)는 점을 내지 않는다 — 스캔은 hit 점 목록.
- 관측 점은 **robot frame**으로 저장: 세계 좌표 끝점 `e` 에 대해 `z = R(−θ)(e − p)` (노이즈는 빔 방향
  거리에만 더한다). 알고리즘이 자기 추정 pose로 world 복원하는 것이 과제다 — GT 를 새지 않는다.

### landmarks 센서 모델

가시성 = GT pose 에서 landmark 점까지의 선분이 occupied 셀을 통과하지 않음(교차 판정 고정식: 세그먼트
vs 셀 정사각형). 가시이면 `range = dist + εr`,
`bearing = wrap(wrap(atan2(dy, dx) − θ_gt) + εβ)` — 정확한 bearing 을 먼저 접고 노이즈를 더한 뒤 **다시** 끈다
(바깥 wrap 없이는 노이즈가 π 를 넘어 새어나간다).

### detections 센서 모델 (id 없는 landmark 관측)

`landmarks`와 같은 기하와 노이즈를 쓰지만 관측에 id가 없다. 어느 landmark에서 왔는지(correspondence)는
알고리즘이 정한다. 한 스텝의 관측은 세 단계로 만든다.

1. landmark를 id 오름차순으로 돌며 보이는 것마다 `bernoulli(p_detect)` → 관측되면 `range` 노이즈, `bearing` 노이즈.
   관측되지 않은 landmark(missed detection)는 노이즈를 뽑지 않는다.
2. false detection의 개수 `n = poisson(false_rate)`. 각각 `bearing = −π + 2π·uniform01()` 다음에
   `range = range_max·uniform01()`. 측정 공간 `[−π, π) × [0, range_max)` 위에서 균일하므로 clutter의 밀도는
   `λ/(2π·range_max)`로 상수다. 벽에 의한 가림은 적용하지 않는다.
3. 목록을 섞는다. `k = n_all−1 … 1`에 대해 `j = below(k+1)`, `k` 번째와 `j` 번째를 바꾼다(Fisher–Yates). 섞지 않으면
   목록 순서가 id를 드러낸다.

`Step.detections`는 `(bearing, range)` 목록이고, `Step.detection_ids`는 같은 순서의 정답이다(landmark id,
false detection은 −1). 정답은 `gt`와 같이 **시각화와 metric 전용**이며 알고리즘은 읽지 않는다.

`landmarks` 센서도 `p_detect`를 받는다. `false_rate`는 `detections`에만 쓸 수 있고 그 밖의 센서에서는 로드 오류다.

### loop closure 제약

pose graph의 back end는 front end가 준 loop closure를 입력으로 받는다. 여기서는 front end를 구현하는 대신 그 출력을
시뮬레이션한다. 센서 종류와 무관하게 어느 시나리오에나 붙는다. 스텝 `j`의 `Step.loops`는 과거 스텝 `i` 와의 제약
`(i, d)` 목록이고 `d`는 노드 `i`의 프레임에서 본 relative pose `gt_i⁻¹ ⊕ gt_j`의 측정값이다. `Step.loop_inliers`는
같은 순서의 정답(올바른 제약이면 true)으로, 역시 시각화와 metric 전용이다. 제약은 세 종류이며 종류마다 난수 스트림이
따로 있다(아래 "하위 스트림"). 그래서 `p_false`를 바꿔도 올바른 제약, 관측, odometry는 바뀌지 않는다.

후보 `i`의 범위는 항상 `0 ≤ i ≤ j − min_gap`이고, 거리는 GT 위치 사이의 유클리드 거리다. 최솟값이 같으면 작은 `i`를
고른다. "노이즈"는 `d`에 `N(0, sigma_xy)`, `N(0, sigma_xy)`, `N(0, sigma_theta)`를 x, y, θ 순서로 더하고 θ를 wrap 하는 것이다.

1. **올바른 제약** (스트림 `LOOP_TRUE`): `i` = `gt_j`에 가장 가까운 후보. 거리가 `radius`를 넘으면 없음(드로 없음).
   `bernoulli(p_detect)` → `d = gt_i⁻¹ ⊕ gt_j` + 노이즈.
2. **구별되지 않는 장소** (스트림 `LOOP_ALIAS`): alias `(a, b, radius, p)`는 "`b` 주변이 `a` 주변과 똑같아 보인다"는 뜻이다.
   목록 순서로, 각 alias에서 `(a, b)` 다음 `(b, a)` 방향으로 확인한다. 방향 `(from, to)`에서 `gt_j`가 `to`에서
   `radius` 안에 있으면 겉보기 pose `q = from ⊕ (to⁻¹ ⊕ gt_j)`를 만들고, `from`에서 `radius` 안에 있는 후보 중 `q`에 가장
   가까운 `i`를 고른다. 있으면 `bernoulli(p)` → `d = gt_i⁻¹ ⊕ q` + 노이즈. 같은 alias에서 나온 잘못된 제약들은 서로
   모순되지 않는다. 그래서 무작위 제약보다 가려내기 어렵다.
3. **무작위 제약** (스트림 `LOOP_RANDOM`): `gt_j` 와의 거리가 `radius`를 넘는 후보를 `i` 오름차순으로 모은다. 비어 있으면
   드로 없음. `bernoulli(p_false)` → `i` = 목록의 `below(n)` 번째, `dx = radius·(2·uniform01() − 1)`, `dy`도 같은 식,
   `dθ = N(0, sigma_theta)`. 떨어진 두 장소를 같은 장소라고 잘못 판단한 측정이다.

한 스텝의 목록은 `i` 오름차순으로 정렬한다(같은 `i`는 위 1, 2, 3의 순서 유지).

### capability

`required_capabilities()`의 값은 두 종류다.

- **주 센서** `beam`, `landmarks`, `detections`: 시나리오의 `sensor.type`과 같은 이름이다. 추정기가 주 센서를 하나라도
  선언했으면 시나리오의 `sensor.type` 이 **그중 하나**여야 한다. 하나도 선언하지 않으면 주 센서를 쓰지 않는다는 뜻이고
  어떤 `sensor.type` 이든 된다.
- **추가 입력** `loop_closures`, `imu`, `camera`, `camera_ids`(`ids: given`), `camera_stereo`(`baseline`),
  `camera_descriptors`(`descriptor_flip`), `lidar`: 선언한 것은 **모두** 시나리오에 있어야 한다. 시나리오에만 있고 추정기가 선언하지 않은 입력은
  무시된다. 그래서 새 입력이 생겨도 기존 추정기는 바뀌지 않는다.

demo는 실행 전에 이 규칙을 검사한다(`core/estimator`의 `check_capabilities`).

## SE(3)와 3D 센서

### 좌표계와 SE(3)

- **world**: x, y는 지도 평면, z는 위쪽(m). **body**: x 앞, y 왼쪽, z 위. **camera**: x 오른쪽, y 아래, z 앞(광축).
- `Pose3 = (R, t)`는 `T_ab`, 곧 `b` 좌표계의 점을 `a` 좌표계로 옮기는 변환이다. `R`은 3×3 행렬을 row-major로 편 9개 수다.
  trace에는 `[x, y, z, qx, qy, qz, qw]` (`qw ≥ 0`)로 싣는다.
- 고정식은 언어마다 한 파일에만 있다(`core/se3`). 합은 왼쪽부터 더한다.
  - `compose(a, b) = (R_a R_b, R_a t_b + t_a)`, `inverse(a) = (R_aᵀ, −R_aᵀ t_a)`
  - `act(a, p) = R_a p + t_a`, `act_inverse(a, p) = R_aᵀ (p − t_a)`
  - `from_rpy(roll, pitch, yaw) = R_z(yaw) R_y(pitch) R_x(roll)`, `lift(x, y, θ) = (R_z(θ), (x, y, 0))`
  - `so3_exp/so3_log/se3_exp/se3_log`: tangent는 `(ρ, φ)`, 병진이 먼저다(Solà et al., arXiv:1812.01537의 순서).
- 평면 경로(`path`)에서 body pose는 `lift(gt)`다. `poses3`와 `spline` 시나리오에서는 선언한 pose가 body pose이고
  `gt = (x, y, wrap(yaw))`, odometry는 이 `gt`로 만든 평면 명령이다. 이 두 경우에만 `Step.gt3`를 싣는다.
- 카메라 pose는 `T_world_camera = body ⊕ mount ⊕ OPTICAL`. `OPTICAL`은 body 축에서 camera 축으로 가는 고정 회전이다
  (`x_c = −y_b`, `y_c = −z_b`, `z_c = x_b`).

### 3D 점

드로는 `substream(seed, WORLD)`, 순서는 `walls` 다음 `box`다. `list`는 드로가 없다.

- **walls**: occupied cell과 free cell이 맞닿은 면을 모은다. occupied cell을 row-major로 돌며 위(row−1), 아래(row+1),
  왼쪽(col−1), 오른쪽(col+1) 이웃이 지도 안의 free cell이면 면 하나다. 점마다 `면 = below(면 개수)`,
  `s = uniform01()` (면 위 위치, 좌표가 커지는 방향), `z = z_min + (z_max − z_min)·uniform01()`. 점은 면에서 free 쪽으로
  **0.01 m** 떨어진 곳에 둔다. 벽 위에 정확히 두면 벽이 점을 가린다. 면이 하나도 없으면 로드 오류다.
- **box**: 축마다 `min + (max − min)·uniform01()`, x, y, z 순서.
- **descriptor**: `camera.descriptor_flip`이 있으면 점마다 256 비트를 `substream(seed, DESCRIPTOR)`에서 id 순서로 뽑는다.
  32 비트 단어 8개이고, 단어 하나는 `next() >> 32`다. 비트 `k`는 단어 `k >> 5`의 `k & 31` 번째 비트다. trace에는
  단어마다 16진수 8자리씩, 단어 0부터 이어 붙인 64자 문자열로 싣는다.

### camera 모델 (pinhole)

`p_c = act_inverse(T_world_camera, p)`, `z` = `p_c`의 셋째 성분일 때 `u = fx·x/z + cx`, `v = fy·y/z + cy`. 렌즈 왜곡은 없다.
픽셀 `(u, v)`는 실수이고 영상은 `[0, width) × [0, height)`다. 점은 다음을 모두 만족하면 보인다.

1. `depth_min ≤ z ≤ depth_max`
2. 노이즈 없는 `(u, v)`가 영상 안
3. 벽에 가리지 않음: 벽은 높이가 무한한 기둥으로 본다. 카메라 중심에서 점의 (x, y)까지 `raycast`가 그 거리 안에서 아무것도
   맞지 않아야 한다. 시나리오에 `world`가 있으면 격자 대신 그 world로 판정한다. 카메라 중심에서 점으로 가는 광선이 점보다
   가까운 표면에 맞으면 가려진 것이다.

`baseline` `b`가 있으면 오른쪽 카메라의 중심은 camera 좌표 `(b, 0, 0)`이고 회전과 intrinsic은 같다(rectified stereo).
오른쪽 영상의 열은 `u_right = u − fx·b/z`이고 행은 같다. 오른쪽 영상 안에 있고 오른쪽 중심에서도 벽에 가리지 않으면 관측된다.

드로는 `substream(seed, CAMERA)`. frame마다 점 id 오름차순으로, 보이는 점에 대해:

1. `bernoulli(p_detect)`. 실패하면 이 점은 끝.
2. `bernoulli(p_outlier)`. outlier면 `u = width·uniform01()`, `v = height·uniform01()`이고 `u_right`는 없다.
   아니면 `u += N(0, sigma_pixel)`, `v += N(0, sigma_pixel)`. 결과가 영상 밖이면 관측되지 않는다(이 점은 끝).
3. inlier이고 오른쪽에서도 보이면 `u_right += N(0, sigma_pixel)`. 결과가 영상 밖이면 `u_right`를 싣지 않는다.
4. descriptor의 비트를 확률 `f = descriptor_flip`로 뒤집는다: `k = −1`에서 시작해
   `k += 1 + floor(ln(1 − uniform01()) / ln(1 − f))`를 `k ≥ 256`이 될 때까지 되풀이하며 비트 `k`를 뒤집는다.
   비트마다 따로 뽑는 것과 분포가 같고 드로는 평균 `256f + 1` 번이다. `f = 0`이면 드로가 없다.

그다음 `n = poisson(false_rate)` 개의 false feature: `u = width·uniform01()`, `v = height·uniform01()`, descriptor가 있으면 새 단어
8개. `ids: hidden`이면 마지막에 `detections`와 같은 방법으로 목록을 섞는다.

`Step.features`의 항목은 `(u, v)`와 선택 필드 `id`, `u_right`, `descriptor`다. `ids: given`이면 `id`는 front end의 matching이
정한 점 id다. outlier도 id를 가진다. 곧 잘못된 match다. false feature에는 id가 없다. `ids: hidden`이면 모두 없다.
정답 `Step.feature_ids`는 같은 순서로, 픽셀이 실제로 그 점의 상이면 점 id, outlier와 false feature는 −1이다.
`Step.camera_gt`는 `T_world_camera`의 참값이다. `gt`, `gt3`와 함께 시각화와 metric 전용이다.

### 렌더링한 영상

`core/render`는 texture를 입힌 사각형(facet)들을 위의 pinhole 모델로 본 grayscale 영상을 만든다. 결과는 언어 간에 byte 단위로 같다.
그래서 픽셀마다 하는 계산에는 sin, ln, exp를 쓰지 않는다.

- facet은 점 `corner + a·right + b·down` (`0 ≤ a < width`, `0 ≤ b < height`)의 집합이다. `right`와 `down`은 서로 직교하는 단위벡터다.
- 픽셀 `(col, row)`의 값은 `(col + du, row + dv)` (`du, dv ∈ {0.25, 0.75}`)를 지나는 광선 네 개의 평균이다. 광선마다 가장 가까운
  facet의 texture를 bilinear로 읽고, 맞는 facet이 없으면 128이다.
- 센서의 출력은 `gain·x + offset + sigma·n`을 byte로 바꾼 값이다. `n`은 픽셀마다 64비트 난수 하나(행 우선)의 16비트 조각 넷을
  더해 만든다: `n = (합 − 131070) / 65536 · √3`. `sigma = 0`이면 드로가 없다.
- `mosaic` texture는 바탕 128 위에 도형을 차례로 덮는다. 도형마다 드로는 일곱 번이다: 중심 열, 중심 행, 반너비, 반높이, 값 둘, 종류.

## 시각이 있는 trajectory와 IMU

### spline trajectory

uniform cubic B-spline이다. 좌표는 `(x, y, z, roll, pitch, yaw)` 6개이고 좌표마다 따로 보간한다. control point의 각은 도에서
라디안으로 바꾼 뒤 보간하며 접지 않는다. 그래서 두 바퀴 도는 trajectory는 yaw를 720까지 적는다. 이웃한 yaw의 차이가 그대로
회전량이다. 위치와 각이 모두 C²이므로 가속도와 각속도가 연속이다. roll, pitch, yaw에서 회전 행렬과 각속도로 가는 식에는 특이점이
없다(특이점은 역변환에만 있다).

control point가 `N` 개면 길이는 `(N − 3)·knot` 초이고, 스텝은 `t = 0 … floor(길이/tick + 1e-9)`, `Step.stamp = t·tick`이다.
시각 `τ`에서 (고정식)

```
s = τ / knot,  i = min(floor(s), N − 4),  u = s − i
b0 = (1 − u)³/6,  b2 = (−3u³ + 3u² + 3u + 1)/6,  b3 = u³/6
값   = c1 + b0·(c0 − c1) + b2·(c2 − c1) + b3·(c3 − c1)          # c0 … c3 = control[i … i+3]
```

이고 1차, 2차 도함수도 같은 꼴에 `b`의 도함수를 넣고 `knot`, `knot²`로 나눈다. `b1`을 쓰지 않는 꼴이라, 이어진 네 control point가
같으면 값이 정확히 일정하고 도함수가 정확히 0이다. 정지 구간은 이렇게 적는다. trajectory는 이어진 네 control point의 convex hull
안에 있으므로, control point를 잇는 선이 벽에서 떨어져 있으면 trajectory도 벽을 지나지 않는다.

- 속도 `v`와 가속도 `a`는 위치의 도함수이고 world 좌표다.
- 각속도 `ω`는 body 좌표다. `R = R_z(ψ)R_y(θ)R_x(φ)`에서
  `ω = (φ̇ − ψ̇ sin θ, θ̇ cos φ + ψ̇ cos θ sin φ, −θ̇ sin φ + ψ̇ cos θ cos φ)` (`core/se3`의 `body_rate`).

`spline` 시나리오의 모든 스텝은 `Step.stamp`(초)를 싣는다. `Episode.start`는 첫 스텝의 body pose와 속도다. start pose를 안다는 가정의
3D 판이므로 알고리즘이 읽어도 된다.

### 서로 다른 주기

스텝은 기준 tick이다. 센서 블록의 `every: n`은 그 센서가 `t mod n = 0`인 스텝에서만 측정한다는 뜻이다. 쉬는 스텝에는 필드가 없고
드로도 없다. IMU는 반대로 tick 사이에 여러 번 측정하므로 `per_tick`으로 적는다. 주 센서의 `every`가 1보다 크면
`scan`/`obs`/`detections`가 모두 없는 스텝이 생긴다. 매 스텝 관측을 요구하는 추정기에는 그런 시나리오를 주지 않는다.

### IMU 모델

IMU는 body 원점에 있고 축이 body와 같다. 그래서 body와 IMU를 구별하지 않으며, 카메라의 `mount`가 곧 IMU에 대한 extrinsic이다.
gyroscope는 body 각속도, accelerometer는 specific force를 잰다. `g = (0, 0, −gravity)`일 때 시각 `τ`의 참값은

```
ω(τ),   f(τ) = R(τ)ᵀ (a(τ) − g)
```

이다. trajectory의 도함수를 식으로 구한 값이라 수치 미분의 오차가 없다. 정지해 있으면 `f`는 위를 향하고 크기가 `gravity`다.

`dt = tick/per_tick`이다. sample `k = 0, 1, …`의 시각은 `(k/per_tick)·tick`이고, sample 0은 스텝 0에, sample
`(t−1)·per_tick + 1 … t·per_tick`은 스텝 `t`에 실린다. 스텝의 마지막 sample은 시각이 정확히 `stamp`다. 측정값은

```
gyro_k  = ω + bg_k + sigma_gyro /√dt · n,    bg_{k+1} = bg_k + sigma_gyro_walk ·√dt · n
accel_k = f + ba_k + sigma_accel/√dt · n,    ba_{k+1} = ba_k + sigma_accel_walk·√dt · n        # n ~ N(0, 1), 성분마다 독립
```

이다. noise density를 `√dt`로 나누는 까닭은, 연속 시간 white noise를 `dt` 동안 평균한 값의 분산이 `density²/dt`이기
때문이다. `per_tick`을 바꿔도 적분한 결과의 분산이 같다.

드로는 `substream(seed, IMU)`. sample마다 표준 정규 12개를 뽑는다. gyro 노이즈 x, y, z, accel 노이즈 x, y, z, 다음 sample까지의
gyro bias 변화 x, y, z, accel bias 변화 x, y, z 순서다. σ가 0이어도 뽑는다. σ 하나를 바꾼 두 실행이 같은 표준 정규 수열을
쓰게 하여, 차이가 σ에서만 나오게 한다.

`Step.imu`는 `(stamp, gyro, accel)`의 목록이고, `Step.imu_gt`는 그 스텝의 `stamp`에서 body 속도(world 좌표)와 두 bias의 참값이다.
`imu_gt`는 `gt3`와 함께 시각화와 metric 전용이다. trace에는 sample 하나를 수 7개 `[stamp, gx, gy, gz, ax, ay, az]`로 싣고 정답은
`{v, bg, ba}`로 싣는다.

알고리즘이 `tick`, `sigma_gyro`, `sigma_accel`, `sigma_gyro_walk`, `sigma_accel_walk`, `gravity`(float)를 파라미터로 선언하면 demo가
시나리오의 값을 옮긴다. 첫 sample의 bias는 옮기지 않는다. 실제로도 모르는 값이다. body에서 본 카메라의 pose `T_body_camera`는
`Episode.body_camera`에 있다. calibration으로 아는 값이므로 알고리즘이 읽어도 된다.

## 3D world와 LiDAR

### 3D world

`world`는 평면, 상자, 기둥의 목록이고 LiDAR와 카메라의 가림 판정이 쓴다. 평면 주 센서(`beam`, `landmarks`, `detections`)와
`replay.py`는 계속 격자를 쓰므로, 두 선언은 같은 장소를 나타내야 한다. 저장소의 시나리오는 상자와 벽을 격자의 occupied
cell에 맞추고, 기둥은 격자에 넣지 않는다.

원점 `o`에서 단위 방향 `d`로 나간 광선이 맞는 거리 `r`은 아래 후보 가운데 가장 작은 값이다. 조건은 모두 `r > 0`을 포함한다.
0으로 나누어 생긴 `NaN`과 무한대는 조건을 만족하지 않으므로 맞지 않은 것이 된다. 합은 왼쪽부터 더한다.

- **평면** `(n, c)`: `r = (c − n·o) / (n·d)`.
- **상자**: 축마다 `a = (min − o)/d`, `b = (max − o)/d`로 두고 `near = max(min(a, b))`, `far = min(max(a, b))`일 때
  `near ≤ far`이면 `r = near`. `d`의 성분이 0인 축은 `o`가 `[min, max]` 안이면 제약이 없고, 밖이면 맞지 않는다. 원점이 상자
  안에 있으면 `near ≤ 0`이라 그 상자는 보이지 않는다.
- **기둥**: `x = o_x − pole_x`, `y = o_y − pole_y`, `a = d_x² + d_y²`, `b = x·d_x + y·d_y`, `q = x² + y² − radius²`일 때
  `r = (−b − √(b² − a·q)) / a`이고, 맞은 높이 `o_z + r·d_z`가 `[z_min, z_max]` 안이어야 한다. 옆면의 바깥쪽만 있고 위아래
  뚜껑은 없다.

### LiDAR 모델

LiDAR 좌표계는 body와 같은 축 방향(x 앞, y 왼쪽, z 위)을 쓰고 pose는 `T_world_lidar = body ⊕ mount`다. ring `i`의 고도각은
`el_i = lo + i·(hi − lo)/(rings − 1)`(도에서 라디안으로 바꾼다. ring이 하나면 `lo`), column `c`의 방위각은
`az_c = −π + 2π·(c/columns)`다. 뒤쪽에서 시작해 반시계 방향으로 한 바퀴 돈다. LiDAR 좌표에서 본 광선의 방향은
`(cos el·cos az, cos el·sin az, sin el)`이다.

한 바퀴(sweep)는 `every`개 스텝에 걸치고 스텝의 `stamp`에서 끝난다. 한 column의 ring은 동시에 발사하며, column `c`의 시각은
`stamp + δ_c`, `δ_c = ((c + 1 − columns)/columns)·(every·tick) ≤ 0`이다. 마지막 column이 `stamp`에 놓인다. 첫 sweep은
`t = every`에서 끝나고 `t = 0`에는 scan이 없다. 광선의 원점과 방향은 **그 column의 시각의 pose**로 계산한다. 그래서 움직이는 동안 잰
scan에는 motion distortion이 있다.

광선마다 거리 `r`을 구하고, 맞은 것이 없거나 `r < range_min`이거나 `r > range_max`이면 return이 없다(값 0). 그 밖에는
`max(0, floor((r + N(0, sigma_range))/resolution + 0.5))`를 싣는다. 드로는 `substream(seed, LIDAR)`에서 column 순서로, column 안에서는
ring 순서로, **return이 없는 광선도** 정규 분포 하나씩이다. world나 거리 한계를 바꾼 두 실행이 광선마다 같은 노이즈를 쓰게 한다.

`Step.cloud`는 이 정수의 목록(range image)이고 순서는 드로 순서와 같다. 곧 `cloud[c·rings + i]`가 column `c`, ring `i`의 값이다.
실제 LiDAR의 packet도 거리를 정수로 싣는다. 점 좌표보다 짧고 같은 정보를 담으므로 trace에도 그대로 싣는다.
`core/lidar`의 `Lidar(config, tick)`이 이 목록을 점으로 바꾼다. `decode(cloud)`는 return이 있는 광선마다 LiDAR 좌표의 점
`거리·방향`, ring 번호, `δ_c`를 같은 순서로 준다. 점은 모두 자기가 측정된 시각의 LiDAR 좌표에 있다. 한 시각의 좌표로 모으는
계산(deskewing)은 알고리즘의 몫이다.

`Episode.lidar`는 `lidar` 블록, `Episode.tick`은 `spline.tick`이다. 둘 다 데이터시트와 calibration으로 아는 값이므로 알고리즘이
읽어도 된다. 알고리즘이 `lidar_sigma_range`(float)를 파라미터로 선언하면 demo가 `lidar.sigma_range`를 옮긴다. 정답 필드는 따로
없다. 점마다의 참값은 `gt3`의 trajectory와 `world`로 정해진다.

## 확장 설계

새 입력은 다음 규칙으로 붙인다. 기존 시나리오, trace, 추정기가 바뀌지 않는 이유가 이 규칙이다.

1. **블록 하나, 필드 하나, capability 하나, 스트림 하나.** 새 입력은 시나리오의 최상위 블록(`loop_closures:`, `camera:`)으로
   선언하고, `Step`의 선택 필드로 싣고, 추가 입력 capability로 요구하고, 자기 하위 스트림에서 드로한다. 블록이 없으면 필드도
   드로도 없다.
2. **`sensor:`는 평면 주 센서 하나**로 남는다. `scan`/`obs`/`detections` 가운데 정확히 하나가 있다는 규칙은 그대로이고, 추가
   입력은 그와 독립이다. 그래서 LiDAR와 카메라를 한 실행에서 함께 쓸 수 있다.
3. **정답은 별도 필드.** 관측 타입에는 알고리즘이 볼 수 있는 것만 넣고, 정답은 같은 순서의 목록으로 `Step`에 둔다.
4. **trajectory와 센서의 분리.** 센서는 body의 `Pose3`만 받는다. trajectory가 polyline인지 목록인지 spline인지 알지 못한다.

**S2 (매끄러운 trajectory, IMU, 서로 다른 주기).** 위 "시각이 있는 trajectory와 IMU"가 계약이다.

**S3 (3D world, 회전하는 LiDAR).** 위 "3D world와 LiDAR"가 계약이다. 처음 설계와 다른 점이 하나 있다. `Step.cloud`에 점마다 ring
번호와 시각 차이를 싣는 대신 정수 range image를 싣고, ring 번호와 시각 차이는 목록에서의 위치로 구한다. 점마다 좌표까지 수 5개로
실으면 trace가 훨씬 커진다.

## 확장 현황: S1, S2, S3, S4 모두 완료, 사용 가능

S1(id 없는 landmark 관측, missed/false detection, 잘못된 loop closure 제약, 구별되지 않는 장소), S2(시각이 있는 C² trajectory, IMU,
서로 다른 주기), S3(3D world, motion distortion이 있는 multi-ring LiDAR), S4(3D 점을 보는 pinhole camera, outlier, descriptor,
stereo)는 Python, C++, TypeScript에 모두 구현되어 있고 golden test와 engine parity를 통과한다.

| 쓰려는 것 | 시나리오 | 읽는 필드 (Python `Step` / C++ `Step` / TS `Step`) | capability |
|---|---|---|---|
| id 없는 landmark 관측 | `office01_unknown_ids` | `detections` (정답 `detection_ids`) | `DETECTIONS` |
| loop closure 제약 (잘못된 것 포함) | `loop01_wrong_loops` | `loops` (정답 `loop_inliers`) | `LOOP_CLOSURES` |
| 구별되지 않는 장소 | `loop01_ambiguous_places` | 위 둘 다 | 위 둘 중 필요한 것 |
| stereo 카메라로 도는 방 (loop 있음) | `room03_camera_loop` | `features` (정답 `feature_ids`, `camera_gt`), 점은 `Episode.points` | `CAMERA`, 필요하면 `CAMERA_IDS`, `CAMERA_STEREO`, `CAMERA_DESCRIPTORS` |
| 두 영상, match가 주어지고 20 %가 틀림 | `room03_two_views` | 위와 같고 `gt3`가 더 있다 | `CAMERA`, `CAMERA_IDS` |
| 두 영상, descriptor로 match를 찾아야 함 | `room03_unmatched_views` | 위와 같다 (`id` 없음) | `CAMERA`, `CAMERA_DESCRIPTORS` |
| IMU만 적분하는 방 걷기 (30 s, 200 Hz, 빠른 회전 있음) | `room03_imu_walk` | `imu`, `stamp` (정답 `imu_gt`, `gt3`), 첫 상태는 `Episode.start` | `IMU` |
| 처음 5.5 s를 정지해 있는 IMU (bias 초기화) | `room03_imu_rest` | 위와 같다 | `IMU` |
| 카메라 5 Hz와 IMU 200 Hz를 한 실행에서 | `room03_camera_imu` | `imu`, `features`, `stamp`, 카메라 calibration은 `Episode.body_camera` | `IMU`, `CAMERA`, 필요하면 `CAMERA_IDS` |
| 홀을 한 바퀴 넘게 도는 3D LiDAR와 IMU (23.6 s, loop와 빠른 회전 있음) | `hall01_lidar_loop` | `cloud`, `imu`, `stamp`, 센서는 `Episode.lidar`와 `Episode.tick` (정답 `gt3`) | `LIDAR`, 필요하면 `IMU` |
| LiDAR registration이 degenerate한 복도 (20 s) | `corridor04_lidar_degenerate` | 위와 같다 | 위와 같다 |

- 어느 시나리오에나 `loop_closures:` 블록을 붙일 수 있고, 붙여도 관측과 odometry는 바뀌지 않는다.
- 시나리오에서 입력 스트림을 만드는 함수: Python `demo_common.episode_of(scenario)`, C++ `demo::episode_of(sc)`,
  TS `episodeOf(grid, scenario)` (`libs/sim.ts`). 추정기 없이 trace로 저장하려면 `demo_episode --scenario … --trace …`.
- 투영과 SE(3)는 새로 쓰지 말고 `core/camera`의 `project`, `camera_pose`, `disparity`와 `core/se3`를 쓴다
  (TS `libs/camera.ts`, `libs/se3.ts`). descriptor 거리는 `core/points`의 `hamming`이다. 픽셀의 Jacobian은 `core/camera`에,
  SE(3)의 adjoint와 left Jacobian은 `core/se3`에, SVD와 null vector는 `core/linalg`(TS `libs/linalg.ts`)에, RANSAC은
  `core/ransac`(TS `libs/ransac.ts`)에 있다. 렌즈 왜곡은 시뮬레이터에 없고 `visual_geometry/camera_model`에 있다.
- 시각이 있는 시나리오의 스텝은 `tick`(세 시나리오 모두 0.1 s)마다 하나다. `imu`는 직전 스텝 뒤부터 `stamp`까지의 sample이므로, 스텝
  `t`의 측정은 스텝 `t−1`의 마지막 sample과 이 목록을 이어 적분한다. 카메라가 쉬는 스텝에는 `features`가 없다.
- trajectory의 참값(pose, 속도, 가속도, 각속도)을 아무 시각에서나 얻으려면 `core/trajectory`의 `Spline(config).state(τ)`
  (TS `libs/trajectory.ts`)를 쓴다. 노이즈 없는 accelerometer 값은 `core/imu`의 `specific_force`다. 각도의 도함수를 각속도로 바꾸는
  `body_rate`는 `core/se3`에 있다.
- LiDAR scan은 `Lidar(episode.lidar, episode.tick).decode(step.cloud)`로 점, ring 번호, 시각 차이를 얻는다 (`core/lidar`, TS
  `libs/lidar.ts`의 `new Lidar(episode.lidar, episode.tick)`). 점은 자기가 측정된 시각의 LiDAR 좌표에 있고, body로 옮기는 변환은
  `Lidar.mount`다. 스텝 0에는 `cloud`가 없다.
- 표면까지의 참 거리는 `core/world`의 `World(config).cast`로 구한다 (TS `libs/world.ts`). 두 LiDAR 시나리오의 scan은 광선 2880개
  (16 ring × 180 column)다. 브라우저의 `episodeOf`는 `hall01_lidar_loop`(광선 68만 개)에 약 0.3 s, 복도에 약 0.2 s가 걸린다(Node, 개발
  장비에서 잰 값). 한 번 만든 episode를 보관해 두고 쓴다.
- 3D 추정은 `pose3_estimated`(카메라 pose, LiDAR만 쓰는 알고리즘은 body pose)와 `points_updated`(3D 점)로 trace에 싣는다. `tools/viz/replay.py`가 평면도 위에
  카메라와 점을, 오른쪽 위에 영상을, 왼쪽 아래에 IMU의 각속도와 specific force를 그린다. LiDAR 점은 높이에 따른 색으로 평면도 위에 그린다.
- TS `Step`의 `gt3`, `camera_gt`, `descriptor`는 trace와 같은 꼴(quaternion 7개 수, 16진수 문자열)이다. `se3.fromTrace`와
  `points.fromHex`로 푼다.
- TS는 `Math.sin/cos/log`가 libm과 다르므로 비트 동일이 아니다. id·개수·순서·판정은 정확히 같고 실수는 1e-12 안에서 같다
  (`check-engine-parity.mjs`가 모든 필드를 검사한다. 지금 측정한 최대 차이는 픽셀 좌표에서 2.6e-13). Python과 C++은 비트 단위로 같다.

## 난수 (splitmix64 — 언어 간 비트 단위 동일)

```
next():  x += 0x9E3779B97F4A7C15            # uint64 overflow = mod 2^64 (보정 포함 동일 연산)
         z = x
         z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9
         z = (z ^ (z >> 27)) * 0x94D049BB133111EB
         return z ^ (z >> 31)

uniform01(): float(next() >> 11) × 2^-53     # [0, 1) — 정확히 53 비트
gaussian(mu, sigma): u1 = uniform01(), u2 = uniform01()   # 드로 두 번이 계약
                     return mu + sigma · sqrt(−2·ln(1 − u1)) · cos(2π·u2)

bernoulli(p): p ≥ 1 → true, p ≤ 0 → false (둘 다 드로 없음); 그 밖에는 uniform01() < p
below(n):     floor(uniform01() · n)                       # 0 … n−1
poisson(λ):   λ ≤ 0 → 0 (드로 없음); 그 밖에는
              a = −ln(1 − uniform01()), n = 0; a ≤ λ 인 동안 n += 1, a += −ln(1 − uniform01()); n
substream(seed, k): Rng(Rng(Rng(seed).next() XOR k).next())
```

확률이 0 또는 1이거나 rate가 0이면 드로가 없다. **꺼진 기능은 난수를 쓰지 않는다**는 규칙이 여기서 나온다. 덕분에
기능이 추가돼도 기존 시나리오의 스트림은 비트 단위로 그대로다.

### 하위 스트림

관측 노이즈와 odometry는 시나리오 `seed`의 주 스트림을 쓴다. 나중에 추가된 입력은 각자 `substream(seed, k)`를 쓴다. 한 입력의
설정을 바꿔도 다른 입력의 노이즈가 바뀌지 않아야 비교 실험이 되기 때문이다.

| k | 이름 | 쓰는 곳 |
|---|---|---|
| 1 | `LOOP_TRUE` | 올바른 loop closure 제약 |
| 2 | `LOOP_ALIAS` | 구별되지 않는 장소의 잘못된 제약 |
| 3 | `LOOP_RANDOM` | 무작위로 생긴 잘못된 제약 |
| 4 | `WORLD` | 3D 점의 위치 |
| 5 | `DESCRIPTOR` | 3D 점의 descriptor |
| 6 | `CAMERA` | 카메라 관측의 모든 드로 |
| 7 | `IMU` | IMU sample의 노이즈와 bias |
| 8 | `LIDAR` | LiDAR 거리의 노이즈 |
| 9 | `ESTIMATOR` | particle을 쓰는 알고리즘의 모든 드로 |

Visual SLAM의 RANSAC은 match의 부분집합을 고르기만 하므로 주 스트림과 같은 `Rng(seed)`를 쓴다.

`cos` 만 쓰고 `sin` 분기는 버린다 — 드로 수가 고정이고 재사용 캐시가 없어 언어 간 어긋남이 없다.
정수는 uint64 overflow 보정을 포함한 동일 연산, float 는 float64(double).
