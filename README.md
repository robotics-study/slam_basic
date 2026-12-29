<div align="center">

# 🧭 slam study

### 🌐 [robotics-study.github.io/slam_basic](https://robotics-study.github.io/slam_basic/)

문서 사이트에서 알고리즘별 유도, 성질과 증명, 라이브 sandbox, 구현 소스를 볼 수 있다. (한국어/English)

**단일 로봇 SLAM과 state estimation 알고리즘을 C++과 Python으로 각각 구현한 스터디**

두 언어가 같은 설계를 따르고 같은 trace 포맷을 쓴다. 추정 과정을 재생해 볼 수 있고,<br>
(scenario × algorithm) 매트릭스로 벤치마크한다. 경로 계획은 자매 저장소<br>
[navigation_basic](https://github.com/robotics-study/navigation_basic)에서, 여러 로봇의 조율(MAPF)은
[mrmp_introduction](https://github.com/robotics-study/mrmp_introduction)에서 다룬다.

*Single-robot SLAM and state estimation in C++20 and Python, with step-by-step visualization,
deterministic traces across both languages, and a benchmark matrix (ATE · RPE · map IoU).*

![C++20](https://img.shields.io/badge/C%2B%2B-20-blue.svg)
![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB.svg)
![CMake](https://img.shields.io/badge/CMake-%E2%89%A53.20-064F8C.svg)
![Tests](https://img.shields.io/badge/tests-931%20py%20%2B%20374%20cpp-brightgreen.svg)

</div>

---

## ✨ 특징

- **📐 공통 추상화**: 모든 알고리즘은 `Estimator`를 상속하고, 필요한 센서 capability(`BEAM` 빔 스캔, `LANDMARKS` 점 landmark 관측, `DETECTIONS` id 없는 landmark 관측, `LOOP_CLOSURES` loop closure 제약, `CAMERA` 영상의 feature, `IMU` gyroscope와 accelerometer의 sample, `LIDAR` 3D LiDAR의 sweep)만 선언한다. 구체적인 맵 클래스는 알지 못한다. GT trajectory resampling, odometry 노이즈, DDA raycast는 core의 시뮬레이터가 맡고, 알고리즘은 `u_noisy`와 측정만 본다.
- **🎲 결정적 난수**: 난수 생성 순서(splitmix64 → uniform01 → Box-Muller)를 spec에 정해 두었다. Python/C++/TS가 비트 단위로 같은 수열을 만들기 때문에, particle과 노이즈가 들어가는 알고리즘도 언어 간 결과를 비교할 수 있다.
- **🪞 언어 미러링**: C++과 Python이 설계, 파라미터, trace 이벤트를 공유하고 코드는 각 언어의 관용을 따른다. 스키마(`spec/`), 파라미터(`configs/`), 맵과 시나리오(`maps/`)는 양쪽이 같은 파일을 읽는다.
- **🎬 Trace 기반 시각화**: 알고리즘은 추정 과정을 JSON Lines 이벤트로 남긴다. 추정 trajectory, particle cloud, log-odds 지도, 제약 edge를 `tools/viz/replay.py` 하나로 재생한다.
- **📊 벤치마크 매트릭스**: `tools/bench/run_matrix.py`가 (scenario × algorithm) 조합을 실행해 ATE RMSE, RPE RMSE, map IoU를 리포트로 정리한다.
- **🌐 브라우저 데모**: 문서 사이트의 데모는 TypeScript로 옮긴 엔진이 브라우저에서 직접 계산한다. Python trace와 결과가 같은지 parity 스크립트로 검증한다.
- **📦 외부 라이브러리**: 두 언어 모두 직접 구현하는 것이 원칙이다. factor graph 최적화기처럼 규모가 큰 시스템은 라이브러리를 감싸 쓸 수 있지만, 두 언어가 같은 네이티브 코드를 호출할 때만 비트 단위 일치가 유지된다. 한 언어에만 있는 라이브러리를 쓰면 아래 표에 단일 언어 구현으로 표시한다.

## 🗺️ 구현 현황 (parity)

✅는 두 언어로 구현하고 trace parity까지 검증했다는 뜻이다. 알고리즘 이름을 누르면 문서 페이지로 이동한다.
`—`는 아직 구현하지 않은 알고리즘이다. (이론)은 추정기가 없는 페이지로, trace 대신 계산 결과의 일치를 검증한다.

| 섹션 | 알고리즘 | C++ | Python | 원 논문 |
|---|---|:---:|:---:|---|
| foundations | [The SLAM Problem](https://robotics-study.github.io/slam_basic/algo/slam_problem) (이론) | ✅ | ✅ | 해설 논문 Cadena et al. (T-RO 2016) · Bailey & Durrant-Whyte (IEEE RAM 2006) |
| foundations | [Motion Models](https://robotics-study.github.io/slam_basic/algo/motion_models) (이론) | ✅ | ✅ | Thrun, Burgard & Fox (Probabilistic Robotics 2005) · Borenstein & Feng (T-RA 1996) |
| foundations | [Range Measurement Models](https://robotics-study.github.io/slam_basic/algo/range_models) (이론) | ✅ | ✅ | Thrun, Burgard & Fox (Probabilistic Robotics 2005) |
| foundations | [Rotations, Poses and Lie Groups](https://robotics-study.github.io/slam_basic/algo/lie_groups) (이론) | ✅ | ✅ | 해설 논문 Solà, Deray & Atchuthan (arXiv 2018) · Barfoot & Furgale (T-RO 2014) |
| foundations | [Nonlinear Least Squares](https://robotics-study.github.io/slam_basic/algo/nonlinear_least_squares) (이론) | ✅ | ✅ | Levenberg (1944) · Marquardt (1963) |
| foundations | [Evaluating Trajectories and Maps](https://robotics-study.github.io/slam_basic/algo/trajectory_evaluation) (이론) | ✅ | ✅ | Sturm et al. (IROS 2012) · Umeyama (TPAMI 1991) |
| filtering | [Histogram filter](https://robotics-study.github.io/slam_basic/algo/histogram_filter) | ✅ | ✅ | Burgard et al. (AAAI 1996) · Thrun, Burgard & Fox 2005 (교과서) |
| filtering | [Kalman Filter and EKF Localization](https://robotics-study.github.io/slam_basic/algo/ekf_localization) | ✅ | ✅ | Kalman (J. Basic Eng. 1960) · Leonard & Durrant-Whyte (T-RA 1991) |
| filtering | [Log-Odds Grid Mapping](https://robotics-study.github.io/slam_basic/algo/grid_mapping) | ✅ | ✅ | Moravec & Elfes (ICRA 1985) · Elfes (IEEE Computer 1989), log-odds 형식은 Thrun et al. (2005) |
| filtering | [Particle Filter](https://robotics-study.github.io/slam_basic/algo/particle_filter) | ✅ | ✅ | Gordon, Salmond & Smith (1993) · Thrun, Burgard & Fox 2005 (교과서) |
| filtering | [Monte Carlo Localization](https://robotics-study.github.io/slam_basic/algo/mcl) | ✅ | ✅ | Fox, Burgard, Dellaert & Thrun (AAAI 1999) · Fox (IJRR 2003) |
| registration | [Iterative Closest Point](https://robotics-study.github.io/slam_basic/algo/icp) | ✅ | ✅ | Besl & McKay (TPAMI 1992) · Arun, Huang & Blostein (TPAMI 1987) |
| registration | [Point-to-Plane and Generalized ICP](https://robotics-study.github.io/slam_basic/algo/gicp) | ✅ | ✅ | Chen & Medioni (IVC 1992) · Segal, Haehnel & Thrun (RSS 2009) · Zhang, Kaess & Singh (ICRA 2016) |
| registration | [Normal Distributions Transform](https://robotics-study.github.io/slam_basic/algo/ndt) | ✅ | ✅ | Biber & Strasser (IROS 2003) · Magnusson, Lilienthal & Duckett (JFR 2007) |
| features | [DBSCAN](https://robotics-study.github.io/slam_basic/algo/dbscan) | ✅ | ✅ | Ester, Kriegel, Sander & Xu (KDD 1996) · 해설 논문 Kriegel, Kröger, Sander & Zimek (WIREs DMKD 2011) |
| features | [Data Association](https://robotics-study.github.io/slam_basic/algo/data_association) (이론) | ✅ | ✅ | Neira & Tardós (T-RA 2001) · Reid (TAC 1979) |
| filter_based | [EKF-SLAM](https://robotics-study.github.io/slam_basic/algo/ekf_slam) | ✅ | ✅ | Smith, Self & Cheeseman (ICRA 1987) · 해설 논문 Durrant-Whyte & Bailey (IEEE RAM 2006) |
| filter_based | [FastSLAM 1.0](https://robotics-study.github.io/slam_basic/algo/fastslam_1) | ✅ | ✅ | Montemerlo, Thrun, Koller & Wegbreit (AAAI 2002) |
| filter_based | FastSLAM 2.0 | — | — | Montemerlo, Thrun, Koller & Wegbreit (IJCAI 2003) |
| filter_based | [GMapping](https://robotics-study.github.io/slam_basic/algo/gmapping) | ✅ | ✅ | Grisetti, Stachniss & Burgard (T-RO 2007) |
| graph_based | [SPA (pose graph)](https://robotics-study.github.io/slam_basic/algo/spa) | ✅ | ✅ | Konolige, Grisetti, Kümmerle, Burgard, Limketkai & Vincent (IROS 2010) |
| graph_based | [GraphSLAM (information form)](https://robotics-study.github.io/slam_basic/algo/graphslam) | ✅ | ✅ | Thrun & Montemerlo (IJRR 2006) · 해설 논문 Grisetti, Kümmerle, Stachniss & Burgard (IEEE ITS Magazine 2010) |
| graph_based | [Sparsity and Variable Ordering (√SAM)](https://robotics-study.github.io/slam_basic/algo/variable_ordering) | ✅ | ✅ | Dellaert & Kaess (IJRR 2006) · George (SIAM J. Numer. Anal. 1973) · Rose, Tarjan & Lueker (SIAM J. Comput. 1976) |
| graph_based | [Sliding Window and Marginalization](https://robotics-study.github.io/slam_basic/algo/sliding_window) | ✅ | ✅ | Sibley, Matthies & Sukhatme (JFR 2010) · Huang, Mourikis & Roumeliotis (ISER 2008) · Dong-Si & Mourikis (ICRA 2011) |
| graph_based | [Robust Back Ends](https://robotics-study.github.io/slam_basic/algo/robust_backend) | ✅ | ✅ | Sünderhauf & Protzel (IROS 2012) · Agarwal et al. (ICRA 2013) · Olson & Agarwal (IJRR 2013) · Yang et al. (RA-L 2020) · Mangelson et al. (ICRA 2018) |
| graph_based | [Cartographer](https://robotics-study.github.io/slam_basic/algo/cartographer) | ✅ | ✅ | Hess, Kohler, Rapp & Andor (ICRA 2016): submap, branch-and-bound scan matching 기반 loop closure, Sparse Pose Adjustment |
| visual_geometry | [Camera Model and Calibration](https://robotics-study.github.io/slam_basic/algo/camera_model) (이론) | ✅ | ✅ | Zhang (TPAMI 2000) |
| visual_geometry | [Feature Detection, Description and Matching](https://robotics-study.github.io/slam_basic/algo/feature_matching) (이론) | ✅ | ✅ | Harris & Stephens (AVC 1988) · Lowe (IJCV 2004) · Rublee et al. (ICCV 2011) |
| visual_geometry | [RANSAC](https://robotics-study.github.io/slam_basic/algo/ransac) (이론) | ✅ | ✅ | Fischler & Bolles (CACM 1981) |
| visual_geometry | [Epipolar Geometry](https://robotics-study.github.io/slam_basic/algo/epipolar_geometry) (이론) | ✅ | ✅ | Longuet-Higgins (Nature 1981) · Hartley (TPAMI 1997) |
| visual_geometry | [Triangulation](https://robotics-study.github.io/slam_basic/algo/triangulation) (이론) | ✅ | ✅ | Hartley & Sturm (CVIU 1997) · Civera, Davison & Montiel (T-RO 2008) |
| visual_geometry | [Perspective-n-Point](https://robotics-study.github.io/slam_basic/algo/perspective_n_point) (이론) | ✅ | ✅ | Fischler & Bolles (CACM 1981) · Haralick et al. (IJCV 1994) · Lepetit, Moreno-Noguer & Fua (IJCV 2009) |
| visual_geometry | [Bundle Adjustment](https://robotics-study.github.io/slam_basic/algo/bundle_adjustment) (이론) | ✅ | ✅ | Triggs et al. (2000) · Lourakis & Argyros (TOMS 2009) |
| place_recognition | [Appearance-Based Place Recognition](https://robotics-study.github.io/slam_basic/algo/appearance_based) (이론) | ✅ | ✅ | Gálvez-López & Tardós (T-RO 2012) · Cummins & Newman (IJRR 2008) |
| visual_slam | [Visual Odometry](https://robotics-study.github.io/slam_basic/algo/visual_odometry) | ✅ | ✅ | Nistér, Naroditsky & Bergen (CVPR 2004) · Scaramuzza & Fraundorfer (RAM 2011) |
| visual_slam | [ORB-SLAM](https://robotics-study.github.io/slam_basic/algo/orb_slam) (축소 구현) | ✅ | ✅ | Mur-Artal, Montiel & Tardós (T-RO 2015) · Strasdat, Montiel & Davison (RSS 2010) |
| inertial | [IMU Model and Inertial Navigation](https://robotics-study.github.io/slam_basic/algo/imu_model) (이론) | ✅ | ✅ | El-Sheimy, Hou & Niu (TIM 2008) · Solà (2017) |
| inertial | [Error-State and Iterated Kalman Filters](https://robotics-study.github.io/slam_basic/algo/error_state_kf) | ✅ | ✅ | Bell & Cathey (TAC 1993) · Solà (2017) |
| inertial | [IMU Preintegration](https://robotics-study.github.io/slam_basic/algo/imu_preintegration) (이론) | ✅ | ✅ | Lupton & Sukkarieh (T-RO 2012) · Forster et al. (T-RO 2017) |
| lidar_odometry | [3D LiDAR and Motion Distortion](https://robotics-study.github.io/slam_basic/algo/motion_distortion) (이론) | ✅ | ✅ | Zhang & Singh (RSS 2014) · Dellenbach et al. (ICRA 2022) · Vizzo et al. (RA-L 2023) |
| lidar_odometry | [LOAM and LeGO-LOAM](https://robotics-study.github.io/slam_basic/algo/loam) | ✅ | ✅ | Zhang & Singh (RSS 2014) · Shan & Englot (IROS 2018) |
| lidar_odometry | [FAST-LIO](https://robotics-study.github.io/slam_basic/algo/fast_lio) | ✅ | ✅ | Xu & Zhang (RA-L 2021): iterated Kalman filter로 LiDAR와 IMU를 tightly-coupled 방식으로 융합 |
| lidar_odometry | [FAST-LIO2](https://robotics-study.github.io/slam_basic/algo/fast_lio2) | ✅ | ✅ | Xu et al. (T-RO 2022): raw point를 ikd-Tree의 지도에 registration하는 LiDAR-inertial odometry |

> 사이트 소스는 `document/` (React + Vite SPA). `main` 에 push 되면 GitHub Actions 가
> 빌드해 GitHub Pages 로 배포한다 (`.github/workflows/deploy.yml`).
>
> ```bash
> cd document && yarn install && yarn dev     # 로컬 개발 서버
> yarn build                                  # 배포 번들 (prerender + sitemap 포함)
> node scripts/check-engine-parity.mjs        # 브라우저 엔진 ↔ python trace parity 검증
> ```

## 🚀 빠른 시작

```bash
# Python (>= 3.10): slam 패키지 + viz/dev extras
python3 -m venv .venv && .venv/bin/pip install -e "python[dev,viz]"
PYTHONPATH=$PWD/python .venv/bin/python -m pytest python/tests -q

# C++ (C++20, CMake >= 3.20, GoogleTest 는 FetchContent 자동)
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build -j
ctest --test-dir cpp/build
```

### 데모 실행 (두 언어의 CLI 인자가 같다)

```bash
# Python (패키지 모듈 실행)
PYTHONPATH=$PWD/python .venv/bin/python -m slam.demos.demo_<algo> \
  --scenario maps/scenarios/<scenario>.yaml --params configs/<section>/<algo>.yaml --trace out/trace.jsonl

# C++ (동일 인자)
./cpp/build/demos/demo_<algo> \
  --scenario maps/scenarios/<scenario>.yaml --params configs/<section>/<algo>.yaml --trace out/trace.cpp.jsonl
```

stdout 에 한 줄 JSON metric(ATE RMSE 등), `--trace` 경로에 step-by-step JSONL trace 가 남는다.

### 시각화 (C++/Python trace 공용)

```bash
PYTHONPATH=$PWD/python .venv/bin/python tools/viz/replay.py out/trace.jsonl                    # interactive 재생
PYTHONPATH=$PWD/python .venv/bin/python tools/viz/replay.py out/trace.jsonl --gif out/x.gif --snapshots out/snaps/
```

### 벤치마크

```bash
PYTHONPATH=$PWD/python .venv/bin/python tools/bench/run_matrix.py --out out/report.md
```

## 라이선스

코드는 [LICENSE](LICENSE)를 따른다. 문서 사이트 홈의 Go2 모델(`document/public/robots/`)은 Unitree의 것으로, [BSD-3-Clause](third_party/unitree_go2/LICENSE) 조건으로 쓴다. 데모의 Jackal 모델은 Clearpath Robotics의 것으로, 역시 [BSD-3-Clause](third_party/clearpath_jackal/LICENSE) 조건으로 쓴다.
