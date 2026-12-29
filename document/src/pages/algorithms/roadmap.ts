import {AlgoSection, Localized} from "../../../types/global";

// 알고리즘 한 줄 소개는 페이지를 집필할 때 여기에 함께 적는다 (집필 전 planned 항목은
// blurb 없이 제목만 — 홈 카드는 blurb 없는 항목을 dim + "soon"으로 보여 준다).
export interface AlgoBlurb {
    slug: string;
    blurb: Localized<string>;
}

export const ALGO_BLURBS: AlgoBlurb[] = [
    {
        slug: "slam_problem",
        blurb: {
            en: "States online and full SLAM as posteriors of a dynamic Bayes network and derives why the " +
                "error of dead reckoning grows until a loop is closed.",
            ko: "online SLAM과 full SLAM을 dynamic Bayes network의 posterior로 정의하고, loop closure 전까지 dead reckoning의 오차가 커지는 " +
                "이유를 유도한다.",
        },
    },
    {
        slug: "motion_models",
        blurb: {
            en: "Derives the velocity and the odometry motion model as samples, densities and covariances, " +
                "and calibrates wheel diameters and wheelbase with a square path.",
            ko: "velocity motion model과 odometry motion model을 sample, density, covariance의 형태로 유도하고, 정사각형 주행으로 바퀴 지름과 " +
                "wheelbase를 calibration한다.",
        },
    },
    {
        slug: "range_models",
        blurb: {
            en: "Scores a range scan at a pose with the beam model, the likelihood field and the scan correlation, " +
                "and fits the beam model with EM.",
            ko: "beam model, likelihood field, scan correlation으로 어떤 pose에서 range 스캔이 얼마나 잘 맞는지 계산하고, EM으로 beam model의 " +
                "parameter를 구한다.",
        },
    },
    {
        slug: "lie_groups",
        blurb: {
            en: "Derives the exponential, logarithm, adjoint and Jacobians of rotations and poses, and " +
                "propagates the covariance of a pose through a chain of motions.",
            ko: "회전과 pose의 exponential, logarithm, adjoint, Jacobian을 유도하고, 이어지는 움직임을 따라 pose의 covariance를 " +
                "전파한다.",
        },
    },
    {
        slug: "nonlinear_least_squares",
        blurb: {
            en: "Turns the maximum a posteriori estimate into a least-squares problem and solves it by " +
                "Gauss-Newton and Levenberg-Marquardt, also for variables that contain rotations.",
            ko: "maximum a posteriori 추정을 least-squares 문제로 바꾸고 Gauss-Newton과 Levenberg-Marquardt로 푼다. 회전이 들어 있는 변수도 " +
                "다룬다.",
        },
    },
    {
        slug: "trajectory_evaluation",
        blurb: {
            en: "Defines the absolute and the relative trajectory error, derives the alignment they need in closed form, " +
                "and tests a covariance with the NEES.",
            ko: "absolute trajectory error와 relative pose error를 정의하고, 필요한 정렬의 closed-form solution을 유도하며, NEES로 covariance를 " +
                "검정한다.",
        },
    },
    {
        slug: "histogram_filter",
        blurb: {
            en: "Stores the belief as a table over free cells × heading bins and updates every entry " +
                "at each step. There is no approximation beyond the discretization.",
            ko: "free cell × heading bin의 표로 belief를 저장하고 매 스텝 전체를 갱신한다. 이산화 외의 근사는 없다.",
        },
    },
    {
        slug: "ekf_localization",
        blurb: {
            en: "Represents the belief by one Gaussian. Odometry moves it and widens it, and landmarks at known " +
                "positions correct it. Two visible landmarks determine the pose.",
            ko: "belief를 Gaussian 하나로 나타낸다. odometry는 이를 옮기며 넓히고, 위치를 아는 landmark는 보정한다. landmark 두 개가 보이면 pose가 정해진다.",
        },
    },
    {
        slug: "grid_mapping",
        blurb: {
            en: "Estimates the map from a known pose. Each cell holds one log-odds value: add L " +
                "where a beam ends, subtract L where it passes. Cells no beam reaches stay unknown.",
            ko: "알려진 pose에서 지도를 추정한다. 셀마다 log-odds 값 하나를 두고, 빔이 끝난 셀에는 L을 더하고 지나간 셀에서는 L을 뺀다. 빔이 닿지 않은 " +
                "셀은 unknown으로 남는다.",
        },
    },
    {
        slug: "particle_filter",
        blurb: {
            en: "Represents the belief over a continuous pose with N weighted samples. The bootstrap " +
                "version proposes from the motion model and uses systematic resampling.",
            ko: "연속 pose의 belief를 weighted sample N개로 나타낸다. motion model을 proposal distribution으로 쓰는 bootstrap 방식이며 systematic " +
                "resampling을 한다.",
        },
    },
    {
        slug: "mcl",
        blurb: {
            en: "Particle-filter localization with KLD-sampling: the number of samples adapts at " +
                "every step to how many bins the belief occupies.",
            ko: "KLD-sampling을 쓰는 particle filter localization. belief가 차지한 bin의 수에 맞춰 sample 수를 스텝마다 조절한다.",
        },
    },
    {
        slug: "icp",
        blurb: {
            en: "Estimates motion by aligning each scan to the previous one: pair nearest points, " +
                "drop pairs farther than d_max, solve the rigid transform in closed form, repeat.",
            ko: "연속한 두 스캔을 맞춰 움직임을 구한다. closest point끼리 짝짓고, d_max보다 먼 쌍을 버리고, rigid transform을 closed-form solution으로 구하는 과정을 반복한다.",
        },
    },
    {
        slug: "gicp",
        blurb: {
            en: "Aligns 3D scans by distances to planes. Derives the 6 x 6 normal equations, shows that GICP contains " +
                "both residuals as special cases, and finds the directions that a corridor leaves undetermined.",
            ko: "평면까지의 거리로 3D 스캔을 맞춘다. 6 x 6 normal equation을 유도하고, GICP가 두 residual을 특수한 경우로 포함함을 보인다. " +
                "복도에서 정해지지 않는 방향도 찾는다.",
        },
    },
    {
        slug: "ndt",
        blurb: {
            en: "Aligns scans without pairing points. The previous scan becomes a grid of normal " +
                "distributions, and Newton's method finds the pose at which the new scan scores " +
                "highest.",
            ko: "점을 짝짓지 않고 스캔을 맞춘다. 직전 스캔을 셀별 정규분포로 바꾸고, 새 스캔의 score가 가장 높은 pose를 Newton's method로 찾는다.",
        },
    },
    {
        slug: "dbscan",
        blurb: {
            en: "Clusters scan points by density to obtain landmark candidates. A cluster's id is " +
                "its order of discovery and its position is the mean of its points.",
            ko: "스캔 점을 밀도에 따라 cluster로 묶어 landmark 후보를 만든다. id는 발견 순서, 위치는 속한 점들의 평균이다.",
        },
    },
    {
        slug: "data_association",
        blurb: {
            en: "Decides which landmark each detection shows. The nearest neighbor treats detections one by one and can " +
                "contradict itself. The joint compatibility test checks all pairs of a step together.",
            ko: "detection이 어느 landmark의 것인지 정한다. nearest neighbor는 하나씩 따로 정하므로 모순이 생길 수 있다. joint compatibility " +
                "test는 한 스텝의 짝을 모두 함께 검정한다.",
        },
    },
    {
        slug: "ekf_slam",
        blurb: {
            en: "Estimates the pose and all landmarks in one state vector with one dense covariance. " +
                "Observing a known landmark again also corrects the pose. Data association is given.",
            ko: "pose와 모든 landmark를 상태 벡터 하나와 dense covariance 하나로 추정한다. 아는 landmark를 다시 관측하면 pose도 보정된다. data " +
                "association은 주어진다고 가정한다.",
        },
    },
    {
        slug: "fastslam_1",
        blurb: {
            en: "Samples trajectories with particles. Once the trajectory is fixed, the landmarks are independent, so " +
                "every particle tracks each landmark with a small EKF of its own.",
            ko: "trajectory를 particle로 나타낸다. trajectory가 정해지면 landmark끼리 독립이므로, particle마다 landmark 하나하나를 작은 EKF로 " +
                "추정한다.",
        },
    },
    {
        slug: "gmapping",
        blurb: {
            en: "Every particle builds its own occupancy grid. The new pose is drawn from a Gaussian around the " +
                "scan-matched pose, and resampling runs only when the weights have become uneven.",
            ko: "particle마다 occupancy grid를 하나씩 만든다. 새 pose는 scan matching으로 찾은 pose 주위의 Gaussian에서 뽑고, weight가 고르지 " +
                "않을 때만 resampling한다.",
        },
    },
    {
        slug: "spa",
        blurb: {
            en: "Optimizes all poses of the trajectory at once. Odometry and loop closures are edges " +
                "of a pose graph, and Levenberg-Marquardt solves the sparse normal equations.",
            ko: "trajectory의 모든 pose를 한꺼번에 최적화한다. odometry와 loop closure를 pose graph의 edge로 두고, sparse한 normal " +
                "equation을 Levenberg-Marquardt로 푼다.",
        },
    },
    {
        slug: "graphslam",
        blurb: {
            en: "Writes the posterior over trajectory and map as a product of factors and maximizes " +
                "it. The landmarks are eliminated first and recovered after the poses.",
            ko: "trajectory와 지도의 posterior를 factor의 곱으로 나타내고 최대화한다. landmark를 먼저 소거해 pose를 구한 뒤 landmark를 되찾는다.",
        },
    },
    {
        slug: "variable_ordering",
        blurb: {
            en: "Eliminates the variables of a factor graph one at a time and obtains a Bayes net. The " +
                "order decides how many blocks of the factor become nonzero. Compares minimum degree and nested dissection.",
            ko: "factor graph의 변수를 하나씩 소거해 Bayes net을 얻는다. 소거 순서에 따라 factor에서 0이 아닌 블록의 수가 달라진다. minimum degree와 nested " +
                "dissection을 비교한다.",
        },
    },
    {
        slug: "sliding_window",
        blurb: {
            en: "Keeps the latest poses as variables and marginalizes the older ones into a prior. Shows why the " +
                "linearization points of the prior must stay fixed and measures the loss of consistency otherwise.",
            ko: "최근 pose만 변수로 남기고 오래된 pose는 marginalize해 prior로 바꾼다. prior의 linearization point를 고정해야 하는 이유를 보이고, 고정하지 " +
                "않을 때 consistency가 깨지는 정도를 측정한다.",
        },
    },
    {
        slug: "robust_backend",
        blurb: {
            en: "Optimizes a pose graph that contains wrong loop closures. Compares M-estimators, " +
                "switchable constraints, DCS, max-mixture, graduated non-convexity and consistency checks.",
            ko: "잘못된 loop closure가 섞인 pose graph를 최적화한다. M-estimator, switchable constraints, DCS, max-mixture, graduated " +
                "non-convexity, consistency check를 비교한다.",
        },
    },
    {
        slug: "cartographer",
        blurb: {
            en: "Collects scans in submaps and corrects them with a pose graph. A branch-and-bound search finds loop " +
                "closures in a large window and provably returns the best candidate.",
            ko: "스캔을 submap에 모으고 pose graph로 보정한다. loop closure는 branch-and-bound로 넓은 범위에서 찾으며, 가장 좋은 후보를 놓치지 않는다는 " +
                "것을 증명한다.",
        },
    },
    {
        slug: "camera_model",
        blurb: {
            en: "Derives the pinhole projection, its Jacobians and lens distortion, and estimates the " +
                "parameters from images of a checkerboard by Zhang's method.",
            ko: "pinhole projection과 그 Jacobian, lens distortion을 유도하고, checkerboard의 영상에서 Zhang의 방법으로 " +
                "파라미터를 추정한다.",
        },
    },
    {
        slug: "feature_matching",
        blurb: {
            en: "Finds the same scene point in two images. Derives the structure tensor, scale selection and the " +
                "ORB descriptor, and measures the precision of matching on rendered views.",
            ko: "두 영상에서 장면의 같은 점을 찾는다. structure tensor, scale의 선택, ORB descriptor를 유도하고 렌더링한 영상에서 matching의 " +
                "precision을 측정한다.",
        },
    },
    {
        slug: "ransac",
        blurb: {
            en: "Fits a model to data that contain outliers by drawing minimal samples, and derives how many " +
                "samples a given confidence requires.",
            ko: "outlier가 섞인 데이터에서 최소 표본을 뽑아 모델을 맞추고, 원하는 confidence에 필요한 표본의 수를 유도한다.",
        },
    },
    {
        slug: "epipolar_geometry",
        blurb: {
            en: "Recovers the relative pose of two cameras from matched points with the eight-point " +
                "algorithm, and shows when the pose and the scale cannot be determined.",
            ko: "matching한 점에서 eight-point algorithm으로 두 카메라의 relative pose를 구하고, pose와 scale을 정할 수 없는 경우를 " +
                "보인다.",
        },
    },
    {
        slug: "triangulation",
        blurb: {
            en: "Locates a point from two or more images, and derives how the uncertainty of its depth depends " +
                "on the baseline and why the inverse depth is used.",
            ko: "두 장 이상의 영상에서 점의 위치를 구한다. baseline에 따른 깊이의 불확실성과 inverse depth를 쓰는 이유를 유도한다.",
        },
    },
    {
        slug: "perspective_n_point",
        blurb: {
            en: "Locates a calibrated camera from points of a map and their pixels. Derives the quartic of P3P and " +
                "EPnP, refines the reprojection error, and removes wrong matches with RANSAC.",
            ko: "지도에 있는 점과 그 픽셀에서 calibration된 카메라의 pose를 구한다. P3P의 4차식과 EPnP를 유도하고, reprojection error를 최소화하며, " +
                "틀린 match는 RANSAC으로 제거한다.",
        },
    },
    {
        slug: "bundle_adjustment",
        blurb: {
            en: "Estimates all camera poses and points together. Eliminating the points with the Schur complement " +
                "leaves a small system between the cameras, and the images leave seven degrees of freedom open.",
            ko: "모든 카메라 pose와 점을 함께 추정한다. Schur complement로 점을 소거하면 카메라 사이의 작은 system만 남는다. 영상만으로 정해지지 않는 " +
                "일곱 자유도도 다룬다.",
        },
    },
    {
        slug: "appearance_based",
        blurb: {
            en: "Finds loop closures by comparing images. Derives the tf-idf score of visual words and FAB-MAP, " +
                "and measures how repeated structure limits the recall at full precision.",
            ko: "영상을 비교해 loop closure를 찾는다. visual word의 tf-idf 점수와 FAB-MAP을 유도하고, 되풀이되는 구조가 precision 100%에서의 recall을 " +
                "얼마나 낮추는지 측정한다.",
        },
    },
    {
        slug: "visual_odometry",
        blurb: {
            en: "Estimates the path of a camera frame by frame against the latest map points, with keyframes and local " +
                "bundle adjustment. Derives and measures the drift of the heading and of the monocular scale.",
            ko: "최근의 지도 점으로 frame마다 카메라의 pose를 구하고, keyframe과 local bundle adjustment로 지도를 이어 간다. heading의 drift와 카메라 한 " +
                "대의 scale drift를 유도하고 측정한다.",
        },
    },
    {
        slug: "orb_slam",
        blurb: {
            en: "Connects keyframes by the points they share, recognizes places by visual words, and corrects a loop with " +
                "similarity transforms over the essential graph. A reduced version runs on simulated features.",
            ko: "함께 보는 점으로 keyframe을 연결하고, visual word로 전에 본 장소를 알아보며, essential graph에서 similarity transform으로 loop를 " +
                "보정한다. 줄인 구현을 시뮬레이션한 feature로 실행한다.",
        },
    },
    {
        slug: "imu_model",
        blurb: {
            en: "Integrates gyroscope and accelerometer samples to a pose, and derives how bias and noise make " +
                "the position error grow with the square and the cube of time.",
            ko: "gyroscope와 accelerometer의 측정을 적분해 pose를 구하고, bias와 noise 때문에 위치 오차가 시간의 제곱과 세제곱으로 커지는 이유를 " +
                "유도한다.",
        },
    },
    {
        slug: "error_state_kf",
        blurb: {
            en: "Estimates orientation, velocity and biases from an IMU and a camera. The iterated update is " +
                "derived as the Gauss-Newton method and corrects a start heading that the EKF cannot.",
            ko: "IMU와 카메라로 자세, 속도, bias를 추정한다. iterated update가 Gauss-Newton 방법임을 보이고, EKF로는 바로잡지 못하는 시작 heading의 " +
                "오차를 이 방법으로 보정한다.",
        },
    },
    {
        slug: "imu_preintegration",
        blurb: {
            en: "Condenses hundreds of IMU samples between two keyframes into one factor that does not depend on " +
                "the start state, and corrects it for a changed bias without integrating again.",
            ko: "두 keyframe 사이의 IMU sample 수백 개를 시작 상태와 무관한 factor 하나로 줄이고, bias가 바뀌어도 다시 적분하지 않고 보정한다.",
        },
    },
    {
        slug: "motion_distortion",
        blurb: {
            en: "A LiDAR sweep takes 0.1 s, during which the robot moves. Corrects the points with a constant velocity " +
                "or a gyroscope, and derives the error that remains.",
            ko: "LiDAR가 한 바퀴 도는 0.1 s 동안에도 로봇은 움직인다. 등속도나 gyroscope로 점을 보정하고, 보정 뒤에 남는 오차를 유도한다.",
        },
    },
    {
        slug: "loam",
        blurb: {
            en: "Aligns a few hundred edge and plane points per sweep, first to the previous sweep at 10 Hz and then to a " +
                "map at 1 Hz. Also covers the ground segmentation of LeGO-LOAM.",
            ko: "sweep마다 edge와 평면 위의 점 수백 개를 골라, 10 Hz로 직전 sweep에, 1 Hz로 지도에 정렬한다. LeGO-LOAM의 ground " +
                "segmentation도 다룬다.",
        },
    },
    {
        slug: "fast_lio",
        blurb: {
            en: "Predicts the motion with the IMU, corrects the distortion of the sweep with the same samples, and updates the " +
                "state with the distances of about a thousand points to the planes of the map.",
            ko: "IMU로 움직임을 예측하고 같은 sample로 sweep의 왜곡을 보정한 뒤, 점 천 개쯤에서 지도의 평면까지의 거리로 상태를 보정한다.",
        },
    },
    {
        slug: "fast_lio2",
        blurb: {
            en: "Registers raw points instead of features and keeps the map in an ikd-Tree, which inserts and deletes points and " +
                "rebuilds only the parts that have become unbalanced.",
            ko: "feature 대신 raw point를 registration하고, 지도를 ikd-Tree에 저장한다. ikd-Tree는 점을 넣고 지우면서 균형을 잃은 부분만 다시 만든다.",
        },
    },
];

// 대분류 — 홈의 큰 섹션이자 사이드바 disclosure 단위. 계보의 축은 하나다: 추정의 매개체가
// 무엇이냐. foundations 는 그 앞에 두는 이론 섹션이다. filtering 은 pose belief와 지도 belief를 분리해 가르치고, registration 은
// 스캔만으로 하는 pose 추정를 가르치며, features 는 landmark 후보를 얻는 방법을
// 가르친다. filter_based 는 추정기 안에 지도를 넣고(free-space unknown 을 particle/확률로 번지게),
// graph_based 는 측정을 제약으로 모아 trajectory 전체를 함께 푼다. visual_geometry 는 카메라 영상에서 움직임과 3D 점을 구하는
// 기하를 유도하고, place_recognition 은 전에 본 장소를 알아보고, visual_slam 은 영상의 열로 움직임과 지도를 함께 구하고, inertial 은 IMU를 카메라 같은 다른 센서와 함께 쓰고, lidar_odometry 는 3D LiDAR의 sweep으로 움직임과 지도를 구한다. 각 섹션 안의 알고리즘 배치는 항상 계보순. 소스 코드 트리
// (python/slam/<section>/)와 configs(<section>/<slug>.yaml)도 이 구분을 따른다.
export const SECTIONS: Array<{
    key: AlgoSection;
    title: Localized<string>;
    desc: Localized<string>;
}> = [
    {
        key: "foundations",
        title: {en: "Foundations", ko: "Foundations"},
        desc: {
            en: "Collects what the later sections share. The SLAM problem is stated as a posterior over " +
                "trajectory and map, and nonlinear least squares computes its maximum. These are " +
                "theory pages, and most of them have no estimator.",
            ko: "뒤의 섹션이 공통으로 쓰는 내용을 모았다. SLAM 문제를 trajectory와 지도의 posterior로 정의하고, 그 최댓값을 nonlinear least " +
                "squares로 구한다. 이론 페이지이며 대부분 추정기가 없다.",
        },
    },
    {
        key: "filtering",
        title: {en: "Recursive Bayes Filtering", ko: "Recursive Bayes Filtering"},
        desc: {
            en: "Treats localization and mapping separately. The pose is estimated on a known map with " +
                "the histogram filter, the particle filter and Monte Carlo Localization. The map is " +
                "estimated from a known pose with log-odds grid mapping.",
            ko: "localization과 mapping을 따로 다룬다. 알려진 지도에서 pose를 추정하는 histogram filter, particle filter, Monte " +
                "Carlo Localization과, 알려진 pose에서 지도를 추정하는 log-odds grid mapping이 있다.",
        },
    },
    {
        key: "registration",
        title: {en: "Scan Registration", ko: "Scan Registration"},
        desc: {
            en: "Estimates motion from scans alone, without wheel odometry. Two scans of the same " +
                "walls are aligned by a rigid transform. ICP pairs points, GICP adds the local planes, and NDT scores points " +
                "against normal distributions stored in grid cells.",
            ko: "wheel odometry 없이 스캔만으로 움직임을 구한다. 같은 벽을 본 두 스캔을 rigid transform으로 맞춘다. ICP는 점끼리 짝짓고, GICP는 점 둘레의 평면까지 쓰며, NDT는 grid 셀에 저장한 " +
                "정규분포로 점의 score를 계산한다.",
        },
    },
    {
        key: "features",
        title: {en: "Feature Extraction", ko: "Feature Extraction"},
        desc: {
            en: "Landmark-based SLAM needs observations with landmark ids. This section obtains them " +
                "from raw scan points by grouping the points into clusters with DBSCAN.",
            ko: "landmark 기반 SLAM에는 id가 붙은 관측이 필요하다. 이 섹션에서는 스캔 점을 DBSCAN으로 묶어 landmark 후보와 id를 만든다.",
        },
    },
    {
        key: "filter_based",
        title: {en: "Filter-Based SLAM", ko: "Filter-Based SLAM"},
        desc: {
            en: "Estimates the map and the pose in one filter. EKF-SLAM puts landmarks in the state. " +
                "FastSLAM samples trajectories with particles and tracks each landmark with a small " +
                "EKF. GMapping gives every particle a grid map.",
            ko: "지도와 pose를 필터 하나로 함께 추정한다. EKF-SLAM은 landmark를 상태에 넣는다. FastSLAM은 trajectory를 particle로, landmark를 각각의 작은 " +
                "EKF로 추정한다. GMapping은 particle마다 grid map을 둔다.",
        },
    },
    {
        key: "graph_based",
        title: {en: "Graph-Based SLAM", ko: "Graph-Based SLAM"},
        desc: {
            en: "Keeps past poses as variables and measurements as constraints, then optimizes the " +
                "whole trajectory. SPA solves a graph of poses, and GraphSLAM includes the " +
                "landmarks. Cartographer finds loop closures by matching scans to submaps with " +
                "branch-and-bound search.",
            ko: "지나온 pose를 변수로, 측정을 제약으로 두고 trajectory 전체를 최적화한다. SPA는 pose만으로 이루어진 그래프를 풀고, GraphSLAM은 landmark도 " +
                "포함한다. Cartographer는 branch-and-bound 탐색으로 스캔을 submap에 맞춰 loop closure를 찾는다.",
        },
    },
    {
        key: "visual_geometry",
        title: {en: "Visual Geometry", ko: "Visual Geometry"},
        desc: {
            en: "Derives how camera motion and points in space follow from images. A calibrated camera " +
                "turns pixels into directions, RANSAC removes wrong matches, the epipolar constraint " +
                "gives the relative pose, and triangulation gives the points.",
            ko: "영상에서 카메라의 움직임과 공간 속의 점을 구하는 방법을 유도한다. calibration한 카메라로 픽셀을 방향으로 바꾸고, " +
                "RANSAC으로 틀린 matching을 제거한다. relative pose는 epipolar constraint로, 점의 위치는 triangulation으로 구한다.",
        },
    },
    {
        key: "place_recognition",
        title: {en: "Place Recognition and Loop Closure", ko: "Place Recognition and Loop Closure"},
        desc: {
            en: "Recognizes places that the robot has seen before without using the pose estimate. Images are " +
                "compared by their visual words, and the matches must agree with one relative pose before a loop " +
                "closure is accepted.",
            ko: "추정한 pose를 쓰지 않고 전에 본 장소를 알아본다. visual word로 영상을 비교하고, match들이 relative pose 하나에 맞을 때만 loop " +
                "closure로 받아들인다.",
        },
    },
    {
        key: "visual_slam",
        title: {en: "Visual SLAM", ko: "Visual SLAM"},
        desc: {
            en: "Estimates the path of a camera and a map of points from a sequence of images. Keyframes and bundle " +
                "adjustment keep the map accurate, and loop closures remove the drift of the pose and of the scale.",
            ko: "영상의 열로 카메라의 경로와 점으로 된 지도를 함께 추정한다. keyframe과 bundle adjustment로 지도를 정확하게 유지하고, loop closure로 pose와 " +
                "scale의 drift를 없앤다.",
        },
    },
    {
        key: "inertial",
        title: {en: "Inertial and Visual-Inertial Estimation", ko: "Inertial and Visual-Inertial Estimation"},
        desc: {
            en: "Uses an inertial measurement unit, which measures the motion of the robot itself at 200 Hz. " +
                "Its integration drifts, so an error-state Kalman filter corrects it with a camera, and " +
                "preintegration turns the samples into a factor for a smoother.",
            ko: "로봇 자신의 움직임을 200 Hz로 측정하는 IMU를 쓴다. 적분만 하면 drift가 생기므로 error-state Kalman filter에서 카메라로 보정하고, " +
                "preintegration으로 sample을 smoother에 쓰는 factor로 바꾼다.",
        },
    },
    {
        key: "lidar_odometry",
        title: {en: "LiDAR Odometry and SLAM", ko: "LiDAR Odometry and SLAM"},
        desc: {
            en: "Estimates the motion of a robot from the sweeps of a spinning 3D LiDAR and builds a map of the points. " +
                "The sweeps are corrected for the motion during the measurement, and LOAM aligns them by features on " +
                "edges and planes. FAST-LIO adds an IMU in an iterated Kalman filter and follows fast rotations.",
            ko: "회전하는 3D LiDAR의 sweep으로 로봇의 움직임을 추정하고 점으로 된 지도를 만든다. 측정하는 동안의 움직임을 보정하고, LOAM으로 " +
                "edge와 평면 위의 feature를 정렬한다. FAST-LIO는 iterated Kalman filter로 IMU를 융합해 빠른 회전에서도 움직임을 추정한다.",
        },
    },
];
