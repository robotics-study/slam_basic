import {AlgoSection, Localized} from "../../../types/global";

// 알고리즘 한 줄 소개는 페이지를 집필할 때 여기에 함께 적는다 (집필 전 planned 항목은
// blurb 없이 제목만 — 홈 카드는 blurb 없는 항목을 dim + "soon"으로 보여 준다).
export interface AlgoBlurb {
    slug: string;
    blurb: Localized<string>;
}

export const ALGO_BLURBS: AlgoBlurb[] = [
    {
        slug: "histogram_filter",
        blurb: {
            en: "Stores the belief as a table over free cells × heading bins and updates every entry " +
                "at each step. There is no approximation beyond the discretization.",
            ko: "free cell × heading bin의 표로 belief를 저장하고 매 스텝 전체를 갱신한다. 이산화 외의 근사는 없다.",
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
        slug: "ekf_slam",
        blurb: {
            en: "Estimates the pose and all landmarks in one state vector with one dense covariance. " +
                "Observing a known landmark again also corrects the pose. Data association is given.",
            ko: "pose와 모든 landmark를 상태 벡터 하나와 dense covariance 하나로 추정한다. 아는 landmark를 다시 관측하면 pose도 보정된다. data " +
                "association은 주어진다고 가정한다.",
        },
    },
];

// 대분류 — 홈의 큰 섹션이자 사이드바 disclosure 단위. 계보의 축은 하나다: 추정의 매개체가
// 무엇이냐. filtering 은 pose belief와 지도 belief를 분리해 가르치고, registration 은
// 스캔만으로 하는 pose 추정를 가르치며, features 는 landmark 후보를 얻는 방법을
// 가르친다. filter_based 는 추정기 안에 지도를 넣고(free-space unknown 을 particle/확률로 번지게),
// graph_based 는 측정을 제약으로 모아 trajectory 전체를 함께 푼다. 각 섹션 안의 알고리즘 배치는 항상 계보순. 소스 코드 트리
// (python/slam/<section>/)와 configs(<section>/<slug>.yaml)도 이 구분을 따른다.
export const SECTIONS: Array<{
    key: AlgoSection;
    title: Localized<string>;
    desc: Localized<string>;
}> = [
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
                "walls are aligned by a rigid transform. ICP pairs points, and NDT scores points " +
                "against normal distributions stored in grid cells.",
            ko: "wheel odometry 없이 스캔만으로 움직임을 구한다. 같은 벽을 본 두 스캔을 rigid transform으로 맞춘다. ICP는 점끼리 짝짓고, NDT는 grid 셀에 저장한 " +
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
                "EKF. GMapping gives every particle a grid map. FAST-LIO and FAST-LIO2 fuse LiDAR " +
                "and IMU in an iterated Kalman filter.",
            ko: "지도와 pose를 필터 하나로 함께 추정한다. EKF-SLAM은 landmark를 상태에 넣는다. FastSLAM은 trajectory를 particle로, landmark를 각각의 작은 " +
                "EKF로 추정한다. GMapping은 particle마다 grid map을 둔다. FAST-LIO와 FAST-LIO2는 iterated Kalman filter로 " +
                "LiDAR와 IMU를 융합한다.",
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
];
