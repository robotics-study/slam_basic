import {lazy} from "react";
import {IAlgoData} from "../../../types/global";

// 알고리즘 메타데이터는 여기서만 관리한다. 콘텐츠 모듈은 lazy import 로 분리해 홈/목록
// 화면에서는 불러오지 않는다 (초기 번들 축소) — contents 는 해당 알고리즘의 페이지가
// 집필될 때 채워진다. sections 의 en/ko 문자열은 각 언어로 렌더된 본문 h2 헤딩과 정확히
// 일치해야 사이드바/TOC/검색 앵커(slug)가 맞는다.
// 배열 순서가 사이드바·pager의 학습 순서다 — 섹션별로 계보순: filtering 은 이산 belief →
// grid mapping → particle → MCL(적응 sample 수까지), registration 은 point-to-point → 분포, filter_based 는
// augmented state EKF → Rao-Blackwell(FastSLAM) → grid를 particle에 건 GMapping → tightly-coupled LiDAR-inertial
// (FAST-LIO → ikd-tree FAST-LIO2), graph_based 는 pose graph 최적화(SPA) →
// landmark까지 변수로 두는 GraphSLAM → submap 매칭으로 루프를 닫는 Cartographer.
const data: IAlgoData[] = [
    // filtering — localization 과 mapping 을 따로 다룬다.
    {
        slug: "histogram_filter",
        title: {en: "Histogram Filter", ko: "Histogram Filter"},
        section: "filtering",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./filtering/histogram_filter")),
        sections: [
            {en: "Discretizing the Pose Space", ko: "Pose 공간의 이산화"},
            {en: "Likelihood of a Beam Scan", ko: "빔 스캔의 likelihood"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Exactness on the Discrete Model", ko: "이산 모델에서 posterior가 정확한 이유"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    {
        slug: "grid_mapping",
        title: {en: "Log-Odds Grid Mapping", ko: "Log-Odds Grid Mapping"},
        section: "filtering",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./filtering/grid_mapping")),
        sections: [
            {en: "Bayes Update of a Cell in Log-Odds", ko: "셀별 Bayes update와 log-odds"},
            {en: "The Inverse Sensor Model", ko: "Inverse Sensor Model"},
            {en: "Finding the Cells Along a Beam", ko: "빔이 지나는 셀 찾기"},
            {en: "Cells That Stay Unknown", ko: "관측되지 않는 셀"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    {
        slug: "particle_filter",
        title: {en: "Particle Filter", ko: "Particle Filter"},
        section: "filtering",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./filtering/particle_filter")),
        sections: [
            {en: "Representing the Belief with Samples", ko: "Sample로 나타낸 belief"},
            {en: "The Bootstrap Filter", ko: "Bootstrap Filter"},
            {en: "Systematic Resampling", ko: "Systematic Resampling"},
            {en: "Why σ Is Large Here", ko: "σ를 크게 잡은 이유"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    {
        slug: "mcl",
        title: {en: "Monte Carlo Localization", ko: "Monte Carlo Localization"},
        section: "filtering",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./filtering/mcl")),
        sections: [
            {en: "Choosing the Number of Samples", ko: "Sample 수 정하기"},
            {en: "Deriving the Sample Size Bound", ko: "Sample size bound 유도"},
            {en: "The Wilson–Hilferty Approximation", ko: "Wilson–Hilferty 근사"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // registration — 스캔만으로 pose 를 추정한다.
    {
        slug: "icp",
        title: {en: "Iterative Closest Point", ko: "Iterative Closest Point"},
        section: "registration",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./registration/icp")),
        sections: [
            {en: "Scan-to-Scan Matching", ko: "Scan-to-Scan Matching"},
            {en: "The Closed-Form Solution in 2D", ko: "2D에서의 closed-form solution"},
            {en: "Rejecting Pairs, Wrong Correspondences, and Local Convergence", ko: "쌍 제거, 잘못된 correspondence, local convergence"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    {
        slug: "ndt",
        title: {en: "Normal Distributions Transform", ko: "Normal Distributions Transform"},
        section: "registration",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./registration/ndt")),
        sections: [
            {en: "A Normal Distribution per Cell", ko: "셀별 정규분포"},
            {en: "Maximizing the Score with Newton's Method", ko: "Newton's method로 score 최대화"},
            {en: "Why the Scenario Uses a Staircase Room", ko: "시나리오에 계단형 방을 쓴 이유"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // features — 스캔 점에서 landmark 후보를 얻는다.
    {
        slug: "dbscan",
        title: {en: "DBSCAN", ko: "DBSCAN"},
        section: "features",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./features/dbscan")),
        sections: [
            {en: "Landmark Candidates from Scan Points", ko: "스캔 점에서 landmark 후보 얻기"},
            {en: "A Density-Based Notion of Clusters", ko: "밀도로 정의한 cluster"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // filter_based — 추정기 안에 지도를 넣는다.
    {
        slug: "ekf_slam",
        title: {en: "EKF-SLAM", ko: "EKF-SLAM"},
        section: "filter_based",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./filter_based/ekf_slam")),
        sections: [
            {en: "The Augmented State", ko: "Augmented State"},
            {en: "State Augmentation for a New Landmark", ko: "새 landmark의 state augmentation"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    {slug: "fastslam_1", title: {en: "FastSLAM 1", ko: "FastSLAM 1"}, section: "filter_based"},
    {slug: "fastslam_2", title: {en: "FastSLAM 2", ko: "FastSLAM 2"}, section: "filter_based"},
    {slug: "gmapping", title: {en: "GMapping", ko: "GMapping"}, section: "filter_based"},
    {slug: "fast_lio", title: {en: "FAST-LIO", ko: "FAST-LIO"}, section: "filter_based"},
    {slug: "fast_lio2", title: {en: "FAST-LIO2", ko: "FAST-LIO2"}, section: "filter_based"},
    // graph_based — 측정을 제약으로 모은다.
    {slug: "spa", title: {en: "Sparse Pose Adjustment", ko: "Sparse Pose Adjustment"}, section: "graph_based"},
    {slug: "graphslam", title: {en: "Graph SLAM", ko: "Graph SLAM"}, section: "graph_based"},
    {slug: "cartographer", title: {en: "Cartographer", ko: "Cartographer"}, section: "graph_based"},
];

export default data;
