import {lazy} from "react";
import {IAlgoData} from "../../../types/global";

// 알고리즘 메타데이터는 여기서만 관리한다. 콘텐츠 모듈은 lazy import 로 분리해 홈/목록
// 화면에서는 불러오지 않는다 (초기 번들 축소) — contents 는 해당 알고리즘의 페이지가
// 집필될 때 채워진다. sections 의 en/ko 문자열은 각 언어로 렌더된 본문 h2 헤딩과 정확히
// 일치해야 사이드바/TOC/검색 앵커(slug)가 맞는다.
// 배열 순서가 사이드바·pager의 학습 순서다 — 섹션별로 계보순: filtering 은 이산 belief →
// 격자 매핑 → 입자 → MCL(적응 표본 수까지), registration 은 점-점 → 분포, filter_based 는
// 증강 상태 EKF → Rao-Blackwell(FastSLAM) → 격자를 입자에 건 GMapping → 관성 긴밀 결합
// (FAST-LIO → ikd-tree FAST-LIO2), graph_based 는 pose graph 최적화(SPA) →
// 랜드마크까지 변수로 두는 GraphSLAM → submap 매칭으로 루프를 닫는 Cartographer.
const data: IAlgoData[] = [
    // filtering — SLAM 의 두 절반을 분리해 가르치는 뿌리.
    {
        slug: "histogram_filter",
        title: {en: "Histogram Filter", ko: "Histogram Filter"},
        section: "filtering",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./filtering/histogram_filter")),
        sections: [
            {en: "From the Recursion to a Table", ko: "재귀에서 표로"},
            {en: "A Beam Scan as a Likelihood", ko: "빔 스캔의 우도"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Exact by Construction", ko: "이산 모델 안에서 정확한 이유"},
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
            {en: "Bayes Update of a Cell in Log-Odds", ko: "셀별 Bayes 갱신과 log-odds"},
            {en: "A Beam Point Is Two Updates", ko: "빔 점 하나가 만드는 두 가지 갱신"},
            {en: "The Ray Walks the Grid", ko: "광선이 지나는 셀 찾기"},
            {en: "What No Beam Can Reach", ko: "빔이 닿지 않는 셀"},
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
            {en: "From a Table to Samples", ko: "표에서 표본으로"},
            {en: "The Bootstrap Recursion", ko: "Bootstrap 재귀"},
            {en: "Systematic Resampling", ko: "Systematic Resampling"},
            {en: "Why σ Is Blunt Here", ko: "σ를 크게 잡은 이유"},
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
            {en: "How Many Samples Are Enough?", ko: "표본은 몇 개면 충분한가"},
            {en: "Deriving the Sample Size Bound", ko: "표본 수의 하한 유도"},
            {en: "The Quantile in Closed Form", ko: "분위수의 닫힌 형태 근사"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // registration — 바퀴 없는 오도메트리.
    {
        slug: "icp",
        title: {en: "Iterative Closest Point", ko: "Iterative Closest Point"},
        section: "registration",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./registration/icp")),
        sections: [
            {en: "Odometry Without Wheels", ko: "바퀴 없는 오도메트리"},
            {en: "The Closed Form in 2D", ko: "2D에서의 닫힌 해"},
            {en: "Truncation, Aliasing, and the Capture Basin", ko: "대응 절단, aliasing, 수렴 영역"},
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
            {en: "Correspondence, Dissolved Into a Field", ko: "대응 대신 분포 필드"},
            {en: "Newton on a Score Surface", ko: "Newton 법으로 score 최대화"},
            {en: "Why the Scenario Is a Staircase", ko: "시나리오가 계단형인 이유"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // features — 랜드마크는 어디서 오는가.
    {
        slug: "dbscan",
        title: {en: "DBSCAN", ko: "DBSCAN"},
        section: "features",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./features/dbscan")),
        sections: [
            {en: "Where Landmarks Come From", ko: "랜드마크는 어디서 오는가"},
            {en: "Density, Not Distance", ko: "밀도로 정의한 클러스터"},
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
            {en: "The Map Lives Inside the Filter", ko: "지도를 상태에 넣기"},
            {en: "Birth Is Not an Update", ko: "새 랜드마크의 상태 증강"},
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
