import {ComponentType, lazy} from "react";
import {AlgoSection, Localized} from "../../../types/global";

// 대분류 소개 페이지 레지스트리. 알고리즘 각론 전에 "이 섹션이 무엇인가"류의 개념
// 설명을 담는다. sections의 en/ko 문자열은 렌더된 본문 h2 헤딩과 정확히 일치해야
// TOC/검색 앵커(slug)가 맞는다. 집필된 페이지는 멀티라인 리터럴로 쓴다 (스크립트
// 파싱 규약). 배열 순서가 홈의 섹션 카드 순서이자 계보의 학습 순서다.
export interface ISectionIntro {
    key: AlgoSection;
    contents: ComponentType;
    sections: Localized[];
}

const data: ISectionIntro[] = [
    // 뒤의 섹션이 공통으로 쓰는 문제 정의와 확률·최적화 도구.
    {
        key: "foundations",
        contents: lazy(() => import("./Foundations")),
        sections: [
            {en: "The Problem", ko: "문제 정의"},
            {en: "Gaussian Errors and Their Covariance", ko: "Gaussian 오차와 covariance"},
            {en: "Propagating an Error Through a Function", ko: "함수를 통과한 오차"},
            {en: "Marginal and Conditional of a Gaussian", ko: "Gaussian의 marginal과 conditional"},
            {en: "Pages in This Section", ko: "이 섹션의 페이지"},
            {en: "References", ko: "References"},
        ],
    },
    // 뿌리 — localization 과 mapping 을 따로 다루는 recursive Bayes filter.
    {
        key: "filtering",
        contents: lazy(() => import("./Filtering")),
        sections: [
            {en: "The Problem", ko: "문제 정의"},
            {en: "The Recursive Bayes Filter", ko: "Recursive Bayes Filter"},
            {en: "The Kalman Filter as the Gaussian Case", ko: "Gaussian인 경우의 Kalman Filter"},
            {en: "Representing the Belief", ko: "Belief를 나타내는 방법"},
            {en: "Localization and Mapping", ko: "Localization과 Mapping"},
            {en: "Algorithms in This Section", ko: "이 섹션의 알고리즘"},
            {en: "References", ko: "References"},
        ],
    },
    // 두 번째 섹션 — odometry 없이 측정만으로 pose를 구하는 point cloud registration.
    {
        key: "registration",
        contents: lazy(() => import("./Registration")),
        sections: [
            {en: "The Problem", ko: "문제 정의"},
            {en: "Limits of Wheel Odometry", ko: "Wheel odometry의 한계"},
            {en: "Composing Relative Poses and Drift", ko: "Relative pose의 합성과 drift"},
            {en: "Correspondence and Alignment", ko: "Correspondence와 Alignment"},
            {en: "Representing a Scan with Distributions", ko: "스캔을 정규분포로 나타내기"},
            {en: "References", ko: "References"},
        ],
    },
    // landmark 계열이 소비하는 (id, bearing, range)의 id 목록이 어디서 오는가.
    {
        key: "features",
        contents: lazy(() => import("./Features")),
        sections: [
            {en: "The Problem", ko: "문제 정의"},
            {en: "Landmark Maps and Grid Maps", ko: "Landmark map과 grid map"},
            {en: "Density-Based Clustering", ko: "Density-Based Clustering"},
            {en: "Position of a Landmark and Its Error", ko: "Landmark의 위치와 오차"},
            {en: "Lines and Corners", ko: "직선과 모서리"},
            {en: "References", ko: "References"},
        ],
    },
    // 추정기 안에 지도를 넣는 섹션 — Rao-Blackwellization, particle당 grid map, tightly-coupled LiDAR-inertial odometry.
    {
        key: "filter_based",
        contents: lazy(() => import("./FilterBased")),
        sections: [
            {en: "The Problem", ko: "문제 정의"},
            {en: "Rao-Blackwellization", ko: "Rao-Blackwellization"},
            {en: "Grid Mapping with Rao-Blackwellized Particle Filters", ko: "Grid Mapping with Rao-Blackwellized Particle Filters"},
            {en: "Tightly-Coupled LiDAR-Inertial Odometry", ko: "Tightly-Coupled LiDAR-Inertial Odometry"},
            {en: "Comparing the Approaches", ko: "접근법 비교"},
            {en: "References", ko: "References"},
        ],
    },
    // 계보의 종착점 — 측정을 제약으로 모아 trajectory 전체를 함께 푼다.
    {
        key: "graph_based",
        contents: lazy(() => import("./GraphBased")),
        sections: [
            {en: "The Problem", ko: "문제 정의"},
            {en: "Keeping Past Poses as Variables", ko: "과거 pose를 변수로 남기기"},
            {en: "Contents of This Section", ko: "이 섹션의 구성"},
            {en: "Loop Closure in Practice", ko: "실제 시스템의 loop closure"},
            {en: "References", ko: "References"},
        ],
    },
    // 카메라 영상 속의 점에서 카메라의 움직임과 3D 점을 구하는 기하.
    {
        key: "visual_geometry",
        contents: lazy(() => import("./VisualGeometry")),
        sections: [
            {en: "The Problem", ko: "문제 정의"},
            {en: "A Pixel as a Ray", ko: "광선으로 본 픽셀"},
            {en: "Structure and Motion from Two Images", ko: "두 영상에서 구하는 구조와 움직임"},
            {en: "Pages in This Section", ko: "이 섹션의 페이지"},
            {en: "References", ko: "References"},
        ],
    },
]

export default data
