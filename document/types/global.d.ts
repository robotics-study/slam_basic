import {ComponentType} from "react";

// 영/한 두 언어 문자열 쌍. 알고리즘 제목·섹션 등 언어에 따라 바뀌는 메타데이터에 쓴다.
export interface Localized<T = string> {
    en: T,
    ko: T,
}

// 대분류(section) — 계보의 섹션 그 자체. 소스 코드 트리(python/slam/<section>)와 1:1 로
// 대응한다. foundations 는 추정기가 없는 이론 페이지, filtering 은 알려진 지도 위의 추정(추정 기초), registration 은 odometry 없는
// 등록, features 는 landmark 추출, filter_based 는 추정기 안에 지도를 넣는 계열,
// graph_based 는 측정을 제약으로 모으는 그래프 계열, visual_geometry 는 카메라 영상의 기하를 다루는 이론 페이지,
// place_recognition 은 전에 본 장소를 알아보는 방법, visual_slam 은 영상의 열로 움직임과 지도를 함께 구하는 추정, inertial 은 IMU를 다른 센서와 함께 쓰는 추정, lidar_odometry 는 3D LiDAR의
// sweep으로 움직임과 지도를 구하는 추정이다. 다중 로봇 조율은 자매 저장소
// (mrmp_introduction)가 다루고, 단일 로봇 계획은 navigation_basic 이 다룬다.
export type AlgoSection = "foundations" | "filtering" | "registration" | "features" | "filter_based" | "graph_based"
    | "visual_geometry" | "place_recognition" | "visual_slam" | "inertial" | "lidar_odometry";

export interface ISupportedExample {
    python?: boolean,
    "c++"?: boolean,
}

// 페이지의 형식. 기본(estimator)은 configs·demo·trace 가 있는 추정기 페이지, theory 는 추정기가 없는
// 이론 페이지다. theory 는 Estimator 를 상속하지 않으므로 demo 링크가 없다.
export type PageVariant = "estimator" | "theory";

export interface IAlgoData {
    // URL 경로(/algo/<slug>)이자 configs/<section>/<slug>.yaml, 소스 파일명과 동일한 식별자.
    slug: string,
    title: Localized,
    // 이 알고리즘이 속한 계보 섹션 — 홈/사이드바가 섹션별로 묶고 코드 트리도 같은 이름이다.
    section: AlgoSection,
    supportedExample?: ISupportedExample,
    // 생략하면 estimator.
    variant?: PageVariant,
    // 저장소 기준 소스 경로. 소스가 <section>/<slug> 규칙을 따르지 않는 theory 페이지만 적는다
    // (여러 섹션이 함께 쓰는 계산은 core 에 있다).
    source?: Partial<Record<keyof ISupportedExample, string>>,
    // 지연 로딩(React.lazy)된 컴포넌트일 수 있다. contents 가 없으면 아직 집필되지 않은 페이지.
    contents?: ComponentType,
    // 본문 major 섹션(h2) 제목 목록 — 사이드바/TOC/검색 인덱스가 공유한다.
    // 렌더된 헤딩 텍스트(현재 언어)와 문자열이 일치해야 앵커(slug)가 맞는다.
    sections?: Localized[],
}
