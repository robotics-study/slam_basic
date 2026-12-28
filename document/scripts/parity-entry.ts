// check-engine-parity.mjs 가 esbuild 로 번들하는 진입점 — 웹 라이브 엔진 전부를 재수출한다.
// 알고리즘이 추가되면 run<algo>(grid, scenario, params) → TraceEvent[] 를 여기에 export 한다
// (params 는 run_started 의 그것 — seed 포함. 데모와 동일한 계약).
export {parseGridMap} from "../src/libs/grid";
export {episodeOf} from "../src/libs/sim";
export * as se3 from "../src/libs/se3";
export {fromHex, hamming} from "../src/libs/points";
export {Lidar} from "../src/libs/lidar";
export {runHistogramFilter} from "../src/libs/algorithms/histogram-filter";
export {runGridMapping} from "../src/libs/algorithms/grid-mapping";
export {runEkfLocalization} from "../src/libs/algorithms/ekf-localization";
export {runParticleFilter} from "../src/libs/algorithms/particle-filter";
export {runMcl} from "../src/libs/algorithms/mcl";
export {runIcp} from "../src/libs/algorithms/icp";
export {runNdt} from "../src/libs/algorithms/ndt";
export {runDbscan} from "../src/libs/algorithms/dbscan";
export {runEkfSlam} from "../src/libs/algorithms/ekf-slam";
export {runFastSlam1} from "../src/libs/algorithms/fastslam-1";
export {runSpa} from "../src/libs/algorithms/spa";
export {runGraphSlam} from "../src/libs/algorithms/graphslam";
export {runRobustBackend} from "../src/libs/algorithms/robust-backend";
export {bearingCost, localizeFromBearings} from "../src/libs/algorithms/nonlinear-least-squares";
export {deadReckoning} from "../src/libs/algorithms/slam-problem";
export * as motionModels from "../src/libs/algorithms/motion-models";
export * as rangeModels from "../src/libs/algorithms/range-models";
export * as metrics from "../src/libs/metrics";
export * as poseGaussian from "../src/libs/poseGaussian";
export * as lieGroups from "../src/libs/algorithms/lie-groups";
export * as cameraModel from "../src/libs/algorithms/camera-model";
export * as lineFitting from "../src/libs/algorithms/line-fitting";
export * as epipolar from "../src/libs/algorithms/epipolar-geometry";
export * as triangulation from "../src/libs/algorithms/triangulation";
export * as elimination from "../src/libs/elimination";
export * as slidingWindow from "../src/libs/algorithms/sliding-window";
export * as camera from "../src/libs/camera";
export {Rng} from "../src/libs/rng";
