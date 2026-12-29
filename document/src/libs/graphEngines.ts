import {FastLioRun} from "../components/panels/lidar_odometry/fastLioProblem"
import {LoamRun} from "../components/panels/lidar_odometry/loamProblem"
import {PairRun} from "../components/panels/lidar_odometry/scanPair"
import {SweepRun} from "../components/panels/lidar_odometry/sweepProblem"
import {BundleRun} from "../components/panels/visual_geometry/bundleProblem"
import {VisualRun} from "../components/panels/visual_slam/visualProblem"
import {SearchSlice} from "./algorithms/cartographer"
import {Track} from "./algorithms/error-state-kf"
import {Correction} from "./algorithms/motion-distortion"
import {SweepRow, WindowRun} from "./algorithms/sliding-window"
import {GridMap} from "./grid"
import {latestOnly, newestNext} from "./latestWorker"
import {ScenarioJson} from "./trace/load"
import {ParamValue, TraceEvent} from "./trace/types"

type Params = Record<string, ParamValue>

// 엔진마다 돌려주는 것
export interface EngineResults {
    spa: TraceEvent[];
    graphslam: TraceEvent[];
    robust_backend: TraceEvent[];
    sliding_window: WindowRun;
    window_sweep: SweepRow[];
    error_state_kf: Track;
    gmapping: TraceEvent[];
    cartographer: TraceEvent[];
    closure_search: SearchSlice[];
    bundle_room: BundleRun;
    scan_pair: PairRun;
    sweep: SweepRun;
    sweep_errors: Record<Correction, number[]>;
    loam: LoamRun;
    fast_lio: FastLioRun;
    fast_lio2: FastLioRun;
    visual_slam: VisualRun;
}

export interface EngineRequest {
    engine: keyof EngineResults;
    grid: GridMap;
    scenario: ScenarioJson;
    params: Params;
}

// worker에서 엔진을 돌리는 함수를 만든다. 부르는 쪽은 마지막 결과만 쓴다. keep이면 실행 중인 worker를 버리지 않고 끝나기를 기다린다.
export function inWorker<K extends keyof EngineResults>(engine: K, keep = false) {
    const run = (keep ? newestNext : latestOnly)<EngineRequest, EngineResults[K]>(() =>
        new Worker(new URL("./graphWorker.ts", import.meta.url), {type: "module"}))
    return (grid: GridMap, scenario: ScenarioJson, params: Params) => run({engine, grid, scenario, params})
}
