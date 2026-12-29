// 오래 걸리는 엔진(graph_based, gmapping, error-state filter)을 화면과 다른 thread에서 돌린다. robust back end는 iterate가 많아 1초 가까이 걸릴 수 있다.
import {trackFastLio, trackFastLio2} from "../components/panels/lidar_odometry/fastLioProblem"
import {trackLoam} from "../components/panels/lidar_odometry/loamProblem"
import {alignPair} from "../components/panels/lidar_odometry/scanPair"
import {correctSweep, sweepErrors} from "../components/panels/lidar_odometry/sweepProblem"
import {solveBundle} from "../components/panels/visual_geometry/bundleProblem"
import {trackVisual} from "../components/panels/visual_slam/visualProblem"
import {closureSearch, runCartographer} from "./algorithms/cartographer"
import {trackErrorState} from "./algorithms/error-state-kf"
import {runGMapping} from "./algorithms/gmapping"
import {runGraphSlam} from "./algorithms/graphslam"
import {runRobustBackend} from "./algorithms/robust-backend"
import {runWindow, sweepWindows} from "./algorithms/sliding-window"
import {runSpa} from "./algorithms/spa"
import {EngineRequest} from "./graphEngines"
import {replyOf} from "./latestWorker"

const ENGINES = {
    spa: runSpa, graphslam: runGraphSlam, robust_backend: runRobustBackend, sliding_window: runWindow, window_sweep: sweepWindows,
    error_state_kf: trackErrorState, gmapping: runGMapping, cartographer: runCartographer, closure_search: closureSearch, bundle_room: solveBundle,
    scan_pair: alignPair, sweep: correctSweep, sweep_errors: sweepErrors, loam: trackLoam, fast_lio: trackFastLio, fast_lio2: trackFastLio2,
    visual_slam: trackVisual,
}

self.onmessage = ({data: {engine, grid, scenario, params}}: MessageEvent<EngineRequest>) => {
    self.postMessage(replyOf(() => ENGINES[engine](grid, scenario, params)))
}
