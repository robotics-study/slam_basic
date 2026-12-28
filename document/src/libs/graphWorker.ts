// graph_based 엔진을 화면과 다른 thread에서 돌린다. robust back end는 iterate가 많아 1초 가까이 걸릴 수 있다.
import {runGraphSlam} from "./algorithms/graphslam"
import {runRobustBackend} from "./algorithms/robust-backend"
import {runWindow, sweepWindows} from "./algorithms/sliding-window"
import {runSpa} from "./algorithms/spa"
import {EngineReply, EngineRequest, EngineResults} from "./graphEngines"

const ENGINES = {
    spa: runSpa, graphslam: runGraphSlam, robust_backend: runRobustBackend, sliding_window: runWindow, window_sweep: sweepWindows,
}

self.onmessage = ({data: {engine, grid, scenario, params}}: MessageEvent<EngineRequest>) => {
    let reply: EngineReply<EngineResults[keyof EngineResults]>
    try {
        reply = {result: ENGINES[engine](grid, scenario, params)}
    } catch (e) {
        reply = {error: e instanceof Error ? e.message : String(e)}
    }
    self.postMessage(reply)
}
