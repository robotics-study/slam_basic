import {SweepRow, WindowRun} from "./algorithms/sliding-window"
import {GridMap} from "./grid"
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
}

export interface EngineRequest {
    engine: keyof EngineResults;
    grid: GridMap;
    scenario: ScenarioJson;
    params: Params;
}

export type EngineReply<R> = {result: R; error?: undefined} | {error: string; result?: undefined}

// worker에서 엔진을 돌리는 함수를 만든다. 앞의 실행이 끝나기 전에 다시 부르면 앞의 결과는 필요 없으므로 worker를
// 버리고 새로 시작한다. 버린 실행의 Promise는 끝나지 않으며, 부르는 쪽은 마지막 결과만 쓴다.
export function inWorker<K extends keyof EngineResults>(engine: K) {
    let worker: Worker | null = null
    let busy = false
    return (grid: GridMap, scenario: ScenarioJson, params: Params): Promise<EngineResults[K]> => {
        if (busy) worker?.terminate()
        if (busy || !worker) worker = new Worker(new URL("./graphWorker.ts", import.meta.url), {type: "module"})
        busy = true
        const current = worker
        return new Promise((resolve, reject) => {
            current.onmessage = ({data}: MessageEvent<EngineReply<EngineResults[K]>>) => {
                busy = false
                if (data.error === undefined) resolve(data.result)
                else reject(new Error(data.error))
            }
            current.onerror = (e) => {
                busy = false
                worker = null
                reject(new Error(e.message))
            }
            const request: EngineRequest = {engine, grid, scenario, params}
            current.postMessage(request)
        })
    }
}
