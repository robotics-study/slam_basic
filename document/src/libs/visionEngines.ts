import type {DetectorRequest, DetectorView} from "../components/panels/visual_geometry/detectorProblem"
import type {ViewsRequest, ViewsResult} from "../components/panels/visual_geometry/viewsProblem"
import type {Laps, LapsRequest} from "../components/panels/place_recognition/lapsProblem"
import {latestOnly} from "./latestWorker"

// 영상을 만들고 feature를 찾는 계산. 한 번에 수십 ms에서 1초가 걸려 화면과 다른 thread에서 돌린다.
export interface VisionCalls {
    detector: {request: DetectorRequest; result: DetectorView}
    views: {request: ViewsRequest; result: ViewsResult}
    laps: {request: LapsRequest; result: Laps}
}

export type VisionRequest = {[K in keyof VisionCalls]: {engine: K; request: VisionCalls[K]["request"]}}[keyof VisionCalls]

export function inVisionWorker<K extends keyof VisionCalls>(engine: K) {
    const run = latestOnly<{engine: K; request: VisionCalls[K]["request"]}, VisionCalls[K]["result"]>(() =>
        new Worker(new URL("./visionWorker.ts", import.meta.url), {type: "module"}))
    return (request: VisionCalls[K]["request"]) => run({engine, request})
}
