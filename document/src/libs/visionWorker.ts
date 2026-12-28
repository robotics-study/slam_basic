import {lookAt} from "../components/panels/visual_geometry/detectorProblem"
import {compareViews} from "../components/panels/visual_geometry/viewsProblem"
import {driveLaps} from "../components/panels/place_recognition/lapsProblem"
import {replyOf} from "./latestWorker"
import {VisionCalls, VisionRequest} from "./visionEngines"

function run(call: VisionRequest): VisionCalls[keyof VisionCalls]["result"] {
    switch (call.engine) {
        case "detector": return lookAt(call.request)
        case "views": return compareViews(call.request)
        case "laps": return driveLaps(call.request)
    }
}

self.onmessage = ({data}: MessageEvent<VisionRequest>) => self.postMessage(replyOf(() => run(data)))
