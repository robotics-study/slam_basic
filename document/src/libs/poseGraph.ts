// python/slam/core/pose_graph.py의 미러. 스텝마다 노드 하나, relative pose마다 edge 하나인 pose graph를 만든다.
// 초기값은 알고 있는 start pose에 odometry를 이어 붙인 dead reckoning이다. 어떻게 최소화할지는 정하지 않는다.
import {betweenResidual, poseVariable, toPose} from "./factors"
import {poseCompose} from "./geometry"
import {Iteration, Matrix, optimize, Options, Residual, Variable, WeightFn} from "./leastSquares"
import {Step} from "./sim"
import {Pose, TraceEvent, Twist} from "./trace/types"

// seq를 뺀 이벤트. seq는 전체 순서를 아는 엔진이 붙인다.
export type Emitted = Omit<TraceEvent, "seq">

export class PoseGraph {
    readonly poses: Pose[] = []
    readonly residuals: Residual[] = []
    readonly loops: number[] = [] // residuals에서 loop closure의 위치

    constructor(private readonly start: Pose, private readonly odometry: Matrix, private readonly loop: Matrix) {}

    // 노드 t, odometry edge (t−1, t), 이 스텝에 도착한 loop closure.
    addStep(step: Step): Emitted[] {
        const pose = step.odom === undefined ? this.start : poseCompose(this.poses[this.poses.length - 1], step.odom)
        this.poses.push(pose)
        const events: Emitted[] = [{event: "pose_estimated", t: step.t, pose}]
        if (step.odom !== undefined) events.push(this.addEdge(step.t - 1, step.t, step.odom))
        for (const {i, d} of step.loops ?? []) events.push(this.addLoop(i, step.t, d))
        return events
    }

    // back end가 믿는 relative pose. odometry이거나 스캔을 자기 submap에 맞춘 결과다.
    addEdge(i: number, j: number, d: Twist): Emitted {
        this.residuals.push(betweenResidual(i, j, d, this.odometry))
        return {event: "constraint_added", i, j, d}
    }

    addLoop(i: number, j: number, d: Twist): Emitted {
        this.loops.push(this.residuals.length)
        this.residuals.push(betweenResidual(i, j, d, this.loop))
        return {event: "constraint_added", i, j, d, loop: true}
    }

    // 첫 노드는 고정한다. edge만으로는 gauge가 정해지지 않는다.
    variables(): Variable[] {
        return this.poses.map((pose, k) => poseVariable(pose, k === 0))
    }

    // iteratively reweighted least squares. 다른 edge에는 outlier가 없으므로 loop closure의 weight만 바꾼다.
    solveWeighted(options: Partial<Options>, ofLoops: WeightFn): {poses: Pose[]; events: Emitted[]} {
        const {state, history} = optimize(this.variables(), this.residuals, options, (k, chi2) => {
            const w = ofLoops(k, this.loops.map((index) => chi2[index]))
            const out = chi2.map(() => 1.0)
            this.loops.forEach((index, slot) => { out[index] = w[slot] })
            return out
        })
        return {
            poses: state.map(toPose),
            events: this.iterates(history, (it) => this.loops.map((index) => it.weights[index])),
        }
    }

    // iterate마다 trajectory 하나. 처음 것이 초기값이다. 거부된 스텝은 상태를 바꾸지 않으므로 싣지 않는다.
    iterates(history: Iteration[], loopWeights?: (iteration: Iteration) => number[]): Emitted[] {
        return history.filter((it) => it.accepted).map((it) => ({
            event: "trajectory_found", poses: it.state.slice(0, this.poses.length).map(toPose),
            ...(loopWeights ? {loop_weights: loopWeights(it)} : {}),
        }))
    }
}
