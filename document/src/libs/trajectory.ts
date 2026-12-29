// python/slam/core/trajectory.py의 미러 — 시각이 있는 매끄러운 SE(3) trajectory. 여섯 좌표(x, y, z, roll, pitch, yaw)를
// uniform cubic B-spline으로 보간하므로 두 번 연속 미분할 수 있고, 속도, 가속도, 각속도를 식으로 바로 구한다.
import {wrap} from "./geometry"
import {bodyRate, fromRpy} from "./se3"
import {Pose, Pose3, SplineConfig, Vec3, Vec6} from "./trace/types"

// 한 순간의 body. 속도와 가속도는 world 좌표, 각속도는 body 좌표다.
export interface MotionState {
    pose: Pose3;
    velocity: Vec3;
    acceleration: Vec3;
    angularRate: Vec3;
}

const DEGREE = Math.PI / 180.0
// tick의 정수배가 반올림 때문에 spline의 끝을 넘어도 되는 양 (tick 단위).
const ROUNDING = 1e-9

// c0, c2, c3의 weight. c1의 weight는 1에서 셋을 뺀 값이다.
function basis(u: number): Vec3 {
    const v = 1.0 - u
    return [v * v * v / 6.0, (((-3.0 * u + 3.0) * u + 3.0) * u + 1.0) / 6.0, u * u * u / 6.0]
}

function basisRate(u: number): Vec3 {
    const v = 1.0 - u
    return [-0.5 * (v * v), (-1.5 * u + 1.0) * u + 0.5, 0.5 * (u * u)]
}

const basisCurvature = (u: number): Vec3 => [1.0 - u, 1.0 - 3.0 * u, u]

// spline 블록의 trajectory. 시각은 0부터 duration 초까지다.
export class Spline {
    readonly tick: number
    readonly duration: number
    // 스텝의 개수. 양 끝을 모두 센다.
    readonly steps: number
    private readonly knot: number
    private readonly control: Vec6[]

    constructor(config: SplineConfig) {
        this.tick = config.tick
        this.knot = config.knot
        this.control = config.control.map(([x, y, z, roll, pitch, yaw]) =>
            [x, y, z, roll * DEGREE, pitch * DEGREE, yaw * DEGREE])
        this.duration = (config.control.length - 3) * config.knot
        this.steps = Math.floor(this.duration / config.tick + ROUNDING) + 1
    }

    // 스텝 t의 시각.
    stamp(t: number): number {
        return t * this.tick
    }

    pose(time: number): Pose3 {
        const [x, y, z, roll, pitch, yaw] = this.blend(time, basis, true)
        return {r: fromRpy(roll, pitch, yaw), t: [x, y, z]}
    }

    // 위에서 본 pose (x, y, yaw).
    planarPose(time: number): Pose {
        const c = this.blend(time, basis, true)
        return [c[0], c[1], wrap(c[5])]
    }

    state(time: number): MotionState {
        const [x, y, z, roll, pitch, yaw] = this.blend(time, basis, true)
        const rate = this.blend(time, basisRate, false).map((value) => value / this.knot)
        const square = this.knot * this.knot
        const curvature = this.blend(time, basisCurvature, false).map((value) => value / square)
        return {
            pose: {r: fromRpy(roll, pitch, yaw), t: [x, y, z]},
            velocity: [rate[0], rate[1], rate[2]],
            acceleration: [curvature[0], curvature[1], curvature[2]],
            angularRate: bodyRate(roll, pitch, [rate[3], rate[4], rate[5]]),
        }
    }

    // 여섯 좌표에 weight를 곱해 더한다. c1과의 차이만 쓰므로 네 control point가 같으면 값은 정확히 그 값이고 도함수는
    // 정확히 0이다. about이면 c1 자체를 더한다.
    private blend(time: number, weights: (u: number) => Vec3, about: boolean): Vec6 {
        const s = time / this.knot
        const i = Math.min(Math.floor(s), this.control.length - 4)
        const [w0, w2, w3] = weights(s - i)
        const c0 = this.control[i], c1 = this.control[i + 1], c2 = this.control[i + 2], c3 = this.control[i + 3]
        const coordinate = (k: number): number => {
            const offset = w0 * (c0[k] - c1[k]) + w2 * (c2[k] - c1[k]) + w3 * (c3[k] - c1[k])
            return about ? c1[k] + offset : offset
        }
        return [coordinate(0), coordinate(1), coordinate(2), coordinate(3), coordinate(4), coordinate(5)]
    }
}

// 스텝마다, 지금까지 바닥 위에서 걸은 거리(m).
export function walkedAlong(poses: Pose3[]): number[] {
    let total = 0
    return poses.map(({t}, k) => k === 0 ? 0 : total += Math.hypot(t[0] - poses[k - 1].t[0], t[1] - poses[k - 1].t[1]))
}
