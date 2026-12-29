// python/slam/core/deskew.py의 미러 — sweep 하나 동안의 센서 운동과 그에 따른 point cloud의 보정.
// 회전하는 LiDAR는 점마다 다른 시각에 측정한다. offset은 sweep의 끝에서 잰 시각(초, ≤ 0)이다. PoseAt은 그 시각의 body pose를 sweep이
// 끝날 때의 body 좌표로 준다. 이 pose를 점에 적용하면 sweep이 끝날 때 센서가 보았을 위치가 된다.
import {act, IDENTITY, inverse, multiply, rotate, se3Exp, se3Log, so3Exp, transpose} from "./se3"
import {StartState} from "./sim"
import {advance, ImuBias, Motion, NavState, unbiasedMean, ZERO} from "./strapdown"
import {ImuSample, Pose3, Rotation, Vec3} from "./trace/types"

export type PoseAt = (offset: number) => Pose3

// 자기 시각의 body 좌표로 주어진 점들을 sweep이 끝날 때의 body 좌표로 옮긴다. offset이 같은 점은 발사 순서처럼 붙어 있어야 한다.
export function deskew(points: Vec3[], offset: ArrayLike<number>, poseAt: PoseAt): Vec3[] {
    let pose: Pose3 = {r: IDENTITY, t: [0, 0, 0]}
    return points.map((p, i) => {
        if (i === 0 || offset[i] !== offset[i - 1]) pose = poseAt(offset[i])
        return act(pose, p)
    })
}

// period 동안 body를 motion(옛 좌표로 나타낸 새 pose)만큼 옮기는 일정한 body velocity 아래의 pose: Exp(offset / period · Log(motion)).
export function constantVelocity(motion: Pose3, period: number): PoseAt {
    const [rho, phi] = se3Log(motion)
    return (offset) => {
        const s = offset / period
        return se3Exp([s * rho[0], s * rho[1], s * rho[2]], [s * phi[0], s * phi[1], s * phi[2]])
    }
}

// 출발할 때의 속도와 angular rate를 body 좌표에서 유지할 때 period 동안의 운동.
export function firstMotion(start: StartState, period: number): Pose3 {
    const v = rotate(transpose(start.pose.r), start.velocity), w = start.angularRate
    return se3Exp([period * v[0], period * v[1], period * v[2]], [period * w[0], period * w[1], period * w[2]])
}

// offset을 포함하는 구간. all은 늦은 구간부터 놓여 있고 end는 구간의 끝이다.
function holding<T extends { end: number }>(all: T[], offset: number): T {
    let k = 0
    while (k + 1 < all.length && offset <= all[k + 1].end) k++
    return all[k]
}

const turnedBy = (rate: Vec3, dt: number): Rotation => so3Exp([rate[0] * dt, rate[1] * dt, rate[2] * dt])

// 회전은 각속도를 뒤로 적분하고, 병진은 직전 sweep의 운동 previous에서 얻은 속도가 world에서 그대로라고 보고 구한다. samples는 sweep을 덮고
// 마지막 sample이 sweep의 끝(stamp)에 있다. 두 sample 사이의 각속도는 둘의 평균에서 bias를 뺀 값이고, 첫 sample 앞에서는 첫 sample의 값이다.
export function integratedGyro(samples: ImuSample[], stamp: number, bias: Vec3, previous: Pose3,
                               period: number): PoseAt {
    const intervals: { rate: Vec3; end: number; r: Rotation }[] = [] // 늦은 것부터
    let turn = IDENTITY
    for (let k = samples.length - 1; k >= 0; k--) {
        const later = samples[k], earlier = k > 0 ? samples[k - 1] : later
        // sample은 [시각, 각속도 셋, specific force 셋]이다.
        const rate: Vec3 = [
            0.5 * (later[1] + earlier[1]) - bias[0], 0.5 * (later[2] + earlier[2]) - bias[1],
            0.5 * (later[3] + earlier[3]) - bias[2],
        ]
        intervals.push({rate, end: later[0] - stamp, r: turn})
        if (k > 0) turn = multiply(turn, turnedBy(rate, earlier[0] - later[0]))
    }
    const rotationAt = (offset: number): Rotation => {
        const {rate, end, r} = holding(intervals, offset)
        return multiply(r, turnedBy(rate, offset - end))
    }
    // −period 동안의 변위. 이번 sweep이 시작할 때의 좌표에서 끝날 때의 좌표로 바꾼다.
    const back = rotate(rotationAt(-period), inverse(previous).t)
    return (offset) => {
        const s = -offset / period
        return {r: rotationAt(offset), t: [s * back[0], s * back[1], s * back[2]]}
    }
}

// sweep이 끝날 때의 상태 state에서 strapdown integration을 뒤로 돌려 얻은 pose (Xu & Zhang, RA-L 6(2), 2021, III-C절). samples는 sweep을 덮고
// 마지막 sample이 sweep의 끝에 있다. 구간마다 앞으로 적분할 때와 같이 두 sample의 평균을 쓰므로, sample의 시각에서는 앞으로 적분하며
// 지나온 상태와 같다. 첫 sample 앞에서는 첫 sample의 값을 쓴다.
export function backwardPropagation(samples: ImuSample[], state: NavState, bias: ImuBias, gravity: Vec3): PoseAt {
    const back = transpose(state.r)
    const pull = rotate(back, gravity)
    const legs: { motion: Motion; end: number; at: NavState }[] = [] // 늦은 것부터
    let at: NavState = {r: IDENTITY, p: ZERO, v: rotate(back, state.v)}
    for (let k = samples.length - 1; k >= 0; k--) {
        const earlier = samples[Math.max(k - 1, 0)]
        const motion = unbiasedMean(earlier, samples[k], bias)
        legs.push({motion, end: samples[k][0] - samples[samples.length - 1][0], at})
        if (k > 0) at = advance(at, motion, pull, earlier[0] - samples[k][0])
    }
    return (offset) => {
        const leg = holding(legs, offset)
        const {r, p} = advance(leg.at, leg.motion, pull, offset - leg.end)
        return {r, t: p}
    }
}
