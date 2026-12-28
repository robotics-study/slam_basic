// python/slam/lidar_odometry/motion_distortion.py의 미러 — LiDAR sweep의 motion distortion과 보정 뒤에 남는 오차.
// sweep의 길이를 D, 끝에서의 body velocity를 ξ, 그 변화율을 dξ라고 하면 offset d에서 측정한 점은 Exp(d ξ + d²/2 dξ) p에 있어야 한다.
// 1차 오차는 다음 값을 p에 적용한 것이다. (ρ, φ)를 p에 적용하면 ρ + φ × p다.
//   none      −d ξ − d²/2 dξ
//   previous  −d (d + 3 D)/2 dξ   직전 sweep의 평균 속도
//   current   −d (d + D)/2 dξ     이번 sweep의 평균 속도
import {constantVelocity, deskew, integratedGyro, PoseAt} from "../deskew"
import {compose, IDENTITY, inverse, rotate, transpose} from "../se3"
import {MotionState, Spline} from "../trajectory"
import {ImuSample, Pose3, Vec3, Vec6} from "../trace/types"

export const METHODS = ["none", "previous", "current", "gyro"] as const
export type Correction = typeof METHODS[number]

// 등속도 보정의 1차 오차에서 ξ와 dξ에 곱해지는 수.
export function coefficients(method: Correction, offset: number, period: number): [number, number] {
    if (method === "none") return [-offset, -0.5 * offset * offset]
    if (method === "previous") return [0.0, -0.5 * offset * (offset + 3.0 * period)]
    return [0.0, -0.5 * offset * (offset + period)]
}

// (v, ω): body 좌표로 나타낸 속도와 각속도.
export function bodyVelocity({pose, velocity, angularRate}: MotionState): Vec6 {
    return [...rotate(transpose(pose.r), velocity), ...angularRate]
}

// time에 끝나는 sweep 동안 body velocity의 평균 변화율.
export function velocityRate(trajectory: Spline, time: number, period: number): Vec6 {
    const a = bodyVelocity(trajectory.state(time - period)), b = bodyVelocity(trajectory.state(time))
    return b.map((value, k) => (value - a[k]) / period) as Vec6
}

// ρ + φ × p
export const applied = (xi: Vec6, p: Vec3): Vec3 => [
    xi[0] + xi[4] * p[2] - xi[5] * p[1], xi[1] + xi[5] * p[0] - xi[3] * p[2], xi[2] + xi[3] * p[1] - xi[4] * p[0],
]

// offset 시각의 pose를 time의 body 좌표로 나타낸 것. simulation에서만 알 수 있다.
export function truePose(trajectory: Spline, time: number): PoseAt {
    const back = inverse(trajectory.pose(time))
    return (offset) => compose(back, trajectory.pose(time + offset))
}

// time까지 period 동안의 실제 운동. registration이 오차 없이 구했을 때의 값이다.
export const motion = (trajectory: Spline, time: number, period: number): Pose3 =>
    inverse(truePose(trajectory, time)(-period))

// time에 끝나는 sweep의 보정. 속도를 얻는 sweep의 운동은 참값을 쓴다. samples는 sweep을 덮고 거기에서 bias를 뺀다.
export function correction(method: Correction, trajectory: Spline, time: number, period: number,
                           samples: ImuSample[], bias: Vec3 = [0, 0, 0]): PoseAt {
    if (method === "none") return () => ({r: IDENTITY, t: [0, 0, 0]})
    if (method === "current") return constantVelocity(motion(trajectory, time, period), period)
    const previous = motion(trajectory, time - period, period)
    return method === "previous"
        ? constantVelocity(previous, period) : integratedGyro(samples, time, bias, previous, period)
}

export interface Corrected {
    points: Vec3[];
    errors: number[]; // 점마다 있어야 할 위치까지의 거리
    rms: number;
}

// 자기 시각의 body 좌표로 주어진 점들을 보정하고 실제 운동으로 보정한 결과와 견준다.
export function corrected(points: Vec3[], offset: ArrayLike<number>, poseAt: PoseAt, truth: PoseAt): Corrected {
    const out = deskew(points, offset, poseAt), right = deskew(points, offset, truth)
    let total = 0.0
    const errors = out.map((p, i) => {
        const x = p[0] - right[i][0], y = p[1] - right[i][1], z = p[2] - right[i][2]
        const square = x * x + y * y + z * z
        total += square
        return Math.sqrt(square)
    })
    return {points: out, errors, rms: points.length ? Math.sqrt(total / points.length) : 0.0}
}
