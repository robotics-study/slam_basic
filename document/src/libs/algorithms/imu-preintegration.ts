// python/slam/inertial/imu_preintegration.py의 미러 — bias 보정의 정확도와, 몇 개의 keyframe pose에서 bias를 되찾는 factor.
// increment, covariance, factor는 libs/preintegration에 있다.
import {diagonal} from "../factors"
import {DEFAULT_OPTIONS, optimize, Residual, Result, zeros} from "../leastSquares"
import {
    corrected, imuResidual, inertialVariable, preintegrate, Preintegrated, toInertial,
} from "../preintegration"
import {multiply, rotate, so3LeftJacobianInverse, so3Log, transpose} from "../se3"
import {ImuBias, ImuNoise, NavState, NO_BIAS} from "../strapdown"
import {ImuSample, Pose3, Vec3} from "../trace/types"

// 두 increment 사이의 거리: 회전(rad), 위치(m), 속도(m/s).
export interface Difference {
    rotation: number;
    position: number;
    velocity: number;
}

const norm = (v: Vec3) => Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
const minus = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]]

export const difference = (a: NavState, b: NavState): Difference => ({
    rotation: norm(so3Log(multiply(transpose(a.r), b.r))),
    position: norm(minus(a.p, b.p)), velocity: norm(minus(a.v, b.v)),
})

// bias가 바뀐 뒤 다시 적분한 결과에 대한 increment의 오차.
export interface Correction {
    exact: NavState;
    uncorrected: Difference;
    firstOrder: Difference;
}

export function correctionError(samples: ImuSample[], pre: Preintegrated, bias: ImuBias, noise: ImuNoise): Correction {
    const exact = preintegrate(samples, bias, noise).increment
    return {exact, uncorrected: difference(pre.increment, exact), firstOrder: difference(corrected(pre, bias), exact)}
}

// keyframe i의 측정한 pose. 예를 들면 카메라에서 온다.
export function poseResidual(i: number, pose: Pose3, sigmaTheta: number, sigmaPosition: number): Residual {
    const angle = 1.0 / (sigmaTheta * sigmaTheta), shift = 1.0 / (sigmaPosition * sigmaPosition)
    const back = transpose(pose.r)
    return {
        keys: [i], information: diagonal(angle, angle, angle, shift, shift, shift),
        evaluate: ([x]) => {
            const [nav] = toInertial(x)
            const turn = so3Log(multiply(back, nav.r))
            const jacobian = zeros(6, 15)
            const inverse = so3LeftJacobianInverse([-turn[0], -turn[1], -turn[2]])
            for (let r = 0; r < 3; r++) {
                for (let c = 0; c < 3; c++) {
                    jacobian[r][c] = inverse[3 * r + c]
                    jacobian[3 + r][3 + c] = back[3 * r + c]
                }
            }
            return {e: [...turn, ...rotate(back, minus(nav.p, pose.t))], jacobians: [jacobian]}
        },
    }
}

export interface Smoothed {
    states: NavState[];
    biases: ImuBias[];
    result: Result;
}

// 측정한 pose와 그 사이의 sample에서 keyframe의 속도와 bias를 구한다. 구간 k는 keyframe k와 k + 1을 잇고 양 끝 sample을 모두
// 갖는다. increment는 bias 0에서 한 번만 만든다. 처음 속도는 pose의 차분이고 처음 bias는 0이다.
export function smooth(segments: ImuSample[][], poses: Pose3[], sigmaTheta: number, sigmaPosition: number,
                       noise: ImuNoise, gravity: Vec3): Smoothed {
    const variables = poses.map((pose, k) => {
        const a = Math.min(k, poses.length - 2), segment = segments[a]
        const dt = segment[segment.length - 1][0] - segment[0][0]
        const p = poses[a].t, q = poses[a + 1].t
        const v: Vec3 = [(q[0] - p[0]) / dt, (q[1] - p[1]) / dt, (q[2] - p[2]) / dt]
        return inertialVariable({r: pose.r, p: pose.t, v}, NO_BIAS)
    })
    const residuals = [
        ...poses.map((pose, k) => poseResidual(k, pose, sigmaTheta, sigmaPosition)),
        ...segments.map((samples, k) => imuResidual(k, k + 1, preintegrate(samples, NO_BIAS, noise), gravity)),
    ]
    const result = optimize(variables, residuals, {...DEFAULT_OPTIONS, method: "gn", stepTolerance: 1e-6})
    const found = result.state.map(toInertial)
    return {states: found.map(([nav]) => nav), biases: found.map(([, bias]) => bias), result}
}
