// python/slam/inertial/imu_model.py의 미러 — IMU의 오차와, 그 IMU를 적분한 항법 해의 오차. closed form은 오차를 보정하지 않은
// 정지한 body에 대한 것이고 기울기 오차의 first-order까지 성립한다. Allan variance는 정지 기록에서 white noise와 bias의
// random walk를 구분한다 (El-Sheimy, Hou & Niu, IEEE Trans. Instrum. Meas. 57(1), 2008).
import {Rng} from "../rng"
import {advance, ImuBias, ImuNoise, NavState, unbiasedMean} from "../strapdown"
import {ImuSample, Vec3} from "../trace/types"

// 모든 sample의 시각에서의 상태. 첫 sample에서 시작한다.
export function deadReckon(samples: ImuSample[], start: NavState, bias: ImuBias, gravity: Vec3): NavState[] {
    const states = [start]
    for (let k = 1; k < samples.length; k++) {
        const motion = unbiasedMean(samples[k - 1], samples[k], bias)
        states.push(advance(states[k - 1], motion, gravity, samples[k][0] - samples[k - 1][0]))
    }
    return states
}

// 정지한 뒤 일정 시간이 지났을 때 수평 한 축의 위치 오차. 앞의 둘은 일정한 bias가 만드는 오차, 나머지는 표준편차다.
export interface Drift {
    accelBias: number;
    gyroBias: number;
    accelNoise: number;
    gyroNoise: number;
    accelWalk: number;
    gyroWalk: number;
}

export function drift(t: number, accelBias: number, gyroBias: number, noise: ImuNoise, gravity: number): Drift {
    const t2 = t * t
    const root = Math.sqrt(t)
    return {
        accelBias: 0.5 * accelBias * t2,
        gyroBias: gravity * gyroBias * t2 * t / 6.0,
        accelNoise: noise.accel * t * root / Math.sqrt(3.0),
        gyroNoise: gravity * noise.gyro * t2 * root / Math.sqrt(20.0),
        accelWalk: noise.accelWalk * t2 * root / Math.sqrt(20.0),
        gyroWalk: gravity * noise.gyroWalk * t2 * t * root / Math.sqrt(252.0),
    }
}

// 수평축의 gyroscope bias가 만드는 정확한 수평 오차. 기울기 bias·t가 중력의 반작용을 같은 각만큼 돌린다.
export const gyroBiasDrift = (t: number, bias: number, gravity: number): number =>
    gravity * (bias * t - Math.sin(bias * t)) / (bias * bias)

// 정지한 센서의 한 축: 0에서 시작하는 bias 위의 white noise.
export function recordAtRest(count: number, dt: number, density: number, walk: number, rng: Rng): number[] {
    const sigma = density / Math.sqrt(dt), step = walk * Math.sqrt(dt)
    let bias = 0.0
    const out: number[] = []
    for (let k = 0; k < count; k++) {
        out.push(bias + rng.gaussian(0.0, sigma))
        bias += rng.gaussian(0.0, step)
    }
    return out
}

// 로그 축에서 고르게 놓인 cluster의 sample 수. 기록의 1/9보다 긴 cluster는 개수가 적어 쓰지 않는다.
export function clusterSizes(count: number, perDecade: number): number[] {
    const out: number[] = []
    for (let k = 0; ; k++) {
        const size = Math.floor(Math.pow(10.0, k / perDecade) + 0.5)
        if (9 * size > count) return out
        if (out.length === 0 || size > out[out.length - 1]) out.push(size)
    }
}

// sample m개짜리 cluster의 overlapping Allan variance의 제곱근: 이웃한 두 cluster의 평균의 차를 제곱해 평균한 값의 절반.
export function allanDeviation(readings: number[], dt: number, sizes: number[]): number[] {
    const total = new Float64Array(readings.length + 1)
    readings.forEach((x, k) => { total[k + 1] = total[k] + x * dt })
    return sizes.map((m) => {
        const terms = total.length - 2 * m
        let s = 0.0
        for (let k = 0; k < terms; k++) {
            const d = total[k + 2 * m] - 2.0 * total[k + m] + total[k]
            s += d * d
        }
        const tau = m * dt
        return Math.sqrt(s / (2.0 * tau * tau * terms))
    })
}

// white noise와 random walk를 더한 신호의 Allan deviation.
export const allanModel = (tau: number, density: number, walk: number): number =>
    Math.sqrt(density * density / tau + walk * walk * tau / 3.0)

// variance의 상대 오차에 대한 linear least squares로 구한 [density, walk]. 독립인 cluster의 수가 1/tau로 줄어 weight도 그렇다.
export function fitAllan(taus: number[], deviations: number[]): [number, number] {
    let aa = 0.0, ab = 0.0, bb = 0.0, ay = 0.0, by = 0.0
    taus.forEach((tau, k) => {
        const variance = deviations[k] * deviations[k]
        const a = 1.0 / (tau * variance), b = tau / (3.0 * variance)
        const w = 1.0 / tau
        aa += w * a * a
        ab += w * a * b
        bb += w * b * b
        ay += w * a
        by += w * b
    })
    const det = aa * bb - ab * ab
    const white = (bb * ay - ab * by) / det
    const walk = (aa * by - ab * ay) / det
    // 추정의 noise 때문에 작은 계수가 0보다 작아질 수 있다.
    return [Math.sqrt(Math.max(white, 0.0)), Math.sqrt(Math.max(walk, 0.0))]
}
