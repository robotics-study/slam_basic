// python/slam/core/imu.py의 미러 — spline trajectory 위의 gyroscope와 accelerometer. 참값은 trajectory의 도함수를 식으로 구한
// 값이다. 여기에 IMU의 두 오차, 곧 density로 정한 white noise와 random walk를 하는 bias를 더한다.
import {Rng, STREAM, substream} from "./rng"
import {rotate, transpose} from "./se3"
import {MotionState, Spline} from "./trajectory"
import {ImuConfig, ImuSample, ImuTruth, Vec3} from "./trace/types"

const DEFAULT_GRAVITY = 9.81

// 이상적인 accelerometer가 재는 값: Rᵀ(a − g), g = (0, 0, −gravity).
export function specificForce(state: MotionState, gravity: number): Vec3 {
    const [ax, ay, az] = state.acceleration
    return rotate(transpose(state.pose.r), [ax, ay, az + gravity])
}

const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]]

// at은 스텝마다 한 번씩 순서대로 불러야 한다. 부를 때마다 하위 스트림과 bias가 진행한다.
export class ImuSimulator {
    private readonly rng: Rng
    private readonly gravity: number
    private gyroBias: Vec3
    private accelBias: Vec3
    private next = 0 // 다음 sample의 번호
    private readonly gyroNoise: number
    private readonly accelNoise: number
    private readonly gyroStep: number
    private readonly accelStep: number

    constructor(private readonly config: ImuConfig, private readonly trajectory: Spline, seed: number) {
        this.rng = substream(seed, STREAM.IMU)
        this.gravity = config.gravity ?? DEFAULT_GRAVITY
        this.gyroBias = config.gyro_bias ?? [0, 0, 0]
        this.accelBias = config.accel_bias ?? [0, 0, 0]
        const rootDt = Math.sqrt(trajectory.tick / config.per_tick)
        this.gyroNoise = config.sigma_gyro / rootDt
        this.accelNoise = config.sigma_accel / rootDt
        this.gyroStep = config.sigma_gyro_walk * rootDt
        this.accelStep = config.sigma_accel_walk * rootDt
    }

    // 스텝 t의 시각까지의 sample과 그 시각의 참값.
    at(t: number): { imu: ImuSample[]; imu_gt: ImuTruth } {
        const imu: ImuSample[] = []
        for (;;) {
            const {sample, truth} = this.measure()
            imu.push(sample)
            if (this.next > t * this.config.per_tick) return {imu, imu_gt: truth}
        }
    }

    private measure(): { sample: ImuSample; truth: ImuTruth } {
        // 먼저 나누어야 스텝에 있는 sample의 시각이 정확히 stamp가 된다.
        const stamp = this.next / this.config.per_tick * this.trajectory.tick
        const state = this.trajectory.state(stamp)
        const truth: ImuTruth = {v: state.velocity, bg: this.gyroBias, ba: this.accelBias}
        const gyro = this.perturb(add(state.angularRate, this.gyroBias), this.gyroNoise)
        const force = specificForce(state, this.gravity)
        const accel = this.perturb(add(force, this.accelBias), this.accelNoise)
        this.gyroBias = this.perturb(this.gyroBias, this.gyroStep)
        this.accelBias = this.perturb(this.accelBias, this.accelStep)
        this.next++
        return {sample: [stamp, ...gyro, ...accel], truth}
    }

    private perturb(v: Vec3, sigma: number): Vec3 {
        const x = v[0] + this.rng.gaussian(0.0, sigma)
        const y = v[1] + this.rng.gaussian(0.0, sigma)
        return [x, y, v[2] + this.rng.gaussian(0.0, sigma)]
    }
}
