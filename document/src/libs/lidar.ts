// python/slam/core/lidar.py의 미러 — spline trajectory 위에서 회전하는 multi-ring LiDAR. scan은 range image다. 광선마다 정수
// 하나이고, 순서는 발사 순서(column마다 모든 ring), 0은 return이 없다는 뜻이다.
import {Rng, STREAM, substream} from "./rng"
import {compose, fromDegrees} from "./se3"
import {Spline} from "./trajectory"
import {LidarConfig, Pose3} from "./trace/types"
import {World} from "./world"

// 한 scan의 return을 발사 순서로 모은 것. 점 k는 xyz[3k … 3k+2]이고, 자기가 측정된 시각의 LiDAR 좌표에 있다. 그 시각은 스텝의
// stamp에서 offset[k]초(≤ 0) 떨어져 있다.
export interface PointCloud {
    xyz: Float64Array;
    ring: Int32Array;
    offset: Float64Array;
}

// 데이터시트로 아는 센서의 기하와 시각. range image를 점으로 바꾸며 알고리즘이 함께 쓴다. tick은 스텝 사이의 시간이다.
export class Lidar {
    readonly mount: Pose3 // T_body_lidar
    readonly directions: Float64Array // 광선마다 x, y, z
    readonly offsets: Float64Array // column마다 하나

    constructor(readonly config: LidarConfig, tick: number) {
        const {rings, columns} = config
        const [low, high] = config.elevation_deg
        const gaps = Math.max(rings - 1, 1)
        const period = (config.every ?? 1) * tick
        this.mount = fromDegrees(config.mount ?? [0, 0, 0, 0, 0, 0])
        this.directions = new Float64Array(3 * rings * columns)
        this.offsets = new Float64Array(columns)
        for (let c = 0; c < columns; c++) {
            const az = -Math.PI + 2.0 * Math.PI * (c / columns)
            for (let i = 0; i < rings; i++) {
                const el = (low + i * (high - low) / gaps) * (Math.PI / 180.0)
                const direction = [Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)]
                this.directions.set(direction, 3 * (c * rings + i))
            }
            this.offsets[c] = (c + 1 - columns) / columns * period
        }
    }

    decode(cloud: ArrayLike<number>): PointCloud {
        const {rings, resolution} = this.config
        let n = 0
        for (let k = 0; k < cloud.length; k++) if (cloud[k] !== 0) n++
        const out = {xyz: new Float64Array(3 * n), ring: new Int32Array(n), offset: new Float64Array(n)}
        for (let k = 0, m = 0; k < cloud.length; k++) {
            if (cloud[k] === 0) continue
            const range = cloud[k] * resolution
            for (let j = 0; j < 3; j++) out.xyz[3 * m + j] = range * this.directions[3 * k + j]
            out.ring[m] = k % rings
            out.offset[m++] = this.offsets[Math.floor(k / rings)]
        }
        return out
    }
}

// column마다 그 시각의 pose에서 쏜다. 그래서 움직이는 동안 잰 scan은 실제 센서처럼 일그러진다. at은 scan마다 한 번씩 순서대로 불러야
// 한다. 부를 때마다 하위 스트림이 진행한다.
export class LidarSimulator {
    private readonly lidar: Lidar
    private readonly rng: Rng

    constructor(config: LidarConfig, private readonly world: World, private readonly trajectory: Spline,
                seed: number) {
        this.lidar = new Lidar(config, trajectory.tick)
        this.rng = substream(seed, STREAM.LIDAR)
    }

    // 스텝 t에서 끝나는 sweep의 range image. 없으면 undefined.
    at(t: number): number[] | undefined {
        const {config, mount, directions, offsets} = this.lidar
        if (t === 0 || t % (config.every ?? 1) !== 0) return undefined
        const stamp = this.trajectory.stamp(t)
        const counts: number[] = []
        let k = 0
        for (const offset of offsets) {
            const {r, t: [ox, oy, oz]} = compose(this.trajectory.pose(stamp + offset), mount)
            for (let i = 0; i < config.rings; i++) {
                const x = directions[k++], y = directions[k++], z = directions[k++]
                const range = this.world.cast(ox, oy, oz, r[0] * x + r[1] * y + r[2] * z,
                                              r[3] * x + r[4] * y + r[5] * z, r[6] * x + r[7] * y + r[8] * z)
                const noise = this.rng.gaussian(0.0, config.sigma_range)
                const seen = config.range_min <= range && range <= config.range_max
                counts.push(seen ? Math.max(Math.floor((range + noise) / config.resolution + 0.5), 0) : 0)
            }
        }
        return counts
    }
}
