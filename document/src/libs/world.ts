// python/slam/core/world.py의 미러 — 평면, 상자, 기둥으로 된 정적 3D world. 광선이 처음 맞는 표면까지의 거리를 구한다.
// LiDAR가 광선을 수십만 개 쏘므로 광선을 숫자 여섯 개로 받아 배열을 만들지 않는다.
import {Box3Config, PlaneConfig, PoleConfig, Vec3, WorldConfig} from "./trace/types"

// 표면과 나란한 광선은 0으로 나누게 된다. 그때 생기는 무한대나 NaN은 cast의 비교를 통과하지 못하므로 맞지 않은 것이 된다.

function planeRange({normal: [nx, ny, nz], offset}: PlaneConfig,
                    ox: number, oy: number, oz: number, dx: number, dy: number, dz: number): number {
    const along = nx * dx + ny * dy + nz * dz
    return (offset - (nx * ox + ny * oy + nz * oz)) / along
}

function boxRange({min, max}: Box3Config,
                  ox: number, oy: number, oz: number, dx: number, dy: number, dz: number): number {
    let near = -Infinity
    let far = Infinity
    for (let k = 0; k < 3; k++) {
        const o = k === 0 ? ox : k === 1 ? oy : oz
        const d = k === 0 ? dx : k === 1 ? dy : dz
        if (d === 0.0) {
            if (o < min[k] || o > max[k]) return Infinity
            continue
        }
        const a = (min[k] - o) / d
        const b = (max[k] - o) / d
        const enter = a < b ? a : b
        const leave = a < b ? b : a
        if (enter > near) near = enter
        if (leave < far) far = leave
    }
    return near <= far ? near : Infinity
}

function poleRange(pole: PoleConfig,
                   ox: number, oy: number, oz: number, dx: number, dy: number, dz: number): number {
    const x = ox - pole.x
    const y = oy - pole.y
    const a = dx * dx + dy * dy
    const b = x * dx + y * dy
    const q = x * x + y * y - pole.radius * pole.radius
    const r = (-b - Math.sqrt(b * b - a * q)) / a
    const z = oz + r * dz
    return pole.z_min <= z && z <= pole.z_max ? r : Infinity
}

export class World {
    private readonly planes: PlaneConfig[]
    private readonly boxes: Box3Config[]
    private readonly poles: PoleConfig[]

    constructor({planes, boxes, poles}: WorldConfig) {
        this.planes = planes ?? []
        this.boxes = boxes ?? []
        this.poles = poles ?? []
    }

    // 원점 o에서 단위 방향 d로 가장 가까운 표면까지의 거리. 없으면 Infinity.
    cast(ox: number, oy: number, oz: number, dx: number, dy: number, dz: number): number {
        let nearest = Infinity
        for (const plane of this.planes) {
            const r = planeRange(plane, ox, oy, oz, dx, dy, dz)
            if (r > 0.0 && r < nearest) nearest = r
        }
        for (const box of this.boxes) {
            const r = boxRange(box, ox, oy, oz, dx, dy, dz)
            if (r > 0.0 && r < nearest) nearest = r
        }
        for (const pole of this.poles) {
            const r = poleRange(pole, ox, oy, oz, dx, dy, dz)
            if (r > 0.0 && r < nearest) nearest = r
        }
        return nearest
    }

    // 눈과 점 사이에 표면이 있는가.
    blocked(eye: Vec3, point: Vec3): boolean {
        const dx = point[0] - eye[0], dy = point[1] - eye[1], dz = point[2] - eye[2]
        const dist = Math.sqrt(dx * dx + dy * dy + dz * dz)
        return this.cast(eye[0], eye[1], eye[2], dx / dist, dy / dist, dz / dist) < dist
    }
}
