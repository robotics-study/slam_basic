// python/slam/graph_based/submap.py의 미러 — Cartographer(Hess et al., ICRA 2016)의 submap. 연속한 스캔 몇 개로 만든
// probability grid와, 스캔을 거기에 맞추는 최소제곱 문제다. 좌표계의 원점은 첫 스캔의 pose다.
import {poseVariable, priorResidual, toPose} from "../factors"
import {robotToWorld} from "../geometry"
import {GridMap, inBounds} from "../grid"
import {Matrix, optimize, Residual} from "../leastSquares"
import {cellsAlong} from "../occupancy"
import {Cell, Point, Pose} from "../trace/types"

export const P_MIN = 0.1
const P_MAX = 0.97

export const logOdds = (p: number): number => Math.log(p / (1.0 - p))

// b(t = 0)와 c(t = 1)를 지나는 Catmull-Rom spline의 값과 t에 대한 미분.
function cubic(a: number, b: number, c: number, d: number, t: number): [number, number] {
    const k3 = 0.5 * ((3.0 * (b - c) + d) - a)
    const k2 = 0.5 * (((2.0 * a - 5.0 * b) + 4.0 * c) - d)
    const k1 = 0.5 * (c - a)
    return [b + t * (k1 + t * (k2 + t * k3)), k1 + t * (2.0 * k2 + t * (3.0 * k3))]
}

export class Submap {
    scans = 0
    readonly size: number
    readonly known: Uint8Array
    readonly probability: Float64Array
    private readonly half: number
    private readonly raster: GridMap // 빔이 지나는 셀을 구할 때 쓰는 좌표 정보
    private readonly logOdds: Float64Array

    // first는 pose가 이 submap의 좌표계인 노드다.
    constructor(readonly first: number, readonly resolution: number, halfExtent: number) {
        const cells = Math.ceil(halfExtent / resolution)
        this.size = 2 * cells
        this.half = cells * resolution
        const n = this.size * this.size
        this.logOdds = new Float64Array(n)
        this.known = new Uint8Array(n)
        this.probability = new Float64Array(n).fill(P_MIN)
        this.raster = {
            name: "submap", width: this.size, height: this.size, resolution, origin: [-this.half, -this.half], occupied: [],
        }
    }

    cellOf([x, y]: Point): Cell {
        return [this.size - 1 - Math.floor((y + this.half) / this.resolution), Math.floor((x + this.half) / this.resolution)]
    }

    // 스캔 하나에서 셀은 한 번만 갱신한다. 끝점이 있는 셀은 hit, 빔이 지나기만 한 셀은 miss다.
    insert(pose: Pose, scan: Point[], hit: number, miss: number) {
        const hits = new Set<number>()
        const passed = new Set<number>()
        for (const z of scan) {
            const cells = cellsAlong(this.raster, [pose[0], pose[1]], robotToWorld(z, pose))
            cells.forEach(([r, c], i) => (i === cells.length - 1 ? hits : passed).add(r * this.size + c))
        }
        for (const k of hits) this.add(k, hit)
        for (const k of passed) if (!hits.has(k)) this.add(k, miss)
        this.scans++
    }

    private add(k: number, evidence: number) {
        const value = Math.min(logOdds(P_MAX), Math.max(logOdds(P_MIN), this.logOdds[k] + evidence))
        this.logOdds[k] = value
        this.known[k] = 1
        this.probability[k] = 1.0 - 1.0 / (1.0 + Math.exp(value))
    }

    at(row: number, col: number): number {
        return inBounds(this.raster, row, col) ? this.probability[row * this.size + col] : P_MIN
    }

    // 셀 중심 사이를 bicubic으로 보간한 M(x, y)와 x, y에 대한 미분.
    smooth(x: number, y: number): [number, number, number] {
        const u = (x + this.half) / this.resolution - 0.5
        const v = this.size - (y + this.half) / this.resolution - 0.5
        const col = Math.floor(u)
        const row = Math.floor(v)
        const rows = [row - 1, row, row + 1, row + 2].map((r) =>
            cubic(this.at(r, col - 1), this.at(r, col), this.at(r, col + 1), this.at(r, col + 2), u - col))
        const [value, dv] = cubic(rows[0][0], rows[1][0], rows[2][0], rows[3][0], v - row)
        const [du] = cubic(rows[0][1], rows[1][1], rows[2][1], rows[3][1], v - row)
        return [value, du / this.resolution, -dv / this.resolution]
    }
}

// 끝점 하나의 오차 1 − M(T h). 지도에서 그 자리가 확실한 벽이면 0이다.
const occupiedSpaceResidual = (submap: Submap, z: Point, information: Matrix): Residual => ({
    keys: [0], information,
    evaluate: ([[x, y, theta]]) => {
        const c = Math.cos(theta)
        const s = Math.sin(theta)
        const rx = c * z[0] - s * z[1]
        const ry = s * z[0] + c * z[1]
        const [m, mx, my] = submap.smooth(x + rx, y + ry)
        return {e: [1.0 - m], jacobians: [[[-mx, -my, mx * ry - my * rx]]]}
    },
})

// guess 근처에서 끝점이 submap의 벽에 놓이는 pose. 스캔으로 정할 수 없는 방향은 prior가 정한다.
export function match(submap: Submap, scan: Point[], guess: Pose, prior: Matrix, sigma: number): Pose {
    const information = [[1.0 / (sigma * sigma)]]
    const residuals = [priorResidual(0, guess, prior), ...scan.map((z) => occupiedSpaceResidual(submap, z, information))]
    return toPose(optimize([poseVariable(guess)], residuals, {maxIterations: 20, stepTolerance: 1e-4}).state[0])
}
