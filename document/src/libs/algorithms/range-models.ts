// python/slam/foundations/range_models.py의 미러. 알려진 지도에서 range 스캔의 measurement model이다.
// beam model은 raycast가 예측한 거리를 중심으로 네 부분을 섞은 분포이고 EM으로 parameter를 구한다(Probabilistic Robotics
// 6장). likelihood field는 끝점에서 가장 가까운 장애물까지의 거리를 표에서 읽는다. 표는 Felzenszwalb & Huttenlocher (2012)의
// distance transform이다. scan correlation은 스캔이 관측한 셀에서 스캔과 지도의 상관계수다. echo가 없는 빔의 거리는 rMax다.
import {GridMap, inBounds, occupiedAt, worldToCell} from "../grid";
import {Rng} from "../rng";
import {raycast} from "../sim";
import {normalCdf} from "../stats";
import {Pose} from "../trace/types";

export type Scan = Array<[bearing: number, range: number]>

// EM은 한 성분에 배정된 측정값으로 나눈다. 측정값 하나를 혼자 설명하는 성분이 생기면 sigma가 0으로, likelihood가 무한대로 간다.
const SIGMA_MIN = 1e-3
const RATE_MIN = 1e-6
const RATE_MAX = 1e3

// --- beam model ---

export interface BeamModel {
    hit: number
    short: number
    maximum: number
    random: number
    sigma: number   // 올바른 측정값의 표준편차 (m)
    rate: number    // 예상하지 못한 장애물의 비율 (1/m)
    rMax: number
}

// p(r | expected)의 네 부분. rMax에는 point mass가 있어서 그 값은 확률이고, 그 아래에서는 density (1/m)다.
export function beamComponents(r: number, expected: number, m: BeamModel): number[] {
    if (r >= m.rMax) return [0.0, 0.0, m.maximum, 0.0]
    const z = (r - expected) / m.sigma
    const inside = normalCdf((m.rMax - expected) / m.sigma) - normalCdf(-expected / m.sigma)
    const hit = Math.exp(-0.5 * z * z) / (Math.sqrt(2.0 * Math.PI) * m.sigma * inside)
    const short = r < expected ? m.rate * Math.exp(-m.rate * r) / -Math.expm1(-m.rate * expected) : 0.0
    return [m.hit * hit, m.short * short, 0.0, m.random / m.rMax]
}

export function beamDensity(r: number, expected: number, m: BeamModel): number {
    const [a, b, c, d] = beamComponents(r, expected, m)
    return a + b + c + d
}

export function sampleRange(expected: number, m: BeamModel, rng: Rng): number {
    const u = rng.uniform01()
    if (u < m.hit) {
        for (; ;) {
            const r = rng.gaussian(expected, m.sigma)
            if (r >= 0.0 && r < m.rMax) return r
        }
    }
    if (u < m.hit + m.short) return -Math.log(1.0 + rng.uniform01() * Math.expm1(-m.rate * expected)) / m.rate
    if (u < m.hit + m.short + m.maximum) return m.rMax
    return m.rMax * rng.uniform01()
}

export interface Fit {
    model: BeamModel
    logLikelihood: number
}

// 잘린 지수분포의 가중 log-likelihood를 최대로 하는 rate. 도함수는 rate에 대해 단조 감소한다.
function fitRate(readings: Scan, weights: number[]): number {
    let lo = RATE_MIN, hi = RATE_MAX
    for (let step = 0; step < 60; step++) {
        const rate = Math.sqrt(lo * hi)
        let slope = 0.0
        readings.forEach(([r, e], i) => {
            // rate·e가 크면 expm1이 넘치고 그 항은 0이다.
            if (weights[i] > 0.0) slope += weights[i] * (1.0 / rate - r - (rate * e < 700.0 ? e / Math.expm1(rate * e) : 0.0))
        })
        if (slope > 0.0) lo = rate
        else hi = rate
    }
    return Math.sqrt(lo * hi)
}

// (측정값, 예상값) 쌍에 대한 EM. 처음 값과 모든 반복의 결과를 돌려준다.
export function fitBeamModel(readings: Array<[number, number]>, start: BeamModel, iterations: number): Fit[] {
    const history: Fit[] = []
    let model = start
    for (let k = 0; k <= iterations; k++) {
        let logLikelihood = 0.0
        const shares = readings.map(([r, e]) => {
            const parts = beamComponents(r, e, model)
            const total = parts[0] + parts[1] + parts[2] + parts[3]
            if (total <= 0.0) throw new RangeError(`reading ${r} at expected range ${e} has zero density`)
            logLikelihood += Math.log(total)
            return parts.map((part) => part / total)
        })
        history.push({model, logLikelihood})
        const sums = [0, 1, 2, 3].map((i) => shares.reduce((sum, row) => sum + row[i], 0.0))
        let {sigma, rate} = model
        if (sums[0] > 0.0) {
            const square = readings.reduce((sum, [r, e], i) => sum + shares[i][0] * (r - e) * (r - e), 0.0)
            sigma = Math.max(Math.sqrt(square / sums[0]), SIGMA_MIN)
        }
        if (sums[1] > 0.0) rate = fitRate(readings, shares.map((row) => row[1]))
        const [hit, short, maximum, random] = sums.map((s) => s / readings.length)
        model = {hit, short, maximum, random, sigma, rate, rMax: model.rMax}
    }
    return history
}

export const expectedRange = (grid: GridMap, pose: Pose, bearing: number, rMax: number): number =>
    raycast(grid, pose[0], pose[1], pose[2] + bearing, rMax) ?? rMax

export function beamLogLikelihood(grid: GridMap, pose: Pose, scan: Scan, m: BeamModel): number {
    let total = 0.0
    for (const [bearing, r] of scan) total += Math.log(beamDensity(r, expectedRange(grid, pose, bearing, m.rMax), m))
    return total
}

// --- likelihood field ---

export interface FieldModel {
    hit: number
    random: number
    sigma: number
    rMax: number
}

// 모든 p에서 min_q (p − q)² + f(q). 포물선들의 lower envelope로 구한다.
function squaredDistances(f: number[]): number[] {
    const parabolas: number[] = []
    const starts: number[] = []
    f.forEach((height, q) => {
        if (height === Infinity) return
        let start = -Infinity
        while (parabolas.length > 0) {
            const v = parabolas[parabolas.length - 1]
            start = ((height + q * q) - (f[v] + v * v)) / (2.0 * (q - v))
            if (start > starts[starts.length - 1]) break
            parabolas.pop()
            starts.pop()
        }
        parabolas.push(q)
        starts.push(start)
    })
    if (parabolas.length === 0) return f.map(() => Infinity)
    let k = 0
    return f.map((_, p) => {
        while (k + 1 < starts.length && starts[k + 1] < p) k++
        const v = parabolas[k]
        return (p - v) * (p - v) + f[v]
    })
}

// 각 셀의 중심에서 가장 가까운 occupied cell의 중심까지의 거리 (m).
export function distanceField(grid: GridMap): number[][] {
    const cols = Array.from({length: grid.width}, (_, c) => c)
    const rows = Array.from({length: grid.height}, (_, r) =>
        squaredDistances(cols.map((c) => occupiedAt(grid, r, c) ? 0.0 : Infinity)))
    const columns = cols.map((c) => squaredDistances(rows.map((row) => row[c])))
    return rows.map((row, r) => row.map((_, c) => grid.resolution * Math.sqrt(columns[c][r])))
}

// 한 점에서 가장 가까운 장애물 표면까지의 거리 (m). 연속이 되도록 둘레의 네 셀 중심 사이를 bilinear로 보간한다. occupied
// cell의 중심과 표면은 셀의 절반만큼 떨어져 있다. 지도 밖의 점은 경계의 값을 쓴다.
export function distanceAt(grid: GridMap, field: number[][], x: number, y: number): number {
    const [ox, oy] = grid.origin
    const col = Math.min(Math.max((x - ox) / grid.resolution - 0.5, 0.0), grid.width - 1.0)
    const row = Math.min(Math.max(grid.height - 0.5 - (y - oy) / grid.resolution, 0.0), grid.height - 1.0)
    const c = Math.min(Math.floor(col), grid.width - 2), r = Math.min(Math.floor(row), grid.height - 2)
    const s = col - c, t = row - r
    const top = (1.0 - s) * field[r][c] + s * field[r][c + 1]
    const bottom = (1.0 - s) * field[r + 1][c] + s * field[r + 1][c + 1]
    return Math.max((1.0 - t) * top + t * bottom - 0.5 * grid.resolution, 0.0)
}

export function fieldLogLikelihood(grid: GridMap, field: number[][], pose: Pose, scan: Scan, m: FieldModel): number {
    let total = 0.0
    for (const [bearing, r] of scan) {
        if (r >= m.rMax) continue
        const phi = pose[2] + bearing
        const z = distanceAt(grid, field, pose[0] + r * Math.cos(phi), pose[1] + r * Math.sin(phi)) / m.sigma
        const hit = Math.exp(-0.5 * z * z) / (Math.sqrt(2.0 * Math.PI) * m.sigma)
        total += Math.log(m.hit * hit + m.random / m.rMax)
    }
    return total
}

// --- scan correlation ---

// 스캔을 pose에서 grid에 그린 것과 지도의 상관계수. 스캔이 관측한 셀만 비교하고, 한쪽이 상수이면 0이다.
export function scanCorrelation(grid: GridMap, pose: Pose, scan: Scan, rMax: number): number {
    const seen = new Int8Array(grid.width * grid.height).fill(-1)
    const half = 0.5 * grid.resolution
    const mark = (x: number, y: number, value: number) => {
        const [r, c] = worldToCell(grid, [x, y])
        if (inBounds(grid, r, c)) seen[r * grid.width + c] = Math.max(seen[r * grid.width + c], value)
    }
    for (const [bearing, reading] of scan) {
        const phi = pose[2] + bearing
        const cos = Math.cos(phi), sin = Math.sin(phi)
        const count = Math.trunc(reading / half)
        for (let k = 0; k < count; k++) mark(pose[0] + k * half * cos, pose[1] + k * half * sin, 0)
        // echo는 표면에 있으므로 셀의 절반만큼 더 가면 장애물 안이다.
        if (reading < rMax) mark(pose[0] + (reading + half) * cos, pose[1] + (reading + half) * sin, 1)
    }
    let n = 0, inMap = 0, inScan = 0, both = 0
    seen.forEach((value, i) => {
        if (value < 0) return
        n += 1
        inScan += value
        if (grid.occupied[i]) {
            inMap += 1
            both += value
        }
    })
    // 0과 1만 갖는 두 변수의 공분산과 분산에 n²을 곱한 정수라 반올림이 없다.
    const spread = (inMap * (n - inMap)) * (inScan * (n - inScan))
    return spread === 0 ? 0.0 : (n * both - inMap * inScan) / Math.sqrt(spread)
}
