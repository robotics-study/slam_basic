// python/slam/features/data_association.py의 미러. 알려진 landmark map에서, id가 없는 관측이 어느 landmark의 것인지 정한다.
// compatible은 관측마다 gate를 통과한 landmark를 고르고, nearestNeighbor는 그중 가장 가까운 것을 관측마다 따로 택한다.
// jointCompatibility는 함께 compatible한 가장 큰 짝의 집합을 branch and bound로 찾는다(JCBB. Neira & Tardós, T-RA 2001).
import {Matrix, solveLower, Vector} from "../leastSquares";
import {correct, Innovation, innovation, PoseEstimate, propagate} from "../poseGaussian";
import {chi2Quantile} from "../stats";
import {Detection, Point, Twist} from "../trace/types";

export const UNPAIRED = -1

export type Method = "nearest" | "joint" | "given"

// 여러 짝의 innovation을 쌓은 것. S = H P Hᵀ + R = L Lᵀ, w = L⁻¹ y로 두면 joint distance가 |w|²이다. 짝을 더하면 두 행이
// 늘고 앞의 행은 그대로다.
export interface Stack {
    h: Matrix
    low: Matrix
    w: Vector
    distance: number
}

const EMPTY: Stack = {h: [], low: [], w: [], distance: 0.0}

// 짝 하나를 더한다. distance는 줄지 않는다.
export function stacked(stack: Stack, one: Innovation, covariance: Matrix, r: Vector): Stack {
    const h = [...stack.h], low = [...stack.low], w = [...stack.w]
    let distance = stack.distance
    for (let i = 0; i < 2; i++) {
        const row = one.h[i]
        const ph = [0.0, 0.0, 0.0]
        for (let a = 0; a < 3; a++)
            for (let b = 0; b < 3; b++) ph[a] += covariance[a][b] * row[b]
        const times = (v: Vector) => v[0] * ph[0] + v[1] * ph[1] + v[2] * ph[2]
        const left = solveLower(low, h.map(times))
        let pivot = times(row) + r[i]
        let rest = one.y[i]
        left.forEach((v, a) => {
            pivot -= v * v
            rest -= v * w[a]
        })
        const root = Math.sqrt(pivot)   // 이 행의 조건부 분산이므로 r[i]보다 작아지지 않는다
        h.push(row)
        low.push([...left, root])
        w.push(rest / root)
        distance += w[w.length - 1] * w[w.length - 1]
    }
    return {h, low, w, distance}
}

export interface Candidate {
    landmark: number
    innovation: Innovation
    distance: number
}

// 관측 하나의 gate 안에 있는 landmark. 가까운 것부터.
export function compatible(predicted: PoseEstimate, landmarks: Point[], z: Detection, r: Vector,
                           confidence: number): Candidate[] {
    const gate = chi2Quantile(confidence, 2)
    return landmarks.map((landmark, k): Candidate => {
        const one = innovation(predicted.pose, landmark, z.range, z.bearing)
        return {landmark: k, innovation: one, distance: stacked(EMPTY, one, predicted.covariance, r).distance}
    }).filter((c) => c.distance <= gate).sort((a, b) => a.distance - b.distance || a.landmark - b.landmark)
}

export const nearestNeighbor = (options: Candidate[][]): number[] =>
    options.map((found) => found.length > 0 ? found[0].landmark : UNPAIRED)

export interface Search {
    pairs: number[]     // 관측마다 landmark의 번호 또는 UNPAIRED
    distance: number
    nodes: number       // 탐색이 살펴본 가설의 수
}

export function jointCompatibility(options: Candidate[][], covariance: Matrix, r: Vector, confidence: number): Search {
    const n = options.length
    const gates = [0.0, ...options.map((_, k) => chi2Quantile(confidence, 2 * (k + 1)))]
    const best: Search = {pairs: options.map(() => UNPAIRED), distance: 0.0, nodes: 0}
    let bestSize = 0
    // 앞으로 짝이 reachable개까지 될 수 있는 가지가 지금의 최선을 바꿀 수 있는가. distance는 가지를 따라 커지기만 하므로 크기가
    // 같으면 지금 distance가 더 작아야 한다.
    const promising = (reachable: number, distance: number) =>
        reachable > bestSize || (reachable === bestSize && distance < best.distance)

    const search = (i: number, pairs: number[], size: number, stack: Stack) => {
        best.nodes++
        if (i === n) {
            if (promising(size, stack.distance)) {
                best.pairs = pairs
                best.distance = stack.distance
                bestSize = size
            }
            return
        }
        for (const option of options[i]) {
            if (pairs.includes(option.landmark)) continue
            const grown = stacked(stack, option.innovation, covariance, r)
            if (grown.distance <= gates[size + 1] && promising(size + n - i, grown.distance))
                search(i + 1, [...pairs, option.landmark], size + 1, grown)
        }
        if (promising(size + n - i - 1, stack.distance)) search(i + 1, [...pairs, UNPAIRED], size, stack)
    }
    search(0, [], 0, EMPTY)
    return best
}

// 한 스텝의 입력. ids는 정답이고 method가 "given"일 때만 읽는다.
export interface Frame {
    odom: Twist | null
    detections: Detection[]
    ids: number[]
}

export interface Tracked {
    predicted: PoseEstimate
    estimate: PoseEstimate
    pairs: number[]
}

// 스텝마다 method로 association을 정하는 EKF localization.
export function localize(frames: Frame[], landmarks: Point[], start: PoseEstimate, q: Matrix, r: Vector,
                         method: Method, confidence: number): Tracked[] {
    let estimate = start
    return frames.map(({odom, detections, ids}) => {
        const predicted = odom ? propagate(estimate, odom, q) : estimate
        const options = detections.map((z) => compatible(predicted, landmarks, z, r, confidence))
        const pairs = method === "given" ? ids
            : method === "nearest" ? nearestNeighbor(options)
                : jointCompatibility(options, predicted.covariance, r, confidence).pairs
        const seen = detections.flatMap((z, i) =>
            pairs[i] === UNPAIRED ? [] : [innovation(predicted.pose, landmarks[pairs[i]], z.range, z.bearing)])
        estimate = correct(predicted, seen, r)
        return {predicted, estimate, pairs}
    })
}
