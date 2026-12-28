// python/slam/core/ransac.py의 미러 — outlier가 섞인 데이터에 모델을 맞추는 RANSAC. 최소 표본을 뽑아 모델을 맞추고 가장 많은
// 데이터가 동의하는 것을 남긴다(Fischler & Bolles, CACM 24(6), 1981). 필요한 표본 수는 지금까지의 가장 큰 consensus
// set으로 정한다(Hartley & Zisserman, Multiple View Geometry, 2판, 4.7절). 모델이 무엇인지는 알지 못한다.
import {Rng} from "./rng"

export interface Trial {
    sample: number[];
    support: number;   // 이 표본에서 나온 가장 좋은 모델의 consensus set 크기. −1이면 모델이 없다
    best: number;      // 지금까지 가장 큰 support
    needed: number;    // best일 때 confidence에 필요한 표본 수
}

export interface RansacResult<M> {
    model: M;
    inliers: number[];
    trials: Trial[];
}

export interface RansacProblem<M> {
    count: number;
    sampleSize: number;
    // 표본을 지나는 모델들. degenerate면 비어 있고, 최소 문제의 해가 여럿이면 여럿이다.
    fit: (sample: number[]) => M[];
    error: (model: M, i: number) => number;
    threshold: number;
    confidence?: number;
    maxTrials?: number;
}

// 1 − (1 − w^s)^N ≥ confidence인 가장 작은 N. limit을 넘지 않는다.
export function requiredSamples(inlierRatio: number, sampleSize: number, confidence: number, limit: number): number {
    let good = 1.0
    for (let k = 0; k < sampleSize; k++) good *= inlierRatio
    if (good >= 1.0) return 1
    const miss = Math.log(1.0 - good)
    if (miss === 0.0) return limit
    const n = Math.log(1.0 - confidence) / miss
    return n >= limit ? limit : Math.max(1, Math.ceil(n))
}

// support가 가장 큰 첫 모델. sampleSize개 이상의 inlier를 얻은 모델이 없으면 null.
export function ransac<M>(problem: RansacProblem<M>, rng: Rng): RansacResult<M> | null {
    const {count, sampleSize, fit, error, threshold, confidence = 0.99, maxTrials = 1000} = problem
    if (!(0.0 < confidence && confidence < 1.0) || maxTrials < 1) {
        throw new Error("ransac: 0 < confidence < 1 and maxTrials >= 1 required")
    }
    if (count < sampleSize) return null
    // 부분 Fisher–Yates: 시행마다 정확히 sampleSize번 드로하고 중복이 없다. 앞 시행이 남긴 순서에서 이어도 된다.
    const order = Array.from({length: count}, (_, i) => i)
    let found: { model: M; inliers: number[] } | null = null
    const trials: Trial[] = []
    let best = sampleSize - 1, needed = maxTrials
    while (trials.length < needed) {
        for (let k = 0; k < sampleSize; k++) {
            const j = k + rng.below(count - k)
            ;[order[k], order[j]] = [order[j], order[k]]
        }
        const sample = order.slice(0, sampleSize)
        let support = -1
        for (const model of fit(sample)) {
            const inliers: number[] = []
            for (let i = 0; i < count; i++) if (error(model, i) <= threshold) inliers.push(i)
            support = Math.max(support, inliers.length)
            if (inliers.length > best) {
                best = inliers.length
                found = {model, inliers}
                needed = requiredSamples(best / count, sampleSize, confidence, maxTrials)
            }
        }
        trials.push({sample, support, best: found ? best : 0, needed})
    }
    return found && {...found, trials}
}
