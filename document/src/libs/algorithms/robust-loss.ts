// python/slam/graph_based/robust_loss.py의 미러. loop closure의 제곱 Mahalanobis 오차 χ² = eᵀΩe에서 weight를 정한다.
// 손실 ρ(χ²)의 weight는 미분 ρ'(χ²)다. threshold는 모두 χ² 단위다.

const GNC_FACTOR = 1.4 // Yang et al., RA-L 2020, Remark 5

// ρ = χ² (문턱값까지), 그 밖에서는 2√(threshold·χ²) − threshold.
export const huber = (chi2: number, threshold: number): number =>
    chi2 <= threshold ? 1.0 : Math.sqrt(threshold / chi2)

// ρ = threshold·log(1 + χ²/threshold).
export const cauchy = (chi2: number, threshold: number): number => threshold / (threshold + chi2)

// s², s = min(1, 2Φ/(Φ + χ²)) (Agarwal et al., ICRA 2013).
export function dynamicCovarianceScaling(chi2: number, threshold: number): number {
    const s = Math.min(1.0, 2.0 * threshold / (threshold + chi2))
    return s * s
}

// 더 그럴듯한 성분의 information 배율 (Olson & Agarwal, 2013). null hypothesis는 평균이 같고 information에
// nullScale을 곱한 성분이다. 3×3 information에 s를 곱하면 log det가 3 log s만큼 바뀐다.
export function maxMixture(chi2: number, nullWeight: number, nullScale: number): number {
    const inlier = chi2 - 2.0 * Math.log(1.0 - nullWeight)
    const none = nullScale * chi2 - 2.0 * Math.log(nullWeight) - 3.0 * Math.log(nullScale)
    return inlier <= none ? 1.0 : nullScale
}

// control parameter가 mu일 때 truncated least squares surrogate의 weight (Yang et al., 2020).
export function gncWeight(chi2: number, mu: number, threshold: number): number {
    if (chi2 <= mu / (mu + 1.0) * threshold) return 1.0
    if (chi2 >= (mu + 1.0) / mu * threshold) return 0.0
    return Math.sqrt(threshold / chi2 * mu * (mu + 1.0)) - mu
}

// 선형화 k번째의 weight를 내는 함수를 만든다. 첫 풀이에는 weight가 없고, mu는 그 풀이의 가장 큰 오차에서 시작해
// 등비로 커진다.
export function graduatedNonConvexity(threshold: number): (k: number, chi2: number[]) => number[] {
    let mu: number | null = null
    return (k, chi2) => {
        if (k === 0) return chi2.map(() => 1.0)
        if (k === 1) {
            const excess = 2.0 * Math.max(0.0, ...chi2) - threshold
            mu = excess > 0.0 ? threshold / excess : null // 모두 문턱값 안이면 버릴 것이 없다
        } else if (mu !== null) {
            mu *= GNC_FACTOR
        }
        const now = mu
        return chi2.map((c) => (now === null ? 1.0 : gncWeight(c, now, threshold)))
    }
}
