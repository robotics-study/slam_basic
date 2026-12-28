// python/slam/core/particles.py의 미러 — particle filter들이 함께 쓰는 연산. 합은 모두 particle 오름차순이다.
import {wrap} from "./geometry"
import {Pose} from "./trace/types"

// N_eff = 1/Σw². weight가 모두 같으면 M, 한 particle에 몰리면 1이다.
export function effectiveSampleSize(weights: number[]): number {
    let square = 0.0
    for (const w of weights) square += w * w
    return 1.0 / square
}

// systematic resampling. 새 particle마다 조상의 번호를 돌려준다. uniform 하나가 유일한 난수다.
export function systematic(weights: number[], uniform: number): number[] {
    const m = weights.length, invM = 1.0 / m
    let u = uniform * invM
    let c = weights[0], i = 0
    const ancestors: number[] = []
    for (let k = 0; k < m; k++) {
        while (i < m - 1 && u > c) {
            i += 1
            c += weights[i]
        }
        ancestors.push(i)
        u += invM
    }
    return ancestors
}

// weight로 평균한 pose(heading은 circular mean)와 표준편차
export function poseStatistics(poses: Pose[], weights: number[]): {pose: Pose; cov: [number, number, number]} {
    let x = 0.0, y = 0.0, sSin = 0.0, sCos = 0.0
    poses.forEach((p, i) => {
        x += weights[i] * p[0]
        y += weights[i] * p[1]
        sSin += weights[i] * Math.sin(p[2])
        sCos += weights[i] * Math.cos(p[2])
    })
    const theta = Math.atan2(sSin, sCos)
    let varX = 0.0, varY = 0.0, varT = 0.0
    poses.forEach((p, i) => {
        const dx = p[0] - x, dy = p[1] - y, dt = wrap(p[2] - theta)
        varX += weights[i] * (dx * dx)
        varY += weights[i] * (dy * dy)
        varT += weights[i] * (dt * dt)
    })
    return {pose: [x, y, theta], cov: [Math.sqrt(varX), Math.sqrt(varY), Math.sqrt(varT)]}
}
