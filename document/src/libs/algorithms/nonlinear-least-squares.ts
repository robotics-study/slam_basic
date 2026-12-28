// python/slam/foundations/nonlinear_least_squares.py의 미러. 위치를 아는 landmark들의 방향으로 로봇의
// 위치를 구하는 예제다. heading은 안다고 두어 방향이 world frame의 각도로 주어진다.
import {wrap} from "../geometry";
import {Options, Residual, Result, optimize} from "../leastSquares";
import {Point} from "../trace/types";

export function bearingResidual(landmark: Point, z: number, sigma: number): Residual {
    return {
        keys: [0],
        information: [[1.0 / (sigma * sigma)]],
        evaluate: ([x]) => {
            const dx = landmark[0] - x[0]
            const dy = landmark[1] - x[1]
            const q = dx * dx + dy * dy
            // landmark 위에서는 방향이 정의되지 않는다. 0 행을 두어 스텝을 나머지 측정에 맡긴다.
            const jacobian = q === 0.0 ? [[0.0, 0.0]] : [[-(dy / q), dx / q]]
            return {e: [wrap(z - Math.atan2(dy, dx))], jacobians: [jacobian]}
        },
    }
}

// 한 위치에서의 F. 반복이 내려가는 곡면이다.
export function bearingCost(position: Point, landmarks: Point[], bearings: number[], sigma: number): number {
    let total = 0.0
    landmarks.forEach((l, i) => {
        const e = wrap(bearings[i] - Math.atan2(l[1] - position[1], l[0] - position[0]))
        total += e * e / (sigma * sigma)
    })
    return total
}

export function localizeFromBearings(landmarks: Point[], bearings: number[], sigma: number, start: Point,
                                     options: Partial<Options> = {}): Result {
    const residuals = landmarks.map((l, i) => bearingResidual(l, bearings[i], sigma))
    return optimize([{value: [start[0], start[1]], dim: 2}], residuals, options)
}
