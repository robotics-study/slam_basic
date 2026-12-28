import {Matrix} from "../../libs/leastSquares";
import {XY} from "./Field";

// 위치 covariance의 타원(기본 2σ)을 선분으로 나눈 것. covariance를 L Lᵀ로 분해해 단위 원을 옮긴다.
export function ellipse(center: XY, p: Matrix, sigmas = 2): Array<[XY, XY]> {
    const a = Math.sqrt(Math.max(p[0][0], 0))
    const b = a === 0 ? 0 : p[1][0] / a
    const c = Math.sqrt(Math.max(p[1][1] - b * b, 0))
    if (a === 0 && c === 0) return []
    const at = (k: number): XY => {
        const [u, v] = [sigmas * Math.cos(k * Math.PI / 16), sigmas * Math.sin(k * Math.PI / 16)]
        return [center[0] + a * u, center[1] + b * u + c * v]
    }
    return Array.from({length: 32}, (_, k) => [at(k), at(k + 1)])
}
