// python/slam/visual_geometry/corner_detection.py의 미러 — 다시 찾을 수 있는 영상 점의 detector. structure tensor의
// eigenvalue 두 개가 평평한 곳, edge, corner를 가르고(Harris & Stephens 1988, Shi & Tomasi 1994), FAST는 픽셀을 둘레의
// 픽셀 16개와 비교하며(Rosten & Drummond 2006), scale-normalized Laplacian이 scale을 고른다(Lindeberg 1998).
import {GrayImage, blank, gaussianWindow, smoothed} from "../image"

export type RowCol = [number, number]

// 픽셀 둘레 반지름 3의 원. 위에서 시계 방향으로 [row, col].
export const CIRCLE: RowCol[] = [
    [-3, 0], [-3, 1], [-2, 2], [-1, 3], [0, 3], [1, 3], [2, 2], [3, 1],
    [3, 0], [3, -1], [2, -2], [1, -3], [0, -3], [-1, -3], [-2, -2], [-3, -1],
]

// 픽셀마다 [[xx, xy], [xy, yy]]의 성분.
export interface StructureTensor {
    xx: GrayImage
    xy: GrayImage
    yy: GrayImage
}

// 열 방향(x)과 행 방향(y)의 central difference. 가장자리는 0이다.
export function gradients({rows, cols, data}: GrayImage): [GrayImage, GrayImage] {
    const gx = blank(rows, cols), gy = blank(rows, cols)
    for (let r = 0; r < rows; r++) {
        for (let c = 0; c < cols; c++) {
            const i = r * cols + c
            if (c > 0 && c + 1 < cols) gx.data[i] = 0.5 * (data[i + 1] - data[i - 1])
            if (r > 0 && r + 1 < rows) gy.data[i] = 0.5 * (data[i + cols] - data[i - cols])
        }
    }
    return [gx, gy]
}

const product = (a: GrayImage, b: GrayImage): GrayImage => ({...a, data: a.data.map((x, i) => x * b.data[i])})

// 표준편차 sigma인 Gaussian window 안에서 g gᵀ의 weighted mean.
export function structureTensor(image: GrayImage, sigma: number): StructureTensor {
    const [gx, gy] = gradients(image)
    const window = gaussianWindow(sigma)
    return {xx: smoothed(product(gx, gx), window), xy: smoothed(product(gx, gy), window), yy: smoothed(product(gy, gy), window)}
}

const perPixel = ({xx, xy, yy}: StructureTensor, f: (a: number, b: number, c: number) => number): GrayImage =>
    ({...xx, data: xx.data.map((a, i) => f(a, xy.data[i], yy.data[i]))})

const root = (a: number, b: number, c: number) => Math.sqrt((0.5 * (a - c)) * (0.5 * (a - c)) + b * b)

// 픽셀마다 작은 eigenvalue와 큰 eigenvalue.
export const eigenvalues = (tensor: StructureTensor): [GrayImage, GrayImage] => [
    perPixel(tensor, (a, b, c) => 0.5 * (a + c) - root(a, b, c)),
    perPixel(tensor, (a, b, c) => 0.5 * (a + c) + root(a, b, c)),
]

// det − k trace². corner에서 양수, edge에서 음수, 평평한 곳에서 0에 가깝다.
export const harrisResponse = (tensor: StructureTensor, k = 0.04): GrayImage =>
    perPixel(tensor, (a, b, c) => a * c - b * b - k * ((a + c) * (a + c)))

// 원 위에서 이어진 arc개 픽셀이 모두 중심보다 t 이상 밝거나 모두 t 이상 어두운 가장 큰 t. response가 threshold보다 크면
// 그 threshold의 segment test를 통과한다. 가장자리 3픽셀은 0이다.
export function fastResponse({rows, cols, data}: GrayImage, arc = 9): GrayImage {
    const out = blank(rows, cols)
    const offsets = CIRCLE.map(([r, c]) => r * cols + c)
    const diff = new Float64Array(16)
    for (let r = 3; r + 3 < rows; r++) {
        for (let c = 3; c + 3 < cols; c++) {
            const at = r * cols + c
            for (let k = 0; k < 16; k++) diff[k] = data[at + offsets[k]] - data[at]
            let best = 0.0
            for (let start = 0; start < 16; start++) {
                let brighter = Infinity, darker = Infinity
                for (let k = 0; k < arc; k++) {
                    const d = diff[(start + k) % 16]
                    if (d < brighter) brighter = d
                    if (-d < darker) darker = -d
                }
                best = Math.max(best, brighter, darker)
            }
            out.data[at] = best
        }
    }
    return out
}

// threshold보다 크고 이웃 여덟 개보다 작지 않은 픽셀 (행 우선). 이웃과 값이 같으면 먼저 나온 픽셀을 남긴다. margin ≥ 1개의
// 가장자리 픽셀은 뺀다.
export function localMaxima({rows, cols, data}: GrayImage, threshold: number, margin = 1): RowCol[] {
    const out: RowCol[] = []
    for (let r = margin; r < rows - margin; r++) {
        for (let c = margin; c < cols - margin; c++) {
            const at = r * cols + c
            const x = data[at]
            if (!(x > threshold)) continue
            const before = [at - cols - 1, at - cols, at - cols + 1, at - 1]
            const after = [at + 1, at + cols - 1, at + cols, at + cols + 1]
            if (before.every((i) => x > data[i]) && after.every((i) => x >= data[i])) out.push([r, c])
        }
    }
    return out
}

// response가 큰 순서로 count개. 값이 같으면 먼저 나온 점이 앞이다.
export function strongest(points: RowCol[], {cols, data}: GrayImage, count: number): RowCol[] {
    return [...points].sort(([r1, c1], [r2, c2]) => data[r2 * cols + c2] - data[r1 * cols + c1]).slice(0, count)
}

// 표준편차 sigma로 smoothing한 영상의 Laplacian에 sigma²을 곱한 값. sigma에 대한 극값이 그곳 구조의 scale이다.
// (row, col)은 가장자리가 아니어야 한다.
export function scaleResponse(image: GrayImage, row: number, col: number, sigmas: number[]): number[] {
    return sigmas.map((sigma) => {
        const {cols, data} = smoothed(image, gaussianWindow(sigma))
        const at = row * cols + col
        const around = (data[at - 1] + data[at + 1]) + (data[at - cols] + data[at + cols])
        return sigma * sigma * (around - 4.0 * data[at])
    })
}
