// python/slam/core/image.py의 미러 — 작은 grayscale 영상의 smoothing, sampling, pyramid.
// 값은 0 … 255이고, 픽셀 (r, c)의 중심은 영상 좌표 u = c + 0.5, v = r + 0.5다. filter의 weight가 정수이고 픽셀이 byte라
// 합이 정확하므로 언어마다 비트까지 같다.

export interface GrayImage {
    rows: number
    cols: number
    data: Float64Array      // 행 우선
}

// 정수 weight의 해상도.
const UNIT = 1024.0

export const blank = (rows: number, cols: number, value = 0.0): GrayImage =>
    ({rows, cols, data: new Float64Array(rows * cols).fill(value)})

// 중심에서 거리 0 … r에 있는 정수 weight. r = ⌈3σ⌉이고, 반올림을 빼면 Gaussian에 비례한다.
export function gaussianWindow(sigma: number): number[] {
    if (sigma <= 0.0) return [1]
    return Array.from({length: Math.ceil(3.0 * sigma) + 1},
        (_, k) => Math.floor(UNIT * Math.exp(-(k * k) / (2.0 * sigma * sigma)) + 0.5))
}

function along({rows, cols, data}: GrayImage, window: number[], horizontal: boolean): GrayImage {
    const out = blank(rows, cols)
    const last = (horizontal ? cols : rows) - 1
    const stride = horizontal ? 1 : cols
    for (let r = 0; r < rows; r++) {
        for (let c = 0; c < cols; c++) {
            const at = horizontal ? c : r
            const start = horizontal ? r * cols : c
            let sum = window[0] * data[r * cols + c]
            for (let k = 1; k < window.length; k++) {
                sum += window[k] * (data[start + stride * Math.max(at - k, 0)] + data[start + stride * Math.min(at + k, last)])
            }
            out.data[r * cols + c] = sum
        }
    }
    return out
}

// window 안의 weighted mean. 영상 밖은 가장자리의 값이 이어진다.
export function smoothed(image: GrayImage, window: number[]): GrayImage {
    const total = window.reduce((sum, w, k) => sum + (k === 0 ? w : 2 * w), 0)
    const out = along(along(image, window, true), window, false)
    for (let i = 0; i < out.data.length; i++) out.data[i] /= total * total
    return out
}

// 0 … 255의 가장 가까운 정수.
export const toByte = (value: number): number => Math.min(255.0, Math.max(0.0, Math.floor(value + 0.5)))

// 영상 좌표 (u, v)의 값. 가장자리 픽셀의 중심 밖에서는 상수다.
export function bilinear({rows, cols, data}: GrayImage, u: number, v: number): number {
    const x = Math.min(Math.max(u - 0.5, 0.0), cols - 1)
    const y = Math.min(Math.max(v - 0.5, 0.0), rows - 1)
    const c = Math.floor(x), r = Math.floor(y)
    const c1 = Math.min(c + 1, cols - 1), r1 = Math.min(r + 1, rows - 1)
    const a = x - c, b = y - r
    const top = data[r * cols + c] + a * (data[r * cols + c1] - data[r * cols + c])
    const low = data[r1 * cols + c] + a * (data[r1 * cols + c1] - data[r1 * cols + c])
    return top + b * (low - top)
}

// 더 작은 영상의 픽셀 중심에서 읽은 byte 영상.
export function resized(image: GrayImage, width: number, height: number): GrayImage {
    const out = blank(height, width)
    const toU = image.cols / width, toV = image.rows / height
    for (let r = 0; r < height; r++) {
        for (let c = 0; c < width; c++) out.data[r * width + c] = toByte(bilinear(image, (c + 0.5) * toU, (r + 0.5) * toV))
    }
    return out
}

// 0단계는 영상 그대로이고, 다음 단계마다 scale배씩 작아진다.
export function pyramid(image: GrayImage, levels: number, scale: number): GrayImage[] {
    const out = [image]
    let factor = 1.0
    for (let level = 1; level < levels; level++) {
        factor *= scale
        out.push(resized(out[level - 1], Math.floor(image.cols / factor + 0.5), Math.floor(image.rows / factor + 0.5)))
    }
    return out
}
