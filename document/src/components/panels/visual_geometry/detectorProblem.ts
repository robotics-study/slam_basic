import {eigenvalues, fastResponse, harrisResponse, localMaxima, RowCol, scaleResponse, strongest, structureTensor} from "../../../libs/algorithms/corner-detection";
import {roomCorner} from "../../../libs/algorithms/feature-matching";
import {render} from "../../../libs/render";
import {Rng} from "../../../libs/rng";
import {IDENTITY} from "../../../libs/se3";
import {CameraConfig} from "../../../libs/trace/types";

// 렌더링한 영상 하나에 세 detector를 적용한다.

export const LENS: CameraConfig =
    {width: 120, height: 90, fx: 100, fy: 100, cx: 60, cy: 45, depth_min: 0.1, depth_max: 20, sigma_pixel: 0}
export const SIGMAS = Array.from({length: 15}, (_, k) => 0.8 * 1.18 ** k)
const MARGIN = 4            // FAST가 정의되지 않는 가장자리 3픽셀과 그 이웃
const MOST = 250

export type DetectorName = "harris" | "shi_tomasi" | "fast"

export interface DetectorRequest {
    detector: DetectorName
    sigma: number           // structure tensor의 window
    k: number               // Harris
    threshold: number       // harris, shi_tomasi: 가장 큰 response에 대한 비율. fast: gray value
    noise: number
    seed: number
    picked: RowCol
}

export interface DetectorView {
    image: Float64Array
    response: Float64Array  // 화면에 쓰는 높이. Harris는 부호를 지킨 제곱근이다
    largest: number         // response의 최댓값
    corners: RowCol[]
    total: number           // 개수 제한을 걸기 전의 수
    probe: {gray: number; low: number; high: number; harris: number; fast: number; scales: number[]}
}

export function lookAt({detector, sigma, k, threshold, noise, seed, picked}: DetectorRequest): DetectorView {
    const rng = new Rng(seed)
    const scene = roomCorner(rng, false)
    const image = render(scene, LENS, {r: IDENTITY, t: [0, 0, 0]}, {gain: 1, offset: 0, sigma: noise}, rng)
    const tensor = structureTensor(image, sigma)
    const [low, high] = eigenvalues(tensor)
    const harris = harrisResponse(tensor, k)
    const fast = fastResponse(image)
    const chosen = {harris, shi_tomasi: low, fast}[detector]
    const top = chosen.data.reduce((a, b) => Math.max(a, b), 0)
    const all = localMaxima(chosen, detector === "fast" ? threshold : Math.max(threshold * top, 1e-9), MARGIN)
    const response = detector === "harris" ? chosen.data.map((x) => Math.sign(x) * Math.sqrt(Math.abs(x))) : chosen.data
    const at = picked[0] * image.cols + picked[1]
    return {
        image: image.data, response, largest: response.reduce((a, b) => Math.max(a, b), 0),
        corners: strongest(all, chosen, MOST), total: all.length,
        probe: {
            gray: image.data[at], low: low.data[at], high: high.data[at], harris: harris.data[at], fast: fast.data[at],
            scales: scaleResponse(image, ...picked, SIGMAS),
        },
    }
}
