import {useMemo, useState} from "react";
import LineChart, {Series} from "../LineChart";
import Space, {frustum, SpaceItems} from "../../3d/Space";
import {Ground} from "../../3d/Field";
import {
    depthInterval, depthStd, inverseDepthStd, parallax, pointCovariance, triangulate,
} from "../../../libs/algorithms/triangulation";
import {cameraPose, project} from "../../../libs/camera";
import {cholesky} from "../../../libs/leastSquares";
import {Rng} from "../../../libs/rng";
import {actInverse, fromDegrees} from "../../../libs/se3";
import {PALETTES} from "../../../libs/trace/timeline";
import {CameraConfig, Pose3, Vec3} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "../foundations/controls";
import {normalizedOf} from "./scene";

// 나란한 두 카메라로 점을 triangulate하기를 noise만 바꾸어 되풀이한다. 추정점의 구름을 1차 covariance와 견주고, 깊이의 분포를
// depth의 Gaussian과 inverse depth의 Gaussian으로 각각 나타낸다.

const CAMERA: CameraConfig = {
    width: 640, height: 480, fx: 420, fy: 420, cx: 320, cy: 240, depth_min: 0.1, depth_max: 100, sigma_pixel: 0,
}
const GROUND: Ground = {width: 64, height: 24, resolution: 0.25, origin: [-1, -3]}
const EYE: Vec3 = [-5, -13, 9]
const TARGET: Vec3 = [5.6, 0, 0.3]
const HEIGHT = 1
const SAMPLES = 600
const END = 15              // 바닥의 먼 끝. 이보다 먼 추정점은 그리지 않는다(m)
const BINS = 40
// 옆 방향의 오차는 mm 단위라 그대로 그리면 보이지 않는다. 구름과 타원체의 옆 방향만 함께 늘인다.
const SPREAD = 20

const eye = (y: number): Pose3 => cameraPose(fromDegrees([0, y, HEIGHT, 0, 0, 0]), CAMERA)
const gauss = (x: number, mean: number, std: number) => Math.exp(-0.5 * ((x - mean) / std) ** 2) / (std * Math.sqrt(2 * Math.PI))

const quantile = (sorted: number[], share: number): number => sorted[Math.min(sorted.length - 1, Math.floor(share * sorted.length))]

const TriangulationDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [baseline, setBaseline] = useState(0.2)
    const [depth, setDepth] = useState(6)
    const [sigma, setSigma] = useState(0.5)
    const [seed, setSeed] = useState(1)

    const run = useMemo(() => {
        const cameras = [eye(baseline / 2), eye(-baseline / 2)]
        const point: Vec3 = [depth, 0, HEIGHT]
        const pixels = cameras.map((c) => project(CAMERA, actInverse(c, point)))
        const rng = new Rng(seed)
        const cloud = Array.from({length: SAMPLES}, () => triangulate(cameras, pixels.map(([u, v]) => {
            const noisy = u + rng.gaussian(0, sigma)
            return normalizedOf(CAMERA, [noisy, v + rng.gaussian(0, sigma)])
        })))
        // 광선이 카메라 뒤에서 만나거나 평행하면 점이 무한히 먼 곳보다 더 멀리 있다고 나온 것이다.
        const depths = cloud.map((x) => x && x[0] > 0 ? x[0] : Infinity).sort((a, b) => a - b)
        return {cameras, point, cloud, depths, covariance: pointCovariance(cameras, CAMERA, sigma, point)}
    }, [baseline, depth, sigma, seed])

    const items = useMemo<SpaceItems>(() => {
        const {cameras, point, cloud, covariance} = run
        const factor = covariance && cholesky(covariance)
        const widened = ([x, y, z]: Vec3): Vec3 => [x, SPREAD * y, HEIGHT + SPREAD * (z - HEIGHT)]
        return {
            rays: {kind: "lines", pairs: cameras.map((c) => [c.t, point]), width: 0.02, color: palette.mark},
            stem: {kind: "lines", pairs: [[[point[0], point[1], 0], point]], width: 0.015, color: palette.mark, opacity: 0.6},
            cameras: {kind: "lines", pairs: cameras.flatMap((c) => frustum(c, CAMERA, 0.6)), width: 0.03, color: palette.gt},
            cloud: {kind: "points", points: cloud.filter((x): x is Vec3 => x !== null && x[0] > 0 && x[0] < END).map(widened), radius: 0.03, color: palette.particle, opacity: 0.8},
            covariance: factor && {kind: "ellipsoid", center: point, factor: factor.map((row, r) => row.map((x) => r === 0 ? x : SPREAD * x)), sigmas: 2, color: palette.wrong, opacity: 0.35},
            point: {kind: "points", points: [point], radius: 0.07, color: palette.gt},
        }
    }, [run, palette])

    const std = depthStd(depth, baseline, CAMERA.fx, sigma)
    const rho = 1 / depth
    const rhoStd = inverseDepthStd(baseline, CAMERA.fx, sigma)
    const [near, far] = depthInterval(rho, rhoStd, 2)
    const shown = {low: Math.max(0, Math.min(depth - 3.5 * std, 0.8 * near)), high: Math.min(3 * depth, Math.max(depth + 3.5 * std, Math.min(far, 1e6) * 1.15))}
    const width = (shown.high - shown.low) / BINS
    const histogram = Array.from({length: BINS}, (_, k): [number, number] => {
        const from = shown.low + k * width
        return [from + width / 2, run.depths.filter((z) => z >= from && z < from + width).length / (SAMPLES * width)]
    })
    const curve = (f: (z: number) => number): Array<[number, number]> =>
        Array.from({length: 161}, (_, k) => shown.low + (shown.high - shown.low) * k / 160).filter((z) => z > 0).map((z) => [z, f(z)])
    const density: Series[] = [
        {color: palette.particle, points: histogram, dots: true},
        {color: palette.wrong, points: curve((z) => gauss(z, depth, std))},
        {color: palette.est, points: curve((z) => gauss(1 / z, rho, rhoStd) / (z * z))},
    ]
    const peak = 1.15 * Math.max(...density.flatMap((s) => s.points.map(([, y]) => y)))
    const baselines = Array.from({length: 41}, (_, k) => 0.05 * 40 ** (k / 40))
    const metres = (z: number) => Number.isFinite(z) ? `${z.toFixed(2)}` : "∞"
    const angle = parallax(run.cameras[0], run.cameras[1], run.point) * 180 / Math.PI

    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Space items={items} ground={GROUND} from={EYE} target={TARGET} width={620}
                   label={t("two cameras, a point, repeated triangulations and the first-order covariance", "두 카메라와 점, 되풀이한 triangulation의 결과와 1차 covariance")}/>
            <Legend items={[
                ["●", palette.particle, t(`${SAMPLES} triangulations with noise`, `noise를 넣은 triangulation ${SAMPLES}번`)],
                ["◆", palette.wrong, t(`first-order covariance, 2σ (sideways errors drawn × ${SPREAD})`, `1차 covariance, 2σ (옆 방향의 오차는 ${SPREAD}배로 그림)`)],
                ["●", palette.gt, t("true point", "실제 점")],
            ]}/>
            <LineChart label={t("density of the estimated depth", "추정한 깊이의 density")} at={depth}
                       x={{range: [shown.low, shown.high], ticks: [0, 0.25, 0.5, 0.75, 1].map((s) => shown.low + s * (shown.high - shown.low)), label: t("depth (m)", "깊이 (m)"), show: (z) => z.toFixed(2)}}
                       y={{range: [0, peak], ticks: [0, peak / 2, peak], label: t("density (1/m)", "density (1/m)"), show: (v) => v.toPrecision(2)}}
                       series={density}/>
            <Legend items={[
                ["●", palette.particle, t("triangulations", "triangulation 결과")],
                ["—", palette.wrong, t("Gaussian in the depth", "깊이의 Gaussian")],
                ["—", palette.est, t("Gaussian in the inverse depth", "inverse depth의 Gaussian")],
            ]}/>
            <LineChart label={t("standard deviation of the depth against the baseline", "baseline에 따른 깊이의 표준편차")} at={baseline}
                       x={{range: [0.05, 2], ticks: [0.05, 0.1, 0.2, 0.5, 1, 2], label: t("baseline (m), log scale", "baseline (m), 로그 눈금"), log: true}}
                       y={{range: [0.001, 10], ticks: [0.001, 0.01, 0.1, 1, 10], label: t("standard deviation of the depth (m), log scale", "깊이의 표준편차 (m), 로그 눈금"), log: true}}
                       series={[{color: palette.wrong, points: baselines.map((b): [number, number] => [b, depthStd(depth, b, CAMERA.fx, sigma)])}]}/>
            <div className="w-full max-w-[460px]">
                <Slider label="baseline" value={baseline} min={0.05} max={2} step={0.05} shown={`${baseline.toFixed(2)} m`} onChange={setBaseline}/>
                <Slider label={t("depth", "깊이")} value={depth} min={1} max={12} step={0.5} shown={`${depth.toFixed(1)} m`} onChange={setDepth}/>
                <Slider label={t("noise σ", "noise σ")} value={sigma} min={0.1} max={2} step={0.1} shown={`${sigma.toFixed(1)} px`} onChange={setSigma}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={false} onClick={() => setSeed(seed + 1)}>{t("draw new noise", "noise 다시 뽑기")}</Choice>
                <Choice chosen={false} onClick={() => { setBaseline(0.05); setDepth(10); setSigma(0.5) }}>{t("small parallax", "작은 parallax")}</Choice>
                <Choice chosen={false} onClick={() => { setBaseline(1); setDepth(4); setSigma(0.5) }}>{t("large parallax", "큰 parallax")}</Choice>
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>parallax</th><th>{t("depth σ (m)", "깊이의 σ (m)")}</th><th>{t("2σ interval, depth (m)", "깊이의 2σ 구간 (m)")}</th>
                        <th>{t("2σ interval, inverse depth (m)", "inverse depth의 2σ 구간 (m)")}</th><th>{t("central 95.4% of the samples (m)", "sample의 가운데 95.4% (m)")}</th>
                    </tr></thead>
                    <tbody><tr>
                        <td>{angle.toFixed(2)}°</td><td>{std.toFixed(3)}</td>
                        <td>{metres(depth - 2 * std)}, {metres(depth + 2 * std)}</td><td>{metres(near)}, {metres(far)}</td>
                        <td>{metres(quantile(run.depths, 0.0228))}, {metres(quantile(run.depths, 0.9772))}</td>
                    </tr></tbody>
                </table>
            </div>
        </div>
    )
}

export default TriangulationDemo
