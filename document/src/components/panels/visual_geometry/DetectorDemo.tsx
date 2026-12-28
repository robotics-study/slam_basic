import {useMemo, useState} from "react";
import Space, {SpaceItems} from "../../3d/Space";
import {CIRCLE, RowCol} from "../../../libs/algorithms/corner-detection";
import {useTr} from "../../../libs/i18n";
import {scientific} from "../../../libs/numbers";
import {rasterUrl} from "../../../libs/raster";
import {PALETTES} from "../../../libs/trace/timeline";
import {Vec3} from "../../../libs/trace/types";
import {useTheme} from "../../../libs/useTheme";
import {useWorkerResult} from "../../../libs/useWorkerResult";
import {inVisionWorker} from "../../../libs/visionEngines";
import LineChart from "../LineChart";
import {Choice, Legend, Slider} from "../foundations/controls";
import {DetectorName, DetectorRequest, LENS, SIGMAS} from "./detectorProblem";
import ImagePlane from "./ImagePlane";

// 영상 위에 detector의 response를 높이로 세운다. 영상의 픽셀을 누르면 그곳의 eigenvalue와 scale response를 보인다.

const {width: COLS, height: ROWS} = LENS
const CELL = 0.05           // 픽셀 하나의 크기 (m)
const TALL = 1.1            // 가장 큰 response의 높이 (m)
const EYE: Vec3 = [0, -6.3, 5.9]
const TARGET: Vec3 = [0, 0, 0.1]

const runInWorker = inVisionWorker("detector")

const START: DetectorRequest =
    {detector: "harris", sigma: 1.5, k: 0.04, threshold: 0.02, noise: 3, seed: 3, picked: [38, 47]}
const THRESHOLDS: Record<DetectorName, number> = {harris: 0.02, shi_tomasi: 0.1, fast: 20}

const DetectorDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [request, setRequest] = useState(START)
    const {request: done, result: view, error} = useWorkerResult(runInWorker, request)
    const change = (part: Partial<DetectorRequest>) => setRequest((old) => ({...old, ...part}))
    const {detector, picked} = request
    const relative = detector !== "fast"

    const surface = useMemo(() => {
        if (!view) return null
        const scale = view.largest > 0 ? TALL / view.largest : 0
        const at = (row: number, col: number): Vec3 =>
            [(col - (COLS - 1) / 2) * CELL, ((ROWS - 1) / 2 - row) * CELL, scale * view.response[row * COLS + col]]
        const polygons: Vec3[][] = [], tints: string[] = []
        for (let r = 0; r + 1 < ROWS; r++) {
            for (let c = 0; c + 1 < COLS; c++) {
                polygons.push([at(r + 1, c), at(r + 1, c + 1), at(r, c + 1), at(r, c)])
                const value = Math.round(view.image[r * COLS + c])
                tints.push(`rgb(${value},${value},${value})`)
            }
        }
        return {polygons, tints, at}
    }, [view])

    const items = useMemo((): SpaceItems => {
        if (!surface || !view) return {}
        const spot = surface.at(...(done?.picked ?? START.picked))
        return {
            surface: {kind: "faces", polygons: surface.polygons, tints: surface.tints, color: palette.mark},
            corners: view.corners.length > 0 && {kind: "points", points: view.corners.map(([r, c]) => surface.at(r, c)), radius: 0.045, color: palette.wrong},
            picked: {kind: "lines", pairs: [[spot, [spot[0], spot[1], TALL + 0.25]]], width: 0.03, color: palette.pick},
        }
    }, [surface, view, done, palette])

    const picture = useMemo(() => view && rasterUrl(view.image, COLS, ROWS), [view])
    const choose = (name: DetectorName) => change({detector: name, threshold: THRESHOLDS[name]})
    const move = ([row, col]: RowCol) => change({
        picked: [Math.min(ROWS - 5, Math.max(4, row)), Math.min(COLS - 5, Math.max(4, col))],
    })
    const probe = view?.probe
    const reach = probe ? Math.max(10, ...probe.scales.map(Math.abs)) : 10
    const round = Math.ceil(reach / 10) * 10
    const small = (x: number) => Math.abs(x) >= 1e5 ? scientific(x) : x.toFixed(Math.abs(x) >= 100 ? 0 : 1)

    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" aria-busy={done !== request}>
            {error && <p role="alert">{error}</p>}
            <Space items={items} from={EYE} target={TARGET} width={620}
                   label={t("the image as a surface whose height is the detector response", "detector의 response를 높이로 세운 영상")}/>
            <Legend items={[
                ["●", palette.wrong, t("detected point", "검출한 점")],
                ["|", palette.pick, t("chosen pixel", "고른 픽셀")],
            ]}/>
            <div className="flex flex-wrap justify-center gap-3 w-full">
                <ImagePlane width={COLS} height={ROWS} picture={picture ?? undefined}
                            caption={t("the image. Press a pixel to choose it.", "영상. 픽셀을 누르면 그 픽셀을 고른다.")}
                            marks={[]}
                            overlay={<>
                                {view?.corners.map(([r, c]) => <circle key={`${r}-${c}`} cx={c + 0.5} cy={r + 0.5} r={1.3} fill="none" stroke={palette.wrong} strokeWidth={0.7}/>)}
                                {CIRCLE.map(([r, c]) => <rect key={`${r}-${c}`} x={picked[1] + c} y={picked[0] + r} width={1} height={1} fill={palette.pick} opacity={0.75}/>)}
                                <rect x={picked[1]} y={picked[0]} width={1} height={1} fill={palette.pick}/>
                            </>}
                            onPress={([u, v]) => move([Math.floor(v), Math.floor(u)])}/>
                <div className="flex-1 min-w-[260px] max-w-[330px]">
                    <LineChart label={t("scale-normalized Laplacian at the chosen pixel", "고른 픽셀의 scale-normalized Laplacian")} height={200}
                               x={{range: [SIGMAS[0], SIGMAS[SIGMAS.length - 1]], ticks: [1, 2, 4, 8], log: true, label: t("σ (pixels, log scale)", "σ (픽셀, 로그 눈금)")}}
                               y={{range: [-round, round], ticks: [-round, 0, round], label: t("scale-normalized Laplacian at the chosen pixel", "고른 픽셀의 scale-normalized Laplacian")}}
                               series={[{color: palette.pick, points: (probe?.scales ?? []).map((v, k): [number, number] => [SIGMAS[k], v])}]}/>
                </div>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={detector === "harris"} onClick={() => choose("harris")}>Harris</Choice>
                <Choice chosen={detector === "shi_tomasi"} onClick={() => choose("shi_tomasi")}>Shi–Tomasi</Choice>
                <Choice chosen={detector === "fast"} onClick={() => choose("fast")}>FAST-9</Choice>
                <Choice chosen={false} onClick={() => change({seed: request.seed + 1})}>{t("new texture", "새 texture")}</Choice>
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label="threshold" value={request.threshold} min={relative ? 0.005 : 5} max={relative ? 0.5 : 100} step={relative ? 0.005 : 1}
                        shown={relative ? `${(100 * request.threshold).toFixed(1)}%` : String(request.threshold)} onChange={(threshold) => change({threshold})}/>
                {relative && <Slider label={t("window σ", "window σ")} value={request.sigma} min={0.5} max={5} step={0.1} shown={`${request.sigma.toFixed(1)} px`} onChange={(sigma) => change({sigma})}/>}
                {detector === "harris" && <Slider label="k" value={request.k} min={0} max={0.25} step={0.01} shown={request.k.toFixed(2)} onChange={(k) => change({k})}/>}
                <Slider label={t("noise", "노이즈")} value={request.noise} max={30} step={1} shown={`σ = ${request.noise}`} onChange={(noise) => change({noise})}/>
                <Slider label={t("row", "행")} value={picked[0]} min={4} max={ROWS - 5} step={1} shown={String(picked[0])} onChange={(row) => move([row, picked[1]])}/>
                <Slider label={t("column", "열")} value={picked[1]} min={4} max={COLS - 5} step={1} shown={String(picked[1])} onChange={(col) => move([picked[0], col])}/>
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums whitespace-nowrap !my-0">
                    <thead><tr>
                        <th>{t("detected points", "검출한 점")}</th><th>λ<sub>1</sub></th><th>λ<sub>2</sub></th>
                        <th>Harris</th><th>FAST</th><th>{t("gray value", "gray value")}</th>
                    </tr></thead>
                    <tbody><tr>
                        <td>{view ? view.total : "–"}</td><td>{probe ? small(probe.low) : "–"}</td><td>{probe ? small(probe.high) : "–"}</td>
                        <td>{probe ? small(probe.harris) : "–"}</td><td>{probe ? small(probe.fast) : "–"}</td><td>{probe ? probe.gray : "–"}</td>
                    </tr></tbody>
                </table>
            </div>
        </div>
    )
}

export default DetectorDemo
