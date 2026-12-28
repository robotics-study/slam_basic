import {useMemo, useState} from "react";
import LineChart from "../LineChart";
import Field, {Ground, Layers, XY} from "../../3d/Field";
import {distance, fitLine, Line, lineThrough, ransacLine, wallScan} from "../../../libs/algorithms/line-fitting";
import {Rng} from "../../../libs/rng";
import {PALETTES} from "../../../libs/trace/timeline";
import {Point} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";

// 스캔 속의 벽에 직선을 맞춘다. 표본을 하나씩 넘기며 consensus set과, 거기서 정해지는 표본 수의 상한을 본다.

const GROUND: Ground = {width: 32, height: 24, resolution: 0.25, origin: [0, 0]}
const [START, END]: [Point, Point] = [[0.5, 1], [7.5, 3]]
const BOX: [Point, Point] = [[0, 0], [8, 6]]
const COUNT = 80
const SIGMA = 0.03
const MAX_TRIALS = 1000

// 직선에서 바닥 상자 안에 있는 부분을 offset만큼 옮긴 것. 상자와 만나지 않으면 null.
function across([nx, ny, d]: Line, offset = 0): [XY, XY] | null {
    const c = d + offset
    const [w, h] = BOX[1]
    const cuts: XY[] = []
    if (Math.abs(ny) > 1e-9) cuts.push([0, c / ny], [w, (c - nx * w) / ny])
    if (Math.abs(nx) > 1e-9) cuts.push([c / nx, 0], [(c - ny * h) / nx, h])
    const inside = cuts.filter(([x, y]) => x >= -1e-6 && x <= w + 1e-6 && y >= -1e-6 && y <= h + 1e-6)
    if (inside.length < 2) return null
    const far = inside.reduce((best, p) => Math.hypot(p[0] - inside[0][0], p[1] - inside[0][1])
        > Math.hypot(best[0] - inside[0][0], best[1] - inside[0][1]) ? p : best)
    return [inside[0], far]
}

const TRUE_LINE = lineThrough(START, END)

function angleError(line: Line): number {
    if (!TRUE_LINE) return NaN
    const cosine = Math.min(1, Math.abs(line[0] * TRUE_LINE[0] + line[1] * TRUE_LINE[1]))
    return Math.acos(cosine) * 180 / Math.PI
}

const RansacDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [outliers, setOutliers] = useState(0.5)
    const [threshold, setThreshold] = useState(0.09)
    const [confidence, setConfidence] = useState(0.99)
    const [seed, setSeed] = useState(1)

    const run = useMemo(() => {
        const rng = new Rng(seed)
        const points = wallScan(START, END, COUNT, Math.round(outliers * COUNT), SIGMA, BOX, rng)
        return {points, all: fitLine(points), found: ransacLine(points, threshold, rng, confidence, MAX_TRIALS)}
    }, [outliers, threshold, confidence, seed])
    const trials = run.found?.search.trials ?? []
    const last = trials.length
    const {box, shown, playing, toggle, replay, seek} = usePlayback(last, Math.max(30, Math.min(500, 6000 / Math.max(1, last))))

    const layers = useMemo<Layers>(() => {
        const {points, all, found} = run
        const trial = found && shown > 0 ? found.search.trials[shown - 1] : null
        const line = trial && lineThrough(points[trial.sample[0]], points[trial.sample[1]])
        const done = found && shown === last
        const judged = done ? found.search.model : line
        const near = points.map((p) => judged !== null && distance(judged, p) <= threshold)
        const drawn = (l: Line | null, offset = 0) => {
            const cut = l && across(l, offset)
            return cut ? [cut] : []
        }
        return {
            wall: {kind: "line", points: [START, END], width: 0.05, dash: [0.16, 0.12], z: 0.01, color: palette.mark},
            all: {kind: "segments", pairs: drawn(all), width: 0.05, z: 0.015, color: palette.landmark},
            band: judged && {kind: "segments", pairs: [...drawn(judged, threshold), ...drawn(judged, -threshold)], width: 0.02, z: 0.02, color: done ? palette.est : palette.particle, opacity: 0.8},
            trial: line && !done && {kind: "segments", pairs: drawn(line), width: 0.05, z: 0.025, color: palette.particle},
            fit: done && {kind: "segments", pairs: drawn(found.line), width: 0.07, z: 0.03, color: palette.est},
            points: {kind: "dots", points, radius: 0.06, z: 0.04, color: palette.mark, tints: near.map((is) => is ? palette.est : palette.wrong)},
            sample: trial && !done && {kind: "dots", points: trial.sample.map((i) => points[i]), radius: 0.12, z: 0.05, color: palette.particle},
        }
    }, [run, shown, last, threshold, palette])

    const now = shown > 0 ? trials[shown - 1] : null
    const top = Math.max(10, ...trials.map((x) => Math.min(x.needed, MAX_TRIALS)), last)
    const decades = [1, 10, 100, 1000].filter((_, k, all) => k === 0 || all[k - 1] < top)
    const span = Math.max(last, 2)
    const ticks = [...new Set([0, 0.25, 0.5, 0.75, 1].map((s) => Math.round(1 + s * (span - 1))))]

    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Field ground={GROUND} width={620} layers={layers}
                   label={t("scan points with a wall and outliers, and the lines fitted to them", "벽과 outlier가 섞인 스캔 점과 거기에 맞춘 직선")}/>
            <Legend items={[
                ["●", palette.est, t("inlier of the shown line", "보이는 직선의 inlier")],
                ["●", palette.wrong, t("outlier of the shown line", "보이는 직선의 outlier")],
                ["—", palette.particle, t("line through the current sample", "현재 표본을 지나는 직선")],
                ["—", palette.est, t("result of RANSAC", "RANSAC의 결과")],
                ["—", palette.landmark, t("least squares over all points", "모든 점의 least squares")],
                ["- -", palette.mark, t("true wall", "실제 벽")],
            ]}/>
            <LineChart label={t("number of samples required after each trial", "표본마다 갱신되는 필요한 표본 수")} at={Math.max(1, shown)}
                       x={{range: [1, span], ticks, label: t("trial", "표본 번호")}}
                       y={{range: [1, decades[decades.length - 1]], ticks: decades, log: true, label: t("samples (log scale)", "표본 수 (로그 눈금)")}}
                       series={[
                           {color: palette.wrong, points: trials.map((x, k): [number, number] => [k + 1, x.needed])},
                           {color: palette.mark, dash: "4 3", points: trials.map((_, k): [number, number] => [k + 1, k + 1])},
                       ]}/>
            <Legend items={[
                ["—", palette.wrong, t("required number of samples", "필요한 표본 수")],
                ["- -", palette.mark, t("samples drawn so far", "지금까지 뽑은 표본 수")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("trial", "표본")} value={shown} max={last} step={1} shown={`${shown} / ${last}`} onChange={seek}/>
                <Slider label={t("outliers", "outlier")} value={outliers} max={0.85} step={0.05} shown={`${Math.round(100 * outliers)}%`} onChange={setOutliers}/>
                <Slider label={t("threshold", "threshold")} value={threshold} min={0.01} max={0.6} step={0.01} shown={`${threshold.toFixed(2)} m`} onChange={setThreshold}/>
                <Slider label={t("confidence", "confidence")} value={confidence} min={0.5} max={0.999} step={0.001} shown={confidence.toFixed(3)} onChange={setConfidence}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                <Choice chosen={false} onClick={() => { setSeed(seed + 1); replay() }}>{t("new scan", "새 스캔")}</Choice>
                <Choice chosen={shown === last} onClick={() => seek(last)}>{t("show the result", "결과 보기")}</Choice>
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>{t("inliers of this sample", "이 표본의 inlier")}</th><th>{t("largest so far", "최대 inlier")}</th><th>{t("required samples", "필요한 표본 수")}</th>
                        <th>{t("angle error, RANSAC", "각도 오차, RANSAC")}</th><th>{t("angle error, all points", "각도 오차, 모든 점")}</th>
                    </tr></thead>
                    <tbody><tr>
                        <td>{now && now.support >= 0 ? `${now.support} / ${COUNT}` : "–"}</td><td>{now ? now.best : "–"}</td><td>{now ? now.needed : "–"}</td>
                        <td>{run.found ? `${angleError(run.found.line).toFixed(2)}°` : "–"}</td><td>{angleError(run.all).toFixed(2)}°</td>
                    </tr></tbody>
                </table>
            </div>
        </div>
    )
}

export default RansacDemo
