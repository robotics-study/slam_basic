import {useEffect, useMemo, useState} from "react";
import Field, {Layers, RowCol, XY} from "../../3d/Field";
import {groundOf} from "../../player/SlamField";
import {localize, Method, UNPAIRED} from "../../../libs/algorithms/data-association";
import {zeros} from "../../../libs/leastSquares";
import {episodeOf} from "../../../libs/sim";
import {LoadedScenario, loadScenario} from "../../../libs/trace/load";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "../foundations/controls";

// id가 없는 관측으로 localization을 하면서, 스텝마다 고른 짝을 정답과 비교한다. 관측은 예측한 pose에서 본 위치에 그린다.

const SCENARIO = "office01_unknown_ids"
const WALL = 0.35
const JACKAL = 0.7
// 예측한 heading이 틀리면 detection이 블록 안에 놓이기도 한다. 벽에 가리지 않게 그 위에 그린다.
const ABOVE = WALL + 0.05
const SIGMA_XY = 0.05
const R = [0.05 ** 2, 0.03 ** 2]    // 시나리오의 센서 noise와 같다

const AssociationDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [loaded, setLoaded] = useState<LoadedScenario | null>(null)
    const [error, setError] = useState<string | null>(null)
    const [method, setMethod] = useState<Method>("nearest")
    const [confidence, setConfidence] = useState(0.95)
    const [step, setStep] = useState(3)
    const [sigmaTheta, setSigmaTheta] = useState(0.14)
    const [falseRate, setFalseRate] = useState(1)
    const [seed, setSeed] = useState(1)

    useEffect(() => {
        let cancelled = false
        loadScenario(SCENARIO).then((l) => { if (!cancelled) setLoaded(l) })
            .catch((e: unknown) => { if (!cancelled) setError(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [])

    const episode = useMemo(() => {
        if (!loaded) return null
        const {grid, scenario} = loaded
        return episodeOf(grid, {
            ...scenario, seed, sensor: {...scenario.sensor, false_rate: falseRate},
            odom_noise: {sigma_xy: SIGMA_XY, sigma_theta: sigmaTheta},
        })
    }, [loaded, seed, falseRate, sigmaTheta])

    const run = useMemo(() => {
        const landmarks = loaded?.scenario.landmarks
        if (!episode || !landmarks) return null
        const frames = episode.steps.map((s) => ({
            odom: s.odom ?? null, detections: s.detections ?? [], ids: s.detection_ids ?? [],
        }))
        const q = [[SIGMA_XY ** 2, 0, 0], [0, SIGMA_XY ** 2, 0], [0, 0, sigmaTheta ** 2]]
        const start = {pose: episode.steps[0].gt, covariance: zeros(3, 3)}
        const track = localize(frames, landmarks, start, q, R, method, confidence)
        const wrongAt = track.map(({pairs}, k) =>
            pairs.filter((pair, i) => pair !== UNPAIRED && pair !== frames[k].ids[i]).length)
        return {landmarks, frames, track, wrongAt}
    }, [episode, loaded, method, confidence, sigmaTheta])

    const last = episode ? episode.steps.length - 1 : 24
    const layers = useMemo<Layers>(() => {
        if (!loaded || !episode || !run) return {}
        const xy = ([x, y]: Pose): XY => [x, y]
        const {predicted, pairs} = run.track[step]
        const {detections, ids} = run.frames[step]
        const [px, py, heading] = predicted.pose
        const seen = detections.map(({bearing, range}): XY =>
            [px + range * Math.cos(heading + bearing), py + range * Math.sin(heading + bearing)])
        const links = (correct: boolean) => seen.flatMap((from, i): Array<[XY, XY]> =>
            pairs[i] === UNPAIRED || (pairs[i] === ids[i]) !== correct ? [] : [[from, run.landmarks[pairs[i]]]])
        return {
            walls: {
                kind: "cells", height: WALL, color: palette.wall,
                cells: loaded.grid.occupied.flatMap((full, i): RowCol[] =>
                    full ? [[Math.floor(i / loaded.grid.width), i % loaded.grid.width]] : []),
            },
            landmarks: {kind: "posts", points: run.landmarks, radius: 0.06, height: 0.45, color: palette.landmark},
            truth: {
                kind: "line", points: episode.steps.slice(0, step + 1).map((s) => xy(s.gt)), width: 0.04,
                dash: [0.14, 0.11], z: 0.02, color: palette.gt, opacity: 0.8,
            },
            estimate: {
                kind: "line", points: run.track.slice(0, step + 1).map((s) => xy(s.estimate.pose)), width: 0.05,
                z: 0.03, color: palette.est,
            },
            right: {kind: "segments", pairs: links(true), width: 0.05, z: ABOVE, color: palette.est},
            wrong: {kind: "segments", pairs: links(false), width: 0.05, z: ABOVE + 0.01, color: palette.wrong},
            detections: {kind: "dots", points: seen, radius: 0.09, z: ABOVE + 0.02, color: palette.pick},
            robot: {kind: "robot", pose: episode.steps[step].gt, length: JACKAL},
            ghost: {kind: "robot", pose: predicted.pose, length: JACKAL, color: palette.est, ghost: true},
        }
    }, [loaded, episode, run, step, palette])

    if (error) return <p className="text-sm text-muted text-center">{error}</p>

    const methods: Array<[Method, string]> = [
        ["nearest", "nearest neighbor"], ["joint", "JCBB"], ["given", t("true ids", "정답 id")],
    ]
    const at = run && episode ? {
        pairs: run.track[step].pairs, ids: run.frames[step].ids, wrong: run.wrongAt[step],
        total: run.wrongAt.slice(0, step + 1).reduce((a, b) => a + b, 0),
        error: Math.hypot(run.track[step].estimate.pose[0] - episode.steps[step].gt[0],
                          run.track[step].estimate.pose[1] - episode.steps[step].gt[1]),
    } : null

    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            {loaded && <Field ground={groundOf(loaded.grid)} width={620} layers={layers}
                              label={t("detections seen from the predicted pose and the landmarks they are paired with",
                                  "예측한 pose에서 본 detection과, 짝지은 landmark")}/>}
            <Legend items={[
                ["●", palette.landmark, "landmark"], ["●", palette.pick, "detection"],
                ["—", palette.est, t("correct pair", "올바른 짝")], ["—", palette.wrong, t("wrong pair", "틀린 짝")],
                ["- -", palette.gt, t("true path", "실제 경로")],
            ]}/>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                {methods.map(([key, label]) => (
                    <Choice key={key} chosen={key === method} onClick={() => setMethod(key)}>{label}</Choice>
                ))}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>gate</span>
                {[0.95, 0.99].map((value) => (
                    <Choice key={value} chosen={value === confidence} onClick={() => setConfidence(value)}>{value * 100}%</Choice>
                ))}
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label={t("step", "스텝")} value={step} max={last} step={1} shown={`${step}`} onChange={setStep}/>
                <Slider label={t("heading noise", "heading noise")} value={sigmaTheta} min={0.02} max={0.21} step={0.01}
                        shown={`${sigmaTheta.toFixed(2)} rad`} onChange={setSigmaTheta}/>
                <Slider label="false rate" value={falseRate} max={3} step={0.5} shown={falseRate.toFixed(1)} onChange={setFalseRate}/>
                <Slider label="seed" value={seed} min={1} max={20} step={1} shown={`${seed}`} onChange={setSeed}/>
            </div>
            {at && <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>detections</th>
                        <th>{t("correct pairs", "올바른 짝")}</th>
                        <th>{t("wrong pairs", "틀린 짝")}</th>
                        <th>{t("wrong pairs so far", "지금까지 틀린 짝")}</th>
                        <th>{t("position error (m)", "위치 오차 (m)")}</th>
                    </tr></thead>
                    <tbody><tr>
                        <td>{at.ids.length}</td>
                        <td>{at.pairs.filter((pair) => pair !== UNPAIRED).length - at.wrong}</td>
                        <td>{at.wrong}</td>
                        <td>{at.total}</td>
                        <td>{at.error.toFixed(2)}</td>
                    </tr></tbody>
                </table>
            </div>}
        </div>
    )
}

export default AssociationDemo
