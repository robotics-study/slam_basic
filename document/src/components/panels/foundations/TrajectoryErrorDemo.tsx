import {useEffect, useMemo, useState} from "react";
import Field, {Layers, RowCol, XY} from "../../3d/Field";
import {groundOf} from "../../player/SlamField";
import {poseCompose, poseMinus} from "../../../libs/geometry";
import {align, ateRmse, relativeError, Similarity, transformed} from "../../../libs/metrics";
import {episodeOf} from "../../../libs/sim";
import {LoadedScenario, loadScenario} from "../../../libs/trace/load";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "./controls";

// 실제 trajectory에 heading 오차 하나와 scale 오차를 넣은 추정을 만들고, 정렬 방법마다 ATE와 relative error를 비교한다.

const SCENARIO = "loop01_ring"
const WALL = 0.35
const JACKAL = 0.7
const DISTANCE = 4
// 추정이 자기 출발점을 원점으로 삼았을 때처럼, 지도와 다른 좌표계에 놓는 변환.
const OTHER_FRAME: Similarity = {scale: 1, theta: 0.5, x: 2.2, y: -1.2}

type Alignment = "none" | "first" | "rigid" | "similarity"

function estimateFrom(truth: Pose[], at: number, turn: number, scale: number): Pose[] {
    const out: Pose[] = [truth[0]]
    for (let k = 1; k < truth.length; k++) {
        const [dx, dy, dtheta] = poseMinus(truth[k - 1], truth[k])
        const last = out[k - 1]
        const from: Pose = k - 1 === at ? [last[0], last[1], last[2] + turn] : last
        out[k - 1] = from
        out.push(poseCompose(from, [scale * dx, scale * dy, dtheta]))
    }
    return out
}

function alignmentOf(estimate: Pose[], truth: Pose[], how: Alignment): Similarity {
    switch (how) {
        case "none":
            return {scale: 1, theta: 0, x: 0, y: 0}
        case "first": {
            const theta = truth[0][2] - estimate[0][2], c = Math.cos(theta), s = Math.sin(theta)
            const [x, y] = estimate[0]
            return {scale: 1, theta, x: truth[0][0] - (c * x - s * y), y: truth[0][1] - (s * x + c * y)}
        }
        case "rigid":
            return align(estimate, truth)
        case "similarity":
            return align(estimate, truth, true)
    }
}

const TrajectoryErrorDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [loaded, setLoaded] = useState<LoadedScenario | null>(null)
    const [error, setError] = useState<string | null>(null)
    const [turn, setTurn] = useState(8)
    const [at, setAt] = useState(5)
    const [scale, setScale] = useState(1)
    const [moved, setMoved] = useState(false)
    const [how, setHow] = useState<Alignment>("first")

    useEffect(() => {
        let cancelled = false
        loadScenario(SCENARIO).then((l) => { if (!cancelled) setLoaded(l) })
            .catch((e: unknown) => { if (!cancelled) setError(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [])

    const truth = useMemo(() => loaded && episodeOf(loaded.grid, loaded.scenario).steps.map((s) => s.gt), [loaded])
    const result = useMemo(() => {
        if (!truth) return null
        const own = estimateFrom(truth, at, turn * Math.PI / 180, scale)
        const raw = moved ? own.map((p) => transformed(OTHER_FRAME, p)) : own
        const fit = alignmentOf(raw, truth, how)
        const shown = raw.map((p) => transformed(fit, p))
        // relative error는 정렬하지 않은 추정에서 구한다. 회전과 이동은 이 값을 바꾸지 않는다.
        return {shown, fit, ate: ateRmse(shown, truth), relative: relativeError(raw, truth, DISTANCE)}
    }, [truth, at, turn, scale, moved, how])

    const layers = useMemo<Layers>(() => {
        if (!loaded || !truth || !result) return {}
        const xy = ([x, y]: Pose): XY => [x, y]
        const last = truth.length - 1
        return {
            walls: {
                kind: "cells", height: WALL, color: palette.wall,
                cells: loaded.grid.occupied.flatMap((full, i): RowCol[] =>
                    full ? [[Math.floor(i / loaded.grid.width), i % loaded.grid.width]] : []),
            },
            truth: {kind: "line", points: truth.map(xy), width: 0.04, dash: [0.14, 0.11], z: 0.02, color: palette.gt, opacity: 0.8},
            errors: {
                kind: "segments", pairs: truth.map((p, k): [XY, XY] => [xy(p), xy(result.shown[k])]),
                width: 0.025, z: 0.03, color: palette.wrong, opacity: 0.7,
            },
            estimate: {kind: "line", points: result.shown.map(xy), width: 0.05, z: 0.04, color: palette.est},
            kink: {kind: "dots", points: [xy(result.shown[at])], radius: 0.12, z: 0.06, color: palette.landmark},
            robot: {kind: "robot", pose: truth[last], length: JACKAL},
            ghost: {kind: "robot", pose: result.shown[last], length: JACKAL, color: palette.est, ghost: true},
        }
    }, [loaded, truth, result, at, palette])

    if (error) return <p className="text-sm text-muted text-center">{error}</p>

    const alignments: Array<[Alignment, string]> = [
        ["none", t("none", "없음")], ["first", t("first pose", "첫 pose")],
        ["rigid", t("rotation + translation", "회전 + 이동")], ["similarity", t("with scale", "scale 포함")],
    ]

    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            {loaded && <Field ground={groundOf(loaded.grid)} width={620} layers={layers}
                              label={t("true and estimated trajectory with the position error of every step",
                                  "실제 trajectory와 추정 trajectory, 그리고 스텝마다의 위치 오차")}/>}
            <Legend items={[
                ["- -", palette.gt, t("true path", "실제 경로")], ["●", palette.est, t("aligned estimate", "정렬한 추정")],
                ["|", palette.wrong, t("position error", "위치 오차")], ["●", palette.landmark, t("heading error", "heading 오차")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("heading error", "heading 오차")} value={turn} min={-15} max={15} step={1} shown={`${turn}°`} onChange={setTurn}/>
                <Slider label={t("at step", "발생 스텝")} value={at} max={truth ? truth.length - 2 : 5} step={1} shown={`${at}`} onChange={setAt}/>
                <Slider label="scale" value={scale} min={0.8} max={1.2} step={0.02} shown={scale.toFixed(2)} onChange={setScale}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>{t("alignment", "정렬")}</span>
                {alignments.map(([key, label]) => (
                    <Choice key={key} chosen={key === how} onClick={() => setHow(key)}>{label}</Choice>
                ))}
            </div>
            <Choice chosen={moved} onClick={() => setMoved(!moved)}>{t("estimate in another frame", "추정을 다른 좌표계에 놓기")}</Choice>
            {result && <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>ATE (m)</th>
                        <th>{t(`translation over ${DISTANCE} m (m)`, `${DISTANCE} m 구간의 이동 오차 (m)`)}</th>
                        <th>{t(`rotation over ${DISTANCE} m`, `${DISTANCE} m 구간의 회전 오차`)}</th>
                        <th>{t("fitted scale", "구한 scale")}</th>
                    </tr></thead>
                    <tbody><tr>
                        <td>{result.ate.toFixed(3)}</td>
                        <td>{result.relative.translation.toFixed(3)}</td>
                        <td>{(result.relative.rotation * 180 / Math.PI).toFixed(2)}°</td>
                        <td>{result.fit.scale.toFixed(3)}</td>
                    </tr></tbody>
                </table>
            </div>}
        </div>
    )
}

export default TrajectoryErrorDemo
