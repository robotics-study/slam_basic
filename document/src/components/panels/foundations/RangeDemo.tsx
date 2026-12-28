import {useEffect, useMemo, useState} from "react";
import Field, {Layers, RowCol, XY} from "../../3d/Field";
import {groundOf} from "../../player/SlamField";
import {
    BeamModel, beamLogLikelihood, distanceField, expectedRange, fieldLogLikelihood, Scan, scanCorrelation,
} from "../../../libs/algorithms/range-models";
import {cellToWorld, GridMap} from "../../../libs/grid";
import {Rng} from "../../../libs/rng";
import {loadGridMap} from "../../../libs/trace/load";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "./controls";

// 스캔 하나의 likelihood를 모든 free cell에서 계산해 지도 위의 높이로 그린다. 지도에 없는 물체를 로봇 앞에 놓으면
// 어느 모델의 최댓값이 실제 위치를 벗어나는지 볼 수 있다.

const MAP = "office01"
const R_MAX = 6
const BEAMS = 36
const SENSOR_NOISE = 0.05
const PATH_Y = 4.4
const HEADING = 0.1
// 앞쪽 ±0.5 rad의 빔을 가리는, 0.8 m 앞의 평평한 물체. 지도에는 없다.
const OBJECT = {distance: 0.8, half: 0.5}
const PEAK = 1.8
const JACKAL = 0.7

type ModelName = "beam" | "gaussian" | "field" | "correlation"

// #rrggbb 두 색을 share만큼 섞는다. three.js의 셀 색은 CSS color-mix를 읽지 못한다.
const mix = (low: string, high: string, share: number): string => {
    const part = (hex: string, i: number) => parseInt(hex.slice(1 + 2 * i, 3 + 2 * i), 16)
    return `#${[0, 1, 2].map((i) => Math.round(part(low, i) + share * (part(high, i) - part(low, i)))
        .toString(16).padStart(2, "0")).join("")}`
}

function scanFrom(grid: GridMap, pose: Pose, blocked: boolean): Scan {
    const rng = new Rng(1)
    return Array.from({length: BEAMS}, (_, k) => {
        const bearing = -Math.PI + 2 * Math.PI * k / BEAMS
        const e = expectedRange(grid, pose, bearing, R_MAX)
        const r = e >= R_MAX ? R_MAX : Math.max(0, Math.min(rng.gaussian(e, SENSOR_NOISE), R_MAX - 1e-9))
        const hidden = blocked && Math.abs(bearing) < OBJECT.half
        return [bearing, hidden ? Math.min(r, OBJECT.distance / Math.cos(bearing)) : r]
    })
}

function scores(
    grid: GridMap, distances: number[][], cells: RowCol[], heading: number, scan: Scan, model: ModelName, sigma: number,
): number[] {
    const mixture: BeamModel = {
        hit: 0.8, short: 0.1, maximum: 0.05, random: 0.05, sigma, rate: 0.5, rMax: R_MAX,
    }
    // Gaussian 하나만으로는 maximum range의 측정값에 확률이 없으므로 그 몫만 남긴다.
    const gaussian: BeamModel = {...mixture, hit: 0.95, short: 0, random: 1e-300}
    return cells.map(([row, col]) => {
        const [x, y] = cellToWorld(grid, [row, col])
        const pose: Pose = [x, y, heading]
        switch (model) {
            case "beam":
                return beamLogLikelihood(grid, pose, scan, mixture)
            case "gaussian":
                return beamLogLikelihood(grid, pose, scan, gaussian)
            case "field":
                return fieldLogLikelihood(grid, distances, pose, scan, {hit: 0.9, random: 0.1, sigma, rMax: R_MAX})
            case "correlation":
                return scanCorrelation(grid, pose, scan, R_MAX)
        }
    })
}

const RangeDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [grid, setGrid] = useState<GridMap | null>(null)
    const [model, setModel] = useState<ModelName>("beam")
    const [x, setX] = useState(4.6)
    const [turn, setTurn] = useState(0)
    const [sigma, setSigma] = useState(0.1)
    const [blocked, setBlocked] = useState(true)
    useEffect(() => {
        let live = true
        loadGridMap(MAP).then((loaded) => live && setGrid(loaded))
        return () => { live = false }
    }, [])

    const world = useMemo(() => {
        if (!grid) return null
        const walls: RowCol[] = [], free: RowCol[] = []
        grid.occupied.forEach((occupied, i) => {
            (occupied ? walls : free).push([Math.floor(i / grid.width), i % grid.width])
        })
        return {grid, walls, free, distances: distanceField(grid)}
    }, [grid])
    const robot = useMemo<Pose>(() => [x, PATH_Y, HEADING], [x])
    const scan = useMemo(() => world && scanFrom(world.grid, robot, blocked), [world, robot, blocked])
    const result = useMemo(() => {
        if (!world || !scan) return null
        const heading = HEADING + turn * Math.PI / 180
        const values = scores(world.grid, world.distances, world.free, heading, scan, model, sigma)
        const [low, high] = values.reduce(([a, b], v) => [Math.min(a, v), Math.max(b, v)], [Infinity, -Infinity])
        const best = cellToWorld(world.grid, world.free[values.indexOf(high)])
        return {values, low, high, best}
    }, [world, scan, turn, model, sigma])

    const layers = useMemo<Layers>(() => {
        if (!world || !scan || !result) return {}
        const {values, low, high, best} = result
        const share = values.map((v) => high > low ? (v - low) / (high - low) : 0)
        const [c, s] = [Math.cos(HEADING), Math.sin(HEADING)]
        const local = (forward: number, left: number): XY =>
            [robot[0] + forward * c - left * s, robot[1] + forward * s + left * c]
        const width = OBJECT.distance * Math.tan(OBJECT.half)
        return {
            walls: {kind: "cells", cells: world.walls, height: 0.3, color: palette.wall},
            surface: {
                kind: "cells", cells: world.free, height: share.map((v) => 0.02 + PEAK * v), color: palette.particle,
                tints: share.map((v) => mix(palette.low, palette.particle, v)),
            },
            object: blocked && {
                kind: "segments", pairs: [[local(OBJECT.distance, -width), local(OBJECT.distance, width)]],
                width: 0.12, z: PEAK + 0.12, color: palette.landmark,
            },
            truth: {kind: "posts", points: [[robot[0], robot[1]]], radius: 0.07, height: PEAK + 0.9, color: palette.gt},
            best: {kind: "posts", points: [best], radius: 0.1, height: PEAK + 0.55, color: palette.wrong},
            robot: {kind: "robot", pose: robot, length: JACKAL},
        }
    }, [world, scan, result, robot, blocked, palette])

    const models: Array<[ModelName, string]> = [
        ["beam", "beam model"], ["gaussian", t("Gaussian only", "Gaussian만")],
        ["field", "likelihood field"], ["correlation", "scan correlation"],
    ]
    const isLog = model !== "correlation"
    const format = (v: number) => v.toFixed(isLog ? 1 : 3)

    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            {world && <Field ground={groundOf(world.grid)} width={620} layers={layers}
                             label={t("score of one scan at every free cell, drawn as a height over the map",
                                 "모든 free cell에서 계산한 스캔 하나의 점수를 지도 위의 높이로 그린 그림")}/>}
            <Legend items={[
                ["▮", palette.gt, t("robot position", "로봇의 위치")],
                ["▮", palette.wrong, t("cell with the highest score", "점수가 가장 높은 셀")],
                ["▬", palette.landmark, t("object that is not in the map", "지도에 없는 물체")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("robot x", "로봇 x")} value={x} min={1} max={11} step={0.1} shown={`${x.toFixed(1)} m`} onChange={setX}/>
                <Slider label={t("heading error", "heading 오차")} value={turn} min={-45} max={45} step={1} shown={`${turn}°`} onChange={setTurn}/>
                <Slider label="σ" value={sigma} min={0.05} max={0.5} step={0.05} shown={`${sigma.toFixed(2)} m`} onChange={setSigma}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                {models.map(([key, label]) => (
                    <Choice key={key} chosen={key === model} onClick={() => setModel(key)}>{label}</Choice>
                ))}
                <Choice chosen={blocked} onClick={() => setBlocked(!blocked)}>{t("object in front", "앞의 물체")}</Choice>
            </div>
            {result && <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>{t("score", "점수")}</th>
                        <th>{t("highest", "최댓값")}</th>
                        <th>{t("lowest", "최솟값")}</th>
                        <th>{t("best cell to robot (m)", "최댓값 셀과 로봇의 거리 (m)")}</th>
                    </tr></thead>
                    <tbody><tr>
                        <td>{isLog ? "log-likelihood" : t("correlation coefficient", "상관계수")}</td>
                        <td>{format(result.high)}</td>
                        <td>{format(result.low)}</td>
                        <td>{Math.hypot(result.best[0] - robot[0], result.best[1] - robot[1]).toFixed(2)}</td>
                    </tr></tbody>
                </table>
            </div>}
        </div>
    )
}

export default RangeDemo
