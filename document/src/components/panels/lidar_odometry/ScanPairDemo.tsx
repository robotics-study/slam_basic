import {useCallback, useMemo, useState} from "react";
import Space, {Segment, SpaceItems} from "../../3d/Space";
import {clipped} from "../../3d/solids";
import {ResidualKind} from "../../../libs/algorithms/gicp";
import {inWorker} from "../../../libs/graphEngines";
import {useTr} from "../../../libs/i18n";
import {act, compose, rotate} from "../../../libs/se3";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose3, Vec3} from "../../../libs/trace/types";
import {useTheme} from "../../../libs/useTheme";
import {useWorkerResult} from "../../../libs/useWorkerResult";
import LineChart from "../LineChart";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";
import {lidarMast, robotItem, standing} from "../inertial/scene";
import {KINDS, PairRun} from "./scanPair";
import {CEILING, facesOf, Place, useLidar} from "./useLidar";

// 연속한 두 LiDAR scan을 point-to-point, point-to-plane, GICP로 정렬한다. 시작 pose를 옮기고 iterate를 넘기며 본다.

// 복도에서는 앞쪽 벽의 점들이 로봇을 가리지 않도록 더 높은 곳에서 본다.
const EYE: Record<Place, Vec3> = {hall: [-7, -11, 11], corridor: [-4, -5, 16]}
const TARGET: Vec3 = [0, 0, 0.3]
const GROUND = {width: 26, height: 26, resolution: 1, origin: [-13, -13] as [number, number]}
const RAD = 180 / Math.PI
const START = {hall: 20, corridor: 100}
const FIRST = 2             // 스텝 0에는 스캔이 없어 앞 스캔이 있는 첫 스텝은 2다
const LAST = {hall: 235, corridor: 199}
const SHOWN = 40            // 그래프의 iterate 축
const LIMITS = [0, 0.002, 0.01]

const runInWorker = inWorker("scan_pair", true)

interface Knobs {
    place: Place
    step: number
    forward: number
    yaw: number
    limit: number
}

const ScanPairDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [knobs, setKnobs] = useState<Knobs>({place: "hall", step: START.hall, forward: 0.6, yaw: 12, limit: 0.002})
    const [kind, setKind] = useState<ResidualKind>("gicp")
    const change = (part: Partial<Knobs>) => setKnobs((old) => ({...old, ...part}))
    const {loaded, missing} = useLidar(knobs.place)
    const request = useMemo(() => loaded && {loaded, knobs}, [loaded, knobs])
    const run = useCallback(async (q: typeof request): Promise<PairRun | null> => {
        if (!q) return null
        const {step, forward, yaw, limit} = q.knobs
        return runInWorker(q.loaded.grid, q.loaded.scenario, {step, forward, yaw, min_information: limit})
    }, [])
    const {request: done, result: pair, error} = useWorkerResult(run, request)
    // 장소가 바뀌는 동안에는 앞 장소의 결과를 그리지 않는다.
    const ready = done?.knobs.place === knobs.place ? pair : null

    const fit = ready?.fits.find((f) => f.kind === kind)
    const last = fit ? fit.poses.length - 1 : 0
    const {box, shown, playing, toggle, seek} = usePlayback(last, 350)
    const pose = fit?.poses[shown]

    // 벽이 화면의 축과 나란하도록 world의 방향을 쓰고, 직전 pose의 바로 아래 바닥을 원점으로 삼는다.
    const placed = useMemo(() => ready && ((p: Pose3): Pose3 => {
        const w = compose(ready.before, p)
        return {r: w.r, t: [w.t[0] - ready.before.t[0], w.t[1] - ready.before.t[1], w.t[2]]}
    }), [ready])
    const inside = (p: Vec3) => p[2] < CEILING
    const target = useMemo<SpaceItems>(() => ready && placed ? {
        target: {
            kind: "points", radius: 0.045, color: palette.particle,
            points: ready.target.map((p) => act(placed({r: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0]}), p)).filter(inside),
        },
    } : {}, [ready, placed, palette])
    const walls = useMemo<SpaceItems>(() => {
        if (!ready || !loaded) return {}
        const [x, y] = ready.before.t
        const faces = facesOf(loaded).map((f) => f.map((p): Vec3 => [p[0] - x, p[1] - y, p[2]]))
        return {walls: {kind: "solid", faces: clipped(faces, GROUND.width / 2), color: palette.wall}}
    }, [ready, loaded, palette])
    const moving = useMemo<SpaceItems>(() => {
        if (!ready || !placed || !pose || !fit) return {}
        const now = placed(pose)
        const [x, y, z] = rotate(ready.before.r, fit.direction)
        const size = Math.hypot(x, y, z)
        const from: Vec3 = [now.t[0], now.t[1], 1.6]
        const tip = (s: number): Vec3 => [from[0] + s * x / size, from[1] + s * y / size, from[2] + s * z / size]
        const barbs = (s: number): Segment[] => [-1, 1].map((side): Segment =>
            [tip(s), [tip(0.85 * s)[0] - side * 0.25 * y / size, tip(0.85 * s)[1] + side * 0.25 * x / size, tip(0.85 * s)[2]]])
        return {
            source: {kind: "points", points: ready.source.map((p) => act(now, p)).filter(inside), radius: 0.045, color: palette.pick},
            free: fit.rank < 6 && size > 0.5 && {
                kind: "lines", width: 0.08, color: palette.landmark, pairs: [[tip(-3), tip(3)], ...barbs(3), ...barbs(-3)],
            },
            robot: robotItem(standing(now), 0, palette.pick, true, lidarMast(now)),
        }
    }, [ready, placed, pose, fit, palette])

    const problem = missing ?? error
    if (problem) return <p className="text-sm text-muted text-center">{problem}</p>

    const colors: Record<ResidualKind, string> = {point_to_point: palette.landmark, point_to_plane: palette.map, gicp: palette.pick}
    const names: Record<ResidualKind, string> = {point_to_point: "point-to-point", point_to_plane: "point-to-plane", gicp: "GICP"}
    const dashes: Record<ResidualKind, string | undefined> = {point_to_point: "2 3", point_to_plane: "7 4", gicp: undefined}
    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            <Space key={knobs.place} items={{...walls, ...target, ...moving}} ground={GROUND} from={EYE[knobs.place]} target={TARGET} width={620}
                   label={t("two LiDAR scans, one moved by the estimated pose", "LiDAR 스캔 두 개와 추정한 pose로 옮긴 스캔")}/>
            <Legend items={[
                ["■", palette.wall, t("walls and obstacles", "벽과 장애물")],
                ["●", palette.particle, t("previous scan (target)", "직전 스캔 (target)")],
                ["●", palette.pick, t("new scan (source) at the current iterate", "지금 iterate의 pose로 옮긴 새 스캔 (source)")],
                ["↔", palette.landmark, t("direction left out of the update", "갱신에서 뺀 방향")],
            ]}/>
            <div className="text-center tabular-nums min-h-[3em]">
                {fit && t(
                    `${names[kind]}, iterate ${shown} of ${last}: position error ${(100 * fit.position[shown]).toFixed(1)} cm, rotation error ${(fit.rotation[shown] * RAD).toFixed(2)}°`,
                    `${names[kind]}, iterate ${shown} / ${last}: 위치 오차 ${(100 * fit.position[shown]).toFixed(1)} cm, 회전 오차 ${(fit.rotation[shown] * RAD).toFixed(2)}°`)}
                {fit && <><br/>{t(
                    `smallest eigenvalue of H, divided by the sum of weights: ${fit.weakest.toFixed(4)}. Directions updated: ${fit.rank} of 6`,
                    `H의 가장 작은 eigenvalue를 가중치의 합으로 나눈 값 ${fit.weakest.toFixed(4)}, 갱신한 방향 6개 중 ${fit.rank}개`)}</>}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                {KINDS.map((k) => <Choice key={k} chosen={k === kind} onClick={() => setKind(k)}>{names[k]}</Choice>)}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                {(["hall", "corridor"] as const).map((place) => (
                    <Choice key={place} chosen={place === knobs.place} onClick={() => change({place, step: START[place]})}>
                        {place === "hall" ? t("hall", "홀") : t("corridor", "복도")}
                    </Choice>
                ))}
                <span>{t("smallest eigenvalue that is updated", "갱신하는 가장 작은 eigenvalue")}</span>
                {LIMITS.map((v) => <Choice key={v} chosen={v === knobs.limit} onClick={() => change({limit: v})}>{v}</Choice>)}
            </div>
            <div className="w-full max-w-[460px] flex flex-col gap-1">
                <Slider label="iterate" value={shown} max={last} step={1} shown={`${shown}`} onChange={seek}/>
                <Slider label={t("scan", "스캔")} value={knobs.step} min={FIRST} max={LAST[knobs.place]} step={1} shown={`${(0.1 * knobs.step).toFixed(1)} s`}
                        onChange={(step) => change({step})}/>
                <Slider label={t("start offset", "시작 위치 차이")} value={knobs.forward} max={1.5} step={0.1} shown={`${knobs.forward.toFixed(1)} m`}
                        onChange={(forward) => change({forward})}/>
                <Slider label={t("start yaw", "시작 yaw 차이")} value={knobs.yaw} max={30} step={2} shown={`${knobs.yaw}°`} onChange={(yaw) => change({yaw})}/>
            </div>
            <LineChart height={210} at={Math.min(shown, SHOWN)} label={t("position error over the iterates of the three residuals", "세 residual의 iterate에 따른 위치 오차")}
                       x={{range: [0, SHOWN], ticks: [0, 10, 20, 30, 40], label: "iterate"}}
                       y={{range: [0.001, 10], ticks: [0.001, 0.01, 0.1, 1, 10], label: t("position error (m)", "위치 오차 (m)"), log: true}}
                       series={(ready?.fits ?? []).map((f) => ({
                           color: colors[f.kind], dash: dashes[f.kind],
                           points: f.position.slice(0, SHOWN + 1).map((e, k): [number, number] => [k, e]),
                       }))}/>
            <Legend items={KINDS.map((k): [string, string, string] => [k === "gicp" ? "━" : k === "point_to_plane" ? "╍" : "┅", colors[k], names[k]])}/>
        </div>
    )
}

export default ScanPairDemo
