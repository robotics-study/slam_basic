import {useDeferredValue, useMemo, useState} from "react";
import Space, {frustum, SpaceItems} from "../../3d/Space";
import {groundOf} from "../../player/SlamField";
import {
    constraintSingularValues, decompose, epipolarLine, essentialFromPose, estimateRelativePose, pointsInFront,
} from "../../../libs/algorithms/epipolar-geometry";
import {angleBetween} from "../../../libs/algorithms/lie-groups";
import {Mat3} from "../../../libs/algorithms/dlt";
import {triangulate} from "../../../libs/algorithms/triangulation";
import {cameraPose} from "../../../libs/camera";
import {Rng} from "../../../libs/rng";
import {act, compose, fromDegrees, IDENTITY, inverse, transpose} from "../../../libs/se3";
import {PALETTES} from "../../../libs/trace/timeline";
import {CameraConfig, Point, Pose3, Vec3} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "../foundations/controls";
import ImagePlane, {ImageCurve, ImageMark, lineAcross} from "./ImagePlane";
import {normalizedOf, Room, sightsOf, useRoom, wallsOf} from "./scene";

// 방을 찍은 두 영상의 matching에서 relative pose를 추정한다. 고른 점의 epipolar plane과 epipolar line, essential matrix의 네 해,
// 정해지지 않는 scale을 함께 보인다.

const EYE: Vec3 = [-5.5, -7, 7]
const TARGET: Vec3 = [3.7, 3.2, 0.7]
const THRESHOLD = 1.5       // Sampson distance의 한계(px)
const MAX_TRIALS = 250
const FAR = 14              // 이보다 먼 복원점은 그리지 않는다(m)
const ORIGIN: Pose3 = {r: IDENTITY, t: [0, 0, 0]}

interface Knobs {
    sideways: number
    forward: number
    turn: number
    noise: number
    outliers: number
    plane: boolean
    seed: number
}

const START: Knobs = {sideways: 0.8, forward: 0.1, turn: 10, noise: 0.5, outliers: 0.2, plane: false, seed: 1}

interface Match {
    id: number
    p: Point        // 첫 영상의 픽셀
    q: Point
    wrong: boolean
}

const norm = (v: Vec3) => Math.hypot(v[0], v[1], v[2])

function observe(room: Room, knobs: Knobs) {
    const camera: CameraConfig = room.camera
    const first = cameraPose(fromDegrees([2.6, 1.5, 0, 0, 0, 80]), camera)
    // yaw가 90°이면 카메라의 오른쪽은 world의 +x, 앞은 +y다.
    const second = cameraPose(fromDegrees([2.6 + knobs.sideways, 1.5 + knobs.forward, 0, 0, 0, 80 + knobs.turn]), camera)
    const right = new Map(sightsOf(room, camera, second).map((s) => [s.id, s.pixel]))
    const rng = new Rng(knobs.seed)
    const noisy = ([u, v]: Point): Point => [u + rng.gaussian(0, knobs.noise), v + rng.gaussian(0, knobs.noise)]
    const matches = sightsOf(room, camera, first).flatMap(({id, pixel}): Match[] => {
        const other = right.get(id)
        if (!other || (knobs.plane && room.points[id][1] < 6.2)) return []
        const wrong = rng.uniform01() < knobs.outliers
        return [{id, p: noisy(pixel), q: wrong ? [rng.uniform01() * camera.width, rng.uniform01() * camera.height] : noisy(other), wrong}]
    })
    return {camera, first, second, truth: compose(inverse(second), first), matches}
}

function solve(room: Room, knobs: Knobs) {
    const seen = observe(room, knobs)
    const p = seen.matches.map((m) => normalizedOf(seen.camera, m.p)), q = seen.matches.map((m) => normalizedOf(seen.camera, m.q))
    const found = estimateRelativePose(p, q, THRESHOLD / seen.camera.fx, new Rng(knobs.seed + 100), 0.99, MAX_TRIALS)
    if (!found) return {...seen, p, q, found: null}
    const [a, b] = [found.inliers.map((i) => p[i]), found.inliers.map((i) => q[i])]
    const essential = essentialFromPose(found.refined)
    const poses = decompose(essential)
    return {...seen, p, q, found: {...found, essential, poses, inFront: pointsInFront(poses, a, b), smallest: constraintSingularValues(a, b)}}
}

const EpipolarDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const {room, error} = useRoom()
    const [knobs, setKnobs] = useState(START)
    const [picked, setPicked] = useState<number | null>(null)
    const [candidate, setCandidate] = useState<number | null>(null)
    const [scale, setScale] = useState(1)
    // 추정은 수십 ms가 걸리므로 슬라이더의 움직임보다 늦게 따라오게 한다.
    const settled = useDeferredValue(knobs)
    const run = useMemo(() => room && solve(room, settled), [room, settled])
    const change = (part: Partial<Knobs>) => {
        setKnobs((old) => ({...old, ...part}))
        setCandidate(null)
    }

    const best = run?.found ? run.found.inFront.indexOf(Math.max(...run.found.inFront)) : 0
    const chosen = candidate ?? best
    const match = run ? run.matches.find((m) => m.id === picked) ?? run.matches.find((m) => !m.wrong) ?? null : null

    // 고른 해로 복원한 점과 둘째 카메라. baseline의 길이는 알 수 없으므로 실제 길이의 scale배로 가정한다.
    const rebuilt = useMemo(() => {
        if (!run?.found) return null
        const length = scale * norm(run.truth.t)
        const pose = run.found.poses[chosen]
        const cameras = [ORIGIN, inverse(pose)]
        const points = run.found.inliers.flatMap((i): Vec3[] => {
            const x = triangulate(cameras, [run.p[i], run.q[i]])
            if (!x) return []
            const grown: Vec3 = [length * x[0], length * x[1], length * x[2]]
            return norm(grown) < FAR ? [act(run.first, grown)] : []
        })
        const {r, t: center} = cameras[1]
        return {points, camera: compose(run.first, {r, t: [length * center[0], length * center[1], length * center[2]]})}
    }, [run, chosen, scale])

    const items = useMemo<SpaceItems>(() => {
        if (!room || !run) return {}
        const {camera, first, second, matches} = run
        const point = match && room.points[match.id]
        return {
            walls: wallsOf(room.grid, palette.wall),
            points: {kind: "points", points: matches.map((m) => room.points[m.id]), radius: 0.045, color: palette.mark},
            plane: point && {kind: "faces", polygons: [[first.t, second.t, point]], color: palette.landmark, opacity: 0.3},
            rays: point && {kind: "lines", pairs: [[first.t, point], [second.t, point], [first.t, second.t]], width: 0.02, color: palette.landmark},
            first: {kind: "lines", pairs: frustum(first, camera, 0.5), width: 0.03, color: palette.gt},
            second: {kind: "lines", pairs: frustum(second, camera, 0.5), width: 0.03, color: palette.mark},
            rebuilt: rebuilt && {kind: "points", points: rebuilt.points, radius: 0.05, color: palette.particle},
            estimate: rebuilt && {kind: "lines", pairs: frustum(rebuilt.camera, camera, 0.5), width: 0.035, color: palette.particle},
            chosen: point && {kind: "points", points: [point], radius: 0.09, color: palette.landmark},
        }
    }, [room, run, match, rebuilt, palette])

    if (error) return <p className="text-sm text-center text-muted py-8">{t("The room could not be loaded", "방을 불러오지 못했습니다")}: <code>{error}</code></p>
    if (!room || !run) return <div className="w-full aspect-[16/10] max-w-[620px] mx-auto"/>

    const {camera, matches, truth, found} = run
    const inliers = new Set(found?.inliers.map((i) => matches[i].id))
    const marks = (side: "p" | "q"): ImageMark[] => [
        ...matches.map((m): ImageMark => ({at: m[side], id: m.id, color: inliers.has(m.id) ? palette.particle : palette.wrong})),
        ...match ? [{at: match[side], color: palette.landmark, ring: true}] : [],
    ]
    // normalized 좌표의 직선 a x + b y + c = 0을 픽셀로 옮긴다.
    const line = (e: Mat3, at: Point, color: string, dash?: string): ImageCurve => {
        const [a, b, c] = epipolarLine(e, at)
        const [u, v] = [a / camera.fx, b / camera.fy]
        return {points: lineAcross([u, v, c - u * camera.cx - v * camera.cy], camera.width, camera.height), color, dash}
    }
    const actual = essentialFromPose(truth)
    const lines = (side: "p" | "q"): ImageCurve[] => {
        if (!match) return []
        const [other, turned] = side === "q" ? [match.p, (e: Mat3) => e] : [match.q, transpose]
        const from = normalizedOf(camera, other)
        return [
            line(turned(actual), from, palette.mark, "12 8"),
            ...found ? [line(turned(found.essential), from, palette.particle)] : [],
        ]
    }
    const baseline = norm(truth.t)
    const direction = found && baseline > 0
        ? Math.acos(Math.max(-1, Math.min(1, found.refined.t.reduce((sum, x, k) => sum + x * truth.t[k], 0) / baseline))) * 180 / Math.PI
        : null

    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Space items={items} ground={groundOf(room.grid)} from={EYE} target={TARGET} width={620}
                   label={t("two cameras in the room, the epipolar plane of one point and the reconstruction", "방 안의 두 카메라와 한 점의 epipolar plane, 복원한 점")}/>
            <div className="flex flex-wrap justify-center gap-2 w-full">
                <ImagePlane width={camera.width} height={camera.height} marks={marks("p")} curves={lines("p")} onPick={setPicked}
                            caption={t("first image (click a point)", "첫 영상 (점을 눌러 고른다)")}/>
                <ImagePlane width={camera.width} height={camera.height} marks={marks("q")} curves={lines("q")} onPick={setPicked}
                            caption={t("second image", "둘째 영상")}/>
            </div>
            <Legend items={[
                ["●", palette.particle, t("inlier; reconstructed point and camera", "inlier, 복원한 점과 카메라")],
                ["●", palette.wrong, t("rejected match", "버린 matching")],
                ["●", palette.landmark, t("selected match and its epipolar plane", "고른 matching과 그 epipolar plane")],
                ["—", palette.particle, t("estimated epipolar line", "추정한 epipolar line")],
                ["- -", palette.mark, t("true epipolar line; gray in the room: true points and second camera", "실제 epipolar line. 방 안의 회색은 실제 점과 둘째 카메라")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("sideways", "옆으로")} value={knobs.sideways} min={-1} max={2} step={0.1} shown={`${knobs.sideways.toFixed(1)} m`} onChange={(v) => change({sideways: v})}/>
                <Slider label={t("forward", "앞으로")} value={knobs.forward} min={-0.5} max={2} step={0.1} shown={`${knobs.forward.toFixed(1)} m`} onChange={(v) => change({forward: v})}/>
                <Slider label={t("turn", "회전")} value={knobs.turn} min={-30} max={40} step={2} shown={`${knobs.turn}°`} onChange={(v) => change({turn: v})}/>
                <Slider label={t("noise σ", "noise σ")} value={knobs.noise} max={2} step={0.1} shown={`${knobs.noise.toFixed(1)} px`} onChange={(v) => change({noise: v})}/>
                <Slider label={t("wrong pairs", "틀린 쌍")} value={knobs.outliers} max={0.4} step={0.05} shown={`${Math.round(100 * knobs.outliers)}%`} onChange={(v) => change({outliers: v})}/>
                <Slider label={t("assumed scale", "가정한 scale")} value={scale} min={0.5} max={1.5} step={0.05} shown={`× ${scale.toFixed(2)}`} onChange={setScale}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>{t("solution (pairs in front)", "해 (앞에 있는 쌍)")}</span>
                {[0, 1, 2, 3].map((k) => (
                    <Choice key={k} chosen={found !== null && k === chosen} onClick={() => setCandidate(k)}>
                        {k + 1} ({found ? found.inFront[k] : "–"})
                    </Choice>
                ))}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={!knobs.plane} onClick={() => change({plane: false})}>{t("all points", "모든 점")}</Choice>
                <Choice chosen={knobs.plane} onClick={() => change({plane: true})}>{t("one wall only", "벽 하나의 점만")}</Choice>
                <Choice chosen={knobs.sideways === 0 && knobs.forward === 0} onClick={() => change({sideways: 0, forward: 0})}>{t("rotation only", "회전만")}</Choice>
                <Choice chosen={false} onClick={() => change({seed: knobs.seed + 1})}>{t("draw new noise", "noise 다시 뽑기")}</Choice>
                <Choice chosen={false} onClick={() => { change(START); setScale(1); setPicked(null) }}>{t("reset", "초기화")}</Choice>
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>{t("inliers", "inlier")}</th><th>{t("samples", "표본 수")}</th><th>{t("rotation error", "회전 오차")}</th>
                        <th>{t("direction error of t", "t의 방향 오차")}</th><th>{t("three smallest singular values", "가장 작은 singular value 셋")}</th>
                    </tr></thead>
                    <tbody><tr>
                        <td>{found ? `${found.inliers.length} / ${matches.length}` : `– / ${matches.length}`}</td>
                        <td>{found ? found.trials.length : "–"}</td>
                        <td>{found ? `${(angleBetween(found.refined.r, truth.r) * 180 / Math.PI).toFixed(2)}°` : "–"}</td>
                        <td>{direction === null ? "–" : `${direction.toFixed(2)}°`}</td>
                        <td>{found ? found.smallest.slice(6).map((s) => s.toFixed(3)).join(", ") : "–"}</td>
                    </tr></tbody>
                </table>
            </div>
        </div>
    )
}

export default EpipolarDemo
