import {useMemo, useState} from "react";
import Space, {frustum, imageCorners, SpaceItems} from "../../3d/Space";
import {groundOf} from "../../player/SlamField";
import {distort, Distortion, NO_DISTORTION, radiusLimit, toPixel} from "../../../libs/algorithms/camera-model";
import {cameraPose} from "../../../libs/camera";
import {act, actInverse, fromDegrees} from "../../../libs/se3";
import {hiddenBy} from "../../../libs/sim";
import {PALETTES} from "../../../libs/trace/timeline";
import {CameraConfig, Point, Vec3} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "../foundations/controls";
import ImagePlane, {ImageCurve, ImageMark} from "./ImagePlane";
import {Room, sightsOf, useRoom, wallsOf} from "./scene";

// 방 안에서 카메라를 옮기며 3D 점이 맺히는 픽셀을 본다. 북쪽 벽의 격자는 실제로 곧은 선이라 lens distortion이 휘게 한 양이
// 그대로 보인다.

const EYE: Vec3 = [-5.5, -7, 7]
const TARGET: Vec3 = [3.7, 3.2, 0.7]
const DEPTH = 0.6                   // 그림에서 image plane을 놓는 깊이(m)
const WALL_Y = 6.24
const NEAR = 0.1

const range = (from: number, to: number, count: number): number[] =>
    Array.from({length: count}, (_, k) => from + (to - from) * k / (count - 1))

const WALL_LINES: Vec3[][] = [
    ...range(1, 6, 11).map((x) => range(0.2, 2.4, 19).map((z): Vec3 => [x, WALL_Y, z])),
    ...range(0.2, 2.4, 6).map((z) => range(1, 6, 41).map((x): Vec3 => [x, WALL_Y, z])),
]

const START = {x: 2.6, y: 1.5, height: 0.8, yaw: 80, pitch: 0, focal: 420, k1: -0.2, k2: 0}
const SIZES = {wide: {focal: 260, k1: -0.25, k2: 0.04}, tele: {focal: 700, k1: 0.15, k2: 0}}

// 벽의 선을 영상으로 옮긴다. 카메라 뒤에 있거나 다른 벽에 가리거나 렌즈 모델의 범위를 벗어난 곳에서 끊는다.
function wallCurves(room: Room, camera: CameraConfig, pose: ReturnType<typeof cameraPose>, lens: Distortion, color: string,
                    opacity: number): ImageCurve[] {
    const hidden = hiddenBy(room.grid)
    const limit = radiusLimit(lens)
    return WALL_LINES.flatMap((line) => {
        const runs: Point[][] = [[]]
        for (const point of line) {
            const p = actInverse(pose, point)
            const seen = p[2] > NEAR && Math.hypot(p[0], p[1]) / p[2] < Math.min(limit, 3) && !hidden(pose.t, point)
            if (seen) runs[runs.length - 1].push(toPixel(camera, lens, p))
            else if (runs[runs.length - 1].length > 0) runs.push([])
        }
        return runs.filter((run) => run.length > 1).map((points) => ({points, color, opacity, width: 2.5}))
    })
}

const CameraDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const {room, error} = useRoom()
    const [knobs, setKnobs] = useState(START)
    const [picked, setPicked] = useState<number | null>(null)
    const [ideal, setIdeal] = useState(true)
    const turn = (key: keyof typeof START) => (value: number) => setKnobs((old) => ({...old, [key]: value}))

    const view = useMemo(() => {
        if (!room) return null
        const camera: CameraConfig = {...room.camera, mount: undefined, fx: knobs.focal, fy: knobs.focal}
        const pose = cameraPose(fromDegrees([knobs.x, knobs.y, knobs.height, 0, knobs.pitch, knobs.yaw]), camera)
        const lens: Distortion = {...NO_DISTORTION, k1: knobs.k1, k2: knobs.k2}
        const limit = radiusLimit(lens)
        // distortion이 화면 안으로 끌어들인 점도 보이도록 넓은 화면에서 고른 뒤 픽셀로 자른다.
        const margin = 400
        const wide = {...camera, width: camera.width + 2 * margin, height: camera.height + 2 * margin,
                      cx: camera.cx + margin, cy: camera.cy + margin}
        const sights = sightsOf(room, wide, pose).flatMap(({id, p}) => {
            if (Math.hypot(p[0], p[1]) / p[2] >= limit) return []
            const pixel = toPixel(camera, lens, p)
            const inside = pixel[0] >= 0 && pixel[0] < camera.width && pixel[1] >= 0 && pixel[1] < camera.height
            return inside ? [{id, p, pixel}] : []
        })
        return {camera, pose, lens, sights}
    }, [room, knobs])

    // 고른 점이 화면을 벗어나면 가장 가운데에 있는 점을 보여 준다.
    const chosen = useMemo(() => {
        if (!view || view.sights.length === 0) return null
        const {cx, cy} = view.camera
        const off = ({pixel: [u, v]}: {pixel: Point}) => Math.hypot(u - cx, v - cy)
        return view.sights.find((s) => s.id === picked)
            ?? view.sights.reduce((best, s) => Math.abs(off(s) - 180) < Math.abs(off(best) - 180) ? s : best)
    }, [view, picked])

    const items = useMemo<SpaceItems>(() => {
        if (!room || !view) return {}
        const {camera, pose, sights} = view
        const seen = new Set(sights.map((s) => s.id))
        return {
            walls: wallsOf(room.grid, palette.wall),
            grid: {kind: "lines", pairs: WALL_LINES.map((l) => [l[0], l[l.length - 1]]), width: 0.015, color: palette.map, opacity: 0.6},
            points: {
                kind: "points", points: room.points, radius: 0.045, color: palette.mark,
                tints: room.points.map((_, k) => seen.has(k) ? palette.particle : palette.beam),
            },
            screen: {kind: "faces", polygons: [imageCorners(pose, camera, DEPTH)], color: palette.est, opacity: 0.25},
            camera: {kind: "lines", pairs: frustum(pose, camera, DEPTH), width: 0.03, color: palette.est},
            ray: chosen && {kind: "lines", pairs: [[pose.t, room.points[chosen.id]]], width: 0.025, color: palette.wrong},
            hit: chosen && {
                kind: "points", radius: 0.07, color: palette.wrong,
                points: [room.points[chosen.id], act(pose, [chosen.p[0] / chosen.p[2] * DEPTH, chosen.p[1] / chosen.p[2] * DEPTH, DEPTH])],
            },
        }
    }, [room, view, chosen, palette])

    if (error) return <p className="text-sm text-center text-muted py-8">{t("The room could not be loaded", "방을 불러오지 못했습니다")}: <code>{error}</code></p>
    if (!room || !view) return <div className="w-full aspect-[16/10] max-w-[620px] mx-auto"/>

    const {camera, pose, lens, sights} = view
    const curves = [
        ...ideal ? wallCurves(room, camera, pose, NO_DISTORTION, palette.mark, 0.5) : [],
        ...wallCurves(room, camera, pose, lens, palette.map, 0.95),
    ]
    const marks: ImageMark[] = [
        ...sights.map(({id, pixel}): ImageMark => ({at: pixel, color: palette.particle, id})),
        ...chosen ? [{at: chosen.pixel, color: palette.wrong, ring: true}] : [],
    ]
    const bent = chosen && distort(lens, chosen.p[0] / chosen.p[2], chosen.p[1] / chosen.p[2])
    const pair = (a: number, b: number, digits: number) => `(${a.toFixed(digits)}, ${b.toFixed(digits)})`

    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Space items={items} ground={groundOf(room.grid)} from={EYE} target={TARGET} width={620}
                   label={t("a camera in the room with its image plane and the points it sees", "방 안의 카메라와 image plane, 카메라에 보이는 점")}/>
            <ImagePlane width={camera.width} height={camera.height} marks={marks} curves={curves} onPick={setPicked}
                        caption={t("image of the camera, 640 × 480 pixels (click a point)", "카메라의 영상, 640 × 480 픽셀 (점을 눌러 고른다)")}/>
            <Legend items={[
                ["●", palette.particle, t("points in the image", "영상에 맺힌 점")],
                ["—", palette.map, t("straight lines on the wall", "벽 위의 곧은 선")],
                ["—", palette.mark, t("the same lines without distortion", "distortion이 없을 때의 같은 선")],
                ["●", palette.wrong, t("selected point and its ray", "고른 점과 그 광선")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label="x" value={knobs.x} min={0.6} max={7.2} step={0.1} shown={`${knobs.x.toFixed(1)} m`} onChange={turn("x")}/>
                <Slider label="y" value={knobs.y} min={0.6} max={5.0} step={0.1} shown={`${knobs.y.toFixed(1)} m`} onChange={turn("y")}/>
                <Slider label={t("height", "높이")} value={knobs.height} min={0.2} max={2.4} step={0.1} shown={`${knobs.height.toFixed(1)} m`} onChange={turn("height")}/>
                <Slider label="yaw" value={knobs.yaw} min={-180} max={180} step={5} shown={`${knobs.yaw}°`} onChange={turn("yaw")}/>
                <Slider label="pitch" value={knobs.pitch} min={-45} max={45} step={5} shown={`${knobs.pitch}°`} onChange={turn("pitch")}/>
                <Slider label={t("focal length", "focal length")} value={knobs.focal} min={200} max={900} step={20} shown={`${knobs.focal} px`} onChange={turn("focal")}/>
                <Slider label="k1" value={knobs.k1} min={-0.4} max={0.4} step={0.01} shown={knobs.k1.toFixed(2)} onChange={turn("k1")}/>
                <Slider label="k2" value={knobs.k2} min={-0.1} max={0.1} step={0.01} shown={knobs.k2.toFixed(2)} onChange={turn("k2")}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={false} onClick={() => setKnobs({...knobs, k1: 0, k2: 0})}>{t("no distortion", "distortion 없음")}</Choice>
                <Choice chosen={false} onClick={() => setKnobs({...knobs, ...SIZES.wide})}>wide-angle</Choice>
                <Choice chosen={false} onClick={() => setKnobs({...knobs, ...SIZES.tele})}>telephoto</Choice>
                <Choice chosen={false} onClick={() => { setKnobs(START); setPicked(null) }}>{t("reset", "초기화")}</Choice>
                <Choice chosen={ideal} onClick={() => setIdeal(!ideal)}>{t("show undistorted lines", "distortion 없는 선 표시")}</Choice>
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>{t("camera frame (m)", "카메라 좌표 (m)")}</th><th>{t("normalized", "normalized 좌표")}</th>
                        <th>{t("behind the lens", "렌즈를 지난 좌표")}</th><th>{t("pixel", "픽셀")}</th>
                    </tr></thead>
                    <tbody><tr>
                        <td>{chosen ? `(${chosen.p.map((v) => v.toFixed(2)).join(", ")})` : "–"}</td>
                        <td>{chosen ? pair(chosen.p[0] / chosen.p[2], chosen.p[1] / chosen.p[2], 3) : "–"}</td>
                        <td>{bent ? pair(bent[0], bent[1], 3) : "–"}</td>
                        <td>{chosen ? pair(chosen.pixel[0], chosen.pixel[1], 1) : "–"}</td>
                    </tr></tbody>
                </table>
            </div>
        </div>
    )
}

export default CameraDemo
