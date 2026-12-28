import {useMemo, useState} from "react";
import Space, {frustum, Segment, SpaceItems} from "../../3d/Space";
import {boardCorners, calibrate, Distortion, Intrinsics, NO_DISTORTION, observeBoard} from "../../../libs/algorithms/camera-model";
import {OPTICAL} from "../../../libs/camera";
import {Rng} from "../../../libs/rng";
import {act, compose, fromDegrees} from "../../../libs/se3";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose3, Vec3, Vec6} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "../foundations/controls";

// checkerboard를 여러 자세로 찍어 Zhang의 방법으로 calibration한다. board의 수와 기울기를 바꾸어 추정 오차를 비교한다.

const TRUE: Intrinsics = {fx: 420, fy: 420, cx: 320, cy: 240}
const [COLS, ROWS, SQUARE] = [8, 6, 0.1]
const CORNERS = boardCorners(COLS, ROWS, SQUARE)
// T_camera_board [x, y, z, roll, pitch, yaw (도)].
const VIEWS: Vec6[] = [
    [0.05, 0, 1.0, 25, 0, 0], [-0.1, 0.05, 1.1, 0, 30, 5], [0, -0.1, 1.0, -30, 10, 0], [0.1, 0, 1.2, 5, -35, -10],
    [0, 0, 0.9, 20, 20, 30], [-0.05, -0.05, 1.0, -20, -25, 10], [0.1, 0.1, 1.1, 30, -10, -20], [-0.1, 0, 0.95, -10, 35, 0],
]
const CAMERA: Pose3 = {r: OPTICAL.r, t: [0, 0, 0.75]}
const EYE: Vec3 = [-1.7, -2.9, 1.2]
const TARGET: Vec3 = [0.6, 0, 0.7]

const CalibrationDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [count, setCount] = useState(5)
    const [tilt, setTilt] = useState(1)
    const [sigma, setSigma] = useState(0.3)
    const [k1, setK1] = useState(-0.25)
    const [seed, setSeed] = useState(1)

    const run = useMemo(() => {
        const lens: Distortion = {...NO_DISTORTION, k1}
        const rng = new Rng(seed)
        const boards = VIEWS.slice(0, count).map(([x, y, z, roll, pitch, yaw]) =>
            fromDegrees([x, y, z, tilt * roll, tilt * pitch, yaw]))
        return {boards, found: calibrate(CORNERS, boards.map((b) => observeBoard(TRUE, lens, b, CORNERS, sigma, rng)))}
    }, [count, tilt, sigma, k1, seed])

    const shades = useMemo(() => [palette.particle, palette.est, palette.landmark, palette.map, palette.pick, palette.wrong,
                                  palette.mark, palette.hit], [palette])
    const items = useMemo<SpaceItems>(() => ({
        camera: {kind: "lines", width: 0.01, color: palette.gt, pairs: frustum(CAMERA, {...TRUE, width: 640, height: 480}, 0.25)},
        ...Object.fromEntries(run.boards.map((board, k) => {
            const pose = compose(CAMERA, board)
            const at = (c: number, r: number): Vec3 => act(pose, [SQUARE * (c - 0.5 * (COLS - 1)), SQUARE * (r - 0.5 * (ROWS - 1)), 0])
            const lines: Segment[] = [
                ...Array.from({length: COLS}, (_, c): Segment => [at(c, 0), at(c, ROWS - 1)]),
                ...Array.from({length: ROWS}, (_, r): Segment => [at(0, r), at(COLS - 1, r)]),
            ]
            return [`board ${k}`, {kind: "lines", pairs: lines, width: 0.007, color: shades[k]}]
        })),
    }), [run, palette, shades])

    const {found} = run
    const rows: Array<[string, number, number | null, number | null, number | null, number]> = [
        ["fx", TRUE.fx, found && found.closedForm.fx, found && found.intrinsics.fx, found && found.sigma[0], 1],
        ["fy", TRUE.fy, found && found.closedForm.fy, found && found.intrinsics.fy, found && found.sigma[1], 1],
        ["cx", TRUE.cx, found && found.closedForm.cx, found && found.intrinsics.cx, found && found.sigma[2], 1],
        ["cy", TRUE.cy, found && found.closedForm.cy, found && found.intrinsics.cy, found && found.sigma[3], 1],
        ["k1", k1, null, found && found.distortion.k1, found && found.sigma[4], 3],
        ["k2", 0, null, found && found.distortion.k2, found && found.sigma[5], 3],
    ]
    const show = (value: number | null, digits: number) => value === null ? "–" : value.toFixed(digits)

    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Space items={items} from={EYE} target={TARGET} width={620}
                   label={t("a camera and the poses of the checkerboard in front of it", "카메라와 그 앞에 놓인 checkerboard의 자세들")}/>
            <Legend items={[
                ["—", palette.gt, t("camera", "카메라")],
                ["▦", palette.particle, t("checkerboards, 8 × 6 corners, 0.1 m apart", "checkerboard. 모서리 8 × 6개, 간격 0.1 m")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("views", "영상 수")} value={count} min={1} max={VIEWS.length} step={1} shown={String(count)} onChange={setCount}/>
                <Slider label={t("tilt", "기울기")} value={tilt} max={1} step={0.05} shown={`× ${tilt.toFixed(2)}`} onChange={setTilt}/>
                <Slider label={t("noise σ", "noise σ")} value={sigma} max={2} step={0.1} shown={`${sigma.toFixed(1)} px`} onChange={setSigma}/>
                <Slider label="k1" value={k1} min={-0.4} max={0.2} step={0.01} shown={k1.toFixed(2)} onChange={setK1}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={false} onClick={() => setSeed(seed + 1)}>{t("draw new noise", "noise 다시 뽑기")}</Choice>
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th/><th>{t("true", "참값")}</th><th>{t("closed form", "closed form")}</th><th>{t("refined", "refinement 후")}</th><th>{t("standard deviation", "계산한 σ")}</th>
                    </tr></thead>
                    <tbody>{rows.map(([name, truth, closed, refined, deviation, digits]) => (
                        <tr key={name}>
                            <td>{name}</td><td>{show(truth, digits)}</td><td>{show(closed, digits)}</td><td>{show(refined, digits)}</td><td>{show(deviation, digits)}</td>
                        </tr>
                    ))}</tbody>
                </table>
            </div>
            <span>{found
                ? t(`reprojection error ${found.rms.toFixed(2)} px (root mean square)`, `reprojection error ${found.rms.toFixed(2)} px (root mean square)`)
                : t("These views do not determine the camera.", "이 영상들로는 카메라를 결정할 수 없습니다.")}</span>
        </div>
    )
}

export default CalibrationDemo
