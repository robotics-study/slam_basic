import {useMemo, useState} from "react";
import {ellipse} from "../../3d/ellipse";
import Field, {Ground, Layers, XY} from "../../3d/Field";
import {
    odometryCovariance, sampleOdometry, sampleVelocity, Velocity, velocityCovariance, velocityMotion,
} from "../../../libs/algorithms/motion-models";
import {poseCompose} from "../../../libs/geometry";
import {zeros} from "../../../libs/leastSquares";
import {PoseEstimate, propagate} from "../../../libs/poseGaussian";
import {Rng} from "../../../libs/rng";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider, usePlayback} from "./controls";

// 같은 명령을 여러 번 실행했을 때 로봇이 도달하는 pose의 sample과, 1차로 전파한 covariance의 타원을 비교한다.

const GROUND: Ground = {width: 48, height: 32, resolution: 0.25, origin: [0, 0]}
const SAMPLES = 500
const TRAIL_EVERY = 4       // 지나온 구름을 몇 스텝마다 남길지
const JACKAL = 0.7

type ModelName = "velocity" | "odometry"
type PathName = "straight" | "arc" | "corner"

const steps = (n: number, v: number, w: number): Velocity[] => Array.from({length: n}, () => ({v, w, dt: 1}))
const PATHS: Record<PathName, {start: Pose; commands: Velocity[]}> = {
    straight: {start: [1.2, 4, 0], commands: steps(12, 0.75, 0)},
    arc: {start: [2, 1, 0], commands: steps(12, 0.75, 0.13)},
    corner: {start: [2.5, 1.5, 0], commands: [...steps(5, 0.9, 0), ...steps(2, 0, Math.PI / 4), ...steps(5, 0.9, 0)]},
}

interface Run {
    clouds: Pose[][]            // clouds[k]는 k스텝 뒤의 sample
    predicted: PoseEstimate[]
}

function simulate(path: PathName, model: ModelName, turning: number, driving: number, seed: number): Run {
    const {start, commands} = PATHS[path]
    const [r, s] = [turning * turning, driving * driving]
    const velocityNoise = [s, s, r, r, r / 4, r / 4]
    const odometryNoise = [r, r, s, s]
    const rng = new Rng(seed)
    const clouds: Pose[][] = [Array.from({length: SAMPLES}, () => start)]
    const predicted: PoseEstimate[] = [{pose: start, covariance: zeros(3, 3)}]
    for (const u of commands) {
        const motion = velocityMotion(u)
        const [draw, q] = model === "velocity"
            ? [(p: Pose) => sampleVelocity(p, u, velocityNoise, rng), velocityCovariance(u, velocityNoise)]
            : [(p: Pose) => sampleOdometry(p, motion, odometryNoise, rng), odometryCovariance(motion, odometryNoise)]
        clouds.push(clouds[clouds.length - 1].map(draw))
        predicted.push(propagate(predicted[predicted.length - 1], motion, q))
    }
    return {clouds, predicted}
}

// 2σ 타원 안에 든 sample의 비율. 위치가 Gaussian이면 1 − e⁻² ≈ 86.5%다. 타원이 선분으로 줄면 정의되지 않는다.
function shareInside(cloud: Pose[], {pose, covariance: p}: PoseEstimate): number | null {
    const det = p[0][0] * p[1][1] - p[0][1] * p[0][1]
    if (det <= 1e-9 * p[0][0] * p[1][1]) return null
    const inside = cloud.filter(([x, y]) => {
        const [dx, dy] = [x - pose[0], y - pose[1]]
        return (p[1][1] * dx * dx - 2 * p[0][1] * dx * dy + p[0][0] * dy * dy) / det <= 4
    })
    return inside.length / cloud.length
}

const MotionDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [model, setModel] = useState<ModelName>("odometry")
    const [path, setPath] = useState<PathName>("straight")
    const [turning, setTurning] = useState(0.12)
    const [driving, setDriving] = useState(0.05)
    const [seed, setSeed] = useState(1)

    const run = useMemo(() => simulate(path, model, turning, driving, seed), [path, model, turning, driving, seed])
    const last = run.clouds.length - 1
    const {box, shown, playing, toggle, replay, seek} = usePlayback(last, 260)
    const now = run.predicted[shown]
    const cloud = run.clouds[shown]

    const layers = useMemo<Layers>(() => {
        const past = run.clouds.flatMap((_, k) => k > 0 && k < shown && k % TRAIL_EVERY === 0 ? [k] : [])
        const xy = ([x, y]: Pose): XY => [x, y]
        // 스텝마다 호를 나누어 그려 꺾은선으로 보이지 않게 한다.
        const {start, commands} = PATHS[path]
        const line: XY[] = [xy(start)]
        let at = start
        commands.slice(0, shown).forEach((u) => {
            for (let k = 1; k <= 6; k++) line.push(xy(poseCompose(at, velocityMotion({...u, dt: k / 6}))))
            at = poseCompose(at, velocityMotion(u))
        })
        return {
            path: {kind: "line", points: line, width: 0.04, dash: [0.14, 0.11], z: 0.02, color: palette.gt, opacity: 0.8},
            ...Object.fromEntries(past.flatMap((k) => [
                [`cloud ${k}`, {
                    kind: "dots", points: run.clouds[k].map(xy), radius: 0.025, z: 0.02,
                    color: palette.particle, opacity: 0.45,
                }],
                [`ellipse ${k}`, {
                    kind: "segments", width: 0.03, z: 0.03, color: palette.wrong, opacity: 0.6,
                    pairs: ellipse(xy(run.predicted[k].pose), run.predicted[k].covariance),
                }],
            ] as Array<[string, Layers[string]]>)),
            cloud: {kind: "dots", points: cloud.map(xy), radius: 0.035, z: 0.03, color: palette.particle, opacity: 0.9},
            ellipse: {
                kind: "segments", width: 0.05, z: 0.04, color: palette.wrong,
                pairs: ellipse(xy(now.pose), now.covariance),
            },
            robot: {kind: "robot", pose: now.pose, length: JACKAL},
        }
    }, [run, shown, path, cloud, now, palette])

    const mean = [0, 1].map((axis) => cloud.reduce((sum, p) => sum + p[axis], 0) / cloud.length)
    const share = shareInside(cloud, now)
    const restart = (change: () => void) => {
        change()
        replay()
    }
    const models: Array<[ModelName, string]> = [["odometry", "odometry"], ["velocity", "velocity"]]
    const paths: Array<[PathName, string]> = [
        ["straight", t("straight", "직진")], ["arc", t("arc", "호")], ["corner", t("turn on the spot", "제자리 회전")],
    ]

    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Field ground={GROUND} width={620} layers={layers}
                   label={t("samples of the motion model along a driven path, with the first-order ellipse",
                       "주행 경로를 따라 motion model에서 뽑은 sample과 1차 근사의 타원")}/>
            <Legend items={[
                ["- -", palette.gt, t("path without noise", "noise가 없을 때의 경로")],
                ["●", palette.particle, t(`${SAMPLES} samples`, `sample ${SAMPLES}개`)],
                ["◯", palette.wrong, t("first-order covariance, 2σ", "1차 근사 covariance, 2σ")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("step", "스텝")} value={shown} max={last} step={1} shown={`${shown} / ${last}`} onChange={seek}/>
                <Slider label={t("rotation", "회전")} value={turning} max={0.3} step={0.01} shown={turning.toFixed(2)} onChange={setTurning}/>
                <Slider label={t("translation", "이동")} value={driving} max={0.3} step={0.01} shown={driving.toFixed(2)} onChange={setDriving}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                <Choice chosen={false} onClick={() => setSeed(seed + 1)}>{t("draw new samples", "sample 다시 뽑기")}</Choice>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>motion model</span>
                {models.map(([key, label]) => (
                    <Choice key={key} chosen={key === model} onClick={() => setModel(key)}>{label}</Choice>
                ))}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>{t("path", "경로")}</span>
                {paths.map(([key, label]) => (
                    <Choice key={key} chosen={key === path} onClick={() => restart(() => setPath(key))}>{label}</Choice>
                ))}
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>{t("samples inside the ellipse", "타원 안의 sample")}</th>
                        <th>{t("if Gaussian", "Gaussian일 때")}</th>
                        <th>{t("mean of the samples to the path end (m)", "sample 평균과 경로 끝의 거리 (m)")}</th>
                    </tr></thead>
                    <tbody><tr>
                        <td>{share === null ? "–" : `${(100 * share).toFixed(1)}%`}</td>
                        <td>86.5%</td>
                        <td>{Math.hypot(mean[0] - now.pose[0], mean[1] - now.pose[1]).toFixed(2)}</td>
                    </tr></tbody>
                </table>
            </div>
        </div>
    )
}

export default MotionDemo
