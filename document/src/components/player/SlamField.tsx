import {useMemo} from "react";
import Field, {Ground, Layers, RowCol, XY} from "../3d/Field";
import {ellipse} from "../3d/ellipse";
import {robotToWorld, worldToRobot} from "../../libs/geometry";
import {useTr} from "../../libs/i18n";
import {GridMap} from "../../libs/grid";
import {mixHex, PALETTES, SlamScene, trajectorySegments} from "../../libs/trace/timeline";
import {useTheme} from "../../libs/useTheme";

// SLAM 실행 하나를 3D로 보여 준다. 로봇은 앞쪽에 2D LiDAR를 단 Jackal이다. 실제 pose는 노란 로봇, 추정
// pose는 비쳐 보이는 로봇으로 겹쳐 그려 추정이 얼마나 어긋났는지 보이게 한다.
interface SlamFieldProps {
    map: GridMap;
    width: number;
    scene: SlamScene;
    // 이 seq 이하의 이벤트만 그린다 (누적 레이어).
    cutoff: number;
    // particle마다 지도를 가진 실행에서 따로 강조할 particle의 번호. 없으면 전체만 그린다.
    particle?: number;
    onPaintCell?: (row: number, col: number, occupied: boolean) => void;
}

const JACKAL = 0.508        // 몸체의 길이(m)
const LIDAR = 0.3           // 빔이 지나는 높이(m)
const WALL = 0.35
const BAR = 0.7             // belief가 가장 큰 셀의 막대 높이(m)

export const groundOf = ({width, height, resolution, origin}: GridMap): Ground => ({width, height, resolution, origin})

const sigmoid = (l: number): number => 1 / (1 + Math.exp(-l))

const until = <T extends {seq: number}>(items: T[], cutoff: number): T[] => items.filter((i) => i.seq <= cutoff)

const SlamField = ({map, width, scene, cutoff, particle, onPaintCell}: SlamFieldProps) => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const ground = useMemo(() => groundOf(map), [map])
    const span = Math.max(map.width, map.height) * map.resolution
    const thin = span / 420         // 화면에서 2 px쯤 되는 선의 폭
    const mapping = scene.mapDiffs.length > 0

    // 지도를 만드는 알고리즘에서는 실제 벽을 바닥에 깔아 두고, 추정한 occupied cell이 그 위로 자라게 한다.
    const walls = useMemo<Layers>(() => ({
        walls: {
            kind: "cells", height: mapping ? 0.03 : WALL, color: palette.wall,
            cells: map.occupied.flatMap((full, i): RowCol[] => full ? [[Math.floor(i / map.width), i % map.width]] : []),
        },
    }), [map, mapping, palette])

    const belief = until(scene.beliefs, cutoff).at(-1)
    const beliefLayer = useMemo<Layers>(() => {
        if (!belief) return {}
        // 전체 합이 1인 확률이라 넓게 퍼지면 셀마다 값이 아주 작다. 가장 큰 셀을 기준으로 높이를 정한다.
        const top = Math.max(1e-9, ...belief.cells.map(([, , p]) => p))
        const seen = belief.cells.filter(([, , p]) => p > 0.01 * top)
        return {belief: {
            kind: "cells", cells: seen.map(([r, c]): RowCol => [r, c]), height: seen.map(([, , p]) => BAR * p / top),
            tints: seen.map(([, , p]) => mixHex(palette.low, palette.particle, 0.3 + 0.7 * p / top)),
            color: palette.particle, opacity: 0.8,
        }}
    }, [belief, palette])

    // log-odds 지도: cutoff 이하 diff를 누적하고, occupancy 확률이 절반을 넘은 셀을 확률만큼 세운다.
    const diffs = until(scene.mapDiffs, cutoff).length
    const mapLayer = useMemo<Layers>(() => {
        if (diffs === 0) return {}
        const log = new Map<number, number>()
        for (const {cells} of scene.mapDiffs.slice(0, diffs)) {
            for (const [r, c, l] of cells) log.set(r * map.width + c, l)
        }
        const all = [...log].map(([i, l]) => ({cell: [Math.floor(i / map.width), i % map.width] as RowCol, p: sigmoid(l)}))
        const [full, free] = [all.filter(({p}) => p > 0.5), all.filter(({p}) => p <= 0.5)]
        const tint = ({p}: {p: number}) => mixHex(palette.low, palette.map, p)
        return {
            free: {kind: "cells", cells: free.map((c) => c.cell), tints: free.map(tint), color: palette.map, opacity: 0.75},
            full: {
                kind: "cells", cells: full.map((c) => c.cell), tints: full.map(tint), color: palette.map,
                height: full.map(({p}) => WALL * (2 * p - 1) + 0.04),
            },
        }
    }, [scene, diffs, map.width, palette])

    const steps = until(scene.steps, cutoff)
    const step = steps.at(-1)
    const poses = until(scene.posesEst, cutoff)
    const pose = until(scene.trajectories, cutoff).at(-1)?.poses.at(-1) ?? poses.at(-1)?.pose

    // 관측은 최신 스텝의 것만 그린다. 지난 관측은 지도 층이 이미 담고 있다.
    const scan = useMemo<Layers>(() => {
        if (!step) return {}
        const from: XY = [step.gt[0], step.gt[1]]
        return {
            beams: {
                kind: "segments", pairs: step.points.map((p): [XY, XY] => [from, p]), width: 0.5 * thin, z: LIDAR,
                color: palette.beam, opacity: 0.55,
            },
            hits: {kind: "dots", points: step.points, radius: 1.3 * thin, z: LIDAR, color: palette.hit},
        }
    }, [step, thin, palette])

    // registration 계열: 지금까지의 스캔을 추정 pose에 놓아 본다. 추정이 어긋난 만큼 점이 벽에서 벗어난다.
    const placed = useMemo<Layers>(() => {
        if (!["icp", "ndt"].includes(scene.algorithm)) return {}
        const points = scene.posesEst.slice(0, poses.length).flatMap(({pose: est}, k) => {
            const {gt, points: seen} = scene.steps[k]
            return seen.map((p) => robotToWorld(worldToRobot(p, gt), est))
        })
        return {placed: {kind: "dots", points, radius: thin, z: WALL + 0.01, color: palette.est, opacity: 0.7}}
    }, [scene, poses.length, thin, palette])

    // batch 추정이 나온 뒤에는 스텝마다의 추정(dead reckoning)을 비교용으로 옅게 남긴다.
    const batch = until(scene.trajectories, cutoff).length > 0
    const trails = useMemo<Layers>(() => ({
        gtTrail: {
            kind: "line", points: scene.steps.slice(0, steps.length).map(({gt}): XY => [gt[0], gt[1]]), width: 1.2 * thin,
            dash: [5 * thin, 4 * thin], color: palette.gt, opacity: 0.7,
        },
        estTrail: {
            kind: "line", points: scene.posesEst.slice(0, poses.length).map(({pose: p}): XY => [p[0], p[1]]),
            width: (batch ? 0.8 : 1.6) * thin, color: palette.est, opacity: batch ? 0.45 : 1,
        },
    }), [scene, steps.length, poses.length, batch, thin, palette])

    // particle은 로봇에 가리지 않도록 로봇 바로 위에 띄운다. Weight가 큰 particle일수록 짙다.
    const cloud = until(scene.clouds, cutoff).at(-1)
    const cloudLayer = useMemo<Layers>(() => {
        if (!cloud) return {}
        const {particles} = cloud
        return {cloud: {
            kind: "dots", points: particles.map(([x, y]): XY => [x, y]), radius: 1.4 * thin, z: 0.4, color: palette.particle,
            tints: particles.map(([, , , w]) => mixHex(palette.low, palette.particle, Math.min(1, 0.15 + w * particles.length))),
        }}
    }, [cloud, thin, palette])

    // trajectory를 추정하는 particle filter(ancestors를 내보낸다): 모든 particle의 trajectory와 landmark를 옅게 깔고, 고른 particle 하나를 짙게 세운다.
    // resampling으로 조상을 공유하는 구간은 한 줄로 겹친다.
    const own = until(scene.particleMaps, cutoff).at(-1)
    const clouds = until(scene.clouds, cutoff).length
    const hypotheses = useMemo<Layers>(() => {
        const history = scene.clouds.slice(0, clouds)
        if (clouds === 0 || !(own || history.some((c) => c.ancestors))) return {}
        const last = history[clouds - 1].particles
        const chosen = particle !== undefined && particle < last.length ? particle : undefined
        return {
            paths: {
                kind: "segments", pairs: trajectorySegments(history, last.keys()), width: 0.7 * thin, z: 0.03,
                color: palette.particle, opacity: 0.55,
            },
            maps: {kind: "dots", points: own?.maps.flat() ?? [], radius: 0.9 * thin, z: 0.05, color: palette.landmark, opacity: 0.7},
            pickPath: chosen !== undefined && {
                kind: "segments", pairs: trajectorySegments(history, [chosen]), width: 1.6 * thin, z: 0.05, color: palette.pick,
            },
            pickMap: chosen !== undefined && {
                kind: "posts", points: own?.maps[chosen] ?? [], radius: 1.3 * thin, height: 0.75, color: palette.pick,
            },
            pickPose: chosen !== undefined && {
                kind: "dots", points: [[last[chosen][0], last[chosen][1]]], radius: 2.6 * thin, z: 0.42, color: palette.pick,
            },
        }
    }, [scene, own, clouds, particle, thin, palette])

    // 실제 landmark와 추정한 landmark를 말뚝으로 세우고, 추정의 표준편차를 바닥의 십자로 그린다.
    const marks = until(scene.landmarkFrames, cutoff).at(-1)
    const landmarks = useMemo<Layers>(() => {
        // 지도를 아는 추정기에서는 실제 landmark가 곧 입력으로 받은 지도다.
        if (scene.algorithm === "ekf_localization")
            return {truth: {kind: "posts", points: scene.gtLandmarks, radius: 1.8 * thin, height: 0.6, color: palette.landmark}}
        const truth: Layers[string] = {kind: "posts", points: scene.gtLandmarks, radius: 2.4 * thin, height: 0.4, color: palette.mark, opacity: 0.55}
        if (!marks) return {truth}
        const spread = marks.estimated.flatMap(({x, y, sx, sy}): Array<[XY, XY]> =>
            sx === undefined || sy === undefined ? [] : [[[x - sx, y], [x + sx, y]], [[x, y - sy], [x, y + sy]]])
        return {
            truth,
            spread: {kind: "segments", pairs: spread, width: 1.2 * thin, color: palette.landmark},
            found: {
                kind: "posts", points: marks.estimated.map(({x, y}): XY => [x, y]), radius: 1.3 * thin, height: 0.6,
                color: palette.landmark,
            },
        }
    }, [scene, marks, thin, palette])

    // pose graph: 최적화 전에는 dead reckoning 위에, 그 뒤에는 지금 iterate의 trajectory 위에 제약 edge를 건다. robust
    // back end가 weight를 절반 아래로 낮춘 loop closure는 가늘고 옅게 그린다.
    const trajectory = until(scene.trajectories, cutoff).at(-1)
    const edges = until(scene.constraints, cutoff).length
    const graph = useMemo<Layers>(() => {
        if (edges === 0) return {}
        const nodes = (trajectory?.poses ?? scene.posesEst.slice(0, poses.length).map((p) => p.pose))
            .map((p): XY => [p[0], p[1]])
        const ready = scene.constraints.slice(0, edges).filter((c) => c.i < nodes.length && c.j < nodes.length)
        const pairs = (group: typeof ready) => group.map((c): [XY, XY] => [nodes[c.i], nodes[c.j]])
        const loops = ready.filter((c) => c.loop)
        const kept = (slot: number) => (trajectory?.weights?.[slot] ?? 1) > 0.5
        const closures = (correct: boolean, trusted: boolean) => ({
            kind: "segments" as const, z: 0.06, color: correct ? palette.loop : palette.wrong,
            pairs: pairs(loops.filter((c, slot) => c.correct === correct && kept(slot) === trusted)),
            width: (trusted ? 1.6 : 0.6) * thin, opacity: trusted ? 1 : 0.45,
        })
        return {
            odometry: {
                kind: "segments", pairs: pairs(ready.filter((c) => !c.loop)), width: thin, color: palette.beam, opacity: 0.6,
            },
            trajectory: trajectory && {kind: "line", points: nodes, width: 1.6 * thin, color: palette.est},
            loops: closures(true, true), loopsOff: closures(true, false),
            wrong: closures(false, true), wrongOff: closures(false, false),
        }
    }, [scene, trajectory, edges, poses.length, thin, palette])

    // x와 y의 상관까지 내놓는 추정기만 그린다. 상관을 빼면 타원의 방향이 틀린다.
    const latest = poses.at(-1)
    const uncertainty = useMemo<Layers>(() => {
        if (latest?.cov === undefined || latest.rho === undefined) return {}
        const [sx, sy] = latest.cov, sxy = latest.rho * sx * sy
        return {uncertainty: {
            kind: "segments", pairs: ellipse([latest.pose[0], latest.pose[1]], [[sx * sx, sxy], [sxy, sy * sy]]),
            width: 1.2 * thin, z: 0.05, color: palette.est,
        }}
    }, [latest, thin, palette])

    const robots = useMemo<Layers>(() => {
        // 실제 크기로 그리되, 아주 넓은 지도에서는 알아볼 수 있을 만큼 키운다.
        const length = Math.max(JACKAL, 0.035 * span)
        return {
            gt: step && {kind: "robot", pose: step.gt, length},
            est: pose && {kind: "robot", pose: [pose[0], pose[1], pose[2]], length, color: palette.est, ghost: true},
        }
    }, [step, pose, span, palette])

    return <Field ground={ground} width={width} label={t("the robot and its estimate on the map", "지도 위의 로봇과 추정")}
                  edit={onPaintCell && {occupied: map.occupied, onPaintCell}}
                  layers={{
                      ...mapLayer, ...walls, ...beliefLayer, ...trails, ...hypotheses, ...landmarks, ...graph, ...placed, ...scan,
                      ...uncertainty, ...robots, ...cloudLayer,
                  }}/>
}

export default SlamField
