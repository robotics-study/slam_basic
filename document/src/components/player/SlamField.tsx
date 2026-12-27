import {useMemo} from "react";
import Field, {Ground, Layers, RowCol, XY} from "../3d/Field";
import {robotToWorld, worldToRobot} from "../../libs/geometry";
import {useTr} from "../../libs/i18n";
import {GridMap} from "../../libs/grid";
import {mixHex, PALETTES, SlamScene} from "../../libs/trace/timeline";
import {useTheme} from "../../libs/useTheme";

// SLAM 실행 하나를 3D로 보여 준다. 로봇은 앞쪽에 2D LiDAR를 단 Jackal이다. 실제 pose는 노란 로봇, 추정
// pose는 비쳐 보이는 로봇으로 겹쳐 그려 추정이 얼마나 어긋났는지 보이게 한다.
interface SlamFieldProps {
    map: GridMap;
    width: number;
    scene: SlamScene;
    // 이 seq 이하의 이벤트만 그린다 (누적 레이어).
    cutoff: number;
    onPaintCell?: (row: number, col: number, occupied: boolean) => void;
}

const JACKAL = 0.508        // 몸체의 길이(m)
const LIDAR = 0.3           // 빔이 지나는 높이(m)
const WALL = 0.35
const BAR = 0.7             // belief가 가장 큰 셀의 막대 높이(m)

export const groundOf = ({width, height, resolution, origin}: GridMap): Ground => ({width, height, resolution, origin})

const sigmoid = (l: number): number => 1 / (1 + Math.exp(-l))

const until = <T extends {seq: number}>(items: T[], cutoff: number): T[] => items.filter((i) => i.seq <= cutoff)

const SlamField = ({map, width, scene, cutoff, onPaintCell}: SlamFieldProps) => {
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
    const pose = poses.at(-1)?.pose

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

    const trails = useMemo<Layers>(() => ({
        gtTrail: {
            kind: "line", points: scene.steps.slice(0, steps.length).map(({gt}): XY => [gt[0], gt[1]]), width: 1.2 * thin,
            dash: [5 * thin, 4 * thin], color: palette.gt, opacity: 0.7,
        },
        estTrail: {
            kind: "line", points: scene.posesEst.slice(0, poses.length).map(({pose: p}): XY => [p[0], p[1]]),
            width: 1.6 * thin, color: palette.est,
        },
    }), [scene, steps.length, poses.length, thin, palette])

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

    // 실제 landmark와 추정한 landmark를 말뚝으로 세우고, 추정의 표준편차를 바닥의 십자로 그린다.
    const marks = until(scene.landmarkFrames, cutoff).at(-1)
    const landmarks = useMemo<Layers>(() => {
        if (!marks) return {}
        const spread = marks.estimated.flatMap(({x, y, sx, sy}): Array<[XY, XY]> =>
            sx === undefined || sy === undefined ? [] : [[[x - sx, y], [x + sx, y]], [[x, y - sy], [x, y + sy]]])
        return {
            truth: {kind: "posts", points: scene.gtLandmarks, radius: 2.4 * thin, height: 0.4, color: palette.mark, opacity: 0.55},
            spread: {kind: "segments", pairs: spread, width: 1.2 * thin, color: palette.landmark},
            found: {
                kind: "posts", points: marks.estimated.map(({x, y}): XY => [x, y]), radius: 1.3 * thin, height: 0.6,
                color: palette.landmark,
            },
        }
    }, [scene, marks, thin, palette])

    // 배치 trajectory(graph_based): 이벤트 seq에 도달하면 전체 폴리라인이 나타나고, 제약 edge는 양 끝 노드가
    // 있을 때만 그린다 (odometry edge는 옅게, loop closure는 빨갛게).
    const trajectory = scene.trajectory && scene.trajectory.seq <= cutoff ? scene.trajectory.poses : null
    const edges = until(scene.constraints, cutoff).length
    const graph = useMemo<Layers>(() => {
        if (!trajectory) return {}
        const nodes = trajectory.map((p): XY => [p[0], p[1]])
        const pairs = (loop: boolean) => scene.constraints.slice(0, edges)
            .filter((c) => (c.loop !== undefined) === loop && c.i < nodes.length && c.j < nodes.length)
            .map((c): [XY, XY] => [nodes[c.i], nodes[c.j]])
        return {
            odometry: {kind: "segments", pairs: pairs(false), width: thin, color: palette.beam, opacity: 0.6},
            trajectory: {kind: "line", points: nodes, width: 1.6 * thin, color: palette.est},
            loops: {kind: "segments", pairs: pairs(true), width: 1.5 * thin, color: palette.loop},
        }
    }, [scene, trajectory, edges, thin, palette])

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
                      ...mapLayer, ...walls, ...beliefLayer, ...trails, ...landmarks, ...graph, ...placed, ...scan,
                      ...robots, ...cloudLayer,
                  }}/>
}

export default SlamField
