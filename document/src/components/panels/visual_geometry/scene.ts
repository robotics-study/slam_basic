import {useEffect, useState} from "react";
import {RowCol} from "../../3d/Field";
import {SpaceItem, SpaceItems} from "../../3d/Space";
import {gridFaces} from "../../3d/solids";
import {project} from "../../../libs/camera";
import {GridMap} from "../../../libs/grid";
import {actInverse} from "../../../libs/se3";
import {hiddenBy} from "../../../libs/sim";
import {LoadedScenario, loadScenario, ScenarioJson} from "../../../libs/trace/load";
import {CameraConfig, Point, PointsConfig, Pose3, Vec3} from "../../../libs/trace/types";
import {placePoints} from "../../../libs/points";

// visual_geometry 데모들이 함께 쓰는 방: room03의 벽과 3D 점, 그리고 카메라에 보이는 점.

const SCENARIO = "room03_two_views"
const WALL = 2.4            // 시나리오가 벽에 점을 놓는 가장 높은 곳 (m)
const PLAN = 0.02

export interface Room {
    grid: GridMap
    points: Vec3[]
    camera: CameraConfig
    poses3: number[][]
    seed: number
    scenario: ScenarioJson
}

export function furnish({grid, scenario}: Pick<LoadedScenario, "grid" | "scenario">): Room {
    const {camera, points, poses3, seed} = scenario
    if (!camera || !points || !poses3) throw new Error(`${SCENARIO} has no camera`)
    return {grid, points: placePoints(points as PointsConfig, grid, seed), camera, poses3, seed, scenario}
}

export function useRoom(): {room: Room | null; error: string | null} {
    const [room, setRoom] = useState<Room | null>(null)
    const [error, setError] = useState<string | null>(null)
    useEffect(() => {
        let cancelled = false
        loadScenario(SCENARIO).then((loaded) => { if (!cancelled) setRoom(furnish(loaded)) })
            .catch((e: unknown) => { if (!cancelled) setError(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [])
    return {room, error}
}

// 카메라를 단 자리. body의 원점에서 잰다.
export const mountOf = ({mount}: CameraConfig): Vec3 => mount ? [mount[0], mount[1], mount[2]] : [0, 0, 0]

// 방의 벽과 기둥.
export function wallsOf(grid: GridMap, color: string): SpaceItems {
    return {plan: planOf(grid, color), walls: {kind: "solid", faces: gridFaces(grid, WALL), color}}
}

// 카메라에 가까운 바깥벽은 그리지 않으므로 그 자리를 바닥에 표시한다. 장애물은 겉면이 보이므로 표시하지 않는다. 표시하면 비쳐 보여
// 구덩이처럼 보인다.
export function planOf({width, height, occupied}: GridMap, color: string): SpaceItem {
    const cells = occupied.flatMap((taken, k): RowCol[] => {
        const row = Math.floor(k / width), col = k % width
        return taken && (row === 0 || col === 0 || row === height - 1 || col === width - 1) ? [[row, col]] : []
    })
    return {kind: "walls", cells, height: PLAN, color}
}

export interface Sight {
    id: number
    pixel: Point
    p: Vec3         // camera 좌표
}

// 앞에 있고, 화면 안에 맺히고, 벽에 가리지 않은 점.
export function sightsOf({grid, points}: Room, camera: CameraConfig, pose: Pose3): Sight[] {
    const hidden = hiddenBy(grid)
    return points.flatMap((point, id): Sight[] => {
        const p = actInverse(pose, point)
        if (p[2] < camera.depth_min || p[2] > camera.depth_max) return []
        const pixel = project(camera, p)
        const inside = pixel[0] >= 0 && pixel[0] < camera.width && pixel[1] >= 0 && pixel[1] < camera.height
        return inside && !hidden(pose.t, point) ? [{id, pixel, p}] : []
    })
}

export const normalizedOf = ({fx, fy, cx, cy}: CameraConfig, [u, v]: Point): Point => [(u - cx) / fx, (v - cy) / fy]
