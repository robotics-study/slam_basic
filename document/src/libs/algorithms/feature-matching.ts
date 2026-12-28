// python/slam/visual_geometry/feature_matching.py의 미러 — 렌더링한 두 영상의 match를 알고 있는 기하로 채점한다. match가 참
// 위치에서 몇 픽셀 안에 있으면 맞은 것이다. precision과 recall은 Mikolajczyk & Schmid(PAMI 2005)의 두 척도다.
import {Match} from "../matching"
import {Facet, correspondingPixel, mosaic, tiled} from "../render"
import {Rng} from "../rng"
import {CameraConfig, Point, Pose3, Vec3} from "../trace/types"
import {OrbFeature} from "./orb"

// 맞은 match가 참 위치에서 떨어질 수 있는 가장 먼 거리 (픽셀).
export const TOLERANCE = 3.0

// 벽 둘, 바닥, 상자 하나. 축은 카메라처럼 x 오른쪽, y 아래, z 앞이다. repeated이면 벽이 작은 타일 하나를 되풀이한다.
export function roomCorner(rng: Rng, repeated: boolean): Facet[] {
    const wall = (across: number, down: number) => repeated
        ? tiled(mosaic(32, 32, 8, rng), across, down)
        : mosaic(32 * across, 32 * down, 20 * across * down, rng)
    const back = wall(8, 5), side = wall(8, 5)
    const floor = mosaic(128, 128, 40, rng)
    const front = mosaic(96, 96, 60, rng), flank = mosaic(96, 96, 60, rng)
    const x: Vec3 = [1, 0, 0], y: Vec3 = [0, 1, 0], z: Vec3 = [0, 0, 1], away: Vec3 = [0, 0, -1]
    return [
        {corner: [-2.0, -1.5, 4.0], right: x, down: y, width: 4.0, height: 2.5, texture: back},
        {corner: [2.0, -1.5, 4.0], right: away, down: y, width: 4.0, height: 2.5, texture: side},
        {corner: [-2.0, 1.0, 4.0], right: x, down: away, width: 4.0, height: 4.0, texture: floor},
        {corner: [-1.1, 0.1, 2.6], right: x, down: y, width: 0.9, height: 0.9, texture: front},
        {corner: [-0.2, 0.1, 2.6], right: z, down: y, width: 0.9, height: 0.9, texture: flank},
    ]
}

export interface Judged {
    correct: boolean[]      // match마다
    possible: number        // 첫 영상의 feature 가운데 둘째 영상에 짝이 있는 것의 수
    visible: number         // 첫 영상의 feature 가운데 둘째 카메라에도 보이는 것의 수
}

// precision = 맞은 match / 모든 match, recall = 맞은 match / possible, detector의 repeatability = possible / visible.
export function judge(scene: Facet[], camera: CameraConfig, first: Pose3, second: Pose3,
                      a: OrbFeature[], b: OrbFeature[], matches: Match[]): Judged {
    const truth = a.map((f) => correspondingPixel(scene, camera, first, second, [f.u, f.v]))
    const close = ([u, v]: Point, g: OrbFeature) => {
        const du = g.u - u, dv = g.v - v
        return du * du + dv * dv <= TOLERANCE * TOLERANCE
    }
    const seen = truth.filter((at): at is Point => at !== null)
    return {
        correct: matches.map(({query, train}) => {
            const at = truth[query]
            return at !== null && close(at, b[train])
        }),
        possible: seen.filter((at) => b.some((g) => close(at, g))).length,
        visible: seen.length,
    }
}
