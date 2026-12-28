// python/slam/core/reprojection.py의 미러 — 영상 점 하나의 reprojection error를 카메라 pose와 점의 residual로 쓴다.
// 점을 고정하면 카메라 하나의 pose, pose를 고정하면 triangulation, 둘 다 풀면 bundle adjustment가 된다(Triggs et al., 2000).
// stereo 관측은 오른쪽 영상의 열이 하나 더 있고, 이 값 때문에 scale이 정해진다. error는 측정에서 예측을 뺀 값이다.
import {disparity, poseRow, project, projectionJacobian} from "./camera"
import {diagonal, toPose3} from "./factors"
import {Residual, Variable, Vector} from "./leastSquares"
import {actInverse, rotate} from "./se3"
import {CameraConfig, Vec3} from "./trace/types"

// 카메라 중심의 평면에 정확히 놓인 점에 쓰는 깊이. error가 아주 크지만 유한해져서 풀이가 그 step을 거절한다.
const TINY_DEPTH = 1e-9

export const point3Variable = (point: Vec3, fixed = false): Variable => ({value: [...point], dim: 3, fixed})

export const toVec3 = (value: Vector): Vec3 => [value[0], value[1], value[2]]

// camera 좌표의 점이 맺히는 [u, v]. stereo면 뒤에 u_right가 붙는다.
export function predictPixel(camera: CameraConfig, p: Vec3, stereo: boolean): Vector {
    const [u, v] = project(camera, p)
    return stereo ? [u, v, u - disparity(camera, p[2])] : [u, v]
}

// pixel은 [u, v], stereo 관측이면 [u, v, u_right]다. 변수는 T_world_camera(pose3Variable)와 world 점(point3Variable)이고,
// sigma는 성분마다의 표준편차다.
export function reprojectionResidual(poseKey: number, pointKey: number, camera: CameraConfig, pixel: Vector,
                                     sigma = 1.0): Residual {
    const stereo = pixel.length === 3
    const w = 1.0 / (sigma * sigma)
    return {
        keys: [poseKey, pointKey], information: diagonal(...pixel.map(() => w)),
        evaluate: ([poseValue, pointValue]) => {
            const pose = toPose3(poseValue)
            const p = actInverse(pose, toVec3(pointValue))
            if (p[2] === 0.0) p[2] = TINY_DEPTH
            const seen = predictPixel(camera, p, stereo)
            const rows = projectionJacobian(camera, p)
            if (stereo) rows.push([rows[0][0], rows[0][1], rows[0][2] + disparity(camera, p[2]) / p[2]])
            return {
                e: pixel.map((x, k) => x - seen[k]),
                jacobians: [
                    rows.map((row) => poseRow(row, p).map((x) => -x)),
                    rows.map(([a, b, c]) => rotate(pose.r, [-a, -b, -c])),
                ],
            }
        },
    }
}
