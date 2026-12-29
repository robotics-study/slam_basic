import {lazy, Suspense} from "react"
import {act} from "../../libs/se3"
import {CameraConfig, Pose3, Vec3} from "../../libs/trace/types"
import {Ground, RowCol} from "./Field"

// 높이가 있는 3D 장면: 방 안의 카메라, 3D 점, 광선, 불확실성 타원체. 부르는 쪽은 지금 있어야 할 물체를 이름 붙여 넘기고,
// 객체가 바뀐 것만 다시 만든다. 좌표는 world(m)이고 z가 위쪽이다. 바닥 위의 평면 장면은 Field가 그린다.

export type Segment = [Vec3, Vec3]

export type SpaceItem = {color: string; opacity?: number} & (
    | {kind: "walls"; cells: RowCol[]; height: number}
    | {kind: "points"; points: Vec3[]; radius: number; tints?: string[]}
    | {kind: "lines"; pairs: Segment[]; width: number; tints?: string[]}
    // 벽과 장애물의 겉면(3d/solids). 앞에 있는 면 뒤의 로봇과 점도 비쳐 보인다.
    | {kind: "solid"; faces: Vec3[][]}
    // 볼록한 다각형들.
    | {kind: "faces"; polygons: Vec3[][]; tints?: string[]}
    // factor는 covariance = L Lᵀ인 3×3 행렬 L이고, sigmas배까지 그린다.
    | {kind: "ellipsoid"; center: Vec3; factor: number[][]; sigmas: number}
    // Go2. pose는 몸통 아래 바닥에 놓인 좌표계이고 walked(지금까지 걸은 거리, m)가 다리의 위상을 정한다. ghost이면 전체를
    // color로 비쳐 보이게 그린다. mast는 등에 세운 기둥의 끝, 곧 센서의 자리다(같은 좌표계).
    | {kind: "robot"; pose: Pose3; walked: number; ghost?: boolean; mast?: Vec3}
)

export type SpaceItems = Record<string, SpaceItem | null | undefined | false>

export interface SpaceProps {
    items: SpaceItems
    ground?: Ground
    from: Vec3              // 바라보는 점에서 잰 카메라의 위치
    target: Vec3
    follow?: boolean        // 실제 로봇이 움직인 만큼 시점도 옮긴다
    width: number           // 화면 폭(px). 본문이 더 좁으면 그에 맞춰 줄어든다
    label: string
}

type Lens = Pick<CameraConfig, "width" | "height" | "fx" | "fy" | "cx" | "cy">

// 깊이 depth에 놓인 image plane의 네 모서리 (왼쪽 위부터 시계 방향).
export const imageCorners = (pose: Pose3, {width, height, fx, fy, cx, cy}: Lens, depth: number): Vec3[] =>
    [[0, 0], [width, 0], [width, height], [0, height]].map(([u, v]) =>
        act(pose, [(u - cx) / fx * depth, (v - cy) / fy * depth, depth]))

// 카메라 중심에서 image plane까지의 frustum. 위쪽을 알 수 있도록 윗변에 삼각형을 붙인다.
export function frustum(pose: Pose3, lens: Lens, depth: number): Segment[] {
    const corners = imageCorners(pose, lens, depth)
    const {width, height, fx, fy, cx, cy} = lens
    const tip = act(pose, [(width / 2 - cx) / fx * depth, (-0.22 * height - cy) / fy * depth, depth])
    const at = (share: number): Vec3 =>
        act(pose, [(share * width - cx) / fx * depth, -cy / fy * depth, depth])
    return [
        ...corners.map((c): Segment => [pose.t, c]),
        ...corners.map((c, i): Segment => [c, corners[(i + 1) % 4]]),
        [at(0.3), tip], [tip, at(0.7)],
    ]
}

// 두 점 사이를 이은 선분들.
export const chain = (points: Vec3[]): Segment[] => points.slice(1).map((p, i): Segment => [points[i], p])

// three.js는 3D 장면이 있는 페이지에서만 받는다.
const SpaceStage = lazy(() => import("./SpaceStage"))

const Space = (props: SpaceProps) => (
    <div className="relative bg-surface border border-border rounded-lg overflow-hidden max-w-full aspect-[16/10]"
         style={{width: props.width}}>
        <Suspense fallback={null}><SpaceStage {...props}/></Suspense>
    </div>
)

export default Space
