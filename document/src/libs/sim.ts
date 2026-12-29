// python/slam/core/sim.py의 정확한 미러 — GT trajectory resampling, odometry 노이즈, DDA raycast,
// landmark 관측 생성. 드로 순서(결정성 계약): 각 스텝에서 관측 노이즈를 먼저 그리고
// (beam: 빔 0..beams-1 순서; landmarks: id 오름차순, range then bearing) 다음에 다음 이동의
// odometry 노이즈를 그린다. 스텝 0은 도착한 명령이 없어 odom이 없고 마지막 스텝은 드로하지 않는다.
// detections는 landmarks와 같은 기하를 쓰되 id가 없고, 놓친 landmark와 false detection이 있다. loop closure는
// loops.ts가, 카메라 feature는 camera.ts가, IMU sample은 imu.ts가, LiDAR scan은 lidar.ts가 하위 스트림으로 만든다. 모두 꺼져 있으면 난수를 쓰지 않고,
// 센서는 자기 every가 건너뛰는 스텝에서도 난수를 쓰지 않는다.
import {GridMap, inBounds, occupiedAt, worldToCell} from "./grid"
import {poseMinus, segmentIntersectsRect, worldToRobot, wrap} from "./geometry"
import {Rng} from "./rng"
import {CameraSimulator, cameraPose} from "./camera"
import {ImuSimulator} from "./imu"
import {LidarSimulator} from "./lidar"
import {LoopClosureSimulator} from "./loops"
import {placeDescriptors, placePoints, toHex} from "./points"
import {IDENTITY, fromDegrees, lift, toTrace} from "./se3"
import {Spline} from "./trajectory"
import {World} from "./world"
import {ScenarioJson} from "./trace/load"
import {
    CameraConfig, Descriptor, Detection, Feature, ImuConfig, ImuSample, ImuTruth, LandmarkObs, LidarConfig,
    LoopClosure, LoopClosureConfig, Point, PointsConfig, Pose, Pose3, SensorConfig, SplineConfig, TracePose3, Twist,
    Vec3, Vec6, WorldConfig,
} from "./trace/types"

export interface Step {
    t: number;
    gt: Pose;
    odom?: Twist;
    scan?: Point[];
    obs?: LandmarkObs[];
    detections?: Detection[];
    // detections의 정답 landmark id (−1 = false detection). gt처럼 시각화와 metric만 읽는다.
    detection_ids?: number[];
    loops?: LoopClosure[];
    // loops의 정답 (true = 올바른 제약). gt처럼 시각화와 metric만 읽는다.
    loop_inliers?: boolean[];
    // body의 SE(3) pose 참값 — poses3와 spline 시나리오에만 있다. 없으면 body pose는 gt를 z = 0으로 올린 것이다.
    gt3?: TracePose3;
    // T_world_camera의 참값과 정답 점 id (−1 = 그 점의 상이 아니다). gt처럼 시각화와 metric만 읽는다.
    camera_gt?: TracePose3;
    features?: Feature[];
    feature_ids?: number[];
    // 스텝의 시각(초) — spline 시나리오에만 있다.
    stamp?: number;
    // 직전 스텝 뒤부터 stamp까지의 IMU sample. imu_gt는 정답이다.
    imu?: ImuSample[];
    imu_gt?: ImuTruth;
    // 이 스텝에서 끝난 LiDAR sweep의 range image. lidar.ts의 Lidar.decode가 점으로 바꾼다.
    cloud?: number[];
}

// 첫 스텝의 body pose, 속도(world 좌표), angular rate(body 좌표).
export interface StartState {
    pose: Pose3;
    velocity: Vec3;
    angularRate: Vec3;
}

function startOf(pose: Pose3, trajectory: Spline): StartState {
    const {velocity, angularRate} = trajectory.state(0.0)
    return {pose, velocity, angularRate}
}

export interface Episode {
    steps: Step[];
    landmarks: Point[] | null;
    grid: GridMap;
    // 3D 점의 참값(인덱스 = id)과 오류 없는 descriptor. 아는 지도에서 위치를 추정하는 알고리즘에는 지도이고, 나머지에는 정답이다.
    points: Vec3[] | null;
    descriptors: Descriptor[] | null;
    // 알고리즘이 아는 값: spline 시나리오의 출발 상태와 카메라의 T_body_camera.
    start: StartState | null;
    body_camera: Pose3 | null;
    // spline 시나리오의 스텝 사이의 시간(초)과 LiDAR의 데이터시트. new Lidar(lidar, tick)으로 scan을 푼다.
    tick: number | null;
    lidar: LidarConfig | null;
}

// waypoint 폴리라인의 등간격(arc length) resampling (계약 정확한 순서). 마지막 점은 항상 폴리라인 끝.
export function resample(path: Point[], stepMeters: number): Pose[] {
    const segLen: number[] = []
    let total = 0.0
    for (let k = 0; k < path.length - 1; k++) {
        const dx = path[k + 1][0] - path[k][0]
        const dy = path[k + 1][1] - path[k][1]
        const segL = Math.sqrt(dx * dx + dy * dy)
        segLen.push(segL)
        total += segL
    }
    const points: Point[] = []
    let s = 0.0
    while (s < total) {
        points.push(pointAtArc(path, segLen, s))
        s += stepMeters
    }
    points.push([path[path.length - 1][0], path[path.length - 1][1]])

    const poses: Pose[] = []
    for (let k = 0; k < points.length; k++) {
        let theta: number
        if (k + 1 < points.length) {
            theta = Math.atan2(points[k + 1][1] - points[k][1], points[k + 1][0] - points[k][0])
        } else {
            theta = poses.length > 0 ? poses[poses.length - 1][2] : 0.0 // 마지막 점은 이전 heading 유지
        }
        poses.push([points[k][0], points[k][1], theta])
    }
    return poses
}

// 아크 길이 s의 폴리라인 점 — 남은 길이를 덮는 첫 세그먼트를 찾아 선형 보간 (고정 walk).
function pointAtArc(path: Point[], segLen: number[], s: number): Point {
    let acc = 0.0
    for (let k = 0; k < segLen.length; k++) {
        if (s - acc <= segLen[k]) {
            const frac = (s - acc) / segLen[k]
            const ax = path[k][0], ay = path[k][1]
            const bx = path[k + 1][0], by = path[k + 1][1]
            return [ax + frac * (bx - ax), ay + frac * (by - ay)]
        }
        acc += segLen[k]
    }
    return path[path.length - 1] // s >= total: 폴리라인 끝
}

// Amanatides & Woo grid DDA — 고정 공식(두 언어가 동일하게 계산한다). tMaxX == tMaxY 타이
// 는 Y 스텝을 택하고(cos>0이면 step_y=-1이라 위쪽 행), 코사인 0 축은 절대 스텝하지 않는다.
export function raycast(map: GridMap, x: number, y: number, phi: number, rangeMax: number): number | null {
    const cdx = Math.cos(phi)
    const sdy = Math.sin(phi)
    const [r0, c0] = worldToCell(map, [x, y])
    let r = r0, c = c0
    if (!inBounds(map, r, c)) return null
    if (occupiedAt(map, r, c)) return 0.0
    const [ox, oy] = map.origin
    const res = map.resolution
    const h = map.height

    let stepX: number, tMaxX: number
    if (cdx > 0.0) {
        stepX = 1
        tMaxX = (ox + (c + 1) * res - x) / cdx
    } else if (cdx < 0.0) {
        stepX = -1
        tMaxX = (ox + c * res - x) / cdx
    } else {
        stepX = 0
        tMaxX = Infinity
    }
    let stepY: number, tMaxY: number
    if (sdy > 0.0) {
        stepY = -1 // world y는 row 인덱스가 내려갈수록 커진다 — 행 r의 TOP 가장자리.
        tMaxY = (oy + (h - r) * res - y) / sdy
    } else if (sdy < 0.0) {
        stepY = 1
        tMaxY = (oy + (h - 1 - r) * res - y) / sdy
    } else {
        stepY = 0
        tMaxY = Infinity
    }
    const deltaX = cdx !== 0.0 ? res / Math.abs(cdx) : Infinity
    const deltaY = sdy !== 0.0 ? res / Math.abs(sdy) : Infinity

    for (;;) {
        let hitT: number
        if (tMaxX < tMaxY) {
            hitT = tMaxX
            if (hitT >= rangeMax) return null
            c += stepX
            tMaxX += deltaX
        } else {
            hitT = tMaxY
            if (hitT >= rangeMax) return null
            r += stepY
            tMaxY += deltaY
        }
        if (!inBounds(map, r, c)) return null
        if (occupiedAt(map, r, c)) return hitT
    }
}

// 세그먼트 from→lm가 occupied cell 정사각형과 만나지 않으면 보인다 (bbox 스킵 순서까지 미러).
export function landmarkVisible(map: GridMap, from: Point, lm: Point): boolean {
    const minX = Math.min(from[0], lm[0])
    const maxX = Math.max(from[0], lm[0])
    const minY = Math.min(from[1], lm[1])
    const maxY = Math.max(from[1], lm[1])
    const [ox, oy] = map.origin
    const res = map.resolution
    const h = map.height
    const w = map.width
    for (let r = 0; r < h; r++) {
        const yLo = oy + (h - 1 - r) * res
        const yHi = oy + (h - r) * res
        if (yLo > maxY || yHi < minY) continue
        for (let c = 0; c < w; c++) {
            const xLo = ox + c * res
            const xHi = ox + (c + 1) * res
            if (xLo > maxX || xHi < minX) continue
            if (occupiedAt(map, r, c) && segmentIntersectsRect(from, lm, [xLo, yLo, xHi, yHi])) {
                return false
            }
        }
    }
    return true
}

// 보이는 landmark를 id 순서로 — 관측 여부, range 노이즈, bearing 노이즈의 순서로 드로한다.
function observeLandmarks(rng: Rng, map: GridMap, gt: Pose, sensor: SensorConfig, lms: Point[]): LandmarkObs[] {
    const obs: LandmarkObs[] = []
    for (let lmId = 0; lmId < lms.length; lmId++) {
        const lm = lms[lmId]
        const dx = lm[0] - gt[0]
        const dy = lm[1] - gt[1]
        const dist = Math.sqrt(dx * dx + dy * dy)
        if (dist > sensor.range_max || !landmarkVisible(map, [gt[0], gt[1]], lm)) continue
        if (!rng.bernoulli(sensor.p_detect ?? 1.0)) continue
        const rNoisy = dist + rng.gaussian(0.0, sensor.sigma_range)
        const bearingExact = wrap(Math.atan2(dy, dx) - gt[2])
        const bNoisy = wrap(bearingExact + rng.gaussian(0.0, sensor.sigma_bearing as number))
        obs.push({id: lmId, bearing: bNoisy, range: rNoisy})
    }
    return obs
}

// id를 버린다. false detection(id −1)을 더하고 섞는다 — 섞지 않으면 순서가 id를 드러낸다.
function dropIds(rng: Rng, sensor: SensorConfig, obs: LandmarkObs[]): { detections: Detection[]; detection_ids: number[] } {
    const detections: Detection[] = obs.map((o) => ({bearing: o.bearing, range: o.range}))
    const ids = obs.map((o) => o.id)
    const nFalse = rng.poisson(sensor.false_rate ?? 0.0)
    for (let f = 0; f < nFalse; f++) {
        const bearing = -Math.PI + 2.0 * Math.PI * rng.uniform01()
        detections.push({bearing, range: sensor.range_max * rng.uniform01()})
        ids.push(-1)
    }
    rng.shuffle(detections, ids)
    return {detections, detection_ids: ids}
}

// 한 스텝의 관측 — 계약 순서로 드로한다.
function observe(rng: Rng, map: GridMap, gt: Pose, sensor: SensorConfig, landmarks: Point[] | null): Partial<Step> {
    if (sensor.type === "beam") {
        const beams = sensor.beams as number
        const fov = (sensor.fov_deg as number) * Math.PI / 180.0
        const half = fov / 2.0
        const stepA = fov / (beams - 1)
        const scan: Point[] = []
        for (let i = 0; i < beams; i++) {
            const phi = gt[2] - half + i * stepA
            const rHit = raycast(map, gt[0], gt[1], phi, sensor.range_max)
            if (rHit === null) continue // miss는 점을 내지 않는다
            const rNoisy = rHit + rng.gaussian(0.0, sensor.sigma_range)
            const e: Point = [gt[0] + Math.cos(phi) * rNoisy, gt[1] + Math.sin(phi) * rNoisy]
            scan.push(worldToRobot(e, gt)) // 스캔 점은 robot frame으로 저장된다 (world→robot)
        }
        return {scan}
    }
    const obs = observeLandmarks(rng, map, gt, sensor, landmarks as Point[])
    return sensor.type === "landmarks" ? {obs} : dropIds(rng, sensor, obs)
}

// 격자의 벽에 가려지는가 — 벽은 높이가 무한한 기둥으로 본다.
export const hiddenBy = (map: GridMap) => (eye: Vec3, point: Vec3): boolean => {
    const dx = point[0] - eye[0]
    const dy = point[1] - eye[1]
    return raycast(map, eye[0], eye[1], Math.atan2(dy, dx), Math.sqrt(dx * dx + dy * dy)) !== null
}

// 스텝마다의 GT pose와 body의 SE(3) pose. poses3와 spline은 path와 step_meters를 대신한다.
export function groundTruth(path: Point[], stepMeters: number, poses3?: Vec6[],
                            spline?: SplineConfig): { poses: Pose[]; bodies: Pose3[] } {
    if (spline) {
        const trajectory = new Spline(spline)
        const stamps = Array.from({length: trajectory.steps}, (_, t) => trajectory.stamp(t))
        return {poses: stamps.map((s) => trajectory.planarPose(s)), bodies: stamps.map((s) => trajectory.pose(s))}
    }
    if (poses3) {
        return {poses: poses3.map((p): Pose => [p[0], p[1], wrap(p[5] * (Math.PI / 180.0))]), bodies: poses3.map(fromDegrees)}
    }
    const poses = resample(path, stepMeters)
    return {poses, bodies: poses.map(lift)}
}

// 시나리오가 선택으로 선언하는 입력.
export interface ExtraInputs {
    loops?: LoopClosureConfig;
    camera?: CameraConfig;
    points?: PointsConfig;
    poses3?: Vec6[];
    spline?: SplineConfig;
    imu?: ImuConfig;
    world?: WorldConfig;
    lidar?: LidarConfig;
}

// 시나리오에서 Step 스트림 전체를 조립한다 — python build_episode의 미러.
export function buildEpisode(map: GridMap, path: Point[], stepMeters: number,
                             sensor: SensorConfig, landmarks: Point[] | null,
                             sigmaXy: number, sigmaTheta: number, seed: number,
                             {loops, camera, points, poses3, spline, imu, world, lidar}: ExtraInputs = {}): Episode {
    const {poses, bodies} = groundTruth(path, stepMeters, poses3, spline)
    const trajectory = spline ? new Spline(spline) : null
    if (imu && !trajectory) throw new Error("an imu needs a spline trajectory")
    const imuSim = imu && trajectory ? new ImuSimulator(imu, trajectory, seed) : null
    const surfaces = world ? new World(world) : null
    if (lidar && !(trajectory && surfaces)) throw new Error("a lidar needs a spline trajectory and a world")
    const lidarSim = lidar && surfaces && trajectory ? new LidarSimulator(lidar, surfaces, trajectory, seed) : null
    const rng = new Rng(seed)
    const loopSim = loops === undefined ? null : new LoopClosureSimulator(loops, poses, seed)
    const points3 = points ? placePoints(points, map, seed) : null
    if (camera && !points3) throw new Error("a camera needs points to look at")
    const descriptors = camera?.descriptor_flip === undefined ? null : placeDescriptors(points3!.length, seed)
    const blocked = surfaces ? (eye: Vec3, point: Vec3) => surfaces.blocked(eye, point) : hiddenBy(map)
    const cameraSim = camera ? new CameraSimulator(camera, points3!, descriptors, blocked, seed) : null
    const steps: Step[] = []
    let uArriving: Twist | undefined = undefined
    const last = poses.length - 1
    for (let t = 0; t < poses.length; t++) {
        const step: Step = {t, gt: poses[t], odom: uArriving,
                            ...(t % (sensor.every ?? 1) === 0 ? observe(rng, map, poses[t], sensor, landmarks) : {}),
                            ...loopSim?.at(t)}
        if (poses3 || spline) step.gt3 = toTrace(bodies[t])
        if (trajectory) step.stamp = trajectory.stamp(t)
        if (imuSim) Object.assign(step, imuSim.at(t))
        const cloud = lidarSim?.at(t)
        if (cloud) step.cloud = cloud
        if (camera && cameraSim && t % (camera.every ?? 1) === 0) {
            const eye = cameraPose(bodies[t], camera)
            step.camera_gt = toTrace(eye)
            Object.assign(step, cameraSim.observe(eye))
        }
        steps.push(step)
        if (t < last) {
            const uExact = poseMinus(poses[t], poses[t + 1])
            const ex = rng.gaussian(0.0, sigmaXy)
            const ey = rng.gaussian(0.0, sigmaXy)
            const etheta = rng.gaussian(0.0, sigmaTheta)
            uArriving = [uExact[0] + ex, uExact[1] + ey, wrap(uExact[2] + etheta)]
        }
    }
    return {
        steps, landmarks, grid: map, points: points3, descriptors: descriptors?.map(toHex) ?? null,
        start: trajectory && startOf(bodies[0], trajectory),
        body_camera: camera ? cameraPose({r: IDENTITY, t: [0, 0, 0]}, camera) : null,
        tick: trajectory && trajectory.tick, lidar: lidar ?? null,
    }
}

// 시나리오 파일이 정의하는 입력 스트림 전체 (python demo_common.episode_of의 미러).
export function episodeOf(map: GridMap, scenario: ScenarioJson): Episode {
    return buildEpisode(map, scenario.path, scenario.step_meters, scenario.sensor, scenario.landmarks ?? null,
                        scenario.odom_noise.sigma_xy, scenario.odom_noise.sigma_theta, scenario.seed,
                        {loops: scenario.loop_closures, camera: scenario.camera, points: scenario.points,
                         poses3: scenario.poses3, spline: scenario.spline, imu: scenario.imu, world: scenario.world,
                         lidar: scenario.lidar})
}
