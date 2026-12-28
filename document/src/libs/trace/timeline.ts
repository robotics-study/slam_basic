// trace 이벤트 열을 재생 가능한 씬으로 접는다 — tools/viz/replay.py의 build_scene 미러.
// 렌더러는 "seq 이하"의 이벤트만 그린다(누적 레이어). 스캔 점은 GT pose로 world 복원,
// landmark 관측은 (range, bearing)에서 world 점으로 복원해 그린다. 색 팔레트는 replay.py와
// 맞춰야 GIF와 브라우저 재생이 같은 실행으로 읽힌다.
import {robotToWorld} from "../geometry";
import {Point, Pose, TraceEvent, Twist} from "./types";

export interface Palette {
    gt: string          // GT 트레일/로봇
    est: string         // 추정 트레일/로봇
    particle: string    // particle과 belief 색의 상한
    map: string         // occupied cell 색의 상한
    low: string         // 색의 하한 (확률 0)
    landmark: string    // landmark 추정 +
    mark: string        // 실제 landmark x
    pick: string        // 골라 본 particle 하나의 trajectory와 지도
    loop: string        // 올바른 loop closure
    wrong: string       // 잘못된 loop closure
    beam: string
    hit: string
    wall: string
}

// 밝은 테마의 색은 replay.py와 같다. 같은 색을 어두운 배경에 쓰면 GT와 스캔 점이 묻혀서 따로 고른다.
export const PALETTES: Record<"light" | "dark", Palette> = {
    light: {
        gt: "#0f172a", est: "#0d9488", particle: "#2563eb", map: "#7c3aed", low: "#f8fafc", landmark: "#ca8a04",
        mark: "#64748b", pick: "#db2777", loop: "#2563eb", wrong: "#dc2626", beam: "#94a3b8", hit: "#334155", wall: "#475569",
    },
    dark: {
        gt: "#f1f5f9", est: "#2dd4bf", particle: "#60a5fa", map: "#a78bfa", low: "#1c2740", landmark: "#facc15",
        mark: "#94a3b8", pick: "#f472b6", loop: "#60a5fa", wrong: "#f87171", beam: "#64748b", hit: "#cbd5e1", wall: "#55637d",
    },
}

export interface StepFrame {
    seq: number;
    t: number;
    gt: Pose;
    // 스캔/landmark 관측을 그 스텝의 GT pose로 world 복원한 점들.
    points: Point[];
}

export interface SlamScene {
    algorithm: string;
    gtLandmarks: Point[];
    steps: StepFrame[];
    posesEst: Array<{ seq: number; pose: Pose; cov?: [number, number, number]; rho?: number }>
    clouds: Array<{ seq: number; particles: Array<[number, number, number, number]>; ancestors?: number[] }>
    // particle마다 가진 landmark 지도의 평균 (particle 순서).
    particleMaps: Array<{ seq: number; maps: Point[][] }>
    beliefs: Array<{ seq: number; cells: Array<[number, number, number]> }>
    landmarkFrames: Array<{ seq: number; estimated: Array<{ id: number; x: number; y: number; sx?: number; sy?: number }> }>
    mapDiffs: Array<{ seq: number; cells: Array<[number, number, number]> }>
    // correct는 시뮬레이션한 loop closure의 정답이다. odometry edge에는 loop가 없다.
    constraints: Array<{ seq: number; i: number; j: number; d: Twist; loop?: boolean; correct: boolean }>
    // batch 계열의 iterate마다 하나. weights는 loop closure가 추가된 순서다 (robust back end만 싣는다).
    trajectories: Array<{ seq: number; poses: Pose[]; weights?: number[] }>
    metrics?: Record<string, number>;
    // 이벤트 수 (= 컷오프 상한). 재생 슬라이더의 최대값.
    total: number;
}

// 스캔 점은 이미 robot frame — GT pose로 world 복원만 한다. landmark 관측은 극좌표를
// 직각으로 푸른다 (replay._restore_obs와 같은 식).
function restoreObs(gt: Pose, obs: Array<{ bearing: number; range: number }>): Point[] {
    return obs.map((o) => [gt[0] + o.range * Math.cos(gt[2] + o.bearing), gt[1] + o.range * Math.sin(gt[2] + o.bearing)])
}

export function buildScene(events: TraceEvent[]): SlamScene {
    const scene: SlamScene = {
        algorithm: "",
        gtLandmarks: [],
        steps: [],
        posesEst: [],
        clouds: [],
        particleMaps: [],
        beliefs: [],
        landmarkFrames: [],
        mapDiffs: [],
        constraints: [],
        trajectories: [],
        total: events.length,
    }
    let inliers: boolean[] = [] // 이 스텝에서 아직 나오지 않은 loop closure의 정답
    for (const ev of events) {
        const seq = ev.seq
        switch (ev.event) {
            case "run_started":
                scene.algorithm = ev.algorithm ?? ""
                scene.gtLandmarks = ev.landmarks ?? []
                break
            case "step_observed": {
                const gt = ev.gt as Pose
                let points: Point[] = []
                if (ev.scan) {
                    // scan 은 robot frame — 계약의 역변환 robotToWorld 로 world 복원.
                    points = ev.scan.map((p) => robotToWorld(p, gt))
                } else if (ev.obs) {
                    points = restoreObs(gt, ev.obs)
                } else if (ev.detections) {
                    points = restoreObs(gt, ev.detections)
                }
                scene.steps.push({seq, t: ev.t ?? 0, gt, points})
                inliers = [...ev.loop_inliers ?? []]
                break
            }
            case "pose_estimated":
                scene.posesEst.push({seq, pose: ev.pose as Pose, cov: ev.cov, rho: ev.rho})
                break
            case "particles_updated":
                scene.clouds.push({seq, particles: ev.particles ?? [], ancestors: ev.ancestors})
                break
            case "particle_maps_updated":
                scene.particleMaps.push({seq, maps: (ev.maps ?? []).map((m) => m.map(([, x, y]): Point => [x, y]))})
                break
            case "belief_updated":
                scene.beliefs.push({seq, cells: ev.cells ?? []})
                break
            case "landmarks_updated":
                scene.landmarkFrames.push({seq, estimated: ev.estimated ?? []})
                break
            case "map_updated":
                scene.mapDiffs.push({seq, cells: ev.cells ?? []})
                break
            case "constraint_added":
                scene.constraints.push({
                    seq, i: ev.i as number, j: ev.j as number, d: ev.d as Twist, loop: ev.loop,
                    correct: ev.loop ? inliers.shift() ?? true : true,
                })
                break
            case "trajectory_found":
                scene.trajectories.push({seq, poses: ev.poses ?? [], weights: ev.loop_weights})
                break
            case "run_finished":
                scene.metrics = ev.metrics
                break
        }
    }
    return scene
}

// particle의 trajectory를 조상을 거슬러 올라가 구한다 (replay.trajectory_segments의 미러). 마지막 집합의 particle
// 가운데 from에 든 것의 trajectory만 남기고, 여럿이 공유하는 구간은 한 번만 낸다.
export function trajectorySegments(clouds: SlamScene["clouds"], from: Iterable<number>): Array<[Point, Point]> {
    const segments: Array<[Point, Point]> = []
    let alive = new Set(from)
    for (let k = clouds.length - 1; k > 0; k--) {
        const {particles, ancestors} = clouds[k]
        const child = new Map<number, number>()
        for (const i of alive) child.set(ancestors ? ancestors[i] : i, i)
        for (const [parent, i] of child) {
            const a = clouds[k - 1].particles[parent], b = particles[i]
            segments.push([[a[0], a[1]], [b[0], b[1]]])
        }
        alive = new Set(child.keys())
    }
    return segments
}

// hex (#rrggbb) 두 색의 선형 보간 — 히트맵/particle 색을 replay.py 팔레트에 맞춘다.
export function mixHex(a: string, b: string, t: number): string {
    const ch = (s: string, i: number) => parseInt(s.slice(i, i + 2), 16)
    const r = Math.round(ch(a, 1) + (ch(b, 1) - ch(a, 1)) * t)
    const g = Math.round(ch(a, 3) + (ch(b, 3) - ch(a, 3)) * t)
    const bl = Math.round(ch(a, 5) + (ch(b, 5) - ch(a, 5)) * t)
    return `rgb(${r},${g},${bl})`
}

// 색(#rrggbb 또는 rgb())에 알파를 섞는다. 히트맵/particle 레이어는 Shape 의 fill 속성 없이
// 셀마다 색을 바꿔 그린다 — Konva 는 shape 에 fill 속성이 없으면 fillStrokeShape 이
// 아무것도 채우지 않으므로, 투명도를 색 문자열로 직접 구워 ctx.fill() 로 채운다.
export function withAlpha(color: string, a: number): string {
    if (color.startsWith("#")) {
        const ch = (i: number) => parseInt(color.slice(i, i + 2), 16)
        return `rgba(${ch(1)},${ch(3)},${ch(5)},${a})`
    }
    return color.replace("rgb(", "rgba(").replace(")", `, ${a})`)
}
