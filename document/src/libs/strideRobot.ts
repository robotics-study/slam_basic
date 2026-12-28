import * as THREE from "three"
import {loadRobot, robotFile} from "./robotModel"
import {Pose3} from "./trace/types"

interface Stride {
    frames: number      // 한 주기의 pose 수
    length: number      // 한 주기에 나아가는 거리(m)
    poses: number[]     // 몸통의 바닥 위치와 방향을 기준으로 한 body들의 pose
}

let stride: Promise<Stride> | null = null

// 정해진 경로를 따라 걷는 Go2. 다리 동작은 reinforce_learning_basic에서 학습한 보행 정책의 한 주기를
// 기록한 것이고, 이동한 거리만큼 넘긴다.
export class StrideRobot {
    readonly group = new THREE.Group()

    private constructor(private bodies: THREE.Group[], private stride: Stride) {
        this.group.add(...bodies)
        this.place(0, 0, 0, 0)
    }

    static async load(): Promise<StrideRobot> {
        stride ??= robotFile("go2_stride.json").then((res) => res.json())
        const [bodies, cycle] = await Promise.all([loadRobot("go2"), stride])
        return new StrideRobot(bodies, cycle)
    }

    // walked는 지금까지 걸은 거리(m). 다리의 위상을 정한다.
    place(x: number, y: number, yaw: number, walked: number) {
        this.group.position.set(x, y, 0)
        this.group.rotation.set(0, 0, yaw)
        this.step(walked)
    }

    // 바닥 좌표계의 pose를 그대로 받는다. 기울거나 떠 있는 추정 pose를 그릴 때 쓴다.
    stand({r, t}: Pose3, walked: number) {
        this.group.position.set(...t)
        this.group.setRotationFromMatrix(new THREE.Matrix4().set(
            r[0], r[1], r[2], 0, r[3], r[4], r[5], 0, r[6], r[7], r[8], 0, 0, 0, 0, 1))
        this.step(walked)
    }

    private step(walked: number) {
        const {frames, length, poses} = this.stride
        const at = Math.floor(walked / length * frames) % frames * this.bodies.length * 7
        for (const [b, body] of this.bodies.entries()) {
            const k = at + 7 * b
            body.position.set(poses[k], poses[k + 1], poses[k + 2])
            body.quaternion.set(poses[k + 4], poses[k + 5], poses[k + 6], poses[k + 3])
        }
    }
}

// 꺾은선 경로를 일정한 속도로 걷게 한다. 방향은 부드럽게 돌린다.
export class PathWalk {
    private leg = 0
    private along = 0
    private rest = 0
    private walked = 0
    private yaw: number

    constructor(private points: Array<[number, number]>, private speed: number, private pause = 0.8) {
        this.yaw = this.heading() ?? 0
    }

    // 지금까지 지난 점의 수.
    get passed(): number {
        return this.leg
    }

    private heading(): number | null {
        const [a, b] = [this.points[this.leg], this.points[this.leg + 1]]
        return b && (a[0] !== b[0] || a[1] !== b[1]) ? Math.atan2(b[1] - a[1], b[0] - a[0]) : null
    }

    // 끝까지 걷고 잠깐 쉬었으면 true.
    advance(elapsed: number, robot: StrideRobot): boolean {
        let left = elapsed * this.speed
        while (left > 0 && this.leg < this.points.length - 1) {
            const [a, b] = [this.points[this.leg], this.points[this.leg + 1]]
            const step = Math.min(left, Math.hypot(b[0] - a[0], b[1] - a[1]) - this.along)
            this.along += step
            this.walked += step
            left -= step
            if (left > 0) {
                this.leg++
                this.along = 0
            }
        }
        const goal = this.heading()
        if (goal !== null) {
            const turn = Math.atan2(Math.sin(goal - this.yaw), Math.cos(goal - this.yaw))
            this.yaw += turn * Math.min(1, 10 * elapsed)
        }
        const a = this.points[this.leg]
        const b = this.points[Math.min(this.leg + 1, this.points.length - 1)]
        const part = this.along / (Math.hypot(b[0] - a[0], b[1] - a[1]) || 1)
        robot.place(a[0] + (b[0] - a[0]) * part, a[1] + (b[1] - a[1]) * part, this.yaw, this.walked)
        if (this.leg >= this.points.length - 1) this.rest += elapsed
        return this.rest > this.pause
    }
}
