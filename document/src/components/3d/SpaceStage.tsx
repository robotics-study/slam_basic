import {useRef} from "react"
import * as THREE from "three"
import {interpolate} from "../../libs/se3"
import {StrideRobot} from "../../libs/strideRobot"
import {useTr} from "../../libs/i18n"
import {useCanvasColors} from "../../libs/useTheme"
import {Vec3} from "../../libs/trace/types"
import {discard} from "./discard"
import {Ground} from "./Field"
import {fieldObject, floorGrid, instances, material} from "./fieldObjects"
import {SpaceItem, SpaceProps} from "./Space"
import StageBox from "./StageBox"
import {useStage} from "./useStage"

const UP = new THREE.Vector3(0, 0, 1)

// 점이 많은 구름은 점 하나가 몇 픽셀이므로 구를 거칠게 나누어 그리는 양을 줄인다.
const MANY = 300
const [FINE, COARSE]: Array<[number, number]> = [[12, 8], [6, 4]]

function faces({polygons, tints, color, opacity}: Extract<SpaceItem, {kind: "faces"}>): THREE.Mesh {
    const position: number[] = []
    const shade: number[] = []
    const ink = new THREE.Color()
    polygons.forEach((points, k) => {
        ink.set(tints ? tints[k] : color)
        for (let i = 1; i < points.length - 1; i++) {
            for (const p of [points[0], points[i], points[i + 1]]) {
                position.push(...p)
                shade.push(ink.r, ink.g, ink.b)
            }
        }
    })
    const shape = new THREE.BufferGeometry()
    shape.setAttribute("position", new THREE.Float32BufferAttribute(position, 3))
    shape.setAttribute("color", new THREE.Float32BufferAttribute(shade, 3))
    const look = material(color, opacity, true)
    look.vertexColors = true
    look.depthWrite = opacity === undefined
    return new THREE.Mesh(shape, look)
}

// 면마다 빛을 다르게 받아 벽의 방향이 드러난다. 깊이를 적으므로 겹친 벽 가운데 가장 앞의 것만 칠한다.
function solid({faces: polygons, color, opacity = 0.42}: Extract<SpaceItem, {kind: "solid"}>): THREE.Mesh {
    const shape = new THREE.BufferGeometry()
    shape.setAttribute("position", new THREE.Float32BufferAttribute(polygons.flatMap((points) =>
        points.slice(1, -1).flatMap((p, i) => [...points[0], ...p, ...points[i + 2]])), 3))
    shape.computeVertexNormals()
    return new THREE.Mesh(shape, new THREE.MeshStandardMaterial({
        color, roughness: 0.8, transparent: true, opacity, side: THREE.FrontSide,
    }))
}

type RobotItem = Extract<SpaceItem, {kind: "robot"}>

// 한 번에 이보다 멀리 가거나 뒤로 가면 독자가 시각을 옮긴 것이므로 사이를 걷지 않고 바로 옮긴다 (m).
const LEAP = 1.2
// 재생이 pose를 넘기는 간격으로 보는 가장 긴 시간(초). 이보다 오래 멈춰 있었으면 이 시간에 걸쳐 걷는다.
const LONGEST = 0.5
// Go2의 등 높이 (m).
const BACK = 0.31

// 센서를 단 기둥. 위 끝의 상자가 센서다.
class Mast {
    readonly group = new THREE.Group()
    private pole = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 1, 10).rotateX(Math.PI / 2), new THREE.MeshStandardMaterial({color: 0x64748b}))
    private sensor = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 0.07, 20).rotateX(Math.PI / 2), new THREE.MeshStandardMaterial({color: 0x334155}))

    constructor() {
        this.group.add(this.pole, this.sensor)
    }

    raise([x, y, z]: Vec3) {
        this.pole.position.set(x, y, (BACK + z) / 2)
        this.pole.scale.z = Math.max(z - BACK, 1e-3)
        this.sensor.position.set(x, y, z)
    }
}

// mesh를 받는 동안 빈 Group을 세워 두고, 받으면 그때의 item으로 채운다. 재생은 pose를 띄엄띄엄 넘기므로 직전 pose와 새 pose 사이를
// 걸어서 잇는다.
class Walker {
    readonly group = new THREE.Group()
    private robot: StrideRobot | null = null
    private mast: Mast | null = null
    private from: RobotItem
    private since = 0           // 마지막 pose를 받은 뒤 지난 시간(초)
    private span = 0            // 그 pose까지 걷는 시간(초)

    constructor(private item: RobotItem) {
        this.from = item
    }

    enter(robot: StrideRobot) {
        this.robot = robot
        this.group.add(robot.group)
        if (this.item.mast) {
            this.mast = new Mast()
            robot.group.add(this.mast.group)
        }
        this.show(this.item)
        if (this.item.ghost) robot.group.traverse((o) => {
            if (!(o instanceof THREE.Mesh)) return
            o.castShadow = false
            for (const m of [o.material].flat()) m.dispose()
            o.material = new THREE.MeshStandardMaterial({color: this.item.color, transparent: true, opacity: this.item.opacity ?? 0.45})
        })
    }

    // 지금 그린 자리.
    get place(): Vec3 {
        return this.now().pose.t
    }

    show(item: RobotItem) {
        const now = this.now()
        const ahead = item.walked - now.walked
        this.span = ahead > 0 && ahead < LEAP ? Math.min(this.since, LONGEST) : 0
        this.from = now
        this.item = item
        this.since = 0
        this.draw()
    }

    advance(elapsed: number) {
        const walking = this.since < this.span
        this.since += elapsed
        if (walking) this.draw()
    }

    private now(): RobotItem {
        const part = this.since < this.span ? this.since / this.span : 1
        if (part === 1) return this.item
        const {from, item} = this
        return {...item, pose: interpolate(from.pose, item.pose, part), walked: from.walked + part * (item.walked - from.walked)}
    }

    private draw() {
        const {pose, walked, mast} = this.now()
        this.robot?.stand(pose, walked)
        if (mast) this.mast?.raise(mast)
    }
}

function spaceObject(item: Exclude<SpaceItem, RobotItem>, ground: Ground): THREE.Object3D {
    const {color, opacity} = item
    switch (item.kind) {
        case "walls":
            return fieldObject({kind: "cells", cells: item.cells, height: item.height, color, opacity}, ground)
        case "points":
            return instances(new THREE.SphereGeometry(item.radius, ...(item.points.length > MANY ? COARSE : FINE)), material(color, opacity, Boolean(item.tints)),
                item.points.length, item.tints, (i, m) => m.setPosition(...item.points[i]))
        case "lines": {
            const shape = new THREE.CylinderGeometry(item.width / 2, item.width / 2, 1, 8).rotateX(Math.PI / 2)
            const [a, b, turn, size] = [new THREE.Vector3(), new THREE.Vector3(), new THREE.Quaternion(), new THREE.Vector3()]
            return instances(shape, material(color, opacity, Boolean(item.tints)), item.pairs.length, item.tints, (i, m) => {
                a.set(...item.pairs[i][0])
                b.set(...item.pairs[i][1])
                const along = b.clone().sub(a)
                // 길이가 0이면 방향이 없으므로 아주 짧은 세로 선으로 둔다.
                const length = Math.max(along.length(), 1e-6)
                turn.setFromUnitVectors(UP, along.lengthSq() > 0 ? along.normalize() : UP)
                m.compose(a.add(b).multiplyScalar(0.5), turn, size.set(1, 1, length))
            })
        }
        case "solid":
            return solid(item)
        case "faces":
            return faces(item)
        case "ellipsoid": {
            const mesh = new THREE.Mesh(new THREE.SphereGeometry(1, 32, 20), new THREE.MeshStandardMaterial({
                color, roughness: 0.6, transparent: true, opacity: opacity ?? 0.4, depthWrite: false,
            }))
            const [r0, r1, r2] = item.factor.map((row) => row.map((x) => item.sigmas * x))
            mesh.matrixAutoUpdate = false
            mesh.matrix.set(...r0 as [number, number, number], item.center[0], ...r1 as [number, number, number],
                item.center[1], ...r2 as [number, number, number], item.center[2], 0, 0, 0, 1)
            return mesh
        }
    }
}

const NO_GROUND: Ground = {width: 0, height: 0, resolution: 1, origin: [0, 0]}

const SpaceStage = (props: SpaceProps) => {
    const t = useTr()
    const colors = useCanvasColors()
    const latest = useRef({...props, colors})
    latest.current = {...props, colors}
    const {ground = NO_GROUND, from, target} = props

    const {box, error, move} = useStage({from, target, shadow: 6, fov: 30, wide: 1.6}, ({scene, load, follow}) => {
        const floor = floorGrid(ground)
        if (ground.width > 0) scene.add(floor.group)
        const shown = new Map<string, {item: SpaceItem; object: THREE.Object3D; walker?: Walker}>()
        const drop = (key: string, object: THREE.Object3D) => {
            discard(object)
            shown.delete(key)
        }
        let inks: typeof colors | null = null
        return (elapsed) => {
            const {items, colors: now} = latest.current
            for (const {walker} of shown.values()) walker?.advance(elapsed)
            if (inks !== now) {
                inks = now
                floor.paint(now.bg, now.border)
            }
            for (const [key, {object}] of [...shown]) if (!items[key]) drop(key, object)
            Object.entries(items).forEach(([key, item], order) => {
                if (!item) return
                const old = shown.get(key)
                if (old?.item === item) return
                if (item.kind === "robot" && old?.walker && old.item.color === item.color) {
                    old.walker.show(item)
                    old.item = item
                    return
                }
                if (old) drop(key, old.object)
                const walker = item.kind === "robot" ? new Walker(item) : undefined
                if (walker) load(StrideRobot.load(), (robot) => walker.enter(robot))
                const object = item.kind === "robot" ? walker!.group : spaceObject(item, ground)
                object.traverse((o) => {
                    o.renderOrder = order + 1
                    o.frustumCulled = false
                })
                scene.add(object)
                shown.set(key, {item, object, walker})
            })
            const led = latest.current.follow && [...shown.values()].find(({item}) => item.kind === "robot" && !item.ghost)?.walker
            if (led) follow(led.place[0], led.place[1])
        }
    }, [ground.width, ground.height, ground.resolution, ground.origin[0], ground.origin[1], ...from, ...target])

    return (
        <>
            <StageBox box={box} error={error} label={props.label} move={move} shape="h-full"/>
            <span className="absolute left-1.5 bottom-1.5 px-1 rounded bg-surface text-[10px] text-muted pointer-events-none hidden sm:block">
                {t("drag: rotate, right-drag: move, Ctrl/⌘ + wheel: zoom", "끌기: 회전, 오른쪽 버튼으로 끌기: 이동, Ctrl/⌘+휠: 확대, 축소")}
            </span>
        </>
    )
}

export default SpaceStage
