import {useRef} from "react"
import * as THREE from "three"
import {StrideRobot} from "../../libs/strideRobot"
import {useTr} from "../../libs/i18n"
import {useCanvasColors} from "../../libs/useTheme"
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

// mesh를 받는 동안 빈 Group을 세워 두고, 받으면 그때의 item으로 채운다.
class Walker {
    readonly group = new THREE.Group()
    private robot: StrideRobot | null = null

    constructor(private item: RobotItem) {}

    enter(robot: StrideRobot) {
        this.robot = robot
        this.group.add(robot.group)
        this.show(this.item)
        if (this.item.ghost) robot.group.traverse((o) => {
            if (!(o instanceof THREE.Mesh)) return
            o.castShadow = false
            for (const m of [o.material].flat()) m.dispose()
            o.material = new THREE.MeshStandardMaterial({color: this.item.color, transparent: true, opacity: this.item.opacity ?? 0.45})
        })
    }

    show(item: RobotItem) {
        this.item = item
        this.robot?.stand(item.pose, item.walked)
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

    const {box, error, move} = useStage({from, target, shadow: 6, fov: 30, wide: 1.6}, ({scene, load}) => {
        const floor = floorGrid(ground)
        if (ground.width > 0) scene.add(floor.group)
        const shown = new Map<string, {item: SpaceItem; object: THREE.Object3D; walker?: Walker}>()
        const drop = (key: string, object: THREE.Object3D) => {
            discard(object)
            shown.delete(key)
        }
        let inks: typeof colors | null = null
        return () => {
            const {items, colors: now} = latest.current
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
