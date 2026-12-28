import {useEffect, useState} from "react"
import * as THREE from "three"
import {runGridMapping} from "../../../libs/algorithms/grid-mapping"
import {cellToWorld, GridMap} from "../../../libs/grid"
import {useTr} from "../../../libs/i18n"
import {raycast} from "../../../libs/sim"
import {PathWalk, StrideRobot} from "../../../libs/strideRobot"
import {loadScenario, LoadedScenario} from "../../../libs/trace/load"
import {buildScene, SlamScene} from "../../../libs/trace/timeline"
import StageBox from "../../3d/StageBox"
import {useStage} from "../../3d/useStage"

// 홈의 첫 그림. Go2가 office01_tour 시나리오를 걷고, Grid Mapping 페이지와 같은 엔진이 만든 log-odds
// 지도가 벽으로 솟아오른다. 경로는 시나리오 파일에서 오므로 벽과의 간격을 python 테스트가 지켜 준다.
const SCENARIO = "office01_tour"
const PARAMS = {p_hit: 0.9, x0: 5.875, y0: 4.375, theta_deg: 180}
const SPEED = 1.1          // m/s
const HOLD = 3             // 다 그린 지도를 보여 주는 시간(초)
const WALL = 0.55          // 벽을 그리는 높이(m)
const LIDAR = 0.32         // 빔을 쏘는 높이(m)
const RISE = 5             // 벽이 솟는 빠르기(1/초)
const BEAMS = 90

const HeroMapStage = ({grid, scene: run, sensor}: {
    grid: GridMap; scene: SlamScene; sensor: LoadedScenario["scenario"]["sensor"]
}) => {
    const t = useTr()
    const {width: w, height: h, resolution: res} = grid
    const [sx, sy] = [w * res, h * res]
    const fov = (sensor.fov_deg ?? 180) * Math.PI / 180

    const {box, error, move} = useStage({
        from: [0.12 * sx, -0.84 * sx, 1.1 * sx], target: [sx / 2, sy / 2 - 0.7, 0], shadow: 0.62 * sx, fov: 32, wide: 1.75,
    }, ({scene, color, onTheme, load}) => {
        const n = w * h
        const logOdds = new Float64Array(n)
        const seen = new Uint8Array(n)
        const rise = new Float32Array(n)

        // 아직 보지 못한 바닥은 어둡게, 빔이 지나간 빈 바닥은 밝게 칠한다.
        const pixels = new Uint8Array(4 * n)
        const texture = new THREE.DataTexture(pixels, w, h)
        texture.colorSpace = THREE.SRGBColorSpace
        texture.magFilter = THREE.NearestFilter
        const floor = new THREE.Mesh(new THREE.PlaneGeometry(sx, sy), new THREE.MeshBasicMaterial({map: texture}))
        floor.position.set(sx / 2, sy / 2, -0.005)
        const shade = new THREE.Mesh(new THREE.PlaneGeometry(sx, sy), new THREE.ShadowMaterial({opacity: 0.25}))
        shade.position.set(sx / 2, sy / 2, 0.001)
        shade.receiveShadow = true

        const brick = new THREE.MeshStandardMaterial({roughness: 0.7, metalness: 0.05})
        const walls = new THREE.InstancedMesh(new THREE.BoxGeometry(res, res, 1), brick, n)
        walls.castShadow = true
        walls.receiveShadow = true
        walls.frustumCulled = false

        const beams = new THREE.BufferGeometry()
        beams.setAttribute("position", new THREE.Float32BufferAttribute(new Float32Array(6 * BEAMS), 3))
        const light = new THREE.LineBasicMaterial({transparent: true, opacity: 0.4})
        const rays = new THREE.LineSegments(beams, light)
        rays.frustumCulled = false
        const dot = new THREE.MeshBasicMaterial()
        const hits = new THREE.InstancedMesh(new THREE.SphereGeometry(0.035, 8, 6), dot, BEAMS)
        hits.frustumCulled = false
        scene.add(floor, shade, walls, rays, hits)

        const place = new THREE.Matrix4()
        const paintFloor = () => {
            const [unknown, free] = [color("var(--surface-2)"), color("var(--bg)")]
            for (let i = 0; i < n; i++) {
                const c = (seen[i] ? free : unknown).clone().convertLinearToSRGB()
                // 텍스처는 아래쪽 행부터 저장한다.
                const at = 4 * ((h - 1 - Math.floor(i / w)) * w + i % w)
                pixels.set([255 * c.r, 255 * c.g, 255 * c.b, 255], at)
            }
            texture.needsUpdate = true
        }
        const raiseWalls = (step: number) => {
            for (let i = 0; i < n; i++) {
                rise[i] += ((logOdds[i] > 0 ? 1 : 0) - rise[i]) * step
                const [x, y] = cellToWorld(grid, [Math.floor(i / w), i % w])
                const z = rise[i] * WALL
                if (rise[i] < 0.01) place.makeScale(0, 0, 0)
                else place.makeScale(1, 1, z).setPosition(x, y, z / 2)
                walls.setMatrixAt(i, place)
            }
            walls.instanceMatrix.needsUpdate = true
        }

        let next = 0
        const reveal = (count: number) => {
            const from = next
            for (; next < Math.min(count, run.mapDiffs.length); next++) {
                for (const [r, c, l] of run.mapDiffs[next].cells) {
                    logOdds[r * w + c] = l
                    seen[r * w + c] = 1
                }
            }
            if (next > from) paintFloor()
        }
        const scan = (x: number, y: number, yaw: number) => {
            const p = beams.getAttribute("position")
            for (let i = 0; i < BEAMS; i++) {
                const phi = yaw - fov / 2 + fov * i / (BEAMS - 1)
                const d = raycast(grid, x, y, phi, sensor.range_max)
                const far = d ?? sensor.range_max
                const [ex, ey] = [x + Math.cos(phi) * far, y + Math.sin(phi) * far]
                p.setXYZ(2 * i, x, y, LIDAR)
                p.setXYZ(2 * i + 1, ex, ey, LIDAR)
                hits.setMatrixAt(i, place.makeTranslation(ex, ey, d === null ? -5 : LIDAR))
            }
            p.needsUpdate = true
            hits.instanceMatrix.needsUpdate = true
        }

        onTheme(() => {
            brick.color.copy(color("var(--accent)"))
            light.color.copy(color("var(--accent-2)"))
            dot.color.copy(color("var(--accent-2)"))
            paintFloor()
        })

        const points = run.steps.map((s): [number, number] => [s.gt[0], s.gt[1]])
        let robot: StrideRobot | null = null
        load(StrideRobot.load(), (loaded) => {
            robot = loaded
            scene.add(robot.group)
        })
        let walk = new PathWalk(points, SPEED, HOLD)
        return (elapsed, still) => {
            if (!robot) return
            // 움직임을 줄여 달라고 설정한 독자에게는 완성된 지도를 보여 준다.
            const over = walk.advance(still ? 0 : elapsed, robot)
            reveal(still ? run.mapDiffs.length : walk.passed + 1)
            raiseWalls(still ? 1 : Math.min(1, RISE * elapsed))
            scan(robot.group.position.x, robot.group.position.y, robot.group.rotation.z)
            if (over) {
                walk = new PathWalk(points, SPEED, HOLD)
                next = 0
                logOdds.fill(0)
                seen.fill(0)
            }
        }
    }, [grid, run])
    return <StageBox box={box} error={error} move={move} shape="aspect-[4/3] sm:aspect-[2/1]"
                     label={t("a robot mapping an office", "사무실 지도를 만드는 로봇")}/>
}

const HeroMap = () => {
    const t = useTr()
    const [data, setData] = useState<{grid: GridMap; scene: SlamScene; sensor: LoadedScenario["scenario"]["sensor"]} | null>(null)
    const [error, setError] = useState<string | null>(null)
    useEffect(() => {
        let gone = false
        loadScenario(SCENARIO).then(({grid, scenario}) => {
            if (!gone) setData({grid, scene: buildScene(runGridMapping(grid, scenario, PARAMS)), sensor: scenario.sensor})
        }).catch((e: unknown) => {
            if (!gone) setError(e instanceof Error ? e.message : String(e))
        })
        return () => {
            gone = true
        }
    }, [])
    if (error) return <p className="text-sm text-center text-muted py-8"><code>{error}</code></p>
    return (
        <>
            {data ? <HeroMapStage {...data}/> : <div className="aspect-[4/3] sm:aspect-[2/1]"/>}
            <p className="m-0 mt-2 text-xs text-muted text-center">
                {t("Log-odds grid mapping with known poses, computed in your browser. Drag to look around.",
                   "pose를 알고 있을 때의 log-odds grid mapping. 브라우저에서 직접 계산한다. 끌면 돌려 볼 수 있다.")}
            </p>
        </>
    )
}

export default HeroMap
