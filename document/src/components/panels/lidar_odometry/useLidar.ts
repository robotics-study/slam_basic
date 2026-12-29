import {useEffect, useState} from "react";
import {SpaceItems} from "../../3d/Space";
import {worldFaces} from "../../3d/solids";
import {planOf} from "../visual_geometry/scene";
import {loadScenario, LoadedScenario} from "../../../libs/trace/load";
import {Vec3} from "../../../libs/trace/types";

// 데모 둘 이상이 함께 쓰는 LiDAR 시나리오 두 개와 화면의 값.

export type Place = "hall" | "corridor"
const SLUGS: Record<Place, string> = {hall: "hall01_lidar_loop", corridor: "corridor04_lidar_degenerate"}

// 이보다 높은 점은 천장이거나 천장에 가까운 벽이다. 위에서 내려다보는 시점을 가리므로 그리지 않는다 (m).
export const CEILING = 2.4

// 장소 전체가 보이는 시점.
export const VIEWS: Record<Place, {from: Vec3; target: Vec3}> = {
    hall: {from: [-4, -14, 15], target: [8, 6, 0]},
    corridor: {from: [-8, -27, 21], target: [20, 1.5, 0]},
}

export const PERIOD = 0.1          // sweep 하나의 길이(초)

// LiDAR가 재는 3D world의 벽, 상자, 기둥. 점과 같은 높이에서 자른다.
export const facesOf = ({scenario}: LoadedScenario): Vec3[][] => worldFaces(scenario.world ?? {}, CEILING)

export const placeItems = (loaded: LoadedScenario, color: string): SpaceItems => ({
    plan: planOf(loaded.grid, color), walls: {kind: "solid", faces: facesOf(loaded), color},
})

export function useLidar(place: Place): {loaded: LoadedScenario | null; missing: string | null} {
    const [loaded, setLoaded] = useState<LoadedScenario | null>(null)
    const [missing, setMissing] = useState<string | null>(null)
    useEffect(() => {
        let cancelled = false
        loadScenario(SLUGS[place])
            .then((found) => { if (!cancelled) setLoaded(found) })
            .catch((e: unknown) => { if (!cancelled) setMissing(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [place])
    // 장소를 바꾸고 새 파일이 오기 전에는 앞의 시나리오를 쓰지 않는다.
    return {loaded: loaded?.slug === SLUGS[place] ? loaded : null, missing}
}
