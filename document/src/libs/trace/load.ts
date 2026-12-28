// 웹 패널이 쓰는 로더 — tools/web_export가 수출한 JSON(data/maps, data/scenarios)을
// 라이브 sandbox와 parity 체크어가 같은 입력으로 읽는다. 알고리즘 실행 자체는 브라우저
// 엔진(libs/algorithms)이 하고, recorded trace는 parity 검증의 기준 자료로만 쓰인다.
import {GridMap, GridMapJson, parseGridMap} from "../grid";
import {resolvePath} from "../url";
import {
    CameraConfig, ImuConfig, LidarConfig, LoopClosureConfig, Point, PointsConfig, SensorConfig, SplineConfig, Vec6,
    WorldConfig,
} from "./types";

export async function loadGridMap(name: string): Promise<GridMap> {
    const res = await fetch(resolvePath(`data/maps/${name}.json`))
    if (!res.ok) throw new Error(`fetch failed: data/maps/${name}.json (${res.status})`)
    return parseGridMap(await res.json() as GridMapJson)
}

// 시나리오 JSON (maps/scenarios/<slug>.yaml의 그대로의 수출본).
export interface ScenarioJson {
    map: string;                       // "../grid/<name>.yaml" — 슬러그만 뽑아 쓴다.
    // GT waypoint 폴리라인 (world 좌표). poses3와 spline 시나리오의 파일에는 path와 step_meters가 없고, loadScenario가
    // pose 또는 control point의 (x, y)와 Infinity로 채운다.
    path: Point[];
    step_meters: number;
    sensor: SensorConfig;
    landmarks?: Point[];
    odom_noise: { sigma_xy: number; sigma_theta: number };
    seed: number;
    loop_closures?: LoopClosureConfig; // 시뮬레이션한 loop closure front end (선택)
    camera?: CameraConfig;             // points를 보는 pinhole camera (선택)
    points?: PointsConfig;             // 3D 점 (선택)
    poses3?: Vec6[];                   // path 대신 스텝마다 적은 body의 SE(3) pose (선택)
    spline?: SplineConfig;             // path 대신 시각이 있는 매끄러운 SE(3) trajectory (선택)
    imu?: ImuConfig;                   // spline 위의 gyroscope와 accelerometer (선택)
    world?: WorldConfig;               // LiDAR가 보는 3D world (선택)
    lidar?: LidarConfig;               // spline 위에서 회전하는 LiDAR (선택)
}

export interface LoadedScenario {
    slug: string;
    scenario: ScenarioJson;
    grid: GridMap;
}

// 시나리오 슬러그 → (파싱된 시나리오, 그 yaml이 가리키는 맵).
export async function loadScenario(slug: string): Promise<LoadedScenario> {
    const res = await fetch(resolvePath(`data/scenarios/${slug}.json`))
    if (!res.ok) throw new Error(`fetch failed: data/scenarios/${slug}.json (${res.status})`)
    const scenario = await res.json() as ScenarioJson
    const listed = scenario.poses3 ?? scenario.spline?.control
    if (listed) {
        scenario.path = listed.map(([x, y]): Point => [x, y])
        scenario.step_meters = Infinity
    }
    // "../grid/office01.yaml" → "office01"
    const mapName = scenario.map.split("/").pop()!.replace(/\.ya?ml$/, "")
    const grid = await loadGridMap(mapName)
    return {slug, scenario, grid}
}
