// python/slam/filtering/grid_mapping.py의 라이브 미러 — 알려진 pose(무노이즈 odometry +
// 선언된 start pose) 위의 log-odds occupancy grid. JS 산술은 libm과 ulp 단위로 다를 수 있어서
// (사이트 문서의 사실) 브라우저 실행은 Python/C++과 비트 단위로 같지 않다 — 패리티 체커의
// 허용 오차(1e-9) 안에서 같다. 그래서 이 파일은 연산 순서를 그대로 미러한다: 스캔 순서,
// 셀 근접→원거리 보행(tie 는 Y, delta 0 축은 스텝 안 함), 도착 순서 누적, touched 집합을
// row-major 정렬로 방출(인덱스 r·W+c 오름차순 = (row,col) 사전식과 동일).
import {GridMap} from "../grid"
import {poseCompose} from "../geometry"
import {addScan} from "../occupancy"
import {buildEpisode} from "../sim"
import {evaluate, EstimateResult} from "../metrics"
import {ScenarioJson} from "../trace/load"
import {ParamValue, Pose, TraceEvent} from "../trace/types"

// 데모와 같은 계약: (맵, 시나리오, run_started의 파라미터 맵) → 완전한 이벤트 스트림.
// 이 알고리즘은 센서 파라미터를 선언하지 않는다 — 빔의 수는 시나리오가 정하고, 추정기는
// 그냥 그 점을 소비한다. 앵커(x0/y0/theta_deg)만이 유일한 노브(p_hit 와 함께)다.
export function runGridMapping(grid: GridMap, scenario: ScenarioJson,
                               params: Record<string, ParamValue>): TraceEvent[] {
    const pH = Number(params["p_hit"])
    const x0 = Number(params["x0"])
    const y0 = Number(params["y0"])
    const thetaDeg = Number(params["theta_deg"])

    // 대칭 역모델의 단일 log-odds 크기 — hit +L, 통과 −L.
    const logit = Math.log(pH / (1 - pH))

    const episode = buildEpisode(grid, scenario.path, scenario.step_meters, scenario.sensor, null,
        scenario.odom_noise.sigma_xy, scenario.odom_noise.sigma_theta, scenario.seed)
    const field = new Float64Array(grid.height * grid.width) // prior 0.0 — 미지는 절대 점유가 아니다

    const poses: Pose[] = []
    const events: TraceEvent[] = []
    let seq = 0
    events.push({
        seq: seq++, event: "run_started", algorithm: "grid_mapping",
        params: {...params}, seed: scenario.seed, sensor: scenario.sensor,
    })

    for (const step of episode.steps) {
        events.push({seq: seq++, event: "step_observed", t: step.t, gt: step.gt,
                     ...(step.odom !== undefined ? {odom: step.odom} : {}),
                     ...(step.scan !== undefined ? {scan: step.scan} : {}),
                     ...(step.obs !== undefined ? {obs: step.obs} : {})})

        // pose는 주어진 것 — t=0 에는 선언된 앵커가 곧 pose이고, 이후 무노이즈 odometry를 적분한다.
        let pose: Pose
        if (step.odom === undefined) {
            pose = [x0, y0, thetaDeg * Math.PI / 180]
        } else {
            pose = poseCompose(poses[poses.length - 1], step.odom)
        }
        poses.push(pose)

        if (step.scan !== undefined) {
            const cells = addScan(field, grid, pose, step.scan, logit)
            events.push({seq: seq++, event: "pose_estimated", t: step.t, pose},
                {seq: seq++, event: "map_updated", t: step.t, cells})
        } else { // scan 없음 (beam 시나리오에선 생기지 않지만 처리해 둔다)
            events.push({seq: seq++, event: "pose_estimated", t: step.t, pose})
        }
    }

    const result: EstimateResult = {
        poses,
        grid: {resolution: grid.resolution, origin: [grid.origin[0], grid.origin[1]], logOdds: field},
    }
    events.push({seq, event: "run_finished", metrics: evaluate(result, episode)})
    return events
}
