import {GridMap} from "../../../libs/grid";
import {Lidar} from "../../../libs/lidar";
import {fromTrace} from "../../../libs/se3";
import {Episode, episodeOf} from "../../../libs/sim";
import {ScenarioJson} from "../../../libs/trace/load";
import {Pose3} from "../../../libs/trace/types";
import {Spline, walkedAlong} from "../../../libs/trajectory";

// lidar_odometry 데모들의 worker가 함께 쓰는 것: LiDAR 시나리오의 episode와 그 실제 trajectory.

export interface Session {
    episode: Episode
    lidar: Lidar
    trajectory: Spline
    period: number          // sweep 하나의 길이(초)
    truth: Pose3[]          // 스텝마다의 body pose
    walked: number[]        // 스텝마다, 지금까지 걸은 거리(m)
}

// episode를 만드는 데 0.3초쯤 걸리므로 시나리오와 속도마다 한 번만 만든다. 같은 경로를 knot의 간격만 줄여 빠르게 지나기도 한다.
const sessions = new Map<string, Session>()

export function sessionOf(grid: GridMap, scenario: ScenarioJson): Session {
    const key = `${scenario.map}:${scenario.spline?.knot}`
    const known = sessions.get(key)
    if (known) return known
    const episode = episodeOf(grid, scenario)
    if (!episode.lidar || episode.tick === null || !scenario.spline) throw new Error("the scenario has no LiDAR on a spline")
    const truth = episode.steps.map(({gt3}) => {
        if (!gt3) throw new Error("the scenario has no 3D trajectory")
        return fromTrace(gt3)
    })
    const session: Session = {
        episode, lidar: new Lidar(episode.lidar, episode.tick), trajectory: new Spline(scenario.spline),
        period: (episode.lidar.every ?? 1) * episode.tick,
        truth, walked: walkedAlong(truth),
    }
    sessions.set(key, session)
    return session
}
