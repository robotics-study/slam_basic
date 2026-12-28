// python/slam/foundations/slam_problem.py의 미러. odometry만 이어 붙인 pose의 covariance를 1차로
// 전파한다. P' = F P Fᵀ + G Q Gᵀ (Smith & Cheeseman, IJRR 1986).
import {zeros} from "../leastSquares";
import {PoseEstimate, propagate} from "../poseGaussian";
import {Pose, Twist} from "../trace/types";

// 0, 1, … 스텝 뒤의 추정. 출발 pose는 정확히 안다.
export function deadReckoning(start: Pose, odometry: Twist[], sigmaXy: number, sigmaTheta: number): PoseEstimate[] {
    const q = zeros(3, 3)
    q[0][0] = q[1][1] = sigmaXy * sigmaXy
    q[2][2] = sigmaTheta * sigmaTheta
    const out: PoseEstimate[] = [{pose: start, covariance: zeros(3, 3)}]
    for (const u of odometry) out.push(propagate(out[out.length - 1], u, q))
    return out
}
