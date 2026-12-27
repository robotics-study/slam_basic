import {T, useTr} from "../../../libs/i18n"
import {BlockMath, InlineMath} from "../../../components/math/Tex"
import Pseudocode from "../../../components/Pseudocode"
import CodeTabs from "../../../components/CodeTabs"
import {SandboxScene} from "../../../components/panels/Sandbox"
import {runEkfSlam} from "../../../libs/algorithms/ekf-slam"
import pyImpl from "../../../../../python/slam/filter_based/ekf_slam.py?raw"
import cppImpl from "../../../../../cpp/src/filter_based/ekf_slam.cpp?raw"
import cppHeader from "../../../../../cpp/include/slam/filter_based/ekf_slam.hpp?raw"

const REPO = "https://github.com/robotics-study/slam_basic"

const EkfSlamPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The features section produced landmark candidates with ids. This page uses{" "}
                    <InlineMath math="(id, bearing, range)"/> observations to estimate the pose and the map <strong>together</strong>. The state vector
                    is <InlineMath math="x = [p_x, p_y, \theta \mid l_{0x}, l_{0y}, l_{1x}, l_{1y}, \dots]"/>: the pose, followed by one (x, y) pair for
                    each landmark discovered so far. A single dense covariance <InlineMath math="\Sigma"/> covers all of it and grows whenever a landmark
                    is added. The filtering section estimated the pose on a known map, and grid mapping estimated the map from a known pose. Here both are
                    in one Gaussian. This augmented state goes back to the stochastic map of Smith, Self &amp; Cheeseman (1987). The association is still{" "}
                    <em>given</em>: every observation arrives with the correct landmark id.
                </p>}
                ko={<p>
                    features 섹션에서는 id가 붙은 landmark 후보를 만들었다. 이 페이지에서는 <InlineMath math="(id, bearing, range)"/> 관측으로 pose와
                    지도를 <strong>함께</strong> 추정한다. 상태 벡터는{" "}
                    <InlineMath math="x = [p_x, p_y, \theta \mid l_{0x}, l_{0y}, l_{1x}, l_{1y}, \dots]"/>이다. pose 뒤에 지금까지 발견한 landmark마다 (x,
                    y) 쌍이 하나씩 붙는다. 상태 전체를 dense covariance <InlineMath math="\Sigma"/> 하나로 나타내며, landmark가 추가될 때마다 커진다.
                    filtering 섹션에서는 알려진 지도에서 pose를, 알려진 pose에서 지도를 추정했다. 여기서는 둘을 Gaussian 하나에 담는다. 이런 augmented state는
                    Smith, Self &amp; Cheeseman(1987)의 stochastic map에서 나왔다. association은 여전히 <em>주어진다</em>. 모든 관측에 올바른 landmark
                    id가 붙어서 들어온다.
                </p>}
            />

            <h2>{t("The Augmented State", "Augmented State")}</h2>
            <T
                en={<>
                    <p>
                        The start pose is declared and taken as known, so <InlineMath math="\Sigma"/> starts as a 3×3 zero matrix. Pose uncertainty then
                        enters through <InlineMath math="Q"/>, the odometry noise the filter assumes. By default it is equal to the noise the simulator
                        adds. The scenario office01_landmarks is a straight path to the east along <InlineMath math="y = 4.625"/>, from x = 0.875 to x =
                        10.125 in steps of 0.4 m (25 steps, seed 42), with ten point landmarks. A landmark is observed when it is within 6 m and no occupied
                        cell blocks the line to it.
                    </p>
                    <p>
                        Landmarks are added in the order they are <em>first observed</em>, not in id order, so the filter keeps a table from id to position
                        in the state (slot). At t = 0 five landmarks are visible, ids {`{0, 2, 3, 4, 5}`}, and take slots 0 to 4. Id 1 is hidden behind an
                        obstacle until t = 3 and gets <strong>slot 5</strong>. Ids 6 and 8 appear at t = 10 and t = 13 after the door, and ids 7 and 9 at t =
                        20 and t = 23. The final slot order is <InlineMath math="[0, 2, 3, 4, 5, 1, 6, 8, 7, 9]"/>.
                    </p>
                    <p>
                        The pose covariance reported at t = 0 is <InlineMath math="[\,0.0, 0.0, 0.0\,]"/>. If the filter assumes{" "}
                        <InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>, the pose block stays zero for the whole run and no observation can correct the
                        pose. The filter then does pure dead reckoning. With noiseless odometry as well, the estimated pose equals the ground truth.
                    </p>
                </>}
                ko={<>
                    <p>
                        start pose는 선언된 값이고 정확히 안다고 본다. 그래서 <InlineMath math="\Sigma"/>는 3×3 영행렬에서 시작한다. pose의 불확실성은 필터가
                        가정하는 odometry 노이즈 <InlineMath math="Q"/>를 통해 들어온다. 기본값은 시뮬레이터가 넣는 노이즈와 같다. 시나리오
                        office01_landmarks는 <InlineMath math="y = 4.625"/>를 따라 x = 0.875에서 10.125까지 동쪽으로 0.4 m씩 직진하는 경로이고(25 스텝,
                        시드 42), 점 landmark가 열 개 있다. 거리가 6 m 이내이고 사이에 occupied cell이 없으면 관측된다.
                    </p>
                    <p>
                        landmark는 id 순서가 아니라 <em>처음 관측된 순서</em>로 상태에 추가된다. 그래서 필터는 id가 상태의 몇 번째 자리(slot)에 있는지를
                        표로 관리한다. t = 0에는 id {`{0, 2, 3, 4, 5}`} 다섯 개가 보여 slot 0–4에 들어간다. id 1은 장애물에 가려져 있다가 t = 3에 관측되어{" "}
                        <strong>slot 5</strong>가 된다. id 6과 8은 문을 지난 뒤 t = 10과 t = 13에, id 7과 9는 t = 20과 t = 23에 나타난다. 최종 slot 순서는{" "}
                        <InlineMath math="[0, 2, 3, 4, 5, 1, 6, 8, 7, 9]"/>이다.
                    </p>
                    <p>
                        t = 0에 출력되는 pose covariance는 <InlineMath math="[\,0.0, 0.0, 0.0\,]"/>이다. 필터가{" "}
                        <InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>을 가정하면 pose 블록이 끝까지 0이고, 어떤 관측도 pose를 고치지 못한다.
                        순수한 dead reckoning이 되는 것이다. odometry에도 노이즈가 없으면 추정 pose는 ground truth와 같다.
                    </p>
                </>}
            />

            <h2>{t("State Augmentation for a New Landmark", "새 landmark의 state augmentation")}</h2>
            <T
                en={<>
                    <p>
                        A landmark that has not been seen yet can be regarded as a state component with infinite variance. Give it the prior block{" "}
                        <InlineMath math="\lambda I"/> with zero cross-covariance and let <InlineMath math="\lambda \to \infty"/> in the Kalman update.
                        The pose rows of K go to zero, so the first observation of a landmark does not change the pose. The landmark mean becomes the back-projection of the observation through the current pose,{" "}
                        <InlineMath math="l = \mathrm{robot\_to\_world}((z_r \cos z_b,\; z_r \sin z_b), \hat x)"/>. This is the inverse of the measurement
                        model, so the innovation at that point is zero. The covariance gains the block{" "}
                        <InlineMath math="B^{-1} W B^{-\top}"/> and the cross-covariance columns <InlineMath math="-G B^{-\top}"/>, where{" "}
                        <InlineMath math="G = \Sigma_{:,p} H_p^\top"/> and B is the Jacobian of the measurement with respect to the landmark. Its
                        determinant is <InlineMath math="1/\hat r \neq 0"/>, so it is always invertible.
                    </p>
                    <BlockMath math="B = \begin{bmatrix} \cos\beta & \sin\beta \\ -\sin\beta/\hat r & \cos\beta/\hat r \end{bmatrix}, \qquad W = H_p \Sigma_{pp} H_p^\top + R, \qquad \Sigma_{ll}^{\text{new}} = B^{-1} W B^{-\top}"/>
                    <p>
                        At t = 0 the pose covariance is zero. The new block is then the measurement noise rotated into the world frame, and the cross-covariance columns are zero. Landmarks added later also carry the uncertainty of the pose from which they were seen, and they are correlated
                        with it. (W reduces to R at t = 0, so σ_range and σ_bearing must be positive for W to be invertible.)
                    </p>
                    <p>
                        The initial uncertainty of a landmark depends on the viewing direction. Id 0 is first seen at a range of about 2.3 m and a bearing
                        of about 77.5°. Its initial standard deviations are <InlineMath math="s_x = 0.0695 \approx r\sigma_\beta"/> (tangential) and{" "}
                        <InlineMath math="s_y = 0.0513 \approx \sigma_r"/> (radial). Id 4, at a bearing of about 7°, has them the other way around:{" "}
                        <InlineMath math="s_x = 0.0552 \approx \sigma_r"/> and <InlineMath math="s_y = 0.1706 \approx r\sigma_\beta"/>. R is diagonal in{" "}
                        <em>measurement</em> space, with units of meters and radians, and <InlineMath math="B^{-1}RB^{-\top}"/> converts it to world
                        coordinates. Observing the landmark again reduces the uncertainty. The x standard deviation of id 0 falls from 0.0695 to 0.0468 by
                        the end.
                    </p>
                    <p>
                        An observation of a <em>known</em> id is a standard EKF update. The Jacobian now has nonzero columns for the pose as well as the
                        landmark, so the observation corrects the pose too. Through the correlations it also corrects the other landmarks. In the default
                        scenario raw odometry has an ATE of 0.7664 m. With σ_xy = 0.05 and σ_θ = 0.035, repeated observations bring it down to ATE 0.0408 and
                        RPE 0.0530, and the landmark rmse is 0.0496. For comparison, with noiseless odometry and σ_xy = σ_θ = 0 the pose is exact, and the
                        landmark rmse is 0.0310, which comes from measurement noise alone.
                    </p>
                </>}
                ko={<>
                    <p>
                        아직 관측하지 않은 landmark는 분산이 무한대인 상태 성분으로 볼 수 있다. cross-covariance가 0이고 자기 블록이{" "}
                        <InlineMath math="\lambda I"/>인 prior를 두고, Kalman update에서 <InlineMath math="\lambda \to \infty"/>로 보낸다. K의 pose 행은
                        0이 되므로 landmark를 처음 관측하는 것만으로는 pose가 바뀌지 않는다. landmark의 평균은 관측을 현재 pose로 back-projection한 값{" "}
                        <InlineMath math="l = \mathrm{robot\_to\_world}((z_r \cos z_b,\; z_r \sin z_b), \hat x)"/>이 된다. measurement model의 역함수이므로 이
                        점에서 innovation은 0이다. Covariance에는 블록 <InlineMath math="B^{-1} W B^{-\top}"/>와 cross-covariance 열{" "}
                        <InlineMath math="-G B^{-\top}"/>이 추가된다. 여기서 <InlineMath math="G = \Sigma_{:,p} H_p^\top"/>이고, B는 측정을 landmark로
                        미분한 Jacobian이다. B의 determinant는 <InlineMath math="1/\hat r \neq 0"/>이므로 항상 가역이다.
                    </p>
                    <BlockMath math="B = \begin{bmatrix} \cos\beta & \sin\beta \\ -\sin\beta/\hat r & \cos\beta/\hat r \end{bmatrix}, \qquad W = H_p \Sigma_{pp} H_p^\top + R, \qquad \Sigma_{ll}^{\text{new}} = B^{-1} W B^{-\top}"/>
                    <p>
                        t = 0에는 pose의 covariance가 0이다. 이때 새 블록은 관측 노이즈를 world 좌표로 돌린 것이고 cross-covariance 열은 0이다. 나중에 추가되는 landmark에는
                        관측한 순간의 pose 불확실성도 함께 들어가며, landmark와 pose가 상관을 갖게 된다. (t = 0에는 W가 R과 같으므로, W가 가역이려면
                        σ_range과 σ_bearing이 0보다 커야 한다.)
                    </p>
                    <p>
                        landmark의 초기 불확실성은 관측 방향에 따라 달라진다. id 0은 거리 약 2.3 m, bearing 약 77.5°에서 처음 관측된다. 초기 표준편차는
                        접선 방향인 <InlineMath math="s_x = 0.0695 \approx r\sigma_\beta"/>와 반지름 방향인{" "}
                        <InlineMath math="s_y = 0.0513 \approx \sigma_r"/>이다. bearing이 약 7°인 id 4는 반대로{" "}
                        <InlineMath math="s_x = 0.0552 \approx \sigma_r"/>, <InlineMath math="s_y = 0.1706 \approx r\sigma_\beta"/>다. R은 단위가 미터와
                        라디안인 <em>측정</em> 공간에서 대각행렬이고, <InlineMath math="B^{-1}RB^{-\top}"/>가 이를 world 좌표로 바꾼다. 다시 관측하면
                        불확실성이 줄어든다. id 0의 x 표준편차는 0.0695에서 시작해 마지막에는 0.0468이 된다.
                    </p>
                    <p>
                        <em>이미 아는</em> id가 관측되면 표준 EKF update를 한다. 이때는 Jacobian에서 landmark뿐 아니라 pose에 해당하는 열도 0이 아니므로,
                        관측이 pose도 함께 보정한다. 상관을 통해 다른 landmark도 보정된다. 기본 시나리오에서 odometry만 적분하면 ATE가 0.7664 m다. σ_xy =
                        0.05, σ_θ = 0.035로 두면 landmark를 거듭 관측하면서 ATE 0.0408, RPE 0.0530까지 줄고 landmark rmse는 0.0496이 된다. 비교를 위해
                        odometry 노이즈를 없애고 σ_xy = σ_θ = 0으로 두면 pose는 정확하고 landmark rmse는 0.0310이 된다. 이것이 관측 노이즈만으로 생기는
                        오차다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Each step predicts with the odometry and then processes the observations one by one in ascending id. A known id leads to an update, a new
                    id to an augmentation. The covariance update uses the <em>Joseph form</em>{" "}
                    <InlineMath math="A\bar\Sigma A^\top + KRK^\top"/> with <InlineMath math="A = I - KH"/>. With the optimal gain it is algebraically equal
                    to the shorter <InlineMath math="(I - KH)\bar\Sigma"/>, but it keeps the covariance symmetric and positive semidefinite more reliably
                    under rounding. Bearing residuals are wrapped to a single turn.
                </p>}
                ko={<p>
                    스텝마다 odometry로 예측한 다음 관측을 id 오름차순으로 하나씩 처리한다. 아는 id이면 갱신하고, 새로운 id이면 상태를 증강한다. Covariance
                    갱신에는 <em>Joseph form</em> <InlineMath math="A\bar\Sigma A^\top + KRK^\top"/>를 쓴다(<InlineMath math="A = I - KH"/>). K가 최적
                    gain이면 더 짧은 식 <InlineMath math="(I - KH)\bar\Sigma"/>와 대수적으로 같지만, 반올림 오차가 있을 때 covariance를 symmetric positive semidefinite로 더 잘 유지한다. bearing residual은 한 바퀴 범위로 wrap한다.
                </p>}
            />
            <Pseudocode code={`state  x = [px, py, θ | l₀x, l₀y, l₁x, …]        # pose + one (x,y) pair per landmark discovered so far
       Σ — one dense covariance over all of it

step(t):
    t = 0: x ← declared start pose (x₀, y₀, θ₀); Σ ← zeros(3×3)
    t ≥ 1: predict — x̂ ← x ⊕ u
           J = [[1, 0, −(s·dx + c·dy)], [0, 1, c·dx − s·dy], [0, 0, 1]] at the prior mean
           Σ ← FΣFᵀ + Q    (F = blockdiag(J, I): landmarks are static)
    for each observation in ascending id:
        r̂ = √(dx² + dy²), β = atan2(dy, dx)               # at the current estimate; β in world frame
        KNOWN id → update:  y_r = z_r − r̂; y_b = wrap(z_b − wrap(β − θ̂))
            G ← ΣHᵀ; S ← HΣHᵀ + R; K ← GS⁻¹               # 2×2 inverse
            x += Ky (θ wrapped)
            Σ ← AΣAᵀ + KRKᵀ with A = I − KH                # Joseph form
        NEW id → augmentation:
            mean ← robot_to_world((z_r cos z_b, z_r sin z_b), pose)   # innovation is 0
            W ← HΣHᵀ + R                                   # H has only pose columns here
            new block ← B⁻¹WB⁻ᵀ (det B = 1/r̂ ≠ 0); cross columns ← −GB⁻ᵀ
    emit pose_estimated(cov = √diag Σ), then landmarks_updated in slot order`}
            />
            <T
                en={<ol>
                    <li><strong>Augmentation.</strong> The mean is the back-projected observation, and the covariance grows by{" "}
                        <InlineMath math="B^{-1}WB^{-\top}"/> and the cross-covariance columns <InlineMath math="-GB^{-\top}"/>. The pose does not change, because a
                        landmark at an unknown position carries no information about it.</li>
                    <li><strong>Update.</strong> The covariance is updated in Joseph form,{" "}
                        <InlineMath math="\Sigma \leftarrow A\Sigma A^\top + KRK^\top"/> with <InlineMath math="A = I - KH"/>.</li>
                    <li><strong>Zero process noise.</strong> With σ_θ = 0 the θ row of Σ stays zero and the heading is never corrected. With σ_xy = 0
                        alone, x and y still gain uncertainty from θ through F and remain correctable. Only when both are zero does the whole pose block
                        stay zero.</li>
                    <li><strong>Output.</strong> The pose with the square roots of the diagonal of Σ, followed by the landmarks in slot order with
                        sx/sy.</li>
                </ol>}
                ko={<ol>
                    <li><strong>State augmentation.</strong> 평균은 back-projection한 관측이고, covariance에는 <InlineMath math="B^{-1}WB^{-\top}"/>와 cross-covariance 열{" "}
                        <InlineMath math="-GB^{-\top}"/>이 추가된다. 위치를 모르는 landmark는 pose에 대한 정보를 주지 않으므로 pose는 바뀌지 않는다.</li>
                    <li><strong>갱신.</strong> Covariance는 Joseph form <InlineMath math="\Sigma \leftarrow A\Sigma A^\top + KRK^\top"/>로 갱신한다(
                        <InlineMath math="A = I - KH"/>).</li>
                    <li><strong>Process noise가 0일 때.</strong> σ_θ = 0이면 Σ의 θ 행이 계속 0이어서 heading이 보정되지 않는다. σ_xy만 0이면 F를 통해
                        θ의 불확실성이 x와 y로 전해지므로 보정이 가능하다. 둘 다 0일 때만 pose 블록 전체가 0으로 남는다.</li>
                    <li><strong>출력.</strong> pose와 Σ 대각 성분의 제곱근을 먼저, landmark를 slot 순서로 sx/sy와 함께 그다음에 내보낸다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The sandbox below runs the estimator in your browser on office01_landmarks. With the default values five landmarks are added at t =
                        0, and id 1 follows at t = 3 in slot 5. The result is ATE 0.0408 and RPE 0.0530, compared with an ATE of 0.7664 for odometry alone,
                        and <InlineMath math="\text{landmark\_rmse} = 0.0496"/>.
                    </p>
                    <p>
                        The chips change the noise the <em>filter assumes</em>. The noise in the scenario stays the same. With <code>sigma_xy</code> = 0 the
                        filter trusts the odometry position too much. Uncertainty in x and y then comes only from the heading, and ATE rises to 0.2224 and
                        landmark rmse to 0.1520. With <code>sigma_theta</code> = 0 the heading is never corrected, and its drift affects every landmark: ATE
                        is 0.6409 and landmark rmse 0.9443. With both at 0, the pose is pure dead reckoning (ATE 0.7664), and the landmarks are placed from
                        that drifting pose (rmse 0.9925).
                    </p>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 office01_landmarks에서 이 추정기를 브라우저로 실행한다. 기본값에서는 t = 0에 landmark 다섯 개가 추가되고, id 1이 t =
                        3에 slot 5로 들어온다. odometry만 쓰면 ATE가 0.7664인데, 이 필터의 결과는 ATE 0.0408, RPE 0.0530이고{" "}
                        <InlineMath math="\text{landmark\_rmse} = 0.0496"/>이다.
                    </p>
                    <p>
                        칩은 <em>필터가 가정하는</em> 노이즈를 바꾼다. 시나리오의 노이즈는 그대로다. <code>sigma_xy</code>를 0으로 두면 필터가 odometry의
                        위치를 지나치게 믿는다. x와 y의 불확실성이 heading을 통해서만 생기므로 ATE는 0.2224, landmark rmse는 0.1520으로 커진다.{" "}
                        <code>sigma_theta</code>를 0으로 두면 heading이 전혀 보정되지 않고, 그 drift가 모든 landmark에 영향을 준다. ATE는 0.6409, landmark
                        rmse는 0.9443이 된다. 둘 다 0이면 pose는 순수한 dead reckoning이고(ATE 0.7664), landmark는 drift한 pose를 기준으로 놓인다(rmse
                        0.9925).
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "office01_landmarks"}]}
                run={runEkfSlam}
                params={{x0: 0.875, y0: 4.625, theta_deg: 0, sigma_xy: 0.05, sigma_theta: 0.035, sigma_range: 0.05, sigma_bearing: 0.03}}
                chips={[{key: "sigma_xy", values: [0.05, 0]}, {key: "sigma_theta", values: [0.035, 0]}]}
                label={t(
                    "EKF-SLAM. With sigma_xy = 0, ATE rises from 0.0408 to 0.2224. With sigma_theta = 0, landmark rmse rises from 0.0496 to 0.9443.",
                    "EKF-SLAM. sigma_xy를 0으로 두면 ATE가 0.0408에서 0.2224로, sigma_theta를 0으로 두면 landmark rmse가 0.0496에서 0.9443으로 커진다.",
                )}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    These are the repository's Python and C++ sources. Both perform the same operations in the same order, and the sandbox above runs a
                    TypeScript version of the same algorithm. Covariance products compute the upper triangle and copy it below the diagonal, which keeps the
                    matrix symmetric. Besides the start pose, the algorithm has four parameters, all of them noise standard deviations.
                </p>}
                ko={<p>
                    저장소의 Python·C++ 소스다. 두 구현은 같은 연산을 같은 순서로 수행하며, 위 sandbox는 같은 알고리즘을 TypeScript로 옮긴 것이다. Covariance
                    곱은 상삼각만 계산하고 대각선 아래로 복사해 대칭을 유지한다. start pose를 빼면 파라미터는 네 개이며 모두 노이즈의 표준편차다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/slam/filter_based/ekf_slam.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/slam/filter_based/ekf_slam.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/slam/filter_based/ekf_slam.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/slam/filter_based/ekf_slam.hpp`,
                            },
                            {
                                name: "cpp/src/filter_based/ekf_slam.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/filter_based/ekf_slam.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "Estimator sources from the repository. The demo driver and the trace format are in demos/ and core/.",
                    "저장소의 추정기 소스. 데모 드라이버와 trace 형식은 demos/와 core/에 있다.",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    R. Smith, M. Self, P. Cheeseman,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.1987.1087846" target="_blank" rel="noopener noreferrer">
                        <em>Estimating Uncertain Spatial Relationships in Robotics</em>
                    </a>,
                    Proc. IEEE Int. Conf. on Robotics and Automation (ICRA), 1987 — the stochastic map: one state vector and one covariance for the robot and
                    all objects.
                </li>
                <li>
                    R. C. Smith, P. Cheeseman,{" "}
                    <a href="https://doi.org/10.1177/027836498600500404" target="_blank" rel="noopener noreferrer">
                        <em>On the Representation and Estimation of Spatial Uncertainty</em>
                    </a>,
                    International Journal of Robotics Research 5(4):56–68, 1986 — the preceding work on compounding and merging uncertain spatial
                    relationships.
                </li>
                <li>
                    H. Durrant-Whyte, T. Bailey,{" "}
                    <a href="https://doi.org/10.1109/MRA.2006.1638022" target="_blank" rel="noopener noreferrer">
                        <em>Simultaneous localization and mapping: part I</em>
                    </a>,
                    IEEE Robotics &amp; Automation Magazine 13(2):99–110, 2006 — a tutorial on the SLAM problem, including EKF-SLAM.
                </li>
            </ol>
        </>
    )
}

export default EkfSlamPage
