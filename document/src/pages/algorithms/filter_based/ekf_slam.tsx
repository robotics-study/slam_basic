import {T, useTr} from "../../../libs/i18n"
import {BlockMath, InlineMath} from "../../../components/math/Tex"
import Terms from "../../../components/math/Terms"
import Proof from "../../../components/math/Proof"
import Pseudocode from "../../../components/Pseudocode"
import CodeTabs from "../../../components/CodeTabs"
import PageLink from "../../../components/PageLink"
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
                en={<>
                    <p>
                        The features section produced landmark candidates with ids. This page uses{" "}
                        <InlineMath math="(id, bearing, range)"/> observations to estimate the pose and the map{" "}
                        <strong>together</strong>. The filtering section estimated the pose on a known map, and grid
                        mapping estimated the map from a known pose. When neither is known, the two errors are tied to
                        each other: a landmark placed from a wrong pose inherits the error of that pose, and a pose
                        corrected by that landmark inherits it back. Treating the two estimates as separate would
                        count the same error twice as if it were independent evidence. EKF-SLAM therefore keeps one
                        Gaussian over both, including the covariance between them. This augmented state goes back to
                        the stochastic map of Smith, Self &amp; Cheeseman (1987).
                    </p>
                    <p>
                        <strong>Given</strong> are the start pose, the odometry <InlineMath math="u_1, \dots, u_t"/>{" "}
                        and the observations <InlineMath math="z_1, \dots, z_t"/>, each with the id of the landmark it
                        belongs to. <strong>Sought</strong> is the mean and covariance of the current pose and of
                        every landmark seen so far. The assumptions are that landmarks do not move, that motion and
                        measurement noise are zero-mean, Gaussian and independent of each other and over time, and
                        that both models are close to linear over the width of the current uncertainty. The last
                        assumption is the one that fails first, and a section below shows how.
                    </p>
                </>}
                ko={<>
                    <p>
                        features 섹션에서는 id가 붙은 landmark 후보를 만들었다. 이 페이지에서는 <InlineMath math="(id, bearing, range)"/>{" "}
                        관측으로 pose와 지도를 <strong>함께</strong> 추정한다. filtering 섹션에서는 알려진 지도에서 pose를, 알려진 pose에서 지도를 추정했다.
                        둘 다 모르면 두 오차가 서로 얽힌다. 틀린 pose에서 놓은 landmark에는 그 pose의 오차가 옮겨 가고, 그 landmark로 보정한 pose에는 같은 오차가
                        되돌아온다. 두 추정을 따로 다루면 같은 오차를 독립된 증거로 두 번 세게 된다. 그래서 EKF-SLAM은 둘을 Gaussian 하나에 담고 둘 사이의
                        covariance까지 유지한다. 이런 augmented state는 Smith, Self &amp; Cheeseman(1987)의 stochastic map에서
                        나왔다.
                    </p>
                    <p>
                        <strong>주어지는 것</strong>은 start pose, odometry <InlineMath math="u_1, \dots, u_t"/>, 그리고 어느
                        landmark의 것인지 id가 붙은 관측 <InlineMath math="z_1, \dots, z_t"/>다. <strong>구하는 것</strong>은 현재
                        pose와 지금까지 본 모든 landmark의 평균과 covariance다. 가정은 세 가지다. landmark는 움직이지 않는다. motion noise와
                        measurement noise는 평균이 0인 Gaussian이고 서로, 그리고 시간에 대해 독립이다. 두 모델은 현재 불확실성의 폭 안에서 선형에 가깝다. 이 가운데
                        마지막 가정이 가장 먼저 깨지며, 어떻게 깨지는지는 아래에서 따로 다룬다.
                    </p>
                </>}
            />

            <h2>{t("The Augmented State", "Augmented State")}</h2>
            <T
                en={<>
                    <p>
                        The state vector stacks the pose and one <InlineMath math="(x, y)"/> pair per landmark
                        discovered so far. A single dense covariance <InlineMath math="\Sigma"/> covers all of it.
                    </p>
                </>}
                ko={<>
                    <p>
                        상태 벡터는 pose 뒤에 지금까지 발견한 landmark의 <InlineMath math="(x, y)"/> 쌍을 차례로 붙인 것이다. 상태 전체를 dense
                        covariance <InlineMath math="\Sigma"/> 하나로 나타낸다.
                    </p>
                </>}
            />
            <BlockMath math="x = \begin{bmatrix} x_p \\ l_0 \\ \vdots \\ l_{N-1} \end{bmatrix}, \quad x_p = \begin{bmatrix} p_x \\ p_y \\ \theta \end{bmatrix}, \qquad \Sigma = \begin{bmatrix} \Sigma_{pp} & \Sigma_{pm} \\ \Sigma_{mp} & \Sigma_{mm} \end{bmatrix}, \qquad \Sigma_{mm} = \begin{bmatrix} \Sigma_{00} & \Sigma_{01} & \cdots \\ \Sigma_{10} & \Sigma_{11} & \\ \vdots & & \ddots \end{bmatrix}"/>
            <Terms items={[
                ["x_p", <T en={<>the pose <InlineMath math="(p_x, p_y, \theta)"/> in world coordinates</>} ko={<>world 좌표의 pose <InlineMath math="(p_x, p_y, \theta)"/></>}/>],
                ["l_k", <T en={<>the position <InlineMath math="(l_{kx}, l_{ky})"/> of the landmark in slot <InlineMath math="k"/>, in world coordinates</>} ko={<>slot <InlineMath math="k"/>에 있는 landmark의 world 좌표 <InlineMath math="(l_{kx}, l_{ky})"/></>}/>],
                ["N,\\ n", <T en={<>the number of landmarks in the state and the state dimension <InlineMath math="n = 3 + 2N"/></>} ko={<>상태에 들어 있는 landmark 수와 상태 차원 <InlineMath math="n = 3 + 2N"/></>}/>],
                ["\\Sigma_{pp}", t("3×3 covariance of the pose", "pose의 3×3 covariance")],
                ["\\Sigma_{pm}", <T en={<>3×2N cross-covariance of the pose and the map, with <InlineMath math="\Sigma_{mp} = \Sigma_{pm}^\top"/></>} ko={<>pose와 지도의 3×2N cross-covariance. <InlineMath math="\Sigma_{mp} = \Sigma_{pm}^\top"/>이다</>}/>],
                ["\\Sigma_{mm}", <T en={<>2N×2N covariance of the map. Its off-diagonal blocks <InlineMath math="\Sigma_{ij}"/> relate landmark <InlineMath math="i"/> to landmark <InlineMath math="j"/></>} ko={<>지도의 2N×2N covariance. off-diagonal 블록 <InlineMath math="\Sigma_{ij}"/>는 landmark <InlineMath math="i"/>와 <InlineMath math="j"/>의 관계를 나타낸다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The start pose is declared and taken as known, so <InlineMath math="\Sigma"/> starts as a 3×3
                        zero matrix. This also fixes the coordinate frame, which the observations alone could not do:
                        moving and rotating the whole world together with the robot leaves every range and bearing
                        unchanged. Pose uncertainty then enters through <InlineMath math="Q"/>, the odometry noise the
                        filter assumes. By default it is equal to the noise the simulator adds.
                    </p>
                    <p>
                        The scenario office01_landmarks is a straight path to the east along{" "}
                        <InlineMath math="y = 4.625"/>, from x = 0.875 to x = 10.125 in steps of 0.4 m (25 steps, seed
                        42), with ten point landmarks. A landmark is observed when it is within 6 m and no occupied
                        cell blocks the line to it. Landmarks are added in the order they are <em>first observed</em>,
                        not in id order, so the filter keeps a table from id to position in the state (slot). At t = 0
                        five landmarks are visible, ids {'{'}0, 2, 3, 4, 5{'}'}, and take slots 0 to 4. Id 1 is hidden
                        behind an obstacle until t = 3 and gets <strong>slot 5</strong>. Ids 6 and 8 appear at t = 10
                        and t = 13 after the door, and ids 7 and 9 at t = 20 and t = 23. The final slot order is{" "}
                        <InlineMath math="[0, 2, 3, 4, 5, 1, 6, 8, 7, 9]"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        start pose는 선언된 값이고 정확히 안다고 본다. 그래서 <InlineMath math="\Sigma"/>는 3×3 영행렬에서 시작한다. 이 선언은 좌표계를
                        고정하는 역할도 한다. 관측만으로는 좌표계를 정할 수 없다. 세계 전체를 로봇과 함께 옮기고 돌려도 모든 range와 bearing이 그대로이기 때문이다. pose의
                        불확실성은 이후 필터가 가정하는 odometry 노이즈 <InlineMath math="Q"/>를 통해 들어온다. 기본값은 시뮬레이터가 넣는 노이즈와 같다.
                    </p>
                    <p>
                        시나리오 office01_landmarks는 <InlineMath math="y = 4.625"/>를 따라 x = 0.875에서 10.125까지 동쪽으로 0.4 m씩
                        직진하는 경로이고(25 스텝, 시드 42), 점 landmark가 열 개 있다. 거리가 6 m 이내이고 사이에 occupied cell이 없으면 관측된다.
                        landmark는 id 순서가 아니라 <em>처음 관측된 순서</em>로 상태에 추가된다. 그래서 필터는 id가 상태의 몇 번째 자리(slot)에 있는지를 표로
                        관리한다. t = 0에는 id {'{'}0, 2, 3, 4, 5{'}'} 다섯 개가 보여 slot 0–4에 들어간다. id 1은 장애물에 가려져 있다가 t = 3에
                        관측되어 <strong>slot 5</strong>가 된다. id 6과 8은 문을 지난 뒤 t = 10과 t = 13에, id 7과 9는 t = 20과 t = 23에
                        나타난다. 최종 slot 순서는 <InlineMath math="[0, 2, 3, 4, 5, 1, 6, 8, 7, 9]"/>이다.
                    </p>
                </>}
            />

            <h2>{t("Prediction and the Motion Jacobian", "Prediction과 motion Jacobian")}</h2>
            <T
                en={<>
                    <p>
                        The odometry reports a displacement in the robot frame. The motion model composes it with the
                        previous pose, and the landmarks stay where they are.
                    </p>
                </>}
                ko={<>
                    <p>
                        odometry는 robot frame에서 잰 이동량이다. motion model은 이를 직전 pose에 합성하고, landmark는 제자리에 둔다.
                    </p>
                </>}
            />
            <BlockMath math="x_p' = x_p \oplus u + w = \begin{bmatrix} p_x + c\,dx - s\,dy \\ p_y + s\,dx + c\,dy \\ \theta + d\theta \end{bmatrix} + w, \qquad l_k' = l_k, \qquad w \sim \mathcal N(0, Q)"/>
            <Terms items={[
                ["u = (dx, dy, d\\theta)", t("the odometry of this step, in the frame of the previous pose", "이번 스텝의 odometry. 직전 pose의 frame에서 잰 값이다")],
                ["c,\\ s", <T en={<><InlineMath math="\cos\theta"/> and <InlineMath math="\sin\theta"/> of the heading before the move</>} ko={<>이동하기 전 heading의 <InlineMath math="\cos\theta"/>, <InlineMath math="\sin\theta"/></>}/>],
                ["x_p',\\ l_k'", t("the pose and the landmark after the move", "이동한 뒤의 pose와 landmark")],
                ["w,\\ Q", <T en={<>the motion noise and its covariance <InlineMath math="Q = \mathrm{diag}(\sigma_{xy}^2, \sigma_{xy}^2, \sigma_\theta^2)"/></>} ko={<>motion noise와 그 covariance <InlineMath math="Q = \mathrm{diag}(\sigma_{xy}^2, \sigma_{xy}^2, \sigma_\theta^2)"/></>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The simulator adds its noise to <InlineMath math="u"/>, in the robot frame, while the filter
                        adds <InlineMath math="Q"/> in the world frame. For the position part the two agree because
                        the noise is isotropic:{" "}
                        <InlineMath math="R(\theta)\,\sigma_{xy}^2 I\,R(\theta)^\top = \sigma_{xy}^2 I"/>. With
                        different noise along and across the direction of travel, <InlineMath math="Q"/> would have to
                        be rotated by the heading first.
                    </p>
                    <p>
                        Only the derivative with respect to <InlineMath math="\theta"/> is not trivial. Since{" "}
                        <InlineMath math="\partial c/\partial\theta = -s"/> and{" "}
                        <InlineMath math="\partial s/\partial\theta = c"/>, differentiating the first two rows gives
                        the last column of the Jacobian:
                    </p>
                </>}
                ko={<>
                    <p>
                        시뮬레이터는 robot frame의 <InlineMath math="u"/>에 노이즈를 더하고, 필터는 world frame에서{" "}
                        <InlineMath math="Q"/>를 더한다. 위치 성분에서는 노이즈가 등방이므로 둘이 같다.{" "}
                        <InlineMath math="R(\theta)\,\sigma_{xy}^2 I\,R(\theta)^\top = \sigma_{xy}^2 I"/>이기 때문이다. 진행
                        방향과 그 수직 방향의 노이즈가 다르다면 <InlineMath math="Q"/>를 heading만큼 먼저 돌려야 한다.
                    </p>
                    <p>
                        미분에서 자명하지 않은 것은 <InlineMath math="\theta"/>에 대한 것뿐이다.{" "}
                        <InlineMath math="\partial c/\partial\theta = -s"/>,{" "}
                        <InlineMath math="\partial s/\partial\theta = c"/>이므로 처음 두 행을 미분하면 Jacobian의 마지막 열이 나온다.
                    </p>
                </>}
            />
            <BlockMath math="J = \frac{\partial (x_p \oplus u)}{\partial x_p} = \begin{bmatrix} 1 & 0 & -s\,dx - c\,dy \\ 0 & 1 & c\,dx - s\,dy \\ 0 & 0 & 1 \end{bmatrix}, \qquad F = \begin{bmatrix} J & 0 \\ 0 & I_{2N} \end{bmatrix}"/>
            <Terms items={[
                ["J", t("new term: the Jacobian of the motion model with respect to the pose, evaluated at the mean before the move", "새로 추가된 항. motion model을 pose로 미분한 Jacobian. 이동하기 전의 평균에서 계산한다")],
                ["F", t("new term: the Jacobian of the whole state. The identity block says that landmarks are static", "새로 추가된 항. 상태 전체의 Jacobian. 단위행렬 블록은 landmark가 움직이지 않는다는 뜻이다")],
                ["dx,\\ dy,\\ c,\\ s", t("the odometry displacement and the cosine and sine of the heading, as above", "위에서 정의한 odometry 이동량과 heading의 cos, sin")],
            ]}/>
            <T
                en={<>
                    <p>
                        Let <InlineMath math="e"/> be the error of the state, true value minus estimate. To first
                        order the error after the move is <InlineMath math="e' = Fe + w"/>. The noise is independent
                        of the past, so <InlineMath math="E[e\,w^\top] = 0"/> and the covariance is{" "}
                        <InlineMath math="E[e'e'^\top] = F\Sigma F^\top + Q"/>, where <InlineMath math="Q"/> is padded
                        with zeros for the landmarks. Multiplying out the blocks shows what prediction changes:
                    </p>
                </>}
                ko={<>
                    <p>
                        상태의 오차, 즉 참값에서 추정값을 뺀 것을 <InlineMath math="e"/>라고 하자. 일차 근사로 이동한 뒤의 오차는{" "}
                        <InlineMath math="e' = Fe + w"/>다. 노이즈는 과거와 독립이므로 <InlineMath math="E[e\,w^\top] = 0"/>이고,
                        covariance는 <InlineMath math="E[e'e'^\top] = F\Sigma F^\top + Q"/>가 된다. 여기서{" "}
                        <InlineMath math="Q"/>의 landmark 자리는 0으로 채운다. 블록별로 곱해 보면 prediction이 무엇을 바꾸는지 알 수 있다.
                    </p>
                </>}
            />
            <BlockMath math="\bar\Sigma = \begin{bmatrix} J\Sigma_{pp}J^\top + Q & J\Sigma_{pm} \\ \Sigma_{mp}J^\top & \Sigma_{mm} \end{bmatrix}"/>
            <Terms items={[
                ["\\bar\\Sigma", t("new term: the covariance after prediction and before the observations", "새로 추가된 항. prediction을 마치고 관측을 반영하기 전의 covariance")],
                ["\\Sigma_{pp},\\ \\Sigma_{pm},\\ \\Sigma_{mm}", t("the pose, pose–map and map blocks before the move", "이동하기 전의 pose, pose–지도, 지도 블록")],
                ["J,\\ Q", t("the motion Jacobian and the motion noise covariance", "motion Jacobian과 motion noise covariance")],
            ]}/>
            <T
                en={<>
                    <p>
                        The map block does not change. Moving gives no information about the landmarks and adds no
                        uncertainty to them. The pose block grows by <InlineMath math="Q"/>, and the heading variance
                        leaks into the position through the last column of <InlineMath math="J"/>: a heading error{" "}
                        <InlineMath math="\delta\theta"/> moves the end of a straight step of length{" "}
                        <InlineMath math="d"/> sideways by about <InlineMath math="d\,\delta\theta"/>. If the filter
                        assumes <InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>, the pose block starts at zero
                        and stays there, and no observation can correct the pose. The filter then does pure dead
                        reckoning, and with noiseless odometry as well, the estimated pose equals the ground truth.
                    </p>
                </>}
                ko={<>
                    <p>
                        지도 블록은 변하지 않는다. 움직이는 것만으로는 landmark에 대해 새로 알게 되는 것도, 더 모르게 되는 것도 없다. pose 블록은{" "}
                        <InlineMath math="Q"/>만큼 커지고, heading의 분산은 <InlineMath math="J"/>의 마지막 열을 통해 위치로 번진다. heading
                        오차가 <InlineMath math="\delta\theta"/>이면 길이 <InlineMath math="d"/>인 직선 이동의 끝이 옆으로 약{" "}
                        <InlineMath math="d\,\delta\theta"/>만큼 어긋난다. 필터가{" "}
                        <InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>을 가정하면 pose 블록이 0에서 시작해 끝까지 0이고, 어떤 관측도
                        pose를 고치지 못한다. 순수한 dead reckoning이 되는 것이다. odometry에도 노이즈가 없으면 추정 pose는 ground truth와 같다.
                    </p>
                </>}
            />

            <h2>{t("Update and the Measurement Jacobian", "Update와 measurement Jacobian")}</h2>
            <T
                en={<>
                    <p>
                        An observation is the range and the bearing of one landmark, seen from the robot. Let{" "}
                        <InlineMath math="(dx, dy)"/> now denote the vector from the robot to that landmark.
                    </p>
                </>}
                ko={<>
                    <p>
                        관측은 로봇에서 본 landmark 하나의 range와 bearing이다. 이제부터 <InlineMath math="(dx, dy)"/>는 로봇에서 그 landmark로
                        가는 벡터를 뜻한다.
                    </p>
                </>}
            />
            <BlockMath math="z = \begin{bmatrix} z_r \\ z_b \end{bmatrix} = h(x_p, l) + v, \qquad h(x_p, l) = \begin{bmatrix} \sqrt{dx^2 + dy^2} \\ \operatorname{atan2}(dy, dx) - \theta \end{bmatrix}, \qquad v \sim \mathcal N(0, R)"/>
            <Terms items={[
                ["z_r,\\ z_b", t("the measured range (m) and bearing (rad, relative to the heading)", "측정한 range(m)와 bearing(rad, heading 기준)")],
                ["dx,\\ dy", <T en={<>the components of <InlineMath math="l - (p_x, p_y)"/>, the vector from the robot to the landmark</>} ko={<>로봇에서 landmark로 가는 벡터 <InlineMath math="l - (p_x, p_y)"/>의 성분</>}/>],
                ["h", t("new term: the measurement model: what the sensor would read without noise", "새로 추가된 항. measurement model. 노이즈가 없을 때 센서가 읽을 값이다")],
                ["v,\\ R", <T en={<>new term: the measurement noise and its covariance <InlineMath math="R = \mathrm{diag}(\sigma_r^2, \sigma_b^2)"/></>} ko={<>새로 추가된 항. measurement noise와 그 covariance <InlineMath math="R = \mathrm{diag}(\sigma_r^2, \sigma_b^2)"/></>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        Write <InlineMath math="\hat r = \sqrt{dx^2+dy^2}"/> and{" "}
                        <InlineMath math="\beta = \operatorname{atan2}(dy, dx)"/>, so that{" "}
                        <InlineMath math="dx = \hat r\cos\beta"/> and <InlineMath math="dy = \hat r\sin\beta"/>. The
                        derivatives of the range are <InlineMath math="\partial\hat r/\partial l = (dx, dy)/\hat r"/>.
                        Those of the angle follow from{" "}
                        <InlineMath math="\partial\operatorname{atan2}/\partial dy = dx/\hat r^2"/> and{" "}
                        <InlineMath math="\partial\operatorname{atan2}/\partial dx = -dy/\hat r^2"/>. The measurement
                        depends on the positions only through <InlineMath math="l - (p_x, p_y)"/>, so the derivative
                        with respect to the robot position is the same with the opposite sign, and the heading enters
                        the bearing with <InlineMath math="-1"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="\hat r = \sqrt{dx^2+dy^2}"/>,{" "}
                        <InlineMath math="\beta = \operatorname{atan2}(dy, dx)"/>라고 쓰면{" "}
                        <InlineMath math="dx = \hat r\cos\beta"/>, <InlineMath math="dy = \hat r\sin\beta"/>다. range의
                        미분은 <InlineMath math="\partial\hat r/\partial l = (dx, dy)/\hat r"/>이다. 각도의 미분은{" "}
                        <InlineMath math="\partial\operatorname{atan2}/\partial dy = dx/\hat r^2"/>,{" "}
                        <InlineMath math="\partial\operatorname{atan2}/\partial dx = -dy/\hat r^2"/>에서 나온다. 측정은 두 위치에{" "}
                        <InlineMath math="l - (p_x, p_y)"/>를 통해서만 의존하므로, 로봇 위치에 대한 미분은 부호만 반대다. heading은 bearing에{" "}
                        <InlineMath math="-1"/>로 들어간다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} B = \frac{\partial h}{\partial l} = \begin{bmatrix} \cos\beta & \sin\beta \\ -\sin\beta/\hat r & \cos\beta/\hat r \end{bmatrix}, \\[6pt] H_p = \frac{\partial h}{\partial x_p} = \begin{bmatrix} -\cos\beta & -\sin\beta & 0 \\ \sin\beta/\hat r & -\cos\beta/\hat r & -1 \end{bmatrix}, \\[6pt] H = \begin{bmatrix} H_p & 0 \cdots 0 & B & 0 \cdots 0 \end{bmatrix} \end{gathered}"/>
            <Terms items={[
                ["B", <T en={<>new term: 2×2 Jacobian with respect to the observed landmark, with determinant <InlineMath math="1/\hat r"/></>} ko={<>새로 추가된 항. 관측한 landmark에 대한 2×2 Jacobian. determinant는 <InlineMath math="1/\hat r"/>이다</>}/>],
                ["H_p", t("new term: 2×3 Jacobian with respect to the pose", "새로 추가된 항. pose에 대한 2×3 Jacobian")],
                ["H", t("new term: 2×n Jacobian of the whole state. Only five columns are nonzero: three for the pose and two for the observed landmark", "새로 추가된 항. 상태 전체의 2×n Jacobian. pose의 세 열과 관측한 landmark의 두 열, 이렇게 다섯 열만 0이 아니다")],
                ["\\hat r,\\ \\beta", t("the predicted distance to the landmark and its direction in the world frame", "landmark까지의 예측 거리와 world frame에서의 방향")],
            ]}/>
            <T
                en={<>
                    <p>
                        The first row of <InlineMath math="B"/> is the unit vector pointing at the landmark, because
                        the range changes only when the landmark moves along the line of sight. The second row is the
                        perpendicular unit vector divided by <InlineMath math="\hat r"/>: a sideways displacement
                        changes the bearing less the farther the landmark is. The update then follows from the general
                        formula for a linear measurement of a Gaussian:
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="B"/>의 첫 행은 landmark를 향하는 단위벡터다. range는 landmark가 시선 방향으로 움직일 때만 변하기 때문이다. 둘째
                        행은 그에 수직인 단위벡터를 <InlineMath math="\hat r"/>로 나눈 것이다. 같은 거리만큼 옆으로 움직여도 landmark가 멀수록 bearing은
                        적게 변한다. update는 Gaussian을 선형으로 측정했을 때의 일반 공식을 따른다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} y = z - h(\hat x), \qquad S = H\bar\Sigma H^\top + R, \qquad K = \bar\Sigma H^\top S^{-1}, \\[6pt] \hat x \leftarrow \hat x + K y, \qquad \Sigma = (I - KH)\bar\Sigma \end{gathered}"/>
            <Terms items={[
                ["y", <T en={<>new term: the innovation, measured minus predicted observation. The bearing component is wrapped to <InlineMath math="[-\pi, \pi)"/></>} ko={<>새로 추가된 항. innovation. 측정값에서 예측값을 뺀 것이고, bearing 성분은 <InlineMath math="[-\pi, \pi)"/>로 wrap한다</>}/>],
                ["S", <T en={<>new term: 2×2 covariance of the innovation: the uncertainty of the state seen through <InlineMath math="H"/>, plus the sensor noise</>} ko={<>새로 추가된 항. innovation의 2×2 covariance. <InlineMath math="H"/>를 통해 본 상태의 불확실성에 센서 노이즈를 더한 것이다</>}/>],
                ["K", t("new term: n×2 Kalman gain", "새로 추가된 항. n×2 Kalman gain")],
                ["\\hat x,\\ \\bar\\Sigma,\\ \\Sigma", t("the mean, the covariance before the update and the covariance after it", "평균, update 전의 covariance, update 후의 covariance")],
                ["H,\\ R,\\ z", t("the measurement Jacobian, the measurement noise covariance and the observation", "measurement Jacobian, measurement noise covariance, 관측")],
            ]}/>
            <T
                en={<>
                    <p>
                        Because only five columns of <InlineMath math="H"/> are nonzero, the gain of any state
                        component <InlineMath math="i"/> is{" "}
                        <InlineMath math="K_i = (\bar\Sigma_{ip}H_p^\top + \bar\Sigma_{il}B^\top)S^{-1}"/>. A
                        component is corrected in proportion to its covariance with the pose and with the observed
                        landmark. This is how observing one landmark also corrects landmarks that are out of view, and
                        it is the reason the off-diagonal blocks have to be stored.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="H"/>에서 0이 아닌 열이 다섯뿐이므로, 상태 성분 <InlineMath math="i"/>의 gain은{" "}
                        <InlineMath math="K_i = (\bar\Sigma_{ip}H_p^\top + \bar\Sigma_{il}B^\top)S^{-1}"/>이다. 각 성분은
                        pose 및 관측한 landmark와의 covariance에 비례해 보정된다. landmark 하나를 관측했을 때 시야 밖의 landmark까지 보정되는 것은 이
                        때문이며, off-diagonal 블록을 저장해야 하는 이유이기도 하다.
                    </p>
                </>}
            />
            <Proof title={t("Proposition (this gain minimizes the covariance)", "명제 (이 gain이 covariance를 최소로 한다)")}>
                <T
                    en={<>
                        <p>
                            For any gain <InlineMath math="K"/> the updated error is{" "}
                            <InlineMath math="e^+ = (I - KH)e - Kv"/>. The noise <InlineMath math="v"/> is independent
                            of <InlineMath math="e"/>, so with <InlineMath math="A = I - KH"/> its covariance is
                        </p>
                    </>}
                    ko={<>
                        <p>
                            임의의 gain <InlineMath math="K"/>에 대해 update 후의 오차는{" "}
                            <InlineMath math="e^+ = (I - KH)e - Kv"/>다. 노이즈 <InlineMath math="v"/>가{" "}
                            <InlineMath math="e"/>와 독립이므로, <InlineMath math="A = I - KH"/>라고 하면 covariance는 다음과 같다.
                        </p>
                    </>}
                />
                <BlockMath math="\Sigma^+(K) = A\bar\Sigma A^\top + KRK^\top = \bar\Sigma - KH\bar\Sigma - \bar\Sigma H^\top K^\top + KSK^\top"/>
                <Terms items={[
                    ["K", t("an arbitrary n×2 gain, not yet the optimal one", "임의의 n×2 gain. 아직 최적값이 아니다")],
                    ["A", <T en={<>shorthand for <InlineMath math="I - KH"/></>} ko={<><InlineMath math="I - KH"/>를 줄여 쓴 것</>}/>],
                    ["\\bar\\Sigma,\\ R,\\ S", <T en={<>the prior covariance, the measurement noise covariance and the innovation covariance <InlineMath math="H\bar\Sigma H^\top + R"/></>} ko={<>prior covariance, measurement noise covariance, innovation covariance <InlineMath math="H\bar\Sigma H^\top + R"/></>}/>],
                    ["\\Sigma^+(K)", t("new term: the covariance after an update with this gain", "새로 추가된 항. 이 gain으로 update한 뒤의 covariance")],
                ]}/>
                <T
                    en={<>
                        <p>
                            This expression is the <strong>Joseph form</strong>, and it holds for every gain. Let{" "}
                            <InlineMath math="K^* = \bar\Sigma H^\top S^{-1}"/>, so that{" "}
                            <InlineMath math="\bar\Sigma H^\top = K^*S"/>. Substituting this in the two linear terms
                            and completing the square gives
                        </p>
                    </>}
                    ko={<>
                        <p>
                            이 식이 <strong>Joseph form</strong>이며 어떤 gain에 대해서도 성립한다.{" "}
                            <InlineMath math="K^* = \bar\Sigma H^\top S^{-1}"/>이라고 하면{" "}
                            <InlineMath math="\bar\Sigma H^\top = K^*S"/>다. 두 일차항에 대입해 완전제곱 꼴로 묶으면 다음을 얻는다.
                        </p>
                    </>}
                />
                <BlockMath math="\Sigma^+(K) = \bar\Sigma - K^*SK^{*\top} + (K - K^*)\,S\,(K - K^*)^\top"/>
                <Terms items={[
                    ["K^*", <T en={<>the gain <InlineMath math="\bar\Sigma H^\top S^{-1}"/></>} ko={<>gain <InlineMath math="\bar\Sigma H^\top S^{-1}"/></>}/>],
                    ["\\bar\\Sigma,\\ S,\\ K", t("the prior covariance, the innovation covariance and an arbitrary gain", "prior covariance, innovation covariance, 임의의 gain")],
                ]}/>
                <T
                    en={<>
                        <p>
                            The last term is positive semidefinite and vanishes at <InlineMath math="K = K^*"/>, so{" "}
                            <InlineMath math="\Sigma^+(K) \succeq \Sigma^+(K^*)"/> for every <InlineMath math="K"/>.
                            At the minimum{" "}
                            <InlineMath math="\Sigma^+ = \bar\Sigma - K^*H\bar\Sigma = (I - K^*H)\bar\Sigma"/>, which
                            is the short form above. The short form is valid only for the optimal gain. The Joseph
                            form is a sum of two positive semidefinite terms whatever the gain, so a gain perturbed by
                            rounding cannot make it indefinite. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            마지막 항은 positive semidefinite이고 <InlineMath math="K = K^*"/>에서 0이 된다. 따라서 모든{" "}
                            <InlineMath math="K"/>에 대해 <InlineMath math="\Sigma^+(K) \succeq \Sigma^+(K^*)"/>이다.
                            최솟값에서는 <InlineMath math="\Sigma^+ = \bar\Sigma - K^*H\bar\Sigma = (I - K^*H)\bar\Sigma"/>가
                            되어 위의 짧은 식과 같다. 짧은 식은 최적 gain에서만 맞다. Joseph form은 gain이 무엇이든 positive semidefinite인 두 항의
                            합이므로, gain에 반올림 오차가 있어도 indefinite가 되지 않는다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("State Augmentation for a New Landmark", "새 landmark의 state augmentation")}</h2>
            <T
                en={<>
                    <p>
                        The first observation of a landmark cannot be compared with a prediction, because the state
                        has no position for it. It is used to create one. The measurement model can be solved for the
                        landmark: go from the current pose a distance <InlineMath math="z_r"/> in the direction{" "}
                        <InlineMath math="\hat\theta + z_b"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        처음 본 landmark는 상태에 위치가 없으므로 예측과 비교할 수 없다. 이 관측은 위치를 새로 만드는 데 쓴다. measurement model은 landmark에
                        대해 풀 수 있다. 현재 pose에서 <InlineMath math="\hat\theta + z_b"/> 방향으로 <InlineMath math="z_r"/>만큼 간
                        점이다.
                    </p>
                </>}
            />
            <BlockMath math="\hat l = \begin{bmatrix} \hat p_x + z_r\cos(\hat\theta + z_b) \\ \hat p_y + z_r\sin(\hat\theta + z_b) \end{bmatrix}, \qquad h(\hat x_p, \hat l) = z"/>
            <Terms items={[
                ["\\hat l", t("new term: the initial mean of the landmark, the observation back-projected through the current pose", "새로 추가된 항. landmark의 초기 평균. 관측을 현재 pose로 back-projection한 점이다")],
                ["\\hat x_p = (\\hat p_x, \\hat p_y, \\hat\\theta)", t("the current pose estimate", "현재 pose의 추정값")],
                ["z = (z_r, z_b)", t("the first observation of the landmark, range and bearing", "이 landmark의 첫 관측. range와 bearing이다")],
                ["h", t("the measurement model. Its value at the new point is the observation itself, so the innovation is zero", "measurement model. 새로 만든 점에서의 값이 관측과 같으므로 innovation은 0이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        Its covariance follows from the same linearization. The true values satisfy{" "}
                        <InlineMath math="z = h(x_p, l) + v"/>. Expanding around the estimates, with{" "}
                        <InlineMath math="e_p"/> and <InlineMath math="e_l"/> for the errors of the pose and the new
                        landmark, gives <InlineMath math="z = h(\hat x_p, \hat l) + H_pe_p + Be_l + v"/>. The first
                        term equals <InlineMath math="z"/>, so what remains is zero, and it can be solved for the
                        error of the landmark:
                    </p>
                </>}
                ko={<>
                    <p>
                        covariance도 같은 선형화에서 나온다. 참값은 <InlineMath math="z = h(x_p, l) + v"/>를 만족한다. pose와 새 landmark의
                        오차를 <InlineMath math="e_p"/>, <InlineMath math="e_l"/>이라고 하고 추정값 주위에서 전개하면{" "}
                        <InlineMath math="z = h(\hat x_p, \hat l) + H_pe_p + Be_l + v"/>다. 첫 항이{" "}
                        <InlineMath math="z"/>와 같으므로 나머지의 합은 0이고, 이를 landmark의 오차에 대해 풀 수 있다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} e_l = -B^{-1}(H_p e_p + v) \quad\Longrightarrow\quad \Sigma_{ll} = B^{-1} W B^{-\top}, \quad W = H_p\Sigma_{pp}H_p^\top + R, \\[6pt] \Sigma_{:,l} = -G B^{-\top}, \quad G = \Sigma_{:,p}H_p^\top \end{gathered}"/>
            <Terms items={[
                ["e_p,\\ e_l", t("new term: the errors (true minus estimated) of the pose and of the new landmark", "새로 추가된 항. pose와 새 landmark의 오차(참값 − 추정값)")],
                ["\\Sigma_{ll}", t("new term: the 2×2 covariance block of the new landmark", "새로 추가된 항. 새 landmark의 2×2 covariance 블록")],
                ["\\Sigma_{:,l}", t("new term: its cross-covariance columns with everything already in the state", "새로 추가된 항. 이미 상태에 있는 모든 성분과의 cross-covariance 열")],
                ["W", <T en={<>new term: covariance of <InlineMath math="H_pe_p + v"/>: pose uncertainty seen by the sensor plus sensor noise</>} ko={<>새로 추가된 항. <InlineMath math="H_pe_p + v"/>의 covariance. 센서가 보는 pose의 불확실성에 센서 노이즈를 더한 것이다</>}/>],
                ["G", <T en={<>new term: covariance of the state with <InlineMath math="H_pe_p"/>, an n×2 matrix. <InlineMath math="\Sigma_{:,p}"/> is the three pose columns of <InlineMath math="\Sigma"/></>} ko={<>새로 추가된 항. 상태와 <InlineMath math="H_pe_p"/>의 covariance인 n×2 행렬. <InlineMath math="\Sigma_{:,p}"/>는 <InlineMath math="\Sigma"/>에서 pose에 해당하는 세 열이다</>}/>],
                ["B,\\ H_p,\\ R,\\ v", t("the measurement Jacobians with respect to the landmark and the pose, and the measurement noise", "landmark와 pose에 대한 measurement Jacobian, measurement noise")],
            ]}/>
            <T
                en={<>
                    <p>
                        Both formulas are expectations of products: <InlineMath math="\Sigma_{ll} = E[e_le_l^\top]"/>{" "}
                        and <InlineMath math="\Sigma_{:,l} = E[e\,e_l^\top]"/>, using that <InlineMath math="v"/> is
                        independent of <InlineMath math="e"/>. The inverse of <InlineMath math="B"/> always exists
                        because <InlineMath math="\det B = 1/\hat r \neq 0"/>. Writing it out makes the result
                        readable:
                    </p>
                </>}
                ko={<>
                    <p>
                        두 식은 모두 곱의 기댓값이다. <InlineMath math="v"/>가 <InlineMath math="e"/>와 독립이라는 점을 써서{" "}
                        <InlineMath math="\Sigma_{ll} = E[e_le_l^\top]"/>와{" "}
                        <InlineMath math="\Sigma_{:,l} = E[e\,e_l^\top]"/>를 계산하면 된다.{" "}
                        <InlineMath math="\det B = 1/\hat r \neq 0"/>이므로 <InlineMath math="B"/>의 역행렬은 항상 존재한다. 이를 직접
                        쓰면 결과의 뜻이 드러난다.
                    </p>
                </>}
            />
            <BlockMath math="B^{-1} = \begin{bmatrix} \cos\beta & -\hat r\sin\beta \\ \sin\beta & \hat r\cos\beta \end{bmatrix}, \qquad -B^{-1}H_p = \begin{bmatrix} 1 & 0 & -\hat r\sin\beta \\ 0 & 1 & \hat r\cos\beta \end{bmatrix}"/>
            <Terms items={[
                ["\\beta,\\ \\hat r", t("direction of the landmark in the world frame and its distance", "world frame에서 landmark의 방향과 거리")],
                ["B,\\ H_p", t("the measurement Jacobians with respect to the landmark and the pose", "landmark와 pose에 대한 measurement Jacobian")],
                ["-B^{-1}H_p", t("how a pose error moves the new landmark: a position error is copied, a heading error is multiplied by the distance and acts sideways", "pose 오차가 새 landmark를 옮기는 방식. 위치 오차는 그대로 옮겨 가고, heading 오차는 거리만큼 곱해져 시선의 수직 방향으로 작용한다")],
            ]}/>
            <Proof title={t("Proposition (augmentation is the limit of an update with an uninformative prior)", "명제 (augmentation은 정보가 없는 prior로 update한 극한이다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Put the landmark in the state beforehand with mean{" "}
                            <InlineMath math="\hat l"/>, covariance <InlineMath math="\lambda I"/> and no correlation
                            with anything else, and apply an ordinary update with its observation. As{" "}
                            <InlineMath math="\lambda \to \infty"/> the pose is not changed, and the covariance tends
                            to the blocks above.
                        </p>
                        <p>
                            <strong>Proof.</strong> The innovation is zero, so no mean changes. The innovation
                            covariance is <InlineMath math="S = W + \lambda BB^\top"/>. The gain of the old state is{" "}
                            <InlineMath math="GS^{-1} \to 0"/>, so its covariance does not change. For the
                            cross-covariance, the update subtracts <InlineMath math="GS^{-1}(\lambda B^\top)^\top"/>,
                            and <InlineMath math="GS^{-1}\lambda B \to G(BB^\top)^{-1}B = GB^{-\top}"/>, which leaves{" "}
                            <InlineMath math="-GB^{-\top}"/>. For the landmark block, expand the inverse in powers of{" "}
                            <InlineMath math="1/\lambda"/>:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> landmark를 미리 평균 <InlineMath math="\hat l"/>, covariance{" "}
                            <InlineMath math="\lambda I"/>로 상태에 넣어 두고 다른 성분과의 상관은 없다고 하자. 여기에 그 landmark의 관측으로 보통의
                            update를 적용한다. <InlineMath math="\lambda \to \infty"/>이면 pose는 변하지 않고 covariance는 위의 블록으로
                            수렴한다.
                        </p>
                        <p>
                            <strong>증명.</strong> innovation이 0이므로 평균은 변하지 않는다. innovation covariance는{" "}
                            <InlineMath math="S = W + \lambda BB^\top"/>다. 기존 상태의 gain은{" "}
                            <InlineMath math="GS^{-1} \to 0"/>이므로 그 covariance도 변하지 않는다. cross-covariance에서는 update가{" "}
                            <InlineMath math="GS^{-1}(\lambda B^\top)^\top"/>를 뺀다.{" "}
                            <InlineMath math="GS^{-1}\lambda B \to G(BB^\top)^{-1}B = GB^{-\top}"/>이므로{" "}
                            <InlineMath math="-GB^{-\top}"/>가 남는다. landmark 블록은 역행렬을 <InlineMath math="1/\lambda"/>의
                            거듭제곱으로 전개해 구한다.
                        </p>
                    </>}
                />
                <BlockMath math="\begin{aligned} \lambda I - \lambda^2 B^\top S^{-1} B &= \lambda I - \lambda^2 B^\top\!\left[\tfrac1\lambda B^{-\top}B^{-1} - \tfrac1{\lambda^2}B^{-\top}B^{-1}WB^{-\top}B^{-1} + O(\lambda^{-3})\right]\!B \\[6pt] &= B^{-1}WB^{-\top} + O(\lambda^{-1}) \end{aligned}"/>
                <Terms items={[
                    ["\\lambda", t("the prior variance given to the unseen landmark", "아직 보지 않은 landmark에 준 prior 분산")],
                    ["S", <T en={<>the innovation covariance <InlineMath math="W + \lambda BB^\top"/></>} ko={<>innovation covariance <InlineMath math="W + \lambda BB^\top"/></>}/>],
                    ["B,\\ W", <T en={<>the landmark Jacobian and the covariance <InlineMath math="H_p\Sigma_{pp}H_p^\top + R"/></>} ko={<>landmark에 대한 Jacobian과 covariance <InlineMath math="H_p\Sigma_{pp}H_p^\top + R"/></>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            A landmark at an unknown position therefore carries no information about the pose.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            따라서 위치를 모르는 landmark는 pose에 대해 아무 정보도 주지 않는다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        At t = 0 the pose covariance is zero. Then <InlineMath math="W = R"/>, the new block is the
                        measurement noise rotated into the world frame with standard deviations{" "}
                        <InlineMath math="\sigma_r"/> along the line of sight and <InlineMath math="\hat r\sigma_b"/>{" "}
                        across it, and the cross-covariance columns are zero. Landmarks added later also carry the
                        uncertainty of the pose from which they were seen, and they are correlated with it. (Since{" "}
                        <InlineMath math="W"/> reduces to <InlineMath math="R"/> at t = 0, both σ_range and σ_bearing
                        must be positive for the new block to be invertible.)
                    </p>
                    <p>
                        The initial uncertainty depends on the viewing direction. Id 0 is first seen at a range of
                        about 2.3 m and a bearing of about 77.5°. Its initial standard deviations are{" "}
                        <InlineMath math="s_x = 0.0695 \approx \hat r\sigma_b"/> (tangential) and{" "}
                        <InlineMath math="s_y = 0.0513 \approx \sigma_r"/> (radial). Id 4, at a bearing of about 7°,
                        has them the other way around: <InlineMath math="s_x = 0.0552 \approx \sigma_r"/> and{" "}
                        <InlineMath math="s_y = 0.1706 \approx \hat r\sigma_b"/>. Observing the landmark again reduces
                        the uncertainty. The x standard deviation of id 0 falls from 0.0695 to 0.0468 by the end.
                    </p>
                </>}
                ko={<>
                    <p>
                        t = 0에는 pose의 covariance가 0이다. 이때 <InlineMath math="W = R"/>이므로 새 블록은 관측 노이즈를 world frame으로 돌린
                        것이 된다. 표준편차는 시선 방향으로 <InlineMath math="\sigma_r"/>, 그 수직 방향으로{" "}
                        <InlineMath math="\hat r\sigma_b"/>이고, cross-covariance 열은 0이다. 나중에 추가되는 landmark에는 관측한 순간의
                        pose 불확실성도 함께 들어가며, landmark와 pose가 상관을 갖게 된다. (t = 0에는 <InlineMath math="W"/>가{" "}
                        <InlineMath math="R"/>과 같으므로, 새 블록이 가역이려면 σ_range과 σ_bearing이 모두 0보다 커야 한다.)
                    </p>
                    <p>
                        초기 불확실성은 관측 방향에 따라 달라진다. id 0은 거리 약 2.3 m, bearing 약 77.5°에서 처음 관측된다. 초기 표준편차는 접선 방향인{" "}
                        <InlineMath math="s_x = 0.0695 \approx \hat r\sigma_b"/>와 반지름 방향인{" "}
                        <InlineMath math="s_y = 0.0513 \approx \sigma_r"/>이다. bearing이 약 7°인 id 4는 반대로{" "}
                        <InlineMath math="s_x = 0.0552 \approx \sigma_r"/>,{" "}
                        <InlineMath math="s_y = 0.1706 \approx \hat r\sigma_b"/>다. 다시 관측하면 불확실성이 줄어든다. id 0의 x 표준편차는
                        0.0695에서 시작해 마지막에는 0.0468이 된다.
                    </p>
                </>}
            />

            <h2>{t("A One-Dimensional Example with Two Landmarks", "Landmark 두 개의 1차원 예제")}</h2>
            <T
                en={<>
                    <p>
                        On a line all quantities are scalars and every number can be followed by hand. The robot has
                        position <InlineMath math="x"/>, there are two landmarks <InlineMath math="l_1"/> and{" "}
                        <InlineMath math="l_2"/>, and a measurement is the signed distance{" "}
                        <InlineMath math="z = l - x + v"/> with <InlineMath math="R = 1"/>. The motion noise has
                        variance <InlineMath math="Q = 1"/>. Both models are linear, so there is no linearization
                        error.
                    </p>
                </>}
                ko={<>
                    <p>
                        직선 위에서는 모든 양이 스칼라여서 계산을 손으로 따라갈 수 있다. 로봇의 위치는 <InlineMath math="x"/>, landmark는{" "}
                        <InlineMath math="l_1"/>, <InlineMath math="l_2"/> 두 개이고, 관측은 부호 있는 거리{" "}
                        <InlineMath math="z = l - x + v"/>이며 <InlineMath math="R = 1"/>이다. motion noise의 분산은{" "}
                        <InlineMath math="Q = 1"/>이다. 두 모델이 모두 선형이므로 선형화 오차는 없다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <ol>
                        <li>
                            <strong>Start and initialization.</strong> <InlineMath math="x = 0"/> is known exactly.
                            The first observations are 4 and 8, so <InlineMath math="l_1 = 4"/> and{" "}
                            <InlineMath math="l_2 = 8"/>, each with variance <InlineMath math="W = 0 + R = 1"/> and no
                            correlation.
                        </li>
                        <li>
                            <strong>Prediction</strong> with <InlineMath math="u = 2"/>: <InlineMath math="x = 2"/>{" "}
                            and its variance becomes <InlineMath math="0 + Q = 1"/>. The covariance is the identity.
                        </li>
                        <li>
                            <strong>Observation of <InlineMath math="l_1"/></strong>, <InlineMath math="z = 2.6"/>.
                            The prediction is <InlineMath math="4 - 2 = 2"/>, so <InlineMath math="y = 0.6"/>. With{" "}
                            <InlineMath math="H = [-1, 1, 0]"/>,{" "}
                            <InlineMath math="\bar\Sigma H^\top = [-1, 1, 0]^\top"/>,{" "}
                            <InlineMath math="S = 1 + 1 + 1 = 3"/> and{" "}
                            <InlineMath math="K = [-\tfrac13, \tfrac13, 0]^\top"/>.
                        </li>
                        <li>
                            <strong>Observation of <InlineMath math="l_2"/></strong>, <InlineMath math="z = 6.6"/>.
                            The prediction is <InlineMath math="8 - 1.8 = 6.2"/>, so <InlineMath math="y = 0.4"/>.
                            With <InlineMath math="H = [-1, 0, 1]"/>,{" "}
                            <InlineMath math="\bar\Sigma H^\top = [-\tfrac23, -\tfrac13, 1]^\top"/>,{" "}
                            <InlineMath math="S = \tfrac23 + 1 + 1 = \tfrac83"/> and{" "}
                            <InlineMath math="K = [-\tfrac14, -\tfrac18, \tfrac38]^\top"/>.
                        </li>
                    </ol>
                </>}
                ko={<>
                    <ol>
                        <li>
                            <strong>시작과 초기화.</strong> <InlineMath math="x = 0"/>은 정확히 안다. 첫 관측이 4와 8이므로{" "}
                            <InlineMath math="l_1 = 4"/>, <InlineMath math="l_2 = 8"/>이고, 분산은 각각{" "}
                            <InlineMath math="W = 0 + R = 1"/>, 상관은 없다.
                        </li>
                        <li>
                            <strong>Prediction</strong>, <InlineMath math="u = 2"/>. <InlineMath math="x = 2"/>가 되고
                            분산은 <InlineMath math="0 + Q = 1"/>이 된다. covariance는 단위행렬이다.
                        </li>
                        <li>
                            <strong><InlineMath math="l_1"/> 관측</strong>, <InlineMath math="z = 2.6"/>. 예측값은{" "}
                            <InlineMath math="4 - 2 = 2"/>이므로 <InlineMath math="y = 0.6"/>이다.{" "}
                            <InlineMath math="H = [-1, 1, 0]"/>에서{" "}
                            <InlineMath math="\bar\Sigma H^\top = [-1, 1, 0]^\top"/>,{" "}
                            <InlineMath math="S = 1 + 1 + 1 = 3"/>,{" "}
                            <InlineMath math="K = [-\tfrac13, \tfrac13, 0]^\top"/>를 얻는다.
                        </li>
                        <li>
                            <strong><InlineMath math="l_2"/> 관측</strong>, <InlineMath math="z = 6.6"/>. 예측값은{" "}
                            <InlineMath math="8 - 1.8 = 6.2"/>이므로 <InlineMath math="y = 0.4"/>다.{" "}
                            <InlineMath math="H = [-1, 0, 1]"/>에서{" "}
                            <InlineMath math="\bar\Sigma H^\top = [-\tfrac23, -\tfrac13, 1]^\top"/>,{" "}
                            <InlineMath math="S = \tfrac23 + 1 + 1 = \tfrac83"/>,{" "}
                            <InlineMath math="K = [-\tfrac14, -\tfrac18, \tfrac38]^\top"/>를 얻는다.
                        </li>
                    </ol>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("after", "스텝")}</th>
                    <th><InlineMath math="x"/></th>
                    <th><InlineMath math="l_1"/></th>
                    <th><InlineMath math="l_2"/></th>
                    <th><InlineMath math="\Sigma"/></th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>{t("start", "시작")}</td>
                    <td>0</td>
                    <td>4</td>
                    <td>8</td>
                    <td><InlineMath math="\mathrm{diag}(0, 1, 1)"/></td>
                </tr>
                <tr>
                    <td>prediction</td>
                    <td>2</td>
                    <td>4</td>
                    <td>8</td>
                    <td><InlineMath math="\mathrm{diag}(1, 1, 1)"/></td>
                </tr>
                <tr>
                    <td><T en={<><InlineMath math="l_1"/> observed</>} ko={<><InlineMath math="l_1"/> 관측</>}/></td>
                    <td>1.8</td>
                    <td>4.2</td>
                    <td>8</td>
                    <td><InlineMath math="\begin{bmatrix} 2/3 & 1/3 & 0 \\ 1/3 & 2/3 & 0 \\ 0 & 0 & 1 \end{bmatrix}"/></td>
                </tr>
                <tr>
                    <td><T en={<><InlineMath math="l_2"/> observed</>} ko={<><InlineMath math="l_2"/> 관측</>}/></td>
                    <td>1.7</td>
                    <td>4.15</td>
                    <td>8.15</td>
                    <td><InlineMath math="\begin{bmatrix} 1/2 & 1/4 & 1/4 \\ 1/4 & 5/8 & 1/8 \\ 1/4 & 1/8 & 5/8 \end{bmatrix}"/></td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        Three things in the table carry over to the full problem. In step 4 only{" "}
                        <InlineMath math="l_2"/> was measured, but <InlineMath math="l_1"/> moved from 4.2 to 4.15,
                        because both share the uncertainty of <InlineMath math="x"/>. The two landmarks were
                        independent before and now have covariance <InlineMath math="1/8"/>. And the distance between
                        them became better known than either position suggests: the variance of{" "}
                        <InlineMath math="l_2 - l_1"/> is{" "}
                        <InlineMath math="\tfrac58 + \tfrac58 - 2\cdot\tfrac18 = 1"/>, down from 2.
                    </p>
                    <p>
                        If a third landmark is now seen for the first time at <InlineMath math="z = 10"/>, it is
                        placed at <InlineMath math="1.7 + 10 = 11.7"/>. In one dimension <InlineMath math="B = 1"/>{" "}
                        and <InlineMath math="H_p = -1"/>, so its variance is{" "}
                        <InlineMath math="\Sigma_{xx} + R = 1.5"/> and its covariances with{" "}
                        <InlineMath math="x, l_1, l_2"/> are copied from the row of <InlineMath math="x"/>:{" "}
                        <InlineMath math="\tfrac12, \tfrac14, \tfrac14"/>. The new landmark is correlated with
                        landmarks it was never observed together with.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 표에서 볼 수 있는 세 가지는 일반적인 문제에서도 성립한다. 4번에서 측정한 것은 <InlineMath math="l_2"/>뿐인데{" "}
                        <InlineMath math="l_1"/>도 4.2에서 4.15로 움직였다. 둘이 <InlineMath math="x"/>의 불확실성을 공유하기 때문이다. 독립이던 두
                        landmark 사이에는 covariance <InlineMath math="1/8"/>이 생겼다. 그리고 둘 사이의 거리는 각각의 위치보다 더 정확해졌다.{" "}
                        <InlineMath math="l_2 - l_1"/>의 분산은{" "}
                        <InlineMath math="\tfrac58 + \tfrac58 - 2\cdot\tfrac18 = 1"/>로, 처음의 2보다 작다.
                    </p>
                    <p>
                        이제 세 번째 landmark가 <InlineMath math="z = 10"/>에서 처음 보였다고 하자. 위치는{" "}
                        <InlineMath math="1.7 + 10 = 11.7"/>이 된다. 1차원에서는 <InlineMath math="B = 1"/>,{" "}
                        <InlineMath math="H_p = -1"/>이므로 분산은 <InlineMath math="\Sigma_{xx} + R = 1.5"/>이고,{" "}
                        <InlineMath math="x, l_1, l_2"/>와의 covariance는 <InlineMath math="x"/>의 행을 그대로 옮긴{" "}
                        <InlineMath math="\tfrac12, \tfrac14, \tfrac14"/>다. 함께 관측한 적이 없는 landmark와도 상관이 생긴다.
                    </p>
                </>}
            />

            <h2>{t("Growth of the Correlations", "상관의 증가")}</h2>
            <T
                en={<>
                    <p>
                        The example shows correlations appearing. In general they never stop building up while
                        landmarks are re-observed, and at the same time the map uncertainty never increases. The
                        second statement has a short proof.
                    </p>
                </>}
                ko={<>
                    <p>
                        예제에서 상관이 생기는 것을 보았다. 일반적으로 landmark를 거듭 관측하는 동안 상관은 계속 쌓이고, 지도의 불확실성은 결코 늘지 않는다. 뒤의 명제는 짧게 증명할
                        수 있다.
                    </p>
                </>}
            />
            <Proof title={t("Proposition (the map covariance never increases)", "명제 (지도의 covariance는 늘지 않는다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> For the landmarks already in the state,{" "}
                            <InlineMath math="\Sigma_{mm}"/> after a step is <InlineMath math="\preceq"/> the{" "}
                            <InlineMath math="\Sigma_{mm}"/> before it, where <InlineMath math="A \preceq B"/> means
                            that <InlineMath math="B - A"/> is positive semidefinite.
                        </p>
                        <p>
                            <strong>Proof.</strong> Prediction leaves <InlineMath math="\Sigma_{mm}"/> unchanged,
                            since the corresponding block of <InlineMath math="F"/> is the identity and{" "}
                            <InlineMath math="Q"/> has no entries there. An update gives{" "}
                            <InlineMath math="\Sigma = \bar\Sigma - KSK^\top"/> with <InlineMath math="S \succ 0"/>,
                            so <InlineMath math="\Sigma \preceq \bar\Sigma"/>, and the ordering passes to every
                            principal block. Augmentation appends rows and columns and does not touch the existing
                            ones. As <InlineMath math="A \preceq B"/> implies <InlineMath math="\det A \le \det B"/>,
                            the determinant of any principal block of the map covariance cannot increase either.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 이미 상태에 있는 landmark들에 대해, 한 스텝 뒤의 <InlineMath math="\Sigma_{mm}"/>은 이전{" "}
                            <InlineMath math="\Sigma_{mm}"/>보다 <InlineMath math="\preceq"/>의 의미로 크지 않다.{" "}
                            <InlineMath math="A \preceq B"/>는 <InlineMath math="B - A"/>가 positive semidefinite라는 뜻이다.
                        </p>
                        <p>
                            <strong>증명.</strong> prediction은 <InlineMath math="\Sigma_{mm}"/>을 바꾸지 않는다.{" "}
                            <InlineMath math="F"/>에서 이에 해당하는 블록이 단위행렬이고 <InlineMath math="Q"/>의 그 자리는 0이기 때문이다.
                            update에서는 <InlineMath math="\Sigma = \bar\Sigma - KSK^\top"/>이고{" "}
                            <InlineMath math="S \succ 0"/>이므로 <InlineMath math="\Sigma \preceq \bar\Sigma"/>이며, 이 순서는
                            모든 principal 블록에서도 성립한다. augmentation은 행과 열을 덧붙일 뿐 기존 값은 건드리지 않는다.{" "}
                            <InlineMath math="A \preceq B"/>이면 <InlineMath math="\det A \le \det B"/>이므로, 지도
                            covariance의 어떤 principal 블록에서도 determinant는 늘지 않는다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        Dissanayake et al. (2001) prove this monotonic decrease for the linear Gaussian problem, and
                        also that in the limit of infinitely many observations the landmark estimates become fully
                        correlated: the relative map is known exactly, and what remains is a common error that comes
                        from the initial vehicle uncertainty. The demo shows the beginning of this process. The
                        correlation coefficient of the y coordinates of ids 0 and 2 is 0 at t = 0, 0.170 after one
                        step, 0.321 after two and 0.361 at t = 5. It then stays at 0.363, because id 0 is last seen at
                        t = 2 and id 2 at t = 5.
                    </p>
                    <p>
                        The correlations are also what makes a loop closure work. When the robot returns to a landmark
                        that was mapped early and accurately, the innovation reveals the drift accumulated since then.
                        The gain distributes the correction over the pose and over all landmarks in proportion to how
                        much of that drift they share. Setting the off-diagonal blocks to zero would save memory, but
                        the filter would then treat the re-observed landmark as independent evidence and become
                        overconfident.
                    </p>
                </>}
                ko={<>
                    <p>
                        Dissanayake et al.(2001)은 선형 Gaussian 문제에서 이 단조 감소를 증명했다. 또한 관측이 무한히 쌓이면 landmark의 추정이 서로 완전히
                        상관됨을 보였다. 이때 landmark 사이의 상대 위치는 정확히 알려지고, 초기 로봇 위치의 불확실성에서 온 공통 오차만 남는다. demo에서는 이 과정의 초반을 볼
                        수 있다. id 0과 2의 y좌표 사이 상관계수는 t = 0에 0이고, 한 스텝 뒤 0.170, 두 스텝 뒤 0.321, t = 5에 0.361이 된다. 그 뒤로는
                        0.363에서 멈춘다. id 0은 t = 2에, id 2는 t = 5에 마지막으로 관측되기 때문이다.
                    </p>
                    <p>
                        loop closure가 가능한 것도 상관 덕분이다. 로봇이 초반에 정확히 놓은 landmark로 돌아오면, 그동안 쌓인 drift가 innovation으로 드러난다.
                        gain은 이 drift를 공유하는 정도에 비례해 pose와 모든 landmark에 보정을 나누어 준다. off-diagonal 블록을 0으로 두면 메모리는 줄지만,
                        필터가 다시 본 landmark를 독립된 증거로 취급해 지나치게 확신하게 된다.
                    </p>
                </>}
            />

            <h2>{t("Data Association and Gating", "Data association과 gating")}</h2>
            <T
                en={<>
                    <p>
                        On this page the association is <em>given</em>: every observation arrives with the correct
                        landmark id. Real sensors return no ids, and the filter has to decide whether an observation
                        belongs to a known landmark, to a new one, or to none. The covariance supplies the test. If
                        the observation does come from landmark <InlineMath math="k"/> and the linearization is
                        accurate, the innovation <InlineMath math="y_k"/> is Gaussian with zero mean and covariance{" "}
                        <InlineMath math="S_k"/>. Its size is measured by the squared Mahalanobis distance:
                    </p>
                </>}
                ko={<>
                    <p>
                        이 페이지에서 association은 <em>주어진다</em>. 모든 관측에 올바른 landmark id가 붙어서 들어온다. 실제 센서는 id를 주지 않으므로, 관측이
                        아는 landmark의 것인지, 새로운 landmark의 것인지, 어느 쪽도 아닌지를 필터가 정해야 한다. 판정에는 covariance를 쓴다. 관측이 실제로
                        landmark <InlineMath math="k"/>에서 왔고 선형화가 정확하다면, innovation <InlineMath math="y_k"/>는 평균이 0이고
                        covariance가 <InlineMath math="S_k"/>인 Gaussian이다. 그 크기는 Mahalanobis distance의 제곱으로 잰다.
                    </p>
                </>}
            />
            <BlockMath math="d_k^2 = y_k^\top S_k^{-1} y_k \;\sim\; \chi^2_2, \qquad P(d_k^2 > \gamma) = e^{-\gamma/2} \quad\Longrightarrow\quad \gamma = -2\ln\alpha"/>
            <Terms items={[
                ["d_k^2", <T en={<>new term: squared Mahalanobis distance between the observation and its prediction from landmark <InlineMath math="k"/></>} ko={<>새로 추가된 항. 관측과 landmark <InlineMath math="k"/>로 예측한 값 사이의 Mahalanobis distance의 제곱</>}/>],
                ["y_k,\\ S_k", <T en={<>the innovation and its covariance when the observation is attributed to landmark <InlineMath math="k"/></>} ko={<>관측을 landmark <InlineMath math="k"/>의 것으로 볼 때의 innovation과 그 covariance</>}/>],
                ["\\gamma", <T en={<>new term: the gate: an observation with <InlineMath math="d_k^2 > \gamma"/> is not accepted as landmark <InlineMath math="k"/></>} ko={<>새로 추가된 항. gate. <InlineMath math="d_k^2 > \gamma"/>이면 landmark <InlineMath math="k"/>의 관측으로 받아들이지 않는다</>}/>],
                ["\\alpha", t("new term: the probability of rejecting a correct pair", "새로 추가된 항. 올바른 짝을 거부할 확률")],
                ["\\chi^2_2", <T en={<>the chi-square distribution with two degrees of freedom, one per component of <InlineMath math="y_k"/></>} ko={<>degrees of freedom이 2인 chi-square distribution. <InlineMath math="y_k"/>의 성분 수와 같다</>}/>],
            ]}/>
            <Proof title={t("Lemma (the gate has a closed form in two dimensions)", "보조정리 (2차원에서 gate는 closed form이다)")}>
                <T
                    en={<>
                        <p>
                            Let <InlineMath math="\xi = S_k^{-1/2}y_k"/>. Its covariance is{" "}
                            <InlineMath math="S_k^{-1/2}S_kS_k^{-1/2} = I"/>, so <InlineMath math="\xi"/> consists of
                            two independent standard normal variables, and{" "}
                            <InlineMath math="d_k^2 = \lVert\xi\rVert^2"/>. In polar coordinates the density{" "}
                            <InlineMath math="e^{-\rho^2/2}/2\pi"/> integrates over the outside of a circle to{" "}
                            <InlineMath math="\int_{\sqrt\gamma}^{\infty} \rho\,e^{-\rho^2/2}\,d\rho = e^{-\gamma/2}"/>.
                            Setting this equal to <InlineMath math="\alpha"/> gives{" "}
                            <InlineMath math="\gamma = -2\ln\alpha"/>: 5.991 for <InlineMath math="\alpha = 0.05"/>{" "}
                            and 9.210 for <InlineMath math="\alpha = 0.01"/>. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="\xi = S_k^{-1/2}y_k"/>라고 하자. covariance가{" "}
                            <InlineMath math="S_k^{-1/2}S_kS_k^{-1/2} = I"/>이므로 <InlineMath math="\xi"/>는 서로 독립인 표준정규
                            변수 두 개이고, <InlineMath math="d_k^2 = \lVert\xi\rVert^2"/>이다. 극좌표에서 밀도{" "}
                            <InlineMath math="e^{-\rho^2/2}/2\pi"/>를 원 바깥에서 적분하면{" "}
                            <InlineMath math="\int_{\sqrt\gamma}^{\infty} \rho\,e^{-\rho^2/2}\,d\rho = e^{-\gamma/2}"/>이다.
                            이를 <InlineMath math="\alpha"/>와 같다고 놓으면 <InlineMath math="\gamma = -2\ln\alpha"/>다.{" "}
                            <InlineMath math="\alpha = 0.05"/>이면 5.991, <InlineMath math="\alpha = 0.01"/>이면 9.210이다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        For example, let <InlineMath math="S = \mathrm{diag}(0.0050, 0.0025)"/> for two candidate
                        landmarks. An innovation of 0.12 m and 0.05 rad has{" "}
                        <InlineMath math="d^2 = 0.0144/0.0050 + 0.0025/0.0025 = 3.88"/> and passes the 95% gate. An
                        innovation of 0.20 m and −0.06 rad has <InlineMath math="d^2 = 8.00 + 1.44 = 9.44"/> and fails
                        even the 99% gate. A Euclidean distance could not make this comparison, since it would add
                        meters to radians.
                    </p>
                    <p>
                        The demo can be used to check the theory. Its default run contains 111 re-observations with
                        correct ids. Their mean <InlineMath math="d^2"/> is 2.09, where <InlineMath math="\chi^2_2"/>{" "}
                        has mean 2, and 95.5% of them lie below 5.991. The largest is 8.90.
                    </p>
                    <p>
                        <em>Nearest-neighbor</em> association takes the landmark with the smallest{" "}
                        <InlineMath math="d_k^2"/> inside the gate, and creates a new landmark when none is inside. It
                        fails when the pose uncertainty is large, because <InlineMath math="S_k"/> then covers several
                        landmarks at once. Each choice can be plausible by itself while the set of choices is not: two
                        observations may be matched to landmarks whose mutual distance contradicts the measurements.
                        Neira &amp; Tardós (2001) therefore test all pairings of one time step jointly, with the full
                        covariance of the stacked innovation, including the correlations. A wrong association cannot
                        be undone in an EKF. The mean is moved and the covariance shrinks at the same time, so later
                        correct observations may fall outside the gate. The page <PageLink slug="data_association"/>{" "}
                        derives the joint test and its search and measures both methods.
                    </p>
                </>}
                ko={<>
                    <p>
                        예를 들어 두 후보 landmark에 대해 <InlineMath math="S = \mathrm{diag}(0.0050, 0.0025)"/>라고 하자.
                        innovation이 0.12 m, 0.05 rad이면{" "}
                        <InlineMath math="d^2 = 0.0144/0.0050 + 0.0025/0.0025 = 3.88"/>이므로 95% gate를 통과한다. innovation이
                        0.20 m, −0.06 rad이면 <InlineMath math="d^2 = 8.00 + 1.44 = 9.44"/>이므로 99% gate도 통과하지 못한다.
                        Euclidean distance로는 미터와 라디안을 더하게 되므로 이런 비교를 할 수 없다.
                    </p>
                    <p>
                        demo로 이 이론을 확인할 수 있다. 기본 실행에는 올바른 id가 붙은 재관측이 111번 있다. <InlineMath math="d^2"/>의 평균은
                        2.09이고(<InlineMath math="\chi^2_2"/>의 평균은 2), 95.5%가 5.991보다 작다. 가장 큰 값은 8.90이다.
                    </p>
                    <p>
                        <em>nearest neighbor</em> association은 gate 안에서 <InlineMath math="d_k^2"/>가 가장 작은 landmark를
                        고르고, gate 안에 아무것도 없으면 새 landmark를 만든다. pose의 불확실성이 크면 <InlineMath math="S_k"/>가 여러 landmark를
                        한꺼번에 덮으므로 이 방법은 실패한다. 하나씩 보면 그럴듯한데 모아 놓으면 모순인 경우도 있다. 두 관측을 짝지은 landmark 사이의 거리가 측정과 맞지 않는
                        경우다. 그래서 Neira &amp; Tardós(2001)는 한 스텝의 모든 짝을 함께 검사한다. innovation을 쌓은 벡터의 covariance를 상관까지
                        포함해 쓰는 것이다. EKF에서 잘못된 association은 되돌릴 수 없다. 평균이 옮겨지는 동시에 covariance가 줄어들기 때문에, 이후의 올바른 관측이
                        gate 밖으로 밀려날 수 있다. joint test와 그 탐색의 유도, 두 방법의 비교는{" "}
                        <PageLink slug="data_association"/> 페이지에 있다.
                    </p>
                </>}
            />

            <h2>{t("Linearization and Consistency", "선형화와 consistency")}</h2>
            <T
                en={<>
                    <p>
                        An estimator is <strong>consistent</strong> when its errors have zero mean and the covariance
                        it reports is the covariance of those errors. A common check is the normalized estimation
                        error squared, <InlineMath math="e_p^\top\Sigma_{pp}^{-1}e_p"/>, whose mean over many runs
                        should be the dimension of <InlineMath math="e_p"/>, here 3. In the default scenario the
                        filter passes: over 50 noise seeds the mean at the last step is 2.65, inside the 95% interval
                        [2.36, 3.72] derived on the page <PageLink slug="trajectory_evaluation"/>. The motion there is
                        short, the heading uncertainty stays below 0.03 rad, and new landmarks keep appearing.
                    </p>
                    <p>
                        EKF-SLAM is not consistent in general, and the reason is not the size of the higher-order
                        terms alone. It lies in evaluating Jacobians at estimates that change over time. As noted
                        above, rotating and translating the whole world leaves every measurement unchanged. No
                        sequence of observations can carry information about that motion. In the linearized filter
                        this requires the measurement Jacobian to vanish along the corresponding directions:
                    </p>
                </>}
                ko={<>
                    <p>
                        오차의 평균이 0이고, 추정기가 출력하는 covariance가 실제 오차의 covariance와 같을 때 그 추정기가{" "}
                        <strong>consistent</strong>하다고 한다. 흔히 normalized estimation error squared, 즉{" "}
                        <InlineMath math="e_p^\top\Sigma_{pp}^{-1}e_p"/>로 확인한다. 여러 번 실행한 평균이 <InlineMath math="e_p"/>의
                        차원, 여기서는 3이 되어야 한다. 기본 시나리오에서는 문제가 없다. 노이즈 시드 50개로 실행했을 때 마지막 스텝의 평균은 2.65이며,{" "}
                        <PageLink slug="trajectory_evaluation"/> 페이지에서 유도한 95% 구간 [2.36, 3.72] 안에 든다. 이동 거리가 짧고
                        heading의 불확실성이 0.03 rad 아래에 머무르며 새 landmark가 계속 나타나기 때문이다.
                    </p>
                    <p>
                        일반적으로 EKF-SLAM은 consistent하지 않다. 고차항의 크기만이 원인은 아니다. Jacobian을 계산하는 추정값이 시간에 따라 바뀌는 것이 문제다. 앞에서
                        보았듯이 세계 전체를 돌리고 옮겨도 모든 측정은 그대로다. 따라서 어떤 관측도 그 움직임에 대한 정보를 줄 수 없다. 선형화한 필터에서 이 성질이 유지되려면
                        measurement Jacobian이 해당 방향에서 0이어야 한다.
                    </p>
                </>}
            />
            <BlockMath math="\mathcal N = \begin{bmatrix} I_2 & \mathcal J\,\hat p \\ 0 & 1 \\ I_2 & \mathcal J\,\hat l \end{bmatrix}, \quad \mathcal J = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}, \qquad \begin{bmatrix} H_p & B \end{bmatrix}\mathcal N = 0"/>
            <Terms items={[
                ["\\mathcal N", t("new term: columns are the state changes caused by a small translation (first two) and a small rotation about the origin (third), for the rows (position, heading, landmark)", "새로 추가된 항. 작은 translation(첫 두 열)과 원점 둘레의 작은 회전(셋째 열)이 일으키는 상태 변화. 행은 위치, heading, landmark 순서다")],
                ["\\mathcal J", t("new term: rotation by 90°, the derivative of a rotation matrix at angle 0", "새로 추가된 항. 90° 회전. 각도 0에서 회전행렬을 미분한 것이다")],
                ["\\hat p,\\ \\hat l", t("the estimated robot position and landmark position at which the Jacobians are evaluated", "Jacobian을 계산하는 로봇 위치와 landmark 위치의 추정값")],
                ["H_p,\\ B", t("the measurement Jacobians with respect to the pose and the landmark", "pose와 landmark에 대한 measurement Jacobian")],
            ]}/>
            <T
                en={<>
                    <p>
                        The identity is checked directly. For a translation, the position columns of{" "}
                        <InlineMath math="H_p"/> are <InlineMath math="-B"/>, and <InlineMath math="-B + B = 0"/>. For
                        the rotation the product is <InlineMath math="B\mathcal J(\hat l - \hat p)"/> plus the heading
                        column. With <InlineMath math="\hat l - \hat p = \hat r(\cos\beta, \sin\beta)^\top"/> we get{" "}
                        <InlineMath math="\mathcal J(\hat l - \hat p) = \hat r(-\sin\beta, \cos\beta)^\top"/> and{" "}
                        <InlineMath math="B\mathcal J(\hat l-\hat p) = (0, 1)^\top"/>, which cancels the heading
                        column <InlineMath math="(0, -1)^\top"/>.
                    </p>
                    <p>
                        The cancellation uses the same <InlineMath math="\hat p"/> and <InlineMath math="\hat l"/> in{" "}
                        <InlineMath math="\mathcal N"/> and in <InlineMath math="H"/>. After every update the
                        estimates move, so the next <InlineMath math="H"/> has a different null direction for the
                        rotation. No single direction is annihilated by all of them, and the filter gains information
                        about the global heading that the measurements do not contain. The translation columns do not
                        depend on the estimates and stay in the null space.
                    </p>
                    <p>
                        The simplest demonstration is a robot that does not move, the case studied by Julier &amp;
                        Uhlmann (2001). This repository's filter was run with a known position, an initial heading
                        uncertainty of 0.2 rad, and 200 repeated observations of one new landmark at 5 m (σ_range
                        0.05, σ_bearing 0.03, 50 seeds). The heading can never be learned from this, since the
                        landmark's own direction is just as unknown. The filter nevertheless reports a heading
                        standard deviation of 0.059 rad on average. Starting from 0.05 rad it reports 0.047, so the
                        effect is small when the heading uncertainty is small.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 등식은 직접 확인할 수 있다. translation에 대해서는 <InlineMath math="H_p"/>의 위치 열이{" "}
                        <InlineMath math="-B"/>이므로 <InlineMath math="-B + B = 0"/>이다. 회전에 대해서는 곱이{" "}
                        <InlineMath math="B\mathcal J(\hat l - \hat p)"/>와 heading 열의 합이다.{" "}
                        <InlineMath math="\hat l - \hat p = \hat r(\cos\beta, \sin\beta)^\top"/>이면{" "}
                        <InlineMath math="\mathcal J(\hat l - \hat p) = \hat r(-\sin\beta, \cos\beta)^\top"/>이고{" "}
                        <InlineMath math="B\mathcal J(\hat l-\hat p) = (0, 1)^\top"/>이므로, heading 열{" "}
                        <InlineMath math="(0, -1)^\top"/>과 상쇄된다.
                    </p>
                    <p>
                        이 상쇄는 <InlineMath math="\mathcal N"/>과 <InlineMath math="H"/>에 같은 <InlineMath math="\hat p"/>,{" "}
                        <InlineMath math="\hat l"/>을 썼을 때만 일어난다. update마다 추정값이 움직이므로 다음 <InlineMath math="H"/>에서는 회전에
                        해당하는 null space의 방향이 달라진다. 모든 <InlineMath math="H"/>가 공통으로 0으로 만드는 방향이 없어지고, 필터는 측정에 들어 있지 않은
                        global heading의 정보를 얻는다. translation 열은 추정값에 의존하지 않으므로 null space에 그대로 남는다.
                    </p>
                    <p>
                        가장 단순한 예는 움직이지 않는 로봇이며, Julier &amp; Uhlmann(2001)이 다룬 경우다. 이 저장소의 필터로 실험했다. 위치는 정확히 알고 초기
                        heading의 불확실성이 0.2 rad인 상태에서, 5 m 거리의 새 landmark 하나를 200번 거듭 관측했다(σ_range 0.05, σ_bearing
                        0.03, 시드 50개). landmark의 방향도 똑같이 모르므로 이 관측으로는 heading을 결코 알 수 없다. 그런데도 필터가 출력한 heading 표준편차는
                        평균 0.059 rad였다. 0.05 rad에서 시작하면 0.047로, heading의 불확실성이 작을 때는 영향도 작다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <ul>
                        <li>
                            Julier &amp; Uhlmann (2001) showed with a stationary vehicle that the full-covariance
                            filter yields an inconsistent map.
                        </li>
                        <li>
                            Bailey et al. (2006) found in simulation that the uncertainty in the vehicle heading is
                            the main cause, that estimates become optimistic once the true heading uncertainty exceeds
                            a limit, and that behavior stays acceptable while it is kept small.
                        </li>
                        <li>
                            Huang, Mourikis &amp; Roumeliotis (2010) explained the effect by the rank argument above:
                            the linearized system has an observable subspace of higher dimension than the nonlinear
                            one. They choose the linearization points so that the dimensions agree. The page{" "}
                            <PageLink slug="sliding_window"/> applies the same idea to an optimizer that marginalizes old poses.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            Julier &amp; Uhlmann(2001)은 정지한 로봇의 예로, covariance 전체를 유지하는 필터도 inconsistent한 지도를 만든다는 것을
                            보였다.
                        </li>
                        <li>
                            Bailey et al.(2006)은 시뮬레이션에서 로봇 heading의 불확실성이 주된 원인임을 확인했다. 실제 heading 불확실성이 어떤 한계를 넘으면
                            추정이 낙관적으로 변하고, 작게 유지하면 문제가 심하지 않다.
                        </li>
                        <li>
                            Huang, Mourikis &amp; Roumeliotis(2010)는 위의 논리로 이 현상을 설명했다. 선형화한 시스템의 observable subspace가
                            비선형 시스템의 것보다 차원이 높다는 것이다. 이들은 두 차원이 같아지도록 linearization point를 고른다. 오래된 pose를
                            marginalize하는 최적화에 같은 방법을 쓴 예는 <PageLink slug="sliding_window"/> 페이지에 있다.
                        </li>
                    </ul>
                </>}
            />
            <T
                en={<>
                    <p>
                        In practice this means keeping the heading uncertainty small, with a good heading sensor,
                        frequent re-observation or submaps, and not trusting the reported covariance after a long
                        loop. Graph-based SLAM avoids part of the problem by keeping the past poses and relinearizing
                        all measurements at the current estimate.
                    </p>
                </>}
                ko={<>
                    <p>
                        실무에서는 heading의 불확실성을 작게 유지하는 것이 중요하다. 정확한 heading 센서를 쓰거나, landmark를 자주 다시 관측하거나, 지도를 submap으로
                        나눈다. 긴 loop를 돈 뒤에는 필터가 출력하는 covariance를 그대로 믿지 않는 것이 좋다. graph-based SLAM은 과거 pose를 남겨 두고 모든
                        측정을 현재 추정값에서 다시 선형화하므로 이 문제의 일부를 피한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <p>
                        The cost follows from counting nonzeros. With <InlineMath math="n = 3 + 2N"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        비용은 0이 아닌 항을 세어 구한다. <InlineMath math="n = 3 + 2N"/>이다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("operation", "연산")}</th>
                    <th>{t("structure used", "이용하는 구조")}</th>
                    <th>{t("cost", "비용")}</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>prediction</td>
                    <td><T en={<><InlineMath math="J"/> changes only the three pose rows and columns</>} ko={<><InlineMath math="J"/>는 pose의 세 행과 열만 바꾼다</>}/></td>
                    <td><InlineMath math="O(n)"/></td>
                </tr>
                <tr>
                    <td><InlineMath math="G = \bar\Sigma H^\top"/></td>
                    <td><T en={<>five nonzero columns in <InlineMath math="H"/></>} ko={<><InlineMath math="H"/>에서 0이 아닌 열이 다섯 개다</>}/></td>
                    <td><InlineMath math="O(n)"/></td>
                </tr>
                <tr>
                    <td><InlineMath math="S^{-1}"/></td>
                    <td>2×2</td>
                    <td><InlineMath math="O(1)"/></td>
                </tr>
                <tr>
                    <td><InlineMath math="\Sigma = \bar\Sigma - KG^\top"/></td>
                    <td>{t("every entry of an n×n matrix changes", "n×n 행렬의 모든 원소가 바뀐다")}</td>
                    <td><InlineMath math="O(n^2)"/></td>
                </tr>
                <tr>
                    <td>{t("memory", "메모리")}</td>
                    <td>{t("dense symmetric matrix", "dense symmetric matrix")}</td>
                    <td><InlineMath math="O(n^2)"/></td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The covariance update dominates. <InlineMath math="K"/> and <InlineMath math="G"/> are n×2, so
                        their product has <InlineMath math="n^2"/> entries with two multiplications each, and none of
                        them can be skipped because the matrix is dense. An observation therefore costs{" "}
                        <InlineMath math="O(N^2)"/> although it involves one landmark. A step with{" "}
                        <InlineMath math="m"/> observations costs <InlineMath math="O(mN^2)"/>, and exploring until{" "}
                        <InlineMath math="N"/> landmarks are mapped costs{" "}
                        <InlineMath math="\sum_{j \le N} O(j^2) = O(N^3)"/> when each landmark is seen a bounded
                        number of times. This quadratic update is what limits the size of the map in practice, and
                        what <PageLink slug="fastslam_1">FastSLAM</PageLink> and graph-based methods avoid by using conditional independence.
                    </p>
                    <p>
                        The implementation on this page is written for clarity and does not use the sparsity. It
                        multiplies full matrices in the prediction and in the Joseph form, which is{" "}
                        <InlineMath math="O(n^3)"/> per product. With ten landmarks (<InlineMath math="n = 23"/>) this
                        makes no difference.
                    </p>
                </>}
                ko={<>
                    <p>
                        covariance update가 비용을 좌우한다. <InlineMath math="K"/>와 <InlineMath math="G"/>가 n×2이므로 그 곱에는 원소가{" "}
                        <InlineMath math="n^2"/>개 있고 각각 곱셈이 두 번 든다. 행렬이 dense하므로 건너뛸 수 있는 원소가 없다. 관측 하나는 landmark 하나에
                        관한 것이지만 비용은 <InlineMath math="O(N^2)"/>이다. 관측이 <InlineMath math="m"/>개인 스텝의 비용은{" "}
                        <InlineMath math="O(mN^2)"/>이다. landmark마다 관측 횟수가 제한되어 있을 때, <InlineMath math="N"/>개를 모두 지도에
                        넣을 때까지의 비용은 <InlineMath math="\sum_{j \le N} O(j^2) = O(N^3)"/>이다. 실제로 다룰 수 있는 지도의 크기를 제한하는 것이
                        이 이차 비용이다. <PageLink slug="fastslam_1">FastSLAM</PageLink>과 graph 기반 방법은 conditional independence를 이용해 이 비용을 피한다.
                    </p>
                    <p>
                        이 페이지의 구현은 알아보기 쉽게 작성한 것이라 sparsity를 이용하지 않는다. prediction과 Joseph form에서 행렬 전체를 곱하므로 곱 하나에{" "}
                        <InlineMath math="O(n^3)"/>이 든다. landmark가 열 개(<InlineMath math="n = 23"/>)인 이 예에서는 차이가 없다.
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

            <T
                en={<>
                    <p>
                        In the default scenario raw odometry has an ATE of 0.7664 m. With σ_xy = 0.05 and σ_θ = 0.035,
                        repeated observations bring it down to ATE 0.0408 and RPE 0.0530, and the landmark rmse is
                        0.0496. For comparison, with noiseless odometry and σ_xy = σ_θ = 0 the pose is exact, and the
                        landmark rmse is 0.0310, which comes from measurement noise alone.
                    </p>
                </>}
                ko={<>
                    <p>
                        기본 시나리오에서 odometry만 적분하면 ATE가 0.7664 m다. σ_xy = 0.05, σ_θ = 0.035로 두면 landmark를 거듭 관측하면서 ATE
                        0.0408, RPE 0.0530까지 줄고 landmark rmse는 0.0496이 된다. 비교를 위해 odometry 노이즈를 없애고 σ_xy = σ_θ = 0으로
                        두면 pose는 정확하고 landmark rmse는 0.0310이 된다. 이것이 관측 노이즈만으로 생기는 오차다.
                    </p>
                </>}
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
                <li>
                    M. W. M. G. Dissanayake, P. Newman, S. Clark, H. F. Durrant-Whyte, M. Csorba,{" "}
                    <a href="https://doi.org/10.1109/70.938381" target="_blank" rel="noopener noreferrer">
                        <em>A solution to the simultaneous localization and map building (SLAM) problem</em>
                    </a>,
                    IEEE Transactions on Robotics and Automation 17(3):229–241, 2001 — the monotonic decrease of the
                    map covariance and the full correlation of the landmarks in the limit, for the linear Gaussian
                    problem.
                </li>
                <li>
                    J. Neira, J. D. Tardós,{" "}
                    <a href="https://doi.org/10.1109/70.976019" target="_blank" rel="noopener noreferrer">
                        <em>Data association in stochastic mapping using the joint compatibility test</em>
                    </a>,
                    IEEE Transactions on Robotics and Automation 17(6):890–897, 2001 — gating of a whole set of
                    pairings with the correlated innovation covariance.
                </li>
                <li>
                    S. J. Julier, J. K. Uhlmann,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.2001.933280" target="_blank" rel="noopener noreferrer">
                        <em>A counter example to the theory of simultaneous localization and map building</em>
                    </a>,
                    Proc. IEEE Int. Conf. on Robotics and Automation (ICRA), 4238–4243, 2001 — the inconsistency of
                    the full-covariance filter for a stationary vehicle.
                </li>
                <li>
                    T. Bailey, J. Nieto, J. Guivant, M. Stevens, E. Nebot,{" "}
                    <a href="https://doi.org/10.1109/IROS.2006.281644" target="_blank" rel="noopener noreferrer">
                        <em>Consistency of the EKF-SLAM Algorithm</em>
                    </a>,
                    Proc. IEEE/RSJ Int. Conf. on Intelligent Robots and Systems (IROS), 3562–3568, 2006 — a simulation
                    study of inconsistency and its dependence on the heading uncertainty.
                </li>
                <li>
                    G. P. Huang, A. I. Mourikis, S. I. Roumeliotis,{" "}
                    <a href="https://doi.org/10.1177/0278364909353640" target="_blank" rel="noopener noreferrer">
                        <em>Observability-based Rules for Designing Consistent EKF SLAM Estimators</em>
                    </a>,
                    International Journal of Robotics Research 29(5):502–528, 2010 — the observability explanation and
                    linearization points that preserve the unobservable directions.
                </li>
            </ol>
        </>
    )
}

export default EkfSlamPage
