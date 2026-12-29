import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import FastLioDemo from "../../../components/panels/lidar_odometry/FastLioDemo";
import pyImpl from "../../../../../python/slam/lidar_odometry/fast_lio.py?raw";
import pyFilter from "../../../../../python/slam/core/lidar_inertial.py?raw";
import pyState from "../../../../../python/slam/core/error_state.py?raw";
import pyDeskew from "../../../../../python/slam/core/deskew.py?raw";
import pyFeatures from "../../../../../python/slam/core/lidar_features.py?raw";
import cppHeader from "../../../../../cpp/include/slam/lidar_odometry/fast_lio.hpp?raw";
import cppImpl from "../../../../../cpp/src/lidar_odometry/fast_lio.cpp?raw";
import cppFilter from "../../../../../cpp/src/core/lidar_inertial.cpp?raw";
import cppState from "../../../../../cpp/src/core/error_state.cpp?raw";
import cppDeskew from "../../../../../cpp/src/core/deskew.cpp?raw";
import cppFeatures from "../../../../../cpp/src/core/lidar_features.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `x, P = start pose and velocity, zero biases, gravity downward
for each sweep:
    # 1 forward propagation, for each IMU sample
    x = f(x, sample);  P = F P F^T + Q

    # 2 motion compensation
    features = plane features of the sweep
    integrate the same samples backwards from x
    p_j = E(d_j) p_j for every feature j

    # 3 iterated update
    x_hat = x;  L = square root of P
    repeat:
        y_j = R p_j + p
        plane (q_j, u_j) through the nearest map points of y_j
        keep j if the plane is thin and |u_j^T (y_j - q_j)| < 0.5 m
        r_j = -u_j^T (y_j - q_j);  H_j = [(p_j x R^T u_j)^T, u_j^T, 0]
        delta = K r - (I - K H) J^-1 (x [-] x_hat)
        x = x [+] delta
    until delta is small
    P = covariance after the last iteration

    # 4 map update
    insert R p_j + p into the map, one point per voxel
    output x`

const FastLioPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    FAST-LIO (Xu &amp; Zhang, 2021) is an odometry for a 3D LiDAR and an inertial measurement unit (IMU). An iterated
                    error-state Kalman filter predicts the motion with the IMU, corrects the distortion of the sweep with the
                    same samples, and corrects the state with the distances of the LiDAR points to the planes of a map. A
                    form of the Kalman gain whose cost depends on the size of the state makes it possible to use more than a
                    thousand points per update. This page derives the four stages of the filter and this gain, and compares the
                    result with the alignment of the LiDAR alone during fast rotations.
                </p>}
                ko={<p>
                    FAST-LIO(Xu &amp; Zhang, 2021)는 3D LiDAR와 inertial measurement unit(IMU)을 쓰는 odometry다. iterated error-state Kalman filter가 IMU로 움직임을 예측하고, 같은 sample로
                    sweep의 왜곡을 보정한 뒤, LiDAR 점에서 지도의 평면까지의 거리로 상태를 보정한다. Kalman gain을 상태의 크기에 따라 비용이 정해지는 식으로 계산하므로 update마다 점을 천 개 넘게 쓸 수 있다. 이 페이지에서는 filter의
                    네 단계와 이 gain을 유도하고, 빠르게 회전할 때 LiDAR만으로 정렬한 결과와 비교한다.
                </p>}
            />
            <T
                en={<p>
                    <strong>Given</strong> are the samples of the gyroscope and the accelerometer, the sweeps of the LiDAR with a time
                    stamp and a ring for every point, the pose of the LiDAR on the robot, the noise densities, and the start
                    pose and velocity. <strong>Sought</strong> are the pose and the velocity at the end of every sweep, the
                    biases of the IMU, the gravity vector, and a map of points. The assumptions are a static scene with
                    planes, synchronized clocks and a rigid mount. <PageLink slug="loam"/> assumes instead that the velocity
                    hardly changes between two sweeps. This fails when a robot turns quickly, and nothing in the LiDAR data
                    shows it before the alignment has already started at a wrong pose with distorted points.
                </p>}
                ko={<p>
                    <strong>주어지는 것</strong>은 gyroscope와 accelerometer의 sample, 점마다 측정 시각과 ring이 있는 LiDAR의 sweep, 로봇에 달린 LiDAR의 pose, noise density, 시작 pose와 시작 속도다.{" "}
                    <strong>구하는 것</strong>은 sweep이 끝날 때마다의 pose와 속도, IMU의 bias, gravity 벡터, 그리고 점으로 된 지도다. 장면은 정지해 있고 평면을 포함하며, 두 센서의 시계가 맞고 서로 단단히 고정되어 있다고 가정한다.{" "}
                    <PageLink slug="loam"/>은 이웃한 두 sweep 사이에 속도가 거의 변하지 않는다고 가정한다. 로봇이 빠르게 돌면 이 가정이 깨진다. 그러면 틀린 pose에서 왜곡된 점으로 정렬을 시작하게 되는데, LiDAR 데이터만으로는 이를 미리 알 수 없다.
                </p>}
            />

            <h2>{t("Loosely and Tightly Coupled Fusion", "Loosely coupled와 tightly coupled")}</h2>
            <T
                en={<>
                    <p>
                        A loosely coupled method first aligns the sweep to the map and obtains a pose. A filter then fuses this
                        pose with the IMU. The alignment does not know the uncertainty of the prediction. In a corridor it
                        returns a pose whose component along the axis is arbitrary, and the filter receives it as a measurement.
                    </p>
                    <p>
                        A tightly coupled method uses the individual points as measurements of the state. A plane then contributes
                        information only along its normal. Directions that no plane constrains keep the estimate of the IMU with
                        its uncertainty, without a test of eigenvalues. FAST-LIO is tightly coupled. The price is a measurement
                        vector with one entry per point, about 840 in the hall used below.
                    </p>
                </>}
                ko={<>
                    <p>
                        Loosely coupled 방법에서는 먼저 sweep을 지도에 정렬해 pose를 구하고, filter가 이 pose를 IMU와 융합한다. 정렬할 때는 예측의 불확실성을 알지 못한다. 복도에서는 축 방향 성분이 아무 값이나 될 수 있는 pose가 나오고, filter는 그것을
                        측정으로 받는다.
                    </p>
                    <p>
                        Tightly coupled 방법에서는 점 하나하나를 상태의 측정으로 쓴다. 그러면 평면은 자신의 normal 방향으로만 정보를 준다. 어떤 평면도 구속하지 않는 방향에는 IMU로 구한 추정과 그 불확실성이 남으므로 eigenvalue를 검사하지 않아도 된다. FAST-LIO는
                        tightly coupled 방법이다. 대신 측정 벡터의 성분이 점의 수만큼 많아진다. 아래에서 쓰는 홀에서는 840개쯤이다.
                    </p>
                </>}
            />

            <h2>{t("State and Forward Propagation", "상태와 forward propagation")}</h2>
            <T
                en={<p>
                    The state and its error are those of <PageLink slug="error_state_kf"/>:
                </p>}
                ko={<p>
                    상태와 그 오차는 <PageLink slug="error_state_kf"/>에서와 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} x = (R,\ p,\ v,\ b_g,\ b_a,\ g), \qquad x \boxplus \delta = (R\operatorname{Exp}(\delta_\theta),\ p + \delta_p,\ \dots,\ g + \delta_g), \\[4pt] \delta = (\delta_\theta, \delta_p, \delta_v, \delta_{b_g}, \delta_{b_a}, \delta_g) \in \mathbb R^{18} \end{gathered}"/>
            <Terms items={[
                ["R,\\ p,\\ v", t("orientation, position and velocity of the body in the world. The body frame is the frame of the IMU", "world에서 본 body의 자세, 위치, 속도. body frame은 IMU의 frame이다")],
                ["b_g,\\ b_a,\\ g", t("biases of the gyroscope and the accelerometer, and the gravity vector", "gyroscope와 accelerometer의 bias, gravity 벡터")],
                ["\\delta", t("error of the state with 18 components. Its covariance is P", "성분이 18개인 상태의 오차. covariance는 P다")],
                ["\\boxplus,\\ \\operatorname{Exp}", t("addition of an error to a state, and the exponential map of SO(3)", "상태에 오차를 더하는 연산과 SO(3)의 exponential map")],
            ]}/>
            <T
                en={<p>
                    Between two sweeps every IMU sample advances the estimate by strapdown integration (
                    <PageLink slug="imu_model"/>) and the covariance by the linearized error dynamics. The paper calls this the
                    forward propagation:
                </p>}
                ko={<p>
                    두 sweep 사이에는 IMU sample마다 strapdown integration(<PageLink slug="imu_model"/>)으로 추정을, linearize한 error dynamics로 covariance를 갱신한다. 논문은 이를 forward
                    propagation이라고 부른다.
                </p>}
            />
            <BlockMath math="\hat x_{i+1} = f(\hat x_i, \omega_i, a_i, \Delta t), \qquad P_{i+1} = F_i P_i F_i^\top + Q_i"/>
            <Terms items={[
                ["\\hat x_i,\\ P_i", t("estimate at the IMU sample i and covariance of its error", "IMU sample i에서의 추정과 그 오차의 covariance")],
                ["f", t("strapdown integration over one interval", "한 구간의 strapdown integration")],
                ["\\omega_i,\\ a_i,\\ \\Delta t", t("measured angular rate and specific force, and the interval of 5 ms", "측정한 angular rate와 specific force, 그리고 5 ms인 구간의 길이")],
                ["F_i,\\ Q_i", t("derivative of the propagated error with respect to the previous one, and the covariance of the noise of one interval", "propagation한 오차를 앞의 오차로 미분한 행렬과, 한 구간의 noise의 covariance")],
            ]}/>
            <T
                en={<p>
                    After the last sample of the sweep <InlineMath math="\hat x"/> and <InlineMath math="P"/> are the prior of
                    the update. The start pose defines the world frame, so its variance is zero. The biases start at zero with
                    standard deviations of 0.02 rad/s and 0.15 m/s².
                </p>}
                ko={<p>
                    sweep의 마지막 sample까지 처리한 <InlineMath math="\hat x"/>와 <InlineMath math="P"/>가 update의 prior다. 시작 pose로 world frame을 정하므로 그 분산은 0이다. bias는 0에서
                    시작하고 표준편차는 0.02 rad/s와 0.15 m/s²로 둔다.
                </p>}
            />

            <h2>{t("Motion Compensation by Backward Propagation", "Backward propagation으로 하는 motion compensation")}</h2>
            <T
                en={<p>
                    The points of a sweep are measured during 0.1 s, each from another pose (<PageLink slug="motion_distortion"/>).
                    At 3.6 rad/s, the largest rate in the hall, the body turns by 0.36 rad or 20.6° in this time. A point at
                    5 m that is measured at the beginning of the sweep is then displaced by{" "}
                    <InlineMath math="2 \cdot 5 \sin(0.18) = 1.79"/> m if it is treated as a point of the end.
                </p>}
                ko={<p>
                    sweep의 점들은 0.1 s 동안 저마다 다른 pose에서 측정된다(<PageLink slug="motion_distortion"/>). 홀에서 가장 큰 각속도인 3.6 rad/s로 돌면 이 시간에 몸이 0.36 rad, 곧 20.6° 회전한다. sweep이 시작될 때 5 m
                    거리에서 측정한 점을 sweep의 끝에서 측정한 것으로 다루면 <InlineMath math="2 \cdot 5 \sin(0.18) = 1.79"/> m만큼 어긋난다.
                </p>}
            />
            <T
                en={<p>
                    The IMU has measured this motion. FAST-LIO integrates the samples backwards, starting at the end of the
                    sweep, in the body frame of that time. There the position is zero, the orientation is the identity, and
                    velocity and gravity are those of the propagated state, rotated into the body:
                </p>}
                ko={<p>
                    이 움직임은 IMU가 측정했다. FAST-LIO는 sweep의 끝에서 시작해 그 시각의 body frame에서 sample을 거꾸로 적분한다. 이 frame에서 시작 위치는 0, 자세는 identity이고, 속도와 gravity는 propagation한 상태의 값을 body로 회전한 것이다.
                </p>}
            />
            <BlockMath math="\begin{aligned} &\check R = I, \quad \check p = 0, \quad \check v = \hat R^\top \hat v, \quad \check g = \hat R^\top \hat g \quad \text{at the end}, \\[4pt] &\check a = \check R\operatorname{Exp}\bigl(-\tfrac12\bar\omega\Delta t\bigr)\,\bar f + \check g, \\ &\check p \leftarrow \check p - \Delta t\,\check v + \tfrac12\Delta t^2\,\check a, \\ &\check v \leftarrow \check v - \Delta t\,\check a, \qquad \check R \leftarrow \check R \operatorname{Exp}(-\bar\omega\Delta t) \end{aligned}"/>
            <Terms items={[
                ["\\check R,\\ \\check p,\\ \\check v", t("new term: orientation, position and velocity at an earlier time, seen from the body at the end of the sweep", "새로 추가된 항. sweep이 끝난 시각의 body에서 본, 앞선 시각의 자세, 위치, 속도")],
                ["\\hat R,\\ \\hat v,\\ \\hat g", t("orientation, velocity and gravity of the propagated state at the end of the sweep", "sweep의 끝까지 propagation한 상태의 자세, 속도, gravity")],
                ["\\check g,\\ \\check a", t("new term: gravity and acceleration in the body frame of the end", "새로 추가된 항. sweep이 끝난 시각의 body frame에서 나타낸 gravity와 가속도")],
                ["\\bar\\omega,\\ \\bar f", t("angular rate and specific force of the interval after subtracting the estimated biases, mean of its two samples", "추정한 bias를 뺀 구간의 angular rate와 specific force. 두 sample의 평균이다")],
                ["\\Delta t", t("length of the interval, or of the part of it that lies after the point", "구간의 길이. 점이 구간 안에 있으면 점 뒤에 남은 길이다")],
            ]}/>
            <T
                en={<p>
                    A point that was measured at the time <InlineMath math="d_j \le 0"/>, counted from the end, is moved with the
                    pose of that time:
                </p>}
                ko={<p>
                    sweep의 끝에서 잰 시각 <InlineMath math="d_j \le 0"/>에 측정한 점은 그 시각의 pose로 옮긴다.
                </p>}
            />
            <BlockMath math="p_j = \check R(d_j)\,\bigl(R_L\,p_j^L + t_L\bigr) + \check p(d_j)"/>
            <Terms items={[
                ["p_j", t("compensated point j, in the body frame at the end of the sweep", "보정한 점 j. sweep이 끝난 시각의 body frame에서 나타낸다")],
                ["p_j^L", t("measured point, in the LiDAR frame at the time of its measurement", "측정한 점. 측정한 시각의 LiDAR frame에서 나타낸다")],
                ["R_L,\\ t_L", t("new term: pose of the LiDAR in the body frame, known from calibration", "새로 추가된 항. body frame에서 본 LiDAR의 pose. calibration으로 안다")],
                ["d_j", t("time of the point relative to the end of the sweep, at most 0", "sweep의 끝을 기준으로 한 점의 측정 시각. 0 이하다")],
                ["\\check R(d_j),\\ \\check p(d_j)", t("result of the backward propagation at this time", "이 시각까지 backward propagation한 결과")],
            ]}/>
            <T
                en={<p>
                    <strong>Property.</strong> At every IMU sample the backward propagation returns exactly to the state that the
                    forward propagation passed through, seen from the end. Only the values at the end are needed and no list
                    of past states.
                </p>}
                ko={<p>
                    <strong>성질.</strong> backward propagation은 IMU sample마다 forward propagation이 지나온 상태로 정확히 돌아간다. 끝에서 본 좌표로 나타낸 것만 다르다. 따라서 과거의 상태를 저장하지 않고 끝의 값만 있으면 된다.
                </p>}
            />
            <Proof title={t("Proof that the backward step undoes the forward step", "Backward 스텝이 forward 스텝을 되돌린다는 증명")}>
                <T
                    en={<p>
                        Step 1. The forward step from <InlineMath math="(R_0, p_0, v_0)"/> with the constant{" "}
                        <InlineMath math="\bar\omega, \bar f"/> is
                    </p>}
                    ko={<p>
                        1단계. 구간에서 일정한 <InlineMath math="\bar\omega, \bar f"/>로 <InlineMath math="(R_0, p_0, v_0)"/>에서 forward 스텝을 하면 다음과 같다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} R_1 &= R_0\operatorname{Exp}(\bar\omega\Delta t), \qquad a = R_0\operatorname{Exp}(\tfrac12\bar\omega\Delta t)\bar f + g, \\ v_1 &= v_0 + \Delta t\,a, \qquad p_1 = p_0 + \Delta t\,v_0 + \tfrac12\Delta t^2 a \end{aligned}"/>
                <T
                    en={<p>
                        Step 2. The step with <InlineMath math="-\Delta t"/> from <InlineMath math="(R_1, p_1, v_1)"/> has the
                        orientation in its middle{" "}
                        <InlineMath math="R_1\operatorname{Exp}(-\tfrac12\bar\omega\Delta t) = R_0\operatorname{Exp}(\tfrac12\bar\omega\Delta t)"/>,
                        since rotations about the same axis commute. Its acceleration is therefore the same{" "}
                        <InlineMath math="a"/>, and
                    </p>}
                    ko={<p>
                        2단계. <InlineMath math="(R_1, p_1, v_1)"/>에서 <InlineMath math="-\Delta t"/>로 스텝을 하자. 같은 축의 회전은 순서를 바꿀 수 있으므로 구간 가운데의 자세는{" "}
                        <InlineMath math="R_1\operatorname{Exp}(-\tfrac12\bar\omega\Delta t) = R_0\operatorname{Exp}(\tfrac12\bar\omega\Delta t)"/>이다. 따라서 가속도도 같은{" "}
                        <InlineMath math="a"/>이고 다음이 성립한다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} v_1 - \Delta t\,a &= v_0, \qquad R_1\operatorname{Exp}(-\bar\omega\Delta t) = R_0, \\ p_1 - \Delta t\,v_1 + \tfrac12\Delta t^2 a &= p_1 - \Delta t\,v_0 - \tfrac12\Delta t^2 a = p_0 \end{aligned}"/>
                <T
                    en={<p>
                        Step 3. Rotating world and gravity by <InlineMath math="\hat R^\top"/> and shifting the origin to{" "}
                        <InlineMath math="\hat p"/> changes neither equation, because both steps are linear in positions,
                        velocities and gravity. Repeating the step gives the statement for all samples. ∎
                    </p>}
                    ko={<p>
                        3단계. 두 스텝은 위치, 속도, gravity에 대해 linear하므로, world와 gravity를 <InlineMath math="\hat R^\top"/>로 회전하고 원점을 <InlineMath math="\hat p"/>로 옮겨도 식이 그대로
                        성립한다. 이 스텝을 되풀이하면 모든 sample에서 성립한다. ∎
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    The LiDAR measures a column of points every 0.56 ms, so about nine columns lie between two IMU samples. Each
                    is reached with a partial step. In the hall the compensation reduces the root mean square (RMS) displacement
                    of the points from 19.1 cm to 3.0 mm on average over the sweeps, and in the worst sweep from 1.05 m to 3.4 mm.
                </p>}
                ko={<p>
                    LiDAR는 0.56 ms마다 점 한 열을 측정하므로 두 IMU sample 사이에 아홉 열쯤이 들어간다. 각 열의 시각까지는 구간의 일부만 적분한다. 홀에서 점이 어긋난 거리의 root mean square(RMS)는 sweep 평균 19.1 cm에서 3.0 mm로,
                    왜곡이 가장 심한 sweep에서는 1.05 m에서 3.4 mm로 줄어든다.
                </p>}
            />

            <h2>{t("Point-to-Plane Residuals", "Point-to-plane residual")}</h2>
            <T
                en={<p>
                    The features are the returns with a small curvature, selected as in <PageLink slug="loam"/>. At the current
                    estimate a feature is moved to the world, its nearest points in the map are found with a k-d tree, and a
                    plane is fitted to them. The true point lies on the plane, so the measured distance is zero, and the
                    residual is the negative distance at the estimate:
                </p>}
                ko={<p>
                    <PageLink slug="loam"/>에서처럼 curvature가 작은 점을 feature로 고른다. 지금의 추정으로 feature를 world로 옮기고, k-d tree로 지도에서 가장 가까운 점들을 찾아 평면을 맞춘다. 실제 점은 평면 위에 있으므로 거리의 측정값은 0이고,
                    residual은 추정에서 구한 거리에 음의 부호를 붙인 것이다.
                </p>}
            />
            <BlockMath math="y_j = \hat R\,p_j + \hat p, \qquad r_j = 0 - u_j^\top (y_j - q_j)"/>
            <Terms items={[
                ["y_j", t("feature j in the world at the current estimate", "지금의 추정으로 world에 놓은 feature j")],
                ["q_j,\\ u_j", t("new term: mean of the nearest map points and unit normal of the plane through them", "새로 추가된 항. 가장 가까운 지도 점들의 평균과, 이 점들에 맞춘 평면의 unit normal")],
                ["r_j", t("residual, one number per feature", "residual. feature마다 값 하나다")],
                ["\\hat R,\\ \\hat p", t("orientation and position of the current estimate", "지금 추정한 자세와 위치")],
            ]}/>
            <T
                en={<p>
                    An error <InlineMath math="\delta"/> moves the point by{" "}
                    <InlineMath math="\hat R\,(\delta_\theta \times p_j) + \delta_p"/> to first order. Projecting this on the
                    normal and using <InlineMath math="u^\top \hat R(\delta_\theta \times p) = \delta_\theta^\top (p \times \hat R^\top u)"/>{" "}
                    gives the row of the derivative:
                </p>}
                ko={<p>
                    오차 <InlineMath math="\delta"/>가 있으면 점은 일차 근사로 <InlineMath math="\hat R\,(\delta_\theta \times p_j) + \delta_p"/>만큼 움직인다. 이를 normal에 정사영하고{" "}
                    <InlineMath math="u^\top \hat R(\delta_\theta \times p) = \delta_\theta^\top (p \times \hat R^\top u)"/>를 쓰면 미분의 행이 나온다.
                </p>}
            />
            <BlockMath math="H_j = \begin{bmatrix} (p_j \times \hat R^\top u_j)^\top & u_j^\top & 0 & 0 & 0 & 0 \end{bmatrix}"/>
            <Terms items={[
                ["H_j", t("derivative of the distance with respect to the error, a row with 18 entries", "거리를 오차로 미분한 행. 성분이 18개다")],
                ["p_j \\times \\hat R^\\top u_j", t("lever arm of the point: a rotation changes the distance only if the point does not lie on the normal through the body", "점의 lever arm. 점이 body를 지나는 normal 위에 있으면 회전해도 거리가 변하지 않는다")],
                ["u_j", t("unit normal of the plane in the world", "world에서 나타낸 평면의 unit normal")],
            ]}/>
            <T
                en={<p>
                    Only six of the 18 columns are not zero. Velocity, biases and gravity are never measured directly. They are
                    corrected through their correlation with the pose, which the propagation has built up in{" "}
                    <InlineMath math="P"/>. A feature is left out if the points deviate from the plane by 3 cm or more (standard
                    deviation), if a needed neighbor is farther than 2 m, or if the distance is 0.5 m or more. The last value is
                    that of the paper.
                </p>}
                ko={<p>
                    18개 열 가운데 0이 아닌 것은 여섯 개뿐이다. 속도와 bias, gravity는 직접 측정되지 않는다. propagation을 거치며 <InlineMath math="P"/>에 생긴 pose와의 correlation을 통해 보정된다. 점들이 평면에서 벗어난 표준편차가 3 cm
                    이상이거나, 필요한 이웃 점이 2 m보다 멀거나, 거리가 0.5 m 이상인 feature는 쓰지 않는다. 마지막 값은 논문의 값이다.
                </p>}
            />

            <h2>{t("The Iterated Update", "Iterated update")}</h2>
            <T
                en={<p>
                    The estimate should agree with the prior and with all distances. The filter maximizes the posterior
                    probability, which means minimizing
                </p>}
                ko={<p>
                    추정은 prior와도, 모든 거리와도 맞아야 한다. filter는 posterior 확률을 최대로 하며, 이는 다음 값을 최소로 하는 것과 같다.
                </p>}
            />
            <BlockMath math="C(x) = \tfrac12\,\lVert x \boxminus \hat x \rVert^2_{P^{-1}} + \frac{1}{2\sigma^2} \sum_{j=1}^{m} \bigl( u_j^\top (R\,p_j + p - q_j) \bigr)^2"/>
            <Terms items={[
                ["C(x)", t("negative logarithm of the posterior density, up to a constant", "posterior density의 로그에 음의 부호를 붙인 값. 상수는 뺐다")],
                ["x \\boxminus \\hat x", t("error of the candidate x relative to the propagated estimate", "propagation한 추정을 기준으로 한 후보 x의 오차")],
                ["P", t("covariance of the propagated estimate. The norm is weighted with its inverse", "propagation한 추정의 covariance. norm에는 그 역행렬을 weight로 쓴다")],
                ["\\sigma", t("new term: standard deviation of a distance, 0.03 m. It covers the noise of the range and the error of the fitted plane", "새로 추가된 항. 거리의 표준편차. 0.03 m이며, range noise와 맞춘 평면의 오차를 함께 나타낸다")],
                ["m", t("number of paired features", "짝지은 feature의 수")],
                ["u_j,\\ q_j,\\ p_j", t("normal and point of the plane, and the compensated feature", "평면의 normal과 점, 그리고 보정한 feature")],
            ]}/>
            <T
                en={<p>
                    The nearest map points depend on the pose. A single update of an extended Kalman filter would keep the planes
                    of the predicted pose. The iterated Kalman filter repeats the search and the linearization at each
                    iterate:
                </p>}
                ko={<p>
                    가장 가까운 지도 점은 pose에 따라 달라진다. extended Kalman filter처럼 update를 한 번만 하면 예측한 pose에서 찾은 평면을 그대로 쓰게 된다. iterated Kalman filter는 iterate마다 탐색과 linearization을 되풀이한다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \delta = K r - (I - KH)\,J^{-1} e, \qquad e = x_\kappa \boxminus \hat x, \qquad x_{\kappa+1} = x_\kappa \boxplus \delta, \\[4pt] K = \bigl(H^\top V^{-1} H + P_\kappa^{-1}\bigr)^{-1} H^\top V^{-1}, \qquad P_\kappa = J^{-1} P J^{-\top} \end{gathered}"/>
            <Terms items={[
                ["x_\\kappa,\\ e", t("iterate and its error relative to the prior. The first iterate is the prior, with e = 0", "iterate와, prior를 기준으로 한 그 오차. 첫 iterate는 prior이고 e = 0이다")],
                ["r,\\ H", t("residuals and rows of all paired features at the iterate, m entries and an m × 18 matrix", "iterate에서 구한 모든 feature의 residual과 행. 성분 m개인 벡터와 m × 18 행렬이다")],
                ["V", t("covariance of the measurements, σ² times the identity. The paper writes R", "측정의 covariance. identity에 σ²을 곱한 것이다. 논문에서는 R로 쓴다")],
                ["K", t("Kalman gain, an 18 × m matrix", "Kalman gain. 18 × m 행렬이다")],
                ["J", t("derivative of the error relative to the prior with respect to the increment, the identity except for the rotation", "prior를 기준으로 한 오차를 증분으로 미분한 행렬. 회전 성분만 빼면 identity다")],
                ["P_\\kappa", t("covariance of the prior, expressed as an error of the iterate", "iterate를 기준으로 한 오차로 나타낸 prior의 covariance")],
            ]}/>
            <T
                en={<p>
                    Each iteration is a Gauss-Newton step for <InlineMath math="C"/> with fixed planes. The proof, the matrix{" "}
                    <InlineMath math="J"/> and the covariance after the last step are given in{" "}
                    <PageLink slug="error_state_kf"/>. The second term of <InlineMath math="\delta"/> pulls the iterate back to
                    the prior in the directions that the planes do not determine.
                </p>}
                ko={<p>
                    평면을 고정하면 iteration 하나가 <InlineMath math="C"/>에 대한 Gauss-Newton 스텝이다. 증명과 행렬 <InlineMath math="J"/>, 마지막 스텝 뒤의 covariance는{" "}
                    <PageLink slug="error_state_kf"/>에 있다. <InlineMath math="\delta"/>의 둘째 항은 평면으로 정해지지 않는 방향에서 iterate를 prior로 되돌린다.
                </p>}
            />

            <h2>{t("Two Forms of the Kalman Gain", "Kalman gain의 두 식")}</h2>
            <T
                en={<p>
                    The usual gain requires the inverse of a matrix with one row per measurement. The gain above is equal to it:
                </p>}
                ko={<p>
                    보통의 gain 식에서는 행의 수가 측정의 수와 같은 행렬의 역행렬을 구한다. 위에 쓴 gain은 이것과 같다.
                </p>}
            />
            <BlockMath math="P H^\top \bigl(H P H^\top + V\bigr)^{-1} = \bigl(H^\top V^{-1} H + P^{-1}\bigr)^{-1} H^\top V^{-1}"/>
            <Terms items={[
                ["P", t("covariance of the predicted state, n × n and positive definite", "예측한 상태의 covariance. n × n이고 positive definite다")],
                ["H", t("derivative of the measurements, m × n", "측정의 미분. m × n이다")],
                ["V", t("covariance of the measurements, m × m and positive definite, diagonal for independent points", "측정의 covariance. m × m이고 positive definite이며, 점들이 독립이면 diagonal이다")],
            ]}/>
            <Proof title={t("Proof of the identity", "항등식의 증명")}>
                <T
                    en={<p>
                        Step 1. Expand the product <InlineMath math="H^\top V^{-1}(HPH^\top + V)"/> and factor{" "}
                        <InlineMath math="PH^\top"/> out to the right:
                    </p>}
                    ko={<p>
                        1단계. 곱 <InlineMath math="H^\top V^{-1}(HPH^\top + V)"/>을 전개하고 오른쪽으로 <InlineMath math="PH^\top"/>을 묶어 낸다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} H^\top V^{-1}\bigl(HPH^\top + V\bigr) &= H^\top V^{-1}HPH^\top + H^\top \\ &= \bigl(H^\top V^{-1}H + P^{-1}\bigr)PH^\top \end{aligned}"/>
                <T
                    en={<p>
                        Step 2. <InlineMath math="HPH^\top + V"/> and <InlineMath math="H^\top V^{-1}H + P^{-1}"/> are sums of
                        a positive semidefinite and a positive definite matrix and are therefore invertible. Multiplying by the
                        inverse of the first from the right and by the inverse of the second from the left gives the
                        identity. ∎
                    </p>}
                    ko={<p>
                        2단계. <InlineMath math="HPH^\top + V"/>와 <InlineMath math="H^\top V^{-1}H + P^{-1}"/>은 positive semidefinite 행렬과 positive definite 행렬의 합이므로 역행렬이 있다.
                        오른쪽에서 앞 행렬의 역행렬을, 왼쪽에서 뒤 행렬의 역행렬을 곱하면 항등식이 나온다. ∎
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The left form factors an <InlineMath math="m \times m"/> matrix, which takes about{" "}
                        <InlineMath math="m^3/3"/> multiplications. The right form builds{" "}
                        <InlineMath math="H^\top V^{-1} H"/> with <InlineMath math="O(m n^2)"/> operations for a diagonal{" "}
                        <InlineMath math="V"/> and factors <InlineMath math="n \times n"/> matrices. For{" "}
                        <InlineMath math="m = 1000"/> and <InlineMath math="n = 18"/> the first count is{" "}
                        <InlineMath math="3.3 \cdot 10^8"/>. In the second, each point adds a 6 × 6 block, since only six
                        columns are not zero. This gives <InlineMath math="3.6 \cdot 10^4"/> multiplications, and a
                        factorization of an 18 × 18 matrix adds about 2000.
                    </p>
                    <p>
                        The paper measures both forms on the same data. With 998 features the usual form takes 109.3 ms and the
                        new one 0.25 ms. With 307 features the times are 7.1 ms and 0.07 ms.
                    </p>
                </>}
                ko={<>
                    <p>
                        왼쪽 식에서는 <InlineMath math="m \times m"/> 행렬을 분해하며 곱셈이 약 <InlineMath math="m^3/3"/>번 필요하다. 오른쪽 식에서는 <InlineMath math="V"/>가 diagonal일 때{" "}
                        <InlineMath math="O(m n^2)"/>의 연산으로 <InlineMath math="H^\top V^{-1} H"/>를 만들고 <InlineMath math="n \times n"/> 행렬을 분해한다.{" "}
                        <InlineMath math="m = 1000"/>, <InlineMath math="n = 18"/>이면 앞의 곱셈은 <InlineMath math="3.3 \cdot 10^8"/>번이다. 뒤의 식에서는 0이 아닌 열이 여섯 개뿐이므로 점마다 6 × 6 블록
                        하나를 더하면 된다. 곱셈은 <InlineMath math="3.6 \cdot 10^4"/>번이고, 18 × 18 행렬의 분해에 약 2000번이 더 든다.
                    </p>
                    <p>
                        논문에서는 같은 데이터로 두 식의 시간을 쟀다. feature가 998개일 때 보통의 식은 109.3 ms, 새 식은 0.25 ms가 걸렸다. 307개일 때는 7.1 ms와 0.07 ms다.
                    </p>
                </>}
            />
            <T
                en={<p>
                    The right form contains <InlineMath math="P^{-1}"/>, which does not exist when a quantity is known exactly, as the
                    start pose is here. The implementation therefore uses the square root of <InlineMath math="P"/>, as derived in{" "}
                    <PageLink slug="error_state_kf"/>. The size of the solved system is the same.
                </p>}
                ko={<p>
                    오른쪽 식에는 <InlineMath math="P^{-1}"/>이 들어 있다. 여기서의 시작 pose처럼 정확히 아는 값이 있으면 이 역행렬은 존재하지 않는다. 그래서 구현에서는 <PageLink slug="error_state_kf"/>에서 유도한 대로{" "}
                    <InlineMath math="P"/>의 square root를 쓴다. 풀어야 하는 연립방정식의 크기는 같다.
                </p>}
            />

            <h2>{t("An Update Computed by Hand", "손으로 계산하는 update")}</h2>
            <T
                en={<p>
                    A robot moves along a line toward a wall. Its state is the position and the velocity, both with a standard
                    deviation of 0.2 and a covariance of 0.02 from the propagation. A sweep contains 100 points on the wall, each
                    of which measures the position with <InlineMath math="\sigma = 0.1"/> m. On average they lie 0.1 m farther
                    than predicted.
                </p>}
                ko={<p>
                    로봇이 벽을 향해 직선으로 움직인다. 상태는 위치와 속도다. 둘의 표준편차는 0.2이고, propagation을 거치며 둘 사이에 covariance 0.02가 생겼다. sweep에는 벽 위의 점이 100개 있고, 저마다{" "}
                    <InlineMath math="\sigma = 0.1"/> m로 위치를 측정한다. 측정한 위치는 평균적으로 예측보다 0.1 m 앞이다.
                </p>}
            />
            <BlockMath math="\begin{aligned} P &= \begin{bmatrix} 0.04 & 0.02 \\ 0.02 & 0.04 \end{bmatrix}, \qquad P^{-1} = \begin{bmatrix} 33.3 & -16.7 \\ -16.7 & 33.3 \end{bmatrix}, \\[4pt] H^\top V^{-1} H &= \begin{bmatrix} 100/0.1^2 & 0 \\ 0 & 0 \end{bmatrix} = \begin{bmatrix} 10000 & 0 \\ 0 & 0 \end{bmatrix} \end{aligned}"/>
            <Terms items={[
                ["P,\\ P^{-1}", t("covariance of position and velocity before the update, and its inverse", "update 전 위치와 속도의 covariance와 그 역행렬")],
                ["H", t("100 rows (1, 0): a point measures the position and not the velocity", "행 (1, 0)이 100개다. 점은 위치를 측정하고 속도는 측정하지 않는다")],
                ["V", t("covariance of the 100 measurements, 0.01 on the diagonal", "측정 100개의 covariance. diagonal 성분이 0.01이다")],
            ]}/>
            <T
                en={<p>The sum of the two is inverted once, as a 2 × 2 matrix instead of a 100 × 100 matrix:</p>}
                ko={<p>둘을 더한 행렬의 역행렬을 한 번 구한다. 100 × 100이 아니라 2 × 2 행렬이다.</p>}
            />
            <BlockMath math="\begin{aligned} \begin{bmatrix} 10033.3 & -16.7 \\ -16.7 & 33.3 \end{bmatrix}^{-1} &= \begin{bmatrix} 0.0000998 & 0.0000499 \\ 0.0000499 & 0.0300 \end{bmatrix}, \\[4pt] \delta &= \begin{bmatrix} 0.0000998 \\ 0.0000499 \end{bmatrix} \frac{100 \cdot 0.1}{0.1^2} = \begin{bmatrix} 0.0998 \\ 0.0499 \end{bmatrix} \end{aligned}"/>
            <Terms items={[
                ["\\delta", t("correction of the position (m) and of the velocity (m/s)", "위치(m)와 속도(m/s)의 보정")],
                ["100 \\cdot 0.1 / 0.1^2", <T en={<>entry of <InlineMath math="H^\top V^{-1} r"/>: the sum of 100 residuals of 0.1 m on average, divided by <InlineMath math="\sigma^2"/></>} ko={<><InlineMath math="H^\top V^{-1} r"/>의 성분. 평균 0.1 m인 residual 100개의 합을 <InlineMath math="\sigma^2"/>으로 나눈 값이다</>}/>],
            ]}/>
            <T
                en={<p>
                    The position moves by almost the whole 0.1 m, and its standard deviation falls from 0.2 to 0.010 m. The velocity
                    was not measured and is still corrected by 0.05 m/s. Its standard deviation falls only from 0.2 to 0.173
                    m/s. The gyroscope and accelerometer biases are found in the same way, over many sweeps.
                </p>}
                ko={<p>
                    위치는 0.1 m를 거의 다 움직이고 표준편차는 0.2 m에서 0.010 m로 줄어든다. 속도는 측정하지 않았는데도 0.05 m/s 보정된다. 표준편차는 0.2 m/s에서 0.173 m/s로 조금만 줄어든다. gyroscope와 accelerometer의 bias도 여러 sweep에
                    걸쳐 같은 방식으로 추정된다.
                </p>}
            />

            <h2>{t("Results with and without the IMU", "IMU를 쓴 결과와 쓰지 않은 결과")}</h2>
            <T
                en={<>
                    <p>
                        The simulated robot goes around the hall hall01_lidar_loop in 23.6 s and turns at up to 207°/s. The same path is
                        also run two and four times as fast. “LiDAR alone” is the same registration with the motion of the previous
                        sweep as prediction and for the compensation. The first motion is predicted with the given velocity and angular rate of the
                        start. The table shows the RMS of the 3D position error, as the median over 11 random seeds.
                    </p>
                    <table>
                        <thead><tr><th>hall</th><th>207°/s</th><th>414°/s</th><th>828°/s</th></tr></thead>
                        <tbody>
                            <tr><td>LiDAR and IMU</td><td>0.008 m</td><td>0.012 m</td><td>0.012 m</td></tr>
                            <tr><td>LiDAR alone</td><td>0.008 m</td><td>0.035 m</td><td>19 m</td></tr>
                            <tr><td>LiDAR and IMU, no compensation</td><td>0.86 m</td><td>1.3 m</td><td>2.0 m</td></tr>
                            <tr><td>LiDAR alone, no compensation</td><td>1.3 m</td><td>0.53 m</td><td>5.3 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        With the IMU the error hardly depends on the speed. Without it the result is equally accurate at the
                        lowest speed and three times worse at twice the speed. At the highest speed the alignment is lost in the sharpest turn: the prediction from the previous sweep is wrong by more than the features can correct, and wrong
                        points enter the map.
                    </p>
                    <p>
                        The third row shows that the IMU does not replace the compensation. The filter trusts its accurate prediction
                        and has to explain the distorted distances by other parts of the state. The estimate of the vertical accelerometer
                        bias ends at 0.40 m/s² instead of about 0.1 m/s², and the position drifts. Without the compensation the LiDAR alone is not usable either.
                    </p>
                </>}
                ko={<>
                    <p>
                        시뮬레이션의 로봇은 홀 hall01_lidar_loop를 23.6 s 동안 한 바퀴 돌며 최대 207°/s로 회전한다. 같은 경로를 두 배, 네 배 빠르게 지나는 경우도 실행했다. “LiDAR만”은 직전 sweep의 움직임으로 예측과 보정을 하는, 나머지는 똑같은 정렬이다. 첫 움직임은 주어진 출발
                        속도와 angular rate로 예측한다. 표의 값은 3D 위치 오차의 RMS이고, random seed 11개의 median이다.
                    </p>
                    <table>
                        <thead><tr><th>홀</th><th>207°/s</th><th>414°/s</th><th>828°/s</th></tr></thead>
                        <tbody>
                            <tr><td>LiDAR와 IMU</td><td>0.008 m</td><td>0.012 m</td><td>0.012 m</td></tr>
                            <tr><td>LiDAR만</td><td>0.008 m</td><td>0.035 m</td><td>19 m</td></tr>
                            <tr><td>LiDAR와 IMU, 보정 없음</td><td>0.86 m</td><td>1.3 m</td><td>2.0 m</td></tr>
                            <tr><td>LiDAR만, 보정 없음</td><td>1.3 m</td><td>0.53 m</td><td>5.3 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        IMU를 쓰면 속도가 달라져도 오차가 거의 변하지 않는다. IMU가 없어도 가장 느린 실행에서는 똑같이 정확하고, 두 배 빠르면 오차가 세 배다. 가장 빠른 실행에서는 급한 회전에서 정렬에 실패한다. 직전 sweep으로 한 예측이 feature로 바로잡을 수 없을 만큼 틀리고, 잘못된 점이 지도에 들어간다.
                    </p>
                    <p>
                        셋째 행을 보면 IMU를 쓰더라도 보정이 필요하다. filter는 정확한 예측을 믿기 때문에 왜곡된 거리를 상태의 다른 성분으로 설명하게 된다. 수직 방향 accelerometer bias의 추정이 약 0.1 m/s²가 아니라 0.40 m/s²로 끝나고 위치에 drift가 생긴다.
                        보정하지 않으면 LiDAR만 쓴 결과도 쓸 수 없다.
                    </p>
                </>}
            />

            <h2>{t("Limits", "한계")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Directions without planes.</strong> In the corridor corridor04_lidar_degenerate no plane constrains the motion along
                        the axis for most of the run. The filter keeps the prediction of the IMU there and reaches an RMS error of 0.10 m
                        on a path of 30 m, against 8.1 m with the LiDAR alone. This result depends on the noise. Over eight other random
                        seeds the error lies between 0.07 m and 1.6 m. The error of the accelerometer bias is integrated twice, so a longer
                        corridor would need a wheel odometry or a camera.
                    </p>
                    <p>
                        <strong>Overconfidence.</strong> The filter treats the map as exact, although every point was inserted with the
                        error of an earlier pose. The normalized estimation error squared of the pose should be 6 on average. It is 14.6
                        in the hall and 1970 in the corridor. The covariance must therefore not be used as the true uncertainty of the
                        position.
                    </p>
                    <p>
                        <strong>Observability.</strong> The vertical accelerometer bias and the size of gravity cannot be separated as long as the robot
                        stays level. At the end of the hall their estimates are 0.042 m/s² and 9.875 m/s² instead of about 0.1 m/s² and 9.81
                        m/s². The sum is correct, and the position does not suffer.
                    </p>
                    <p>
                        <strong>No loop closure.</strong> Past poses are not part of the state. A drift in a large loop remains in the map
                        and must be removed by a pose graph (<PageLink slug="spa"/>).
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>평면이 없는 방향.</strong> 복도 corridor04_lidar_degenerate에서는 대부분의 시간 동안 축 방향의 움직임을 구속하는 평면이 없다. filter는 이 방향에서 IMU의 예측을 유지하며, 30 m를 가는 동안 위치 오차의 RMS가 0.10 m다. LiDAR만
                        쓰면 8.1 m다. 다만 이 결과는 noise에 따라 달라진다. 다른 random seed 여덟 개로 실행하면 오차가 0.07 m와 1.6 m 사이에 흩어진다. accelerometer bias의 오차가 두 번 적분되므로 더 긴 복도에는 wheel odometry나 카메라가 필요하다.
                    </p>
                    <p>
                        <strong>지나치게 작은 covariance.</strong> 지도의 점은 모두 앞선 pose의 오차를 안고 들어왔지만 filter는 지도를 정확한 값으로 다룬다. pose의 normalized estimation error squared는 평균 6이어야 하는데, 홀에서 14.6, 복도에서 1970이다.
                        따라서 이 covariance를 위치의 실제 불확실성으로 쓰면 안 된다.
                    </p>
                    <p>
                        <strong>Observability.</strong> 로봇이 기울지 않으면 수직 방향 accelerometer bias와 gravity의 크기를 구별할 수 없다. 홀의 끝에서 두 추정은 약 0.1 m/s²와 9.81 m/s²가 아니라 0.042 m/s²와 9.875 m/s²다. 합은 맞으므로 위치에는
                        영향이 없다.
                    </p>
                    <p>
                        <strong>Loop closure가 없음.</strong> 과거의 pose는 상태에 들어 있지 않다. 큰 loop에서 생긴 drift는 지도에 남으며, pose graph로 없애야 한다(<PageLink slug="spa"/>).
                    </p>
                </>}
            />

            <h2>{t("Differences from the Published System", "발표된 시스템과의 차이")}</h2>
            <T
                en={<ul>
                    <li><strong>Features.</strong> The paper uses edge and plane features. The code uses planes only. With the sparse rings of the
                        simulated sensor, surfaces seen at a grazing angle produced false edges, and the corridor failed.</li>
                    <li><strong>Planes.</strong> The code fits them to ten map points within 2 m, and one constant <InlineMath math="\sigma"/>{" "}
                        covers all errors of a distance.</li>
                    <li><strong>Integration.</strong> The paper holds an IMU sample constant until the next one. The code uses the mean of two
                        samples and the orientation in the middle of the interval.</li>
                    <li><strong>Reset.</strong> After the update the code expresses the covariance relative to the new estimate (
                        <PageLink slug="error_state_kf"/>). The paper does not mention this step.</li>
                    <li><strong>Start.</strong> The paper keeps the robot at rest for 2 s to estimate gravity and the biases. Here the pose and
                        the velocity at the start are given, and the biases are found during the motion.</li>
                    <li><strong>Map.</strong> The paper appends all features. The code keeps one point per voxel of 0.4 m. Both build
                        a new k-d tree for every sweep.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Feature.</strong> 논문은 edge feature와 plane feature를 쓴다. 코드는 plane feature만 쓴다. 시뮬레이션의 센서는 ring이 성기어서, 비스듬히 보이는 표면에 잘못된 edge가 생겼고 복도에서 실패했다.</li>
                    <li><strong>평면.</strong> 코드에서는 2 m 안의 지도 점 열 개에 평면을 맞추고, 거리에 생기는 모든 오차를 일정한 <InlineMath math="\sigma"/> 하나로 나타낸다.</li>
                    <li><strong>적분.</strong> 논문은 다음 sample이 올 때까지 IMU 값이 일정하다고 본다. 코드는 두 sample의 평균과 구간 가운데의 자세를 쓴다.</li>
                    <li><strong>Reset.</strong> 코드에서는 update 뒤에 covariance를 새 추정을 기준으로 다시 나타낸다(<PageLink slug="error_state_kf"/>). 논문에는 이 단계가 언급되지 않는다.</li>
                    <li><strong>시작.</strong> 논문은 로봇을 2 s 동안 세워 두고 gravity와 bias를 추정한다. 여기서는 시작 pose와 시작 속도가 주어지고, bias는 움직이면서 추정한다.</li>
                    <li><strong>지도.</strong> 논문은 모든 feature를 지도에 더한다. 코드는 0.4 m voxel마다 점을 하나만 남긴다. 둘 다 sweep마다 k-d tree를 새로 만든다.</li>
                </ul>}
            />
            <T
                en={<p>
                    The next system of the same authors, <PageLink slug="fast_lio2"/> (Xu et al., 2022), registers raw points without
                    extracting features and keeps the map in an incremental k-d tree, the ikd-Tree.
                </p>}
                ko={<p>
                    같은 저자들의 다음 시스템인 <PageLink slug="fast_lio2"/>(Xu et al., 2022)는 feature를 뽑지 않고 raw point를 정렬하며, 지도를 incremental k-d tree인 ikd-Tree에 저장한다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Cost.</strong> With <InlineMath math="s"/> IMU samples, <InlineMath math="m"/> features,{" "}
                        <InlineMath math="M"/> map points and state size <InlineMath math="n"/>, the propagation costs{" "}
                        <InlineMath math="O(s n^3)"/>, the k-d tree <InlineMath math="O(M \log M)"/>, and an iteration{" "}
                        <InlineMath math="O(m \log M + m + n^3)"/>. The hall needs 2.8 iterations per sweep and the corridor 3.9. The map
                        of the hall ends with about 4100 points.</li>
                    <li><strong>Value of the iterations.</strong> With one iteration the error in the hall stays at 0.005 m, because the
                        prediction is already accurate to a few millimeters. In the corridor it rises from 0.10 to 0.32 m.</li>
                    <li><strong>Numerical issues.</strong> <InlineMath math="P"/> is singular at the start, which the square-root form
                        permits. Without the IMU the composed rotation is fed back into the next prediction. Its rounding errors
                        would grow exponentially, so it is rebuilt from its logarithm after every sweep.</li>
                    <li><strong>Choice of the parameters.</strong> The planes matter most. With five neighbors instead of ten the noise of
                        the points tilts the normals, and the corridor error rises to 2.1 m. A permitted deviation of 0.1 m instead of
                        0.03 m admits planes fitted across edges, and it rises to 10.4 m. The curvature uses two neighbors on
                        either side. With five, almost no features remain on the floor of the narrow corridor, the pitch is no longer
                        observed, and the filter diverges. <InlineMath math="\sigma"/> between 0.01 and 0.1 m changes the hall
                        error by at most a factor of two.</li>
                </ul>}
                ko={<ul>
                    <li><strong>비용.</strong> IMU sample이 <InlineMath math="s"/>개, feature가 <InlineMath math="m"/>개, 지도의 점이 <InlineMath math="M"/>개이고 상태가{" "}
                        <InlineMath math="n"/>차원일 때 propagation은 <InlineMath math="O(s n^3)"/>, k-d tree는 <InlineMath math="O(M \log M)"/>, iteration 한 번은{" "}
                        <InlineMath math="O(m \log M + m + n^3)"/>이다. sweep마다 홀에서 평균 2.8번, 복도에서 3.9번 iteration한다. 실행이 끝났을 때 홀의 지도에는 점이 4100개쯤 있다.</li>
                    <li><strong>Iteration의 효과.</strong> iteration을 한 번만 해도 홀의 오차는 0.005 m 그대로다. 예측이 이미 몇 mm 안에서 맞기 때문이다. 복도에서는 0.10 m에서 0.32 m로 커진다.</li>
                    <li><strong>수치적인 주의점.</strong> 시작할 때 <InlineMath math="P"/>는 singular하지만 square root를 쓰면 문제가 없다. IMU를 쓰지 않을 때는 합성한 회전이 다음 예측으로 되돌아간다. 이때 반올림 오차가 지수적으로 커지므로 sweep마다
                        로그를 거쳐 회전을 다시 만든다.</li>
                    <li><strong>파라미터 정하기.</strong> 평면에 관한 값이 가장 중요하다. 이웃을 열 개가 아니라 다섯 개로 하면 점의 noise 때문에 normal이 기울어 복도의 오차가 2.1 m로 커진다. 평면에서 벗어나는 정도를 0.03 m가 아니라 0.1 m까지 허용하면 모서리를
                        가로질러 맞춘 평면이 들어와 10.4 m가 된다. curvature는 양쪽 이웃을 두 개씩 보고 구한다. 다섯 개씩 보면 좁은 복도의 바닥에 feature가 거의 남지 않아 pitch를 관측할 수 없고 filter가 발산한다. <InlineMath math="\sigma"/>를 0.01 m와
                        0.1 m 사이에서 바꾸면 홀의 오차는 두 배 안에서 변한다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The filter keeps the state, its covariance and the map, and the IMU samples of the current sweep only. In the
                    pseudocode [+] and [-] stand for <InlineMath math="\boxplus"/> and <InlineMath math="\boxminus"/>.
                </p>}
                ko={<p>
                    filter는 상태와 covariance, 지도, 그리고 지금 sweep의 IMU sample만 보관한다. pseudocode의 [+]와 [-]는 <InlineMath math="\boxplus"/>와 <InlineMath math="\boxminus"/>이다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Every sample advances state and covariance. The last sample of the sweep is kept, since the next interval
                        starts with it.</li>
                    <li>The features are selected on the raw sweep, where the rings are intact. Only these points are compensated.</li>
                    <li>The k-d tree is built once per sweep and the planes are searched in every iteration. The iteration stops when no
                        component of the increment exceeds <InlineMath math="10^{-4}"/>, or after ten iterations.</li>
                    <li>The points enter the map at the corrected pose. The first sweep has no map and skips the update.</li>
                </ol>}
                ko={<ol>
                    <li>sample마다 상태와 covariance를 갱신한다. sweep의 마지막 sample은 다음 구간의 시작이므로 남겨 둔다.</li>
                    <li>ring이 그대로 있는, 보정하지 않은 sweep에서 feature를 고른다. 고른 점만 보정한다.</li>
                    <li>k-d tree는 sweep마다 한 번 만들고, 평면은 iteration마다 다시 찾는다. 증분의 모든 성분이 <InlineMath math="10^{-4}"/> 이하가 되거나 iteration이 열 번에 이르면 멈춘다.</li>
                    <li>보정한 pose로 점을 지도에 넣는다. 첫 sweep에는 지도가 없으므로 update를 건너뛴다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    Both runs, with and without the IMU, are computed in the background in a few seconds and then replayed. The
                    gray points are the sweep after the motion compensation, placed at the estimated pose, and the large blue points the
                    features on planes. The purple points are the map built so far, darker with height, and the gray surfaces the true
                    walls and obstacles. The transparent robot is the estimate and the solid one the truth. Turn the motion
                    compensation off and select the turn at 11.9 s to see the walls bend. At the speed ×4 the LiDAR alone is lost
                    in the turn at 3.0 s. In the corridor the error without the IMU grows along the axis. Points near the ceiling
                    are not drawn.
                </p>}
                ko={<p>
                    IMU를 쓴 실행과 쓰지 않은 실행을 background에서 몇 초 동안 계산한 뒤 재생한다. 회색 점은 motion compensation을 거쳐 추정한 pose에 놓은 sweep이고, 큰 파란 점은 평면 위의 feature다. 보라색 점은 지금까지 만든 지도로 높을수록 진하고, 회색 면은 실제 벽과
                    장애물이다. 비쳐 보이는 로봇이 추정, 불투명한 로봇이 실제다. motion compensation을 끄고 11.9 s의 회전을 보면 벽이 휘어 보인다. 속도 ×4에서 LiDAR만 쓰면 3.0 s의 회전에서 정렬에 실패한다. 복도에서는 IMU가 없을 때 축 방향으로 오차가 커진다. 천장 근처의 점은 그리지 않는다.
                </p>}
            />
            <FastLioDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The module fast_lio contains the order of the stages. The residuals and the filter are in lidar_inertial and are shared
                    with <PageLink slug="fast_lio2"/>. The propagation and the iterated update are those of <PageLink slug="error_state_kf"/>, the backward propagation stands beside the other corrections of{" "}
                    <PageLink slug="motion_distortion"/>, and the features and planes are shared with <PageLink slug="loam"/>.
                </p>}
                ko={<p>
                    fast_lio 모듈에는 단계의 순서가 들어 있다. residual과 filter는 lidar_inertial에 있고 <PageLink slug="fast_lio2"/>와 함께 쓴다. propagation과 iterated update는 <PageLink slug="error_state_kf"/>의 것을 쓴다. backward propagation은{" "}
                    <PageLink slug="motion_distortion"/>의 다른 보정 방법과 같은 모듈에 있고, feature와 평면은 <PageLink slug="loam"/>과 함께 쓴다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/lidar_odometry/fast_lio.py", pyImpl), file("python/slam/core/lidar_inertial.py", pyFilter),
                    file("python/slam/core/error_state.py", pyState),
                    file("python/slam/core/deskew.py", pyDeskew), file("python/slam/core/lidar_features.py", pyFeatures)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/lidar_odometry/fast_lio.hpp", cppHeader), file("cpp/src/lidar_odometry/fast_lio.cpp", cppImpl),
                    file("cpp/src/core/lidar_inertial.cpp", cppFilter),
                    file("cpp/src/core/error_state.cpp", cppState), file("cpp/src/core/deskew.cpp", cppDeskew),
                    file("cpp/src/core/lidar_features.cpp", cppFeatures)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    W. Xu, F. Zhang,{" "}
                    <a href="https://doi.org/10.1109/LRA.2021.3064227" target="_blank" rel="noopener noreferrer"><em>FAST-LIO: A Fast,
                    Robust LiDAR-Inertial Odometry Package by Tightly-Coupled Iterated Kalman Filter</em></a>, IEEE Robotics and
                    Automation Letters 6(2):3317–3324, 2021 — {t("the filter, the backward propagation and the gain", "filter, backward propagation, gain")}.
                </li>
                <li>
                    W. Xu, Y. Cai, D. He, J. Lin, F. Zhang,{" "}
                    <a href="https://doi.org/10.1109/TRO.2022.3141876" target="_blank" rel="noopener noreferrer"><em>FAST-LIO2: Fast
                    Direct LiDAR-Inertial Odometry</em></a>, IEEE Transactions on Robotics 38(4):2053–2073, 2022 — {t("raw points and the ikd-Tree", "raw point와 ikd-Tree")}.
                </li>
                <li>
                    B. M. Bell, F. W. Cathey,{" "}
                    <a href="https://doi.org/10.1109/9.250476" target="_blank" rel="noopener noreferrer"><em>The Iterated Kalman Filter
                    Update as a Gauss-Newton Method</em></a>, IEEE Transactions on Automatic Control 38(2):294–297, 1993 — {t("the iterated update as an optimization", "최적화로 본 iterated update")}.
                </li>
            </ol>
        </>
    )
}

export default FastLioPage
