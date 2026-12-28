import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import PreintegrationDemo from "../../../components/panels/inertial/PreintegrationDemo";
import pyCore from "../../../../../python/slam/core/preintegration.py?raw";
import pyModule from "../../../../../python/slam/inertial/imu_preintegration.py?raw";
import cppCore from "../../../../../cpp/src/core/preintegration.cpp?raw";
import cppModule from "../../../../../cpp/src/inertial/imu_preintegration.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `# once per interval, with the bias estimate b0
dR, dp, dv = I, 0, 0
S = 0 (15 x 15),  B = [0; I] (15 x 6)
for each pair of successive samples:
    w, f = mean reading - b0                       # 1
    F, Q = transition matrix and noise at dR
    S = F S F^T + Q                                # 2
    B = F B
    dR, dp, dv = strapdown step without gravity    # 3

# in every iteration of the optimizer
c = B (b_i - b0)                                   # 4
r = difference between the states and (dR Exp(c_theta), dp + c_p, dv + c_v)
add r, its Jacobians and S^-1 to the problem       # 5`

const PreintegrationPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    An optimizer that estimates a whole trajectory changes its states in every iteration. An IMU delivers
                    hundreds of samples between two of these states, and integrating them again after every change is
                    expensive. Preintegration condenses the samples into one relative measurement that does not depend on
                    the states. This page proves this independence, derives the covariance and the bias Jacobians of the
                    measurement, and forms the factor for a <PageLink slug="nonlinear_least_squares"/> problem. The
                    integration step comes from <PageLink slug="imu_model"/>, the transition matrix from{" "}
                    <PageLink slug="error_state_kf"/>.
                </p>}
                ko={<p>
                    trajectory 전체를 추정하는 optimizer는 iteration마다 상태를 바꾼다. 이웃한 두 상태 사이에는 IMU sample이 수백 개 있어서, 상태가 바뀔 때마다 다시 적분하면
                    계산이 많아진다. preintegration은 이 sample들을 상태와 무관한 상대 측정 하나로 줄인다. 이 페이지에서는 상태와 무관하다는 것을 증명하고, 이 측정의 covariance와 bias
                    Jacobian을 유도한 다음 <PageLink slug="nonlinear_least_squares"/> 문제에 넣을 factor를 만든다. 적분 스텝은{" "}
                    <PageLink slug="imu_model"/>에서, transition matrix는 <PageLink slug="error_state_kf"/>에서 유도했다.
                </p>}
            />

            <h2>{t("Samples Between Two Keyframes", "두 keyframe 사이의 sample")}</h2>
            <T
                en={<p>
                    A smoother keeps the states of selected times only, the <strong>keyframes</strong>. Integrating the
                    IMU from keyframe <InlineMath math="i"/> to keyframe <InlineMath math="j"/> predicts the later state:
                </p>}
                ko={<p>
                    smoother는 고른 시각의 상태만 남기며, 이런 시각을 <strong>keyframe</strong>이라고 한다. keyframe <InlineMath math="i"/>에서{" "}
                    <InlineMath math="j"/>까지 IMU를 적분하면 뒤의 상태를 예측할 수 있다.
                </p>}
            />
            <BlockMath math="\begin{aligned} R_j &= R_i \prod_{k=i}^{j-1} \operatorname{Exp}(\bar\omega_k\,\Delta t_k), \\ v_j &= v_i + g\,\Delta t_{ij} + \sum_{k=i}^{j-1} R_{k+\frac12}\,\bar f_k\,\Delta t_k, \\ p_j &= p_i + \sum_{k=i}^{j-1} \Bigl(v_k\,\Delta t_k + \tfrac12\bigl(R_{k+\frac12}\,\bar f_k + g\bigr)\Delta t_k^2\Bigr) \end{aligned}"/>
            <Terms items={[
                ["R_i,\\ p_i,\\ v_i", t("new term: orientation, position and velocity at keyframe i, in the world", "새로 추가된 항. keyframe i에서의 자세, 위치, 속도. world를 기준으로 한다")],
                ["k", t("new term: index of the samples between the two keyframes", "새로 추가된 항. 두 keyframe 사이에 있는 sample의 번호")],
                ["\\bar\\omega_k,\\ \\bar f_k", t("new term: mean angular rate and mean specific force between samples k and k + 1, without the biases", "새로 추가된 항. sample k와 k + 1 사이의 평균 각속도와 평균 specific force. bias를 뺀 값이다")],
                ["R_{k+\\frac12}", t("new term: orientation in the middle of this interval", "새로 추가된 항. 이 구간 가운데의 자세")],
                ["\\Delta t_k,\\ \\Delta t_{ij}", t("new term: time between two samples and between the two keyframes", "새로 추가된 항. 두 sample 사이의 시간과 두 keyframe 사이의 시간")],
                ["g", t("new term: gravity in world axes", "새로 추가된 항. world 좌표의 중력가속도")],
            ]}/>
            <T
                en={<p>
                    Every term of the sums contains an orientation <InlineMath math="R_{k+\frac12}"/> and therefore the
                    start orientation <InlineMath math="R_i"/>. If the optimizer turns <InlineMath math="R_i"/> by one
                    degree, all sums change. With 200 samples per second and one keyframe per second, ten iterations over
                    100 keyframes would mean 200 000 integration steps.
                </p>}
                ko={<p>
                    합의 모든 항에 자세 <InlineMath math="R_{k+\frac12}"/>가 있고, 따라서 시작 자세 <InlineMath math="R_i"/>도 들어 있다. optimizer가{" "}
                    <InlineMath math="R_i"/>를 1°만 돌려도 합 전체가 바뀐다. sample이 1초에 200개이고 keyframe이 1초에 하나일 때, keyframe 100개로 iteration을 열 번 하면
                    적분 스텝이 20만 번 필요하다.
                </p>}
            />

            <h2>{t("Relative Increments", "Relative increment")}</h2>
            <T
                en={<p>
                    Lupton and Sukkarieh (2012) move the start state and gravity to the other side of the equations.
                    Forster et al. (2017) give this step its form on the rotation group. The{" "}
                    <strong>relative increments</strong> are
                </p>}
                ko={<p>
                    Lupton과 Sukkarieh(2012)는 시작 상태와 중력을 식의 반대쪽으로 옮겼고, Forster et al.(2017)은 이를 회전군 위에서 정리했다.{" "}
                    <strong>relative increment</strong>는 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \Delta R_{ij} &= R_i^\top R_j, \\ \Delta v_{ij} &= R_i^\top\bigl(v_j - v_i - g\,\Delta t_{ij}\bigr), \\ \Delta p_{ij} &= R_i^\top\bigl(p_j - p_i - v_i\,\Delta t_{ij} - \tfrac12 g\,\Delta t_{ij}^2\bigr) \end{aligned}"/>
            <Terms items={[
                ["\\Delta R_{ij}", t("new term: rotation from keyframe j to keyframe i", "새로 추가된 항. keyframe j의 좌표를 keyframe i의 좌표로 옮기는 회전")],
                ["\\Delta v_{ij},\\ \\Delta p_{ij}", t("new term: velocity and position increments in the axes of keyframe i. They are not the physical change of velocity and position, because gravity and the start velocity are removed", "새로 추가된 항. keyframe i의 좌표로 나타낸 속도와 위치의 increment. 중력과 시작 속도를 뺐으므로 실제 속도와 위치의 변화량은 아니다")],
                ["R,\\ p,\\ v", t("orientation, position and velocity at the keyframe in the index", "첨자에 적은 keyframe에서의 자세, 위치, 속도")],
                ["\\Delta t_{ij}", t("time between the two keyframes", "두 keyframe 사이의 시간")],
                ["g", t("gravity in world axes", "world 좌표의 중력가속도")],
            ]}/>
            <T
                en={<p>
                    <strong>Theorem.</strong> The increments depend only on the samples and the biases. They do not depend on{" "}
                    <InlineMath math="R_i"/>, <InlineMath math="p_i"/>, <InlineMath math="v_i"/> or{" "}
                    <InlineMath math="g"/>. They are the result of the strapdown integration that starts at{" "}
                    <InlineMath math="(I, 0, 0)"/> with gravity set to zero.
                </p>}
                ko={<p>
                    <strong>정리.</strong> increment는 sample과 bias에만 의존하며 <InlineMath math="R_i"/>, <InlineMath math="p_i"/>,{" "}
                    <InlineMath math="v_i"/>, <InlineMath math="g"/>와는 무관하다. 또한 중력을 0으로 두고 <InlineMath math="(I, 0, 0)"/>에서 시작한 strapdown
                    integration의 결과와 같다.
                </p>}
            />
            <Proof title={t("The increments do not depend on the start state", "Increment는 시작 상태와 무관하다")}>
                <T
                    en={<p>
                        The proof is an induction over the samples. The definitions give{" "}
                        <InlineMath math="(\Delta R, \Delta p, \Delta v)_{ii} = (I, 0, 0)"/>. Assume that the increments up to
                        sample <InlineMath math="k"/> depend only on the samples and the biases. Let{" "}
                        <InlineMath math="s"/> be the time from keyframe <InlineMath math="i"/> to sample{" "}
                        <InlineMath math="k"/> and <InlineMath math="E_k = \operatorname{Exp}(\tfrac12\bar\omega_k\Delta t_k)"/>.
                    </p>}
                    ko={<p>
                        sample에 대한 귀납법으로 증명한다. 정의에 따라 <InlineMath math="(\Delta R, \Delta p, \Delta v)_{ii} = (I, 0, 0)"/>이다. sample{" "}
                        <InlineMath math="k"/>까지의 increment가 sample과 bias에만 의존한다고 가정한다. keyframe <InlineMath math="i"/>에서 sample{" "}
                        <InlineMath math="k"/>까지의 시간을 <InlineMath math="s"/>라 하고 <InlineMath math="E_k = \operatorname{Exp}(\tfrac12\bar\omega_k\Delta t_k)"/>로
                        둔다.
                    </p>}
                />
                <T en={<p>Rotation: insert the integration step into the definition.</p>} ko={<p>회전: 적분 스텝을 정의에 넣는다.</p>}/>
                <BlockMath math="\Delta R_{i,k+1} = R_i^\top R_k \operatorname{Exp}(\bar\omega_k\Delta t_k) = \Delta R_{ik}\operatorname{Exp}(\bar\omega_k\Delta t_k)"/>
                <T en={<p>Velocity: gravity cancels, because the definition subtracts it for the longer time.</p>}
                   ko={<p>속도: 정의에서 늘어난 시간만큼 중력을 더 빼므로 중력이 상쇄된다.</p>}/>
                <BlockMath math="\begin{aligned} \Delta v_{i,k+1} &= R_i^\top\bigl(v_k + (R_k E_k \bar f_k + g)\Delta t_k - v_i - g(s + \Delta t_k)\bigr) \\ &= \Delta v_{ik} + \Delta R_{ik} E_k \bar f_k\,\Delta t_k \end{aligned}"/>
                <T
                    en={<p>
                        Position: use <InlineMath math="v_k = v_i + g s + R_i \Delta v_{ik}"/>, which is the definition of the
                        velocity increment.
                    </p>}
                    ko={<p>
                        위치: 속도 increment의 정의에서 얻는 <InlineMath math="v_k = v_i + g s + R_i \Delta v_{ik}"/>를 쓴다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \Delta p_{i,k+1} &= R_i^\top\bigl(p_k + v_k\Delta t_k + \tfrac12(R_k E_k\bar f_k + g)\Delta t_k^2 \\ &\qquad\quad - p_i - v_i(s + \Delta t_k) - \tfrac12 g (s + \Delta t_k)^2\bigr) \\ &= \Delta p_{ik} + \Delta v_{ik}\,\Delta t_k + \tfrac12\Delta R_{ik}E_k\bar f_k\,\Delta t_k^2 \end{aligned}"/>
                <T
                    en={<p>
                        The terms with <InlineMath math="v_i"/> cancel, and so do those with <InlineMath math="g"/>, since{" "}
                        <InlineMath math="s\Delta t_k + \tfrac12\Delta t_k^2 + \tfrac12 s^2 = \tfrac12(s + \Delta t_k)^2"/>. The
                        right sides contain only earlier increments and the sample <InlineMath math="k"/>. They are the
                        strapdown step with <InlineMath math="g = 0"/>. ∎
                    </p>}
                    ko={<p>
                        <InlineMath math="v_i"/>가 든 항은 상쇄된다. <InlineMath math="g"/>가 든 항도{" "}
                        <InlineMath math="s\Delta t_k + \tfrac12\Delta t_k^2 + \tfrac12 s^2 = \tfrac12(s + \Delta t_k)^2"/>이므로 상쇄된다. 우변에는 앞에서 구한
                        increment와 sample <InlineMath math="k"/>만 남고, 이는 <InlineMath math="g = 0"/>인 strapdown 스텝과 같다. ∎
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    The independence is exact for the discrete integration, not only in the limit of short intervals. The
                    position at keyframe <InlineMath math="j"/> follows from any start state by one rotation and a few
                    additions.
                </p>}
                ko={<p>
                    이 성질은 간격이 짧을 때의 근사가 아니라 이산 적분에서도 정확히 성립한다. 어떤 시작 상태에서든 회전 한 번과 덧셈 몇 번으로 keyframe{" "}
                    <InlineMath math="j"/>의 상태를 구할 수 있다.
                </p>}
            />

            <h2>{t("Covariance of the Increments", "Increment의 covariance")}</h2>
            <T
                en={<p>
                    The noise of the samples makes the increments uncertain. Their error is defined as for the filter: a
                    rotation vector on the right of <InlineMath math="\Delta R"/> and differences for the rest. Since the
                    increments obey the strapdown equations, their error obeys the same transition, with{" "}
                    <InlineMath math="\Delta R_{ik}"/> in place of the orientation:
                </p>}
                ko={<p>
                    sample의 noise 때문에 increment에도 불확실성이 있다. 오차는 filter에서와 같이 정의한다. 회전은 <InlineMath math="\Delta R"/>의 오른쪽에 곱하는 rotation
                    vector로, 나머지는 차이로 나타낸다. increment가 strapdown 방정식을 따르므로 오차도 같은 transition을 따르고, 자세 자리에{" "}
                    <InlineMath math="\Delta R_{ik}"/>가 들어간다.
                </p>}
            />
            <BlockMath math="\eta = (\delta\theta, \delta p, \delta v, \delta b_g, \delta b_a), \qquad \Sigma_{i,k+1} = F_k\,\Sigma_{ik}\,F_k^\top + Q_k, \qquad \Sigma_{ii} = 0"/>
            <Terms items={[
                ["\\eta", t("new term: error of the increments and of the biases, 15 components", "새로 추가된 항. increment와 bias의 오차. 15차원이다")],
                ["\\Sigma_{ik}", t("new term: covariance of this error at sample k", "새로 추가된 항. sample k에서 이 오차의 covariance")],
                ["F_k", <T en={<>new term: 15 × 15 transition matrix of one strapdown step, evaluated at <InlineMath math="\Delta R_{ik}"/></>} ko={<>새로 추가된 항. strapdown 스텝 하나의 15 × 15 transition matrix. <InlineMath math="\Delta R_{ik}"/>에서 계산한다</>}/>],
                ["Q_k", t("new term: covariance added by the sensor noise and the bias random walks in one step", "새로 추가된 항. 한 스텝에서 센서의 noise와 bias random walk가 더하는 covariance")],
            ]}/>
            <T
                en={<p>
                    For a walking interval of 1 s (room03_imu_walk from 5 s, 200 intervals) the standard deviations per axis
                    are 0.0020 rad, 0.012 m and 0.023 m/s. They depend on the samples and not on the state estimate, so the
                    covariance is computed once.
                </p>}
                ko={<p>
                    걷는 로봇의 1초 구간(room03_imu_walk의 5초부터, sample 간격 200개)에서 축마다 표준편차는 0.0020 rad, 0.012 m, 0.023 m/s다. 이 값은 상태의 추정이 아니라
                    sample에만 의존하므로 covariance도 한 번만 계산하면 된다.
                </p>}
            />

            <h2>{t("Bias Jacobians", "Bias Jacobian")}</h2>
            <T
                en={<p>
                    The increments do depend on the biases, and the optimizer changes these as well. Lupton and Sukkarieh
                    keep the increments of a fixed bias <InlineMath math="b^0"/> and correct them to first order. The needed
                    derivatives follow from the transition matrix. A constant change of the bias is an error that starts
                    in the bias components and is carried along by <InlineMath math="F_k"/>:
                </p>}
                ko={<p>
                    increment는 bias에는 의존하는데, optimizer는 bias도 바꾼다. Lupton과 Sukkarieh는 고정한 bias <InlineMath math="b^0"/>에서 구한 increment를 두고
                    1차 항으로 보정한다. 여기에 필요한 미분은 transition matrix에서 나온다. bias의 일정한 변화는 bias 성분에서 시작해 <InlineMath math="F_k"/>를 거쳐 전달되는
                    오차와 같기 때문이다.
                </p>}
            />
            <BlockMath math="\begin{gathered} B_{i,k+1} = F_k\,B_{ik}, \qquad B_{ii} = \begin{bmatrix} 0_{9\times 6} \\ I_6 \end{bmatrix}, \qquad c = B_{ij}\,(b_i - b^0), \\[4pt] \Delta\hat R(b_i) = \Delta R\operatorname{Exp}(c_\theta), \qquad \Delta\hat p(b_i) = \Delta p + c_p, \qquad \Delta\hat v(b_i) = \Delta v + c_v \end{gathered}"/>
            <Terms items={[
                ["B_{ik}", t("new term: 15 × 6 derivative of the error with respect to the two biases, at sample k", "새로 추가된 항. sample k에서 오차를 두 bias로 미분한 15 × 6 행렬")],
                ["F_k", t("transition matrix of the step", "스텝의 transition matrix")],
                ["b^0", t("new term: bias used during the integration", "새로 추가된 항. 적분할 때 쓴 bias")],
                ["b_i", t("new term: current estimate of the bias at keyframe i", "새로 추가된 항. keyframe i에서의 bias의 현재 추정값")],
                ["c = (c_\\theta, c_p, c_v)", t("new term: first-order change of the increments, the first nine components", "새로 추가된 항. increment의 1차 변화량. 앞의 아홉 성분이다")],
                ["\\Delta R,\\ \\Delta p,\\ \\Delta v", <T en={<>increments computed with <InlineMath math="b^0"/></>} ko={<><InlineMath math="b^0"/>으로 계산한 increment</>}/>],
                ["\\Delta\\hat R,\\ \\Delta\\hat p,\\ \\Delta\\hat v", t("new term: corrected increments", "새로 추가된 항. 보정한 increment")],
            ]}/>
            <T
                en={<p>
                    The accelerometer bias enters the velocity and the position linearly, so its correction is exact. The
                    gyroscope bias enters through products of rotations, and the correction leaves an error proportional to
                    the square of the change.
                </p>}
                ko={<p>
                    accelerometer bias는 속도와 위치에 linear하게 들어가므로 보정이 정확하다. gyroscope bias는 회전의 곱을 거쳐 들어가므로 보정한 뒤에도 변화량의 제곱에 비례하는 오차가
                    남는다.
                </p>}
            />

            <h2>{t("The Preintegrated IMU Factor", "Preintegrated IMU factor")}</h2>
            <T
                en={<p>
                    The factor compares the increments computed from two estimated states with the corrected ones from the
                    IMU. Its residual has 15 components:
                </p>}
                ko={<p>
                    factor는 추정한 두 상태에서 계산한 increment를, IMU에서 구해 보정한 increment와 비교한다. residual은 15차원이다.
                </p>}
            />
            <BlockMath math="\begin{aligned} r_\theta &= \operatorname{Log}\bigl(\Delta\hat R(b_i)^\top R_i^\top R_j\bigr), \\ r_p &= R_i^\top\bigl(p_j - p_i - v_i\Delta t - \tfrac12 g\Delta t^2\bigr) - \Delta\hat p(b_i), \\ r_v &= R_i^\top\bigl(v_j - v_i - g\Delta t\bigr) - \Delta\hat v(b_i), \\ r_b &= b_j - b_i, \qquad\qquad \text{cost} = \tfrac12\,r^\top \Sigma_{ij}^{-1}\,r \end{aligned}"/>
            <Terms items={[
                ["r = (r_\\theta, r_p, r_v, r_b)", t("new term: residual of the factor", "새로 추가된 항. factor의 residual")],
                ["R_i, p_i, v_i, b_i", t("estimated state at keyframe i, with both biases in b", "keyframe i의 상태 추정값. b에는 두 bias가 모두 들어 있다")],
                ["R_j, p_j, v_j, b_j", t("estimated state at keyframe j", "keyframe j의 상태 추정값")],
                ["\\Delta\\hat R,\\ \\Delta\\hat p,\\ \\Delta\\hat v", t("increments of the IMU, corrected for the current bias", "현재 bias에 맞게 보정한 IMU의 increment")],
                ["\\Delta t,\\ g", t("time between the keyframes, gravity in world axes", "keyframe 사이의 시간, world 좌표의 중력가속도")],
                ["\\Sigma_{ij}", t("covariance of the preintegration", "preintegration에서 구한 covariance")],
            ]}/>
            <T
                en={<p>
                    The Jacobians follow from the rules of the <PageLink slug="lie_groups"/> page. The orientation errors
                    are multiplied from the right, and <InlineMath math="r_\theta"/>, <InlineMath math="r_p"/> and{" "}
                    <InlineMath math="r_v"/> change by
                </p>}
                ko={<p>
                    Jacobian은 <PageLink slug="lie_groups"/> 페이지의 규칙으로 구한다. 자세의 오차는 오른쪽에 곱한다. <InlineMath math="r_\theta"/>,{" "}
                    <InlineMath math="r_p"/>, <InlineMath math="r_v"/>의 변화는 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \delta r_\theta &= J_r^{-1}(r_\theta)\bigl(\delta\theta_j - R_j^\top R_i\,\delta\theta_i\bigr) \\ &\quad - J_r^{-1}(r_\theta)\operatorname{Exp}(r_\theta)^\top J_r(c_\theta)\,B_\theta\,\delta b_i, \\ \delta r_p &= [a_p]_\times\delta\theta_i + R_i^\top(\delta p_j - \delta p_i - \Delta t\,\delta v_i) - B_p\,\delta b_i, \\ \delta r_v &= [a_v]_\times\delta\theta_i + R_i^\top(\delta v_j - \delta v_i) - B_v\,\delta b_i \end{aligned}"/>
            <Terms items={[
                ["\\delta\\theta,\\ \\delta p,\\ \\delta v,\\ \\delta b", t("new term: errors of the estimated states at the keyframe in the index", "새로 추가된 항. 첨자에 적은 keyframe에서 상태 추정값의 오차")],
                ["J_r", t("new term: right Jacobian of rotations", "새로 추가된 항. 회전의 right Jacobian")],
                ["c_\\theta", t("new term: rotation part of the bias correction", "새로 추가된 항. bias 보정량의 회전 성분")],
                ["B_\\theta,\\ B_p,\\ B_v", t("new term: rows of the bias Jacobian for rotation, position and velocity", "새로 추가된 항. bias Jacobian에서 회전, 위치, 속도에 해당하는 행")],
                ["a_p,\\ a_v", <T en={<>new term: first terms of <InlineMath math="r_p"/> and <InlineMath math="r_v"/>, the increments computed from the states</>} ko={<>새로 추가된 항. <InlineMath math="r_p"/>와 <InlineMath math="r_v"/>의 첫 항. 상태에서 계산한 increment다</>}/>],
                ["R_i,\\ R_j,\\ \\Delta t", t("orientations of the keyframes, time between them", "두 keyframe의 자세와 그 사이의 시간")],
            ]}/>
            <Proof title={t("Derivation of the rotation row", "회전 행의 유도")}>
                <T
                    en={<p>
                        Let <InlineMath math="X = \Delta\hat R^\top R_i^\top R_j = \operatorname{Exp}(r_\theta)"/>. Perturbing the
                        two orientations and moving the first perturbation to the right by the adjoint gives
                    </p>}
                    ko={<p>
                        <InlineMath math="X = \Delta\hat R^\top R_i^\top R_j = \operatorname{Exp}(r_\theta)"/>로 둔다. 두 자세에 작은 오차를 넣고, 앞의 오차를 adjoint로
                        오른쪽 끝까지 옮긴다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} &\Delta\hat R^\top \operatorname{Exp}(-\delta\theta_i) R_i^\top R_j \operatorname{Exp}(\delta\theta_j) \\ &\quad= X \operatorname{Exp}\bigl(-R_j^\top R_i\,\delta\theta_i\bigr)\operatorname{Exp}(\delta\theta_j) \end{aligned}"/>
                <T
                    en={<p>
                        A change of the bias changes the correction to <InlineMath math="c_\theta + B_\theta\delta b_i"/>, hence{" "}
                        <InlineMath math="\Delta\hat R"/> to{" "}
                        <InlineMath math="\Delta\hat R\operatorname{Exp}(J_r(c_\theta)B_\theta\delta b_i)"/>. Its transpose stands on
                        the left of <InlineMath math="X"/>:
                    </p>}
                    ko={<p>
                        bias가 바뀌면 보정량은 <InlineMath math="c_\theta + B_\theta\delta b_i"/>가 되고 <InlineMath math="\Delta\hat R"/>은{" "}
                        <InlineMath math="\Delta\hat R\operatorname{Exp}(J_r(c_\theta)B_\theta\delta b_i)"/>가 된다. 이 행렬의 transpose가{" "}
                        <InlineMath math="X"/>의 왼쪽에 온다.
                    </p>}
                />
                <BlockMath math="\operatorname{Exp}(-J_r(c_\theta)B_\theta\delta b_i)\,X = X\operatorname{Exp}\bigl(-X^\top J_r(c_\theta)B_\theta\,\delta b_i\bigr)"/>
                <T
                    en={<p>
                        Finally <InlineMath math="\operatorname{Log}(X\operatorname{Exp}(\epsilon)) \approx r_\theta + J_r^{-1}(r_\theta)\epsilon"/>{" "}
                        turns each small rotation into a change of the residual. ∎
                    </p>}
                    ko={<p>
                        끝으로 <InlineMath math="\operatorname{Log}(X\operatorname{Exp}(\epsilon)) \approx r_\theta + J_r^{-1}(r_\theta)\epsilon"/>을 쓰면 각각의 작은
                        회전이 residual의 변화로 바뀐다. ∎
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    All Jacobians were compared with central differences at a state with a nonzero residual and a changed
                    bias, and agree to <InlineMath math="10^{-8}"/>.
                </p>}
                ko={<p>
                    residual이 0이 아니고 bias도 바뀐 상태에서 모든 Jacobian을 central difference와 비교했으며, 차이는 <InlineMath math="10^{-8}"/> 이내다.
                </p>}
            />

            <h2>{t("An Interval Computed by Hand", "손으로 계산하는 한 구간")}</h2>
            <T
                en={<p>
                    A robot does not turn and accelerates forward at 1 m/s² for <InlineMath math="T = 1"/> s. The IMU reads{" "}
                    <InlineMath math="\omega = 0"/> and <InlineMath math="f = (1, 0, 9.81)"/>, and the bias{" "}
                    <InlineMath math="b^0"/> is zero. The integrals of constants give
                </p>}
                ko={<p>
                    로봇이 회전하지 않고 <InlineMath math="T = 1"/>초 동안 앞으로 1 m/s²로 가속한다. IMU의 측정값은 <InlineMath math="\omega = 0"/>,{" "}
                    <InlineMath math="f = (1, 0, 9.81)"/>이고 <InlineMath math="b^0"/>은 0이다. 상수를 적분하면 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \Delta R = I, \qquad \Delta v = fT = (1, 0, 9.81), \qquad \Delta p = \tfrac12 fT^2 = (0.5, 0, 4.905), \\[4pt] B_{\theta g} = -T I, \qquad B_{va} = -T I, \qquad B_{pa} = -\tfrac12T^2 I, \\[4pt] B_{vg} = \tfrac12T^2[f]_\times, \qquad B_{pg} = \tfrac16T^3[f]_\times \end{gathered}"/>
            <Terms items={[
                ["\\Delta R,\\ \\Delta v,\\ \\Delta p", t("increments", "increment")],
                ["f,\\ T", t("new term: specific force and length of the interval", "새로 추가된 항. specific force와 구간의 길이")],
                ["B_{xg},\\ B_{xa}", t("new term: blocks of the bias Jacobian: derivative of part x (rotation θ, velocity v, position p) with respect to the gyroscope bias g or the accelerometer bias a", "새로 추가된 항. bias Jacobian의 블록. 성분 x(회전 θ, 속도 v, 위치 p)를 gyroscope bias g 또는 accelerometer bias a로 미분한 값이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        Suppose the optimizer changes the gyroscope bias to <InlineMath math="(0, 0.01, 0)"/> rad/s. The
                        correction of the position is{" "}
                        <InlineMath math="\tfrac16 f \times (0, 0.01, 0) = (-0.01635, 0, 0.001667)"/> m.
                    </p>
                    <table>
                        <thead><tr><th>Position increment</th><th><InlineMath math="x"/> (m)</th><th><InlineMath math="z"/> (m)</th><th>Error</th></tr></thead>
                        <tbody>
                            <tr><td>no correction</td><td>0.500000</td><td>4.905000</td><td>16.4 mm</td></tr>
                            <tr><td>first-order correction</td><td>0.483650</td><td>4.906667</td><td>0.041 mm</td></tr>
                            <tr><td>integrated again</td><td>0.483646</td><td>4.906626</td><td></td></tr>
                        </tbody>
                    </table>
                    <p>
                        The remaining error is the second-order term of the expansion,{" "}
                        <InlineMath math="g\,\delta b^2\,T^4/24 = 0.041"/> mm.
                    </p>
                </>}
                ko={<>
                    <p>
                        optimizer가 gyroscope bias를 <InlineMath math="(0, 0.01, 0)"/> rad/s로 바꾸었다고 하자. 위치의 보정량은{" "}
                        <InlineMath math="\tfrac16 f \times (0, 0.01, 0) = (-0.01635, 0, 0.001667)"/> m다.
                    </p>
                    <table>
                        <thead><tr><th>위치 increment</th><th><InlineMath math="x"/> (m)</th><th><InlineMath math="z"/> (m)</th><th>오차</th></tr></thead>
                        <tbody>
                            <tr><td>보정하지 않음</td><td>0.500000</td><td>4.905000</td><td>16.4 mm</td></tr>
                            <tr><td>first-order 보정</td><td>0.483650</td><td>4.906667</td><td>0.041 mm</td></tr>
                            <tr><td>다시 적분</td><td>0.483646</td><td>4.906626</td><td></td></tr>
                        </tbody>
                    </table>
                    <p>
                        남은 오차는 전개식의 2차 항 <InlineMath math="g\,\delta b^2\,T^4/24 = 0.041"/> mm와 같다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Cost.</strong> The integration of <InlineMath math="n"/> samples costs{" "}
                        <InlineMath math="O(n)"/> and runs once per interval. In each iteration the correction is a 9 × 6
                        matrix times a vector, whatever <InlineMath math="n"/> is. For 200 intervals the Python code needs
                        29 ms for the integration and 6.4 µs for the correction.</li>
                    <li><strong>State at a keyframe.</strong> It has 15 dimensions instead of 6, because the factor couples
                        the pose with the velocity and the biases.</li>
                    <li><strong>What one factor determines.</strong> The factor alone fixes the later state relative to the
                        earlier one. A pose measurement at each keyframe, from a camera or a LiDAR, makes velocities and
                        biases observable.</li>
                    <li><strong>Recovering the biases.</strong> In a test with 11 keyframes 0.5 s apart and poses measured with
                        5 mm and 2 mrad noise, the smoother started with zero biases and converged in 3 Gauss-Newton steps.
                        The true last gyroscope bias (0.0099, −0.0078, 0.0049) rad/s was estimated as (0.0103, −0.0072,
                        0.0032).</li>
                    <li><strong>Batches and windows.</strong> The factor is used in a full smoother and in a{" "}
                        <PageLink slug="sliding_window"/> estimator without change.</li>
                </ul>}
                ko={<ul>
                    <li><strong>계산량.</strong> sample <InlineMath math="n"/>개의 적분은 <InlineMath math="O(n)"/>이고 구간마다 한 번만 한다. iteration마다 하는 보정은{" "}
                        <InlineMath math="n"/>과 상관없이 9 × 6 행렬과 벡터의 곱이다. sample 간격이 200개일 때 Python 코드에서 적분은 29 ms, 보정은 6.4 µs 걸린다.</li>
                    <li><strong>Keyframe의 상태.</strong> factor가 pose를 속도, bias와 잇기 때문에 상태는 6차원이 아니라 15차원이다.</li>
                    <li><strong>Factor 하나가 정하는 것.</strong> 이 factor만으로는 앞 상태를 기준으로 한 뒤 상태만 정해진다. keyframe마다 카메라나 LiDAR로 pose를 측정하면 속도와 bias도 관측할
                        수 있다.</li>
                    <li><strong>Bias의 추정.</strong> 0.5초 간격의 keyframe 11개에서 pose를 5 mm, 2 mrad의 noise로 측정한 시험에서, smoother는 bias를 0으로 두고 시작해
                        Gauss-Newton 스텝 3번 만에 수렴했다. 마지막 gyroscope bias의 참값 (0.0099, −0.0078, 0.0049) rad/s를 (0.0103, −0.0072, 0.0032)로
                        추정했다.</li>
                    <li><strong>Batch와 window.</strong> 이 factor는 trajectory 전체를 푸는 smoother에도, <PageLink slug="sliding_window"/> 방식에도 그대로 쓴다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The first loop runs when a new keyframe is created and stores the increments, the bias Jacobian and the
                    covariance. The second part runs in every iteration of the optimizer and does not touch the samples.
                </p>}
                ko={<p>
                    첫 반복문은 새 keyframe을 만들 때 실행하며 increment, bias Jacobian, covariance를 저장한다. 둘째 부분은 optimizer의 iteration마다 실행하고 sample을 다시
                    읽지 않는다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Subtract the best bias estimate available when the interval begins. The correction is then small.</li>
                    <li>Propagate the covariance and the bias Jacobian with the matrix evaluated before the step.</li>
                    <li>Integrate from the identity without gravity. Both keyframes need a sample at exactly their time,
                        otherwise the interval has the wrong length.</li>
                    <li>Correct the increments for the current bias. If the bias has moved too far from{" "}
                        <InlineMath math="b^0"/>, integrate again.</li>
                    <li>Weight the residual with the inverse covariance. It exists only if the bias random walks have a
                        nonzero density.</li>
                </ol>}
                ko={<ol>
                    <li>구간을 시작할 때 알고 있는 가장 좋은 bias 추정값을 뺀다. 그래야 나중의 보정량이 작다.</li>
                    <li>스텝 전의 값으로 계산한 행렬로 covariance와 bias Jacobian을 propagation한다.</li>
                    <li>중력 없이 단위행렬에서 시작해 적분한다. 두 keyframe의 시각에 정확히 맞는 sample이 있어야 한다. 그렇지 않으면 구간의 길이가 틀린다.</li>
                    <li>현재 bias에 맞게 increment를 보정한다. bias가 <InlineMath math="b^0"/>에서 너무 멀어졌으면 다시 적분한다.</li>
                    <li>covariance의 역행렬을 residual의 weight로 쓴다. 두 bias random walk의 density가 0이 아니어야 역행렬이 존재한다.</li>
                </ol>}
            />

            <h2>{t("Limits of the First-Order Correction", "First-order 보정의 한계")}</h2>
            <T
                en={<>
                    <p>
                        The table shows the error of the position increment for the 1 s walking interval when the gyroscope
                        bias changes by the same amount on every axis. The reference is a new integration.
                    </p>
                    <table>
                        <thead><tr><th>Change per axis</th><th>No correction</th><th>First-order correction</th></tr></thead>
                        <tbody>
                            <tr><td>0.001 rad/s</td><td>2.4 mm</td><td>0.001 mm</td></tr>
                            <tr><td>0.01 rad/s</td><td>24 mm</td><td>0.10 mm</td></tr>
                            <tr><td>0.05 rad/s</td><td>120 mm</td><td>2.6 mm</td></tr>
                            <tr><td>0.1 rad/s</td><td>241 mm</td><td>10.3 mm</td></tr>
                            <tr><td>0.2 rad/s</td><td>483 mm</td><td>41.4 mm</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The error without correction grows linearly and the one with correction quadratically. The noise of
                        the increment is 21 mm over all three axes, so the correction is sufficient up to about 0.1 rad/s.
                        This is a large change for a bias that is estimated continuously, but not for the first seconds after
                        a start without calibration.
                    </p>
                    <p>
                        Longer intervals are more critical. With a change of 0.05 rad/s the error after the correction is
                        0.17 mm for 0.5 s, 2.6 mm for 1 s and 38 mm for 2 s. For a robot at rest it is proportional to{" "}
                        <InlineMath math="T^4"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        걷는 로봇의 1초 구간에서 gyroscope bias를 모든 축에서 같은 양만큼 바꾸었을 때 위치 increment의 오차는 다음과 같다. 다시 적분한 결과를 기준으로 쟀다.
                    </p>
                    <table>
                        <thead><tr><th>축마다의 변화량</th><th>보정하지 않음</th><th>first-order 보정</th></tr></thead>
                        <tbody>
                            <tr><td>0.001 rad/s</td><td>2.4 mm</td><td>0.001 mm</td></tr>
                            <tr><td>0.01 rad/s</td><td>24 mm</td><td>0.10 mm</td></tr>
                            <tr><td>0.05 rad/s</td><td>120 mm</td><td>2.6 mm</td></tr>
                            <tr><td>0.1 rad/s</td><td>241 mm</td><td>10.3 mm</td></tr>
                            <tr><td>0.2 rad/s</td><td>483 mm</td><td>41.4 mm</td></tr>
                        </tbody>
                    </table>
                    <p>
                        보정하지 않은 오차는 변화량에 비례하고, 보정한 뒤의 오차는 변화량의 제곱에 비례한다. increment의 noise는 세 축을 합쳐 21 mm이므로 0.1 rad/s쯤까지는 보정으로
                        충분하다. bias를 계속 추정하고 있다면 이만큼 바뀌는 일은 드물지만, 보정하지 않은 IMU로 시작한 직후에는 일어날 수 있다.
                    </p>
                    <p>
                        구간이 길면 오차가 빠르게 커진다. 변화량이 0.05 rad/s일 때 보정한 뒤의 오차는 0.5초 구간에서 0.17 mm, 1초에서 2.6 mm, 2초에서 38 mm다. 정지한 로봇에서는{" "}
                        <InlineMath math="T^4"/>에 비례한다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The quadruped stands at the start of an interval, and the transparent one at its end. The samples in
                    between are integrated once with the true bias. The sliders change the bias estimate, and three end
                    positions are compared. The errors after the correction are small, so <strong>× 20</strong> enlarges
                    their distance from the newly integrated position. The uncorrected point can then lie outside the view. Set the gyroscope change to zero and move the
                    accelerometer slider: the corrected point then coincides with the newly integrated one.
                </p>}
                ko={<p>
                    구간의 시작에 4족보행 로봇이 서 있고, 비쳐 보이는 로봇이 구간의 끝이다. 그 사이의 sample은 실제 bias로 한 번만 적분해 둔다. 슬라이더로 bias의 추정값을 바꾸면 세 가지 끝
                    위치를 비교할 수 있다. 보정한 뒤의 오차는 작으므로, <strong>× 20</strong>을 고르면 다시 적분한 위치에서 떨어진 거리를 확대해 보여 준다. 이때 보정하지 않은 점은 화면 밖에 있을 수 있다. gyro bias의 변화를 0으로
                    두고 accel bias만 움직이면 보정한 점이 다시 적분한 점과 겹친다.
                </p>}
            />
            <PreintegrationDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The increments and the factor are in the core module preintegration. The module imu_preintegration
                    measures the error of the correction and contains the small smoother of the test above.
                </p>}
                ko={<p>
                    increment와 factor는 core의 preintegration에 있다. imu_preintegration은 보정의 오차를 재고, 위의 시험에 쓴 작은 smoother를 담고 있다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/core/preintegration.py", pyCore), file("python/slam/inertial/imu_preintegration.py", pyModule)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/src/core/preintegration.cpp", cppCore), file("cpp/src/inertial/imu_preintegration.cpp", cppModule)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    T. Lupton, S. Sukkarieh,{" "}
                    <a href="https://doi.org/10.1109/TRO.2011.2170332" target="_blank" rel="noopener noreferrer"><em>Visual-Inertial-Aided
                    Navigation for High-Dynamic Motion in Built Environments Without Initial Conditions</em></a>,{" "}
                    <em>IEEE Transactions on Robotics</em> 28(1), 2012 — {t("preintegration and the first-order bias correction", "preintegration과 bias의 first-order 보정")}.
                </li>
                <li>
                    C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza,{" "}
                    <a href="https://doi.org/10.1109/TRO.2016.2597321" target="_blank" rel="noopener noreferrer"><em>On-Manifold
                    Preintegration for Real-Time Visual-Inertial Odometry</em></a>, IEEE Transactions on
                    Robotics 33(1), 2017 — {t("the increments, their covariance and the factor on the rotation group", "회전군 위에서 정리한 increment와 covariance, factor")}.
                </li>
            </ol>
        </>
    )
}

export default PreintegrationPage
