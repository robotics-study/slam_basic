import {T, useLang, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import {SandboxScene} from "../../../components/panels/Sandbox";
import {runEkfLocalization} from "../../../libs/algorithms/ekf-localization";
import pyImpl from "../../../../../python/slam/filtering/ekf_localization.py?raw";
import pyCore from "../../../../../python/slam/core/pose_gaussian.py?raw";
import cppHeader from "../../../../../cpp/include/slam/filtering/ekf_localization.hpp?raw";
import cppImpl from "../../../../../cpp/src/filtering/ekf_localization.cpp?raw";
import cppCore from "../../../../../cpp/src/core/pose_gaussian.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `x, P = start pose, its covariance                      # 1
for t in 0..T:
    if t > 0:                                          # 2
        F, G = motion_jacobians(x, u_t)
        x = x ⊕ u_t
        P = F P F^T + G Q G^T
    for each observation (id, r, beta) of step t:      # 3
        append innovation (r - r_hat, wrap(beta - beta_hat)) of landmark map[id]
        append its two rows of H, evaluated at x
    S = H P H^T + R                                    # 4
    solve K S = P H^T by Cholesky
    x = x + K y, theta wrapped                         # 5
    P = (I - K H) P (I - K H)^T + K R K^T              # 6`

// 증명은 자매 사이트의 Kalman filter 페이지에 있다. 언어 설정을 이어 준다.
const KalmanLink = () => {
    const {lang} = useLang()
    return (
        <a href={`https://robotics-study.github.io/control_and_optimizatin_basic/algo/kalman-filter${lang === "ko" ? "?lang=ko" : ""}`}
           target="_blank" rel="noopener noreferrer">Kalman Filter</a>
    )
}

const EkfLocalizationPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<>
                    <p>
                        If the motion and measurement models are linear with Gaussian noise, the Bayes filter has a
                        closed form, the Kalman filter [1]. This page states the multivariate filter and its two
                        characterizations, extends it to the nonlinear models of a mobile robot, and applies it to
                        localization on a known landmark map [2].
                    </p>
                    <p>
                        <strong>Given</strong> are the positions of the landmarks, a start pose with its covariance,
                        the odometry <InlineMath math="u_1, \dots, u_t"/>, and observations that carry the id of their
                        landmark. <strong>Sought</strong> are the mean and the covariance of the pose at every step.
                        The case in which the ids are missing is treated on the page{" "}
                        <PageLink slug="data_association"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        motion model과 measurement model이 선형이고 noise가 Gaussian이면 Bayes filter는 closed form으로 풀린다. 이것이 Kalman
                        filter다 [1]. 이 페이지에서는 다변수 Kalman filter와 그 두 가지 특징을 정리하고, 이동 로봇의 비선형 모델로 확장한 다음, 알려진 landmark
                        map에서의 localization에 적용한다 [2].
                    </p>
                    <p>
                        landmark의 위치, start pose와 그 covariance, odometry <InlineMath math="u_1, \dots, u_t"/>, landmark의 id가
                        붙은 관측이 <strong>주어진다</strong>. 스텝마다 pose의 평균과 covariance를 <strong>구한다</strong>. id가 없는 경우는{" "}
                        <PageLink slug="data_association"/> 페이지에서 다룬다.
                    </p>
                </>}
            />

            <h2>{t("The Multivariate Kalman Filter", "다변수 Kalman filter")}</h2>
            <T
                en={<p>
                    Let the state be a vector <InlineMath math="x_t \in \mathbb R^n"/> with the linear models
                </p>}
                ko={<p>상태가 벡터 <InlineMath math="x_t \in \mathbb R^n"/>이고 두 모델이 다음과 같이 선형이라고 하자.</p>}
            />
            <BlockMath math="x_t = F x_{t-1} + u_t + w_t, \quad w_t \sim \mathcal N(0, Q), \qquad z_t = H x_t + v_t, \quad v_t \sim \mathcal N(0, R)"/>
            <Terms items={[
                ["x_t,\\ u_t,\\ z_t", t("state, known motion and measurement at step t", "스텝 t의 상태, 알고 있는 움직임, 측정값")],
                ["F,\\ H", t("new term: matrices of the motion model and of the measurement model", "새로 추가된 항. motion model과 measurement model의 행렬")],
                ["w_t,\\ v_t", t("new term: motion noise and measurement noise, independent of each other and over time", "새로 추가된 항. motion noise와 measurement noise. 서로, 그리고 시간에 대해 독립이다")],
                ["Q,\\ R", t("new term: covariances of the two noises", "새로 추가된 항. 두 noise의 covariance")],
            ]}/>
            <T
                en={<p>
                    If the belief at step <InlineMath math="t-1"/> is Gaussian with mean{" "}
                    <InlineMath math="\hat x_{t-1}"/> and covariance <InlineMath math="P_{t-1}"/>, all later beliefs
                    are Gaussian as well. Prediction and update are
                </p>}
                ko={<p>
                    스텝 <InlineMath math="t-1"/>의 belief가 평균 <InlineMath math="\hat x_{t-1}"/>, covariance{" "}
                    <InlineMath math="P_{t-1}"/>인 Gaussian이면 이후의 belief도 모두 Gaussian이다. prediction과 update는 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \bar x_t = F\hat x_{t-1} + u_t, \qquad \bar P_t = F P_{t-1} F^\top + Q, \\[4pt] y_t = z_t - H\bar x_t, \qquad S_t = H \bar P_t H^\top + R, \qquad K_t = \bar P_t H^\top S_t^{-1}, \\[4pt] \hat x_t = \bar x_t + K_t y_t, \qquad P_t = (I - K_t H)\bar P_t \end{gathered}"/>
            <Terms items={[
                ["\\bar x_t,\\ \\bar P_t", <T en={<>new term: mean and covariance of the prediction, before <InlineMath math="z_t"/> is used</>} ko={<>새로 추가된 항. <InlineMath math="z_t"/>를 쓰기 전에 예측한 평균과 covariance</>}/>],
                ["y_t,\\ S_t", t("new term: innovation, the measured minus the predicted measurement, and its covariance", "새로 추가된 항. innovation. 측정값에서 예측한 측정값을 뺀 것과 그 covariance")],
                ["K_t", t("new term: Kalman gain, which converts an innovation into a correction of the state", "새로 추가된 항. Kalman gain. innovation을 상태의 보정량으로 바꾼다")],
                ["\\hat x_t,\\ P_t", t("mean and covariance after the update", "update한 뒤의 평균과 covariance")],
                ["F,\\ H,\\ Q,\\ R", t("matrices of the models and covariances of the noises", "모델의 행렬과 noise의 covariance")],
            ]}/>
            <T
                en={<p>
                    The update is the conditional distribution of one part of a Gaussian vector given the other. The
                    page <KalmanLink/> of the sister site proves this for general systems. In one dimension with{" "}
                    <InlineMath math="F = H = 1"/>, completing the square is enough:
                </p>}
                ko={<p>
                    update는 Gaussian 벡터의 한 부분이 주어졌을 때 나머지 부분의 conditional distribution이다. 일반적인 증명은 자매 사이트의 <KalmanLink/>{" "}
                    페이지에 있다. <InlineMath math="F = H = 1"/>인 1차원에서는 완전제곱식으로 고치기만 하면 된다.
                </p>}
            />
            <Proof title={t("Derivation in one dimension", "1차원에서의 유도")}>
                <T
                    en={<>
                        <p>
                            <strong>Prediction.</strong> <InlineMath math="x_t"/> is the sum of two independent
                            Gaussian numbers and a constant. It is Gaussian, the means add and the variances add.
                        </p>
                        <p>
                            <strong>Update.</strong> The posterior is proportional to the product of two exponential
                            functions. The exponent is, up to the factor <InlineMath math="-1/2"/>,
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>Prediction.</strong> <InlineMath math="x_t"/>는 독립인 Gaussian 두 개와 상수의 합이다. 따라서 Gaussian이고,
                            평균은 평균끼리, 분산은 분산끼리 더한다.
                        </p>
                        <p>
                            <strong>Update.</strong> posterior는 두 지수함수의 곱에 비례한다. 인수 <InlineMath math="-1/2"/>을 빼고 지수를 쓰면
                            다음과 같다.
                        </p>
                    </>}
                />
                <BlockMath math="\frac{(x - \bar x)^2}{\bar P} + \frac{(z - x)^2}{R} = \left(\frac1{\bar P} + \frac1R\right)\left(x - \hat x\right)^2 + \text{const}, \qquad \hat x = \frac{R\,\bar x + \bar P z}{\bar P + R}"/>
                <Terms items={[
                    ["x,\\ z", t("state and measurement at the current step", "현재 스텝의 상태와 측정값")],
                    ["\\bar x,\\ \\bar P,\\ R", t("predicted mean and variance, and the variance of the measurement noise", "예측한 평균과 분산, measurement noise의 분산")],
                    ["\\hat x", t("the value at which the exponent is smallest, hence the mean of the posterior", "지수가 가장 작아지는 값. 따라서 posterior의 평균이다")],
                ]}/>
                <T
                    en={<p>
                        The exponent is quadratic, so the posterior is Gaussian. Its variance is the inverse of{" "}
                        <InlineMath math="1/\bar P + 1/R"/>, which is{" "}
                        <InlineMath math="\bar P R/(\bar P + R) = (1 - K)\bar P"/> with{" "}
                        <InlineMath math="K = \bar P/(\bar P + R)"/>, and the mean is{" "}
                        <InlineMath math="\hat x = \bar x + K(z - \bar x)"/>. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        지수가 이차식이므로 posterior는 Gaussian이다. 분산은 <InlineMath math="1/\bar P + 1/R"/>의 역수이고,{" "}
                        <InlineMath math="K = \bar P/(\bar P + R)"/>로 두면{" "}
                        <InlineMath math="\bar P R/(\bar P + R) = (1 - K)\bar P"/>다. 평균은{" "}
                        <InlineMath math="\hat x = \bar x + K(z - \bar x)"/>다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    <strong>Example.</strong> Start with <InlineMath math="\mathcal N(0, 1)"/> and move by{" "}
                    <InlineMath math="u = 2"/> with <InlineMath math="Q = 1"/>. The prediction is{" "}
                    <InlineMath math="\mathcal N(2, 2)"/>. A measurement <InlineMath math="z = 3"/> with{" "}
                    <InlineMath math="R = 2"/> gives <InlineMath math="K = 2/(2+2) = 0.5"/>, the mean{" "}
                    <InlineMath math="2 + 0.5\cdot 1 = 2.5"/> and the variance <InlineMath math="0.5\cdot 2 = 1"/>.
                    Prediction and measurement are equally uncertain, so the result lies halfway between them and has
                    half the variance of either.
                </p>}
                ko={<p>
                    <strong>예제.</strong> <InlineMath math="\mathcal N(0, 1)"/>에서 시작해 <InlineMath math="Q = 1"/>로{" "}
                    <InlineMath math="u = 2"/>만큼 이동한다. prediction은 <InlineMath math="\mathcal N(2, 2)"/>다.{" "}
                    <InlineMath math="R = 2"/>인 측정값 <InlineMath math="z = 3"/>을 얻으면{" "}
                    <InlineMath math="K = 2/(2+2) = 0.5"/>이고, 평균은 <InlineMath math="2 + 0.5\cdot 1 = 2.5"/>, 분산은{" "}
                    <InlineMath math="0.5\cdot 2 = 1"/>이다. 예측과 측정의 불확실성이 같으므로 결과는 둘의 한가운데에 놓이고, 분산은 각각의 절반이 된다.
                </p>}
            />

            <h2>{t("Minimum Variance and MAP", "Minimum variance와 MAP")}</h2>
            <T
                en={<p>
                    The same estimate solves two optimization problems. The proofs are on the page <KalmanLink/>.
                </p>}
                ko={<p>같은 추정이 두 최적화 문제의 해가 된다. 증명은 <KalmanLink/> 페이지에 있다.</p>}
            />
            <T
                en={<ul>
                    <li>
                        <strong>Minimum variance.</strong> An update <InlineMath math="\bar x_t + K y_t"/> with an
                        arbitrary gain has an error covariance <InlineMath math="P(K)"/>, and{" "}
                        <InlineMath math="P(K) - P(K_t)"/> is positive semidefinite for every{" "}
                        <InlineMath math="K"/>. This uses only the means and covariances of the noise. Among the
                        updates that are linear in <InlineMath math="z_t"/>, the Kalman filter is therefore best for
                        any noise distribution. For Gaussian noise no nonlinear update is better.
                    </li>
                    <li>
                        <strong>Maximum a posteriori.</strong> The mean of a Gaussian is also its maximum. Hence{" "}
                        <InlineMath math="\hat x_t"/> minimizes the negative logarithm of the posterior, a linear
                        least-squares problem:
                    </li>
                </ul>}
                ko={<ul>
                    <li>
                        <strong>Minimum variance.</strong> 임의의 gain을 쓴 update <InlineMath math="\bar x_t + K y_t"/>의 오차
                        covariance를 <InlineMath math="P(K)"/>라고 하면, 모든 <InlineMath math="K"/>에 대해{" "}
                        <InlineMath math="P(K) - P(K_t)"/>는 positive semidefinite다. 여기에는 noise의 평균과 covariance만 쓰인다. 따라서{" "}
                        <InlineMath math="z_t"/>에 대해 선형인 update 가운데서는 noise의 분포와 상관없이 Kalman filter가 가장 좋다. noise가
                        Gaussian이면 비선형 update까지 포함해도 더 나은 것이 없다.
                    </li>
                    <li>
                        <strong>Maximum a posteriori.</strong> Gaussian의 평균은 밀도가 최대인 점이기도 하다. 그래서{" "}
                        <InlineMath math="\hat x_t"/>는 posterior의 negative logarithm을 최소로 한다. 이것은 linear least-squares 문제다.
                    </li>
                </ul>}
            />
            <BlockMath math="\begin{gathered} \hat x_t = \arg\min_x\ (x - \bar x_t)^\top \bar P_t^{-1} (x - \bar x_t) + (z_t - Hx)^\top R^{-1} (z_t - Hx), \\[4pt] P_t^{-1} = \bar P_t^{-1} + H^\top R^{-1} H \end{gathered}"/>
            <Terms items={[
                ["\\bar x_t,\\ \\bar P_t", t("mean and covariance of the prediction", "예측한 평균과 covariance")],
                ["z_t,\\ H,\\ R", t("measurement, its matrix and the covariance of its noise", "측정값, 그 행렬, noise의 covariance")],
                ["P_t^{-1}", t("new term: information matrix, half the Hessian of the cost. A measurement adds to it", "새로 추가된 항. information matrix. cost의 Hessian의 절반이다. 측정할 때마다 더해진다")],
            ]}/>
            <T
                en={<p>
                    The second equation is used below to determine which directions of the pose a landmark constrains.
                    The first explains the relation to the page <PageLink slug="nonlinear_least_squares"/>: the update
                    of a nonlinear filter is one Gauss-Newton step on this cost.
                </p>}
                ko={<p>
                    둘째 식은 아래에서 landmark가 pose의 어느 방향을 제약하는지 알아낼 때 쓴다. 첫째 식은 <PageLink slug="nonlinear_least_squares"/>{" "}
                    페이지와의 관계를 보여 준다. 비선형 필터의 update는 이 cost에 대한 Gauss-Newton step 한 번이다.
                </p>}
            />

            <h2>{t("The Extended Kalman Filter for a Robot Pose", "로봇 pose의 extended Kalman filter")}</h2>
            <T
                en={<p>
                    The pose is <InlineMath math="x = (p_x, p_y, \theta)"/>. Motion and measurement are nonlinear
                    functions of it. The extended Kalman filter (EKF) computes the means with these functions and uses
                    their Jacobians in place of <InlineMath math="F"/> and <InlineMath math="H"/> for the covariances.
                    The prediction is the propagation derived on the page <PageLink slug="motion_models"/>:
                </p>}
                ko={<p>
                    pose는 <InlineMath math="x = (p_x, p_y, \theta)"/>다. 움직임과 측정은 pose의 비선형 함수다. extended Kalman filter(EKF)는
                    평균을 이 함수들로 계산하고, covariance에는 <InlineMath math="F"/>와 <InlineMath math="H"/> 대신 Jacobian을 쓴다.
                    prediction은 <PageLink slug="motion_models"/> 페이지에서 유도한 전파와 같다.
                </p>}
            />
            <BlockMath math="\bar x_t = \hat x_{t-1} \oplus u_t, \qquad \bar P_t = F_t P_{t-1} F_t^\top + G_t Q G_t^\top"/>
            <Terms items={[
                ["\\hat x_{t-1} \\oplus u_t", t("composition of the last pose with the odometry", "직전 pose와 odometry의 합성")],
                ["F_t,\\ G_t", t("new term: Jacobians of this composition with respect to the pose and to the motion", "새로 추가된 항. 이 합성을 pose와 움직임으로 미분한 Jacobian")],
                ["P_{t-1},\\ \\bar P_t", t("covariance of the last estimate and of the prediction", "직전 추정과 예측의 covariance")],
                ["Q", t("covariance of the odometry in the robot frame", "robot frame에서 나타낸 odometry의 covariance")],
            ]}/>
            <T
                en={<p>
                    A landmark at the known position <InlineMath math="m"/> is observed with range and bearing. With{" "}
                    <InlineMath math="\delta = (m_x - p_x,\ m_y - p_y)"/>:
                </p>}
                ko={<p>
                    알려진 위치 <InlineMath math="m"/>에 있는 landmark를 range와 bearing으로 관측한다.{" "}
                    <InlineMath math="\delta = (m_x - p_x,\ m_y - p_y)"/>라고 하자.
                </p>}
            />
            <BlockMath math="h_m(x) = \begin{bmatrix} \rho \\ \operatorname{atan2}(\delta_y, \delta_x) - \theta \end{bmatrix}, \quad \rho = \lVert\delta\rVert, \qquad H_m = \frac{\partial h_m}{\partial x} = \begin{bmatrix} -\dfrac{\delta_x}{\rho} & -\dfrac{\delta_y}{\rho} & 0 \\[8pt] \dfrac{\delta_y}{\rho^2} & -\dfrac{\delta_x}{\rho^2} & -1 \end{bmatrix}"/>
            <Terms items={[
                ["h_m(x)", t("new term: predicted range (m) and bearing (rad) of the landmark at m", "새로 추가된 항. m에 있는 landmark의 range(m)와 bearing(rad)의 예측값")],
                ["\\delta,\\ \\rho", t("new term: vector from the robot to the landmark in the world frame, and its length", "새로 추가된 항. 로봇에서 landmark까지의 벡터(world frame)와 그 길이")],
                ["H_m", <T en={<>new term: measurement Jacobian. It follows from <InlineMath math="\partial\rho/\partial\delta = \delta^\top/\rho"/>, <InlineMath math="\partial\operatorname{atan2}(\delta_y, \delta_x)/\partial\delta = (-\delta_y, \delta_x)/\rho^2"/> and <InlineMath math="\partial\delta/\partial(p_x, p_y) = -I"/></>} ko={<>새로 추가된 항. measurement Jacobian. <InlineMath math="\partial\rho/\partial\delta = \delta^\top/\rho"/>, <InlineMath math="\partial\operatorname{atan2}(\delta_y, \delta_x)/\partial\delta = (-\delta_y, \delta_x)/\rho^2"/>, <InlineMath math="\partial\delta/\partial(p_x, p_y) = -I"/>에서 나온다</>}/>],
            ]}/>
            <T
                en={<p>
                    If several landmarks are visible, their rows are stacked into one <InlineMath math="H"/> and{" "}
                    <InlineMath math="R"/> becomes block diagonal. All rows are evaluated at the prediction. The
                    difference of two bearings is wrapped to <InlineMath math="(-\pi, \pi]"/>. Without the wrapping, a
                    landmark behind the robot produces innovations near <InlineMath math="2\pi"/>.
                </p>}
                ko={<p>
                    landmark가 여러 개 보이면 각각의 행을 쌓아 <InlineMath math="H"/> 하나로 만들고, <InlineMath math="R"/>은 block diagonal이
                    된다. 모든 행을 예측한 pose에서 계산한다. bearing의 차는 <InlineMath math="(-\pi, \pi]"/>로 wrap한다. 그러지 않으면 로봇 뒤에 있는
                    landmark의 innovation이 <InlineMath math="2\pi"/> 가까이 나온다.
                </p>}
            />
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> The prediction is the pose (0, 0, 0) with standard deviations 0.2 m,
                        0.2 m and 0.1 rad, so <InlineMath math="\bar P = \operatorname{diag}(0.04, 0.04, 0.01)"/>. A
                        landmark at (4, 0) is measured at 3.9 m and 0.06 rad with{" "}
                        <InlineMath math="R = \operatorname{diag}(0.01, 0.0025)"/>.
                    </p>
                    <ol>
                        <li>Predicted measurement (4, 0), innovation <InlineMath math="y = (-0.1,\ 0.06)"/>.</li>
                        <li>Rows of <InlineMath math="H"/>: <InlineMath math="(-1, 0, 0)"/> and{" "}
                            <InlineMath math="(0, -\tfrac14, -1)"/>.</li>
                        <li><InlineMath math="S = \operatorname{diag}(0.04 + 0.01,\ 0.04/16 + 0.01 + 0.0025) = \operatorname{diag}(0.05,\ 0.015)"/>.</li>
                        <li>Gain: <InlineMath math="-0.04/0.05 = -0.8"/> for <InlineMath math="p_x"/> from the range,
                            and <InlineMath math="-0.01/0.015 = -\tfrac23"/> for both <InlineMath math="p_y"/> and{" "}
                            <InlineMath math="\theta"/> from the bearing.</li>
                        <li>New pose (0.08, −0.04, −0.04).</li>
                        <li>New variances: <InlineMath math="0.2\cdot 0.04 = 0.008"/>,{" "}
                            <InlineMath math="0.04 - 0.01^2/0.015 = 0.0333"/> and{" "}
                            <InlineMath math="0.01 - 0.01^2/0.015 = 0.0033"/>. The covariance of{" "}
                            <InlineMath math="p_y"/> and <InlineMath math="\theta"/> is{" "}
                            <InlineMath math="-0.01^2/0.015 = -0.0067"/>, a correlation of −0.63.</li>
                    </ol>
                    <p>
                        The bearing is explained partly by a sideways displacement and partly by a rotation. The
                        filter cannot separate the two with one landmark and stores the ambiguity as a correlation.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> 예측한 pose는 (0, 0, 0)이고 표준편차는 0.2 m, 0.2 m, 0.1 rad다. 따라서{" "}
                        <InlineMath math="\bar P = \operatorname{diag}(0.04, 0.04, 0.01)"/>이다. (4, 0)에 있는 landmark를{" "}
                        <InlineMath math="R = \operatorname{diag}(0.01, 0.0025)"/>로 측정해 3.9 m, 0.06 rad를 얻었다.
                    </p>
                    <ol>
                        <li>예측한 측정값은 (4, 0)이고 innovation은 <InlineMath math="y = (-0.1,\ 0.06)"/>이다.</li>
                        <li><InlineMath math="H"/>의 두 행은 <InlineMath math="(-1, 0, 0)"/>과{" "}
                            <InlineMath math="(0, -\tfrac14, -1)"/>이다.</li>
                        <li><InlineMath math="S = \operatorname{diag}(0.04 + 0.01,\ 0.04/16 + 0.01 + 0.0025) = \operatorname{diag}(0.05,\ 0.015)"/>다.</li>
                        <li>gain은 range에서 <InlineMath math="p_x"/>로 <InlineMath math="-0.04/0.05 = -0.8"/>, bearing에서{" "}
                            <InlineMath math="p_y"/>와 <InlineMath math="\theta"/>로 각각{" "}
                            <InlineMath math="-0.01/0.015 = -\tfrac23"/>다.</li>
                        <li>새 pose는 (0.08, −0.04, −0.04)다.</li>
                        <li>새 분산은 <InlineMath math="0.2\cdot 0.04 = 0.008"/>,{" "}
                            <InlineMath math="0.04 - 0.01^2/0.015 = 0.0333"/>,{" "}
                            <InlineMath math="0.01 - 0.01^2/0.015 = 0.0033"/>이다. <InlineMath math="p_y"/>와{" "}
                            <InlineMath math="\theta"/>의 covariance는 <InlineMath math="-0.01^2/0.015 = -0.0067"/>이고, 상관계수로는
                            −0.63이다.</li>
                    </ol>
                    <p>
                        bearing의 차이는 옆으로 옮겨 간 것으로도, 회전한 것으로도 설명된다. landmark 하나로는 둘을 가를 수 없으므로 필터는 이 모호함을 상관으로 남긴다.
                    </p>
                </>}
            />

            <h2>{t("What One and Two Landmarks Determine", "Landmark 하나와 둘이 정하는 것")}</h2>
            <T
                en={<p>
                    Range and bearing are two numbers and the pose has three. The following result states what remains
                    open. By <InlineMath math="P^{-1} = \bar P^{-1} + H^\top R^{-1} H"/>, a direction{" "}
                    <InlineMath math="v"/> with <InlineMath math="Hv = 0"/> receives no information, since{" "}
                    <InlineMath math="v^\top P^{-1} v = v^\top \bar P^{-1} v"/>.
                </p>}
                ko={<p>
                    range와 bearing은 수 두 개이고 pose는 수 세 개다. 무엇이 정해지지 않는지는 다음 정리로 알 수 있다.{" "}
                    <InlineMath math="P^{-1} = \bar P^{-1} + H^\top R^{-1} H"/>이므로 <InlineMath math="Hv = 0"/>인 방향{" "}
                    <InlineMath math="v"/>에서는 <InlineMath math="v^\top P^{-1} v = v^\top \bar P^{-1} v"/>이고, 새 정보가 들어오지 않는다.
                </p>}
            />
            <BlockMath math="\ker H_m = \operatorname{span}\{v_m\}, \quad v_m = \begin{bmatrix} \delta_y \\ -\delta_x \\ 1 \end{bmatrix}, \qquad m \ne m' \ \Rightarrow\ \operatorname{rank}\begin{bmatrix} H_m \\ H_{m'} \end{bmatrix} = 3"/>
            <Terms items={[
                ["v_m", t("new term: direction in which the robot moves on a circle around the landmark and turns by the same angle", "새로 추가된 항. 로봇이 landmark를 중심으로 원을 그리며 움직이면서 같은 각만큼 회전하는 방향")],
                ["\\delta", t("vector from the robot to the landmark", "로봇에서 landmark까지의 벡터")],
                ["H_m,\\ H_{m'}", <T en={<>measurement Jacobians of landmarks at <InlineMath math="m"/> and <InlineMath math="m'"/></>} ko={<><InlineMath math="m"/>과 <InlineMath math="m'"/>에 있는 landmark의 measurement Jacobian</>}/>],
                ["\\ker,\\ \\operatorname{rank}", t("null space and rank of a matrix", "행렬의 null space와 rank")],
            ]}/>
            <Proof title={t("Proof", "증명")}>
                <T
                    en={<ol>
                        <li>
                            First row: <InlineMath math="(-\delta_x\delta_y + \delta_y\delta_x)/\rho = 0"/>. Second
                            row: <InlineMath math="(\delta_y^2 + \delta_x^2)/\rho^2 - 1 = 0"/>. So{" "}
                            <InlineMath math="H_m v_m = 0"/>.
                        </li>
                        <li>
                            The first row of <InlineMath math="H_m"/> is not zero and has a 0 in the third place, the
                            second has −1 there. The rows are independent, the rank is 2 and the null space has
                            dimension 1.
                        </li>
                        <li>
                            A vector in the null space of the stacked matrix is a multiple of both{" "}
                            <InlineMath math="v_m"/> and <InlineMath math="v_{m'}"/>. Their third components are both
                            1, so a common nonzero multiple requires <InlineMath math="v_m = v_{m'}"/>, hence{" "}
                            <InlineMath math="\delta = \delta'"/> and <InlineMath math="m = m'"/>. For different
                            landmarks only the zero vector remains. <InlineMath math="\blacksquare"/>
                        </li>
                    </ol>}
                    ko={<ol>
                        <li>
                            첫째 행에서 <InlineMath math="(-\delta_x\delta_y + \delta_y\delta_x)/\rho = 0"/>, 둘째 행에서{" "}
                            <InlineMath math="(\delta_y^2 + \delta_x^2)/\rho^2 - 1 = 0"/>이다. 따라서{" "}
                            <InlineMath math="H_m v_m = 0"/>이다.
                        </li>
                        <li>
                            <InlineMath math="H_m"/>의 첫째 행은 0이 아니고 셋째 성분이 0이며, 둘째 행의 셋째 성분은 −1이다. 두 행은 독립이고 rank는 2이므로 null
                            space는 1차원이다.
                        </li>
                        <li>
                            쌓은 행렬의 null space에 드는 벡터는 <InlineMath math="v_m"/>의 배수이면서 <InlineMath math="v_{m'}"/>의 배수다. 두
                            벡터의 셋째 성분이 모두 1이므로, 0이 아닌 공통 배수가 있으려면 <InlineMath math="v_m = v_{m'}"/>, 곧{" "}
                            <InlineMath math="\delta = \delta'"/>, <InlineMath math="m = m'"/>이어야 한다. 서로 다른 landmark라면 영벡터만 남는다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </li>
                    </ol>}
                />
            </Proof>
            <T
                en={<p>
                    In the example <InlineMath math="v = (0, -4, 1)"/>, which is the correlation between{" "}
                    <InlineMath math="p_y"/> and <InlineMath math="\theta"/> found there. With one landmark in view the
                    pose is therefore known only relative to a circle, and the prior supplies the rest. Two landmarks
                    fix the pose. If both lie in nearly the same direction at a similar distance, the matrix has full
                    rank but is badly conditioned, and the uncertainty along the circle shrinks slowly.
                </p>}
                ko={<p>
                    예제에서는 <InlineMath math="v = (0, -4, 1)"/>이고, 앞에서 구한 <InlineMath math="p_y"/>와{" "}
                    <InlineMath math="\theta"/>의 상관이 바로 이 방향이다. 그래서 landmark가 하나만 보일 때 측정으로는 pose가 원 위에 있다는 것까지만 알 수 있고,
                    나머지는 prior가 정한다. 둘이 보이면 pose가 정해진다. 다만 두 landmark의 방향과 거리가 거의 같으면 rank는 3이어도 행렬이 ill-conditioned이고, 원을
                    따르는 방향의 불확실성은 천천히 줄어든다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Cost.</strong> With <InlineMath math="k"/> visible landmarks, one step solves a system
                        of size <InlineMath math="2k"/> and takes <InlineMath math="O(k^3)"/> time. Processing the
                        landmarks one after the other takes <InlineMath math="O(k)"/>, but then each Jacobian is
                        evaluated at a different pose and the result depends on the order. The size of the map does
                        not enter.</li>
                    <li><strong>Growth and decrease.</strong> Prediction adds uncertainty and a measurement never
                        increases it, since <InlineMath math="H^\top R^{-1}H"/> is positive semidefinite. If no
                        landmark is visible, the filter is dead reckoning.</li>
                    <li><strong>Accuracy.</strong> Over 50 noise seeds the mean ATE is 0.034 m on{" "}
                        <code>office01_landmarks</code>, where 4 to 6 landmarks are visible, and 0.050 m on{" "}
                        <code>loop01_ring</code> with 2 or 3. Dead reckoning gives 0.450 m and 1.055 m.</li>
                    <li><strong>Consistency.</strong> The mean NEES at the last step of these runs is 2.92 and 2.99.
                        Both lie in the 95% interval [2.36, 3.72] derived on the page{" "}
                        <PageLink slug="trajectory_evaluation"/>.</li>
                    <li><strong>One hypothesis.</strong> A Gaussian has one maximum. The filter tracks a pose and
                        cannot represent that the robot may be in one of two rooms. For global localization, the{" "}
                        <PageLink slug="histogram_filter"/> and <PageLink slug="mcl"/> are suitable.</li>
                </ul>}
                ko={<ul>
                    <li><strong>계산량.</strong> landmark <InlineMath math="k"/>개가 보이면 한 스텝에서 크기 <InlineMath math="2k"/>인 방정식을
                        풀며 <InlineMath math="O(k^3)"/> 시간이 걸린다. landmark를 하나씩 차례로 처리하면 <InlineMath math="O(k)"/>지만, 그때는
                        Jacobian을 서로 다른 pose에서 계산하게 되어 결과가 순서에 따라 달라진다. 지도의 크기는 계산량에 영향을 주지 않는다.</li>
                    <li><strong>불확실성의 증감.</strong> prediction은 불확실성을 더하고, 측정은 불확실성을 늘리는 일이 없다.{" "}
                        <InlineMath math="H^\top R^{-1}H"/>가 positive semidefinite이기 때문이다. landmark가 하나도 보이지 않으면 필터는 dead
                        reckoning과 같다.</li>
                    <li><strong>정확도.</strong> noise seed 50개에서 ATE의 평균은 landmark가 4개에서 6개 보이는{" "}
                        <code>office01_landmarks</code>에서 0.034 m, 2개나 3개 보이는 <code>loop01_ring</code>에서 0.050 m다. dead
                        reckoning은 0.450 m와 1.055 m다.</li>
                    <li><strong>Consistency.</strong> 같은 실행의 마지막 스텝에서 평균 NEES는 2.92와 2.99다. 둘 다{" "}
                        <PageLink slug="trajectory_evaluation"/> 페이지에서 유도한 95% 구간 [2.36, 3.72] 안에 든다.</li>
                    <li><strong>가설은 하나.</strong> Gaussian의 최댓값은 하나뿐이다. 이 필터는 pose를 추적할 뿐, 로봇이 두 방 중 하나에 있다는 것을 나타내지 못한다.
                        global localization에는 <PageLink slug="histogram_filter"/>와 <PageLink slug="mcl"/>이 알맞다.</li>
                </ul>}
            />
            <T
                en={<p>
                    <strong>Wrong start pose.</strong> In the following runs on <code>loop01_ring</code> the start
                    heading is wrong by the given angle. The filter assumes either a fixed standard deviation of 0.15
                    rad or one that equals the error, but at least 0.15 rad. The entries are medians over 40 noise
                    seeds after the first update. For a consistent filter the median of the NEES is 2.37.
                </p>}
                ko={<p>
                    <strong>틀린 start pose.</strong> 다음은 <code>loop01_ring</code>에서 출발 heading을 표의 각만큼 틀리게 주고 실행한 결과다. 필터가
                    가정하는 표준편차는 0.15 rad로 고정하거나, 오차와 같게(0.15 rad 이상으로) 둔다. 표의 값은 첫 update 뒤의 값을 noise seed 40개에서 구한
                    중앙값이다. consistent한 필터라면 NEES의 중앙값은 2.37이다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("heading error", "heading 오차")}</th>
                    <th>{t("position error, σ = 0.15 rad", "위치 오차, σ = 0.15 rad")}</th>
                    <th>{t("NEES, σ = 0.15 rad", "NEES, σ = 0.15 rad")}</th>
                    <th>{t("position error, σ = error", "위치 오차, σ = 오차")}</th>
                    <th>{t("NEES, σ = error", "NEES, σ = 오차")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>0°</td><td>0.07 m</td><td>2.3</td><td>0.07 m</td><td>2.3</td></tr>
                    <tr><td>60°</td><td>0.09 m</td><td>4.5</td><td>0.07 m</td><td>2.4</td></tr>
                    <tr><td>120°</td><td>0.17 m</td><td>10.4</td><td>0.07 m</td><td>2.3</td></tr>
                    <tr><td>179°</td><td>0.35 m</td><td>42.3</td><td>0.10 m</td><td>5.6</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The damage comes from the covariance that was declared too small, which gives the wrong start
                        pose too much weight. The heading error alone does not disturb the linearization, because{" "}
                        <InlineMath math="H_m"/> does not contain <InlineMath math="\theta"/> and the bearing is linear
                        in it. Only near 180° does the noise push some innovations across the wrapping limit. An error
                        of the position does change <InlineMath math="H_m"/>, and more so for close landmarks.
                    </p>
                    <p>
                        In all runs the later measurements repair the estimate. After five more steps the median NEES
                        is between 2.1 and 3.4. This recovery depends on the ids. If the landmark has to be chosen from the predicted
                        pose, a wrong prediction leads to wrong pairs, and these support the wrong prediction.
                    </p>
                </>}
                ko={<>
                    <p>
                        결과가 나빠지는 원인은 너무 작게 선언한 covariance다. 틀린 start pose에 지나치게 큰 weight가 실린다. heading 오차 자체는 선형화를 망치지 않는다.{" "}
                        <InlineMath math="H_m"/>에는 <InlineMath math="\theta"/>가 없고 bearing은 <InlineMath math="\theta"/>에 대해
                        선형이기 때문이다. 180° 근처에서만 noise 때문에 일부 innovation이 wrap의 경계를 넘는다. 위치의 오차는 <InlineMath math="H_m"/>을
                        바꾸며, landmark가 가까울수록 그 영향이 크다.
                    </p>
                    <p>
                        모든 실행에서 그 뒤의 측정이 추정을 바로잡았다. 다섯 스텝 뒤 NEES의 중앙값은 2.1과 3.4 사이다. 이렇게 회복하는 것은 id가 있기 때문이다. 예측한 pose를
                        보고 landmark를 골라야 한다면, 틀린 예측이 틀린 짝을 낳고 그 짝이 다시 틀린 예측을 뒷받침한다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>The state is one pose and one 3 × 3 matrix. The map is an array of positions, indexed by id.</p>}
                ko={<p>상태는 pose 하나와 3 × 3 행렬 하나다. 지도는 id로 찾는 위치의 배열이다.</p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Start from the given pose. Its covariance has to cover the actual error. Zero means that the
                        pose is known exactly.</li>
                    <li>Predict with the odometry. The Jacobians are evaluated at the pose before the motion.</li>
                    <li>Collect all observations of the step. The id selects the landmark.</li>
                    <li>Compute the gain. <InlineMath math="S"/> is positive definite because{" "}
                        <InlineMath math="R"/> is, so the Cholesky factorization exists and no inverse is formed.</li>
                    <li>Correct the pose and wrap the heading.</li>
                    <li>Update the covariance in the Joseph form. It equals <InlineMath math="(I - KH)P"/> for the
                        exact gain and remains symmetric and positive semidefinite under rounding errors.</li>
                </ol>}
                ko={<ol>
                    <li>주어진 pose에서 시작한다. covariance는 실제 오차를 포함할 만큼 커야 한다. 0으로 두면 pose를 정확히 안다는 뜻이다.</li>
                    <li>odometry로 예측한다. Jacobian은 움직이기 전의 pose에서 계산한다.</li>
                    <li>그 스텝의 관측을 모두 모은다. id로 landmark를 찾는다.</li>
                    <li>gain을 구한다. <InlineMath math="R"/>이 positive definite이므로 <InlineMath math="S"/>도 그렇고, Cholesky 분해가 항상
                        존재한다. 역행렬은 만들지 않는다.</li>
                    <li>pose를 보정하고 heading을 wrap한다.</li>
                    <li>covariance를 Joseph form으로 갱신한다. gain이 정확하면 <InlineMath math="(I - KH)P"/>와 같고, 반올림 오차가 있어도
                        대칭이면서 positive semidefinite로 유지된다.</li>
                </ol>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    The posts are the known landmarks, and the ellipse is the 2σ region of the position. It is large
                    at the start and shrinks at the first observation. Draw a wall between the robot and a landmark in{" "}
                    <code>loop01_ring</code>: with one landmark in view the ellipse grows, and it becomes
                    long and thin across the line to the landmark that is still visible.
                </p>}
                ko={<p>
                    기둥은 위치를 아는 landmark이고, 타원은 위치의 2σ 영역이다. 타원은 처음에 크고 첫 관측에서 바로 줄어든다. <code>loop01_ring</code>에서 로봇과
                    landmark 사이에 벽을 그려 본다. landmark가 하나만 보이는 동안 타원이 커지고, 남은 landmark로 향하는 직선에 수직인 방향으로 길고 가늘어진다.
                </p>}
            />
            <SandboxScene
                presets={[{name: "loop01_ring"}, {name: "office01_landmarks"}]}
                run={runEkfLocalization}
                params={{
                    x0: 0.875, y0: 4.625, theta_deg: 0, start_sigma_xy: 0.3, start_sigma_theta: 0.15,
                    sigma_xy: 0.05, sigma_theta: 0.035, sigma_range: 0.05, sigma_bearing: 0.03,
                }}
                chips={[
                    {key: "start_sigma_xy", values: [0.3, 1, 0]}, {key: "start_sigma_theta", values: [0.15, 0.5, 0]},
                    {key: "sigma_xy", values: [0.05, 0.2, 0]}, {key: "sigma_theta", values: [0.035, 0.15, 0]},
                ]}
                label={t("EKF localization on a known landmark map", "알려진 landmark map에서의 EKF localization")}
            />

            <h2>{t("Implementation", "Implementation")}</h2>
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/filtering/ekf_localization.py", pyImpl), file("python/slam/core/pose_gaussian.py", pyCore),
                ]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/filtering/ekf_localization.hpp", cppHeader),
                    file("cpp/src/filtering/ekf_localization.cpp", cppImpl),
                    file("cpp/src/core/pose_gaussian.cpp", cppCore),
                ]},
            ]}/>

            <h2>{t("References", "References")}</h2>
            <ol>
                <li>
                    R. E. Kalman,{" "}
                    <a href="https://doi.org/10.1115/1.3662552" target="_blank" rel="noopener noreferrer">
                        <em>A New Approach to Linear Filtering and Prediction Problems</em>
                    </a>,
                    Journal of Basic Engineering 82(1):35–45, 1960.
                </li>
                <li>
                    J. J. Leonard, H. F. Durrant-Whyte,{" "}
                    <a href="https://doi.org/10.1109/70.88147" target="_blank" rel="noopener noreferrer">
                        <em>Mobile Robot Localization by Tracking Geometric Beacons</em>
                    </a>,
                    IEEE Transactions on Robotics and Automation 7(3):376–382, 1991 — an EKF that matches observed
                    beacons with a map.
                </li>
                <li>
                    S. Thrun, W. Burgard, D. Fox,{" "}
                    <a href="https://mitpress.mit.edu/9780262201629/probabilistic-robotics/" target="_blank" rel="noopener noreferrer">
                        <em>Probabilistic Robotics</em>
                    </a>,
                    MIT Press, 2005 — Sections 3.2 and 3.3: Kalman filter and EKF. Section 7.4: EKF localization.
                </li>
            </ol>
        </>
    )
}

export default EkfLocalizationPage
