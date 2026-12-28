import {T, useLang, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import ErrorStateDemo from "../../../components/panels/inertial/ErrorStateDemo";
import pyCore from "../../../../../python/slam/core/error_state.py?raw";
import pyFilter from "../../../../../python/slam/inertial/error_state_kf.py?raw";
import cppCore from "../../../../../cpp/src/core/error_state.cpp?raw";
import cppHeader from "../../../../../cpp/include/slam/inertial/error_state_kf.hpp?raw";
import cppFilter from "../../../../../cpp/src/inertial/error_state_kf.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `# 1 propagation, for each pair of IMU samples
x = strapdown step with the mean reading minus the biases
P = F P F^T + Q

# 2 gate, for each feature of a camera frame
keep it if r^T (H P H^T + R)^-1 r <= quantile of chi-square

# 3 iterated update
L = square root of P                       # P = L L^T
x_j = x
repeat at most n times:
    e = x_j [-] x                          # 4 distance from the prior
    J^-1 = blockdiag(Jr(e_theta), I)
    L_j = J^-1 L
    Lam, b = sums of H^T R^-1 H and H^T R^-1 r at x_j        # 5
    M = I + L_j^T Lam L_j                  # 6 solve
    delta = L_j M^-1 L_j^T (b + Lam J^-1 e) - J^-1 e
    x_j = x_j [+] delta
    stop if every |delta_i| <= tolerance
G = blockdiag(Jr(delta_theta), I)          # 7 covariance and reset
P = G L_j M^-1 L_j^T G^T
x = x_j`

const KalmanFilterLink = () => {
    const {lang} = useLang()
    return (
        <a href={`https://robotics-study.github.io/control_and_optimizatin_basic/algo/kalman-filter${lang === "ko" ? "?lang=ko" : ""}`}
           target="_blank" rel="noopener noreferrer">Kalman filter</a>
    )
}

const ErrorStatePage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The position integrated from an IMU drifts, so a second sensor has to correct it. A Kalman filter
                    does this, but its covariance matrix describes a vector, and an orientation is not a vector. The
                    error-state Kalman filter keeps the orientation as a rotation matrix and estimates the small error of
                    the state, which is a vector. This page derives the dynamics of this error, the update and its
                    reset, and proves that the iterated update is the Gauss-Newton method. The linear{" "}
                    <KalmanFilterLink/> and its extension to nonlinear models (<PageLink slug="ekf_localization"/>) are
                    assumed to be known. The integration comes from <PageLink slug="imu_model"/>.
                </p>}
                ko={<p>
                    IMU를 적분한 위치에는 drift가 생기므로 다른 센서로 보정해야 한다. 이 일을 하는 것이 Kalman filter인데, Kalman filter의 covariance 행렬은 벡터에 대한 것이고
                    자세는 벡터가 아니다. error-state Kalman filter는 자세를 회전행렬로 두고, 상태의 작은 오차를 벡터로 추정한다. 이 페이지에서는 이 오차의 dynamics와 update,
                    reset을 유도하고, iterated update가 Gauss-Newton 방법임을 증명한다. linear <KalmanFilterLink/>와 이를 nonlinear 모델로 확장한{" "}
                    <PageLink slug="ekf_localization"/>은 안다고 가정한다. 적분은 <PageLink slug="imu_model"/>에서 유도했다.
                </p>}
            />

            <h2>{t("The State and Its Error", "상태와 오차")}</h2>
            <T
                en={<p>
                    The state collects the motion of the body, the two IMU biases and gravity. The estimate{" "}
                    <InlineMath math="\hat x"/> is called the <strong>nominal state</strong>. The error{" "}
                    <InlineMath math="\delta x"/> has 18 components and connects the estimate with the true state:
                </p>}
                ko={<p>
                    상태는 body의 움직임, IMU의 두 bias, 중력가속도로 이루어진다. 추정값 <InlineMath math="\hat x"/>을 <strong>nominal state</strong>라고 한다.
                    오차 <InlineMath math="\delta x"/>는 18차원이며 추정값과 실제 상태를 다음과 같이 잇는다.
                </p>}
            />
            <BlockMath math="\begin{gathered} x = (R, p, v, b_g, b_a, g), \qquad \delta x = (\delta\theta, \delta p, \delta v, \delta b_g, \delta b_a, \delta g), \\[4pt] x = \hat x \boxplus \delta x: \quad R = \hat R \operatorname{Exp}(\delta\theta), \quad p = \hat p + \delta p, \quad \ldots, \quad g = \hat g + \delta g, \\[4pt] x \boxminus \hat x = \bigl(\operatorname{Log}(\hat R^\top R),\ p - \hat p,\ \ldots,\ g - \hat g\bigr) \end{gathered}"/>
            <Terms items={[
                ["R,\\ p,\\ v", t("new term: orientation, position and velocity of the body in the world", "새로 추가된 항. world에서 본 body의 자세, 위치, 속도")],
                ["b_g,\\ b_a", t("new term: biases of the gyroscope and the accelerometer", "새로 추가된 항. gyroscope와 accelerometer의 bias")],
                ["g", t("new term: gravity as a vector in world axes", "새로 추가된 항. world 좌표로 나타낸 중력가속도 벡터")],
                ["\\hat{\\ }", t("marks the estimate", "추정값을 나타낸다")],
                ["\\delta\\theta", t("new term: orientation error as a rotation vector in body axes", "새로 추가된 항. body 좌표의 rotation vector로 나타낸 자세 오차")],
                ["\\boxplus,\\ \\boxminus", t("new term: add an error to a state, and give the error between two states", "새로 추가된 항. 상태에 오차를 더하는 연산과, 두 상태 사이의 오차를 구하는 연산")],
                ["\\operatorname{Exp},\\ \\operatorname{Log}", <T en={<>new term: exponential and logarithm of rotations (<PageLink slug="lie_groups"/>)</>} ko={<>새로 추가된 항. 회전의 exponential과 logarithm (<PageLink slug="lie_groups"/>)</>}/>],
            ]}/>
            <T
                en={<p>
                    The error is a vector of the smallest possible size, three numbers for a rotation, and it stays near
                    zero, far from the angle <InlineMath math="\pi"/> at which rotation vectors become ambiguous. The
                    filter keeps the mean of the error at zero and stores its covariance{" "}
                    <InlineMath math="P"/>. A quantity that is known exactly, such as gravity in most applications, is
                    represented by zero rows and columns of <InlineMath math="P"/>.
                </p>}
                ko={<p>
                    회전의 오차를 세 수로 나타내므로 이 벡터의 차원은 최소다. 또한 오차가 0 근처에 머물기 때문에 rotation vector가 유일하지 않은 각 <InlineMath math="\pi"/>에서 멀리
                    떨어져 있다. filter는 오차의 평균을 0으로 유지하고 covariance <InlineMath math="P"/>를 저장한다. 중력처럼 정확히 안다고 보는 값은{" "}
                    <InlineMath math="P"/>에서 해당하는 행과 열을 0으로 둔다.
                </p>}
            />

            <h2>{t("Error Dynamics", "Error dynamics")}</h2>
            <T
                en={<p>
                    Between two camera frames the nominal state follows the IMU. The true state follows the same
                    equations with the true biases and without noise. To first order, the difference satisfies a linear
                    differential equation:
                </p>}
                ko={<p>
                    카메라 frame 사이에서 nominal state는 IMU를 적분해 구한다. 실제 상태는 실제 bias를 넣고 noise를 뺀 같은 방정식을 따른다. 둘의 차이는 1차까지 다음의 linear
                    미분방정식을 만족한다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \delta\dot\theta &= -[\hat\omega]_\times\,\delta\theta - \delta b_g - n_g, \\ \delta\dot v &= -\hat R\,[\hat a]_\times\,\delta\theta - \hat R\,\delta b_a - \hat R\,n_a + \delta g, \\ \delta\dot p &= \delta v, \qquad \delta\dot b_g = n_{bg}, \qquad \delta\dot b_a = n_{ba}, \qquad \delta\dot g = 0 \end{aligned}"/>
            <Terms items={[
                ["\\hat\\omega = \\tilde\\omega - \\hat b_g", t("new term: angular rate used by the filter, the reading minus the estimated bias", "새로 추가된 항. filter가 쓰는 각속도. 측정값에서 추정한 bias를 뺀다")],
                ["\\hat a = \\tilde a - \\hat b_a", t("new term: specific force used by the filter", "새로 추가된 항. filter가 쓰는 specific force")],
                ["\\delta\\theta,\\ \\delta p,\\ \\delta v", t("errors of orientation, position and velocity", "자세, 위치, 속도의 오차")],
                ["\\delta b_g,\\ \\delta b_a,\\ \\delta g", t("new term: errors of the biases and of gravity", "새로 추가된 항. 두 bias와 중력가속도의 오차")],
                ["n_g,\\ n_a,\\ n_{bg},\\ n_{ba}", t("new term: white noise of the readings and of the bias random walks", "새로 추가된 항. 측정값의 white noise와 bias random walk의 white noise")],
                ["[\\,\\cdot\\,]_\\times", t("new term: skew-symmetric matrix of the cross product", "새로 추가된 항. 외적을 나타내는 skew-symmetric matrix")],
            ]}/>
            <T
                en={<p>
                    The term <InlineMath math="-\hat R[\hat a]_\times \delta\theta"/> couples the tilt with the velocity.
                    At rest it equals <InlineMath math="g"/> times the tilt, which causes the cubic growth of the
                    position error. The same term makes the tilt and the gyroscope bias observable from position
                    measurements. Heading errors enter only if the robot has a horizontal acceleration.
                </p>}
                ko={<p>
                    <InlineMath math="-\hat R[\hat a]_\times \delta\theta"/> 항은 기울기를 속도와 잇는다. 정지 상태에서는 기울기의 <InlineMath math="g"/>배이고, 위치 오차가
                    시간의 세제곱으로 커지는 원인이 된다. 반대로 위치 측정에서 기울기와 gyroscope bias를 관측할 수 있는 것도 이 항 덕분이다. heading 오차는 로봇에 수평 가속도가 있을
                    때만 이 항에 나타난다.
                </p>}
            />
            <Proof title={t("Derivation of the error dynamics", "Error dynamics의 유도")}>
                <T
                    en={<p>
                        Step 1, orientation. From the measurement model, the true rate is{" "}
                        <InlineMath math="\omega = \hat\omega - \delta b_g - n_g"/>. Differentiate{" "}
                        <InlineMath math="E = \operatorname{Exp}(\delta\theta) = \hat R^\top R"/>:
                    </p>}
                    ko={<p>
                        1단계, 자세. measurement model에서 실제 각속도는 <InlineMath math="\omega = \hat\omega - \delta b_g - n_g"/>이다.{" "}
                        <InlineMath math="E = \operatorname{Exp}(\delta\theta) = \hat R^\top R"/>을 미분한다.
                    </p>}
                />
                <BlockMath math="\dot E = \dot{\hat R}^\top R + \hat R^\top \dot R = -[\hat\omega]_\times E + E\,[\omega]_\times"/>
                <T
                    en={<p>Insert <InlineMath math="E \approx I + [\delta\theta]_\times"/> and drop products of small terms:</p>}
                    ko={<p><InlineMath math="E \approx I + [\delta\theta]_\times"/>를 넣고 작은 값끼리의 곱을 버린다.</p>}
                />
                <BlockMath math="\begin{aligned} [\delta\dot\theta]_\times &= [\delta\theta]_\times[\hat\omega]_\times - [\hat\omega]_\times[\delta\theta]_\times - [\delta b_g + n_g]_\times \\ &= [\delta\theta \times \hat\omega]_\times - [\delta b_g + n_g]_\times \end{aligned}"/>
                <T
                    en={<p>
                        The last step uses the identity <InlineMath math="[x]_\times[y]_\times - [y]_\times[x]_\times = [x \times y]_\times"/>.
                        With <InlineMath math="\delta\theta \times \hat\omega = -[\hat\omega]_\times\delta\theta"/> the first
                        equation follows.
                    </p>}
                    ko={<p>
                        마지막 단계에서 <InlineMath math="[x]_\times[y]_\times - [y]_\times[x]_\times = [x \times y]_\times"/>를 썼다.{" "}
                        <InlineMath math="\delta\theta \times \hat\omega = -[\hat\omega]_\times\delta\theta"/>이므로 첫 식을 얻는다.
                    </p>}
                />
                <T
                    en={<p>
                        Step 2, velocity. The true force is <InlineMath math="\hat a - \delta b_a - n_a"/>. Subtract the
                        nominal equation from the true one:
                    </p>}
                    ko={<p>
                        2단계, 속도. 실제 힘은 <InlineMath math="\hat a - \delta b_a - n_a"/>이다. 실제 상태의 방정식에서 nominal state의 방정식을 뺀다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \delta\dot v &= \hat R\,(I + [\delta\theta]_\times)(\hat a - \delta b_a - n_a) + g - \hat R\,\hat a - \hat g \\ &\approx \hat R\,[\delta\theta]_\times\,\hat a - \hat R\,(\delta b_a + n_a) + \delta g \end{aligned}"/>
                <T
                    en={<p>
                        With <InlineMath math="[\delta\theta]_\times \hat a = -[\hat a]_\times \delta\theta"/> the second
                        equation follows. The remaining equations are linear already. ∎
                    </p>}
                    ko={<p>
                        <InlineMath math="[\delta\theta]_\times \hat a = -[\hat a]_\times \delta\theta"/>이므로 둘째 식을 얻는다. 나머지 식은 처음부터 linear다. ∎
                    </p>}
                />
            </Proof>

            <h2>{t("Propagation of the Covariance", "Covariance의 propagation")}</h2>
            <T
                en={<p>
                    The filter works in discrete steps. Instead of discretizing the differential equation, the
                    implementation differentiates the integration step itself, so that the matrix{" "}
                    <InlineMath math="F"/> belongs exactly to the integration that moves the nominal state. With the mean
                    rate <InlineMath math="\bar\omega"/> and the mean force <InlineMath math="\bar f"/> of the interval:
                </p>}
                ko={<p>
                    filter는 이산 스텝으로 동작한다. 이 구현은 미분방정식을 이산화하지 않고 적분 스텝 자체를 미분한다. 그래서 행렬 <InlineMath math="F"/>는 nominal state를 옮기는
                    적분과 정확히 짝을 이룬다. 구간의 평균 각속도 <InlineMath math="\bar\omega"/>와 평균 힘 <InlineMath math="\bar f"/>로 쓰면 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \delta\theta' &= \operatorname{Exp}(\bar\omega\Delta t)^\top \delta\theta - J_r(\bar\omega\Delta t)\,\Delta t\,\delta b_g, \\ \delta v' &= \delta v - \Delta t\,\hat R\,[E\bar f]_\times\,\delta\theta + \tfrac12\Delta t^2\,\hat R E\,[\bar f]_\times J_r(\tfrac12\bar\omega\Delta t)\,\delta b_g \\ &\quad - \Delta t\,\hat R E\,\delta b_a + \Delta t\,\delta g, \\ \delta p' &= \delta p + \Delta t\,\delta v + \tfrac12\Delta t\,(\delta v' - \delta v), \\ P' &= F P F^\top + Q \end{aligned}"/>
            <Terms items={[
                ["\\delta\\theta',\\ \\delta v',\\ \\delta p'", t("new term: errors after the step", "새로 추가된 항. 스텝 뒤의 오차")],
                ["E = \\operatorname{Exp}(\\tfrac12\\bar\\omega\\Delta t)", t("new term: rotation from the start to the middle of the interval", "새로 추가된 항. 구간의 시작에서 가운데까지의 회전")],
                ["J_r", t("new term: right Jacobian of rotations", "새로 추가된 항. 회전의 right Jacobian")],
                ["\\Delta t", t("new term: time between the two samples", "새로 추가된 항. 두 sample 사이의 시간")],
                ["F", t("new term: 18 × 18 matrix of the linear map from the errors before the step to those after it", "새로 추가된 항. 스텝 전의 오차를 스텝 뒤의 오차로 옮기는 18 × 18 행렬")],
                ["P,\\ P'", t("new term: covariance of the error before and after the step", "새로 추가된 항. 스텝 전과 후의 오차 covariance")],
                ["Q", t("new term: covariance added by the noise during the step", "새로 추가된 항. 스텝 동안 noise가 더하는 covariance")],
            ]}/>
            <T
                en={<p>
                    The right Jacobian appears because a change of the bias changes the argument of the exponential:{" "}
                    <InlineMath math="\operatorname{Exp}(\phi + \epsilon) \approx \operatorname{Exp}(\phi)\operatorname{Exp}(J_r(\phi)\epsilon)"/>.
                    The noise of three equal gyroscopes is isotropic, and a rotation does not change an isotropic
                    covariance. The blocks of <InlineMath math="Q"/> are therefore multiples of the identity:
                </p>}
                ko={<p>
                    bias가 바뀌면 exponential의 인자가 바뀌므로 right Jacobian이 나타난다. 곧{" "}
                    <InlineMath math="\operatorname{Exp}(\phi + \epsilon) \approx \operatorname{Exp}(\phi)\operatorname{Exp}(J_r(\phi)\epsilon)"/>이다. 세 축의
                    noise가 같으면 covariance가 isotropic이고, isotropic covariance는 회전해도 변하지 않는다. 그래서 <InlineMath math="Q"/>의 블록은 모두 단위행렬의 배수다.
                </p>}
            />
            <BlockMath math="\begin{gathered} Q_{\theta\theta} = \sigma_g^2\Delta t\,I, \qquad Q_{vv} = \sigma_a^2\Delta t\,I, \qquad Q_{pv} = \tfrac12\sigma_a^2\Delta t^2\,I, \qquad Q_{pp} = \tfrac14\sigma_a^2\Delta t^3\,I, \\[4pt] Q_{b_g b_g} = \sigma_{bg}^2\Delta t\,I, \qquad Q_{b_a b_a} = \sigma_{ba}^2\Delta t\,I \end{gathered}"/>
            <Terms items={[
                ["Q_{ij}", t("3 × 3 block of Q for the parts i and j of the error. All blocks not listed are zero", "Q에서 오차의 성분 i와 j에 해당하는 3 × 3 블록. 적지 않은 블록은 0이다")],
                ["\\sigma_g,\\ \\sigma_a", t("new term: noise densities of the gyroscope and the accelerometer", "새로 추가된 항. gyroscope와 accelerometer의 noise density")],
                ["\\sigma_{bg},\\ \\sigma_{ba}", t("new term: densities of the bias random walks", "새로 추가된 항. bias random walk의 density")],
                ["\\Delta t,\\ I", t("time between the two samples, 3 × 3 identity matrix", "두 sample 사이의 시간, 3 × 3 단위행렬")],
            ]}/>
            <T
                en={<p>
                    The mean force carries a noise of variance <InlineMath math="\sigma_a^2/\Delta t"/>. The velocity
                    receives it times <InlineMath math="\Delta t"/> and the position times{" "}
                    <InlineMath math="\tfrac12\Delta t^2"/>, which gives the three accelerometer blocks. After 10 s at
                    rest, repeated propagation reproduces the closed-form standard deviations of the previous page within
                    0.1%.
                </p>}
                ko={<p>
                    평균 힘에는 variance가 <InlineMath math="\sigma_a^2/\Delta t"/>인 noise가 섞인다. 이 noise에 속도에서는 <InlineMath math="\Delta t"/>가,
                    위치에서는 <InlineMath math="\tfrac12\Delta t^2"/>이 곱해져 accelerometer의 세 블록이 나온다. 정지 상태에서 10초 동안 propagation을 되풀이한 결과는 앞
                    페이지의 closed form 표준편차와 0.1% 안에서 일치한다.
                </p>}
            />

            <h2>{t("The Update", "Update")}</h2>
            <T
                en={<p>
                    A measurement <InlineMath math="z"/> depends on the state through a function{" "}
                    <InlineMath math="h"/>. Its derivative is taken with respect to the error, at zero error:
                </p>}
                ko={<p>
                    측정 <InlineMath math="z"/>는 함수 <InlineMath math="h"/>를 거쳐 상태에 의존한다. 미분은 오차에 대해, 오차가 0인 점에서 한다.
                </p>}
            />
            <BlockMath math="\begin{gathered} z = h(x) + n, \quad n \sim \mathcal N(0, V), \qquad r = z - h(\hat x), \qquad H = \left.\frac{\partial h(\hat x \boxplus \delta)}{\partial \delta}\right|_{\delta = 0}, \\[4pt] K = P H^\top (H P H^\top + V)^{-1}, \qquad \delta = K r, \qquad P_\delta = (I - KH)P \end{gathered}"/>
            <Terms items={[
                ["z,\\ h", t("new term: measurement and the function that predicts it", "새로 추가된 항. 측정과 이를 예측하는 함수")],
                ["n,\\ V", t("new term: measurement noise and its covariance", "새로 추가된 항. 측정 noise와 그 covariance")],
                ["r", t("new term: innovation, the measurement minus the prediction", "새로 추가된 항. innovation. 측정에서 예측을 뺀 값")],
                ["H", t("new term: derivative of the prediction with respect to the error", "새로 추가된 항. 예측을 오차로 미분한 행렬")],
                ["K", t("new term: Kalman gain", "새로 추가된 항. Kalman gain")],
                ["\\delta", t("new term: estimated error", "새로 추가된 항. 추정한 오차")],
                ["P,\\ P_\\delta", t("covariance of the error before and after the measurement", "측정 전과 후의 오차 covariance")],
            ]}/>
            <T
                en={<p>
                    For a camera, one measurement is the pixel of a point <InlineMath math="X"/> with a known position.
                    In body axes the point is <InlineMath math="y = R^\top(X - p)"/>. An orientation error changes it by{" "}
                    <InlineMath math="[y]_\times\delta\theta"/>, a position error by{" "}
                    <InlineMath math="-R^\top \delta p"/>. The chain rule with the projection gives a 2 × 18 matrix in
                    which only the first six columns are nonzero:
                </p>}
                ko={<p>
                    카메라에서는 위치를 아는 점 <InlineMath math="X"/>의 픽셀이 측정 하나다. body 좌표에서 이 점은 <InlineMath math="y = R^\top(X - p)"/>이다. 자세 오차는
                    이 값을 <InlineMath math="[y]_\times\delta\theta"/>만큼, 위치 오차는 <InlineMath math="-R^\top \delta p"/>만큼 바꾼다. projection의
                    미분을 곱하면 앞의 여섯 열만 0이 아닌 2 × 18 행렬을 얻는다.
                </p>}
            />
            <BlockMath math="H = \frac{\partial \pi}{\partial q}\,R_{bc}^\top \begin{bmatrix} [y]_\times & -\hat R^\top & 0 & 0 & 0 & 0 \end{bmatrix}, \qquad q = R_{bc}^\top (y - t_{bc})"/>
            <Terms items={[
                ["y", t("new term: point in body axes", "새로 추가된 항. body 좌표의 점")],
                ["q", t("new term: point in the camera frame", "새로 추가된 항. 카메라 좌표의 점")],
                ["R_{bc},\\ t_{bc}", t("new term: known pose of the camera on the body", "새로 추가된 항. body에 달린 카메라의 pose. 아는 값이다")],
                ["\\partial\\pi/\\partial q", <T en={<>new term: 2 × 3 derivative of the projection (<PageLink slug="camera_model"/>)</>} ko={<>새로 추가된 항. projection의 2 × 3 미분 (<PageLink slug="camera_model"/>)</>}/>],
                ["\\hat R", t("new term: estimated orientation of the body", "새로 추가된 항. 추정한 body의 자세")],
            ]}/>
            <T
                en={<p>
                    Velocity, biases and gravity do not appear in <InlineMath math="H"/>. They are corrected all the same,
                    because the propagation has correlated them with the pose in <InlineMath math="P"/>.
                </p>}
                ko={<p>
                    속도, bias, 중력은 <InlineMath math="H"/>에 나타나지 않는다. 그래도 propagation을 거치면서 <InlineMath math="P"/> 안에서 pose와 상관관계가 생기므로 함께
                    보정된다.
                </p>}
            />

            <h2>{t("The Reset", "Reset")}</h2>
            <T
                en={<p>
                    After the update the estimated error is moved into the nominal state,{" "}
                    <InlineMath math="\hat x^+ = \hat x \boxplus \delta"/>, and the mean of the error returns to zero. The
                    error is now measured from a different orientation, so its covariance has to be expressed in the new
                    axes:
                </p>}
                ko={<p>
                    update 뒤에는 추정한 오차를 nominal state로 옮기고(<InlineMath math="\hat x^+ = \hat x \boxplus \delta"/>), 오차의 평균은 다시 0이 된다. 이제 오차를 재는
                    기준 자세가 달라졌으므로 covariance도 새 기준에 맞게 바꾸어야 한다.
                </p>}
            />
            <BlockMath math="P^+ = G\,P_\delta\,G^\top, \qquad G = \begin{bmatrix} J_r(\delta\theta) & 0 \\ 0 & I_{15} \end{bmatrix}"/>
            <Terms items={[
                ["P_\\delta", t("covariance after the measurement, relative to the old nominal state", "이전 nominal state를 기준으로 한, 측정 뒤의 covariance")],
                ["P^+", t("new term: covariance relative to the new nominal state", "새로 추가된 항. 새 nominal state를 기준으로 한 covariance")],
                ["G", t("new term: Jacobian of the reset", "새로 추가된 항. reset의 Jacobian")],
                ["\\delta\\theta", t("estimated orientation error that was moved into the state", "상태로 옮긴 자세 오차의 추정값")],
                ["J_r", t("right Jacobian of rotations", "회전의 right Jacobian")],
            ]}/>
            <Proof title={t("Derivation of the reset", "Reset의 유도")}>
                <T
                    en={<p>
                        Let the true error relative to the old state be <InlineMath math="\delta\theta + \epsilon"/>, where{" "}
                        <InlineMath math="\epsilon"/> is the remaining estimation error with the covariance{" "}
                        <InlineMath math="P_\delta"/>. The new error <InlineMath math="\delta\theta^+"/> describes the same
                        true orientation:
                    </p>}
                    ko={<p>
                        이전 상태를 기준으로 한 실제 오차를 <InlineMath math="\delta\theta + \epsilon"/>이라고 하자. <InlineMath math="\epsilon"/>은 추정하고 남은
                        오차이고 covariance는 <InlineMath math="P_\delta"/>다. 새 오차 <InlineMath math="\delta\theta^+"/>는 같은 실제 자세를 나타낸다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \hat R\operatorname{Exp}(\delta\theta)\operatorname{Exp}(\delta\theta^+) &= \hat R\operatorname{Exp}(\delta\theta + \epsilon) \\ &\approx \hat R\operatorname{Exp}(\delta\theta)\operatorname{Exp}\bigl(J_r(\delta\theta)\,\epsilon\bigr) \end{aligned}"/>
                <T
                    en={<p>
                        Hence <InlineMath math="\delta\theta^+ \approx J_r(\delta\theta)\,\epsilon"/>. The other parts of the
                        state are vectors, for which the new error equals the old remaining error. ∎
                    </p>}
                    ko={<p>
                        따라서 <InlineMath math="\delta\theta^+ \approx J_r(\delta\theta)\,\epsilon"/>이다. 상태의 나머지 성분은 벡터이므로 새 오차는 남은 오차와 같다. ∎
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    Solà (2017) gives the first two terms of this matrix,{" "}
                    <InlineMath math="I - \tfrac12[\delta\theta]_\times"/>. For corrections of a fraction of a degree the
                    reset is often omitted. For the 20° correction of the demo, <InlineMath math="G"/> rotates the
                    covariance by about 10° and matters.
                </p>}
                ko={<p>
                    Solà(2017)에는 이 행렬의 처음 두 항 <InlineMath math="I - \tfrac12[\delta\theta]_\times"/>가 나온다. 보정량이 1°보다 훨씬 작으면 reset을 생략하는 경우도
                    많다. 데모처럼 20°를 보정할 때는 <InlineMath math="G"/>가 covariance를 10°쯤 돌리므로 생략할 수 없다.
                </p>}
            />

            <h2>{t("The Iterated Update", "Iterated update")}</h2>
            <T
                en={<p>
                    The update above linearizes <InlineMath math="h"/> once, at the predicted state. If the prediction is
                    poor, the linearization is wrong, and the correction ends at a wrong state with a small covariance. The{" "}
                    <strong>iterated</strong> update linearizes again at the corrected state. The prior must stay the same
                    during these iterations, since the measurement may be counted only once. The quantity to minimize is
                    the negative logarithm of the posterior:
                </p>}
                ko={<p>
                    위의 update는 예측한 상태에서 <InlineMath math="h"/>를 한 번만 linearize한다. 예측이 크게 틀리면 linearization도 맞지 않아, 틀린 상태로 옮겨 가면서 covariance는
                    작아진다. <strong>iterated</strong> update는 보정한 상태에서 다시 linearize한다. 측정은 한 번만 반영해야 하므로 반복하는 동안 prior는 그대로 둔다. 최소화할 값은
                    posterior의 negative logarithm이다.
                </p>}
            />
            <BlockMath math="C(x) = \tfrac12 \bigl\lVert x \boxminus \hat x \bigr\rVert^2_{P^{-1}} + \tfrac12 \bigl\lVert z - h(x) \bigr\rVert^2_{V^{-1}}"/>
            <Terms items={[
                ["C(x)", t("new term: negative log posterior, up to a constant", "새로 추가된 항. 상수를 뺀 negative log posterior")],
                ["\\hat x,\\ P", t("predicted state and its covariance, the prior", "예측한 상태와 covariance. prior다")],
                ["z,\\ h,\\ V", t("measurement, its prediction function and its covariance", "측정, 예측하는 함수, 측정의 covariance")],
                ["\\lVert u \\rVert^2_{W}", <T en={<>new term: weighted square <InlineMath math="u^\top W u"/></>} ko={<>새로 추가된 항. weight를 넣은 제곱 <InlineMath math="u^\top W u"/></>}/>],
            ]}/>
            <T
                en={<p>
                    Let <InlineMath math="x_j"/> be the current iterate, <InlineMath math="e = x_j \boxminus \hat x"/> its
                    distance from the prior, and <InlineMath math="r_j"/>, <InlineMath math="H_j"/> the residual and the
                    derivative at <InlineMath math="x_j"/>. The next increment is
                </p>}
                ko={<p>
                    지금의 iterate를 <InlineMath math="x_j"/>, prior에서 떨어진 정도를 <InlineMath math="e = x_j \boxminus \hat x"/>, <InlineMath math="x_j"/>에서
                    구한 residual과 미분을 <InlineMath math="r_j"/>, <InlineMath math="H_j"/>라고 하자. 다음 증분은 아래와 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} J = \begin{bmatrix} J_r^{-1}(e_\theta) & 0 \\ 0 & I \end{bmatrix}, \qquad P_j = J^{-1} P J^{-\top}, \qquad A_j = P_j^{-1} + H_j^\top V^{-1} H_j, \\[4pt] \delta = A_j^{-1}\bigl(H_j^\top V^{-1} r_j - P_j^{-1} J^{-1} e\bigr), \qquad x_{j+1} = x_j \boxplus \delta \end{gathered}"/>
            <Terms items={[
                ["x_j,\\ x_{j+1}", t("new term: current and next iterate", "새로 추가된 항. 지금의 iterate와 다음 iterate")],
                ["e,\\ e_\\theta", t("new term: error of the iterate relative to the prior, and its orientation part", "새로 추가된 항. prior를 기준으로 한 iterate의 오차와 그 자세 성분")],
                ["J", <T en={<>new term: derivative of <InlineMath math="(x_j \boxplus \delta) \boxminus \hat x"/> with respect to <InlineMath math="\delta"/></>} ko={<>새로 추가된 항. <InlineMath math="(x_j \boxplus \delta) \boxminus \hat x"/>를 <InlineMath math="\delta"/>로 미분한 행렬</>}/>],
                ["P_j", t("covariance of the prior, expressed as an error relative to the iterate", "iterate를 기준으로 한 오차로 나타낸 prior의 covariance")],
                ["A_j", t("new term: information matrix of the posterior at the iterate", "새로 추가된 항. iterate에서의 posterior information matrix")],
                ["r_j,\\ H_j", t("residual and derivative of the measurement at the iterate", "iterate에서 구한 측정의 residual과 미분")],
                ["\\delta", t("increment", "증분")],
            ]}/>
            <T
                en={<p>
                    <strong>Theorem.</strong> This increment is the Gauss-Newton step for <InlineMath math="C"/>. The
                    first iteration equals the update of the error-state EKF. If the iteration converges, its limit is a
                    stationary point of the posterior.
                </p>}
                ko={<p>
                    <strong>정리.</strong> 이 증분은 <InlineMath math="C"/>에 대한 Gauss-Newton 스텝이다. 첫 iteration은 error-state EKF의 update와 같다. 반복이 수렴하면
                    그 극한은 posterior의 stationary point다.
                </p>}
            />
            <Proof title={t("The iterated update is the Gauss-Newton method", "Iterated update는 Gauss-Newton 방법이다")}>
                <T
                    en={<p>
                        Assume that <InlineMath math="P"/> and <InlineMath math="V"/> are positive definite. Step 1: write
                        both residuals as functions of the increment <InlineMath math="\delta"/> at{" "}
                        <InlineMath math="x_j"/> and linearize. For the orientation part of the prior,
                    </p>}
                    ko={<p>
                        <InlineMath math="P"/>와 <InlineMath math="V"/>가 positive definite라고 가정한다. 1단계: 두 residual을 <InlineMath math="x_j"/>에서의 증분{" "}
                        <InlineMath math="\delta"/>의 함수로 쓰고 linearize한다. prior의 자세 성분은 다음과 같다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \operatorname{Log}\bigl(\hat R^\top R_j \operatorname{Exp}(\delta_\theta)\bigr) &= \operatorname{Log}\bigl(\operatorname{Exp}(e_\theta)\operatorname{Exp}(\delta_\theta)\bigr) \\ &\approx e_\theta + J_r^{-1}(e_\theta)\,\delta_\theta \end{aligned}"/>
                <T en={<p>so that, for all components,</p>} ko={<p>따라서 모든 성분을 모으면 다음과 같다.</p>}/>
                <BlockMath math="(x_j \boxplus \delta) \boxminus \hat x \approx e + J\delta, \qquad z - h(x_j \boxplus \delta) \approx r_j - H_j\delta"/>
                <T
                    en={<p>
                        Step 2: the Gauss-Newton step minimizes{" "}
                        <InlineMath math="\tfrac12\lVert e + J\delta\rVert^2_{P^{-1}} + \tfrac12\lVert r_j - H_j\delta\rVert^2_{V^{-1}}"/>.
                        Its gradient vanishes for
                    </p>}
                    ko={<p>
                        2단계: Gauss-Newton 스텝은{" "}
                        <InlineMath math="\tfrac12\lVert e + J\delta\rVert^2_{P^{-1}} + \tfrac12\lVert r_j - H_j\delta\rVert^2_{V^{-1}}"/>을 최소화한다. gradient가 0이
                        되는 조건은 다음과 같다.
                    </p>}
                />
                <BlockMath math="\bigl(J^\top P^{-1} J + H_j^\top V^{-1} H_j\bigr)\,\delta = H_j^\top V^{-1} r_j - J^\top P^{-1} e"/>
                <T
                    en={<p>
                        With <InlineMath math="P_j^{-1} = J^\top P^{-1} J"/> and{" "}
                        <InlineMath math="J^\top P^{-1} e = P_j^{-1} J^{-1} e"/> this is the increment stated above.
                    </p>}
                    ko={<p>
                        <InlineMath math="P_j^{-1} = J^\top P^{-1} J"/>이고 <InlineMath math="J^\top P^{-1} e = P_j^{-1} J^{-1} e"/>이므로 위에 적은 증분과 같다.
                    </p>}
                />
                <T
                    en={<p>
                        Step 3: in the first iteration <InlineMath math="x_0 = \hat x"/>, hence{" "}
                        <InlineMath math="e = 0"/>, <InlineMath math="J = I"/> and{" "}
                        <InlineMath math="\delta = (P^{-1} + H^\top V^{-1} H)^{-1} H^\top V^{-1} r"/>. This is{" "}
                        <InlineMath math="Kr"/> by the identity between the two forms of the Kalman gain (
                        <PageLink slug="fast_lio"/>).
                    </p>}
                    ko={<p>
                        3단계: 첫 iteration에서는 <InlineMath math="x_0 = \hat x"/>이므로 <InlineMath math="e = 0"/>, <InlineMath math="J = I"/>이고{" "}
                        <InlineMath math="\delta = (P^{-1} + H^\top V^{-1} H)^{-1} H^\top V^{-1} r"/>이다. Kalman gain의 두 식이 같으므로(<PageLink slug="fast_lio"/>) 이 값은{" "}
                        <InlineMath math="Kr"/>과 같다.
                    </p>}
                />
                <T
                    en={<p>
                        Step 4: at a limit the increment is zero, so{" "}
                        <InlineMath math="H_j^\top V^{-1} r_j - J^\top P^{-1} e = 0"/>. The left side is the negative
                        gradient of <InlineMath math="C"/> at <InlineMath math="x_j"/>. ∎
                    </p>}
                    ko={<p>
                        4단계: 극한에서는 증분이 0이므로 <InlineMath math="H_j^\top V^{-1} r_j - J^\top P^{-1} e = 0"/>이다. 좌변은 <InlineMath math="x_j"/>에서{" "}
                        <InlineMath math="C"/>의 gradient에 음의 부호를 붙인 것이다. ∎
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    Bell and Cathey (1993) proved this for states in a vector space, where{" "}
                    <InlineMath math="J = I"/>. The form with a gain, used by <PageLink slug="fast_lio"/> (Xu &amp; Zhang, 2021), follows from{" "}
                    <InlineMath math="P_j^{-1} = A_j - H_j^\top V^{-1} H_j"/>:
                </p>}
                ko={<p>
                    Bell과 Cathey(1993)는 <InlineMath math="J = I"/>인 vector space의 상태에 대해 이를 증명했다. <PageLink slug="fast_lio"/>(Xu &amp; Zhang, 2021)에서 쓰는 gain 꼴은{" "}
                    <InlineMath math="P_j^{-1} = A_j - H_j^\top V^{-1} H_j"/>를 대입하면 나온다.
                </p>}
            />
            <BlockMath math="\delta = K_j r_j - (I - K_j H_j)\,J^{-1} e, \qquad K_j = A_j^{-1} H_j^\top V^{-1}"/>
            <Terms items={[
                ["K_j", t("Kalman gain at the iterate. The matrix to invert has the size of the state, not of the measurement", "iterate에서의 Kalman gain. 역행렬을 구할 행렬의 크기가 측정이 아니라 상태의 차원으로 정해진다")],
                ["r_j,\\ H_j,\\ V", t("residual, derivative and covariance of the measurement", "측정의 residual, 미분, covariance")],
                ["J,\\ e,\\ A_j", t("as in the increment above", "위의 증분에서와 같다")],
            ]}/>
            <T
                en={<p>
                    The implementation avoids <InlineMath math="P^{-1}"/>, which does not exist when gravity or another
                    quantity is known exactly. It factors <InlineMath math="P = LL^\top"/>, sets{" "}
                    <InlineMath math="L_j = J^{-1}L"/> and writes the increment as{" "}
                    <InlineMath math="\delta = L_j y - J^{-1}e"/>. The remaining system is always positive definite:
                </p>}
                ko={<p>
                    중력처럼 정확히 아는 값이 있으면 <InlineMath math="P^{-1}"/>이 존재하지 않으므로 구현에서는 이를 쓰지 않는다. <InlineMath math="P = LL^\top"/>로 분해해{" "}
                    <InlineMath math="L_j = J^{-1}L"/>로 두고 증분을 <InlineMath math="\delta = L_j y - J^{-1}e"/>로 쓴다. 그러면 남는 연립방정식은 항상 positive
                    definite다.
                </p>}
            />
            <BlockMath math="\begin{gathered} M y = L_j^\top\bigl(b + \Lambda J^{-1} e\bigr), \qquad M = I + L_j^\top \Lambda L_j, \qquad P_\delta = L_j M^{-1} L_j^\top, \\[4pt] \Lambda = H_j^\top V^{-1} H_j, \qquad b = H_j^\top V^{-1} r_j \end{gathered}"/>
            <Terms items={[
                ["L,\\ L_j", t("new term: square root of the prior covariance, and the same expressed relative to the iterate", "새로 추가된 항. prior covariance의 square root와, 이를 iterate 기준으로 나타낸 것")],
                ["y", t("increment in whitened coordinates", "whitening한 좌표의 증분")],
                ["M", t("new term: 18 × 18 matrix with all eigenvalues at least 1", "새로 추가된 항. 18 × 18 행렬. eigenvalue가 모두 1 이상이다")],
                ["\\Lambda,\\ b", t("new term: sums over all measurements, the only quantities a sensor has to supply", "새로 추가된 항. 모든 측정에 대한 합. 센서가 제공해야 하는 값은 이 둘뿐이다")],
                ["P_\\delta", t("covariance after the measurement, before the reset", "측정 뒤, reset 전의 covariance")],
                ["J,\\ e", t("as in the increment above", "위의 증분에서와 같다")],
            ]}/>

            <h2>{t("An Update Computed by Hand", "손으로 계산하는 update")}</h2>
            <T
                en={<p>
                    A robot at a known position estimates only its heading. A landmark lies straight ahead, so its true
                    image is at the center of the camera, <InlineMath math="z = 0"/>. The predicted heading error is{" "}
                    <InlineMath math="\theta_0 = 45°"/> with the standard deviation 45°. The focal length is 420 pixels and
                    the pixel noise 1 pixel. The predicted pixel and its derivative are{" "}
                    <InlineMath math="h = 420\tan\theta"/> and <InlineMath math="H = 420/\cos^2\theta"/>.
                </p>}
                ko={<p>
                    위치를 아는 로봇이 heading만 추정한다고 하자. landmark가 정면에 있어 실제 상은 카메라의 중심 <InlineMath math="z = 0"/>에 맺힌다. 예측한 heading의 오차는{" "}
                    <InlineMath math="\theta_0 = 45°"/>이고 표준편차도 45°다. focal length는 420픽셀, 픽셀 noise는 1픽셀이다. 예측 픽셀과 그 미분은{" "}
                    <InlineMath math="h = 420\tan\theta"/>, <InlineMath math="H = 420/\cos^2\theta"/>이다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>Iteration</th><th><InlineMath math="h"/> (px)</th><th><InlineMath math="H"/> (px/rad)</th>
                    <th>{t("increment", "증분")}</th><th>{t("heading error after it", "그 뒤의 heading 오차")}</th><th>{t("claimed σ", "추정한 σ")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>1</td><td>420.0</td><td>840.0</td><td>−28.65°</td><td>16.35°</td><td>0.068°</td></tr>
                    <tr><td>2</td><td>123.2</td><td>456.2</td><td>−15.48°</td><td>0.874°</td><td>0.126°</td></tr>
                    <tr><td>3</td><td>6.41</td><td>420.1</td><td>−0.873°</td><td>0.0005°</td><td>0.136°</td></tr>
                    <tr><td>4</td><td>0.004</td><td>420.0</td><td>−0.0001°</td><td>0.0004°</td><td>0.136°</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    The EKF stops after the first row. The derivative at 45° is twice as large as the one at the solution,
                    so the step covers less than two thirds of the distance and the claimed standard deviation is half the correct one.
                    The estimate is wrong by 16.35° but claims 0.068°, an error of 240 standard deviations. Every later
                    measurement then contradicts the estimate.
                </p>}
                ko={<p>
                    EKF는 첫 행에서 멈춘다. 45°에서의 미분은 해에서의 미분보다 두 배 크다. 그래서 필요한 거리의 3분의 2도 움직이지 못하고, 표준편차도 옳은 값의 절반으로 계산한다. 추정은 16.35°
                    틀렸는데 표준편차는 0.068°라고 하므로 오차가 표준편차의 240배다. 그 뒤의 측정은 모두 이 추정과 어긋난다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Propagation.</strong> The zero blocks of <InlineMath math="F"/> are skipped, so one IMU sample
                        costs <InlineMath math="O(n^2)"/> for <InlineMath math="n = 18"/>. The Python implementation needs
                        about 0.1 ms per sample. At 200 Hz the samples are 5 ms apart.</li>
                    <li><strong>Update.</strong> With <InlineMath math="m"/> measurements, one iteration costs{" "}
                        <InlineMath math="O(m)"/> for the sums and <InlineMath math="O(n^3)"/> for the solution. The usual
                        gain with the <InlineMath math="m \times m"/> matrix <InlineMath math="HPH^\top + V"/> costs{" "}
                        <InlineMath math="O(m^3)"/>. This difference makes thousands of LiDAR points per scan feasible.</li>
                    <li><strong>Number of iterations.</strong> With a start error of 20° the first update needs six
                        iterations. The later updates start close to the solution, and 98 of the 100 need three.</li>
                    <li><strong>Consistency.</strong> With a correct start heading, the normalized estimation error squared
                        (<PageLink slug="trajectory_evaluation"/>) of the 15 estimated components had a time average between
                        11.6 and 20.6 in twelve runs with different noise seeds, and 15.8 over all of them. Its expected value
                        is 15.</li>
                    <li><strong>Convergence.</strong> Gauss-Newton has no global guarantee. The step can increase the cost,
                        and <PageLink slug="nonlinear_least_squares"/> describes the damping that prevents this.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Propagation.</strong> <InlineMath math="F"/>의 0인 블록을 건너뛰므로 IMU sample 하나의 비용은 <InlineMath math="n = 18"/>에 대해{" "}
                        <InlineMath math="O(n^2)"/>이다. Python 구현은 sample 하나에 0.1 ms쯤 걸린다. 200 Hz IMU의 sample 간격은 5 ms다.</li>
                    <li><strong>Update.</strong> 측정이 <InlineMath math="m"/>개일 때 iteration 한 번의 비용은 합을 구하는 데 <InlineMath math="O(m)"/>, 푸는 데{" "}
                        <InlineMath math="O(n^3)"/>이다. <InlineMath math="m \times m"/> 행렬 <InlineMath math="HPH^\top + V"/>를 쓰는 보통의 gain은{" "}
                        <InlineMath math="O(m^3)"/>이다. 이 차이 덕분에 스캔마다 LiDAR 점 수천 개를 쓸 수 있다.</li>
                    <li><strong>Iteration 수.</strong> 시작 heading이 20° 틀렸을 때 첫 update에는 iteration이 여섯 번 필요하다. 그 뒤의 update는 해 가까이에서 시작하므로 100번 가운데
                        98번이 세 번 만에 끝난다.</li>
                    <li><strong>Consistency.</strong> 시작 heading이 옳을 때, 추정하는 15개 성분의 normalized estimation error squared(<PageLink slug="trajectory_evaluation"/>)를
                        시간 평균하면 noise의 seed가 다른 열두 번의 실행에서 11.6과 20.6 사이였고, 전체 평균은 15.8이었다. 기댓값은 15다.</li>
                    <li><strong>수렴.</strong> Gauss-Newton은 어디서 시작해도 수렴한다는 보장이 없다. 스텝이 cost를 키울 수도 있으며, 이를 막는 damping은{" "}
                        <PageLink slug="nonlinear_least_squares"/>에서 다룬다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The filter stores the nominal state, an 18 × 18 covariance matrix and the last IMU sample. IMU samples
                    propagate both. A camera frame triggers one update with all its features at once.
                </p>}
                ko={<p>
                    filter는 nominal state, 18 × 18 covariance 행렬, 마지막 IMU sample을 저장한다. IMU sample이 올 때마다 상태와 covariance를 propagation하고, 카메라 frame이
                    오면 그 안의 feature를 모두 모아 update를 한 번 한다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Propagate with every sample up to the time of the camera frame, so that the state and the
                        measurement belong to the same time.</li>
                    <li>Compare each innovation with its predicted covariance. Wrong matches usually fail this test. It uses
                        the prior and is done once, before the iteration.</li>
                    <li>Factor the prior covariance once. A direction without variance gives a zero column.</li>
                    <li>Compute the distance from the prior. In the first iteration it is zero.</li>
                    <li>Linearize every measurement at the current iterate and add its contribution to two sums. Points
                        behind the camera contribute nothing.</li>
                    <li>Solve an 18 × 18 system by a Cholesky factorization and move the iterate.</li>
                    <li>Compute the covariance from the last factorization and apply the reset. The covariance must not be
                        updated in every iteration, since this would count the measurement several times.</li>
                </ol>}
                ko={<ol>
                    <li>카메라 frame의 시각까지 모든 sample로 propagation한다. 그래야 상태와 측정의 시각이 같다.</li>
                    <li>innovation마다 예측한 covariance와 비교한다. 틀린 match는 대개 여기서 걸러진다. prior를 쓰는 검사이므로 반복하기 전에 한 번만 한다.</li>
                    <li>prior covariance를 한 번 분해한다. variance가 없는 방향의 열은 0이 된다.</li>
                    <li>prior에서 떨어진 정도를 구한다. 첫 iteration에서는 0이다.</li>
                    <li>지금의 iterate에서 모든 측정을 linearize하고 두 합에 더한다. 카메라 뒤에 있는 점은 더하지 않는다.</li>
                    <li>Cholesky factorization으로 18 × 18 연립방정식을 풀고 iterate를 옮긴다.</li>
                    <li>마지막 분해 결과로 covariance를 구하고 reset을 적용한다. iteration마다 covariance를 갱신하면 같은 측정을 여러 번 반영하게 된다.</li>
                </ol>}
            />

            <h2>{t("Where Iteration Does Not Help", "Iteration으로 해결되지 않는 경우")}</h2>
            <T
                en={<>
                    <p>
                        The table shows the ATE RMSE of the filter on the scenario room03_camera_imu (20 s, IMU at 200 Hz,
                        camera at 5 Hz with 1 pixel noise and 3% wrong matches) for different errors of the start heading.
                        The start standard deviation of the heading is set to the same value, or to 5° for a zero error.
                    </p>
                    <table>
                        <thead><tr><th>Start error</th><th>1 iteration (EKF)</th><th>2 iterations</th><th>3 iterations</th><th>20 iterations</th></tr></thead>
                        <tbody>
                            <tr><td>0°</td><td>0.0064 m</td><td>0.0064 m</td><td>0.0064 m</td><td>0.0064 m</td></tr>
                            <tr><td>10°</td><td>0.037 m</td><td>0.0064 m</td><td>0.0064 m</td><td>0.0064 m</td></tr>
                            <tr><td>20°</td><td>222 m</td><td>0.011 m</td><td>0.0064 m</td><td>0.0064 m</td></tr>
                            <tr><td>30°</td><td>23.9 m</td><td>49.2 m</td><td>0.0081 m</td><td>0.0064 m</td></tr>
                            <tr><td>45°</td><td>29.0 m</td><td>245 m</td><td>119 m</td><td>0.0064 m</td></tr>
                            <tr><td>90°</td><td>375 m</td><td>130 m</td><td>299 m</td><td>0.0065 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        At 20° the first EKF update leaves a position error of 0.46 m and a heading error of 1.9°, with
                        claimed standard deviations below 0.01 m and of 0.1°. From the next frame on, the gate rejects the
                        correct features because they contradict this estimate, and the filter integrates the IMU without
                        any correction.
                    </p>
                    <p>
                        Iteration does not repair wrong data. With a start error of 45° and twelve different noise seeds,
                        the filter with 20 iterations succeeded in eleven runs and failed in one, where the error reached
                        339 m. The wide prior makes the gate wide, and one wrong match among the 35 accepted features passed it in the
                        first frame. The first update then ended 1.01 m from the true position. Without this match it
                        ends at 0.01 m. The remedy is a robust cost or a search for a consistent
                        set of matches (<PageLink slug="ransac"/>). The filter also needs a prior that covers the true
                        state. A start error much larger than its standard deviation makes the gate reject the correct
                        matches at once.
                    </p>
                </>}
                ko={<>
                    <p>
                        시나리오 room03_camera_imu에서 시작 heading의 오차를 바꾸어 가며 잰 ATE RMSE는 다음과 같다. 20초 동안 IMU는 200 Hz, 카메라는 5 Hz로 측정하며 픽셀 noise는
                        1픽셀, 틀린 match는 3%다. 시작 heading의 표준편차는 오차와 같게 두고, 오차가 0이면 5°로 둔다.
                    </p>
                    <table>
                        <thead><tr><th>시작 오차</th><th>iteration 1번 (EKF)</th><th>2번</th><th>3번</th><th>20번</th></tr></thead>
                        <tbody>
                            <tr><td>0°</td><td>0.0064 m</td><td>0.0064 m</td><td>0.0064 m</td><td>0.0064 m</td></tr>
                            <tr><td>10°</td><td>0.037 m</td><td>0.0064 m</td><td>0.0064 m</td><td>0.0064 m</td></tr>
                            <tr><td>20°</td><td>222 m</td><td>0.011 m</td><td>0.0064 m</td><td>0.0064 m</td></tr>
                            <tr><td>30°</td><td>23.9 m</td><td>49.2 m</td><td>0.0081 m</td><td>0.0064 m</td></tr>
                            <tr><td>45°</td><td>29.0 m</td><td>245 m</td><td>119 m</td><td>0.0064 m</td></tr>
                            <tr><td>90°</td><td>375 m</td><td>130 m</td><td>299 m</td><td>0.0065 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        오차가 20°일 때 EKF의 첫 update가 끝나면 위치는 0.46 m, heading은 1.9° 틀려 있는데 계산된 표준편차는 위치가 0.01 m 아래, heading이 0.1°다. 다음 frame부터는 옳은 feature가 이
                        추정과 어긋나 gate에서 거부되고, filter는 보정 없이 IMU만 적분한다.
                    </p>
                    <p>
                        데이터가 틀렸으면 iteration으로도 해결되지 않는다. 시작 오차를 45°로 두고 noise의 seed를 바꾸어 열두 번 실행하면, iteration을 20번까지 하는 filter는 열한 번
                        성공하고 한 번 실패했다. 실패한 실행에서는 오차가 339 m까지 커졌다. prior가 넓으면 gate도 넓어지는데, 첫 frame에서 gate를 통과한 feature 35개 가운데 하나가 틀린 match였다. 첫 update가 끝난 위치는 실제
                        위치에서 1.01 m 떨어져 있었고, 이 match를 빼면 0.01 m다. 이때는 robust cost를 쓰거나 서로 일치하는 match의 집합을 찾아야 한다(<PageLink slug="ransac"/>). prior가 실제 상태를 포함해야
                        한다는 조건도 있다. 시작 오차가 표준편차보다 훨씬 크면 옳은 match가 처음부터 gate에서 거부된다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    A quadruped walks around a room and sees points with known positions on the walls. The transparent
                    robot is the estimate. In the first frame, the pink arrows show the headings of the iterates. With a
                    start error of 20° and one iteration the estimate leaves the room, and with 20 iterations it stays on
                    the robot. The left chart shows the heading error over the iterates of the first update. An
                    estimate below the floor is drawn on the floor.
                </p>}
                ko={<p>
                    4족보행 로봇이 방을 돌며 벽에 있는, 위치를 아는 점들을 본다. 비쳐 보이는 로봇이 추정이다. 첫 frame에서는 iterate의 heading을 분홍색 화살표로 나타낸다. 시작 오차가
                    20°이고 iteration이 한 번이면 추정이 방 밖으로 벗어나고, 20번이면 로봇과 겹친다. 왼쪽 그래프는 첫 update의 iterate에 따른 heading 오차다. 추정이 바닥 아래로
                    내려가면 바닥에 그린다.
                </p>}
            />
            <ErrorStateDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The propagation, the iterated update and the reset are in the core module error_state. It receives a
                    measurement as a function that returns <InlineMath math="\Lambda"/> and{" "}
                    <InlineMath math="b"/>, so the same code serves other sensors. The module error_state_kf adds the
                    camera, the gate and the start state.
                </p>}
                ko={<p>
                    propagation, iterated update, reset은 core의 error_state에 있다. 측정은 <InlineMath math="\Lambda"/>와 <InlineMath math="b"/>를 돌려주는 함수로
                    받으므로 다른 센서에도 같은 코드를 쓴다. error_state_kf는 여기에 카메라와 gate, 시작 상태를 더한다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/core/error_state.py", pyCore), file("python/slam/inertial/error_state_kf.py", pyFilter)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/src/core/error_state.cpp", cppCore), file("cpp/include/slam/inertial/error_state_kf.hpp", cppHeader),
                    file("cpp/src/inertial/error_state_kf.cpp", cppFilter)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    J. Solà,{" "}
                    <a href="https://arxiv.org/abs/1711.02508" target="_blank" rel="noopener noreferrer"><em>Quaternion
                    kinematics for the error-state Kalman filter</em></a>, arXiv:1711.02508, 2017 — {t("error dynamics, update and reset", "error dynamics, update, reset")}.
                </li>
                <li>
                    B. M. Bell, F. W. Cathey,{" "}
                    <a href="https://doi.org/10.1109/9.250476" target="_blank" rel="noopener noreferrer"><em>The Iterated
                    Kalman Filter Update as a Gauss-Newton Method</em></a>, IEEE Transactions on Automatic
                    Control 38(2), 1993 — {t("the equivalence for vector states", "vector 상태에서의 동치 증명")}.
                </li>
                <li>
                    W. Xu, F. Zhang,{" "}
                    <a href="https://doi.org/10.1109/LRA.2021.3064227" target="_blank" rel="noopener noreferrer"><em>FAST-LIO:
                    A Fast, Robust LiDAR-Inertial Odometry Package by Tightly-Coupled Iterated Kalman Filter</em></a>,{" "}
                    <em>IEEE Robotics and Automation Letters</em> 6(2), 2021 — {t("the iterated update for this state, with a gain of the size of the state", "같은 상태에 쓰는 iterated update와, 상태의 차원으로 계산하는 gain")}.
                </li>
            </ol>
        </>
    )
}

export default ErrorStatePage
