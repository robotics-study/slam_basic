import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import DeadReckoningDemo from "../../../components/panels/inertial/DeadReckoningDemo";
import AllanDemo from "../../../components/panels/inertial/AllanDemo";
import pyStrapdown from "../../../../../python/slam/core/strapdown.py?raw";
import pyModel from "../../../../../python/slam/inertial/imu_model.py?raw";
import cppStrapdown from "../../../../../cpp/src/core/strapdown.cpp?raw";
import cppModel from "../../../../../cpp/src/inertial/imu_model.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `# 1 initialization, robot at rest
w_mean, f_mean = mean of the gyroscope and accelerometer samples
b_g = w_mean
roll, pitch = atan2(f_y, f_z), atan2(-f_x, sqrt(f_y^2 + f_z^2))
b_a = (1 - g / |f_mean|) * f_mean
R, p, v = R_y(pitch) R_x(roll), 0, 0        # heading set to zero

for each pair of successive samples k, k+1:
    dt = t[k+1] - t[k]
    # 2 mean reading without the bias
    w = (gyro[k] + gyro[k+1]) / 2 - b_g
    f = (accel[k] + accel[k+1]) / 2 - b_a
    # 3 acceleration in world axes, orientation of the middle
    a = R Exp(w dt / 2) f + (0, 0, -g)
    # 4 integrate
    p = p + v dt + a dt^2 / 2
    v = v + a dt
    R = R Exp(w dt)`

const ImuModelPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    An inertial measurement unit (IMU) contains three gyroscopes and three accelerometers. It measures
                    the motion of the robot itself several hundred times per second and needs no map, no light and no
                    contact with the ground. Integrating its samples gives orientation, velocity and position, but the
                    position error grows without bound. This page derives the measurement model, the integration, and
                    the growth of the error with the second and third power of time. The filter of{" "}
                    <PageLink slug="error_state_kf"/> and the factor of <PageLink slug="imu_preintegration"/> are built
                    on these results.
                </p>}
                ko={<p>
                    IMU(inertial measurement unit)는 gyroscope 세 개와 accelerometer 세 개로 이루어진다. 로봇 자신의 움직임을 1초에 수백 번 측정하며, 지도나
                    빛, 바닥과의 접촉이 필요 없다. 측정을 적분하면 자세와 속도, 위치를 얻지만 위치 오차는 끝없이 커진다. 이 페이지에서는 measurement model과 적분 방법을 유도하고,
                    오차가 시간의 제곱과 세제곱으로 커지는 이유를 보인다. <PageLink slug="error_state_kf"/>의 filter와{" "}
                    <PageLink slug="imu_preintegration"/>의 factor가 이 결과를 쓴다.
                </p>}
            />

            <h2>{t("The Measurement Model", "Measurement model")}</h2>
            <T
                en={<p>
                    The state is the orientation <InlineMath math="R"/> of the body in the world, the position{" "}
                    <InlineMath math="p"/> and the velocity <InlineMath math="v"/>, both in world axes. The{" "}
                    <InlineMath math="z"/> axis of the world points up. A gyroscope measures the angular rate in body
                    axes. An accelerometer measures the <strong>specific force</strong>: the acceleration minus gravity,
                    also in body axes. A body at rest therefore reads an acceleration of{" "}
                    <InlineMath math="+9.81\ \mathrm{m/s^2}"/> upward, and a body in free fall reads zero. Each sensor
                    adds a bias and white noise, and the bias performs a random walk:
                </p>}
                ko={<p>
                    상태는 world에서 본 body의 자세 <InlineMath math="R"/>, 위치 <InlineMath math="p"/>, 속도 <InlineMath math="v"/>다. 위치와 속도는
                    world 좌표로 나타내며 world의 <InlineMath math="z"/>축은 위를 향한다. gyroscope는 body 좌표의 각속도를 측정한다. accelerometer는 body
                    좌표의 <strong>specific force</strong>, 곧 가속도에서 중력가속도를 뺀 값을 측정한다. 그래서 정지한 body에서는 위쪽으로{" "}
                    <InlineMath math="+9.81\ \mathrm{m/s^2}"/>가 측정되고, 자유낙하하는 body에서는 0이 측정된다. 센서마다 bias와 white noise가 더해지며, bias는
                    random walk를 한다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \tilde\omega = \omega + b_g + n_g, \qquad \tilde a = R^\top(\dot v - g) + b_a + n_a, \\[4pt] \dot b_g = n_{bg}, \qquad \dot b_a = n_{ba} \end{gathered}"/>
            <Terms items={[
                ["\\tilde\\omega,\\ \\tilde a", t("new term: readings of the gyroscope and the accelerometer", "새로 추가된 항. gyroscope와 accelerometer의 측정값")],
                ["\\omega", t("new term: angular rate of the body, in body axes", "새로 추가된 항. body의 각속도. body 좌표로 나타낸다")],
                ["\\dot v", t("new term: acceleration of the body, in world axes", "새로 추가된 항. body의 가속도. world 좌표로 나타낸다")],
                ["R", t("new term: rotation that takes body axes to world axes", "새로 추가된 항. body 좌표를 world 좌표로 옮기는 회전")],
                ["g", <T en={<>new term: gravity <InlineMath math="(0, 0, -9.81)\ \mathrm{m/s^2}"/>, in world axes</>} ko={<>새로 추가된 항. 중력가속도 <InlineMath math="(0, 0, -9.81)\ \mathrm{m/s^2}"/>. world 좌표로 나타낸다</>}/>],
                ["b_g,\\ b_a", t("new term: biases of the gyroscope and the accelerometer", "새로 추가된 항. gyroscope와 accelerometer의 bias")],
                ["n_g,\\ n_a", t("new term: white noise of the readings", "새로 추가된 항. 측정값의 white noise")],
                ["n_{bg},\\ n_{ba}", t("new term: white noise that drives the biases", "새로 추가된 항. bias를 변하게 하는 white noise")],
            ]}/>

            <h2>{t("Noise of a Sampled Signal", "Sample한 신호의 noise")}</h2>
            <T
                en={<p>
                    A data sheet gives the strength of continuous white noise as a density. The variance of one sample
                    depends on the sampling interval, because a sample averages the signal over this interval. For the
                    integral of the readings to have the same variance at every rate, the discrete values must be
                </p>}
                ko={<p>
                    데이터시트는 연속적인 white noise의 크기를 density로 적는다. sample 하나는 sampling 간격 동안의 평균이므로 그 variance는 간격에 따라 달라진다. 측정값을 적분한
                    결과의 variance가 sampling rate와 무관하려면 이산 noise의 표준편차는 다음과 같아야 한다.
                </p>}
            />
            <BlockMath math="\sigma_{\text{sample}} = \frac{\sigma}{\sqrt{\Delta t}}, \qquad \sigma_{\text{step}} = \sigma_b \sqrt{\Delta t}"/>
            <Terms items={[
                ["\\sigma", t("new term: density of the white noise. For a gyroscope the unit is rad/s/√Hz, for an accelerometer m/s²/√Hz", "새로 추가된 항. white noise의 density. 단위는 gyroscope에서 rad/s/√Hz, accelerometer에서 m/s²/√Hz다")],
                ["\\sigma_b", t("new term: density of the bias random walk, in rad/s²/√Hz or m/s³/√Hz", "새로 추가된 항. bias random walk의 density. 단위는 rad/s²/√Hz 또는 m/s³/√Hz다")],
                ["\\Delta t", t("new term: sampling interval", "새로 추가된 항. sampling 간격")],
                ["\\sigma_{\\text{sample}}", t("new term: standard deviation of the white noise in one sample", "새로 추가된 항. sample 하나에 섞인 white noise의 표준편차")],
                ["\\sigma_{\\text{step}}", t("new term: standard deviation of the change of the bias between two samples", "새로 추가된 항. 두 sample 사이에 bias가 변한 양의 표준편차")],
            ]}/>
            <T
                en={<>
                    <p>
                        The sum of <InlineMath math="n = T/\Delta t"/> independent samples times{" "}
                        <InlineMath math="\Delta t"/> has the variance{" "}
                        <InlineMath math="n\,\Delta t^2\,\sigma^2/\Delta t = \sigma^2 T"/>, which no longer contains the
                        interval. The simulated IMU of this site runs at 200 Hz with the following values, typical of a
                        low-cost MEMS sensor.
                    </p>
                    <table>
                        <thead><tr><th>Quantity</th><th>Density</th><th>One sample at 200 Hz</th></tr></thead>
                        <tbody>
                            <tr><td>gyroscope noise</td><td>0.002 rad/s/√Hz</td><td>0.0283 rad/s</td></tr>
                            <tr><td>accelerometer noise</td><td>0.02 m/s²/√Hz</td><td>0.283 m/s²</td></tr>
                            <tr><td>gyroscope bias random walk</td><td>0.0001 rad/s²/√Hz</td><td>7.1 · 10⁻⁶ rad/s</td></tr>
                            <tr><td>accelerometer bias random walk</td><td>0.001 m/s³/√Hz</td><td>7.1 · 10⁻⁵ m/s²</td></tr>
                        </tbody>
                    </table>
                </>}
                ko={<>
                    <p>
                        독립인 sample <InlineMath math="n = T/\Delta t"/>개의 합에 <InlineMath math="\Delta t"/>를 곱한 값의 variance는{" "}
                        <InlineMath math="n\,\Delta t^2\,\sigma^2/\Delta t = \sigma^2 T"/>이고, 여기에는 간격이 남지 않는다. 이 사이트에서 시뮬레이션하는 IMU는
                        200 Hz로 동작하며 값은 다음과 같다. 저가 MEMS 센서에서 흔히 볼 수 있는 크기다.
                    </p>
                    <table>
                        <thead><tr><th>항목</th><th>density</th><th>200 Hz에서 sample 하나</th></tr></thead>
                        <tbody>
                            <tr><td>gyroscope noise</td><td>0.002 rad/s/√Hz</td><td>0.0283 rad/s</td></tr>
                            <tr><td>accelerometer noise</td><td>0.02 m/s²/√Hz</td><td>0.283 m/s²</td></tr>
                            <tr><td>gyroscope bias random walk</td><td>0.0001 rad/s²/√Hz</td><td>7.1 · 10⁻⁶ rad/s</td></tr>
                            <tr><td>accelerometer bias random walk</td><td>0.001 m/s³/√Hz</td><td>7.1 · 10⁻⁵ m/s²</td></tr>
                        </tbody>
                    </table>
                </>}
            />

            <h2>{t("Strapdown Integration", "Strapdown integration")}</h2>
            <T
                en={<p>
                    The sensors of a robot are fixed to its body, which is called a <strong>strapdown</strong>{" "}
                    installation. The measured force is known in body axes only, so the orientation must be integrated
                    first and then used to rotate the force into the world. Solving the measurement model for the
                    motion, with noise set to its mean of zero, gives the differential equations
                </p>}
                ko={<p>
                    로봇의 센서는 body에 고정되어 있고, 이런 방식을 <strong>strapdown</strong>이라고 한다. 측정한 힘은 body 좌표로만 알 수 있으므로 먼저 자세를 적분하고, 그
                    자세로 힘을 world 좌표로 돌려야 한다. noise를 평균인 0으로 두고 measurement model을 움직임에 대해 풀면 다음 미분방정식을 얻는다.
                </p>}
            />
            <BlockMath math="\dot R = R\,[\tilde\omega - b_g]_\times, \qquad \dot v = R\,(\tilde a - b_a) + g, \qquad \dot p = v"/>
            <Terms items={[
                ["R,\\ p,\\ v", t("orientation, position and velocity of the body in the world", "world에서 본 body의 자세, 위치, 속도")],
                ["[\\,\\cdot\\,]_\\times", <T en={<>new term: skew-symmetric matrix with <InlineMath math="[x]_\times y = x \times y"/></>} ko={<>새로 추가된 항. <InlineMath math="[x]_\times y = x \times y"/>인 skew-symmetric matrix</>}/>],
                ["\\tilde\\omega,\\ \\tilde a", t("readings of the gyroscope and the accelerometer", "gyroscope와 accelerometer의 측정값")],
                ["b_g,\\ b_a", t("estimated biases", "추정한 bias")],
                ["g", t("gravity in world axes", "world 좌표의 중력가속도")],
            ]}/>
            <T
                en={<p>
                    Between two samples the implementation uses the mean of the two readings and rotates the force with
                    the orientation in the middle of the interval:
                </p>}
                ko={<p>
                    두 sample 사이에서는 두 측정값의 평균을 쓰고, 힘은 구간 가운데의 자세로 돌린다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \bar\omega &= \tfrac12(\tilde\omega_k + \tilde\omega_{k+1}) - b_g, \qquad \bar f = \tfrac12(\tilde a_k + \tilde a_{k+1}) - b_a, \\ \bar a &= R_k \operatorname{Exp}\bigl(\tfrac12\bar\omega\,\Delta t\bigr)\,\bar f + g, \\ p_{k+1} &= p_k + v_k\,\Delta t + \tfrac12 \bar a\,\Delta t^2, \\ v_{k+1} &= v_k + \bar a\,\Delta t, \qquad R_{k+1} = R_k \operatorname{Exp}(\bar\omega\,\Delta t) \end{aligned}"/>
            <Terms items={[
                ["\\bar\\omega,\\ \\bar f", t("new term: mean angular rate and mean specific force of the interval, without the biases", "새로 추가된 항. bias를 뺀, 구간의 평균 각속도와 평균 specific force")],
                ["\\bar a", t("new term: acceleration in world axes", "새로 추가된 항. world 좌표의 가속도")],
                ["\\operatorname{Exp}", <T en={<>new term: exponential of a rotation vector (<PageLink slug="lie_groups"/>)</>} ko={<>새로 추가된 항. rotation vector의 exponential (<PageLink slug="lie_groups"/>)</>}/>],
                ["\\Delta t", t("time between samples k and k + 1", "sample k와 k + 1 사이의 시간")],
                ["R_k,\\ p_k,\\ v_k", t("state at sample k", "sample k에서의 상태")],
                ["b_g,\\ b_a,\\ g", t("estimated biases and gravity", "추정한 bias와 중력가속도")],
            ]}/>
            <T
                en={<p>
                    The error of one step is of order <InlineMath math="\Delta t^3"/>, and the error after a fixed time
                    is of order <InlineMath math="\Delta t^2"/>. On the noise-free samples of a 30 s walk
                    (room03_imu_walk without noise and bias) the final position error is 4.0 mm at 200 Hz, 15.8 mm at
                    100 Hz and 63.3 mm at 50 Hz. Each halving of the rate multiplies the error by 4.0. At 200 Hz the
                    integration error is negligible compared with the sensor errors below.
                </p>}
                ko={<p>
                    한 스텝의 오차는 <InlineMath math="\Delta t^3"/>에 비례하고, 정해진 시간이 지난 뒤의 오차는 <InlineMath math="\Delta t^2"/>에 비례한다. 30초
                    동안 걷는 시나리오(room03_imu_walk)에서 noise와 bias를 없애고 적분하면 마지막 위치 오차는 200 Hz에서 4.0 mm, 100 Hz에서 15.8 mm, 50 Hz에서
                    63.3 mm다. sampling rate를 절반으로 줄일 때마다 4.0배가 된다. 200 Hz에서 적분의 오차는 아래에서 다루는 센서의 오차에 비해 무시할 수 있다.
                </p>}
            />
            <Proof title={t("The error of one step is of third order", "한 스텝의 오차가 3차인 이유")}>
                <T
                    en={<p>
                        Assume that <InlineMath math="\omega(s)"/> and <InlineMath math="f(s)"/> are twice continuously
                        differentiable on the interval <InlineMath math="[0, \Delta t]"/>. Let{" "}
                        <InlineMath math="m = \Delta t/2"/>.
                    </p>}
                    ko={<p>
                        구간 <InlineMath math="[0, \Delta t]"/>에서 <InlineMath math="\omega(s)"/>와 <InlineMath math="f(s)"/>가 두 번 연속으로
                        미분 가능하다고 가정하고 <InlineMath math="m = \Delta t/2"/>라고 하자.
                    </p>}
                />
                <T en={<p>Step 1. The mean of the end values equals the middle value up to second order:</p>}
                   ko={<p>1단계. 양 끝 값의 평균은 2차 항까지 가운데 값과 같다.</p>}/>
                <BlockMath math="\bar\omega = \omega(m) + O(\Delta t^2), \qquad \bar f = f(m) + O(\Delta t^2)"/>
                <T
                    en={<p>
                        Step 2. The rotation over the interval is <InlineMath math="\operatorname{Exp}(\theta)"/>, where
                        the Magnus series gives
                    </p>}
                    ko={<p>
                        2단계. 구간의 회전은 <InlineMath math="\operatorname{Exp}(\theta)"/>이고, <InlineMath math="\theta"/>는 Magnus 급수로
                        나타난다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \theta &= \int_0^{\Delta t}\!\omega\,ds + \frac12 \int_0^{\Delta t}\!\Bigl(\int_0^{s}\!\omega(r)\,dr\Bigr) \times \omega(s)\,ds + \cdots \\ &= \bar\omega\,\Delta t + O(\Delta t^3) \end{aligned}"/>
                <T
                    en={<p>
                        The trapezoidal rule gives the first integral with an error of{" "}
                        <InlineMath math="O(\Delta t^3)"/>. In the second integral the constant part of{" "}
                        <InlineMath math="\omega"/> contributes{" "}
                        <InlineMath math="s\,\omega_0 \times \omega_0 = 0"/>, and the linear part contributes a term
                        proportional to <InlineMath math="\omega_0 \times \dot\omega\,\Delta t^3"/>.
                    </p>}
                    ko={<p>
                        첫 적분은 사다리꼴 공식으로 <InlineMath math="O(\Delta t^3)"/>의 오차 안에서 구해진다. 둘째 적분에서 <InlineMath math="\omega"/>의 상수
                        부분은 <InlineMath math="s\,\omega_0 \times \omega_0 = 0"/>이 되고, 일차 부분은{" "}
                        <InlineMath math="\omega_0 \times \dot\omega\,\Delta t^3"/>에 비례하는 항을 남긴다.
                    </p>}
                />
                <T
                    en={<p>
                        Step 3. By the same argument the orientation in the middle is known up to second order, so the
                        rotated force <InlineMath math="F(s) = R(s) f(s)"/> satisfies the midpoint rule:
                    </p>}
                    ko={<p>
                        3단계. 같은 이유로 가운데의 자세를 2차 항까지 알 수 있으므로, 돌린 힘 <InlineMath math="F(s) = R(s) f(s)"/>에 midpoint rule을 적용할 수
                        있다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \int_0^{\Delta t}\!F\,ds &= \Delta t\,F(m) + O(\Delta t^3) = \Delta t\,R_k\operatorname{Exp}(\tfrac12\bar\omega\Delta t)\,\bar f + O(\Delta t^3), \\ \int_0^{\Delta t}\!(\Delta t - s)\,F\,ds &= \tfrac12\Delta t^2\,F(m) + O(\Delta t^3) \end{aligned}"/>
                <T
                    en={<p>
                        Step 4. Rotation, velocity and position have local errors of{" "}
                        <InlineMath math="O(\Delta t^3)"/>. A time <InlineMath math="T"/> contains{" "}
                        <InlineMath math="T/\Delta t"/> steps, so the accumulated error is{" "}
                        <InlineMath math="O(\Delta t^2)"/>. ∎
                    </p>}
                    ko={<p>
                        4단계. 회전, 속도, 위치의 한 스텝 오차가 모두 <InlineMath math="O(\Delta t^3)"/>이다. 시간 <InlineMath math="T"/>에는{" "}
                        <InlineMath math="T/\Delta t"/>개의 스텝이 있으므로 쌓인 오차는 <InlineMath math="O(\Delta t^2)"/>이다. ∎
                    </p>}
                />
            </Proof>

            <h2>{t("One Interval by Hand", "손으로 적분하는 한 구간")}</h2>
            <T
                en={<p>
                    A robot drives on a circle of radius 1 m with the speed 1 m/s and always faces its direction of
                    motion. Its IMU reads the constant values <InlineMath math="\omega = (0, 0, 1)"/> rad/s and{" "}
                    <InlineMath math="f = (0, 1, 9.81)"/> m/s²: the centripetal acceleration to the left and the reaction
                    to gravity. At the start <InlineMath math="R = I"/>, <InlineMath math="p = 0"/> and{" "}
                    <InlineMath math="v = (1, 0, 0)"/>. One long interval of 0.1 s gives
                </p>}
                ko={<p>
                    로봇이 반지름 1 m인 원을 1 m/s로 돌며 항상 진행 방향을 바라본다. IMU의 측정값은 <InlineMath math="\omega = (0, 0, 1)"/> rad/s와{" "}
                    <InlineMath math="f = (0, 1, 9.81)"/> m/s²로 일정하다. 왼쪽을 향하는 구심가속도와 중력의 반작용이다. 처음에{" "}
                    <InlineMath math="R = I"/>, <InlineMath math="p = 0"/>, <InlineMath math="v = (1, 0, 0)"/>이다. 0.1초짜리 긴 구간 하나를
                    적분하면 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \bar a &= \operatorname{Exp}(0, 0, 0.05)\begin{bmatrix} 0 \\ 1 \\ 9.81 \end{bmatrix} + \begin{bmatrix} 0 \\ 0 \\ -9.81 \end{bmatrix} = \begin{bmatrix} -0.04998 \\ 0.99875 \\ 0 \end{bmatrix}, \\[4pt] v_1 &= \begin{bmatrix} 1 \\ 0 \\ 0 \end{bmatrix} + 0.1\,\bar a = \begin{bmatrix} 0.99500 \\ 0.09988 \\ 0 \end{bmatrix}, \\[4pt] p_1 &= 0.1\begin{bmatrix} 1 \\ 0 \\ 0 \end{bmatrix} + 0.005\,\bar a = \begin{bmatrix} 0.09975 \\ 0.00499 \\ 0 \end{bmatrix} \end{aligned}"/>
            <Terms items={[
                ["\\bar a", t("acceleration in world axes, computed with the heading 0.05 rad of the middle", "world 좌표의 가속도. 구간 가운데의 heading 0.05 rad로 계산한다")],
                ["v_1,\\ p_1", t("new term: velocity and position after 0.1 s", "새로 추가된 항. 0.1초 뒤의 속도와 위치")],
            ]}/>
            <T
                en={<p>
                    The exact values are <InlineMath math="v = (\cos 0.1, \sin 0.1, 0) = (0.99500, 0.09983, 0)"/> and{" "}
                    <InlineMath math="p = (\sin 0.1, 1 - \cos 0.1, 0) = (0.09983, 0.00500, 0)"/>. The position differs by
                    0.08 mm after one interval twenty times as long as those of the simulated IMU.
                </p>}
                ko={<p>
                    정확한 값은 <InlineMath math="v = (\cos 0.1, \sin 0.1, 0) = (0.99500, 0.09983, 0)"/>과{" "}
                    <InlineMath math="p = (\sin 0.1, 1 - \cos 0.1, 0) = (0.09983, 0.00500, 0)"/>이다. 시뮬레이션하는 IMU보다 스무 배 긴 구간인데도 위치의 차이는
                    0.08 mm다.
                </p>}
            />

            <h2>{t("Position Error of a Constant Bias", "일정한 bias가 만드는 위치 오차")}</h2>
            <T
                en={<p>
                    Consider a robot at rest whose biases are not fully corrected. An error{" "}
                    <InlineMath math="\delta b_a"/> of the accelerometer bias is integrated twice. An error{" "}
                    <InlineMath math="\delta b_g"/> of the gyroscope bias about a horizontal axis is integrated three
                    times: it tilts the estimated orientation by <InlineMath math="\delta b_g\,t"/>, and the reaction to
                    gravity then no longer cancels gravity but leaves a horizontal part of{" "}
                    <InlineMath math="g \sin(\delta b_g\,t)"/>. The horizontal position errors are
                </p>}
                ko={<p>
                    정지한 로봇에서 bias가 완전히 보정되지 않았다고 하자. accelerometer bias의 오차 <InlineMath math="\delta b_a"/>는 두 번 적분된다. 수평축에 대한
                    gyroscope bias의 오차 <InlineMath math="\delta b_g"/>는 세 번 적분된다. 추정한 자세가 <InlineMath math="\delta b_g\,t"/>만큼
                    기울고, 그러면 중력의 반작용이 중력과 상쇄되지 않아 수평 성분 <InlineMath math="g \sin(\delta b_g\,t)"/>가 남기 때문이다. 수평 위치 오차는 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \delta p_a(t) = \tfrac12\,\delta b_a\,t^2, \\[4pt] \delta p_g(t) = \frac{g\,\bigl(\delta b_g t - \sin \delta b_g t\bigr)}{\delta b_g^2} = \tfrac16\,g\,\delta b_g\,t^3 \Bigl(1 - \tfrac{(\delta b_g t)^2}{20} + \cdots\Bigr) \end{gathered}"/>
            <Terms items={[
                ["\\delta p_a", t("new term: position error caused by the accelerometer bias", "새로 추가된 항. accelerometer bias가 만드는 위치 오차")],
                ["\\delta p_g", t("new term: position error caused by the gyroscope bias", "새로 추가된 항. gyroscope bias가 만드는 위치 오차")],
                ["\\delta b_a", t("new term: remaining accelerometer bias along a horizontal axis", "새로 추가된 항. 수평축 방향으로 남은 accelerometer bias")],
                ["\\delta b_g", t("new term: remaining gyroscope bias about a horizontal axis", "새로 추가된 항. 수평축에 대해 남은 gyroscope bias")],
                ["g", <T en={<>magnitude of gravity, <InlineMath math="9.81\ \mathrm{m/s^2}"/></>} ko={<>중력가속도의 크기 <InlineMath math="9.81\ \mathrm{m/s^2}"/></>}/>],
                ["t", t("new term: time since the start", "새로 추가된 항. 시작한 뒤의 시간")],
            ]}/>
            <Proof title={t("Derivation of the two laws", "두 식의 유도")}>
                <T
                    en={<p>
                        The true orientation is <InlineMath math="I"/> and the true specific force is{" "}
                        <InlineMath math="(0, 0, g)"/>. With a bias error only in the accelerometer, the integrated
                        acceleration is constant:
                    </p>}
                    ko={<p>
                        실제 자세는 <InlineMath math="I"/>이고 실제 specific force는 <InlineMath math="(0, 0, g)"/>다. accelerometer에만 bias의 오차가
                        있으면 적분하는 가속도는 일정하다.
                    </p>}
                />
                <BlockMath math="\delta\dot v = \delta b_a \;\Rightarrow\; \delta v = \delta b_a\,t \;\Rightarrow\; \delta p = \tfrac12\delta b_a t^2"/>
                <T
                    en={<p>
                        With a bias error only in the gyroscope, about the <InlineMath math="y"/> axis, the estimated
                        orientation is a rotation by <InlineMath math="\beta = \delta b_g\,t"/>:
                    </p>}
                    ko={<p>
                        gyroscope의 <InlineMath math="y"/>축에만 bias의 오차가 있으면 추정한 자세는 각 <InlineMath math="\beta = \delta b_g\,t"/>의 회전이다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \delta\dot v_x &= \bigl(R_y(\beta)\,(0, 0, g)^\top\bigr)_x = g \sin(\delta b_g t), \\ \delta v_x &= \frac{g}{\delta b_g}\bigl(1 - \cos \delta b_g t\bigr), \\ \delta p_x &= \frac{g}{\delta b_g}\Bigl(t - \frac{\sin \delta b_g t}{\delta b_g}\Bigr) \end{aligned}"/>
                <T
                    en={<p>
                        Inserting <InlineMath math="\sin x = x - x^3/6 + x^5/120 - \cdots"/> gives the cubic law, and the
                        next term is smaller by the factor <InlineMath math="x^2/20"/>. A bias about the vertical axis
                        turns only the heading. It has no effect at rest, because the force stays vertical. ∎
                    </p>}
                    ko={<p>
                        <InlineMath math="\sin x = x - x^3/6 + x^5/120 - \cdots"/>를 넣으면 세제곱에 비례하는 식을 얻는다. 다음 항은{" "}
                        <InlineMath math="x^2/20"/>배로 작다. 연직축에 대한 bias는 heading만 돌린다. 이때 힘은 계속 연직 방향이므로 정지 상태에서는 위치에 영향이 없다. ∎
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The table compares the laws with the integration of simulated samples of a robot at rest, for{" "}
                        <InlineMath math="\delta b_a = 0.1\ \mathrm{m/s^2}"/> and{" "}
                        <InlineMath math="\delta b_g = 0.01\ \mathrm{rad/s}"/> (0.57 °/s).
                    </p>
                    <table>
                        <thead><tr><th>Time</th><th>Accelerometer bias, <InlineMath math="t^2"/> law</th><th>Gyroscope bias, <InlineMath math="t^3"/> law</th><th>Gyroscope bias, integrated</th></tr></thead>
                        <tbody>
                            <tr><td>1 s</td><td>0.05 m</td><td>0.01635 m</td><td>0.01635 m</td></tr>
                            <tr><td>10 s</td><td>5.0 m</td><td>16.35 m</td><td>16.34 m</td></tr>
                            <tr><td>30 s</td><td>45 m</td><td>441.5 m</td><td>439.5 m</td></tr>
                            <tr><td>60 s</td><td>180 m</td><td>3532 m</td><td>3469 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        In the first seconds the accelerometer bias dominates, later the gyroscope bias. The two are
                        equal at <InlineMath math="t = 3\,\delta b_a / (g\,\delta b_g)"/>, here 3.1 s. The deviation of 1.8%
                        at 60 s agrees with <InlineMath math="(\delta b_g t)^2/20 = 0.018"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        정지한 로봇의 sample을 시뮬레이션해 적분한 결과와 두 식을 비교하면 다음과 같다. <InlineMath math="\delta b_a = 0.1\ \mathrm{m/s^2}"/>,{" "}
                        <InlineMath math="\delta b_g = 0.01\ \mathrm{rad/s}"/>(0.57 °/s)이다.
                    </p>
                    <table>
                        <thead><tr><th>시간</th><th>accelerometer bias, <InlineMath math="t^2"/> 식</th><th>gyroscope bias, <InlineMath math="t^3"/> 식</th><th>gyroscope bias, 적분한 결과</th></tr></thead>
                        <tbody>
                            <tr><td>1 s</td><td>0.05 m</td><td>0.01635 m</td><td>0.01635 m</td></tr>
                            <tr><td>10 s</td><td>5.0 m</td><td>16.35 m</td><td>16.34 m</td></tr>
                            <tr><td>30 s</td><td>45 m</td><td>441.5 m</td><td>439.5 m</td></tr>
                            <tr><td>60 s</td><td>180 m</td><td>3532 m</td><td>3469 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        처음 몇 초는 accelerometer bias의 영향이 크고, 그 뒤에는 gyroscope bias의 영향이 더 크다. 둘은{" "}
                        <InlineMath math="t = 3\,\delta b_a / (g\,\delta b_g)"/>, 이 예에서는 3.1초에 같아진다. 60초에서 1.8% 벌어진 것은{" "}
                        <InlineMath math="(\delta b_g t)^2/20 = 0.018"/>과 일치한다.
                    </p>
                </>}
            />

            <h2>{t("Position Error of the Noise", "Noise가 만드는 위치 오차")}</h2>
            <T
                en={<p>
                    The noise terms are random, so the result is a standard deviation. Every noise source reaches the
                    position through a chain of integrators, and the number of integrators sets the exponent of time.
                    For one horizontal axis of a robot at rest:
                </p>}
                ko={<p>
                    noise는 random이므로 결과는 표준편차로 나타난다. 모든 noise는 몇 번의 적분을 거쳐 위치에 이르고, 적분의 횟수가 시간의 지수를 정한다. 정지한 로봇의 수평 한 축에서는
                    다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \sigma_p^{(a)} &= \frac{\sigma_a\,t^{3/2}}{\sqrt 3}, & \sigma_p^{(g)} &= \frac{g\,\sigma_g\,t^{5/2}}{\sqrt{20}}, \\[4pt] \sigma_p^{(ba)} &= \frac{\sigma_{ba}\,t^{5/2}}{\sqrt{20}}, & \sigma_p^{(bg)} &= \frac{g\,\sigma_{bg}\,t^{7/2}}{\sqrt{252}} \end{aligned}"/>
            <Terms items={[
                ["\\sigma_p^{(a)},\\ \\sigma_p^{(g)}", t("new term: standard deviation of the position from the accelerometer noise and the gyroscope noise", "새로 추가된 항. accelerometer noise와 gyroscope noise가 만드는 위치의 표준편차")],
                ["\\sigma_p^{(ba)},\\ \\sigma_p^{(bg)}", t("new term: standard deviation of the position from the two bias random walks", "새로 추가된 항. 두 bias random walk가 만드는 위치의 표준편차")],
                ["\\sigma_a,\\ \\sigma_g", t("new term: noise densities of the accelerometer and the gyroscope", "새로 추가된 항. accelerometer와 gyroscope의 noise density")],
                ["\\sigma_{ba},\\ \\sigma_{bg}", t("new term: densities of the bias random walks", "새로 추가된 항. bias random walk의 density")],
                ["g,\\ t", t("magnitude of gravity, time since the start", "중력가속도의 크기와 시작한 뒤의 시간")],
            ]}/>
            <Proof title={t("Variance of white noise after repeated integration", "반복해서 적분한 white noise의 variance")}>
                <T
                    en={<p>
                        Let white noise of density <InlineMath math="\sigma"/> pass through{" "}
                        <InlineMath math="n + 1"/> integrators. An impulse at time <InlineMath math="s"/> has grown to{" "}
                        <InlineMath math="(t - s)^n/n!"/> at time <InlineMath math="t"/>. The noise at different times is
                        independent, so the variances add:
                    </p>}
                    ko={<p>
                        density가 <InlineMath math="\sigma"/>인 white noise를 <InlineMath math="n + 1"/>번 적분한다고 하자. 시각{" "}
                        <InlineMath math="s"/>에 들어온 impulse는 시각 <InlineMath math="t"/>에 <InlineMath math="(t - s)^n/n!"/>이 된다. 서로 다른
                        시각의 noise는 독립이므로 variance를 더할 수 있다.
                    </p>}
                />
                <BlockMath math="\operatorname{Var} = \sigma^2 \int_0^t \Bigl(\frac{(t-s)^n}{n!}\Bigr)^2 ds = \frac{\sigma^2\,t^{2n+1}}{(2n+1)\,(n!)^2}"/>
                <T
                    en={<p>
                        Accelerometer noise passes two integrators, <InlineMath math="n = 1"/>, which gives{" "}
                        <InlineMath math="t^3/3"/>. The accelerometer bias random walk passes three,{" "}
                        <InlineMath math="n = 2"/>, which gives <InlineMath math="t^5/20"/>. Gyroscope noise also passes
                        three, with the factor <InlineMath math="g"/> between tilt and acceleration. The gyroscope bias
                        random walk passes four, <InlineMath math="n = 3"/>, which gives{" "}
                        <InlineMath math="t^7/(7 \cdot 36) = t^7/252"/>. ∎
                    </p>}
                    ko={<p>
                        accelerometer noise는 두 번 적분되므로 <InlineMath math="n = 1"/>이고 <InlineMath math="t^3/3"/>을 얻는다. accelerometer bias의
                        random walk는 세 번 적분되므로 <InlineMath math="n = 2"/>이고 <InlineMath math="t^5/20"/>이다. gyroscope noise도 세 번 적분되며
                        기울기에서 가속도로 갈 때 <InlineMath math="g"/>가 곱해진다. gyroscope bias의 random walk는 네 번 적분되므로{" "}
                        <InlineMath math="n = 3"/>이고 <InlineMath math="t^7/(7 \cdot 36) = t^7/252"/>이다. ∎
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    With the densities of the table above, the four values after 10 s are 0.365 m, 1.387 m, 0.071 m and
                    0.195 m. A Monte Carlo run with 200 simulated axes per source gave 0.363 m, 1.359 m, 0.073 m
                    and 0.208 m, which is consistent with the 5% standard error of an estimate from 200 values. A perfectly calibrated
                    IMU of this grade still loses more than one meter in ten seconds, so another sensor must correct it.
                </p>}
                ko={<p>
                    위의 표에 있는 density로 계산하면 10초 뒤의 네 값은 차례로 0.365 m, 1.387 m, 0.071 m, 0.195 m다. noise마다 축 200개를 시뮬레이션한 Monte Carlo
                    결과는 0.363 m, 1.359 m, 0.073 m, 0.208 m로, 표본 200개로 구한 표준편차의 standard error인 5% 안팎에서 일치한다. bias를 완벽하게 보정해도 이 등급의
                    IMU는 10초에 1 m 넘게 어긋나므로 다른 센서로 보정해야 한다.
                </p>}
            />

            <h2>{t("The Allan Variance", "Allan variance")}</h2>
            <T
                en={<p>
                    The densities can be measured from a long recording at rest. The reading at rest is noise plus a
                    drifting bias, and the two are separated by averaging over different times. The recording is divided
                    into clusters of length <InlineMath math="\tau"/>, and the averages of successive clusters are
                    compared:
                </p>}
                ko={<p>
                    noise density는 정지 상태에서 오래 기록한 데이터로 측정한다. 정지 상태의 측정값은 noise와 천천히 변하는 bias의 합이고, 평균을 내는 시간을 바꾸면 둘을 구분할 수
                    있다. 기록을 길이 <InlineMath math="\tau"/>인 cluster로 나누고 이웃한 cluster의 평균을 비교한다.
                </p>}
            />
            <BlockMath math="\sigma_A^2(\tau) = \tfrac12\,\mathbb{E}\bigl[(\bar y_{k+1} - \bar y_k)^2\bigr] = \frac{N^2}{\tau} + \frac{K^2\,\tau}{3}"/>
            <Terms items={[
                ["\\sigma_A^2(\\tau)", <T en={<>new term: Allan variance. Its square root <InlineMath math="\sigma_A"/> is the Allan deviation</>} ko={<>새로 추가된 항. Allan variance. 제곱근 <InlineMath math="\sigma_A"/>는 Allan deviation이라고 한다</>}/>],
                ["\\tau", t("new term: cluster time, the length of one cluster", "새로 추가된 항. cluster time. cluster 하나의 길이")],
                ["\\bar y_k", t("new term: mean reading in cluster k", "새로 추가된 항. cluster k에서 측정값의 평균")],
                ["\\mathbb{E}", t("new term: mean over all pairs of successive clusters", "새로 추가된 항. 이웃한 cluster의 모든 쌍에 대한 평균")],
                ["N", <T en={<>new term: density of the white noise (<InlineMath math="\sigma_g"/> or <InlineMath math="\sigma_a"/>)</>} ko={<>새로 추가된 항. white noise의 density (<InlineMath math="\sigma_g"/> 또는 <InlineMath math="\sigma_a"/>)</>}/>],
                ["K", <T en={<>new term: density of the bias random walk (<InlineMath math="\sigma_{bg}"/> or <InlineMath math="\sigma_{ba}"/>)</>} ko={<>새로 추가된 항. bias random walk의 density (<InlineMath math="\sigma_{bg}"/> 또는 <InlineMath math="\sigma_{ba}"/>)</>}/>],
            ]}/>
            <Proof title={t("The two terms of the Allan variance", "Allan variance의 두 항")}>
                <T
                    en={<p>
                        White noise: the averages of two clusters are independent, and each has the variance{" "}
                        <InlineMath math="N^2\tau/\tau^2 = N^2/\tau"/>.
                    </p>}
                    ko={<p>
                        white noise: 두 cluster의 평균은 독립이고, 각각의 variance는 <InlineMath math="N^2\tau/\tau^2 = N^2/\tau"/>이다.
                    </p>}
                />
                <BlockMath math="\tfrac12\Bigl(\frac{N^2}{\tau} + \frac{N^2}{\tau}\Bigr) = \frac{N^2}{\tau}"/>
                <T
                    en={<p>
                        Random walk: an increment <InlineMath math="n\,ds"/> of the bias at time{" "}
                        <InlineMath math="s"/> raises everything after it. In the first cluster it raises the average by
                        the share <InlineMath math="(\tau - s)/\tau"/> and the second average by 1, so the difference
                        changes by <InlineMath math="s/\tau"/>. In the second cluster the share decreases linearly to
                        zero. The variance of the difference is
                    </p>}
                    ko={<p>
                        random walk: 시각 <InlineMath math="s"/>에 생긴 bias의 증분 <InlineMath math="n\,ds"/>는 그 뒤의 값을 모두 바꾼다. 첫 cluster 안의
                        증분은 첫 평균을 <InlineMath math="(\tau - s)/\tau"/>의 비율로, 둘째 평균을 1의 비율로 바꾸므로 차이는{" "}
                        <InlineMath math="s/\tau"/>의 비율로 변한다. 둘째 cluster에서는 이 비율이 0까지 linear하게 줄어든다. 따라서 차이의 variance는 다음과 같다.
                    </p>}
                />
                <BlockMath math="K^2\Bigl[\int_0^{\tau}\!\frac{s^2}{\tau^2}\,ds + \int_\tau^{2\tau}\!\frac{(2\tau - s)^2}{\tau^2}\,ds\Bigr] = \frac{2K^2\tau}{3}, \qquad \tfrac12 \cdot \frac{2K^2\tau}{3} = \frac{K^2\tau}{3}"/>
                <T en={<p>The two processes are independent, so their variances add. ∎</p>} ko={<p>두 과정은 독립이므로 variance를 더한다. ∎</p>}/>
            </Proof>
            <T
                en={<>
                    <p>
                        On a plot with two logarithmic axes the deviation falls with the slope −1/2, reaches a minimum
                        and rises with the slope +1/2. The value of the falling line at{" "}
                        <InlineMath math="\tau = 1"/> s is <InlineMath math="N"/>, and the value of the rising line at{" "}
                        <InlineMath math="\tau = 3"/> s is <InlineMath math="K"/>. The minimum lies at
                    </p>
                </>}
                ko={<p>
                    두 축을 모두 로그 눈금으로 그리면 Allan deviation은 기울기 −1/2로 내려가다 최솟값을 지나 기울기 +1/2로 올라간다. 내려가는 직선의{" "}
                    <InlineMath math="\tau = 1"/>초에서의 값이 <InlineMath math="N"/>이고, 올라가는 직선의 <InlineMath math="\tau = 3"/>초에서의 값이{" "}
                    <InlineMath math="K"/>다. 최솟값은 다음 위치에 있다.
                </p>}
            />
            <BlockMath math="\tau_{\min} = \sqrt 3\,\frac{N}{K}, \qquad \sigma_A(\tau_{\min}) = \sqrt{\frac{2NK}{\sqrt 3}}"/>
            <Terms items={[
                ["\\tau_{\\min}", t("new term: cluster time at which the Allan variance is smallest", "새로 추가된 항. Allan variance가 가장 작은 cluster time")],
                ["\\sigma_A", t("new term: Allan deviation", "새로 추가된 항. Allan deviation")],
                ["N,\\ K", t("densities of the white noise and of the bias random walk", "white noise와 bias random walk의 density")],
            ]}/>
            <T
                en={<>
                    <p>
                        For the simulated gyroscope, <InlineMath math="N = 0.002"/> and{" "}
                        <InlineMath math="K = 0.0001"/> give <InlineMath math="\tau_{\min} = 34.6"/> s and a deviation of
                        0.00048 rad/s. From a simulated recording of one hour at 50 Hz, a least-squares fit of the model
                        to 25 cluster times returned <InlineMath math="N = 0.002000"/> and{" "}
                        <InlineMath math="K = 0.0000911"/>. The second value is 9% too small, because the long clusters
                        that determine it are few: the recording holds only twelve of the longest ones.
                    </p>
                    <p>
                        Real sensors show further terms. Flicker noise in the electronics, called bias instability,
                        flattens the curve around the minimum. El-Sheimy et al. (2008) list the terms and their slopes.
                        In a filter the measured densities are often increased by a factor of several, because
                        vibration, temperature and scale-factor errors are absent from a recording at rest.
                    </p>
                </>}
                ko={<>
                    <p>
                        시뮬레이션하는 gyroscope에서는 <InlineMath math="N = 0.002"/>, <InlineMath math="K = 0.0001"/>이므로{" "}
                        <InlineMath math="\tau_{\min} = 34.6"/>초이고 그때의 Allan deviation은 0.00048 rad/s다. 50 Hz로 한 시간 동안 기록한 데이터를 시뮬레이션하고
                        cluster time 25개에 모델을 least squares로 맞추면 <InlineMath math="N = 0.002000"/>,{" "}
                        <InlineMath math="K = 0.0000911"/>을 얻는다. <InlineMath math="K"/>가 9% 작게 나온 것은 이 값을 정하는 긴 cluster의 수가 적기 때문이다. 가장 긴
                        cluster는 기록 전체에 열두 개뿐이다.
                    </p>
                    <p>
                        실제 센서에는 다른 항도 있다. 전자회로의 flicker noise는 최솟값 근처의 곡선을 평평하게 만들며, 이를 bias instability라고 한다. El-Sheimy et al.
                        (2008)에 각 항과 기울기가 정리되어 있다. 진동, 온도 변화, scale factor의 오차는 정지 상태의 기록에 나타나지 않으므로, filter에서는 측정한 density를 몇 배
                        키워 쓰는 경우가 많다.
                    </p>
                </>}
            />

            <h2>{t("Initialization at Rest", "정지 상태의 initialization")}</h2>
            <T
                en={<p>
                    While the robot stands still, the true angular rate is zero and the specific force is the reaction to
                    gravity. The mean readings over the rest period determine
                </p>}
                ko={<p>
                    로봇이 서 있는 동안 실제 각속도는 0이고 specific force는 중력의 반작용이다. 이 시간 동안의 평균으로 다음 값을 구할 수 있다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \hat b_g = \bar\omega, \qquad \bar f = R^\top \begin{bmatrix} 0 \\ 0 \\ g \end{bmatrix} + b_a, \\[4pt] \hat\varphi = \operatorname{atan2}(\bar f_y, \bar f_z), \qquad \hat\vartheta = \operatorname{atan2}\bigl(-\bar f_x, \sqrt{\bar f_y^2 + \bar f_z^2}\bigr), \\[4pt] \hat b_a = \Bigl(1 - \frac{g}{\lVert \bar f\rVert}\Bigr)\bar f \end{gathered}"/>
            <Terms items={[
                ["\\bar\\omega,\\ \\bar f", t("mean readings of the gyroscope and the accelerometer at rest", "정지 상태에서 gyroscope와 accelerometer 측정값의 평균")],
                ["\\hat b_g,\\ \\hat b_a", t("new term: estimated biases", "새로 추가된 항. 추정한 bias")],
                ["\\hat\\varphi,\\ \\hat\\vartheta", t("new term: estimated roll and pitch", "새로 추가된 항. 추정한 roll과 pitch")],
                ["R", t("orientation of the body in the world", "world에서 본 body의 자세")],
                ["b_a", t("true accelerometer bias", "실제 accelerometer bias")],
                ["g", t("magnitude of gravity", "중력가속도의 크기")],
            ]}/>
            <T
                en={<p>
                    The gyroscope bias follows directly. Its error is a sum of two parts, the noise of the average and
                    the change of the bias during the averaging. Relative to the bias at the end of a rest period of
                    length <InlineMath math="T"/>, the variance is <InlineMath math="N^2/T + K^2 T/3"/>. This is the
                    expression of the Allan variance, so averaging for longer than{" "}
                    <InlineMath math="\tau_{\min}"/> does not improve the estimate.
                </p>}
                ko={<p>
                    gyroscope bias는 바로 구해진다. 그 오차는 평균에 남은 noise와, 평균을 내는 동안 bias가 변한 양으로 이루어진다. 길이 <InlineMath math="T"/>인 정지
                    구간의 끝에서의 bias를 기준으로 하면 variance는 <InlineMath math="N^2/T + K^2 T/3"/>이다. Allan variance와 같은 식이므로{" "}
                    <InlineMath math="\tau_{\min}"/>보다 오래 평균을 내도 추정은 나아지지 않는다.
                </p>}
            />
            <T
                en={<p>
                    The accelerometer cannot separate its bias from the tilt. The heading does not appear in the
                    equations at all. The three numbers <InlineMath math="\bar f"/> depend on five unknowns: roll, pitch
                    and three bias components. Only the part of the bias along gravity changes the length of{" "}
                    <InlineMath math="\bar f"/> and can be estimated. The perpendicular part turns the measured vertical
                    and is absorbed as a tilt error of
                </p>}
                ko={<p>
                    accelerometer는 bias와 기울기를 구분하지 못한다. heading은 식에 아예 나타나지 않는다. 측정한 세 수 <InlineMath math="\bar f"/>에 걸린 미지수는 roll,
                    pitch, bias의 세 성분까지 다섯 개다. 중력 방향의 bias만 <InlineMath math="\bar f"/>의 길이를 바꾸므로 추정할 수 있다. 중력에 수직인 성분은 측정한 연직
                    방향을 돌리고, 다음과 같은 기울기 오차로 남는다.
                </p>}
            />
            <BlockMath math="\delta\theta_{\text{tilt}} \approx \frac{\lVert b_{a,\perp}\rVert}{g}"/>
            <Terms items={[
                ["\\delta\\theta_{\\text{tilt}}", t("new term: error of roll and pitch after the initialization, in rad", "새로 추가된 항. initialization 뒤에 남는 roll과 pitch의 오차 (rad)")],
                ["b_{a,\\perp}", t("new term: part of the accelerometer bias perpendicular to gravity", "새로 추가된 항. accelerometer bias 가운데 중력에 수직인 성분")],
                ["g", t("magnitude of gravity", "중력가속도의 크기")],
            ]}/>
            <T
                en={<>
                    <p>
                        In the scenario room03_imu_rest the robot stands for 5.5 s and then walks. The true accelerometer
                        bias starts at (0.12, −0.10, 0.15) m/s², and the initialization returned (0.007, 0.002, 0.156):
                        only the vertical part is found. The predicted tilt error of 0.0159 rad = 0.91° compares with a
                        measured one of 0.93°. The gyroscope bias (0.030, −0.020, 0.015) rad/s was estimated as (0.0302,
                        −0.0195, 0.0124). The position errors of the integration after the start of the motion are:
                    </p>
                    <table>
                        <thead><tr><th>Initialization</th><th>1 s</th><th>2 s</th><th>5 s</th><th>10 s</th></tr></thead>
                        <tbody>
                            <tr><td>none, biases zero</td><td>0.137 m</td><td>0.683 m</td><td>7.00 m</td><td>38.1 m</td></tr>
                            <tr><td>gyroscope bias only</td><td>0.117 m</td><td>0.465 m</td><td>2.54 m</td><td>8.34 m</td></tr>
                            <tr><td>gyroscope bias, tilt and vertical bias</td><td>0.013 m</td><td>0.047 m</td><td>1.05 m</td><td>7.15 m</td></tr>
                            <tr><td>true state and biases</td><td>0.019 m</td><td>0.052 m</td><td>0.181 m</td><td>0.718 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The initialized solution equals the one with the true values for two seconds and becomes worse
                        afterward. At the initial heading the tilt error and the horizontal bias cancel exactly. When the
                        robot has turned by the angle <InlineMath math="\psi"/>, the bias has turned with it but the tilt
                        error has stayed fixed in the world, and an acceleration error of{" "}
                        <InlineMath math="2\,\lVert b_{a,\perp}\rVert \sin(\psi/2)"/> remains. The horizontal bias
                        therefore becomes observable only by motion, together with a second sensor.
                    </p>
                </>}
                ko={<>
                    <p>
                        시나리오 room03_imu_rest에서 로봇은 5.5초 동안 서 있다가 걷기 시작한다. 실제 accelerometer bias는 처음에 (0.12, −0.10, 0.15) m/s²이고,
                        initialization으로 구한 값은 (0.007, 0.002, 0.156)이다. 연직 성분만 구해졌다. 식으로 예측한 기울기 오차는 0.0159 rad = 0.91°이고 실제 오차는
                        0.93°다. gyroscope bias (0.030, −0.020, 0.015) rad/s는 (0.0302, −0.0195, 0.0124)로 추정했다. 걷기 시작한 뒤의 위치 오차는 다음과 같다.
                    </p>
                    <table>
                        <thead><tr><th>initialization</th><th>1 s</th><th>2 s</th><th>5 s</th><th>10 s</th></tr></thead>
                        <tbody>
                            <tr><td>없음, bias를 0으로 둔다</td><td>0.137 m</td><td>0.683 m</td><td>7.00 m</td><td>38.1 m</td></tr>
                            <tr><td>gyroscope bias만</td><td>0.117 m</td><td>0.465 m</td><td>2.54 m</td><td>8.34 m</td></tr>
                            <tr><td>gyroscope bias, 기울기, 연직 방향의 bias</td><td>0.013 m</td><td>0.047 m</td><td>1.05 m</td><td>7.15 m</td></tr>
                            <tr><td>실제 상태와 실제 bias</td><td>0.019 m</td><td>0.052 m</td><td>0.181 m</td><td>0.718 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        initialization을 한 결과는 2초 동안 참값을 쓴 결과와 비슷하고, 그 뒤에는 나빠진다. 처음 heading에서는 기울기 오차와 수평 bias가 정확히 상쇄된다. 로봇이 각{" "}
                        <InlineMath math="\psi"/>만큼 돌면 bias는 로봇과 함께 돌지만 기울기 오차는 world에 고정되어 있어{" "}
                        <InlineMath math="2\,\lVert b_{a,\perp}\rVert \sin(\psi/2)"/>만큼의 가속도 오차가 남는다. 따라서 수평 방향의 bias는 로봇이 움직이고 다른
                        센서가 있어야 관측할 수 있다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Cost.</strong> One interval needs two rotation exponentials, two 3 × 3 products and one
                        rotated vector. Time and memory per sample are constant. In the browser engine of this page, 6000
                        intervals take about 2 ms.</li>
                    <li><strong>Order.</strong> The orientation is exact for a constant rate. In general the method is of second
                        order in the interval.</li>
                    <li><strong>Unbounded error.</strong> Every error source contributes a positive power of time. No
                        choice of the integration method changes the exponents, since they follow from the number of
                        integrators.</li>
                    <li><strong>Numerical drift of the rotation.</strong> A product of many rotation matrices leaves the
                        group by rounding only. After 6000 factors the deviation from orthogonality is of the order
                        10⁻¹⁴, so no normalization is needed at this length.</li>
                </ul>}
                ko={<ul>
                    <li><strong>계산량.</strong> 구간마다 회전의 exponential 두 번, 3 × 3 행렬 곱 두 번, 벡터의 회전 한 번이 필요하다. sample 하나에 드는 시간과 메모리는
                        일정하다. 이 페이지의 브라우저 엔진은 구간 6000개를 2 ms쯤에 적분한다.</li>
                    <li><strong>정확도의 차수.</strong> 각속도가 일정하면 자세의 적분은 정확하다. 일반적으로는 간격에 대해 2차 방법이다.</li>
                    <li><strong>끝없이 커지는 오차.</strong> 모든 오차가 시간의 양의 거듭제곱으로 커진다. 지수는 적분의 횟수로 정해지므로 적분 방법을 바꾸어도 달라지지 않는다.</li>
                    <li><strong>회전행렬의 수치 오차.</strong> 회전행렬을 여러 번 곱해도 반올림 오차만큼만 직교성을 잃는다. 6000번 곱한 뒤의 어긋남은 10⁻¹⁴ 정도여서 이
                        길이에서는 normalization이 필요 없다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The input is the list of time-stamped samples and the length of the rest period. The state is one
                    rotation matrix and two vectors, and the biases stay constant after the initialization. The loop runs
                    over pairs of successive samples.
                </p>}
                ko={<p>
                    입력은 시각이 붙은 sample의 목록과 정지 구간의 길이다. 상태는 회전행렬 하나와 벡터 두 개이고, bias는 initialization 뒤에 바뀌지 않는다. 이웃한 sample의 쌍을
                    차례로 처리한다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Average the samples of the rest period. The heading cannot be measured and is set to zero, which
                        defines the direction of the world axes.</li>
                    <li>Average the two readings and subtract the biases. The time step comes from the stamps, since
                        samples can be lost.</li>
                    <li>Rotate the force with the orientation in the middle of the interval. The orientation at the start
                        would reduce the method to first order.</li>
                    <li>Integrate the position before the velocity, because it uses the velocity at the start of the
                        interval, and multiply the rotation from the right, because the rate is given in body axes.</li>
                </ol>}
                ko={<ol>
                    <li>정지 구간의 sample을 평균한다. heading은 측정할 수 없으므로 0으로 두고, 이 선택이 world 축의 방향을 정한다.</li>
                    <li>두 측정값의 평균에서 bias를 뺀다. sample이 빠질 수 있으므로 시간 간격은 stamp에서 구한다.</li>
                    <li>구간 가운데의 자세로 힘을 돌린다. 구간 시작의 자세를 쓰면 정확도가 1차로 낮아진다.</li>
                    <li>위치에는 구간 시작의 속도가 필요하므로 위치를 속도보다 먼저 적분한다. 각속도는 body 좌표의 값이므로 회전은 오른쪽에 곱한다.</li>
                </ol>}
            />

            <h2>{t("Limits of the Model", "모델의 한계")}</h2>
            <T
                en={<ul>
                    <li><strong>Rotation of the Earth.</strong> The model treats the world as an inertial frame. The Earth
                        turns by 7.3 · 10⁻⁵ rad/s, which is about 400 times less than the gyroscope bias of
                        0.03 rad/s in the scenario above. For a navigation-grade gyroscope the rotation must be modeled.</li>
                    <li><strong>Scale factor and misalignment.</strong> A real sensor multiplies the signal by a matrix
                        close to the identity. An error of 1% in the vertical accelerometer has the same effect at rest
                        as a bias of 0.1 m/s². In contrast to a bias, the effect of the gyroscope scale factor grows with
                        the angle turned.</li>
                    <li><strong>Motion during the initialization.</strong> A robot that accelerates at 0.1 m/s² while it is
                        assumed to be at rest receives a tilt error of 0.1/9.81 rad = 0.58°. The variance of the samples
                        should be compared with the known noise before the average is accepted.</li>
                    <li><strong>Vibration.</strong> Motion faster than half the sampling rate appears as a slow motion after
                        sampling. Neither averaging nor a filter can remove it afterward.</li>
                </ul>}
                ko={<ul>
                    <li><strong>지구의 자전.</strong> 이 모델은 world를 inertial frame으로 본다. 지구의 자전은 7.3 · 10⁻⁵ rad/s로, 위 시나리오의 gyroscope bias 0.03 rad/s보다
                        400배쯤 작다. navigation-grade gyroscope에서는 자전도 모델에 넣어야 한다.</li>
                    <li><strong>Scale factor와 misalignment.</strong> 실제 센서는 신호에 단위행렬에 가까운 행렬을 곱해 내보낸다. 연직 방향 accelerometer의 scale factor가 1%
                        틀리면 정지 상태에서 0.1 m/s²의 bias와 같은 영향을 준다. bias와 달리 gyroscope의 scale factor 오차는 회전한 각도에 비례해 커진다.</li>
                    <li><strong>Initialization 중의 움직임.</strong> 정지해 있다고 가정한 로봇이 0.1 m/s²로 가속하면 기울기 오차가 0.1/9.81 rad = 0.58° 생긴다. 평균을 쓰기 전에
                        sample의 variance를 알려진 noise와 비교해야 한다.</li>
                    <li><strong>진동.</strong> sampling rate의 절반보다 빠른 움직임은 sampling한 뒤에 느린 움직임으로 나타난다. 이렇게 섞인 성분은 나중에 평균이나 filter로 없앨 수
                        없다.</li>
                </ul>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    A quadruped walks around a room for 30 s with a 200 Hz IMU. The red robot is the pose integrated from
                    the IMU alone, started at the true state. The sliders set the bias that remains after calibration.
                    With <strong>robot stands still</strong> the red curve follows the dashed laws. While the robot walks,
                    the same bias causes less error, because the bias turns with the robot and partly cancels: with
                    0.01 rad/s the error after 30 s is 67 m instead of 440 m. An estimate below the floor is drawn on the
                    floor, and the stated error includes the height.
                </p>}
                ko={<p>
                    4족보행 로봇이 200 Hz IMU를 달고 30초 동안 방을 돈다. 빨간 로봇은 실제 상태에서 시작해 IMU만 적분한 pose다. 슬라이더로 보정하고 남은 bias를 정한다.{" "}
                    <strong>로봇이 서 있다</strong>를 고르면 빨간 곡선이 점선의 식을 따라간다. 로봇이 걸으면 bias의 방향도 로봇과 함께 돌아 일부 상쇄되므로 같은 bias에서도
                    오차가 작다. 0.01 rad/s일 때 30초 뒤의 오차는 440 m가 아니라 67 m다. 추정이 바닥 아래로 내려가면 바닥에
                    그리며, 표시하는 오차에는 높이의 오차도 들어 있다.
                </p>}
            />
            <DeadReckoningDemo/>
            <T
                en={<p>
                    The second demo records one gyroscope axis at rest and computes its Allan deviation. A recording of
                    five minutes determines <InlineMath math="N"/> well, but its longest cluster of about 30 s often does
                    not reach the rising part of the curve, and <InlineMath math="K"/> is then unreliable.
                </p>}
                ko={<p>
                    둘째 데모는 정지한 gyroscope의 한 축을 기록하고 Allan deviation을 구한다. 5분짜리 기록으로도 <InlineMath math="N"/>은 잘 구해진다. 하지만 가장 긴 cluster가
                    30초쯤이어서 곡선이 올라가는 부분에 이르지 못하는 경우가 많고, 이때 <InlineMath math="K"/>는 믿기 어렵다.
                </p>}
            />
            <AllanDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The integration and the initialization are in the core module strapdown, because the filter and the
                    preintegration use them too. The module imu_model holds the closed-form error laws and the Allan
                    variance.
                </p>}
                ko={<p>
                    적분과 initialization은 filter와 preintegration도 쓰므로 core의 strapdown에 있다. imu_model에는 오차의 closed form과 Allan variance가 있다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/core/strapdown.py", pyStrapdown), file("python/slam/inertial/imu_model.py", pyModel)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/src/core/strapdown.cpp", cppStrapdown), file("cpp/src/inertial/imu_model.cpp", cppModel)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    N. El-Sheimy, H. Hou, X. Niu,{" "}
                    <a href="https://doi.org/10.1109/TIM.2007.908635" target="_blank" rel="noopener noreferrer"><em>Analysis
                    and Modeling of Inertial Sensors Using Allan Variance</em></a>, IEEE Transactions on Instrumentation
                    and Measurement 57(1), 2008 — {t("error terms of inertial sensors and their Allan variance", "관성 센서의 오차 항과 각각의 Allan variance")}.
                </li>
                <li>
                    J. Solà,{" "}
                    <a href="https://arxiv.org/abs/1711.02508" target="_blank" rel="noopener noreferrer"><em>Quaternion
                    kinematics for the error-state Kalman filter</em></a>, arXiv:1711.02508, 2017 — {t("measurement model and kinematics of the IMU", "IMU의 measurement model과 운동 방정식")}.
                </li>
            </ol>
        </>
    )
}

export default ImuModelPage
