import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import MotionDemo from "../../../components/panels/foundations/MotionDemo";
import pyImpl from "../../../../../python/slam/foundations/motion_models.py?raw";
import cppHeader from "../../../../../cpp/include/slam/foundations/motion_models.hpp?raw";
import cppImpl from "../../../../../cpp/src/foundations/motion_models.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `def sample_motion_odometry(x, m):            # m: relative pose reported by the odometry
    rot1, trans, rot2 = decompose(m)                              # 1
    v1, vt, v2 = variances(rot1, trans, rot2)
    rot1 += gaussian(0, sqrt(v1))                                 # 2
    trans += gaussian(0, sqrt(vt))
    rot2 += gaussian(0, sqrt(v2))
    return x ⊕ (trans * cos(rot1), trans * sin(rot1), rot1 + rot2)   # 3

def density_motion_odometry(x_next, x, m):
    d = decompose(m)
    e = decompose(x_next ⊖ x)                                     # 4
    p = product of the three normal densities of e - d            # 5
    return p / abs(e.trans)                                       # 6`

const MotionModelsPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A <strong>motion model</strong> is the conditional density{" "}
                    <InlineMath math="p(x' \mid x, u)"/> of the pose after a step, given the pose before it and the
                    information <InlineMath math="u"/> about the motion. Every estimator on this site contains one.
                    This page derives the two models in common use, one for velocities and one for odometry, in the
                    three forms in which estimators need them: a sample, a value of the density, and a covariance. It
                    ends with the calibration of the wheels, which removes the part of the error that no noise model
                    describes correctly.
                </p>}
                ko={<p>
                    <strong>motion model</strong>은 한 스텝 이전의 pose와 움직임에 대한 정보 <InlineMath math="u"/>가 주어졌을 때 스텝 이후 pose의
                    조건부 확률밀도 <InlineMath math="p(x' \mid x, u)"/>다. 이 사이트의 모든 추정기에 들어 있다. 이 페이지에서는 널리 쓰이는 두 모델, 곧 속도를 쓰는
                    모델과 odometry를 쓰는 모델을 유도한다. 추정기가 필요로 하는 형태는 sample, density의 값, covariance 세 가지이므로 셋을 모두 구한다. 마지막에는
                    바퀴의 calibration을 다룬다. noise 모델로는 제대로 나타낼 수 없는 오차를 없애는 과정이다.
                </p>}
            />

            <h2>{t("Three Uses of a Motion Model", "Motion model의 세 가지 쓰임")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Given</strong> are the pose <InlineMath math="x = (x, y, \theta)"/> and one of two
                        kinds of <InlineMath math="u"/>. A <em>velocity command</em> is known before the motion, so it
                        can also be used for prediction in planning. <em>Odometry</em> is integrated from wheel encoders
                        and is known only after the motion. It is usually more accurate, because it measures what the
                        wheels did. <strong>Sought</strong> is the distribution of the next pose{" "}
                        <InlineMath math="x'"/>. The noise of different steps is assumed to be independent.
                    </p>
                    <ul>
                        <li><strong>Sampling</strong>: a <PageLink slug="particle_filter">particle filter</PageLink>{" "}
                            draws the next pose of every particle from the model.</li>
                        <li><strong>Density</strong>: a <PageLink slug="histogram_filter">histogram filter</PageLink>{" "}
                            sums over all pairs of cells and needs the value of{" "}
                            <InlineMath math="p(x' \mid x, u)"/> for given poses.</li>
                        <li><strong>Covariance</strong>: a Kalman filter or a{" "}
                            <PageLink section="graph_based">pose graph</PageLink> replaces the model by a Gaussian and
                            needs its covariance.</li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        <strong>주어지는 것</strong>은 pose <InlineMath math="x = (x, y, \theta)"/>와 <InlineMath math="u"/>다.{" "}
                        <InlineMath math="u"/>에는 두 종류가 있다. <em>속도 명령</em>은 움직이기 전에 알 수 있어서 계획 단계의 예측에도 쓴다.{" "}
                        <em>odometry</em>는 바퀴 encoder를 적분한 값이므로 움직인 뒤에야 알 수 있다. 바퀴가 실제로 한 일을 재기 때문에 대체로 더 정확하다.{" "}
                        <strong>구하는 것</strong>은 다음 pose <InlineMath math="x'"/>의 분포다. 서로 다른 스텝의 noise는 독립이라고 가정한다.
                    </p>
                    <ul>
                        <li><strong>sampling</strong>: <PageLink slug="particle_filter">particle filter</PageLink>는 각 particle의 다음
                            pose를 이 모델에서 뽑는다.</li>
                        <li><strong>density</strong>: <PageLink slug="histogram_filter">histogram filter</PageLink>는 모든 셀의 쌍에 대해
                            더하므로, 두 pose가 주어졌을 때 <InlineMath math="p(x' \mid x, u)"/>의 값이 필요하다.</li>
                        <li><strong>covariance</strong>: Kalman filter나{" "}
                            <PageLink section="graph_based">pose graph</PageLink>는 모델을 Gaussian으로 바꾸어 쓰므로 그 covariance가 필요하다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Velocity Motion Model", "Velocity motion model")}</h2>
            <T
                en={<p>
                    Let the robot drive with constant translational velocity <InlineMath math="v"/> and rotational
                    velocity <InlineMath math="\omega"/> for a time <InlineMath math="\Delta t"/>. In the frame of the
                    robot at the start, the heading at time <InlineMath math="\tau"/> is{" "}
                    <InlineMath math="\omega\tau"/> and the velocity is{" "}
                    <InlineMath math="v(\cos\omega\tau, \sin\omega\tau)"/>. Integration gives an arc of radius{" "}
                    <InlineMath math="v/\omega"/>. With <InlineMath math="a = \omega\Delta t/2"/> and the
                    double-angle formulas it can be written through its chord:
                </p>}
                ko={<p>
                    로봇이 시간 <InlineMath math="\Delta t"/> 동안 일정한 병진 속도 <InlineMath math="v"/>와 회전 속도{" "}
                    <InlineMath math="\omega"/>로 움직인다고 하자. 출발할 때의 robot frame에서 보면 시각 <InlineMath math="\tau"/>의 heading은{" "}
                    <InlineMath math="\omega\tau"/>이고 속도는 <InlineMath math="v(\cos\omega\tau, \sin\omega\tau)"/>다. 이것을 적분하면
                    반지름이 <InlineMath math="v/\omega"/>인 호가 된다. <InlineMath math="a = \omega\Delta t/2"/>로 두고 배각 공식을 쓰면 호의
                    현으로 나타낼 수 있다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \Delta x &= \frac{v}{\omega}\sin\omega\Delta t = v\,\Delta t\,\frac{\sin a}{a}\cos a, \\[4pt] \Delta y &= \frac{v}{\omega}\bigl(1 - \cos\omega\Delta t\bigr) = v\,\Delta t\,\frac{\sin a}{a}\sin a, \qquad a = \frac{\omega\,\Delta t}{2} \end{aligned}"/>
            <Terms items={[
                ["\\Delta x,\\ \\Delta y", t("new term: displacement of the step in the robot frame at its start (m)", "새로 추가된 항. 스텝이 시작될 때의 robot frame에서 나타낸 이동량 (m)")],
                ["v,\\ \\omega", t("new term: translational velocity (m/s) and rotational velocity (rad/s)", "새로 추가된 항. 병진 속도 (m/s)와 회전 속도 (rad/s)")],
                ["\\Delta t", t("new term: duration of the step (s)", "새로 추가된 항. 스텝의 길이 (s)")],
                ["a", t("new term: half the turn angle, which is the direction of the chord", "새로 추가된 항. 회전각의 절반. 현의 방향이기도 하다")],
            ]}/>
            <T
                en={<>
                    <p>
                        The chord form has a practical advantage. The factor <InlineMath math="\sin a / a"/> tends to 1
                        for <InlineMath math="\omega \to 0"/>, so straight motion needs no separate case, and no
                        difference of nearly equal numbers appears.
                    </p>
                    <p>
                        The real velocities deviate from the command. The model of Thrun, Burgard and Fox [1] adds
                        independent Gaussian noise whose standard deviation grows with the speed:
                    </p>
                </>}
                ko={<>
                    <p>
                        현으로 적으면 계산하기에도 좋다. <InlineMath math="\omega \to 0"/>이면 <InlineMath math="\sin a / a"/>가 1로 가므로 직진을
                        따로 다룰 필요가 없고, 거의 같은 두 수의 차도 나타나지 않는다.
                    </p>
                    <p>
                        실제 속도는 명령과 다르다. Thrun, Burgard, Fox [1]의 모델에서는 속도가 클수록 표준편차가 커지는 독립적인 Gaussian noise를 더한다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{aligned} \hat v &= v + \varepsilon_v, & \varepsilon_v &\sim \mathcal N(0,\ \alpha_1 v^2 + \alpha_2\omega^2) \\ \hat\omega &= \omega + \varepsilon_\omega, & \varepsilon_\omega &\sim \mathcal N(0,\ \alpha_3 v^2 + \alpha_4\omega^2) \\ \hat\gamma &= \varepsilon_\gamma, & \varepsilon_\gamma &\sim \mathcal N(0,\ \alpha_5 v^2 + \alpha_6\omega^2) \end{aligned}"/>
            <Terms items={[
                ["\\hat v,\\ \\hat\\omega", t("new term: velocities the robot really had", "새로 추가된 항. 로봇이 실제로 낸 속도")],
                ["\\hat\\gamma", <T en={<>new term: additional rotational velocity. The heading becomes <InlineMath math="\theta' = \theta + \hat\omega\Delta t + \hat\gamma\Delta t"/>, while the position depends on <InlineMath math="\hat v, \hat\omega"/> only</>} ko={<>새로 추가된 항. 추가 회전 속도. heading은 <InlineMath math="\theta' = \theta + \hat\omega\Delta t + \hat\gamma\Delta t"/>가 되고, 위치는 <InlineMath math="\hat v, \hat\omega"/>에만 의존한다</>}/>],
                ["\\varepsilon_v,\\ \\varepsilon_\\omega,\\ \\varepsilon_\\gamma", t("new term: independent noise", "새로 추가된 항. 서로 독립인 noise")],
                ["\\alpha_1, \\dots, \\alpha_6", t("new term: parameters of the robot, at least zero", "새로 추가된 항. 로봇의 특성을 나타내는 parameter. 0 이상이다")],
                ["v,\\ \\omega", t("commanded velocities", "명령한 속도")],
            ]}/>
            <T
                en={<p>
                    The term <InlineMath math="\hat\gamma"/> is needed for the dimension. Two noisy velocities reach
                    only a two-dimensional surface in the three-dimensional space of poses: every end position would
                    fix its heading. Such a distribution has no density. The additional rotation at the end of the arc
                    makes all three coordinates vary.
                </p>}
                ko={<p>
                    <InlineMath math="\hat\gamma"/>는 차원을 맞추기 위해 필요하다. noise가 있는 속도가 둘뿐이면 도달할 수 있는 pose는 3차원 공간 안의 2차원 곡면에
                    놓인다. 끝 위치가 정해지면 heading도 정해져 버리는 것이다. 이런 분포에는 density가 없다. 호의 끝에서 추가로 회전하게 하면 세 좌표가 모두 변한다.
                </p>}
            />

            <h2>{t("The Odometry Motion Model", "Odometry motion model")}</h2>
            <T
                en={<p>
                    Odometry reports a relative pose <InlineMath math="(\Delta x, \Delta y, \Delta\theta)"/> between the
                    start and the end of the step. The model of [1] replaces the unknown path in between by a turn, a
                    straight drive and a second turn, which can reach every relative pose:
                </p>}
                ko={<p>
                    odometry는 스텝의 시작과 끝 사이의 relative pose <InlineMath math="(\Delta x, \Delta y, \Delta\theta)"/>를 보고한다.
                    [1]의 모델은 그사이의 알 수 없는 경로를 회전, 직진, 다시 회전으로 바꾼다. 이 세 동작으로는 어떤 relative pose에도 이를 수 있다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \delta_{1} &= \operatorname{atan2}(\Delta y, \Delta x), & \delta_{t} &= \sqrt{\Delta x^2 + \Delta y^2}, & \delta_{2} &= \Delta\theta - \delta_{1} \\[4pt] \Delta x &= \delta_{t}\cos\delta_{1}, & \Delta y &= \delta_{t}\sin\delta_{1}, & \Delta\theta &= \delta_{1} + \delta_{2} \end{aligned}"/>
            <Terms items={[
                ["\\delta_1,\\ \\delta_2", t("new term: first and second turn (rad), wrapped to [−π, π)", "새로 추가된 항. 첫째 회전과 둘째 회전 (rad). [−π, π)로 wrap한다")],
                ["\\delta_t", t("new term: length of the straight drive (m)", "새로 추가된 항. 직진한 거리 (m)")],
                ["\\Delta x,\\ \\Delta y,\\ \\Delta\\theta", t("relative pose reported by the odometry, in the robot frame at the start of the step", "odometry가 보고한 relative pose. 스텝이 시작될 때의 robot frame으로 나타낸다")],
            ]}/>
            <T en={<p>Noise is added to the three parts:</p>} ko={<p>noise는 세 부분에 더한다.</p>}/>
            <BlockMath math="\begin{aligned} \hat\delta_1 - \delta_1 &\sim \mathcal N\bigl(0,\ \alpha_1\delta_1^2 + \alpha_2\delta_t^2\bigr) \\ \hat\delta_t - \delta_t &\sim \mathcal N\bigl(0,\ \alpha_3\delta_t^2 + \alpha_4(\delta_1^2 + \delta_2^2)\bigr) \\ \hat\delta_2 - \delta_2 &\sim \mathcal N\bigl(0,\ \alpha_1\delta_2^2 + \alpha_2\delta_t^2\bigr) \end{aligned}"/>
            <Terms items={[
                ["\\hat\\delta_1,\\ \\hat\\delta_t,\\ \\hat\\delta_2", t("new term: turns and distance the robot really made", "새로 추가된 항. 로봇이 실제로 회전한 각과 움직인 거리")],
                ["\\alpha_1", t("new term: turn error caused by turning (rad²/rad²)", "새로 추가된 항. 회전 때문에 생기는 회전 오차 (rad²/rad²)")],
                ["\\alpha_2", t("new term: turn error caused by driving (rad²/m²)", "새로 추가된 항. 직진 때문에 생기는 회전 오차 (rad²/m²)")],
                ["\\alpha_3", t("new term: distance error caused by driving (m²/m²)", "새로 추가된 항. 직진 때문에 생기는 거리 오차 (m²/m²)")],
                ["\\alpha_4", t("new term: distance error caused by turning (m²/rad²)", "새로 추가된 항. 회전 때문에 생기는 거리 오차 (m²/rad²)")],
                ["\\delta_1,\\ \\delta_t,\\ \\delta_2", t("parts of the reported motion", "보고된 움직임의 세 부분")],
            ]}/>
            <T
                en={<p>
                    <strong>Driving in reverse.</strong> For the motion{" "}
                    <InlineMath math="(-1, -0.1, 0)"/> the formula gives <InlineMath math="\delta_1 = -3.04"/> rad and{" "}
                    <InlineMath math="\delta_2 = +3.04"/> rad, two half turns that never happened. Their squares enter
                    the variances and spread the samples in all directions. The implementation therefore uses the
                    equivalent decomposition with <InlineMath math="|\delta_1| \le \pi/2"/> and a negative distance:{" "}
                    <InlineMath math="\delta_1 = 0.0997"/>, <InlineMath math="\delta_t = -1.005"/>,{" "}
                    <InlineMath math="\delta_2 = -0.0997"/>.
                </p>}
                ko={<p>
                    <strong>후진.</strong> 움직임이 <InlineMath math="(-1, -0.1, 0)"/>이면 위의 식은{" "}
                    <InlineMath math="\delta_1 = -3.04"/> rad, <InlineMath math="\delta_2 = +3.04"/> rad를 준다. 실제로는 없었던 반 바퀴
                    회전이 두 번 들어간 셈이다. 이 값의 제곱이 분산에 들어가 sample이 사방으로 흩어진다. 그래서 이 구현은{" "}
                    <InlineMath math="|\delta_1| \le \pi/2"/>가 되고 거리가 음수인, 같은 움직임의 다른 분해를 쓴다. 이 예에서는{" "}
                    <InlineMath math="\delta_1 = 0.0997"/>, <InlineMath math="\delta_t = -1.005"/>,{" "}
                    <InlineMath math="\delta_2 = -0.0997"/>이다.
                </p>}
            />

            <h2>{t("The Density of the Next Pose", "다음 pose의 density")}</h2>
            <T
                en={<p>
                    To evaluate <InlineMath math="p(x' \mid x, u)"/> for a given <InlineMath math="x'"/>, invert the
                    map: find the noisy triple that leads to <InlineMath math="x'"/>. The product of the three normal
                    densities is a density over triples. A density over poses also needs the factor by which the map
                    changes volumes:
                </p>}
                ko={<p>
                    주어진 <InlineMath math="x'"/>에서 <InlineMath math="p(x' \mid x, u)"/>의 값을 구하려면 사상을 거꾸로 푼다. 곧{" "}
                    <InlineMath math="x'"/>에 이르게 하는 noise가 섞인 세 수를 찾는다. 세 정규분포의 밀도를 곱한 것은 이 세 수에 대한 density다. pose에 대한
                    density가 되려면 사상이 부피를 바꾸는 비율도 필요하다.
                </p>}
            />
            <BlockMath math="\begin{aligned} p(x' \mid x, u) &= p_1(\hat\delta_1)\; p_t(\hat\delta_t)\; p_2(\hat\delta_2)\; \left|\det\frac{\partial(\Delta x, \Delta y, \Delta\theta)}{\partial(\hat\delta_1, \hat\delta_t, \hat\delta_2)}\right|^{-1} \\[4pt] &= \frac{p_1(\hat\delta_1)\; p_t(\hat\delta_t)\; p_2(\hat\delta_2)}{|\hat\delta_t|} \end{aligned}"/>
            <Terms items={[
                ["\\hat\\delta_1,\\ \\hat\\delta_t,\\ \\hat\\delta_2", <T en={<>decomposition of the relative pose from <InlineMath math="x"/> to <InlineMath math="x'"/></>} ko={<><InlineMath math="x"/>에서 본 <InlineMath math="x'"/>의 relative pose를 분해한 것</>}/>],
                ["p_1,\\ p_t,\\ p_2", t("new term: normal densities of the three parts, with the reported motion as mean and the variances above", "새로 추가된 항. 세 부분의 정규분포 밀도. 평균은 보고된 움직임이고 분산은 위의 식이다")],
                ["\\Delta x,\\ \\Delta y,\\ \\Delta\\theta", <T en={<>relative pose from <InlineMath math="x"/> to <InlineMath math="x'"/></>} ko={<><InlineMath math="x"/>에서 <InlineMath math="x'"/>으로 가는 relative pose</>}/>],
            ]}/>
            <Proof title={t("The determinants of both models", "두 모델의 행렬식")}>
                <T
                    en={<>
                        <p>
                            <strong>Odometry.</strong> The position is given in polar coordinates with radius{" "}
                            <InlineMath math="\hat\delta_t"/> and angle <InlineMath math="\hat\delta_1"/>, so{" "}
                            <InlineMath math="d\Delta x\, d\Delta y = |\hat\delta_t|\, d\hat\delta_t\, d\hat\delta_1"/>. For
                            a fixed position, <InlineMath math="d\Delta\theta = d\hat\delta_2"/>. The determinant is{" "}
                            <InlineMath math="|\hat\delta_t|"/>.
                        </p>
                        <p>
                            <strong>Velocity.</strong> The position is again polar, with the chord length{" "}
                            <InlineMath math="c = \hat v\,\Delta t\,\sin a / a"/> as radius and{" "}
                            <InlineMath math="a = \hat\omega\Delta t/2"/> as angle. For fixed{" "}
                            <InlineMath math="a"/>, <InlineMath math="dc = \Delta t\,\tfrac{\sin a}{a}\, d\hat v"/>, and{" "}
                            <InlineMath math="da = \tfrac{\Delta t}{2}\, d\hat\omega"/>. For a fixed position,{" "}
                            <InlineMath math="d\Delta\theta = \Delta t\, d\hat\gamma"/>. Multiplying the three factors with
                            the radius gives
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>odometry.</strong> 위치는 반지름이 <InlineMath math="\hat\delta_t"/>, 각이{" "}
                            <InlineMath math="\hat\delta_1"/>인 극좌표이므로{" "}
                            <InlineMath math="d\Delta x\, d\Delta y = |\hat\delta_t|\, d\hat\delta_t\, d\hat\delta_1"/>이다. 위치를 고정하면{" "}
                            <InlineMath math="d\Delta\theta = d\hat\delta_2"/>다. 따라서 행렬식은 <InlineMath math="|\hat\delta_t|"/>다.
                        </p>
                        <p>
                            <strong>속도.</strong> 이번에도 위치는 극좌표다. 반지름은 현의 길이{" "}
                            <InlineMath math="c = \hat v\,\Delta t\,\sin a / a"/>이고 각은{" "}
                            <InlineMath math="a = \hat\omega\Delta t/2"/>다. <InlineMath math="a"/>를 고정하면{" "}
                            <InlineMath math="dc = \Delta t\,\tfrac{\sin a}{a}\, d\hat v"/>이고,{" "}
                            <InlineMath math="da = \tfrac{\Delta t}{2}\, d\hat\omega"/>다. 위치를 고정하면{" "}
                            <InlineMath math="d\Delta\theta = \Delta t\, d\hat\gamma"/>다. 세 인수와 반지름을 곱하면 다음을 얻는다.
                        </p>
                    </>}
                />
                <BlockMath math="\left|\det\frac{\partial(\Delta x, \Delta y, \Delta\theta)}{\partial(\hat v, \hat\omega, \hat\gamma)}\right| = |c|\;\frac{\sin a}{a}\;\frac{\Delta t^3}{2}"/>
                <Terms items={[
                    ["c", t("new term: signed length of the chord between the two positions, negative in reverse", "새로 추가된 항. 두 위치를 잇는 현의 길이. 후진이면 음수다")],
                    ["a", t("half the turn angle, the direction of the chord in the robot frame", "회전각의 절반. robot frame에서 본 현의 방향이다")],
                    ["\\hat v,\\ \\hat\\omega,\\ \\hat\\gamma", t("velocities the robot really had", "로봇이 실제로 낸 속도")],
                    ["\\Delta t", t("duration of the step", "스텝의 길이")],
                ]}/>
                <T
                    en={<p>
                        The inverse is unique as long as <InlineMath math="|\hat\omega\Delta t| < \pi"/>: the chord fixes{" "}
                        <InlineMath math="a \in (-\pi/2, \pi/2]"/> and the sign of <InlineMath math="c"/>, and these fix{" "}
                        <InlineMath math="\hat\omega"/>, <InlineMath math="\hat v"/> and, with the heading,{" "}
                        <InlineMath math="\hat\gamma"/>. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <InlineMath math="|\hat\omega\Delta t| < \pi"/>이면 역은 하나뿐이다. 현이 정해지면{" "}
                        <InlineMath math="a \in (-\pi/2, \pi/2]"/>와 <InlineMath math="c"/>의 부호가 정해지고, 이것으로{" "}
                        <InlineMath math="\hat\omega"/>와 <InlineMath math="\hat v"/>가, heading까지 쓰면{" "}
                        <InlineMath math="\hat\gamma"/>가 정해진다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> The odometry reports 1 m straight ahead, with{" "}
                        <InlineMath math="\alpha_1 = \alpha_2 = 0.05"/> and{" "}
                        <InlineMath math="\alpha_3 = \alpha_4 = 0.04"/>, so the distance has a standard deviation of 0.2 m.
                        Compare the end poses 0.5 m and 1.5 m straight ahead. Both are 0.5 m away from the reported one,
                        and the product <InlineMath math="p_1 p_t p_2"/> is 0.279 for both. The densities are{" "}
                        <InlineMath math="0.279/0.5 = 0.558"/> and{" "}
                        <InlineMath math="0.279/1.5 = 0.186"/>. The same range of turn angles is spread over an arc three
                        times as long at 1.5 m, so each position on it is three times less likely.
                    </p>
                    <p>
                        An implementation that returns the product alone omits this factor. That is harmless when the
                        factor is nearly constant, which means that the spread is small compared with the distance
                        driven. For short steps it is not. With the factor, a numerical integral over all poses gives
                        1.00 for both models of this page.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> odometry가 1 m 직진을 보고했고 <InlineMath math="\alpha_1 = \alpha_2 = 0.05"/>,{" "}
                        <InlineMath math="\alpha_3 = \alpha_4 = 0.04"/>라고 하자. 거리의 표준편차는 0.2 m다. 정면으로 0.5 m인 곳과 1.5 m인 곳에서 끝난
                        경우를 비교한다. 둘 다 보고된 위치에서 0.5 m 떨어져 있고, 곱 <InlineMath math="p_1 p_t p_2"/>는 두 곳 모두 0.279다. density는{" "}
                        <InlineMath math="0.279/0.5 = 0.558"/>과 <InlineMath math="0.279/1.5 = 0.186"/>으로 다르다. 1.5 m에서는 같은 범위의
                        회전각이 세 배 긴 호에 퍼지므로 호 위의 한 위치에 있을 가능성은 3분의 1이다.
                    </p>
                    <p>
                        곱만 돌려주는 구현에는 이 인수가 빠져 있다. 인수가 거의 상수일 때, 곧 퍼진 정도가 움직인 거리에 비해 작을 때는 빠져도 문제가 없지만 짧은 스텝에서는 그렇지 않다. 인수를
                        넣고 모든 pose에 대해 수치적으로 적분하면 이 페이지의 두 모델 모두 1.00이 된다.
                    </p>
                </>}
            />

            <h2>{t("Jacobians and the Covariance", "Jacobian과 covariance")}</h2>
            <T
                en={<p>
                    For small noise the map from the triple to the relative pose is nearly linear. Its Jacobian{" "}
                    <InlineMath math="J"/> turns the diagonal covariance <InlineMath math="M"/> of the triple into the
                    covariance <InlineMath math="Q"/> of the relative pose:
                </p>}
                ko={<p>
                    noise가 작으면 세 수를 relative pose로 옮기는 사상은 거의 선형이다. 세 수의 대각 covariance <InlineMath math="M"/>은 사상의 Jacobian{" "}
                    <InlineMath math="J"/>를 거쳐 relative pose의 covariance <InlineMath math="Q"/>가 된다.
                </p>}
            />
            <BlockMath math="\begin{gathered} Q = J M J^\top, \qquad J_{\text{odom}} = \begin{bmatrix} -\delta_t\sin\delta_1 & \cos\delta_1 & 0 \\ \delta_t\cos\delta_1 & \sin\delta_1 & 0 \\ 1 & 0 & 1 \end{bmatrix}, \\[8pt] J_{\text{vel}} = \begin{bmatrix} \Delta t\, k\cos a & \tfrac{v\Delta t^2}{2}(k'\cos a - k\sin a) & 0 \\[2pt] \Delta t\, k\sin a & \tfrac{v\Delta t^2}{2}(k'\sin a + k\cos a) & 0 \\[2pt] 0 & \Delta t & \Delta t \end{bmatrix}, \qquad k = \frac{\sin a}{a} \end{gathered}"/>
            <Terms items={[
                ["Q", t("new term: covariance of the relative pose in the robot frame", "새로 추가된 항. robot frame에서 나타낸 relative pose의 covariance")],
                ["M", t("new term: diagonal matrix of the three variances", "새로 추가된 항. 세 분산으로 이루어진 대각행렬")],
                ["J_{\\text{odom}}", <T en={<>new term: derivative of the relative pose with respect to <InlineMath math="(\delta_1, \delta_t, \delta_2)"/></>} ko={<>새로 추가된 항. relative pose를 <InlineMath math="(\delta_1, \delta_t, \delta_2)"/>로 미분한 것</>}/>],
                ["J_{\\text{vel}}", <T en={<>new term: derivative with respect to <InlineMath math="(v, \omega, \gamma)"/></>} ko={<>새로 추가된 항. <InlineMath math="(v, \omega, \gamma)"/>로 미분한 것</>}/>],
                ["k,\\ k'", <T en={<>new term: <InlineMath math="\sin a / a"/> and its derivative <InlineMath math="(\cos a - k)/a"/>, which is about <InlineMath math="-a/3"/> near zero</>} ko={<>새로 추가된 항. <InlineMath math="\sin a / a"/>와 그 도함수 <InlineMath math="(\cos a - k)/a"/>. 0 근처에서 도함수는 약 <InlineMath math="-a/3"/>이다</>}/>],
                ["a", <T en={<>half the turn angle, <InlineMath math="\omega\Delta t/2"/></>} ko={<>회전각의 절반 <InlineMath math="\omega\Delta t/2"/></>}/>],
                ["\\delta_1,\\ \\delta_t", t("first turn and distance", "첫째 회전과 거리")],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> For <InlineMath math="v = 1"/> m/s,{" "}
                    <InlineMath math="\omega = 0.5"/> rad/s and <InlineMath math="\Delta t = 1"/> s,{" "}
                    <InlineMath math="a = 0.25"/> and <InlineMath math="k = 0.9896"/>. The displacement is{" "}
                    <InlineMath math="(0.959, 0.245)"/> m. With standard deviations 0.1 m/s, 0.1 rad/s and 0.05
                    rad/s,
                </p>}
                ko={<p>
                    <strong>예제.</strong> <InlineMath math="v = 1"/> m/s, <InlineMath math="\omega = 0.5"/> rad/s,{" "}
                    <InlineMath math="\Delta t = 1"/> s이면 <InlineMath math="a = 0.25"/>, <InlineMath math="k = 0.9896"/>이고
                    이동량은 <InlineMath math="(0.959, 0.245)"/> m다. 표준편차가 0.1 m/s, 0.1 rad/s, 0.05 rad/s이면 다음과 같다.
                </p>}
            />
            <BlockMath math="J_{\text{vel}} = \begin{bmatrix} 0.959 & -0.163 & 0 \\ 0.245 & 0.469 & 0 \\ 0 & 1 & 1 \end{bmatrix}, \qquad Q = \begin{bmatrix} 0.0095 & 0.0016 & -0.0016 \\ 0.0016 & 0.0028 & 0.0047 \\ -0.0016 & 0.0047 & 0.0125 \end{bmatrix}"/>
            <Terms items={[
                ["J_{\\text{vel}}", <T en={<>derivative of the relative pose with respect to <InlineMath math="(v, \omega, \gamma)"/> at this command</>} ko={<>이 명령에서 relative pose를 <InlineMath math="(v, \omega, \gamma)"/>로 미분한 것</>}/>],
                ["Q", <InlineMath math="J_{\text{vel}}\operatorname{diag}(0.01,\ 0.01,\ 0.0025)\,J_{\text{vel}}^\top"/>],
            ]}/>
            <T
                en={<p>
                    The standard deviations are 0.097 m forwards, 0.053 m sideways and 0.112 rad. The entry 0.0047
                    couples the lateral position with the heading: a robot that turned too far also ended too far to
                    the left. A diagonal <InlineMath math="Q"/> loses this information. The step is then added to the
                    covariance of the previous pose by{" "}
                    <InlineMath math="P' = FPF^\top + GQG^\top"/>, which is derived with its growth over many steps on
                    the page <PageLink slug="slam_problem"/>.
                </p>}
                ko={<p>
                    표준편차는 앞쪽으로 0.097 m, 옆으로 0.053 m, heading은 0.112 rad다. 성분 0.0047은 옆 방향 위치와 heading이 상관되어 있음을 나타낸다. 너무 많이
                    회전한 로봇은 왼쪽으로도 더 치우쳐 끝난다. <InlineMath math="Q"/>를 대각행렬로 두면 이 정보가 사라진다. 이렇게 구한 한 스텝의 covariance는{" "}
                    <InlineMath math="P' = FPF^\top + GQG^\top"/>로 이전 pose의 covariance에 합쳐진다. 이 식의 유도와 여러 스텝에 걸친 증가는{" "}
                    <PageLink slug="slam_problem"/> 페이지에 있다.
                </p>}
            />

            <h2>{t("Where the Gaussian Approximation Fails", "Gaussian 근사가 맞지 않는 경우")}</h2>
            <T
                en={<p>
                    The linearization can be compared with an exact result. Let the robot turn by a random angle{" "}
                    <InlineMath math="\varepsilon \sim \mathcal N(0, \sigma^2)"/> and then drive a distance{" "}
                    <InlineMath math="d"/>, so that it ends at{" "}
                    <InlineMath math="(d\cos\varepsilon, d\sin\varepsilon)"/>. From{" "}
                    <InlineMath math="\mathbb E[e^{i\varepsilon}] = e^{-\sigma^2/2}"/> follow the exact moments:
                </p>}
                ko={<p>
                    선형화의 결과를 정확한 값과 비교할 수 있는 경우가 있다. 로봇이 임의의 각{" "}
                    <InlineMath math="\varepsilon \sim \mathcal N(0, \sigma^2)"/>만큼 회전한 뒤 거리 <InlineMath math="d"/>를 직진해{" "}
                    <InlineMath math="(d\cos\varepsilon, d\sin\varepsilon)"/>에서 끝난다고 하자.{" "}
                    <InlineMath math="\mathbb E[e^{i\varepsilon}] = e^{-\sigma^2/2}"/>이므로 평균과 분산을 정확하게 구할 수 있다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \mathbb E[x] &= d\,e^{-\sigma^2/2}, & \operatorname{var}(x) &= \tfrac{d^2}{2}\bigl(1 - e^{-\sigma^2}\bigr)^2, \\ \mathbb E[y] &= 0, & \operatorname{var}(y) &= \tfrac{d^2}{2}\bigl(1 - e^{-2\sigma^2}\bigr) \end{aligned}"/>
            <Terms items={[
                ["x,\\ y", t("new term: end position in the robot frame at the start (m)", "새로 추가된 항. 출발할 때의 robot frame에서 나타낸 끝 위치 (m)")],
                ["d", t("new term: distance driven (m)", "새로 추가된 항. 직진한 거리 (m)")],
                ["\\sigma", t("new term: standard deviation of the turn (rad)", "새로 추가된 항. 회전각의 표준편차 (rad)")],
            ]}/>
            <T
                en={<p>
                    To first order the mean is <InlineMath math="d"/>, the variance of <InlineMath math="x"/> is zero
                    and the standard deviation of <InlineMath math="y"/> is <InlineMath math="d\sigma"/>. The samples
                    lie on an arc, and the linear model replaces the arc by its tangent. For{" "}
                    <InlineMath math="d = 2"/> m:
                </p>}
                ko={<p>
                    1차 근사에서 평균은 <InlineMath math="d"/>, <InlineMath math="x"/>의 분산은 0, <InlineMath math="y"/>의 표준편차는{" "}
                    <InlineMath math="d\sigma"/>다. sample은 호 위에 놓이는데 선형 모델은 호를 접선으로 바꾼다. <InlineMath math="d = 2"/> m일 때의
                    값은 다음과 같다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th><InlineMath math="\sigma"/></th>
                    <th><InlineMath math="\mathbb E[x]"/></th>
                    <th><InlineMath math="\sqrt{\operatorname{var}(x)}"/></th>
                    <th><InlineMath math="\sqrt{\operatorname{var}(y)}"/></th>
                    <th><InlineMath math="d\sigma"/></th>
                    <th>{t("inside the 2σ ellipse", "2σ 타원 안의 비율")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>0.05 rad</td><td>1.998 m</td><td>0.004 m</td><td>0.100 m</td><td>0.100 m</td><td>86.6%</td></tr>
                    <tr><td>0.2 rad</td><td>1.960 m</td><td>0.056 m</td><td>0.392 m</td><td>0.400 m</td><td>76.1%</td></tr>
                    <tr><td>0.5 rad</td><td>1.765 m</td><td>0.313 m</td><td>0.887 m</td><td>1.000 m</td><td>43.9%</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The last column counts 20,000 samples of the odometry model with an additional standard
                        deviation of 0.05 m in the distance, which gives the ellipse a width. A Gaussian has 86.5% of its
                        mass inside. At 0.05 rad the approximation is accurate. At 0.5 rad more than half of the samples
                        are outside, although the lateral standard deviation is still within 13% of the exact one.
                        What fails is the shape. A filter with a Gaussian belief therefore has to correct its heading
                        often, and a particle filter is the alternative when it cannot. The page{" "}
                        <PageLink slug="lie_groups"/> uses a Gaussian whose regions can bend with the arc.
                    </p>
                    <p>
                        <strong>The parameters depend on the step length.</strong> The variance of the distance is{" "}
                        <InlineMath math="\alpha_3\delta_t^2"/>. If the same drive is reported in{" "}
                        <InlineMath math="n"/> parts, the variances of the parts add up to{" "}
                        <InlineMath math="n\,\alpha_3(\delta_t/n)^2 = \alpha_3\delta_t^2/n"/>. Parameters tuned for
                        steps of 0.5 m are therefore too optimistic at 0.05 m, by a factor of{" "}
                        <InlineMath math="\sqrt{10}"/> in the standard deviation. They must be determined at the step
                        length at which the filter runs. A robot that does not move receives no noise at all.
                    </p>
                    <p>
                        <strong>Determining the parameters.</strong> Drive many steps with known true poses, for example
                        from a motion capture system, and decompose the reported and the true motion of every step. The
                        squared differences have the variances above as expected values. These are linear in{" "}
                        <InlineMath math="\alpha_1, \dots, \alpha_4"/>, so a linear least-squares fit determines them.
                        The recorded drives must contain straight parts as well as turns, otherwise two parameters
                        cannot be separated.
                    </p>
                </>}
                ko={<>
                    <p>
                        마지막 열은 타원에 폭이 생기도록 거리에도 표준편차 0.05 m를 준 odometry motion model에서 sample 20,000개를 뽑아 센 것이다. Gaussian이라면
                        86.5%가 안에 든다. 0.05 rad에서는 근사가 정확하다. 0.5 rad에서는 옆 방향 표준편차가 정확한 값과 13% 안에서 맞는데도 절반이 넘는 sample이 타원 밖에
                        있다. 맞지 않는 것은 분포의 모양이다. 그래서 belief를 Gaussian으로 두는 필터는 heading을 자주 보정해야 하고, 그럴 수 없을 때는 particle filter를
                        쓴다. 호를 따라 영역이 휘는 Gaussian은 <PageLink slug="lie_groups"/> 페이지에서 다룬다.
                    </p>
                    <p>
                        <strong>parameter는 스텝의 길이에 따라 달라진다.</strong> 거리의 분산은 <InlineMath math="\alpha_3\delta_t^2"/>이다. 같은 주행을{" "}
                        <InlineMath math="n"/>번에 나누어 보고하면 각 부분의 분산을 더한 값은{" "}
                        <InlineMath math="n\,\alpha_3(\delta_t/n)^2 = \alpha_3\delta_t^2/n"/>이 된다. 0.5 m 스텝에 맞춘 parameter를 0.05 m
                        스텝에 쓰면 표준편차를 <InlineMath math="\sqrt{10}"/>배 작게 잡게 된다. parameter는 필터가 실제로 도는 스텝 길이에서 정해야 한다. 또 이
                        모델에서는 움직이지 않은 로봇에 noise가 전혀 더해지지 않는다.
                    </p>
                    <p>
                        <strong>parameter를 정하는 방법.</strong> motion capture 등으로 실제 pose를 알 수 있는 상태에서 여러 스텝을 주행하고, 스텝마다 보고된 움직임과 실제
                        움직임을 각각 분해한다. 둘의 차를 제곱한 값의 기댓값이 위의 분산이다. 분산은 <InlineMath math="\alpha_1, \dots, \alpha_4"/>에 대해
                        선형이므로 linear least squares로 구할 수 있다. 주행 기록에는 직진과 회전이 모두 들어 있어야 한다. 그렇지 않으면 두 parameter를 구별하지 못한다.
                    </p>
                </>}
            />

            <h2>{t("Wheel Calibration", "바퀴 calibration")}</h2>
            <T
                en={<p>
                    The noise in both models has mean zero. Wrong constants in the odometry cause errors that repeat in
                    every step and therefore add up linearly. For a robot with two driven wheels, the odometry computes
                    the relative pose of a step from the distances that the wheels rolled:
                </p>}
                ko={<p>
                    두 모델의 noise는 평균이 0이다. 반면 odometry에 들어 있는 상수가 틀리면 스텝마다 같은 오차가 되풀이되어 선형으로 쌓인다. 구동 바퀴가 둘인 로봇의
                    odometry는 각 바퀴가 구른 거리에서 한 스텝의 relative pose를 계산한다.
                </p>}
            />
            <BlockMath math="v\,\Delta t = \frac{U_R + U_L}{2}, \qquad \omega\,\Delta t = \frac{U_R - U_L}{b}, \qquad U_{L/R} = \pi D_{L/R}\, N_{L/R}"/>
            <Terms items={[
                ["U_L,\\ U_R", t("new term: distances rolled by the left and the right wheel (m)", "새로 추가된 항. 왼쪽과 오른쪽 바퀴가 구른 거리 (m)")],
                ["D_L,\\ D_R", t("new term: wheel diameters (m)", "새로 추가된 항. 바퀴의 지름 (m)")],
                ["N_L,\\ N_R", t("new term: revolutions counted by the encoders", "새로 추가된 항. encoder로 센 회전수")],
                ["b", t("new term: wheelbase, the distance between the contact points of the wheels (m)", "새로 추가된 항. wheelbase. 두 바퀴가 바닥에 닿는 점 사이의 거리 (m)")],
                ["v\\,\\Delta t,\\ \\omega\\,\\Delta t", t("length and turn angle of the arc", "호의 길이와 회전각")],
            ]}/>
            <T
                en={<p>
                    Borenstein and Feng [2] name unequal wheel diameters and the uncertain effective wheelbase as the
                    two dominant systematic errors. Tires touch the floor in an area and not in a point, so{" "}
                    <InlineMath math="b"/> cannot be measured precisely with a ruler. Their test drives a square of side{" "}
                    <InlineMath math="L"/> with turns on the spot, clockwise and counterclockwise, and measures where the
                    robot really stops relative to its start. A wrong <InlineMath math="b"/> makes every turn too short
                    by an angle <InlineMath math="\alpha"/>. Unequal diameters bend every side, which adds a rotation{" "}
                    <InlineMath math="\beta"/> to the left. To first order in both angles, the end positions are
                </p>}
                ko={<p>
                    Borenstein과 Feng [2]은 두 바퀴의 지름 차이와 유효 wheelbase의 불확실성을 가장 큰 두 가지 systematic error로 꼽는다. 타이어는 점이 아니라 면으로
                    바닥에 닿으므로 <InlineMath math="b"/>는 자로 정확히 잴 수 없다. 이들의 시험에서는 로봇이 한 변이 <InlineMath math="L"/>인 정사각형을 제자리
                    회전을 하며 시계 방향과 반시계 방향으로 돌고, 출발점에 대해 실제로 멈춘 위치를 잰다. <InlineMath math="b"/>가 틀리면 회전할 때마다 각{" "}
                    <InlineMath math="\alpha"/>만큼 덜 돈다. 지름이 다르면 변마다 경로가 휘어 왼쪽으로 <InlineMath math="\beta"/>만큼 더 돈다. 두 각의 1차까지
                    구하면 끝 위치는 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} x_{cw} &= -2L(\alpha + \beta), & y_{cw} &= -2L(\alpha + \beta), \\ x_{ccw} &= -2L(\alpha - \beta), & y_{ccw} &= \phantom{-}2L(\alpha - \beta) \end{aligned}"/>
            <Terms items={[
                ["x_{cw},\\ y_{cw}", t("new term: position after the clockwise square. The start is the origin, and the first side points along x (m)", "새로 추가된 항. 시계 방향으로 돈 뒤의 위치. 출발점이 원점이고 첫 변의 방향이 x축이다 (m)")],
                ["x_{ccw},\\ y_{ccw}", t("new term: position after the counterclockwise square (m)", "새로 추가된 항. 반시계 방향으로 돈 뒤의 위치 (m)")],
                ["L", t("new term: side of the square (m)", "새로 추가된 항. 정사각형 한 변의 길이 (m)")],
                ["\\alpha", <T en={<>new term: angle missing in each 90° turn (rad), in the notation of [2]. It is unrelated to the noise parameters <InlineMath math="\alpha_1, \alpha_2, \dots"/></>} ko={<>새로 추가된 항. 90° 회전마다 모자라는 각 (rad). [2]의 표기이며 noise parameter <InlineMath math="\alpha_1, \alpha_2, \dots"/>와는 관계가 없다</>}/>],
                ["\\beta", t("new term: unwanted rotation to the left on each side (rad)", "새로 추가된 항. 한 변을 가는 동안 왼쪽으로 잘못 회전한 각 (rad)")],
            ]}/>
            <Proof title={t("Derivation of the end positions", "끝 위치의 유도")}>
                <T
                    en={<p>
                        On side <InlineMath math="k = 0, 1, 2, 3"/> of the counterclockwise square the robot has made{" "}
                        <InlineMath math="k"/> turns and <InlineMath math="k"/> sides, and on average half of the bend
                        of the current side. Its mean heading error is{" "}
                        <InlineMath math="e_k = -k\alpha + k\beta + \beta/2"/>. A small heading error displaces the
                        end of the side by <InlineMath math="L e_k n_k"/>, where <InlineMath math="n_k"/> points to
                        the left of the side: <InlineMath math="(0,1), (-1,0), (0,-1), (1,0)"/>. Hence
                    </p>}
                    ko={<p>
                        반시계 방향 정사각형의 변 <InlineMath math="k = 0, 1, 2, 3"/>에 있을 때 로봇은 회전 <InlineMath math="k"/>번과 변{" "}
                        <InlineMath math="k"/>개를 마쳤고, 지금 변에서는 평균하여 휘어짐의 절반을 겪는다. 따라서 평균 heading 오차는{" "}
                        <InlineMath math="e_k = -k\alpha + k\beta + \beta/2"/>다. 작은 heading 오차는 변의 끝을{" "}
                        <InlineMath math="L e_k n_k"/>만큼 옮긴다. <InlineMath math="n_k"/>는 변의 왼쪽을 향하는 단위 벡터이며 차례로{" "}
                        <InlineMath math="(0,1), (-1,0), (0,-1), (1,0)"/>이다. 그러므로 다음을 얻는다.
                    </p>}
                />
                <BlockMath math="x_{ccw} = L(e_3 - e_1) = -2L(\alpha - \beta), \qquad y_{ccw} = L(e_0 - e_2) = 2L(\alpha - \beta)"/>
                <Terms items={[
                    ["e_k", <T en={<>new term: mean heading error on side <InlineMath math="k"/> (rad)</>} ko={<>새로 추가된 항. 변 <InlineMath math="k"/>에서의 평균 heading 오차 (rad)</>}/>],
                    ["x_{ccw},\\ y_{ccw}", t("end position of the counterclockwise square", "반시계 방향으로 돈 뒤의 위치")],
                    ["L,\\ \\alpha,\\ \\beta", t("side, missing turn angle and unwanted rotation per side", "한 변의 길이, 회전마다 모자라는 각, 변마다 잘못 회전한 각")],
                ]}/>
                <T
                    en={<p>
                        Clockwise, a turn that is too short is an error to the left, so{" "}
                        <InlineMath math="e_k = k\alpha + k\beta + \beta/2"/>, and the left normals are{" "}
                        <InlineMath math="(0,1), (1,0), (0,-1), (-1,0)"/>. Then{" "}
                        <InlineMath math="x_{cw} = L(e_1 - e_3)"/> and <InlineMath math="y_{cw} = L(e_0 - e_2)"/>, both{" "}
                        <InlineMath math="-2L(\alpha + \beta)"/>. Turning on the spot with unequal wheels also shifts the
                        robot slightly along its heading. The four shifts point in four directions that differ by 90°, so
                        their sum vanishes to first order. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        시계 방향에서는 덜 돈 회전이 왼쪽으로 치우친 오차가 되므로 <InlineMath math="e_k = k\alpha + k\beta + \beta/2"/>이고, 왼쪽을 향하는 벡터는
                        차례로 <InlineMath math="(0,1), (1,0), (0,-1), (-1,0)"/>이다. 따라서{" "}
                        <InlineMath math="x_{cw} = L(e_1 - e_3)"/>, <InlineMath math="y_{cw} = L(e_0 - e_2)"/>이고 둘 다{" "}
                        <InlineMath math="-2L(\alpha + \beta)"/>다. 지름이 다른 바퀴로 제자리 회전을 하면 로봇은 heading 방향으로도 조금 움직인다. 네 번의 이동은
                        90°씩 다른 네 방향을 향하므로 1차까지는 합이 0이다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    If <InlineMath math="\alpha = \beta"/>, the counterclockwise square closes although both constants are
                    wrong. This is why both directions are needed. Solving for the angles and averaging the two axes
                    gives
                </p>}
                ko={<p>
                    <InlineMath math="\alpha = \beta"/>이면 두 상수가 모두 틀렸는데도 반시계 방향 정사각형은 닫힌다. 두 방향을 모두 돌아야 하는 이유다. 두 각에 대해 풀고 두
                    축의 결과를 평균하면 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \alpha = -\frac{x_{cw} + x_{ccw} + y_{cw} - y_{ccw}}{8L}, \qquad \beta = -\frac{x_{cw} - x_{ccw} + y_{cw} + y_{ccw}}{8L}, \\[8pt] b_{\text{actual}} = \frac{\pi/2}{\pi/2 - \alpha}\, b_{\text{nominal}}, \qquad \frac{D_R}{D_L} = \frac{R + b/2}{R - b/2}, \quad R = \frac{L}{\beta} \end{gathered}"/>
            <Terms items={[
                ["b_{\\text{nominal}},\\ b_{\\text{actual}}", t("new term: wheelbase used by the odometry so far, and the corrected one (m)", "새로 추가된 항. odometry가 지금까지 쓴 wheelbase와 보정한 wheelbase (m)")],
                ["R", t("new term: radius of the arc that replaced the straight side (m)", "새로 추가된 항. 직선이어야 할 변이 휘어서 생긴 호의 반지름 (m)")],
                ["D_R / D_L", t("ratio of the wheel diameters. The wheels roll on concentric arcs, so the ratio equals the ratio of their radii", "두 바퀴 지름의 비. 두 바퀴는 중심이 같은 호를 구르므로 호의 반지름의 비와 같다")],
                ["\\alpha,\\ \\beta", t("missing angle per turn and unwanted rotation per side (rad)", "회전마다 모자라는 각과 변마다 잘못 회전한 각 (rad)")],
                ["x_{cw}, y_{cw}, x_{ccw}, y_{ccw}", t("measured end positions, averaged over several runs", "여러 번 측정해 평균한 끝 위치")],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> The odometry assumes equal wheels and{" "}
                    <InlineMath math="b = 0.4"/> m. In fact the diameters differ by 0.4% and{" "}
                    <InlineMath math="b = 0.41"/> m. A simulated robot drives squares with{" "}
                    <InlineMath math="L = 4"/> m and without noise:
                </p>}
                ko={<p>
                    <strong>예제.</strong> odometry는 두 바퀴의 지름이 같고 <InlineMath math="b = 0.4"/> m라고 가정하지만, 실제로는 지름이 0.4% 다르고{" "}
                    <InlineMath math="b = 0.41"/> m다. 시뮬레이션한 로봇이 noise 없이 <InlineMath math="L = 4"/> m인 정사각형을 돈 결과는 다음과 같다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("constants", "상수")}</th>
                    <th><InlineMath math="b"/></th>
                    <th><InlineMath math="D_R/D_L"/></th>
                    <th>{t("end, clockwise (m)", "시계 방향의 끝 (m)")}</th>
                    <th>{t("end, counterclockwise (m)", "반시계 방향의 끝 (m)")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>{t("before", "보정 전")}</td><td>0.4000 m</td><td>1.00000</td><td>(−0.549, −0.722)</td><td>(0.006, −0.006)</td></tr>
                    <tr><td>{t("calibrated once", "한 번 보정")}</td><td>0.4103 m</td><td>1.00412</td><td>(0.017, 0.017)</td><td>(0.000, 0.000)</td></tr>
                    <tr><td>{t("calibrated twice", "두 번 보정")}</td><td>0.4100 m</td><td>1.00401</td><td>(0.000, 0.000)</td><td>(0.000, 0.000)</td></tr>
                    <tr><td>{t("true", "실제")}</td><td>0.4100 m</td><td>1.00401</td><td>–</td><td>–</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The two errors nearly satisfy <InlineMath math="\alpha = \beta"/>. The counterclockwise run
                        misses the start by only 8 mm and suggests correct constants, while the clockwise run misses it
                        by 0.91 m. The formulas give <InlineMath math="\alpha = 2.26^\circ"/> and{" "}
                        <InlineMath math="\beta = 2.30^\circ"/>, against 2.20° and 2.24° exactly. The remaining 3% is the
                        error of the first-order formulas, and a second calibration removes it. On a real robot the
                        random error of the runs limits the result, so the paper averages five runs in each direction.
                    </p>
                    <p>
                        The square cannot reveal a common error of both diameters, because a square of the wrong size
                        still closes. The mean diameter is measured first, by driving a known distance.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 예의 두 오차는 <InlineMath math="\alpha = \beta"/>에 가깝다. 반시계 방향에서는 출발점과 8 mm밖에 떨어지지 않아 상수가 맞는 것처럼 보이지만, 시계
                        방향에서는 0.91 m나 벗어난다. 식으로 구한 값은 <InlineMath math="\alpha = 2.26^\circ"/>,{" "}
                        <InlineMath math="\beta = 2.30^\circ"/>이고 정확한 값은 2.20°와 2.24°다. 남은 3%는 1차 근사의 오차이며, 한 번 더 보정하면 없어진다.
                        실제 로봇에서는 주행마다 생기는 random error가 정확도를 제한하므로 논문에서는 방향마다 다섯 번씩 주행해 평균한다.
                    </p>
                    <p>
                        두 지름이 똑같은 비율로 틀린 것은 이 시험으로 알 수 없다. 크기가 틀린 정사각형도 닫히기 때문이다. 평균 지름은 길이를 아는 거리를 주행해 먼저 정한다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Both functions take constant time and use no memory beyond a few numbers. A sample needs three normal
                    random numbers. The velocity model has the same structure with the arc in place of the three
                    motions.
                </p>}
                ko={<p>
                    두 함수 모두 상수 시간이 걸리고 숫자 몇 개 외의 메모리는 쓰지 않는다. sample 하나에 정규분포 난수 세 개가 필요하다. velocity motion model도 세 동작 대신 호를 쓸 뿐
                    구조는 같다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Decompose the reported motion with <InlineMath math="|\delta_1| \le \pi/2"/>. If the distance is
                        zero, set <InlineMath math="\delta_1 = 0"/>, since the direction is undefined.</li>
                    <li>Perturb each part. The variances are computed from the reported motion, before any noise is
                        added.</li>
                    <li>Compose the noisy motion with the pose. In a particle filter every particle draws its own
                        noise.</li>
                    <li>For the density, decompose the motion that would lead to <InlineMath math="x'"/>. The variances
                        still come from the reported motion, so that the density matches the samples.</li>
                    <li>Wrap the angle differences before they enter the normal densities. The triple{" "}
                        <InlineMath math="(\delta_1 + \pi, -\delta_t, \delta_2 - \pi)"/> reaches the same pose, and the
                        implementation adds its contribution.</li>
                    <li>Divide by the distance. At distance zero the density is unbounded, but its integral stays
                        finite.</li>
                </ol>}
                ko={<ol>
                    <li>보고된 움직임을 <InlineMath math="|\delta_1| \le \pi/2"/>가 되도록 분해한다. 거리가 0이면 방향이 정의되지 않으므로{" "}
                        <InlineMath math="\delta_1 = 0"/>으로 둔다.</li>
                    <li>세 부분에 각각 noise를 더한다. 분산은 noise를 더하기 전의 보고된 움직임으로 계산한다.</li>
                    <li>noise가 섞인 움직임을 pose에 합성한다. particle filter에서는 particle마다 noise를 따로 뽑는다.</li>
                    <li>density를 구할 때는 <InlineMath math="x'"/>에 이르는 움직임을 분해한다. 이때도 분산은 보고된 움직임으로 계산해야 sample의 분포와 일치한다.</li>
                    <li>각의 차는 정규분포에 넣기 전에 wrap한다. <InlineMath math="(\delta_1 + \pi, -\delta_t, \delta_2 - \pi)"/>도 같은 pose에
                        이르므로 이 구현에서는 그 몫도 더한다.</li>
                    <li>거리로 나눈다. 거리가 0인 곳에서 density는 한없이 커지지만 적분은 유한하다.</li>
                </ol>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    The robot repeats the same commands 500 times. The sliders set the relative noise per step:{" "}
                    rotation <InlineMath math="r"/> and translation <InlineMath math="s"/> enter the odometry model as{" "}
                    <InlineMath math="\alpha_1 = \alpha_2 = r^2"/> and{" "}
                    <InlineMath math="\alpha_3 = \alpha_4 = s^2"/>. The velocity model uses{" "}
                    <InlineMath math="\alpha_1 = \alpha_2 = s^2"/>, <InlineMath math="\alpha_3 = \alpha_4 = r^2"/> and{" "}
                    <InlineMath math="\alpha_5 = \alpha_6 = r^2/4"/>. With more rotation noise the cloud bends and leaves
                    the ellipse. With rotation at 0 on the straight path, the samples form a line along the path. On the
                    path with the turn on the spot, the ellipse changes its orientation after the turn.
                </p>}
                ko={<p>
                    로봇이 같은 명령을 500번 되풀이해 실행한 결과다. 슬라이더는 스텝마다의 상대적인 noise를 정한다. 회전 <InlineMath math="r"/>과 이동{" "}
                    <InlineMath math="s"/>는 odometry motion model에 <InlineMath math="\alpha_1 = \alpha_2 = r^2"/>,{" "}
                    <InlineMath math="\alpha_3 = \alpha_4 = s^2"/>으로 들어간다. velocity motion model에서는{" "}
                    <InlineMath math="\alpha_1 = \alpha_2 = s^2"/>, <InlineMath math="\alpha_3 = \alpha_4 = r^2"/>,{" "}
                    <InlineMath math="\alpha_5 = \alpha_6 = r^2/4"/>이다. 회전 noise를 키우면 sample의 분포가 휘어 타원을 벗어난다. 직진 경로에서 회전을
                    0으로 두면 sample이 경로를 따라 한 줄로 늘어선다. 제자리 회전이 있는 경로에서는 회전한 뒤에 타원의 방향이 바뀐다.
                </p>}
            />
            <MotionDemo/>

            <h2>{t("Implementation", "Implementation")}</h2>
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [file("python/slam/foundations/motion_models.py", pyImpl)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/foundations/motion_models.hpp", cppHeader),
                    file("cpp/src/foundations/motion_models.cpp", cppImpl),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    S. Thrun, W. Burgard, D. Fox,{" "}
                    <a href="https://mitpress.mit.edu/9780262201629/probabilistic-robotics/" target="_blank" rel="noopener noreferrer">
                        <em>Probabilistic Robotics</em>
                    </a>,
                    MIT Press, 2005 — Ch. 5: the velocity and the odometry motion model and their noise parameters.
                </li>
                <li>
                    J. Borenstein, L. Feng,{" "}
                    <a href="https://doi.org/10.1109/70.544770" target="_blank" rel="noopener noreferrer">
                        <em>Measurement and Correction of Systematic Odometry Errors in Mobile Robots</em>
                    </a>,
                    IEEE Transactions on Robotics and Automation 12(6):869–880, 1996 — the bidirectional square path
                    (UMBmark) and the correction of wheelbase and wheel diameters.
                </li>
                <li>
                    R. C. Smith, P. Cheeseman,{" "}
                    <a href="https://doi.org/10.1177/027836498600500404" target="_blank" rel="noopener noreferrer">
                        <em>On the Representation and Estimation of Spatial Uncertainty</em>
                    </a>,
                    International Journal of Robotics Research 5(4):56–68, 1986 — first-order covariance of compounded
                    relative poses.
                </li>
            </ol>
        </>
    )
}

export default MotionModelsPage
