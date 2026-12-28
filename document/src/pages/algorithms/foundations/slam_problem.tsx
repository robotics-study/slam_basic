import {Arrow, Circle, Group, Layer, Stage, Text} from "react-konva";
import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {useCanvasColors} from "../../../libs/useTheme";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import CanvasFigure from "../../../components/CanvasFigure";
import PageLink from "../../../components/PageLink";
import LoopDemo from "../../../components/panels/foundations/LoopDemo";
import pyImpl from "../../../../../python/slam/foundations/slam_problem.py?raw";
import cppHeader from "../../../../../cpp/include/slam/foundations/slam_problem.hpp?raw";
import cppImpl from "../../../../../cpp/src/foundations/slam_problem.cpp?raw";
import pyCore from "../../../../../python/slam/core/pose_gaussian.py?raw";
import cppCore from "../../../../../cpp/src/core/pose_gaussian.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

// dynamic Bayes network. 채운 원은 관측한 변수, 빈 원은 추정할 변수다.
type Node = [label: string, x: number, y: number, observed: boolean]
const NODES: Node[] = [
    ["x0", 36, 92, false], ["x1", 116, 92, false], ["x2", 196, 92, false], ["x3", 276, 92, false],
    ["u1", 96, 26, true], ["u2", 176, 26, true], ["u3", 256, 26, true],
    ["z1", 116, 158, true], ["z2", 196, 158, true], ["z3", 276, 158, true],
    ["m", 196, 224, false],
]
const EDGES: Array<[number, number]> = [
    [0, 1], [1, 2], [2, 3], [4, 1], [5, 2], [6, 3], [1, 7], [2, 8], [3, 9], [10, 7], [10, 8], [10, 9],
]
const RADIUS = 17

const NetworkFigure = () => {
    const colors = useCanvasColors()
    return (
        <Stage width={312} height={250} listening={false}>
            <Layer>
                {EDGES.map(([from, to]) => {
                    const [, x0, y0] = NODES[from]
                    const [, x1, y1] = NODES[to]
                    const length = Math.hypot(x1 - x0, y1 - y0)
                    const [ux, uy] = [(x1 - x0) / length * (RADIUS + 1), (y1 - y0) / length * (RADIUS + 1)]
                    return <Arrow key={`${from}-${to}`} points={[x0 + ux, y0 + uy, x1 - ux, y1 - uy]} stroke={colors.muted}
                                  fill={colors.muted} strokeWidth={1.3} pointerLength={6} pointerWidth={6}/>
                })}
                {NODES.map(([label, x, y, observed]) => (
                    <Group key={label} x={x} y={y}>
                        <Circle radius={RADIUS} fill={observed ? colors.border : colors.bg}
                                stroke={observed ? colors.muted : colors.accent} strokeWidth={observed ? 1 : 2}/>
                        <Text text={label[0]} width={20} height={20} x={label[1] ? -13 : -10} y={-10} align="center"
                              verticalAlign="middle" fontSize={15} fill={colors.text}/>
                        <Text text={label.slice(1)} x={2} y={0} fontSize={10} fill={colors.text}/>
                    </Group>
                ))}
            </Layer>
        </Stage>
    )
}

const SlamProblemPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A robot in an unknown environment needs a map to determine its pose, and needs its pose to build
                    the map. <strong>Simultaneous localization and mapping</strong> (SLAM) estimates both from the
                    robot's own measurements. This page states the problem as a posterior distribution, derives why
                    the pose error grows without bound when only odometry is used, and explains what the parts of a
                    SLAM system do. The last section lists where the other pages of this site belong.
                </p>}
                ko={<p>
                    모르는 환경에 놓인 로봇이 자신의 pose를 알려면 지도가 필요하고, 지도를 만들려면 pose를 알아야 한다.{" "}
                    <strong>Simultaneous localization and mapping</strong>(SLAM)은 로봇이 직접 얻은 측정만으로 둘을 함께 추정한다. 이 페이지에서는 이 문제를
                    posterior 분포로 정의하고, odometry만 쓸 때 pose 오차가 한없이 커지는 이유를 유도한 뒤, SLAM 시스템을 이루는 각 부분의 역할을 설명한다. 마지막에는 이
                    사이트의 다른 페이지들이 어디에 해당하는지 정리한다.
                </p>}
            />

            <h2>{t("Online SLAM and Full SLAM", "Online SLAM과 full SLAM")}</h2>
            <T
                en={<p>
                    At each step <InlineMath math="k"/> the robot executes a motion <InlineMath math="u_k"/>, reported
                    by its odometry, and takes a measurement <InlineMath math="z_k"/>. The start pose{" "}
                    <InlineMath math="x_0"/> is known and defines the coordinate frame. There are two versions of the
                    problem:
                </p>}
                ko={<p>
                    로봇은 스텝 <InlineMath math="k"/>마다 odometry로 보고되는 움직임 <InlineMath math="u_k"/>를 실행하고 측정{" "}
                    <InlineMath math="z_k"/>를 얻는다. start pose <InlineMath math="x_0"/>은 알고 있으며, 이것이 좌표계의 기준이 된다. 문제의 형태는 두
                    가지다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \text{full SLAM:}\quad & p(x_{1:t},\, m \mid z_{1:t},\, u_{1:t},\, x_0) \\[6pt] \text{online SLAM:}\quad & p(x_t,\, m \mid z_{1:t},\, u_{1:t},\, x_0) = \int p(x_{1:t},\, m \mid z_{1:t},\, u_{1:t},\, x_0)\; dx_{1:t-1} \end{aligned}"/>
            <Terms items={[
                ["x_{1:t}", t("the trajectory: all poses up to the current step t", "trajectory. 현재 스텝 t까지의 모든 pose")],
                ["x_0", t("the known start pose", "알고 있는 start pose")],
                ["m", t("the map. It does not change over time", "지도. 시간에 따라 변하지 않는다")],
                ["z_{1:t}", t("all measurements up to step t", "스텝 t까지의 모든 측정")],
                ["u_{1:t}", t("all motions reported by the odometry", "odometry가 보고한 모든 움직임")],
            ]}/>
            <T
                en={<p>
                    Full SLAM estimates the entire trajectory together with the map. Online SLAM keeps only the
                    current pose, which is what a filter does: every step marginalizes the previous pose. The integral
                    removes variables but not their influence. All landmarks that were seen from a removed pose
                    become correlated, because they share the error of that pose. The{" "}
                    <PageLink slug="ekf_slam">EKF-SLAM</PageLink> covariance is dense for this reason, whereas full
                    SLAM keeps the poses and with them a sparse problem.
                </p>}
                ko={<p>
                    full SLAM은 trajectory 전체를 지도와 함께 추정한다. online SLAM은 현재 pose만 남긴다. 필터가 하는 일이 이것으로, 스텝마다 이전 pose를
                    marginalize한다. 적분을 하면 변수는 없어지지만 그 영향은 남는다. 없앤 pose에서 관측했던 landmark들은 그 pose의 오차를 공유하므로 서로 상관된다.{" "}
                    <PageLink slug="ekf_slam">EKF-SLAM</PageLink>의 covariance가 dense한 이유가 이것이다. full SLAM은 pose를 남겨 두기 때문에
                    문제가 sparse하게 유지된다.
                </p>}
            />

            <h2>{t("The Joint Posterior", "Joint posterior")}</h2>
            <T
                en={<p>
                    The posterior factorizes under two assumptions. The next pose depends only on the current pose and
                    the motion, and a measurement depends only on the pose at which it is taken and on the map. These
                    independences form a <strong>dynamic Bayes network</strong>, in which each variable depends
                    directly only on the variables with an arrow to it:
                </p>}
                ko={<p>
                    두 가지를 가정하면 posterior를 인수분해할 수 있다. 다음 pose는 현재 pose와 움직임에만 의존하고, 측정은 그때의 pose와 지도에만 의존한다. 이 독립 관계를
                    나타낸 것이 <strong>dynamic Bayes network</strong>다. 각 변수는 자신을 향한 화살표가 있는 변수에만 직접 의존한다.
                </p>}
            />
            <CanvasFigure label={t("Dynamic Bayes network of SLAM. Filled: observed. Open: to be estimated",
                "SLAM의 dynamic Bayes network. 채운 원은 관측한 변수, 빈 원은 추정할 변수")} tight>
                <NetworkFigure/>
            </CanvasFigure>
            <BlockMath math="p(x_{1:t},\, m \mid z_{1:t},\, u_{1:t},\, x_0) = \eta\; p(m) \prod_{k=1}^{t} p(x_k \mid x_{k-1}, u_k)\; p(z_k \mid x_k, m)"/>
            <Terms items={[
                ["\\eta", t("normalizer, which does not depend on the unknowns", "정규화 상수. 미지수에 의존하지 않는다")],
                ["p(m)", t("prior of the map, often uniform", "지도의 prior. 대개 uniform으로 둔다")],
                ["p(x_k \\mid x_{k-1}, u_k)", t("motion model", "motion model")],
                ["p(z_k \\mid x_k, m)", t("measurement model", "measurement model")],
                ["x_{1:t},\\ m,\\ z_{1:t},\\ u_{1:t},\\ x_0", t("trajectory, map, measurements, motions and start pose", "trajectory, 지도, 측정, 움직임, start pose")],
            ]}/>
            <Proof title={t("Derivation", "유도")}>
                <T
                    en={<p>
                        Apply Bayes' theorem to the last measurement, then split off the last pose. The motions carry
                        no information about the map or about earlier poses:
                    </p>}
                    ko={<p>
                        마지막 측정에 Bayes 정리를 적용하고, 이어서 마지막 pose를 분리한다. 움직임에는 지도나 그 이전 pose에 대한 정보가 없다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} & p(x_{1:t}, m \mid z_{1:t}, u_{1:t}, x_0) \\[2pt] &\quad= \eta_t\; p(z_t \mid x_{0:t}, m, z_{1:t-1}, u_{1:t})\; p(x_{1:t}, m \mid z_{1:t-1}, u_{1:t}, x_0) \\[2pt] &\quad= \eta_t\; p(z_t \mid x_t, m)\; p(x_t \mid x_{0:t-1}, m, z_{1:t-1}, u_{1:t})\; p(x_{1:t-1}, m \mid z_{1:t-1}, u_{1:t}, x_0) \\[2pt] &\quad= \eta_t\; p(z_t \mid x_t, m)\; p(x_t \mid x_{t-1}, u_t)\; p(x_{1:t-1}, m \mid z_{1:t-1}, u_{1:t-1}, x_0) \end{aligned}"/>
                <Terms items={[
                    ["\\eta_t", <T en={<>normalizer <InlineMath math="1 / p(z_t \mid z_{1:t-1}, u_{1:t}, x_0)"/></>} ko={<>정규화 상수 <InlineMath math="1 / p(z_t \mid z_{1:t-1}, u_{1:t}, x_0)"/></>}/>],
                    ["x_{0:t}", t("start pose and trajectory", "start pose와 trajectory")],
                    ["z_t,\\ u_t", t("measurement and motion of the last step", "마지막 스텝의 측정과 움직임")],
                ]}/>
                <T
                    en={<p>
                        The last factor is the same posterior one step earlier. Repeating the argument down to{" "}
                        <InlineMath math="t = 0"/>, where only <InlineMath math="p(m)"/> remains, gives the product.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        마지막 인수는 한 스텝 전의 같은 posterior다. <InlineMath math="p(m)"/>만 남는 <InlineMath math="t = 0"/>까지 되풀이하면 위의
                        곱을 얻는다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        With Gaussian models the negative logarithm of this product is a sum of squared errors, one
                        term per factor. Maximizing the posterior is then the problem of the page{" "}
                        <PageLink slug="nonlinear_least_squares"/>.
                    </p>
                    <p>
                        The network also shows two special cases. If the map is known, only the trajectory is left,
                        which is localization. If the trajectory is known, the map is the only unknown, and landmarks
                        that are measured separately become independent of each other, because every path between them
                        passes through a known pose. Mapping with known poses is therefore easy, and FastSLAM uses this
                        property by sampling trajectories.
                    </p>
                </>}
                ko={<>
                    <p>
                        모델이 Gaussian이면 이 곱의 음의 로그는 오차 제곱의 합이 되고, 인수마다 항이 하나씩 생긴다. 그래서 posterior를 최대로 하는 일은{" "}
                        <PageLink slug="nonlinear_least_squares"/> 페이지의 문제가 된다.
                    </p>
                    <p>
                        이 네트워크에서 두 가지 특수한 경우도 알 수 있다. 지도를 알면 trajectory만 남고, 이것이 localization이다. trajectory를 알면 미지수는
                        지도뿐이다. 이때 따로따로 측정한 landmark들은 서로 독립이 된다. landmark 사이의 모든 경로가 값을 아는 pose를 지나기 때문이다. pose를 알 때의 mapping이
                        쉬운 이유이며, FastSLAM은 trajectory를 sampling해 이 성질을 이용한다.
                    </p>
                </>}
            />

            <h2>{t("The Drift of Dead Reckoning", "Dead reckoning의 drift")}</h2>
            <T
                en={<p>
                    <strong>Dead reckoning</strong> composes the reported motions and uses no other measurement. Let
                    the motion of one step be <InlineMath math="u = (\Delta x, \Delta y, \Delta\theta)"/> in the robot
                    frame, with an independent error of covariance <InlineMath math="Q"/>. Linearizing the composition{" "}
                    <InlineMath math="x_k = x_{k-1} \oplus u_k"/> and propagating the covariance as in the{" "}
                    <PageLink section="foundations">introduction of this section</PageLink> gives the equations
                    below. How <InlineMath math="Q"/> follows from the noise of the wheels is the subject of the page{" "}
                    <PageLink slug="motion_models"/>.
                </p>}
                ko={<p>
                    <strong>dead reckoning</strong>은 보고된 움직임을 이어 붙이기만 하고 다른 측정은 쓰지 않는다. 한 스텝의 움직임을 robot frame에서{" "}
                    <InlineMath math="u = (\Delta x, \Delta y, \Delta\theta)"/>라 하고, 오차는 스텝마다 독립이며 covariance가{" "}
                    <InlineMath math="Q"/>라고 하자. 바퀴의 noise에서 <InlineMath math="Q"/>를 구하는 방법은{" "}
                    <PageLink slug="motion_models"/> 페이지에서 다룬다. 합성 <InlineMath math="x_k = x_{k-1} \oplus u_k"/>를 선형화하고{" "}
                    <PageLink section="foundations">이 섹션의 소개</PageLink>에서처럼 covariance를 전파하면 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} P_k = F\,P_{k-1}F^\top + G\,Q\,G^\top, \\[6pt] F = \begin{bmatrix} 1 & 0 & -s\,\Delta x - c\,\Delta y \\ 0 & 1 & c\,\Delta x - s\,\Delta y \\ 0 & 0 & 1 \end{bmatrix}, \qquad G = \begin{bmatrix} c & -s & 0 \\ s & c & 0 \\ 0 & 0 & 1 \end{bmatrix} \end{gathered}"/>
            <Terms items={[
                ["P_k", <T en={<>new term: covariance of the pose error after <InlineMath math="k"/> steps, with <InlineMath math="P_0 = 0"/></>} ko={<>새로 추가된 항. <InlineMath math="k"/>스텝 뒤 pose 오차의 covariance. <InlineMath math="P_0 = 0"/>이다</>}/>],
                ["F,\\ G", t("new term: Jacobians of the composition with respect to the previous pose and to the motion", "새로 추가된 항. 합성을 이전 pose로 미분한 Jacobian과 움직임으로 미분한 Jacobian")],
                ["Q", <T en={<>new term: covariance of the odometry error, here <InlineMath math="\operatorname{diag}(\sigma^2, \sigma^2, \sigma_\theta^2)"/></>} ko={<>새로 추가된 항. odometry 오차의 covariance. 여기서는 <InlineMath math="\operatorname{diag}(\sigma^2, \sigma^2, \sigma_\theta^2)"/>이다</>}/>],
                ["c,\\ s", t("cosine and sine of the heading before the step", "스텝 이전 heading의 cos과 sin")],
                ["\\Delta x,\\ \\Delta y", t("displacement of the step in the robot frame", "robot frame에서 나타낸 스텝의 이동량")],
            ]}/>
            <T
                en={<p>
                    The third column of <InlineMath math="F"/> turns a heading error into a position error. Unrolling
                    the recursion for the position part <InlineMath math="P_n^{xy}"/> separates the two sources:
                </p>}
                ko={<p>
                    <InlineMath math="F"/>의 셋째 열이 heading 오차를 위치 오차로 바꾼다. 위치 부분 <InlineMath math="P_n^{xy}"/>에 대해 점화식을
                    풀면 두 원인이 나뉜다.
                </p>}
            />
            <BlockMath math="P_n^{xy} = n\,\sigma^2 I + \sigma_\theta^2 \sum_{k=1}^{n} a_k a_k^\top, \qquad a_k = \begin{bmatrix} -(y_n - y_k) \\ x_n - x_k \end{bmatrix}"/>
            <Terms items={[
                ["P_n^{xy}", <T en={<>new term: covariance of the position after <InlineMath math="n"/> steps</>} ko={<>새로 추가된 항. <InlineMath math="n"/>스텝 뒤 위치의 covariance</>}/>],
                ["a_k", <T en={<>new term: vector from position <InlineMath math="k"/> to the current position, turned by 90°. A heading error <InlineMath math="\varepsilon"/> made at step <InlineMath math="k"/> displaces the current position by <InlineMath math="\varepsilon\,a_k"/></>} ko={<>새로 추가된 항. 위치 <InlineMath math="k"/>에서 현재 위치로 가는 벡터를 90° 돌린 것. 스텝 <InlineMath math="k"/>에서 생긴 heading 오차 <InlineMath math="\varepsilon"/>은 현재 위치를 <InlineMath math="\varepsilon\,a_k"/>만큼 옮긴다</>}/>],
                ["(x_k, y_k)", <T en={<>position after step <InlineMath math="k"/></>} ko={<>스텝 <InlineMath math="k"/> 뒤의 위치</>}/>],
                ["\\sigma,\\ \\sigma_\\theta", t("standard deviations of translation and heading per step", "스텝당 이동과 heading의 표준편차")],
                ["n", t("number of steps", "스텝의 수")],
            ]}/>
            <T
                en={<p>
                    <strong>Straight line.</strong> For steps of length <InlineMath math="d"/> the lever arms are{" "}
                    <InlineMath math="(n-k)d"/>, all perpendicular to the path. The sum of squares gives the variances
                    along and across the path:
                </p>}
                ko={<p>
                    <strong>직선 주행.</strong> 스텝의 길이가 <InlineMath math="d"/>이면 <InlineMath math="a_k"/>의 길이는{" "}
                    <InlineMath math="(n-k)d"/>이고 방향은 모두 경로에 수직이다. 제곱의 합을 구하면 경로 방향과 그에 수직인 방향의 분산을 얻는다.
                </p>}
            />
            <BlockMath math="\sigma_{\parallel}^2 = n\,\sigma^2, \qquad \sigma_{\perp}^2 = n\,\sigma^2 + \sigma_\theta^2 d^2\, \frac{(n-1)\,n\,(2n-1)}{6} \approx n\,\sigma^2 + \sigma_\theta^2 d^2\,\frac{n^3}{3}"/>
            <Terms items={[
                ["\\sigma_{\\parallel}^2,\\ \\sigma_{\\perp}^2", t("new term: variance of the position along and across the path", "새로 추가된 항. 경로 방향과 그에 수직인 방향의 위치 분산")],
                ["d", t("new term: length of one step", "새로 추가된 항. 한 스텝의 길이")],
                ["n,\\ \\sigma,\\ \\sigma_\\theta", t("number of steps and standard deviations per step", "스텝의 수와 스텝당 표준편차")],
            ]}/>
            <table>
                <thead><tr>
                    <th>{t("distance", "거리")}</th>
                    <th><InlineMath math="\sigma_{\parallel}"/></th>
                    <th><InlineMath math="\sigma_{\perp}"/></th>
                    <th>{t("heading", "heading")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>5 m</td><td>0.06 m</td><td>0.11 m</td><td>1.8°</td></tr>
                    <tr><td>20 m</td><td>0.13 m</td><td>0.73 m</td><td>3.6°</td></tr>
                    <tr><td>80 m</td><td>0.25 m</td><td>5.82 m</td><td>7.2°</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The table uses <InlineMath math="d = 0.5"/> m, <InlineMath math="\sigma = 0.02"/> m and{" "}
                        <InlineMath math="\sigma_\theta = 0.01"/> rad. The error along the path grows with{" "}
                        <InlineMath math="\sqrt n"/>, the error across it with{" "}
                        <InlineMath math="n^{3/2}"/>. Four times the distance gives eight times the lateral error. Over
                        long distances the heading errors dominate, which is why a gyroscope or a compass improves dead
                        reckoning more than better wheel encoders do. A constant bias is worse: a heading bias{" "}
                        <InlineMath math="\beta"/> per step displaces the position by about{" "}
                        <InlineMath math="\beta d n^2/2"/>.
                    </p>
                    <p>
                        The total uncertainty never decreases. Since <InlineMath math="\det F = 1"/> and{" "}
                        <InlineMath math="GQG^\top"/> is positive semidefinite,{" "}
                        <InlineMath math="\det P_k \ge \det P_{k-1}"/>. The position part alone can become smaller for
                        a while. The formula with <InlineMath math="a_k"/> shows when: the sum of squared distances to
                        the earlier positions is smallest at their centroid. A robot that drives 10 m out and back
                        again with <InlineMath math="d = 1"/> m has a sum of 285 at the far end, 115 halfway back and
                        670 at the start. Returning to the start does not remove the error. Recognizing the start does.
                    </p>
                </>}
                ko={<>
                    <p>
                        표에서 <InlineMath math="d = 0.5"/> m, <InlineMath math="\sigma = 0.02"/> m,{" "}
                        <InlineMath math="\sigma_\theta = 0.01"/> rad다. 경로 방향의 오차는 <InlineMath math="\sqrt n"/>에 비례하고, 수직 방향의
                        오차는 <InlineMath math="n^{3/2}"/>에 비례한다. 거리가 네 배가 되면 옆으로 벗어나는 오차는 여덟 배가 된다. 먼 거리에서는 heading 오차의 영향이 가장
                        크다. 그래서 dead reckoning을 개선하는 데는 바퀴 encoder를 좋은 것으로 바꾸기보다 gyroscope나 나침반을 더하는 편이 효과가 크다. 오차가 일정한
                        bias이면 더 나쁘다. 스텝마다 heading이 <InlineMath math="\beta"/>씩 치우치면 위치는 약{" "}
                        <InlineMath math="\beta d n^2/2"/>만큼 벗어난다.
                    </p>
                    <p>
                        전체 불확실성은 줄어들지 않는다. <InlineMath math="\det F = 1"/>이고 <InlineMath math="GQG^\top"/>이 positive
                        semidefinite이므로 <InlineMath math="\det P_k \ge \det P_{k-1}"/>이다. 위치 부분만 보면 잠시 줄어들 수 있다. 언제
                        그런지는 <InlineMath math="a_k"/>가 들어간 식에서 알 수 있다. 지나온 위치까지의 거리를 제곱해 더한 값은 그 위치들의 centroid에서 가장 작다.{" "}
                        <InlineMath math="d = 1"/> m로 10 m를 갔다가 되돌아오면, 이 합은 가장 먼 곳에서 285, 절반쯤 돌아왔을 때 115, 출발점에서 670이다.
                        출발점으로 돌아온다고 오차가 없어지지는 않는다. 그곳이 출발점임을 알아보아야 없어진다.
                    </p>
                </>}
            />

            <h2>{t("Loop Closure", "Loop closure")}</h2>
            <T
                en={<>
                    <p>
                        A <strong>loop closure</strong> is a measurement that relates the current pose to a pose
                        visited much earlier, obtained by recognizing a place. In the joint posterior it is a factor
                        between two distant poses. Its effect is not limited to those two. All poses in between are
                        connected by odometry factors, and the correction is distributed over them according to their
                        uncertainties. This requires the past poses to be variables, so it is natural in full SLAM. In
                        a filter the same information reaches the old landmarks through their correlations with the
                        pose.
                    </p>
                    <p>
                        Without a loop closure, odometry alone determines the trajectory, and the maximum of the
                        posterior is dead reckoning itself. A robot that never revisits a place obtains a consistent
                        map locally, but its global error keeps growing. A wrong loop closure is worse than a missing
                        one, because it connects two places that are not the same and bends the entire map.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>loop closure</strong>는 장소를 알아보아, 현재 pose를 훨씬 전에 지나간 pose와 관련짓는 측정이다. joint posterior에서는 시간상
                        멀리 떨어진 두 pose를 잇는 인수가 된다. 영향은 그 두 pose에 그치지 않는다. 사이의 pose들이 모두 odometry 인수로 이어져 있어서, 보정량이 각 pose의
                        불확실성에 따라 나뉘어 들어간다. 그러려면 과거의 pose가 변수로 남아 있어야 하므로 full SLAM에 잘 맞는다. 필터에서는 같은 정보가 현재 pose와의 상관을 거쳐 예전
                        landmark에 전달된다.
                    </p>
                    <p>
                        loop closure가 없으면 trajectory는 odometry만으로 정해지고, posterior의 최댓값은 dead reckoning과 같다. 같은 곳을 다시 지나지 않는
                        로봇은 국소적으로는 맞는 지도를 얻지만 전체 오차는 계속 커진다. 잘못된 loop closure는 없는 것보다 나쁘다. 서로 다른 두 장소를 이어 지도 전체를 휘게 하기
                        때문이다.
                    </p>
                </>}
            />

            <h2>{t("Front End and Back End", "Front end와 back end")}</h2>
            <T
                en={<>
                    <p>
                        Cadena et al. (2016) divide a SLAM system into two parts. The <strong>front end</strong>{" "}
                        processes the raw sensor data. It extracts features, estimates the motion between scans, and
                        decides which measurement belongs to which landmark or earlier place, which is called{" "}
                        <strong>data association</strong>. The <strong>back end</strong> receives the resulting
                        factors and computes the MAP estimate or a filter update. It contains nothing specific to the
                        sensor.
                    </p>
                    <p>
                        The two parts fail differently. Errors of the back end are errors of approximation, such as
                        linearization or too few particles. Errors of the front end are outliers. They violate the
                        Gaussian model, and least squares gives them a large influence because the cost grows with the
                        square of the error. Practical systems therefore verify loop closures before they accept them
                        and use robust loss functions in the back end.
                    </p>
                </>}
                ko={<>
                    <p>
                        Cadena et al.(2016)은 SLAM 시스템을 두 부분으로 나눈다. <strong>front end</strong>는 센서의 원시 데이터를 처리한다. feature를 추출하고,
                        스캔 사이의 움직임을 추정하고, 각 측정이 어느 landmark나 어느 예전 장소에 해당하는지 정한다. 마지막 일을 <strong>data association</strong>이라고
                        한다. <strong>back end</strong>는 그렇게 만들어진 인수를 받아 MAP 추정이나 필터 update를 계산한다. 센서에 따라 달라지는 부분은 없다.
                    </p>
                    <p>
                        두 부분에서 생기는 오류는 성격이 다르다. back end의 오류는 선형화나 부족한 particle 수처럼 근사에서 온다. front end의 오류는 outlier다. outlier는
                        Gaussian 모델에서 벗어나 있는데, cost가 오차의 제곱으로 커지기 때문에 least squares에 큰 영향을 준다. 그래서 실제 시스템은 loop closure를 검증한 뒤
                        받아들이고, back end에 robust loss function을 쓴다.
                    </p>
                </>}
            />

            <h2>{t("Map Representations", "지도의 표현")}</h2>
            <T
                en={<p>
                    The posterior leaves open what <InlineMath math="m"/> is. The choice depends on the sensor and on
                    the use of the map:
                </p>}
                ko={<p>
                    posterior의 식은 <InlineMath math="m"/>이 무엇인지 정하지 않는다. 센서와 지도의 용도에 따라 고른다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("map", "지도")}</th>
                    <th>{t("content", "내용")}</th>
                    <th>{t("suited to", "적합한 용도")}</th>
                    <th>{t("limitation", "한계")}</th>
                </tr></thead>
                <tbody>
                    <tr>
                        <td>landmark map</td>
                        <td>{t("positions of distinct points", "구별되는 점들의 위치")}</td>
                        <td>{t("localization, compact estimation", "localization, 작은 상태로 하는 추정")}</td>
                        <td>{t("contains no free space", "free space를 알 수 없다")}</td>
                    </tr>
                    <tr>
                        <td>occupancy grid</td>
                        <td>{t("occupancy probability per cell", "셀마다의 occupancy 확률")}</td>
                        <td>{t("path planning, 2D LiDAR", "path planning, 2D LiDAR")}</td>
                        <td>{t("memory grows with the area, hard to correct afterwards", "넓이에 비례하는 메모리, 만든 뒤에 보정하기 어려움")}</td>
                    </tr>
                    <tr>
                        <td>point cloud</td>
                        <td>{t("registered scans", "registration한 스캔")}</td>
                        <td>{t("scan matching, 3D geometry", "scan matching, 3D 형상")}</td>
                        <td>{t("large, no distinction of free and unknown", "크기가 크고 free와 unknown을 구별하지 않음")}</td>
                    </tr>
                    <tr>
                        <td>pose graph</td>
                        <td>{t("poses with their scans, and constraints", "스캔이 달린 pose와 제약")}</td>
                        <td>{t("loop closure in large areas", "넓은 곳에서의 loop closure")}</td>
                        <td>{t("the geometric map is rendered from it", "형상 지도는 여기서 다시 만들어야 함")}</td>
                    </tr>
                </tbody>
            </table>
            <T
                en={<p>
                    Many systems combine them. A pose graph is optimized, and an occupancy grid is rendered from the
                    corrected poses whenever a planner needs it. On this site, <PageLink slug="ekf_slam"/> estimates a
                    landmark map, and <PageLink slug="grid_mapping"/> builds an occupancy grid for known poses.
                </p>}
                ko={<p>
                    여러 표현을 함께 쓰는 시스템이 많다. pose graph를 최적화하고, planner가 요청할 때 보정된 pose에서 occupancy grid를 만든다. 이 사이트에서는{" "}
                    <PageLink slug="ekf_slam"/>이 landmark map을 추정하고, <PageLink slug="grid_mapping"/>이 pose를 알 때의 occupancy
                    grid를 만든다.
                </p>}
            />

            <h2>{t("Reading Order", "읽는 순서")}</h2>
            <T
                en={<ul>
                    <li><strong><PageLink section="foundations">Foundations</PageLink></strong>: Gaussian errors and
                        nonlinear least squares, used by all other sections.</li>
                    <li><strong><PageLink section="filtering">Recursive Bayes filtering</PageLink></strong>: the two
                        special cases, localization with a known map and mapping with known poses.</li>
                    <li><strong><PageLink section="registration">Scan registration</PageLink></strong> and{" "}
                        <strong><PageLink section="features">feature extraction</PageLink></strong>: the front end,
                        which turns scans into relative poses and landmarks.</li>
                    <li><strong><PageLink section="filter_based">Filter-based SLAM</PageLink></strong>: online SLAM
                        with a Gaussian over pose and landmarks, and particle filters over trajectories.</li>
                    <li><strong><PageLink section="graph_based">Graph-based SLAM</PageLink></strong>: full SLAM as
                        nonlinear least squares, with loop closures as edges.</li>
                </ul>}
                ko={<ul>
                    <li><strong><PageLink section="foundations">Foundations</PageLink></strong>: Gaussian 오차와 nonlinear
                        least squares. 나머지 모든 섹션에서 쓴다.</li>
                    <li><strong><PageLink section="filtering">Recursive Bayes filtering</PageLink></strong>: 두 가지 특수한
                        경우. 지도를 알 때의 localization과 pose를 알 때의 mapping이다.</li>
                    <li><strong><PageLink section="registration">Scan registration</PageLink></strong>,{" "}
                        <strong><PageLink section="features">feature extraction</PageLink></strong>: 스캔에서 relative
                        pose와 landmark를 얻는 front end.</li>
                    <li><strong><PageLink section="filter_based">Filter-based SLAM</PageLink></strong>: pose와 landmark에 대한
                        Gaussian으로 푸는 online SLAM, 그리고 trajectory에 대한 particle filter.</li>
                    <li><strong><PageLink section="graph_based">Graph-based SLAM</PageLink></strong>: nonlinear least
                        squares로 푸는 full SLAM. loop closure가 edge가 된다.</li>
                </ul>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        A robot drives once around a block, 58 steps of about 0.5 m, with odometry errors of 0.05 m
                        and 0.035 rad per step. The yellow robot is the true one. The first estimate uses odometry
                        only, the second also uses loop closures, and both are drawn with the 2σ ellipses of their
                        position. The ellipses of dead reckoning follow from the recursion above, those of the
                        corrected trajectory from the inverse of the normal equations.
                    </p>
                    <p>
                        For the first 56 steps the two estimates are identical. At steps 57 and 58 the robot is again
                        near the start and recognizes it. In the first run the error at the end falls from 0.80 m to
                        0.03 m and the predicted standard deviation from 1.76 m to 0.06 m. The poses on the far side of
                        the loop improve less, because they remain far from any known place. Over 200 draws of the
                        noise, the mean RMSE of the trajectory was 1.08 m with odometry only and 0.39 m with loop
                        closure. In 9 of them the RMSE increased, by up to 0.24 m, because dead reckoning happened to be
                        good. A MAP estimate is better on average, not in every case.
                    </p>
                </>}
                ko={<>
                    <p>
                        로봇이 블록 둘레를 한 바퀴 돈다. 약 0.5 m씩 58스텝이고, 스텝당 odometry 오차는 0.05 m와 0.035 rad다. 노란 로봇이 실제 로봇이다. 한 추정은
                        odometry만 쓰고, 다른 추정은 loop closure도 쓴다. 두 추정 모두 위치의 2σ 타원과 함께 그렸다. dead reckoning의 타원은 위의 점화식에서, 보정된
                        trajectory의 타원은 normal equation 행렬의 역행렬에서 구한다.
                    </p>
                    <p>
                        처음 56스텝 동안 두 추정은 같다. 스텝 57과 58에서 로봇은 출발점 근처로 돌아와 그곳을 알아본다. 첫 실행에서는 마지막 위치의 오차가 0.80 m에서 0.03 m로,
                        예측한 표준편차가 1.76 m에서 0.06 m로 줄어든다. 루프에서 출발점의 반대쪽에 있는 pose들은 덜 개선된다. 위치를 아는 곳에서 여전히 멀기 때문이다. 노이즈를 200번
                        바꾸어 실행했을 때 trajectory RMSE의 평균은 odometry만 쓰면 1.08 m, loop closure까지 쓰면 0.39 m였다. 그중 9번은 dead
                        reckoning이 우연히 정확해서 보정한 쪽의 RMSE가 오히려 컸고, 차이는 최대 0.24 m였다. MAP 추정이 모든 경우에 더 나은 것은 아니며, 평균적으로 더 낫다.
                    </p>
                </>}
            />
            <CanvasFigure label={t("One loop with odometry only and with loop closure", "odometry만 쓴 추정과 loop closure까지 쓴 추정")}>
                <LoopDemo/>
            </CanvasFigure>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The module propagates the covariance of dead reckoning. The tests compare it with the closed forms
                    above, with sampled trajectories, and with the inverse of the normal equations of a pose graph
                    without loops, which must be the same covariance. The demo corrects the trajectory with the pose
                    graph and the solver of the core module.
                </p>}
                ko={<p>
                    dead reckoning의 covariance를 전파하는 모듈이다. 테스트에서는 위의 closed form, sampling한 trajectory, 그리고 루프가 없는 pose graph의 normal
                    equation 행렬의 역행렬과 비교한다. 마지막 것은 이론상 같은 covariance여야 한다. 데모에서 trajectory를 보정할 때는 core 모듈의 pose graph와 solver를
                    쓴다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/foundations/slam_problem.py", pyImpl),
                    file("python/slam/core/pose_gaussian.py", pyCore),
                ]},
                {
                    label: "c++", lang: "cpp",
                    files: [
                        file("cpp/include/slam/foundations/slam_problem.hpp", cppHeader),
                        file("cpp/src/foundations/slam_problem.cpp", cppImpl),
                        file("cpp/src/core/pose_gaussian.cpp", cppCore),
                    ],
                },
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    C. Cadena et al.,{" "}
                    <a href="https://doi.org/10.1109/TRO.2016.2624754" target="_blank" rel="noopener noreferrer"><em>Past,
                    Present, and Future of Simultaneous Localization and Mapping: Toward the Robust-Perception
                    Age</em></a>, IEEE Transactions on Robotics 32(6):1309–1332, 2016 — front end and back end, MAP
                    formulation, map representations.
                </li>
                <li>
                    H. Durrant-Whyte, T. Bailey,{" "}
                    <a href="https://doi.org/10.1109/MRA.2006.1638022" target="_blank" rel="noopener noreferrer"><em>Simultaneous
                    Localization and Mapping: Part I</em></a>, IEEE Robotics &amp; Automation Magazine 13(2):99–110,
                    2006 — probabilistic formulation of the problem.
                </li>
                <li>
                    T. Bailey, H. Durrant-Whyte,{" "}
                    <a href="https://doi.org/10.1109/MRA.2006.1678144" target="_blank" rel="noopener noreferrer"><em>Simultaneous
                    Localization and Mapping (SLAM): Part II</em></a>, IEEE Robotics &amp; Automation Magazine
                    13(3):108–117, 2006 — complexity, data association and map representations.
                </li>
                <li>
                    S. Thrun, W. Burgard, D. Fox,{" "}
                    <a href="https://mitpress.mit.edu/9780262201629/probabilistic-robotics/" target="_blank" rel="noopener noreferrer"><em>Probabilistic
                    Robotics</em></a>, MIT Press, 2005 — Ch. 10: online and full SLAM.
                </li>
                <li>
                    R. C. Smith, P. Cheeseman,{" "}
                    <a href="https://doi.org/10.1177/027836498600500404" target="_blank" rel="noopener noreferrer"><em>On the
                    Representation and Estimation of Spatial Uncertainty</em></a>, International Journal of Robotics
                    Research 5(4):56–68, 1986 — covariance of composed relative poses.
                </li>
            </ol>
        </>
    )
}

export default SlamProblemPage
