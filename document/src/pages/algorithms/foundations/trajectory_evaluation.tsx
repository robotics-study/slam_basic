import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import TrajectoryErrorDemo from "../../../components/panels/foundations/TrajectoryErrorDemo";
import pyImpl from "../../../../../python/slam/core/metrics.py?raw";
import cppHeader from "../../../../../cpp/include/slam/core/metrics.hpp?raw";
import cppImpl from "../../../../../cpp/src/core/metrics.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `def aligned_ate(P, Q, with_scale):               # estimate, ground truth
    p_mean, q_mean = mean(P.xy), mean(Q.xy)                          # 1
    a = sum(dot(p - p_mean, q - q_mean))                             # 2
    b = sum(cross(p - p_mean, q - q_mean))
    theta = atan2(b, a)
    c = sqrt(a^2 + b^2) / sum(|p - p_mean|^2) if with_scale else 1   # 3
    t = q_mean - c * R(theta) * p_mean                               # 4
    return rmse(c * R(theta) * p + t - q)

def relative_error(P, Q, distance):
    for i in 0..T:
        j = first step with traveled(Q, i, j) >= distance           # 5
        e = (P[j] ⊖ P[i]) - (Q[j] ⊖ Q[i])                            # 6
        collect |e.xy| and wrap(e.theta)
    return rmse of both, separately`

const TrajectoryEvaluationPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    This page defines the numbers by which SLAM results are compared. The{" "}
                    <strong>absolute trajectory error</strong> (ATE) and the <strong>relative pose error</strong>{" "}
                    (RPE) measure a trajectory [1]. Before the first can be computed, the estimate has to be aligned
                    with the ground truth, because most sensors do not determine the reference frame. The page
                    derives the alignment in closed form, states which freedom belongs to which sensor, and adds a test
                    of the reported covariance. At the end it states which definitions the tables of this site use.
                </p>}
                ko={<p>
                    SLAM 결과를 비교할 때 쓰는 값들을 정의한다. <strong>absolute trajectory error</strong>(ATE)와{" "}
                    <strong>relative pose error</strong>(RPE)는 trajectory를 평가한다 [1]. 대부분의 센서는 기준 좌표계를 정해 주지 않으므로 ATE를 구하기 전에 추정을
                    실제 trajectory에 정렬해야 한다. 이 페이지에서는 정렬의 closed-form solution을 유도하고, 센서마다 어떤 자유도가 남는지 정리한다. 추정기가 출력한
                    covariance를 검정하는 방법도 다룬다. 마지막에는 이 사이트의 표에서 쓰는 정의를 밝힌다.
                </p>}
            />

            <h2>{t("Absolute Trajectory Error", "Absolute trajectory error")}</h2>
            <T
                en={<p>
                    <strong>Given</strong> are the estimated poses <InlineMath math="P_0, \dots, P_T"/> and the true
                    poses <InlineMath math="Q_0, \dots, Q_T"/> at the same times. If the two recordings have different
                    time stamps, each estimate is first assigned to the closest true pose. The ATE is the root mean
                    square of the distance between corresponding positions:
                </p>}
                ko={<p>
                    같은 시각의 추정 pose <InlineMath math="P_0, \dots, P_T"/>와 실제 pose <InlineMath math="Q_0, \dots, Q_T"/>가{" "}
                    <strong>주어진다</strong>. 두 기록의 시각이 다르면 먼저 추정마다 시각이 가장 가까운 실제 pose를 짝짓는다. ATE는 대응하는 위치 사이 거리의 root mean
                    square다.
                </p>}
            />
            <BlockMath math="\mathrm{ATE} = \sqrt{\frac{1}{T+1} \sum_{t=0}^{T} \bigl\lVert A(p_t) - q_t \bigr\rVert^2}"/>
            <Terms items={[
                ["p_t,\\ q_t", <T en={<>new term: positions of <InlineMath math="P_t"/> and <InlineMath math="Q_t"/> (m)</>} ko={<>새로 추가된 항. <InlineMath math="P_t"/>와 <InlineMath math="Q_t"/>의 위치 (m)</>}/>],
                ["A", t("new term: alignment, a transformation that is the same for all steps. It is the identity if both trajectories share a frame", "새로 추가된 항. 정렬. 모든 스텝에 똑같이 적용하는 변환이다. 두 trajectory의 좌표계가 같으면 항등 변환이다")],
                ["T", t("new term: last step", "새로 추가된 항. 마지막 스텝")],
            ]}/>
            <T
                en={<p>
                    The orientation does not appear. A heading error still has an effect, since it displaces all later
                    positions. For that reason the ATE depends on <em>when</em> an error happens. Let the robot drive
                    straight for a length <InlineMath math="L"/> and let the estimate make one heading error{" "}
                    <InlineMath math="\delta"/> after the distance <InlineMath math="s"/>. At the distance{" "}
                    <InlineMath math="u > s"/> the position is off by about <InlineMath math="\delta(u - s)"/>, so
                </p>}
                ko={<p>
                    식에는 방향이 나오지 않는다. 그래도 heading 오차는 그 뒤의 모든 위치를 옮기므로 ATE에 나타난다. 그래서 ATE는 오차가 <em>언제</em> 생겼는지에 따라
                    달라진다. 로봇이 길이 <InlineMath math="L"/>을 직진하고, 추정에는 거리 <InlineMath math="s"/>에서 heading 오차{" "}
                    <InlineMath math="\delta"/>가 한 번 생겼다고 하자. 거리 <InlineMath math="u > s"/>에서 위치는 약{" "}
                    <InlineMath math="\delta(u - s)"/>만큼 어긋나므로 다음이 성립한다.
                </p>}
            />
            <BlockMath math="\mathrm{ATE}^2 \approx \frac1L \int_s^L \delta^2 (u - s)^2\, du = \delta^2\,\frac{(L - s)^3}{3L}"/>
            <Terms items={[
                ["L", t("new term: length of the drive (m)", "새로 추가된 항. 주행한 길이 (m)")],
                ["s", t("new term: distance at which the heading error occurs (m)", "새로 추가된 항. heading 오차가 생긴 거리 (m)")],
                ["\\delta", t("new term: heading error (rad), assumed to be small", "새로 추가된 항. heading 오차 (rad). 작다고 가정한다")],
                ["u", t("new term: distance driven so far (m)", "새로 추가된 항. 지금까지 주행한 거리 (m)")],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> With <InlineMath math="L = 20"/> m and{" "}
                    <InlineMath math="\delta = 2^\circ = 0.0349"/> rad, the formula gives 0.403 m for an error at the
                    start, 0.143 m for one in the middle and 0.013 m for one at 18 m. The same error thus receives
                    values that differ by a factor of 30.
                </p>}
                ko={<p>
                    <strong>예제.</strong> <InlineMath math="L = 20"/> m, <InlineMath math="\delta = 2^\circ = 0.0349"/> rad이면
                    오차가 출발할 때 생긴 경우 0.403 m, 중간에서 생긴 경우 0.143 m, 18 m에서 생긴 경우 0.013 m다. 같은 오차인데 값은 30배 차이가 난다.
                </p>}
            />

            <h2>{t("Gauge Freedom of the Sensors", "센서마다의 gauge freedom")}</h2>
            <T
                en={<>
                    <p>
                        A transformation of the whole world, robot and landmarks together, that leaves every
                        measurement unchanged cannot be detected by any estimator. Such transformations form the{" "}
                        <strong>gauge freedom</strong> of the problem. Two estimates that differ only by it are equally
                        good, and the evaluation must not distinguish them. The alignment{" "}
                        <InlineMath math="A"/> is therefore chosen from exactly this set, and its type depends on the
                        sensors [2]:
                    </p>
                </>}
                ko={<>
                    <p>
                        로봇과 landmark를 포함한 세계 전체를 옮겨도 모든 측정값이 그대로라면, 어떤 추정기도 그 변환을 알아낼 수 없다. 이런 변환의 모임을 문제의{" "}
                        <strong>gauge freedom</strong>이라고 한다. 이 변환만큼만 다른 두 추정은 똑같이 좋은 추정이므로 평가에서도 구별하지 말아야 한다. 그래서 정렬{" "}
                        <InlineMath math="A"/>는 바로 이 모임에서 고르고, 그 종류는 센서에 따라 다르다 [2].
                    </p>
                </>}
            />
            <table>
                <thead><tr>
                    <th>{t("sensors", "센서")}</th>
                    <th>{t("undetectable transformation", "알아낼 수 없는 변환")}</th>
                    <th>{t("dimension", "차원")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>{t("any sensor with a known map", "알려진 지도가 있는 모든 센서")}</td><td>{t("none", "없음")}</td><td>0</td></tr>
                    <tr><td>{t("wheel odometry and 2D LiDAR", "wheel odometry와 2D LiDAR")}</td><td>{t("translation and rotation in the plane", "평면에서의 이동과 회전")}</td><td>3</td></tr>
                    <tr><td>{t("cameras with an IMU", "카메라와 IMU")}</td><td>{t("translation, rotation about the vertical", "이동, 연직축 둘레의 회전")}</td><td>4</td></tr>
                    <tr><td>{t("3D LiDAR, stereo or depth camera", "3D LiDAR, stereo 카메라, depth 카메라")}</td><td>{t("translation and rotation in space", "공간에서의 이동과 회전")}</td><td>6</td></tr>
                    <tr><td>{t("one camera", "카메라 한 대")}</td><td>{t("translation, rotation and scale", "이동, 회전, scale")}</td><td>7</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The accelerometer measures gravity, which fixes the vertical direction, and it measures lengths
                        in meters, which fixes the scale. A single camera only measures directions, and these do not
                        change if all distances grow by the same factor. The odometry of a camera with unknown scale is
                        derived on the page <PageLink slug="epipolar_geometry"/>. The page{" "}
                        <PageLink slug="imu_model"/> explains what an accelerometer measures.
                    </p>
                    <p>
                        An alignment with too much freedom hides errors. If a robot with wheel odometry is evaluated
                        with a free scale, a wrong wheel diameter disappears from the ATE.
                    </p>
                </>}
                ko={<>
                    <p>
                        accelerometer는 중력을 재므로 연직 방향이 정해지고, 길이를 m 단위로 재므로 scale도 정해진다. 카메라 한 대는 방향만 잰다. 모든 거리가 같은 비율로
                        늘어나도 방향은 변하지 않는다. scale을 알 수 없는 카메라의 움직임은 <PageLink slug="epipolar_geometry"/> 페이지에서 유도한다.
                        accelerometer가 재는 양은 <PageLink slug="imu_model"/> 페이지에서 설명한다.
                    </p>
                    <p>
                        정렬에 필요 이상의 자유도를 주면 오차가 감춰진다. wheel odometry를 쓰는 로봇을 scale까지 정렬해 평가하면 틀린 바퀴 지름의 영향이 ATE에서 사라진다.
                    </p>
                </>}
            />

            <h2>{t("Alignment in Closed Form", "정렬의 closed-form solution")}</h2>
            <T
                en={<p>
                    The alignment minimizes the ATE itself. Umeyama [3] solves the problem for points of any dimension{" "}
                    <InlineMath math="d"/>, with rotation <InlineMath math="R"/>, translation{" "}
                    <InlineMath math="\tau"/> and scale <InlineMath math="c"/>:
                </p>}
                ko={<p>
                    정렬은 ATE 자체를 최소로 하도록 정한다. Umeyama [3]는 임의의 차원 <InlineMath math="d"/>에서 회전{" "}
                    <InlineMath math="R"/>, 이동 <InlineMath math="\tau"/>, scale <InlineMath math="c"/>에 대해 이 문제를 풀었다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \min_{c, R, \tau}\ \frac1n \sum_{i=1}^{n} \lVert q_i - (cRp_i + \tau) \rVert^2, \qquad R^\top R = I,\ \det R = 1 \\[6pt] \Sigma = \frac1n \sum_i (q_i - \bar q)(p_i - \bar p)^\top = U D V^\top, \qquad S = \operatorname{diag}(1, \dots, 1, \det U \det V) \\[6pt] R^* = U S V^\top, \qquad c^* = \frac{\operatorname{tr}(DS)}{\sigma_p^2}, \qquad \tau^* = \bar q - c^* R^* \bar p \end{gathered}"/>
            <Terms items={[
                ["p_i,\\ q_i,\\ n", t("estimated and true positions, and their number", "추정한 위치와 실제 위치, 그리고 그 수")],
                ["c,\\ R,\\ \\tau", t("new term: scale, rotation and translation. With a fixed scale, c = 1", "새로 추가된 항. scale, 회전, 이동. scale을 고정하면 c = 1이다")],
                ["\\bar p,\\ \\bar q", t("new term: means of the positions", "새로 추가된 항. 위치의 평균")],
                ["\\sigma_p^2", <T en={<>new term: mean squared distance of the <InlineMath math="p_i"/> from their mean</>} ko={<>새로 추가된 항. <InlineMath math="p_i"/>와 그 평균 사이 거리의 제곱평균</>}/>],
                ["\\Sigma", t("new term: cross-covariance of the two point sets", "새로 추가된 항. 두 점 집합의 cross-covariance")],
                ["U,\\ D,\\ V", <T en={<>new term: singular value decomposition of <InlineMath math="\Sigma"/>, with <InlineMath math="d_1 \ge \dots \ge d_d \ge 0"/> on the diagonal of <InlineMath math="D"/></>} ko={<>새로 추가된 항. <InlineMath math="\Sigma"/>의 singular value decomposition. <InlineMath math="D"/>의 대각성분은 <InlineMath math="d_1 \ge \dots \ge d_d \ge 0"/>이다</>}/>],
                ["S", t("new term: sign matrix that excludes reflections", "새로 추가된 항. reflection을 배제하는 부호 행렬")],
            ]}/>
            <Proof title={t("Optimality of the closed form", "closed-form solution의 최적성")}>
                <T
                    en={<p>
                        <strong>Translation.</strong> For fixed <InlineMath math="c, R"/> the cost is quadratic in{" "}
                        <InlineMath math="\tau"/>, with its minimum at{" "}
                        <InlineMath math="\tau = \bar q - cR\bar p"/>. Inserting it leaves the centered points, and
                        since <InlineMath math="\lVert Rx \rVert = \lVert x \rVert"/>,
                    </p>}
                    ko={<p>
                        <strong>이동.</strong> <InlineMath math="c, R"/>를 고정하면 cost는 <InlineMath math="\tau"/>의 이차식이고{" "}
                        <InlineMath math="\tau = \bar q - cR\bar p"/>에서 최소다. 이를 대입하면 평균을 뺀 점들만 남는다.{" "}
                        <InlineMath math="\lVert Rx \rVert = \lVert x \rVert"/>이므로 다음과 같다.
                    </p>}
                />
                <BlockMath math="E(c, R) = \sigma_q^2 - 2c\,\operatorname{tr}(R^\top \Sigma) + c^2 \sigma_p^2"/>
                <Terms items={[
                    ["E", t("new term: cost after the optimal translation", "새로 추가된 항. 최적의 이동을 대입한 cost")],
                    ["\\sigma_p^2,\\ \\sigma_q^2", t("mean squared distances from the means", "평균까지 거리의 제곱평균")],
                    ["\\Sigma", t("cross-covariance", "cross-covariance")],
                    ["c,\\ R", t("scale and rotation", "scale과 회전")],
                ]}/>
                <T
                    en={<p>
                        <strong>Rotation.</strong> For every <InlineMath math="c > 0"/> the best rotation maximizes{" "}
                        <InlineMath math="\operatorname{tr}(R^\top U D V^\top) = \operatorname{tr}(DZ)"/> with the
                        orthogonal matrix <InlineMath math="Z = V^\top R^\top U"/>, whose determinant is{" "}
                        <InlineMath math="\det U \det V = \pm 1"/>. Write <InlineMath math="D"/> as a sum of the
                        projections <InlineMath math="I_k"/> onto the first <InlineMath math="k"/> axes:
                    </p>}
                    ko={<p>
                        <strong>회전.</strong> 모든 <InlineMath math="c > 0"/>에서 최적의 회전은{" "}
                        <InlineMath math="\operatorname{tr}(R^\top U D V^\top) = \operatorname{tr}(DZ)"/>를 최대로 한다.{" "}
                        <InlineMath math="Z = V^\top R^\top U"/>는 직교행렬이고 행렬식은 <InlineMath math="\det U \det V = \pm 1"/>이다.{" "}
                        <InlineMath math="D"/>를 처음 <InlineMath math="k"/>개 축으로의 projection <InlineMath math="I_k"/>의 합으로 쓰자.
                    </p>}
                />
                <BlockMath math="\operatorname{tr}(DZ) = \sum_{k=1}^{d-1} (d_k - d_{k+1})\operatorname{tr}(I_k Z) + d_d \operatorname{tr}(Z)"/>
                <Terms items={[
                    ["Z", t("new term: orthogonal matrix that stands for the unknown rotation", "새로 추가된 항. 구하려는 회전을 대신하는 직교행렬")],
                    ["I_k", t("new term: diagonal matrix with k ones followed by zeros", "새로 추가된 항. 1이 k개 나온 뒤 0이 이어지는 대각행렬")],
                    ["d_k,\\ d", t("singular values in descending order, and the dimension", "큰 순서로 늘어놓은 singular value와 차원")],
                ]}/>
                <T
                    en={<>
                        <p>
                            The entries of an orthogonal matrix are at most 1, so{" "}
                            <InlineMath math="\operatorname{tr}(I_k Z) \le k"/>. If{" "}
                            <InlineMath math="\det Z = 1"/>, also <InlineMath math="\operatorname{tr}(Z) \le d"/>, and
                            all bounds are attained by <InlineMath math="Z = I"/>. If{" "}
                            <InlineMath math="\det Z = -1"/>, then <InlineMath math="-1"/> is an eigenvalue of{" "}
                            <InlineMath math="Z"/>, the others have a real part of at most 1, and{" "}
                            <InlineMath math="\operatorname{tr}(Z) \le d - 2"/>. All bounds are attained by{" "}
                            <InlineMath math="Z = \operatorname{diag}(1, \dots, 1, -1)"/>. Both cases read{" "}
                            <InlineMath math="Z = S"/>, hence <InlineMath math="R^* = USV^\top"/> and{" "}
                            <InlineMath math="\operatorname{tr}(R^{*\top}\Sigma) = \operatorname{tr}(DS)"/>.
                        </p>
                        <p>
                            <strong>Scale.</strong> <InlineMath math="E(c, R^*)"/> is a quadratic in{" "}
                            <InlineMath math="c"/> with its minimum at{" "}
                            <InlineMath math="\operatorname{tr}(DS)/\sigma_p^2"/>. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            직교행렬의 성분은 1을 넘지 않으므로 <InlineMath math="\operatorname{tr}(I_k Z) \le k"/>다.{" "}
                            <InlineMath math="\det Z = 1"/>이면 <InlineMath math="\operatorname{tr}(Z) \le d"/>이기도 하고, 모든 부등식의
                            등호는 <InlineMath math="Z = I"/>에서 성립한다. <InlineMath math="\det Z = -1"/>이면{" "}
                            <InlineMath math="-1"/>이 <InlineMath math="Z"/>의 eigenvalue이고 나머지의 실수부는 1을 넘지 않으므로{" "}
                            <InlineMath math="\operatorname{tr}(Z) \le d - 2"/>다. 이때 모든 등호는{" "}
                            <InlineMath math="Z = \operatorname{diag}(1, \dots, 1, -1)"/>에서 성립한다. 두 경우 모두{" "}
                            <InlineMath math="Z = S"/>이므로 <InlineMath math="R^* = USV^\top"/>이고{" "}
                            <InlineMath math="\operatorname{tr}(R^{*\top}\Sigma) = \operatorname{tr}(DS)"/>다.
                        </p>
                        <p>
                            <strong>scale.</strong> <InlineMath math="E(c, R^*)"/>는 <InlineMath math="c"/>의 이차식이고{" "}
                            <InlineMath math="\operatorname{tr}(DS)/\sigma_p^2"/>에서 최소다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<p>
                    In the plane no decomposition is needed. With{" "}
                    <InlineMath math="R = R(\theta)"/>, the trace to maximize is{" "}
                    <InlineMath math="(a\cos\theta + b\sin\theta)/n"/>, which gives
                </p>}
                ko={<p>
                    평면에서는 분해가 필요 없다. <InlineMath math="R = R(\theta)"/>로 두면 최대로 할 trace는{" "}
                    <InlineMath math="(a\cos\theta + b\sin\theta)/n"/>이고, 다음을 얻는다.
                </p>}
            />
            <BlockMath math="\begin{gathered} a = \sum_i (p_i - \bar p) \cdot (q_i - \bar q), \qquad b = \sum_i (p_i - \bar p) \times (q_i - \bar q), \\[4pt] \theta^* = \operatorname{atan2}(b, a), \qquad c^* = \frac{\sqrt{a^2 + b^2}}{\sum_i \lVert p_i - \bar p \rVert^2} \end{gathered}"/>
            <Terms items={[
                ["a,\\ b", <T en={<>new term: sums of the dot products and of the cross products <InlineMath math="x \times y = x_1 y_2 - x_2 y_1"/></>} ko={<>새로 추가된 항. 내적의 합과 외적 <InlineMath math="x \times y = x_1 y_2 - x_2 y_1"/>의 합</>}/>],
                ["\\theta^*", t("new term: angle of the optimal rotation", "새로 추가된 항. 최적 회전의 각")],
                ["c^*", t("optimal scale", "최적의 scale")],
                ["p_i,\\ q_i,\\ \\bar p,\\ \\bar q", t("estimated and true positions, and their means", "추정한 위치와 실제 위치, 그리고 그 평균")],
            ]}/>
            <T
                en={<>
                    <p>
                        The same angle solves the case of a camera with an IMU. Only a rotation about the vertical is
                        free there, and the third coordinate adds a constant to the trace.
                    </p>
                    <p>
                        <strong>Example.</strong> Estimated positions (0, 0), (2, 0), (1, 3) and true positions (5.2,
                        1), (4.8, 3), (2, 2). The means are (1, 1) and (4, 2), and the centered points are (−1, −1),
                        (1, −1), (0, 2) and (1.2, −1), (0.8, 1), (−2, 0). Then{" "}
                        <InlineMath math="a = -0.2 - 0.2 + 0 = -0.4"/> and{" "}
                        <InlineMath math="b = 2.2 + 1.8 + 4 = 8"/>, so{" "}
                        <InlineMath math="\theta^* = 92.86^\circ"/>. The sum of the squared distances is{" "}
                        <InlineMath math="2 + 2 + 4 = 8"/> and{" "}
                        <InlineMath math="c^* = 8.010/8 = 1.0012"/>. The ATE falls from 3.953 m without alignment to
                        0.1414 m.
                    </p>
                </>}
                ko={<>
                    <p>
                        카메라와 IMU를 함께 쓰는 경우에도 같은 각이 답이다. 연직축 둘레의 회전만 자유롭고, 셋째 좌표는 trace에 상수를 더할 뿐이다.
                    </p>
                    <p>
                        <strong>예제.</strong> 추정한 위치가 (0, 0), (2, 0), (1, 3)이고 실제 위치가 (5.2, 1), (4.8, 3), (2, 2)라고 하자. 평균은 (1, 1)과
                        (4, 2)이고, 평균을 뺀 점은 (−1, −1), (1, −1), (0, 2)와 (1.2, −1), (0.8, 1), (−2, 0)이다.{" "}
                        <InlineMath math="a = -0.2 - 0.2 + 0 = -0.4"/>, <InlineMath math="b = 2.2 + 1.8 + 4 = 8"/>이므로{" "}
                        <InlineMath math="\theta^* = 92.86^\circ"/>다. 거리의 제곱합은 <InlineMath math="2 + 2 + 4 = 8"/>이고{" "}
                        <InlineMath math="c^* = 8.010/8 = 1.0012"/>다. ATE는 정렬하지 않았을 때의 3.953 m에서 0.1414 m로 줄어든다.
                    </p>
                </>}
            />

            <h2>{t("Relative Pose Error", "Relative pose error")}</h2>
            <T
                en={<p>
                    The relative pose error compares motions instead of positions. For two steps{" "}
                    <InlineMath math="i < j"/>, it is the difference between the estimated and the true motion:
                </p>}
                ko={<p>
                    relative pose error는 위치가 아니라 움직임을 비교한다. 두 스텝 <InlineMath math="i < j"/>에 대해 추정한 움직임과 실제 움직임의 차이다.
                </p>}
            />
            <BlockMath math="E_{ij} = \bigl(Q_i^{-1} Q_j\bigr)^{-1} \bigl(P_i^{-1} P_j\bigr), \qquad \varepsilon_{trans} = \lVert \operatorname{trans}(E_{ij}) \rVert, \qquad \varepsilon_{rot} = \lvert \operatorname{rot}(E_{ij}) \rvert"/>
            <Terms items={[
                ["P_i,\\ Q_i", t("estimated and true pose of step i, as rigid transformations", "스텝 i의 추정 pose와 실제 pose. rigid transform으로 본다")],
                ["E_{ij}", t("new term: error of the motion between the steps i and j", "새로 추가된 항. 스텝 i와 j 사이 움직임의 오차")],
                ["\\varepsilon_{trans},\\ \\varepsilon_{rot}", t("new term: length of its translation (m) and angle of its rotation (rad)", "새로 추가된 항. 이동 부분의 길이 (m)와 회전 부분의 각 (rad)")],
            ]}/>
            <T
                en={<>
                    <p>
                        If all <InlineMath math="P_t"/> are multiplied by a rigid transformation{" "}
                        <InlineMath math="G"/> from the left, <InlineMath math="(GP_i)^{-1}GP_j = P_i^{-1}P_j"/> does not
                        change. No alignment is needed, except for a scale.
                    </p>
                    <p>
                        The two parts have different units and are averaged separately. The pair{" "}
                        <InlineMath math="(i, j)"/> is chosen by the distance that the robot traveled between the
                        steps [2]. Short distances show the noise of the odometry, long ones its drift. The value for
                        consecutive steps depends on the length of a step, so two systems that report poses at
                        different rates cannot be compared by it.
                    </p>
                    <p>
                        In the example with the heading error of 2° at 0, 10 and 18 m, the RMSE over all 31 pieces of
                        5 m with poses every 0.5 m is 0.031, 0.053 and 0.017 m. The values depend on how many of the
                        pieces contain the error, and near the ends of the drive these are fewer. They no longer
                        depend on the distance driven afterward.
                    </p>
                </>}
                ko={<>
                    <p>
                        모든 <InlineMath math="P_t"/>의 왼쪽에 rigid transform <InlineMath math="G"/>를 곱해도{" "}
                        <InlineMath math="(GP_i)^{-1}GP_j = P_i^{-1}P_j"/>는 변하지 않는다. 그래서 scale을 빼면 정렬이 필요 없다.
                    </p>
                    <p>
                        두 부분은 단위가 다르므로 따로 평균한다. <InlineMath math="(i, j)"/>는 두 스텝 사이에 로봇이 이동한 거리로 정한다 [2]. 짧은 거리에서는
                        odometry의 noise가, 긴 거리에서는 drift가 드러난다. 연속한 두 스텝에서 구한 값은 스텝의 길이에 따라 달라지므로, pose를 내는 빈도가 다른 두 시스템을 이
                        값으로 비교할 수는 없다.
                    </p>
                    <p>
                        앞의 예제처럼 2°의 heading 오차가 0, 10, 18 m에서 생기고 pose가 0.5 m마다 있을 때, 길이 5 m인 구간 31개에서 구한 RMSE는 0.031,
                        0.053, 0.017 m다. 값은 오차를 포함하는 구간의 수에 따라 달라지며, 주행의 양 끝 근처에서는 그런 구간이 적다. 오차가 생긴 뒤에 얼마나 더 주행했는지에는 더
                        이상 의존하지 않는다.
                    </p>
                </>}
            />

            <h2>{t("Testing the Covariance", "Covariance의 검정")}</h2>
            <T
                en={<p>
                    ATE and RPE do not look at the reported uncertainty. An estimator is <strong>consistent</strong> if
                    its errors have zero mean and the covariance it reports. The test uses the{" "}
                    <strong>normalized estimation error squared</strong> (NEES) [4]:
                </p>}
                ko={<p>
                    ATE와 RPE는 추정기가 출력한 불확실성을 보지 않는다. 오차의 평균이 0이고 covariance가 추정기가 출력한 값과 같으면 그 추정기는{" "}
                    <strong>consistent</strong>하다고 한다. 검정에는 <strong>normalized estimation error squared</strong>(NEES)를 쓴다 [4].
                </p>}
            />
            <BlockMath math="\epsilon = e^\top P^{-1} e, \qquad e \sim \mathcal N(0, P)\ \Rightarrow\ \epsilon \sim \chi^2_d, \qquad \mathbb E[\epsilon] = d"/>
            <Terms items={[
                ["\\epsilon", t("new term: NEES of one run at one step", "새로 추가된 항. 한 번의 실행에서 한 스텝의 NEES")],
                ["e", t("new term: estimation error, with wrapped angles", "새로 추가된 항. 추정 오차. 각은 wrap한다")],
                ["P", t("new term: covariance reported by the estimator", "새로 추가된 항. 추정기가 출력한 covariance")],
                ["\\chi^2_d", t("new term: chi-square distribution with d degrees of freedom", "새로 추가된 항. degrees of freedom이 d인 chi-square distribution")],
                ["d", t("dimension of the error, 3 for a planar pose", "오차의 차원. 평면 pose에서는 3이다")],
            ]}/>
            <T
                en={<p>
                    With the Cholesky factor <InlineMath math="P = LL^\top"/>, the vector{" "}
                    <InlineMath math="w = L^{-1}e"/> has the covariance{" "}
                    <InlineMath math="L^{-1}PL^{-\top} = I"/>. Hence{" "}
                    <InlineMath math="\epsilon = w^\top w"/> is a sum of <InlineMath math="d"/> squares of independent
                    standard normal numbers, which is the definition of <InlineMath math="\chi^2_d"/>. The sum over{" "}
                    <InlineMath math="N"/> independent runs has <InlineMath math="Nd"/> degrees of freedom. The mean
                    NEES of a consistent estimator therefore lies in the interval
                </p>}
                ko={<p>
                    Cholesky factor로 <InlineMath math="P = LL^\top"/>라고 쓰면 벡터 <InlineMath math="w = L^{-1}e"/>의 covariance는{" "}
                    <InlineMath math="L^{-1}PL^{-\top} = I"/>다. 그러므로 <InlineMath math="\epsilon = w^\top w"/>는 독립인 표준정규분포 값{" "}
                    <InlineMath math="d"/>개의 제곱합이고, 이것이 <InlineMath math="\chi^2_d"/>의 정의다. 독립적인 실행 <InlineMath math="N"/>번의 합은
                    degrees of freedom이 <InlineMath math="Nd"/>다. 따라서 consistent한 추정기의 평균 NEES는 다음 구간에 든다.
                </p>}
            />
            <BlockMath math="\frac{F^{-1}_{Nd}(\alpha/2)}{N} \;\le\; \frac1N \sum_{k=1}^{N} \epsilon_k \;\le\; \frac{F^{-1}_{Nd}(1 - \alpha/2)}{N} \qquad \text{with probability } 1 - \alpha"/>
            <Terms items={[
                ["F^{-1}_{Nd}", <T en={<>new term: quantile function of the chi-square distribution with <InlineMath math="Nd"/> degrees of freedom</>} ko={<>새로 추가된 항. degrees of freedom이 <InlineMath math="Nd"/>인 chi-square distribution의 quantile function</>}/>],
                ["N,\\ \\epsilon_k", t("new term: number of independent runs, and the NEES of run k at the same step", "새로 추가된 항. 독립적인 실행의 수와, 같은 스텝에서 실행 k의 NEES")],
                ["\\alpha", t("new term: probability of rejecting a consistent estimator, for example 0.05", "새로 추가된 항. consistent한 추정기를 기각할 확률. 예를 들어 0.05")],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> Dead reckoning on <code>loop01_ring</code> with 50 noise seeds and{" "}
                    <InlineMath math="d = 3"/>. The interval for <InlineMath math="\alpha = 0.05"/> is [2.36, 3.72].
                    The filter is run with the true standard deviations of the odometry, with half and with twice
                    their values:
                </p>}
                ko={<p>
                    <strong>예제.</strong> <code>loop01_ring</code>에서 noise seed 50개로 dead reckoning을 실행한다.{" "}
                    <InlineMath math="d = 3"/>이고 <InlineMath math="\alpha = 0.05"/>일 때의 구간은 [2.36, 3.72]다. 필터에 odometry의 실제
                    표준편차, 그 절반, 그 두 배를 각각 준 결과는 다음과 같다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("assumed standard deviation", "가정한 표준편차")}</th>
                    <th>{t("mean NEES, step 10", "평균 NEES, 스텝 10")}</th>
                    <th>{t("mean NEES, step 58", "평균 NEES, 스텝 58")}</th>
                    <th>{t("result", "판정")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>{t("true value", "실제 값")}</td><td>2.57</td><td>3.12</td><td>{t("consistent", "consistent")}</td></tr>
                    <tr><td>{t("half", "절반")}</td><td>10.29</td><td>12.49</td><td>{t("covariance too small", "covariance가 너무 작음")}</td></tr>
                    <tr><td>{t("twice", "두 배")}</td><td>0.64</td><td>0.78</td><td>{t("covariance too large", "covariance가 너무 큼")}</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    A mean above the interval is the dangerous case: the estimator trusts itself too much and rejects
                    correct measurements. The steps of a single run must not be pooled, because their errors are
                    correlated and the number of independent terms is unknown. The page{" "}
                    <PageLink slug="ekf_slam"/> discusses why EKF-SLAM loses consistency.
                </p>}
                ko={<p>
                    평균이 구간보다 큰 경우가 위험하다. 추정기가 자신을 지나치게 믿어 올바른 측정을 버리게 된다. 한 번의 실행에서 나온 여러 스텝을 합쳐 검정하면 안 된다. 스텝 사이의 오차가
                    상관되어 있어 독립인 항의 수를 알 수 없기 때문이다. EKF-SLAM의 consistency가 깨지는 이유는 <PageLink slug="ekf_slam"/> 페이지에서 다룬다.
                </p>}
            />

            <h2>{t("Errors of Maps", "지도의 오차")}</h2>
            <T
                en={<>
                    <p>
                        For landmarks with known correspondence, the error is the RMSE of their positions. It needs the
                        same alignment as the trajectory. Aligning the landmarks separately would hide an error between
                        the map and the robot.
                    </p>
                    <p>
                        Occupancy grids on the same raster are compared by the intersection over union of the occupied
                        cells:
                    </p>
                </>}
                ko={<>
                    <p>
                        대응 관계를 아는 landmark의 오차는 위치의 RMSE로 구한다. trajectory와 같은 정렬을 써야 한다. landmark를 따로 정렬하면 지도와 로봇 사이의 오차가
                        감춰진다.
                    </p>
                    <p>
                        같은 raster를 쓰는 occupancy grid는 occupied cell의 intersection over union으로 비교한다.
                    </p>
                </>}
            />
            <BlockMath math="\mathrm{IoU} = \frac{\lvert O_{est} \cap O_{true} \rvert}{\lvert O_{est} \cup O_{true} \rvert}"/>
            <Terms items={[
                ["O_{est},\\ O_{true}", t("new term: sets of occupied cells of the estimated and of the true map", "새로 추가된 항. 추정한 지도와 실제 지도에서 occupied cell의 집합")],
                ["\\lvert\\cdot\\rvert", t("number of cells", "셀의 수")],
            ]}/>
            <T
                en={<p>
                    The measure is strict for thin structures. A wall that is <InlineMath math="w"/> cells thick and
                    drawn one cell too far has an IoU of <InlineMath math="(w-1)/(w+1)"/>, which is 0 for{" "}
                    <InlineMath math="w = 1"/>, although the map is wrong by one cell only. It says nothing about free
                    space, since unknown and free cells both count as not occupied. Without a true map, the accuracy
                    of a SLAM system can be evaluated from relative poses that a person has verified by matching scans
                    [5].
                </p>}
                ko={<p>
                    이 값은 얇은 구조물에 엄격하다. 두께가 셀 <InlineMath math="w"/>개인 벽을 한 셀 옆에 그리면 IoU는{" "}
                    <InlineMath math="(w-1)/(w+1)"/>이다. <InlineMath math="w = 1"/>이면 지도가 한 셀만 틀렸는데도 0이 된다. 또 unknown cell과
                    free cell을 모두 점유되지 않은 것으로 세므로 free space에 대해서는 알려 주는 것이 없다. 실제 지도가 없을 때는 사람이 스캔을 맞추어 확인한 relative pose로
                    SLAM 시스템의 정확도를 평가할 수 있다 [5].
                </p>}
            />

            <h2>{t("The Metrics in the Tables of This Site", "이 사이트의 표에서 쓰는 지표")}</h2>
            <T
                en={<ul>
                    <li><code>ate_rmse</code> is the ATE <strong>without alignment</strong>. The estimate and the ground truth share a
                        frame. In localization the known map determines it, and the SLAM algorithms are given the true start
                        pose.</li>
                    <li><code>rpe_rmse</code> compares <strong>consecutive steps</strong> and puts translation and
                        rotation into one number, <InlineMath math="\sqrt{dx^2 + dy^2 + d\theta^2}"/>, with one meter
                        equal to one radian. It serves as a check between the implementations. It should not be compared
                        with published values.</li>
                    <li><code>map_iou</code> and <code>landmark_rmse</code> are the two measures above, without
                        alignment.</li>
                </ul>}
                ko={<ul>
                    <li><code>ate_rmse</code>는 <strong>정렬하지 않은</strong> ATE다. 추정과 실제 trajectory의 좌표계는 같다. localization에서는 주어진 지도가 좌표계를
                        정하고, SLAM 알고리즘에는 실제 start pose를 알려 준다.</li>
                    <li><code>rpe_rmse</code>는 <strong>연속한 두 스텝</strong>을 비교하고, 이동과 회전을 1 m와 1 rad를 같게 보아{" "}
                        <InlineMath math="\sqrt{dx^2 + dy^2 + d\theta^2}"/> 하나로 합친다. 구현끼리 비교할 때 쓰는 값이며, 논문에 발표된 값과 비교하면 안
                        된다.</li>
                    <li><code>map_iou</code>와 <code>landmark_rmse</code>는 위의 두 지표를 정렬 없이 구한 값이다.</li>
                </ul>}
            />
            <T
                en={<p>
                    The table shows the difference on <code>loop01_ring</code>, a loop of 28.7 m, with the default
                    seed. In the last row, EKF-SLAM starts at the pose (0.875, 4.625, 0°) instead of the true one
                    (1.875, 1.375, 90°), so its trajectory lies in another frame:
                </p>}
                ko={<p>
                    길이가 28.7 m인 순환 경로 <code>loop01_ring</code>에서 기본 seed로 구한 값이다. 마지막 행에서는 EKF-SLAM이 실제 start pose (1.875,
                    1.375, 90°) 대신 (0.875, 4.625, 0°)에서 출발하므로 그 trajectory가 다른 좌표계에 놓인다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("estimator", "추정기")}</th>
                    <th><code>ate_rmse</code></th>
                    <th>{t("aligned ATE", "정렬한 ATE")}</th>
                    <th>{t("translation, 8 m", "이동 오차, 8 m")}</th>
                    <th>{t("rotation, 8 m", "회전 오차, 8 m")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>dead reckoning</td><td>0.294 m</td><td>0.293 m</td><td>0.555 m</td><td>3.78°</td></tr>
                    <tr><td>SPA</td><td>0.221 m</td><td>0.185 m</td><td>0.588 m</td><td>3.54°</td></tr>
                    <tr><td>EKF-SLAM</td><td>0.159 m</td><td>0.057 m</td><td>0.177 m</td><td>2.34°</td></tr>
                    <tr><td>{t("EKF-SLAM, other start pose", "EKF-SLAM, 다른 start pose")}</td><td>7.492 m</td><td>0.057 m</td><td>0.177 m</td><td>2.34°</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    The other start pose changes only the ATE without alignment. With the true start pose, the alignment
                    of EKF-SLAM turns the estimate by 1.4° and shifts it by 0.08 m. The filter placed its first
                    landmarks with the heading error of the first steps and then stayed consistent with this slightly
                    rotated map. The two loop closures of this
                    scenario lower the ATE of <PageLink slug="spa"/> but not its translation error over 8 m, since they
                    distribute the error of the loop and do not remove the noise of single steps.
                </p>}
                ko={<p>
                    start pose를 바꾸면 정렬하지 않은 ATE만 달라진다. 실제 start pose에서 출발한 EKF-SLAM의 추정은 정렬할 때 1.4° 회전하고 0.08 m 이동한다. 필터가 처음 몇
                    스텝의 heading 오차를 안은 채 첫 landmark들의 위치를 정했고, 그 뒤로는 조금 돌아간 이 지도에 맞추어 pose를 추정했기 때문이다. 이 시나리오의 loop closure 두 개는 <PageLink slug="spa"/>의 ATE를 줄이지만 8 m 구간의 이동
                    오차는 줄이지 않는다. loop closure는 루프에 쌓인 오차를 나누어 줄 뿐 스텝마다의 noise를 없애지는 않기 때문이다.
                </p>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Both functions pass over the trajectory a constant number of times and take{" "}
                    <InlineMath math="O(T)"/> time. In the second one, <InlineMath math="j"/> never decreases when{" "}
                    <InlineMath math="i"/> grows.
                </p>}
                ko={<p>
                    두 함수 모두 trajectory를 정해진 횟수만 훑으므로 <InlineMath math="O(T)"/> 시간이 걸린다. 둘째 함수에서는 <InlineMath math="i"/>가
                    커질 때 <InlineMath math="j"/>가 줄어드는 일이 없다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Subtract the means. This removes the translation from the problem.</li>
                    <li>Sum the dot and the cross products. If the robot did not move, both are zero and the angle is
                        undefined; the implementation then keeps the orientation.</li>
                    <li>Compute the scale only if the sensors leave it free.</li>
                    <li>Map the mean of the estimate to the mean of the ground truth.</li>
                    <li>Measure the traveled distance on the ground truth, so that every estimator is evaluated on the
                        same pieces.</li>
                    <li>Subtract the motions. The length of the difference of the translations equals{" "}
                        <InlineMath math="\varepsilon_{trans}"/>, because the rotation in{" "}
                        <InlineMath math="E_{ij}"/> does not change lengths.</li>
                </ol>}
                ko={<ol>
                    <li>평균을 뺀다. 이것으로 이동이 문제에서 사라진다.</li>
                    <li>내적과 외적을 각각 더한다. 로봇이 움직이지 않았으면 둘 다 0이고 각이 정의되지 않는다. 이때 구현에서는 방향을 바꾸지 않는다.</li>
                    <li>scale은 센서가 정해 주지 않을 때만 구한다.</li>
                    <li>추정의 평균을 실제 trajectory의 평균으로 옮긴다.</li>
                    <li>이동한 거리는 실제 trajectory에서 잰다. 그래야 모든 추정기를 같은 구간에서 평가한다.</li>
                    <li>움직임을 뺀다. <InlineMath math="E_{ij}"/>에 들어 있는 회전은 길이를 바꾸지 않으므로 이동의 차의 길이가{" "}
                        <InlineMath math="\varepsilon_{trans}"/>과 같다.</li>
                </ol>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    The estimate follows the true motion except for one heading error and a wrong scale. With an error of
                    8° and the alignment by the first pose, move the error along the trajectory: at step 5, 29 and 50
                    the ATE is 0.82, 0.64 and 0.13 m, while the translation error over 4 m stays between 0.11 and 0.12
                    m. Placing the estimate in another frame changes the ATE only without alignment. With a scale of
                    1.1, only the alignment with scale removes the deviation.
                </p>}
                ko={<p>
                    추정은 heading 오차 하나와 틀린 scale을 빼면 실제 움직임과 같다. 오차를 8°, 정렬을 첫 pose로 두고 오차가 생기는 곳을 옮겨 본다. 스텝 5, 29, 50에서 ATE는
                    0.82, 0.64, 0.13 m이지만 4 m 구간의 이동 오차는 0.11 m와 0.12 m 사이에 머문다. 추정을 다른 좌표계에 놓으면 정렬하지 않을 때만 ATE가 변한다. scale을
                    1.1로 두면 scale을 포함한 정렬만이 어긋남을 없앤다.
                </p>}
            />
            <TrajectoryErrorDemo/>

            <h2>{t("Implementation", "Implementation")}</h2>
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [file("python/slam/core/metrics.py", pyImpl)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/core/metrics.hpp", cppHeader),
                    file("cpp/src/core/metrics.cpp", cppImpl),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    J. Sturm, N. Engelhard, F. Endres, W. Burgard, D. Cremers,{" "}
                    <a href="https://doi.org/10.1109/IROS.2012.6385773" target="_blank" rel="noopener noreferrer">
                        <em>A Benchmark for the Evaluation of RGB-D SLAM Systems</em>
                    </a>,
                    IEEE/RSJ International Conference on Intelligent Robots and Systems, 2012 — definitions of the
                    absolute trajectory error and the relative pose error.
                </li>
                <li>
                    Z. Zhang, D. Scaramuzza,{" "}
                    <a href="https://doi.org/10.1109/IROS.2018.8593941" target="_blank" rel="noopener noreferrer">
                        <em>A Tutorial on Quantitative Trajectory Evaluation for Visual(-Inertial) Odometry</em>
                    </a>,
                    IEEE/RSJ International Conference on Intelligent Robots and Systems, 2018 — the type of alignment
                    for each sensor configuration, and relative errors.
                </li>
                <li>
                    S. Umeyama,{" "}
                    <a href="https://doi.org/10.1109/34.88573" target="_blank" rel="noopener noreferrer">
                        <em>Least-Squares Estimation of Transformation Parameters Between Two Point Patterns</em>
                    </a>,
                    IEEE Transactions on Pattern Analysis and Machine Intelligence 13(4):376–380, 1991 — the closed
                    form with scale.
                </li>
                <li>
                    Y. Bar-Shalom, X. R. Li, T. Kirubarajan,{" "}
                    <a href="https://doi.org/10.1002/0471221279" target="_blank" rel="noopener noreferrer">
                        <em>Estimation with Applications to Tracking and Navigation</em>
                    </a>,
                    Wiley, 2001 — Ch. 5: consistency of state estimators and its statistical tests.
                </li>
                <li>
                    R. Kümmerle, B. Steder, C. Dornhege, M. Ruhnke, G. Grisetti, C. Stachniss, A. Kleiner,{" "}
                    <a href="https://doi.org/10.1007/s10514-009-9155-6" target="_blank" rel="noopener noreferrer">
                        <em>On Measuring the Accuracy of SLAM Algorithms</em>
                    </a>,
                    Autonomous Robots 27:387–407, 2009 — evaluation by relative poses instead of a global frame.
                </li>
            </ol>
        </>
    )
}

export default TrajectoryEvaluationPage
