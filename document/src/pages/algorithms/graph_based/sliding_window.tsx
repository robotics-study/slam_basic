import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import SlidingWindowDemo from "../../../components/panels/graph/SlidingWindowDemo";
import pyImpl from "../../../../../python/slam/graph_based/sliding_window.py?raw";
import cppImpl from "../../../../../cpp/src/graph_based/sliding_window.cpp?raw";

const PSEUDOCODE = `function Update(odometry u_t, observations z_t):
    add x_t = x_{t-1} (+) u_t to the window           # 1
    add new landmarks and the factors of u_t and z_t
    if the window has more than w poses:
        m = oldest pose
        rows = whitened factors that contain x_m      # 2
        [R_m T d; 0 A e] = QR of rows, x_m first      # 3
        replace the factors by |e + A (x - x*)|^2
        for each variable k of this prior:            # 4
            if k has no fixed point:  x0_k = x_k
    repeat:                                           # 5
        J = Jacobians at x0_k where fixed, else at x_k
        solve sum(J' Omega J) d = -sum(J' Omega e(x))
        x = x + d
    until |d| < eps
    return x_t and its block of the inverse           # 6`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const SlidingWindowPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The graph of the full SLAM problem grows with every step, and a robot that needs its pose at a fixed
                    rate cannot solve a growing problem forever. A fixed-lag smoother keeps only the latest poses as
                    variables and replaces the older ones by a prior. This page derives the prior and shows that it
                    makes the estimator overconfident unless the linearization points of its variables are kept
                    fixed.
                </p>}
                ko={<p>
                    full SLAM의 그래프는 스텝마다 커진다. 일정한 주기로 pose를 내야 하는 로봇이 계속 커지는 문제를 매번 풀 수는 없다. fixed-lag smoother는 최근의 pose만 변수로
                    남기고 오래된 pose는 prior로 바꾼다. 이 페이지에서는 이 prior를 유도하고, prior에 들어 있는 변수의 linearization point를 고정하지 않으면 추정기가
                    실제보다 작은 covariance를 내놓는다는 사실을 보인다.
                </p>}
            />

            <h2>{t("Fixed-Lag Estimation", "Fixed-lag estimation")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Given</strong> are the odometry and the landmark observations up to step{" "}
                        <InlineMath math="t"/>, as on the page <PageLink slug="graphslam"/>, and a window size{" "}
                        <InlineMath math="w"/>. <strong>Sought</strong> are the poses{" "}
                        <InlineMath math="x_{t-w+1}, \dots, x_t"/> and the landmarks <InlineMath math="m"/>, with a cost
                        per step that does not grow with <InlineMath math="t"/>. The estimate is again the minimum of a
                        sum of squared errors, but over fewer variables.
                    </p>
                    <p>
                        The simplest solution deletes the measurements of the oldest pose and holds the next pose fixed
                        at its current estimate. The new problem treats an uncertain pose as exact, and what the deleted
                        measurements said about the landmarks is lost. The alternative is to remove the oldest pose by{" "}
                        <strong>marginalization</strong>, which integrates it out of the posterior and keeps that
                        information.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주어진 것</strong>은 <PageLink slug="graphslam"/> 페이지와 마찬가지로 스텝 <InlineMath math="t"/>까지의 odometry와 landmark
                        관측, 그리고 창의 크기 <InlineMath math="w"/>다. <strong>구하는 것</strong>은 pose{" "}
                        <InlineMath math="x_{t-w+1}, \dots, x_t"/>와 landmark <InlineMath math="m"/>이며, 스텝마다 드는 계산량이{" "}
                        <InlineMath math="t"/>에 따라 늘지 않아야 한다. 추정값은 여전히 오차 제곱의 합을 최소로 하는 값이고, 변수의 수만 줄어든다.
                    </p>
                    <p>
                        가장 간단한 방법은 가장 오래된 pose의 측정을 버리고 그다음 pose를 현재 추정값에 고정하는 것이다. 그러면 불확실한 pose를 정확한 값으로 취급하게 되고, 버린 측정에
                        담긴 landmark의 정보도 잃는다. 다른 방법은 <strong>marginalization</strong>이다. 가장 오래된 pose를 posterior에서 적분해 없애며, 그 정보는
                        남는다.
                    </p>
                </>}
            />

            <h2>{t("Marginalizing the Oldest Pose", "가장 오래된 pose의 marginalization")}</h2>
            <T
                en={<p>
                    Let <InlineMath math="x_m"/> be the oldest pose and <InlineMath math="x_b"/> the variables that
                    share a factor with it, that is, the next pose and the landmarks seen from{" "}
                    <InlineMath math="x_m"/>. Factors without <InlineMath math="x_m"/> are not affected. The others are
                    linearized at the current estimate <InlineMath math="x^*"/>, multiplied by a square root of their
                    information, and stacked. A QR factorization with the columns of <InlineMath math="x_m"/> first
                    then separates them, as derived on the page <PageLink slug="variable_ordering"/>:
                </p>}
                ko={<p>
                    가장 오래된 pose를 <InlineMath math="x_m"/>, 이 pose와 같은 factor에 들어 있는 변수를 <InlineMath math="x_b"/>라 하자.{" "}
                    <InlineMath math="x_b"/>는 다음 pose와 <InlineMath math="x_m"/>에서 관측한 landmark다. <InlineMath math="x_m"/>이 없는 factor는
                    그대로 둔다. 나머지 factor는 현재 추정값 <InlineMath math="x^*"/>에서 선형화하고 information의 제곱근을 곱해 쌓는다.{" "}
                    <InlineMath math="x_m"/>의 열을 앞에 두고 QR 분해를 하면 <PageLink slug="variable_ordering"/> 페이지에서 유도한 대로 둘로 나뉜다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \sum_{i \ni m} \lVert e_i(x)\rVert^2_{\Omega_i} &\approx \Bigl\lVert \begin{bmatrix} J_m & J_b \end{bmatrix} \begin{bmatrix} \delta_m \\ \delta_b \end{bmatrix} + e^* \Bigr\rVert^2 \\ &= \lVert R_m\delta_m + T_m\delta_b + d_m\rVert^2 + \lVert \tilde A\,\delta_b + \tilde e\,\rVert^2 \end{aligned}"/>
            <Terms items={[
                ["i \\ni m", <T en={<>factors that contain <InlineMath math="x_m"/></>} ko={<><InlineMath math="x_m"/>이 들어 있는 factor</>}/>],
                ["e_i,\\ \\Omega_i", <T en={<>error of factor <InlineMath math="i"/> and its information matrix</>} ko={<>factor <InlineMath math="i"/>의 error와 information matrix</>}/>],
                ["\\delta_m,\\ \\delta_b", <T en={<>differences of <InlineMath math="x_m"/> and <InlineMath math="x_b"/> from <InlineMath math="x^*"/>, with angles wrapped</>} ko={<><InlineMath math="x_m"/>, <InlineMath math="x_b"/>와 <InlineMath math="x^*"/>의 차. 각도 차는 접는다</>}/>],
                ["J_m,\\ J_b,\\ e^*", <T en={<>stacked Jacobians and errors at <InlineMath math="x^*"/>, scaled by <InlineMath math="\Omega_i^{1/2}"/></>} ko={<><InlineMath math="x^*"/>에서 계산해 <InlineMath math="\Omega_i^{1/2}"/>를 곱하고 쌓은 Jacobian과 error</>}/>],
                ["R_m,\\ T_m,\\ d_m", <T en={<>rows of the QR factorization that contain <InlineMath math="\delta_m"/></>} ko={<>QR 분해에서 <InlineMath math="\delta_m"/>이 들어 있는 행</>}/>],
                ["\\tilde A,\\ \\tilde e", <T en={<>new term: remaining rows, without <InlineMath math="\delta_m"/></>} ko={<>새로 추가된 항. <InlineMath math="\delta_m"/>이 없는 나머지 행</>}/>],
            ]}/>
            <T
                en={<p>
                    Integrating over <InlineMath math="x_m"/> removes the first term, because its integral is the same
                    for every <InlineMath math="\delta_b"/>. The second term is the <strong>prior</strong>. In terms
                    of the normal equations it is the Schur complement,
                </p>}
                ko={<p>
                    첫 항을 <InlineMath math="x_m"/>으로 적분한 값은 <InlineMath math="\delta_b"/>와 무관하므로, <InlineMath math="x_m"/>을 적분하면 첫 항이
                    없어진다. 남은 둘째 항이 <strong>prior</strong>다. normal equation으로 나타내면 Schur complement가 된다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \tilde A^\top\tilde A &= H_{bb} - H_{bm}H_{mm}^{-1}H_{mb} \\ \tilde A^\top\tilde e &= b_b - H_{bm}H_{mm}^{-1}b_m \end{aligned}"/>
            <Terms items={[
                ["H,\\ b", <T en={<><InlineMath math="J^\top J"/> and <InlineMath math="J^\top e^*"/> of the stacked rows, <InlineMath math="J = [\,J_m \;\; J_b\,]"/></>} ko={<>쌓은 행의 <InlineMath math="J^\top J"/>와 <InlineMath math="J^\top e^*"/>. <InlineMath math="J = [\,J_m \;\; J_b\,]"/>이다</>}/>],
                ["m,\\ b\\ (\\text{subscripts})", t("blocks of the removed pose and of its neighbors", "없애는 pose와 그 이웃의 블록")],
            ]}/>
            <T
                en={<p>
                    For linear factors the prior is exact, and a window of any size gives the same latest pose as the
                    full problem. For nonlinear factors it is the best that can be said at{" "}
                    <InlineMath math="x^*"/>. The factors are gone and cannot be linearized again when the estimate
                    improves. The prior also links all variables in <InlineMath math="x_b"/> to each other. In the
                    next step the prior itself contains the oldest pose and is absorbed into a new one.
                </p>}
                ko={<p>
                    factor가 선형이면 prior는 정확하며, 창의 크기와 관계없이 가장 새 pose의 추정값이 전체 문제를 푼 결과와 같다. 비선형이면 <InlineMath math="x^*"/>에서
                    근사한 값이다. factor가 이미 없어졌으므로 추정값이 나아져도 다시 선형화할 수 없다. prior는 <InlineMath math="x_b"/>의 변수를 모두 서로 잇는다. 다음 스텝에서는 이
                    prior에 가장 오래된 pose가 들어 있으므로 새 prior에 흡수된다.
                </p>}
            />

            <h2>{t("Two Linearization Points in One Problem", "한 문제에 섞인 두 linearization point")}</h2>
            <T
                en={<p>
                    No odometry or landmark observation changes when the robot and the map are moved or rotated
                    together. The page <PageLink slug="ekf_slam"/> derives that every Jacobian therefore vanishes along
                    three directions, the columns of
                </p>}
                ko={<p>
                    로봇과 지도를 함께 옮기거나 돌려도 odometry와 landmark 관측은 변하지 않는다. 따라서 모든 Jacobian은 세 방향에서 0이며, 이는{" "}
                    <PageLink slug="ekf_slam"/> 페이지에서 유도했다. 세 방향은 다음 행렬의 열이다.
                </p>}
            />
            <BlockMath math="N(x) = \begin{bmatrix} I_2 & \mathcal J p_t \\ 0 & 1 \\ \vdots & \vdots \\ I_2 & \mathcal J m_j \end{bmatrix}, \qquad \mathcal J = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}, \qquad J_i(x)\,N(x) = 0"/>
            <Terms items={[
                ["N(x)", t("two translations and one rotation about the origin, with rows for every pose (position, heading) and every landmark", "두 translation과 원점 둘레의 회전. pose마다 위치와 heading의 행, landmark마다 위치의 행이 있다")],
                ["p_t,\\ m_j", <T en={<>positions of pose <InlineMath math="t"/> and landmark <InlineMath math="j"/> in <InlineMath math="x"/></>} ko={<><InlineMath math="x"/>에서 pose <InlineMath math="t"/>와 landmark <InlineMath math="j"/>의 위치</>}/>],
                ["\\mathcal J", t("rotation by 90°", "90° 회전")],
                ["J_i(x)", <T en={<>Jacobian of an odometry or observation factor, evaluated at <InlineMath math="x"/></>} ko={<><InlineMath math="x"/>에서 계산한 odometry factor나 관측 factor의 Jacobian</>}/>],
            ]}/>
            <T
                en={<p>
                    The prior inherits this property at the point where it was computed:{" "}
                    <InlineMath math="\tilde A\,N_b(x^*) = 0"/>, where <InlineMath math="N_b"/> contains the rows of{" "}
                    <InlineMath math="x_b"/>. The remaining factors, however, are linearized at newer
                    estimates <InlineMath math="\hat x"/>, where their null directions are{" "}
                    <InlineMath math="N(\hat x)"/>. The translation columns do not depend on the point. The rotation
                    column does. Along <InlineMath math="v = N_\theta(\hat x)"/> the remaining factors contribute
                    nothing, and the information of the whole window is
                </p>}
                ko={<p>
                    prior도 자신이 계산된 점에서는 이 성질을 물려받아 <InlineMath math="\tilde A\,N_b(x^*) = 0"/>이다. <InlineMath math="N_b"/>는{" "}
                    <InlineMath math="x_b"/>의 행만 모은 것이다. 그러나 나머지 factor는 새 추정값 <InlineMath math="\hat x"/>에서 선형화하므로,
                    0이 되는 방향이 <InlineMath math="N(\hat x)"/>다. translation 열은 어느 점에서나 같지만 회전 열은 점에 따라 다르다.{" "}
                    <InlineMath math="v = N_\theta(\hat x)"/> 방향으로 나머지 factor의 information은 0이므로, 창 전체의 information은 다음과 같다.
                </p>}
            />
            <BlockMath math="v^\top H v = \bigl\lVert \tilde A\,N_{b,\theta}(\hat x) \bigr\rVert^2 = \bigl\lVert \tilde A\,\bigl(N_{b,\theta}(\hat x) - N_{b,\theta}(x^*)\bigr) \bigr\rVert^2 \;\ge\; 0"/>
            <Terms items={[
                ["H", t("new term: information matrix of the window, prior and remaining factors together", "새로 추가된 항. prior와 나머지 factor를 합친 창의 information matrix")],
                ["N_\\theta,\\ N_{b,\\theta}", <T en={<>new term: the rotation column of <InlineMath math="N"/>, and its rows for <InlineMath math="x_b"/></>} ko={<>새로 추가된 항. <InlineMath math="N"/>의 회전 열과, 그중 <InlineMath math="x_b"/>의 행</>}/>],
                ["\\hat x,\\ x^*", t("current estimate and the point at which the prior was linearized", "현재 추정값과 prior를 선형화한 점")],
            ]}/>
            <Proof title={t("Proof of both statements", "두 식의 증명")}>
                <T
                    en={<p>
                        The stacked rows of the removed factors satisfy <InlineMath math="J\,N(x^*) = 0"/>. An
                        earlier prior among them satisfies it too, if it was linearized at the same values.
                        Multiplication by <InlineMath math="Q^\top"/> keeps the product zero:
                    </p>}
                    ko={<p>
                        없애는 factor를 쌓은 행은 <InlineMath math="J\,N(x^*) = 0"/>을 만족한다. 그 안에 있는 이전 prior도 같은 값에서 선형화했다면 이 식을 만족한다. 여기에{" "}
                        <InlineMath math="Q^\top"/>을 곱해도 0이다.
                    </p>}
                />
                <BlockMath math="Q^\top J\,N(x^*) = \begin{bmatrix} R_m & T_m \\ 0 & \tilde A \end{bmatrix} \begin{bmatrix} N_m(x^*) \\ N_b(x^*) \end{bmatrix} = 0 \;\;\Rightarrow\;\; \tilde A\,N_b(x^*) = 0"/>
                <Terms items={[
                    ["Q", t("orthogonal factor of the QR factorization", "QR 분해의 orthogonal factor")],
                    ["N_m,\\ N_b", <T en={<>rows of <InlineMath math="N"/> for <InlineMath math="x_m"/> and for <InlineMath math="x_b"/></>} ko={<><InlineMath math="N"/>에서 <InlineMath math="x_m"/>과 <InlineMath math="x_b"/>의 행</>}/>],
                    ["R_m,\\ T_m,\\ \\tilde A", t("blocks of the triangular factor", "triangular factor의 블록")],
                ]}/>
                <T
                    en={<p>
                        For the second statement split <InlineMath math="H"/> into the prior and the other factors:
                    </p>}
                    ko={<p>둘째 식은 <InlineMath math="H"/>를 prior와 나머지 factor로 나누면 나온다.</p>}
                />
                <BlockMath math="v^\top H v = \lVert \tilde A\,v_b\rVert^2 + \sum_i \lVert \Omega_i^{1/2} J_i(\hat x)\,v\rVert^2 = \lVert \tilde A\,v_b\rVert^2, \qquad v = N_\theta(\hat x)"/>
                <Terms items={[
                    ["v_b", <T en={<>rows of <InlineMath math="v"/> for <InlineMath math="x_b"/>, equal to <InlineMath math="N_{b,\theta}(\hat x)"/></>} ko={<><InlineMath math="v"/>에서 <InlineMath math="x_b"/>의 행. <InlineMath math="N_{b,\theta}(\hat x)"/>와 같다</>}/>],
                    ["i", t("remaining factors", "나머지 factor")],
                ]}/>
                <T
                    en={<p>
                        Subtracting <InlineMath math="\tilde A\,N_{b,\theta}(x^*) = 0"/> inside the norm changes
                        nothing and gives the difference of the two rotation columns. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        norm 안에서 <InlineMath math="\tilde A\,N_{b,\theta}(x^*) = 0"/>을 빼도 값은 그대로이고, 두 회전 열의 차가 남는다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    The true value is zero, since no measurement of the window depends on the orientation of the world
                    frame. The computed value is positive as soon as the estimates of <InlineMath math="x_b"/> have moved
                    in a direction that <InlineMath math="\tilde A"/> observes. The solver then believes that it has
                    measured the global heading, the null space shrinks from dimension three to two, and the covariance
                    of the heading becomes too small.
                </p>}
                ko={<p>
                    창 안의 어떤 측정도 world frame의 방향에 의존하지 않으므로 참값은 0이다. 그러나 <InlineMath math="x_b"/>의 추정값이{" "}
                    <InlineMath math="\tilde A"/>가 관측하는 방향으로 움직이면 계산한 값은 바로 양수가 된다. solver는 global heading을 측정했다고 판단한다. null space는
                    3차원에서 2차원으로 줄고 heading의 covariance는 실제보다 작아진다.
                </p>}
            />

            <h2>{t("An Example with One Landmark", "Landmark 하나로 보는 예제")}</h2>
            <T
                en={<p>
                    A robot stands at the origin with heading 0 and observes a landmark with{" "}
                    <InlineMath math="\sigma_r = 0.05"/> m and <InlineMath math="\sigma_b = 0.03"/> rad. The observation
                    was linearized with the landmark at <InlineMath math="x^* = (4, 0)"/> and is now part of a prior.
                    Later the landmark is estimated at <InlineMath math="(4, 0.2)"/>. The rotation column for (heading,
                    landmark) at the new estimate is <InlineMath math="v = (1, -0.2, 4)"/>, and the old Jacobian
                    gives
                </p>}
                ko={<p>
                    로봇이 원점에서 heading 0으로 서서 landmark 하나를 관측한다. <InlineMath math="\sigma_r = 0.05"/> m,{" "}
                    <InlineMath math="\sigma_b = 0.03"/> rad이다. 이 관측은 landmark가 <InlineMath math="x^* = (4, 0)"/>에 있다고 보고 선형화한 뒤 prior에
                    들어갔다. 나중에 landmark의 추정값이 <InlineMath math="(4, 0.2)"/>로 바뀌었다. 새 추정값에서 (heading, landmark)에 대한 회전 열은{" "}
                    <InlineMath math="v = (1, -0.2, 4)"/>이고, 여기에 예전 Jacobian을 곱하면 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \text{range:}\quad & \begin{bmatrix} 0 & 1 & 0 \end{bmatrix} v = -0.2, & \Bigl(\tfrac{0.2}{0.05}\Bigr)^2 &= 16 \\ \text{bearing:}\quad & \begin{bmatrix} -1 & 0 & \tfrac14 \end{bmatrix} v = -1 + 1 = 0, & \Bigl(\tfrac{0}{0.03}\Bigr)^2 &= 0 \end{aligned}"/>
            <Terms items={[
                ["[\\,0 \\;\\; 1 \\;\\; 0\\,]", <T en={<>derivative of the predicted range with respect to (heading, landmark) at <InlineMath math="(4, 0)"/></>} ko={<><InlineMath math="(4, 0)"/>에서 예측한 range를 (heading, landmark)로 미분한 것</>}/>],
                ["[\\,-1 \\;\\; 0 \\;\\; \\tfrac14\\,]", t("derivative of the predicted bearing at the same point", "같은 점에서 예측한 bearing을 미분한 것")],
                ["16", <T en={<>information <InlineMath math="v^\top H v"/> in rad<sup>−2</sup> along a rotation of the whole scene</>} ko={<>장면 전체를 돌리는 방향의 information <InlineMath math="v^\top H v"/>. 단위는 rad<sup>−2</sup>다</>}/>],
            ]}/>
            <T
                en={<p>
                    A correction of 0.2 m creates the information of a compass with standard deviation{" "}
                    <InlineMath math="1/\sqrt{16} = 0.25"/> rad. With the Jacobian at <InlineMath math="(4, 0.2)"/> both
                    products are zero. Each marginalized observation can add such a term, and the terms add up over
                    the run.
                </p>}
                ko={<p>
                    추정값을 0.2 m 고친 것만으로 표준편차가 <InlineMath math="1/\sqrt{16} = 0.25"/> rad인 나침반만큼의 information이 생긴다. Jacobian을{" "}
                    <InlineMath math="(4, 0.2)"/>에서 계산하면 두 곱은 모두 0이다. marginalize한 관측마다 이런 항이 생길 수 있고, 주행하는 동안 계속 더해진다.
                </p>}
            />

            <h2>{t("First-Estimates Jacobians", "First-estimates Jacobian")}</h2>
            <T
                en={<p>
                    The remedy keeps one linearization point per variable. When a variable first enters a prior, its
                    estimate at that moment, <InlineMath math="x^0_k"/>, is stored, and from then on every Jacobian
                    with respect to that variable, or depending on it, is evaluated there. Huang, Mourikis &amp;
                    Roumeliotis (2009) proposed this for the EKF as the first-estimates Jacobian, and Dong-Si &amp;
                    Mourikis (2011) analyzed the linearization points of fixed-lag smoothing. The errors are still
                    evaluated at the current estimate:
                </p>}
                ko={<p>
                    해결책은 변수마다 linearization point를 하나만 두는 것이다. 변수가 처음 prior에 들어갈 때의 추정값 <InlineMath math="x^0_k"/>를 저장하고, 그
                    뒤로는 이 변수가 들어 있는 모든 Jacobian을 그 값에서 계산한다. Huang, Mourikis &amp; Roumeliotis(2009)가 EKF에 대해 first-estimates Jacobian이라는
                    이름으로 제안했고, Dong-Si &amp; Mourikis(2011)는 fixed-lag smoothing의 linearization point를 분석했다. error는 여전히 현재 추정값에서
                    계산한다.
                </p>}
            />
            <BlockMath math="\begin{aligned} &\Bigl(\tilde A^\top\tilde A + \sum_i J_i(x^0)^\top\Omega_i J_i(x^0)\Bigr)\,\delta \\ &\qquad = -\Bigl(\tilde A^\top\tilde e(\hat x) + \sum_i J_i(x^0)^\top\Omega_i\,e_i(\hat x)\Bigr) \end{aligned}"/>
            <Terms items={[
                ["x^0", <T en={<>new term: linearization point. For a variable in the prior, its stored first value, otherwise the current estimate</>} ko={<>새로 추가된 항. linearization point. prior에 있는 변수는 저장해 둔 첫 값, 나머지는 현재 추정값이다</>}/>],
                ["\\tilde e(\\hat x)", <T en={<>error <InlineMath math="\tilde e + \tilde A\,\delta_b"/> of the prior at the current estimate</>} ko={<>현재 추정값에서 prior의 error <InlineMath math="\tilde e + \tilde A\,\delta_b"/></>}/>],
                ["e_i(\\hat x),\\ \\Omega_i", t("error of a remaining factor at the current estimate and its information", "현재 추정값에서 나머지 factor의 error와 information")],
                ["\\delta", t("step of the Gauss-Newton iteration", "Gauss-Newton 반복의 스텝")],
            ]}/>
            <T
                en={<p>
                    Every term on the left now vanishes along <InlineMath math="N(x^0)"/>, so the window keeps a null
                    space of dimension three and no information about the global pose arises. The price is that the
                    Jacobians are evaluated at older and less accurate estimates. The iteration converges where{" "}
                    <InlineMath math="\sum J(x^0)^\top\Omega\,e(\hat x) = 0"/>, which is not exactly the minimum of
                    the cost, and a very poor first estimate can make the result worse. Direct Sparse Odometry (Engel
                    et al., 2018) uses this rule for a window of seven keyframes.
                </p>}
                ko={<p>
                    이제 좌변의 모든 항이 <InlineMath math="N(x^0)"/> 방향에서 0이다. 창의 null space는 3차원으로 유지되고 global pose에 대한 정보가 생기지 않는다. 대신
                    Jacobian을 덜 정확한 옛 추정값에서 계산한다. 반복은 <InlineMath math="\sum J(x^0)^\top\Omega\,e(\hat x) = 0"/>인 곳으로 수렴하는데, 이
                    점은 cost의 최솟값과 정확히 같지는 않다. 첫 추정값이 아주 나쁘면 결과가 오히려 나빠질 수 있다. Direct Sparse Odometry(Engel et al., 2018)는 keyframe
                    일곱 개의 창에 이 규칙을 쓴다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <p>
                        The methods were run on loop01_ring (59 steps, 4 landmarks) with 100 noise seeds and compared
                        with the solution that keeps all poses. The start heading is drawn with a known standard
                        deviation of 0.2 rad, as if it came from a compass, and nothing later in the run measures it.
                        The table shows the heading of the latest pose, averaged over all steps, for a window of 5
                        poses. NEES is the squared error divided by the claimed variance and should be 1.
                    </p>
                </>}
                ko={<>
                    <p>
                        loop01_ring(59스텝, landmark 4개)에서 노이즈 시드 100개로 실행하고, 모든 pose를 남긴 해와 비교했다. 시작 heading은 나침반으로 잰 것처럼 표준편차 0.2
                        rad으로 뽑았고, 이후의 어떤 측정으로도 시작 heading을 더 정확히 알 수 없다. 표는 창의 크기가 5일 때 가장 새 pose의 heading을 모든 스텝에서 평균한 결과다. NEES는
                        오차의 제곱을 추정한 variance로 나눈 값이며 1이어야 한다.
                    </p>
                </>}
            />
            <div className="overflow-x-auto">
                <table>
                    <thead><tr>
                        <th>{t("method", "방법")}</th><th>{t("actual RMS error (rad)", "실제 RMS 오차 (rad)")}</th>
                        <th>{t("claimed σ (rad)", "추정한 σ (rad)")}</th><th>NEES</th>
                    </tr></thead>
                    <tbody>
                        <tr><td>{t("oldest pose held fixed", "가장 오래된 pose 고정")}</td><td>0.204</td><td>0.047</td><td>39</td></tr>
                        <tr><td>{t("prior, relinearized", "prior, 다시 선형화")}</td><td>0.253</td><td>0.087</td><td>12</td></tr>
                        <tr><td>{t("prior, first estimates", "prior, 첫 추정값에서 선형화")}</td><td>0.205</td><td>0.205</td><td>1.0</td></tr>
                        <tr><td>{t("all poses kept", "모든 pose 유지")}</td><td>0.205</td><td>0.205</td><td>1.0</td></tr>
                    </tbody>
                </table>
            </div>
            <T
                en={<ul>
                    <li><strong>False information.</strong> With an almost unknown start heading (σ = 100 rad) the
                        relinearized window claimed a heading standard deviation of 0.072 rad after two poses had been
                        marginalized. With first estimates it stayed at 100 rad. The false information also makes the
                        estimate worse, as the first column of the table shows, because the solver resists
                        corrections of a heading it believes to know.</li>
                    <li><strong>When it does not matter.</strong> If the start heading is known to 0.01 rad, the heading
                        is already certain and the two methods with a prior are equally good. Both had a pose NEES of 3.0
                        for 3 degrees of freedom and a position RMSE of 0.22 m.</li>
                    <li><strong>Size of the window.</strong> In that second experiment the RMSE was between 0.222 and 0.224 m
                        for windows from 2 to 59 poses, because the prior keeps the information of the removed poses. Without
                        a prior it was 0.55 m for 2 poses, 0.39 m for 5 and 0.36 m for 20. A longer window is
                        useful when the first linearization is poor, and it is needed when measurements refer to older
                        poses.</li>
                    <li><strong>Cost.</strong> A window of <InlineMath math="w"/> poses that see{" "}
                        <InlineMath math="l"/> landmarks takes <InlineMath math="O(w\,l^2 + l^3)"/> per iteration, with
                        the poses eliminated first. The C++ implementation took 0.2 ms per step for 2 poses, 0.3 ms for
                        5 and 0.9 ms for 20. The cost does not depend on the length of the run, as long as landmarks
                        that are out of view are marginalized as well. The implementation here keeps all landmarks, since
                        the scenario has only four.</li>
                    <li><strong>Loop closures.</strong> A pose outside the window is no longer a variable, so a loop
                        closure to it cannot be added. Systems for large maps therefore combine a window for the
                        current pose with a separate pose graph (<PageLink slug="spa"/>).</li>
                    <li><strong>IMU.</strong> Between two poses of a window an IMU delivers many samples. The
                        page <PageLink slug="imu_preintegration"/> combines them into one residual.</li>
                </ul>}
                ko={<ul>
                    <li><strong>거짓 information.</strong> 시작 heading을 거의 모르게 두면(σ = 100 rad), 다시 선형화하는 방법은 pose 두 개를 marginalize한 뒤에 heading의
                        표준편차가 0.072 rad라고 추정했다. 첫 추정값에서 선형화하면 100 rad가 유지되었다. 표의 첫 열에서 보듯 이 거짓 information은 추정값도 나쁘게 만든다. solver가 이미 안다고
                        판단한 heading은 잘 고치려 하지 않기 때문이다.</li>
                    <li><strong>차이가 없는 경우.</strong> 시작 heading을 0.01 rad까지 알면 heading이 이미 확실하므로, prior를 쓰는 두 방법의 성능이 같다. 자유도가 3인 pose
                        NEES는 둘 다 3.0이고 위치 RMSE는 0.22 m였다.</li>
                    <li><strong>창의 크기.</strong> 위의 두 번째 실험에서 창에 pose를 2개만 두든 59개를 모두 두든 RMSE는 0.222 m와 0.224 m 사이였다. 없앤 pose의 정보가 prior에
                        남아 있기 때문이다. prior가 없으면 pose가 2개일 때 0.55 m, 5개일 때 0.39 m, 20개일 때 0.36 m였다. 큰 창은 처음 선형화가 부정확할 때 도움이 되고,
                        오래된 pose를 가리키는 측정이 있으면 꼭 필요하다.</li>
                    <li><strong>계산량.</strong> landmark <InlineMath math="l"/>개를 관측하는 pose <InlineMath math="w"/>개의 창은 pose를 먼저 소거할 때 반복마다{" "}
                        <InlineMath math="O(w\,l^2 + l^3)"/>이다. C++ 구현에서 스텝마다 걸린 시간은 pose가 2개일 때 0.2 ms, 5개일 때 0.3 ms, 20개일 때 0.9 ms였다. 시야를
                        벗어난 landmark도 marginalize하면 계산량은 주행 길이와 무관하다. 이 시나리오에는 landmark가 네 개뿐이라 여기서는 모두 남겨 둔다.</li>
                    <li><strong>Loop closure.</strong> 창 밖의 pose는 더 이상 변수가 아니므로 그 pose로 향하는 loop closure를 추가할 수 없다. 그래서 큰 지도를 다루는 시스템은 현재
                        pose를 구하는 창과 별도의 pose graph(<PageLink slug="spa"/>)를 함께 쓴다.</li>
                    <li><strong>IMU.</strong> 창 안의 두 pose 사이에는 IMU sample이 많이 들어온다. 이를 residual 하나로 묶는 방법은{" "}
                        <PageLink slug="imu_preintegration"/> 페이지에서 다룬다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state consists of the poses in the window, the landmarks, the factors among them including at
                    most one prior, and the stored linearization points.
                </p>}
                ko={<p>
                    창 안의 pose, landmark, 이들 사이의 factor, 저장해 둔 linearization point를 상태로 유지한다. factor 가운데 prior는 많아야 하나다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>The new pose starts at the prediction of the odometry, a new landmark at its first observation.</li>
                    <li>The previous prior contains the oldest pose, so it is among these rows. Every Jacobian is
                        evaluated at the stored point if the variable has one.</li>
                    <li>QR is applied to the rows directly. It also works if the rows do not determine all variables,
                        whereas a Cholesky factorization of the Schur complement would fail.</li>
                    <li>A point is stored only once. Leaving out this step gives the inconsistent method.</li>
                    <li>Gauss-Newton uses the current estimate in the errors. The linearization points change only for
                        variables that have never been in a prior.</li>
                    <li>The covariance of the latest pose is read from the factorization of the last system.</li>
                </ol>}
                ko={<ol>
                    <li>새 pose는 odometry로 예측한 값에서, 새 landmark는 처음 관측한 위치에서 시작한다.</li>
                    <li>직전의 prior에는 가장 오래된 pose가 들어 있으므로 이 행들에 포함된다. 저장된 점이 있는 변수의 Jacobian은 그 점에서 계산한다.</li>
                    <li>행에 바로 QR을 적용한다. 행만으로 모든 변수가 정해지지 않아도 계산할 수 있다. Schur complement를 Cholesky로 분해하는 방법은 이때 실패한다.</li>
                    <li>점은 한 번만 저장한다. 이 단계를 빼면 inconsistent한 방법이 된다.</li>
                    <li>Gauss-Newton에서 error는 현재 추정값으로 계산한다. prior에 들어간 적이 없는 변수만 linearization point가 바뀐다.</li>
                    <li>가장 새 pose의 covariance는 마지막 시스템을 분해한 결과에서 얻는다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The robot drives once around the block. The thick line is the window, and the violet lines join the
                    variables of the prior. The first chart compares the heading error with the claimed range of ±2σ. With
                    a start heading uncertain by 0.2 rad, relinearizing makes the range shrink although nothing has measured the
                    heading. The other two charts show the position error and the time per step for windows from 2 to
                    59 poses, averaged over this one run.
                </p>}
                ko={<p>
                    로봇이 블록을 한 바퀴 돈다. 굵은 선이 창 안의 pose이고, 보라색 선은 prior에 들어 있는 변수를 잇는다. 첫 그래프는 heading 오차와 추정한 ±2σ 범위를 비교한다. 시작
                    heading이 0.2 rad만큼 불확실할 때 다시 선형화하면, heading을 측정한 적이 없는데도 범위가 줄어든다. 나머지 두 그래프는 창의 크기를 pose 2개, 4개, 8개, 15개, 30개, 59개로 바꿀 때의
                    위치 오차와 스텝당 시간이며, 지금 보이는 한 번의 주행에서 평균한 값이다.
                </p>}
            />
            <SlidingWindowDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The module uses the factors and the solver of the core module. A stored linearization point is
                    applied by wrapping a factor so that its error and its Jacobians are evaluated at different
                    points. The tests compare the prior with the Schur complement, repeat the example of this page, and
                    check that the heading stays unknown.
                </p>}
                ko={<p>
                    core 모듈의 factor와 solver를 그대로 쓴다. 저장한 linearization point는 factor를 감싸서 error와 Jacobian을 서로 다른 점에서 계산하게 하는 방식으로
                    적용한다. 테스트에서는 prior를 Schur complement와 비교하고, 이 페이지의 예제를 다시 계산하며, 모르는 heading이 끝까지 모르는 채로 남는지 확인한다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [file("python/slam/graph_based/sliding_window.py", pyImpl)]},
                {label: "c++", lang: "cpp", files: [file("cpp/src/graph_based/sliding_window.cpp", cppImpl)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    G. Sibley, L. Matthies, G. Sukhatme,{" "}
                    <a href="https://doi.org/10.1002/rob.20360" target="_blank" rel="noopener noreferrer"><em>Sliding Window
                    Filter with Application to Planetary Landing</em></a>, Journal of Field Robotics 27(5):587–608, 2010
                    — marginalization of old poses in a window.
                </li>
                <li>
                    G. P. Huang, A. I. Mourikis, S. I. Roumeliotis,{" "}
                    <a href="https://doi.org/10.1007/978-3-642-00196-3_43" target="_blank" rel="noopener noreferrer"><em>A
                    First-Estimates Jacobian EKF for Improving SLAM Consistency</em></a>, Experimental Robotics (ISER
                    2008), Springer, 2009.
                </li>
                <li>
                    T.-C. Dong-Si, A. I. Mourikis,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2011.5980267" target="_blank" rel="noopener noreferrer"><em>Motion
                    Tracking with Fixed-Lag Smoothing: Algorithm and Consistency Analysis</em></a>, Proc. IEEE Int. Conf.
                    on Robotics and Automation (ICRA), 5655–5662, 2011 — effect of marginalization on consistency.
                </li>
                <li>
                    S. Leutenegger, S. Lynen, M. Bosse, R. Siegwart, P. Furgale,{" "}
                    <a href="https://doi.org/10.1177/0278364914554813" target="_blank" rel="noopener noreferrer"><em>Keyframe-Based
                    Visual–Inertial Odometry Using Nonlinear Optimization</em></a>, International Journal of Robotics
                    Research 34(3):314–334, 2015 — a window of keyframes with marginalization.
                </li>
                <li>
                    J. Engel, V. Koltun, D. Cremers,{" "}
                    <a href="https://doi.org/10.1109/TPAMI.2017.2658577" target="_blank" rel="noopener noreferrer"><em>Direct
                    Sparse Odometry</em></a>, IEEE Transactions on Pattern Analysis and Machine Intelligence
                    40(3):611–625, 2018 — first-estimates Jacobians in a window of keyframes.
                </li>
            </ol>
        </>
    )
}

export default SlidingWindowPage
