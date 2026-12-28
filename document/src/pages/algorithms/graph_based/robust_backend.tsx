import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import {SandboxScene} from "../../../components/panels/Sandbox";
import LoopWeights from "../../../components/panels/graph/LoopWeights";
import {inWorker} from "../../../libs/graphEngines";
import {ROBUST_METHODS} from "../../../libs/algorithms/robust-backend";
import {GridMap} from "../../../libs/grid";
import {ScenarioJson} from "../../../libs/trace/load";
import {ParamValue} from "../../../libs/trace/types";
import pyBackend from "../../../../../python/slam/graph_based/robust_backend.py?raw";
import pyLoss from "../../../../../python/slam/graph_based/robust_loss.py?raw";
import pyConsistency from "../../../../../python/slam/graph_based/pairwise_consistency.py?raw";
import cppBackend from "../../../../../cpp/src/graph_based/robust_backend.cpp?raw";
import cppLoss from "../../../../../cpp/src/graph_based/robust_loss.cpp?raw";
import cppConsistency from "../../../../../cpp/src/graph_based/pairwise_consistency.cpp?raw";

const PSEUDOCODE = `function RobustBackEnd(poses x, odometry edges, loop closures L, method):
    if method is PCM:                                 # 1
        for each pair (a, b) in L:
            consistent[a, b] = loop_error(a, b) <= gamma
        L = maximum clique of the graph "consistent"
    for k = 0, 1, 2, ...:
        for each loop closure l in L:                 # 2
            chi2_l = e_l(x)' Omega_l e_l(x)
            w_l = weight(chi2_l, k)
        H = sum over odometry of J' Omega J           # 3
            + sum over L of w_l J_l' Omega_l J_l
        b = same sums with e in place of the second J
        solve H d = -b;  x = x + d, wrap the headings
        if |d| < eps: return x, w                     # 4`

const runInWorker = inWorker("robust_backend")

// 잘못된 loop closure의 비율은 추정기가 아니라 시나리오의 값이므로 실행하기 전에 옮겨 적는다.
const runLive = (grid: GridMap, scenario: ScenarioJson, {p_false, ...params}: Record<string, ParamValue>) =>
    runInWorker(grid, scenario.loop_closures
        ? {...scenario, loop_closures: {...scenario.loop_closures, p_false: p_false as number}} : scenario, params)

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const RobustBackendPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A front end that searches for loop closures sometimes connects two different places that look
                    alike. Least squares trusts every edge, and a few such errors distort the entire trajectory. A robust back
                    end detects during the optimization which loop closures contradict the rest of the graph and
                    reduces their influence. This page derives the common methods, which differ in the loss function
                    they assign to a loop closure, and compares them on the same pose graphs.
                </p>}
                ko={<p>
                    loop closure를 찾는 front end는 서로 다른 두 장소가 비슷하게 보일 때 이 둘을 잘못 이을 수 있다. least squares는 모든 edge를 신뢰하므로 이런 오류
                    몇 개만으로도 trajectory 전체가 틀어진다. robust back end는 최적화하는 동안 나머지 그래프와 모순되는 loop closure를 가려내고 그 영향을 줄인다. 이 페이지에서는
                    널리 쓰이는 방법들을 유도하고 같은 pose graph에서 비교한다. 방법마다 loop closure에 주는 loss function이 다르다.
                </p>}
            />

            <h2>{t("Least Squares with a Wrong Loop Closure", "잘못된 loop closure가 있는 least squares")}</h2>
            <T
                en={<p>
                    <strong>Given</strong> are the odometry and a set <InlineMath math="L"/> of loop closures, an
                    unknown part of which is wrong. A wrong measurement does not follow the assumed Gaussian and is
                    called an <strong>outlier</strong>. The others are inliers. <strong>Sought</strong> is the
                    trajectory that would result from the inliers alone. The odometry is assumed to contain no
                    outliers. The cost of the page <PageLink slug="spa"/> is changed only in the terms of the loop
                    closures:
                </p>}
                ko={<p>
                    <strong>주어진 것</strong>은 odometry와 loop closure의 집합 <InlineMath math="L"/>이다. loop closure 가운데 일부가 잘못되어
                    있지만 어느 것인지는 모른다. 잘못된 측정은 가정한 Gaussian을 따르지 않으며 이를 <strong>outlier</strong>라고 한다. 나머지는 inlier다.{" "}
                    <strong>구하는 것</strong>은 inlier만 있었다면 나왔을 trajectory다. odometry에는 outlier가 없다고 가정한다.{" "}
                    <PageLink slug="spa"/> 페이지의 cost에서 loop closure의 항만 바꾼다.
                </p>}
            />
            <BlockMath math="F_\rho(x) = \sum_{t} e_t^\top\Omega_t\,e_t + \sum_{l \in L}\rho\bigl(\chi_l^2\bigr), \qquad \chi_l^2 = e_l(x)^\top\,\Omega_l\,e_l(x)"/>
            <Terms items={[
                ["e_t,\\ \\Omega_t", <T en={<>error and information matrix of the odometry edge that ends at step <InlineMath math="t"/></>} ko={<>스텝 <InlineMath math="t"/>에서 끝나는 odometry edge의 error와 information matrix</>}/>],
                ["\\chi_l^2", t("squared Mahalanobis error of loop closure l. For an inlier it is roughly chi-square distributed with 3 degrees of freedom", "loop closure l의 제곱 Mahalanobis 오차. inlier이면 대략 자유도 3인 chi-square 분포를 따른다")],
                ["\\rho", <T en={<>loss function. Least squares is the case <InlineMath math="\rho(\chi^2) = \chi^2"/></>} ko={<>loss function. <InlineMath math="\rho(\chi^2) = \chi^2"/>이면 least squares다</>}/>],
            ]}/>
            <T
                en={<p>
                    A small example shows the effect. A robot moves along a line. The poses are{" "}
                    <InlineMath math="x_0 = 0"/> (fixed), <InlineMath math="x_1"/> and <InlineMath math="x_2"/>, and the
                    two odometry edges measure 1 with variance 1. Three loop closures measure{" "}
                    <InlineMath math="x_2"/> directly, with standard deviation 0.5 and thus{" "}
                    <InlineMath math="\Omega = 4"/>. They read 2.1, 2.0 and 5.0, and the last one is wrong. Eliminating{" "}
                    <InlineMath math="x_1"/> leaves the odometry as one measurement of <InlineMath math="x_2"/> with
                    the value 2 and the variance 2. Hence
                </p>}
                ko={<p>
                    작은 예로 영향을 살펴보자. 로봇이 직선 위를 움직인다. pose는 <InlineMath math="x_0 = 0"/>(고정), <InlineMath math="x_1"/>,{" "}
                    <InlineMath math="x_2"/>이고, odometry edge 두 개는 모두 분산 1로 1을 측정했다. loop closure 세 개는{" "}
                    <InlineMath math="x_2"/>를 직접 측정한다. 표준편차가 0.5이므로 <InlineMath math="\Omega = 4"/>다. 값은 2.1, 2.0, 5.0이고 마지막 것이
                    잘못되었다. <InlineMath math="x_1"/>을 소거하면 odometry는 분산 2로 <InlineMath math="x_2"/>를 2라고 측정한 것과 같다. 따라서 다음을
                    얻는다.
                </p>}
            />
            <BlockMath math="x_2 = \frac{\tfrac12\cdot2 + 4\,(w_1\cdot2.1 + w_2\cdot2.0 + w_3\cdot5.0)}{\tfrac12 + 4\,(w_1 + w_2 + w_3)} \;\overset{w_l = 1}{=}\; \frac{37.4}{12.5} = 2.992"/>
            <Terms items={[
                ["w_l", t("weight of loop closure l, equal to 1 in least squares", "loop closure l의 weight. least squares에서는 1이다")],
                ["\\tfrac12,\\ 4", t("information of the odometry and of one loop closure", "odometry와 loop closure 하나의 information")],
                ["x_2", t("estimate of the last pose", "마지막 pose의 추정")],
            ]}/>
            <T
                en={<p>
                    Without the wrong measurement the result would be <InlineMath math="17.4/8.5 = 2.047"/>. The error
                    grows in proportion to the error of the measurement, without limit. All of the following methods
                    can be read as rules that set <InlineMath math="w_3"/> close to zero.
                </p>}
                ko={<p>
                    잘못된 측정이 없었다면 결과는 <InlineMath math="17.4/8.5 = 2.047"/>이다. 측정이 틀린 만큼 추정의 오차도 한없이 커진다. 아래의 방법은 모두{" "}
                    <InlineMath math="w_3"/>을 0에 가깝게 만드는 규칙으로 볼 수 있다.
                </p>}
            />

            <h2>{t("M-Estimators and Iteratively Reweighted Least Squares", "M-estimator와 iteratively reweighted least squares")}</h2>
            <T
                en={<p>
                    An <strong>M-estimator</strong> (Huber, 1964) replaces the square by a function that grows more
                    slowly. Two common choices are the Huber loss, which continues linearly in the error beyond a
                    threshold, and the Cauchy loss, which grows logarithmically:
                </p>}
                ko={<p>
                    <strong>M-estimator</strong>(Huber, 1964)는 제곱 대신 더 느리게 커지는 함수를 쓴다. Huber loss는 threshold를 넘으면 오차에 대해 선형으로
                    커지고, Cauchy loss는 로그로 커진다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \text{Huber:}\quad & \rho = \begin{cases} \chi^2 & \chi^2 \le k^2 \\ 2k\chi - k^2 & \text{otherwise} \end{cases} & w &= \min\Bigl(1, \frac{k}{\chi}\Bigr) \\[6pt] \text{Cauchy:}\quad & \rho = c^2\ln\Bigl(1 + \frac{\chi^2}{c^2}\Bigr) & w &= \frac{c^2}{c^2 + \chi^2} \end{aligned}"/>
            <Terms items={[
                ["\\chi", t("Mahalanobis error, the root of χ²", "Mahalanobis 오차. χ²의 제곱근이다")],
                ["k,\\ c", t("thresholds beyond which an error is considered large", "오차가 크다고 보는 threshold")],
                ["w", <T en={<>new term: weight <InlineMath math="d\rho/d\chi^2"/>, explained below</>} ko={<>새로 추가된 항. weight <InlineMath math="d\rho/d\chi^2"/>. 아래에서 설명한다</>}/>],
            ]}/>
            <T
                en={<p>
                    At a minimum the gradient of <InlineMath math="F_\rho"/> is zero. By the chain rule,
                </p>}
                ko={<p>
                    최솟값에서 <InlineMath math="F_\rho"/>의 gradient는 0이다. chain rule로 계산하면 다음과 같다.
                </p>}
            />
            <BlockMath math="\tfrac12\nabla F_\rho = \sum_t J_t^\top\Omega_t\,e_t + \sum_{l \in L} w_l\,J_l^\top\Omega_l\,e_l = 0, \qquad w_l = \rho'\bigl(\chi_l^2\bigr)"/>
            <Terms items={[
                ["J_t,\\ J_l", t("Jacobians of the odometry and loop closure errors", "odometry와 loop closure의 error의 Jacobian")],
                ["w_l", t("derivative of the loss at the current error", "현재 오차에서 loss의 미분")],
            ]}/>
            <T
                en={<p>
                    This is the condition of a <em>weighted</em> least-squares problem. The weights depend on the
                    solution, so they are computed at the current estimate and held fixed for the next step. This
                    procedure is <strong>iteratively reweighted least squares</strong> (IRLS). The Jacobians and the
                    solver of the pose graph remain unchanged.
                </p>}
                ko={<p>
                    이것은 <em>weight가 붙은</em> least-squares 문제의 조건과 같다. weight가 해에 따라 달라지므로, 현재 추정에서 계산한 값을 다음 스텝 동안 고정해서 쓴다.
                    이 방법을 <strong>iteratively reweighted least squares</strong>(IRLS)라고 한다. pose graph의 Jacobian과 solver는 그대로
                    쓴다.
                </p>}
            />
            <Proof title={t("Proposition (reweighting does not increase the robust cost)", "명제 (reweighting은 robust cost를 키우지 않는다)")}>
                <T
                    en={<p>
                        <strong>Claim.</strong> Let <InlineMath math="\rho"/> be concave as a function of{" "}
                        <InlineMath math="\chi^2"/>. If a step from <InlineMath math="x"/> to{" "}
                        <InlineMath math="y"/> does not increase the least-squares cost with the weights{" "}
                        <InlineMath math="w_l = \rho'(\chi_l^2(x))"/>, it does not increase{" "}
                        <InlineMath math="F_\rho"/> either.
                    </p>}
                    ko={<p>
                        <strong>주장.</strong> <InlineMath math="\rho"/>가 <InlineMath math="\chi^2"/>의 함수로서 concave라고 하자.{" "}
                        <InlineMath math="x"/>에서 <InlineMath math="y"/>로 가는 스텝이 weight가 <InlineMath math="w_l = \rho'(\chi_l^2(x))"/>인
                        least-squares cost를 키우지 않으면 <InlineMath math="F_\rho"/>도 키우지 않는다.
                    </p>}
                />
                <T
                    en={<p><strong>Proof.</strong> A concave function lies below its tangents. Therefore</p>}
                    ko={<p><strong>증명.</strong> concave 함수는 접선보다 위로 올라가지 않는다. 따라서 다음이 성립한다.</p>}
                />
                <BlockMath math="\begin{aligned} F_\rho(y) &\le \sum_t \chi_t^2(y) + \sum_l \Bigl[\rho\bigl(\chi_l^2(x)\bigr) + w_l\bigl(\chi_l^2(y) - \chi_l^2(x)\bigr)\Bigr] \\ &= F_\rho(x) + \bigl[F_w(y) - F_w(x)\bigr] \le F_\rho(x) \end{aligned}"/>
                <Terms items={[
                    ["F_w", <T en={<>weighted cost <InlineMath math="\sum_t \chi_t^2 + \sum_l w_l\chi_l^2"/> with the weights computed at <InlineMath math="x"/></>} ko={<><InlineMath math="x"/>에서 계산한 weight를 쓴 cost <InlineMath math="\sum_t \chi_t^2 + \sum_l w_l\chi_l^2"/></>}/>],
                    ["\\chi_t^2", t("squared Mahalanobis error of an odometry edge", "odometry edge의 제곱 Mahalanobis 오차")],
                    ["x,\\ y", t("estimates before and after the step", "스텝 전과 후의 추정")],
                ]}/>
                <T
                    en={<p>
                        The Huber and Cauchy losses are concave in <InlineMath math="\chi^2"/>, because their weights
                        never increase with the error. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        Huber loss와 Cauchy loss의 weight는 오차가 커질 때 증가하지 않으므로 두 loss는 <InlineMath math="\chi^2"/>에 대해 concave다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    The pull of a loop closure is proportional to <InlineMath math="w\chi"/>. For Huber it stays
                    constant at <InlineMath math="k"/> beyond the threshold, so an outlier always retains some
                    influence. For Cauchy it decreases towards zero as <InlineMath math="c^2/\chi"/>. In the example,
                    one measurement has one degree of freedom, and the threshold is set to the 99% quantile,{" "}
                    <InlineMath math="k^2 = c^2 = 6.635"/>. Starting from the odometry, the wrong loop closure has{" "}
                    <InlineMath math="\chi^2 = 4\cdot3^2 = 36"/>:
                </p>}
                ko={<p>
                    loop closure가 추정을 당기는 정도는 <InlineMath math="w\chi"/>에 비례한다. Huber에서는 threshold를 넘으면 이 값이{" "}
                    <InlineMath math="k"/>로 일정하므로 outlier의 영향이 항상 남는다. Cauchy에서는 <InlineMath math="c^2/\chi"/>에 따라 0으로 줄어든다. 예제에서
                    측정 하나의 자유도는 1이고, threshold는 99% 분위수로 정해 <InlineMath math="k^2 = c^2 = 6.635"/>로 둔다. odometry에서 시작하면 잘못된 loop
                    closure의 <InlineMath math="\chi^2"/>은 <InlineMath math="4\cdot3^2 = 36"/>이다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("iteration", "반복")}</th><th>Huber x₂</th><th>w₃</th><th>Cauchy x₂</th><th>w₃</th><th>DCS x₂</th><th>w₃</th>
                </tr></thead>
                <tbody>
                    <tr><td>0</td><td>2.000</td><td>0.429</td><td>2.000</td><td>0.156</td><td>2.000</td><td>0.097</td></tr>
                    <tr><td>1</td><td>2.543</td><td>0.524</td><td>2.249</td><td>0.180</td><td>2.176</td><td>0.119</td></tr>
                    <tr><td>2</td><td>2.631</td><td>0.544</td><td>2.283</td><td>0.183</td><td>2.203</td><td>0.122</td></tr>
                    <tr><td>∞</td><td>2.653</td><td>0.549</td><td>2.291</td><td>0.184</td><td>2.209</td><td>0.123</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    Row <InlineMath math="k"/> shows the estimate and the weight computed from it, which produces the
                    next row. The last columns belong to dynamic covariance scaling, derived below.
                </p>}
                ko={<p>
                    각 행은 그때의 추정과 거기서 계산한 weight이고, 이 weight로 다음 행의 추정을 얻는다. 마지막 두 열은 아래에서 유도할 dynamic covariance scaling의
                    결과다.
                </p>}
            />

            <h2>Switchable constraints</h2>
            <T
                en={<p>
                    Sünderhauf &amp; Protzel (2012) let the optimizer itself decide. Each loop closure receives a switch
                    variable <InlineMath math="s_l \in [0, 1]"/> that multiplies its error. A switch prior pulls{" "}
                    <InlineMath math="s_l"/> towards 1, so that turning off a loop closure has a price:
                </p>}
                ko={<p>
                    Sünderhauf &amp; Protzel(2012)은 이 판단을 최적화에 맡겼다. loop closure마다 error에 곱하는 switch variable{" "}
                    <InlineMath math="s_l \in [0, 1]"/>을 둔다. switch prior가 <InlineMath math="s_l"/>을 1 쪽으로 당기므로 loop closure를
                    끄려면 대가를 치러야 한다.
                </p>}
            />
            <BlockMath math="\min_{x,\,s}\ \sum_t e_t^\top\Omega_t\,e_t + \sum_{l \in L}\Bigl[s_l^2\,\chi_l^2(x) + \Phi\,(1 - s_l)^2\Bigr]"/>
            <Terms items={[
                ["s_l", t("new term: switch variable of loop closure l, optimized together with the poses", "새로 추가된 항. loop closure l의 switch variable. pose와 함께 최적화한다")],
                ["\\Phi", t("new term: information of the switch prior, the price of turning a loop closure off completely", "새로 추가된 항. switch prior의 information. loop closure를 완전히 끌 때 치르는 대가다")],
                ["\\chi_l^2,\\ e_t,\\ \\Omega_t", t("errors of the loop closures and of the odometry as above", "위와 같은 loop closure의 오차와 odometry의 error, information matrix")],
            ]}/>
            <T
                en={<p>
                    For fixed poses the best switch has a closed form. Setting the derivative{" "}
                    <InlineMath math="2s\chi^2 - 2\Phi(1 - s)"/> to zero gives
                </p>}
                ko={<p>
                    pose가 고정되어 있으면 가장 좋은 switch의 값을 closed form으로 구할 수 있다. 미분 <InlineMath math="2s\chi^2 - 2\Phi(1 - s)"/>를 0으로 두면
                    다음과 같다.
                </p>}
            />
            <BlockMath math="s^* = \frac{\Phi}{\Phi + \chi^2}, \qquad \min_s\bigl[s^2\chi^2 + \Phi(1 - s)^2\bigr] = \frac{\Phi\,\chi^2}{\Phi + \chi^2} < \Phi"/>
            <Terms items={[
                ["s^*", t("best switch value for the current error", "현재 오차에서 가장 좋은 switch의 값")],
                ["\\Phi", t("information of the switch prior", "switch prior의 information")],
                ["\\chi^2", t("squared Mahalanobis error of the loop closure", "loop closure의 제곱 Mahalanobis 오차")],
            ]}/>
            <T
                en={<p>
                    Switchable constraints thus minimize a robust loss, known as the Geman-McClure loss. Its derivative
                    is <InlineMath math="\Phi^2/(\Phi + \chi^2)^2 = (s^*)^2"/>, the factor by which the information of
                    the loop closure is multiplied. The loss is bounded, and an outlier costs at most{" "}
                    <InlineMath math="\Phi"/>. The additional variables make the system larger, but each touches only one
                    loop closure.
                </p>}
                ko={<p>
                    따라서 switchable constraints는 robust loss 하나를 최소화하는 것과 같다. 이 함수를 Geman-McClure loss라고 한다. 이를 미분하면{" "}
                    <InlineMath math="\Phi^2/(\Phi + \chi^2)^2 = (s^*)^2"/>이고, 이는 loop closure의 information에 곱하는 값과 같다. loss가 유한하므로
                    outlier 하나의 cost는 <InlineMath math="\Phi"/>를 넘지 않는다. 변수가 늘어나 연립방정식은 커지지만, 추가된 변수는 loop closure 하나에만
                    들어간다.
                </p>}
            />

            <h2>Dynamic covariance scaling</h2>
            <T
                en={<p>
                    Agarwal et al. (2013) removed the switch variables. At every minimum of the previous problem the
                    term of a loop closure is at most <InlineMath math="\Phi"/>. Dynamic covariance scaling (DCS)
                    therefore asks which values of <InlineMath math="s"/> satisfy this bound for the current error:
                </p>}
                ko={<p>
                    Agarwal et al.(2013)은 switch variable을 없앴다. 앞 문제의 최솟값에서 loop closure 하나의 항은 <InlineMath math="\Phi"/>를 넘지
                    않는다. 그래서 dynamic covariance scaling(DCS)은 현재 오차에서 이 조건을 만족하는 <InlineMath math="s"/>의 범위를 구한다.
                </p>}
            />
            <BlockMath math="\begin{aligned} s^2\chi^2 + \Phi(1 - s)^2 \le \Phi \quad &\Longleftrightarrow\quad s\,\bigl(s\,(\Phi + \chi^2) - 2\Phi\bigr) \le 0 \\ &\Longleftrightarrow\quad 0 \le s \le \frac{2\Phi}{\Phi + \chi^2} \end{aligned}"/>
            <Terms items={[
                ["s", t("scaling factor of the error of one loop closure", "loop closure 하나의 error에 곱하는 scaling factor")],
                ["\\Phi", t("free parameter, as in switchable constraints", "switchable constraints에서와 같은 free parameter")],
                ["\\chi^2", t("squared Mahalanobis error of the loop closure", "loop closure의 제곱 Mahalanobis 오차")],
            ]}/>
            <T
                en={<p>The largest admissible value, limited to 1, is used. The information matrix is scaled by its square:</p>}
                ko={<p>이 범위에서 가장 큰 값을 쓰되 1을 넘지 않게 한다. information matrix에는 그 제곱을 곱한다.</p>}
            />
            <BlockMath math="s = \min\Bigl(1,\ \frac{2\Phi}{\Phi + \chi^2}\Bigr), \qquad w = s^2"/>
            <Terms items={[
                ["w", t("weight of the loop closure in the next linear system", "다음 연립방정식에서 loop closure의 weight")],
                ["s", t("scaling factor. It is 1 as long as χ² ≤ Φ", "scaling factor. χ² ≤ Φ이면 1이다")],
                ["\\Phi,\\ \\chi^2", t("free parameter and current error", "free parameter와 현재 오차")],
            ]}/>
            <T
                en={<p>
                    Inliers keep their full weight, in contrast to switchable constraints, where every nonzero error
                    lowers the weight. Far beyond the threshold the weight of DCS is four times that of switchable
                    constraints. Read as an M-estimator, DCS has the loss whose derivative is{" "}
                    <InlineMath math="w"/>. It equals <InlineMath math="\chi^2"/> up to{" "}
                    <InlineMath math="\Phi"/> and{" "}
                    <InlineMath math="\Phi\,(3\chi^2 - \Phi)/(\Phi + \chi^2)"/> beyond, and it is bounded by{" "}
                    <InlineMath math="3\Phi"/>.
                </p>}
                ko={<p>
                    switchable constraints에서는 오차가 0이 아니면 항상 weight가 1보다 작지만, DCS에서는 inlier의 weight가 1로 유지된다. threshold보다 훨씬 큰
                    오차에서 DCS의 weight는 switchable constraints의 네 배다. DCS를 M-estimator로 보면 loss는 미분이 <InlineMath math="w"/>인 함수다.{" "}
                    <InlineMath math="\Phi"/>까지는 <InlineMath math="\chi^2"/>이고, 그 밖에서는{" "}
                    <InlineMath math="\Phi\,(3\chi^2 - \Phi)/(\Phi + \chi^2)"/>이며 <InlineMath math="3\Phi"/>를 넘지 않는다.
                </p>}
            />

            <h2>Max-mixture</h2>
            <T
                en={<p>
                    Olson &amp; Agarwal (2013) describe the possibility of an error in the measurement model itself. A
                    loop closure is distributed either as reported by the front end or according to a{" "}
                    <em>null hypothesis</em>, a Gaussian with the same mean and a very large covariance. The logarithm
                    of a sum of Gaussians is not quadratic. If the sum is replaced by the maximum, the
                    logarithm acts on a single Gaussian, and the problem remains a least-squares problem:
                </p>}
                ko={<p>
                    Olson &amp; Agarwal(2013)은 측정이 잘못될 가능성을 measurement model에 직접 넣었다. loop closure는 front end가 알려 준 분포를 따르거나{" "}
                    <em>null hypothesis</em>를 따른다. null hypothesis는 평균이 같고 covariance가 아주 큰 Gaussian이다. Gaussian의 합에 로그를 취하면
                    이차식이 되지 않는다. 합을 최댓값으로 바꾸면 로그가 Gaussian 하나에만 적용되므로 least-squares 문제가 그대로 유지된다.
                </p>}
            />
            <BlockMath math="\begin{gathered} p(z \mid x) \propto \max\Bigl\{(1 - \pi)\,\mathcal N\bigl(e;\,0,\,\Omega^{-1}\bigr),\ \pi\,\mathcal N\bigl(e;\,0,\,(\epsilon\,\Omega)^{-1}\bigr)\Bigr\} \\[6pt] w = \begin{cases} 1 & \chi^2 - 2\ln(1 - \pi) \le \epsilon\,\chi^2 - 2\ln\pi - 3\ln\epsilon \\ \epsilon & \text{otherwise} \end{cases} \end{gathered}"/>
            <Terms items={[
                ["\\pi", t("new term: weight of the null hypothesis in the mixture", "새로 추가된 항. mixture에서 null hypothesis의 weight")],
                ["\\epsilon", t("new term: factor by which the null hypothesis scales the information, much smaller than 1", "새로 추가된 항. null hypothesis에서 information에 곱하는 배율. 1보다 훨씬 작다")],
                ["e,\\ \\Omega", t("error and information matrix of the loop closure", "loop closure의 error와 information matrix")],
                ["3\\ln\\epsilon", t("logarithm of the determinant of the scaled 3×3 information, from the normalizer of the Gaussian", "Gaussian의 정규화 상수에서 나오는 항. 배율을 곱한 3×3 information의 determinant에 로그를 취한 것이다")],
                ["w", t("scaling of the information by the more likely component", "더 그럴듯한 성분이 information에 곱하는 값")],
            ]}/>
            <T
                en={<p>
                    The decision depends on a single threshold. Solving for <InlineMath math="\chi^2"/> gives{" "}
                    <InlineMath math="\bigl(2\ln\tfrac{1 - \pi}{\pi} - 3\ln\epsilon\bigr)/(1 - \epsilon)"/>, which is
                    52.7 for the values used here, <InlineMath math="\pi = 0.1"/> and{" "}
                    <InlineMath math="\epsilon = 10^{-7}"/>. The weight jumps at this value. The same formulation can
                    represent several alternative positions for one loop closure, which the other methods cannot.
                </p>}
                ko={<p>
                    판정은 threshold 하나로 정해진다. <InlineMath math="\chi^2"/>에 대해 풀면{" "}
                    <InlineMath math="\bigl(2\ln\tfrac{1 - \pi}{\pi} - 3\ln\epsilon\bigr)/(1 - \epsilon)"/>이고, 여기서 쓰는{" "}
                    <InlineMath math="\pi = 0.1"/>, <InlineMath math="\epsilon = 10^{-7}"/>에서는 52.7이다. weight는 이 값에서 불연속으로 바뀐다. 이
                    방법으로는 loop closure 하나에 여러 위치를 후보로 둘 수도 있다. 다른 방법으로는 표현할 수 없는 경우다.
                </p>}
            />

            <h2>Graduated non-convexity</h2>
            <T
                en={<p>
                    All methods so far compute the weights from the initial guess. If dead reckoning has drifted far,
                    correct loop closures also have large errors, and they are rejected first. Graduated
                    non-convexity (GNC, Yang et al., 2020) avoids this dependence. It is based on the duality of Black
                    &amp; Rangarajan (1996), by which a robust loss is the minimum over a weight and a penalty on that
                    weight:
                </p>}
                ko={<p>
                    지금까지의 방법은 모두 initial guess에서 weight를 계산한다. dead reckoning의 drift가 크면 올바른 loop closure의 오차도 커서 처음부터
                    배제된다. graduated non-convexity(GNC, Yang et al., 2020)는 initial guess에 대한 이런 의존을 줄인다. 바탕이 되는 것은 Black &amp;
                    Rangarajan(1996)의 duality다. robust loss를 weight와 그 weight에 대한 penalty의 최솟값으로 나타낸다.
                </p>}
            />
            <BlockMath math="\min_x \sum_l \rho\bigl(\chi_l^2(x)\bigr) = \min_{x,\ w_l \in [0,1]}\ \sum_l \Bigl[w_l\,\chi_l^2(x) + P(w_l)\Bigr]"/>
            <Terms items={[
                ["w_l", t("weight of loop closure l, now a variable", "loop closure l의 weight. 이제는 변수다")],
                ["P", t("new term: outlier process, the penalty for a weight below 1", "새로 추가된 항. outlier process. 1보다 작은 weight에 대한 penalty다")],
                ["\\rho", <T en={<>robust loss, <InlineMath math="\rho(\chi^2) = \min_w\,[w\chi^2 + P(w)]"/></>} ko={<>robust loss. <InlineMath math="\rho(\chi^2) = \min_w\,[w\chi^2 + P(w)]"/>이다</>}/>],
            ]}/>
            <T
                en={<p>
                    Two examples show the idea. Switchable constraints are of this form with{" "}
                    <InlineMath math="w = s^2"/> and <InlineMath math="P = \Phi(1 - \sqrt w)^2"/>. The{" "}
                    <strong>truncated least squares</strong> loss{" "}
                    <InlineMath math="\rho = \min(\chi^2, \bar c^2)"/> ignores every error above the threshold and
                    corresponds to <InlineMath math="P = (1 - w)\,\bar c^2"/>. This loss rejects outliers completely,
                    but it is hard to minimize, because an edge beyond the threshold has no gradient. GNC replaces it
                    by a surrogate with a control parameter <InlineMath math="\mu"/>:
                </p>}
                ko={<p>
                    예를 두 가지 들어 보자. switchable constraints는 <InlineMath math="w = s^2"/>,{" "}
                    <InlineMath math="P = \Phi(1 - \sqrt w)^2"/>인 경우다. <strong>truncated least squares</strong> loss{" "}
                    <InlineMath math="\rho = \min(\chi^2, \bar c^2)"/>는 threshold를 넘는 오차를 무시하며, 이때{" "}
                    <InlineMath math="P = (1 - w)\,\bar c^2"/>이다. 이 loss는 outlier를 완전히 배제하지만 최소화하기 어렵다. threshold를 넘은 edge에는
                    gradient가 없기 때문이다. GNC는 control parameter <InlineMath math="\mu"/>가 있는 surrogate로 이를 대신한다.
                </p>}
            />
            <BlockMath math="P_\mu(w) = \frac{\mu\,(1 - w)}{\mu + w}\,\bar c^2, \qquad w^* = \begin{cases} 1 & \chi^2 \le \frac{\mu}{\mu + 1}\,\bar c^2 \\[2pt] 0 & \chi^2 \ge \frac{\mu + 1}{\mu}\,\bar c^2 \\[2pt] \dfrac{\bar c}{\chi}\sqrt{\mu(\mu + 1)} - \mu & \text{otherwise} \end{cases}"/>
            <Terms items={[
                ["P_\\mu", t("new term: penalty of the surrogate", "새로 추가된 항. surrogate의 penalty")],
                ["\\mu", t("new term: control parameter. The surrogate is convex for μ → 0 and equals truncated least squares for μ → ∞", "새로 추가된 항. control parameter. μ → 0이면 surrogate가 convex이고 μ → ∞이면 truncated least squares와 같다")],
                ["w^*", t("minimizing weight for the current error", "현재 오차에서 최솟값을 주는 weight")],
                ["\\bar c^2", t("largest χ² that is accepted for an inlier", "inlier로 받아들이는 가장 큰 χ²")],
            ]}/>
            <Proof title={t("Derivation of the weight", "Weight의 유도")}>
                <T
                    en={<p>Differentiate <InlineMath math="w\chi^2 + P_\mu(w)"/> with respect to <InlineMath math="w"/>:</p>}
                    ko={<p><InlineMath math="w\chi^2 + P_\mu(w)"/>를 <InlineMath math="w"/>로 미분한다.</p>}
                />
                <BlockMath math="\begin{aligned} \chi^2 - \frac{\mu(\mu + 1)}{(\mu + w)^2}\,\bar c^2 = 0 \quad &\Longrightarrow\quad w = \frac{\bar c}{\chi}\sqrt{\mu(\mu + 1)} - \mu \\[4pt] w = 1 \iff \chi^2 = \frac{\mu}{\mu + 1}\,\bar c^2, \qquad & w = 0 \iff \chi^2 = \frac{\mu + 1}{\mu}\,\bar c^2 \end{aligned}"/>
                <Terms items={[
                    ["w", t("weight of one loop closure", "loop closure 하나의 weight")],
                    ["\\mu,\\ \\bar c^2", t("control parameter and threshold", "control parameter와 threshold")],
                    ["\\chi^2", t("squared Mahalanobis error of the loop closure", "loop closure의 제곱 Mahalanobis 오차")],
                ]}/>
                <T
                    en={<p>
                        The second derivative <InlineMath math="2\mu(\mu + 1)\,\bar c^2/(\mu + w)^3"/> is positive, so
                        the stationary point is the minimum, and outside the two limits the minimum over{" "}
                        <InlineMath math="[0, 1]"/> lies on the boundary. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        이차 미분 <InlineMath math="2\mu(\mu + 1)\,\bar c^2/(\mu + w)^3"/>이 양수이므로 이 점은 최솟값이다. 두 경계의 바깥에서는{" "}
                        <InlineMath math="[0, 1]"/>의 끝점에서 최솟값을 갖는다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The algorithm starts with the solution in which all weights are 1. Then{" "}
                        <InlineMath math="\mu_0 = \bar c^2/(2\chi_{\max}^2 - \bar c^2)"/>, where{" "}
                        <InlineMath math="\chi_{\max}^2"/> is the largest error of that solution. Weights and poses
                        are updated in turn, and <InlineMath math="\mu"/> is multiplied by 1.4 each time. The paper
                        solves the weighted problem completely for every <InlineMath math="\mu"/>. The implementation
                        here takes one Gauss-Newton step per value of <InlineMath math="\mu"/>.
                    </p>
                    <p>
                        In the example, the first solution is 2.992 with the errors{" "}
                        <InlineMath math="\chi^2 = 3.18,\ 3.94,\ 16.13"/>. With{" "}
                        <InlineMath math="\bar c^2 = 6.635"/> this gives{" "}
                        <InlineMath math="\mu_0 = 6.635/(2\cdot16.13 - 6.635) = 0.259"/> and the weights 0.565, 0.482 and
                        0.107, and the next estimate is 2.296. There the errors are 0.15, 0.35 and 29.3. With{" "}
                        <InlineMath math="\mu = 0.363"/> the weights are already 1, 1 and 0, and the result is 2.047,
                        the solution without the wrong loop closure.
                    </p>
                </>}
                ko={<>
                    <p>
                        먼저 weight를 모두 1로 두고 푼다. 그 해에서 가장 큰 오차를 <InlineMath math="\chi_{\max}^2"/>이라고 할 때{" "}
                        <InlineMath math="\mu_0 = \bar c^2/(2\chi_{\max}^2 - \bar c^2)"/>에서 시작한다. weight와 pose를 번갈아 갱신하고, 그때마다{" "}
                        <InlineMath math="\mu"/>에 1.4를 곱한다. 논문에서는 <InlineMath math="\mu"/>마다 weight가 붙은 문제를 끝까지 푼다. 여기의 구현은{" "}
                        <InlineMath math="\mu"/> 값 하나에 Gauss-Newton 스텝을 한 번만 쓴다.
                    </p>
                    <p>
                        예제에서 첫 해는 2.992이고 오차는 <InlineMath math="\chi^2 = 3.18,\ 3.94,\ 16.13"/>이다.{" "}
                        <InlineMath math="\bar c^2 = 6.635"/>이면 <InlineMath math="\mu_0 = 6.635/(2\cdot16.13 - 6.635) = 0.259"/>이고,
                        weight는 0.565, 0.482, 0.107, 다음 추정은 2.296이다. 이때 오차는 0.15, 0.35, 29.3이다.{" "}
                        <InlineMath math="\mu = 0.363"/>에서 weight는 벌써 1, 1, 0이 되고, 결과는 잘못된 loop closure가 없을 때의 해인 2.047이다.
                    </p>
                </>}
            />

            <h2>{t("Consistency Checks", "Consistency check")}</h2>
            <T
                en={<p>
                    A different approach selects the loop closures before the optimization. Two loop closures{" "}
                    <InlineMath math="a = (i, j)"/> and <InlineMath math="b = (k, l)"/>, together with the odometry
                    between their ends, form a cycle. If both are correct, the composition of the four relative poses
                    around the cycle is the identity up to noise. Pairwise consistent measurement set maximization
                    (PCM, Mangelson et al., 2018) tests this for every pair:
                </p>}
                ko={<p>
                    최적화하기 전에 loop closure를 고르는 방법도 있다. loop closure <InlineMath math="a = (i, j)"/>와{" "}
                    <InlineMath math="b = (k, l)"/>은 양 끝을 잇는 odometry와 함께 고리를 이룬다. 둘 다 올바르면 고리를 따라 네 relative pose를 합성한 결과가 노이즈를
                    빼고 identity가 된다. pairwise consistent measurement set maximization(PCM, Mangelson et al., 2018)은 모든 쌍에서 이를
                    검사한다.
                </p>}
            />
            <BlockMath math="\epsilon_{ab} = \ominus z_{ij} \oplus \hat x_{ik} \oplus z_{kl} \oplus \hat x_{lj}, \qquad \epsilon_{ab}^\top\,\Sigma_{ab}^{-1}\,\epsilon_{ab} \le \gamma"/>
            <Terms items={[
                ["z_{ij},\\ z_{kl}", t("the two loop closures", "두 loop closure")],
                ["\\hat x_{ik},\\ \\hat x_{lj}", t("relative poses composed from the odometry", "odometry를 합성한 relative pose")],
                ["\\oplus,\\ \\ominus", t("composition and inverse of poses", "pose의 합성과 역")],
                ["\\Sigma_{ab}", t("covariance of the cycle, propagated to first order from the four parts", "네 부분에서 1차 근사로 전파한 고리의 covariance")],
                ["\\gamma", t("threshold, a quantile of the chi-square distribution with 3 degrees of freedom", "threshold. 자유도 3인 chi-square 분포의 분위수다")],
            ]}/>
            <T
                en={<p>
                    The loop closures become nodes of a <em>consistency graph</em>, joined if the test succeeds. The
                    largest set in which all pairs are consistent is the maximum clique of this graph. Finding it is
                    NP-hard. For the sizes used here an exact branch and bound (Tomita &amp; Seki, 2003) is fast. The
                    selected loop closures enter ordinary least squares, and the others are discarded. The test does
                    not depend on an initial guess of the trajectory, but it assumes that the wrong loop closures do
                    not agree with each other.
                </p>}
                ko={<p>
                    loop closure를 노드로 두고 검사를 통과한 쌍을 이으면 <em>consistency graph</em>가 된다. 모든 쌍이 일관된 가장 큰 집합은 이 그래프의 maximum
                    clique다. maximum clique를 구하는 문제는 NP-hard다. 여기서 다루는 크기에서는 branch and bound(Tomita &amp; Seki, 2003)로 정확한
                    답을 빠르게 구할 수 있다. 고른 loop closure만 보통의 least squares에 넣고 나머지는 버린다. 이 검사는 trajectory의 initial guess에 의존하지
                    않지만, 잘못된 loop closure끼리는 서로 일관되지 않는다고 가정한다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <p>
                        The methods were compared on two simulated scenarios with 20 seeds each. In{" "}
                        <code>loop01_wrong_loops</code> the robot drives two laps, and wrong loop closures connect
                        random unrelated places. In <code>loop01_ambiguous_places</code> two opposite corridors look
                        the same, and all wrong loop closures agree on the same 180° rotation. All thresholds are
                        11.345, the 99% quantile for 3 degrees of freedom, except in the row marked otherwise. The
                        table gives the ATE in m as median / maximum, and its header the median number of wrong loop
                        closures. The <em>inliers only</em> row uses the true
                        labels and serves as reference.
                    </p>
                </>}
                ko={<>
                    <p>
                        시뮬레이션한 두 시나리오에서 seed 20개씩으로 방법을 비교했다. <code>loop01_wrong_loops</code>에서는 로봇이 두 바퀴를 돌고, 잘못된 loop closure는
                        서로 무관한 장소를 무작위로 잇는다. <code>loop01_ambiguous_places</code>에서는 마주 보는 두 통로가 똑같이 보이고, 잘못된 loop closure가 모두
                        같은 180° 회전을 가리킨다. 따로 표시한 행을 빼면 threshold는 모두 자유도 3의 99% 분위수인 11.345다. 표의 값은 ATE(m)의 중앙값 / 최댓값이고, 첫 행의 개수는 잘못된 loop closure 수의 중앙값이다.{" "}
                        <em>inlier만</em> 행은 정답을 써서 구한 기준값이다.
                    </p>
                </>}
            />
            <div className="overflow-x-auto">
                <table className="whitespace-nowrap [&_th]:whitespace-normal">
                    <thead><tr>
                        <th/>
                        <th>{t("random, 9 wrong", "무작위, 9개")}</th>
                        <th>{t("random, 50 wrong", "무작위, 50개")}</th>
                        <th>{t("random, 68.5 wrong", "무작위, 68.5개")}</th>
                        <th>{t("same rotation, 7 wrong", "같은 회전, 7개")}</th>
                    </tr></thead>
                    <tbody>
                        <tr><td>{t("inliers only", "inlier만")}</td><td>0.28 / 0.74</td><td>0.28 / 0.74</td><td>0.28 / 0.74</td><td>0.38 / 0.89</td></tr>
                        <tr><td>{t("no loop closures", "loop closure 없음")}</td><td>1.67 / 2.91</td><td>1.67 / 2.91</td><td>1.67 / 2.91</td><td>1.09 / 2.55</td></tr>
                        <tr><td>least squares</td><td>6.05 / 7.25</td><td>6.41 / 6.87</td><td>6.57 / 6.72</td><td>4.86 / 7.01</td></tr>
                        <tr><td>Huber</td><td>3.99 / 7.14</td><td>6.32 / 6.71</td><td>6.45 / 6.80</td><td>4.95 / 5.57</td></tr>
                        <tr><td>Cauchy</td><td>0.29 / 0.72</td><td>0.47 / 0.91</td><td>0.61 / 2.21</td><td>0.42 / 1.00</td></tr>
                        <tr><td>switchable</td><td>0.28 / 1.03</td><td>0.30 / 1.70</td><td>0.33 / 1.76</td><td>0.38 / 0.90</td></tr>
                        <tr><td>DCS</td><td>0.28 / 0.74</td><td>0.30 / 0.74</td><td>0.36 / 2.10</td><td>0.38 / 0.89</td></tr>
                        <tr><td>DCS, Φ = 1</td><td>1.59 / 2.93</td><td>1.59 / 2.93</td><td>1.59 / 2.93</td><td>1.06 / 2.55</td></tr>
                        <tr><td>max-mixture</td><td>1.64 / 2.95</td><td>1.64 / 2.95</td><td>1.64 / 2.95</td><td>1.09 / 2.55</td></tr>
                        <tr><td>GNC</td><td>0.28 / 1.13</td><td>0.28 / 1.13</td><td>0.28 / 1.13</td><td>0.38 / 0.89</td></tr>
                        <tr><td>PCM</td><td>0.28 / 1.31</td><td>0.29 / 1.31</td><td>0.28 / 1.31</td><td>0.49 / 5.70</td></tr>
                    </tbody>
                </table>
            </div>
            <T
                en={<ul>
                    <li><strong>Convex losses are not enough.</strong> The influence of an outlier under the Huber loss
                        is limited but does not vanish. With 9 outliers and 19 correct loop closures (medians) the
                        result is already worse than dead reckoning.</li>
                    <li><strong>Residual weight.</strong> The Cauchy weight decreases only as{" "}
                        <InlineMath math="1/\chi^2"/>. Many outliers together still displace the result, and the error
                        grows with their number.</li>
                    <li><strong>Dependence on the initial guess.</strong> With DCS and <InlineMath math="\Phi = 1"/>,
                        the value used in the experiments of the paper, and with max-mixture, the result is hardly better than dead reckoning. The
                        drift of the initial guess gives the correct loop closures large errors, their weights almost
                        vanish, and the trajectory is not corrected. Sünderhauf &amp; Protzel (2013) observed the
                        same behavior of max-mixture on a data set with large odometry errors. A larger{" "}
                        <InlineMath math="\Phi"/> solves the problem for DCS here. GNC starts from the solution with
                        all loop closures instead of from the odometry.</li>
                    <li><strong>Consistent outliers.</strong> PCM keeps the larger consistent set. In the second scenario
                        the median counts are 7.5 correct and 7 wrong loop closures. In the 7 runs in which
                        the wrong ones are in the majority, PCM selects them and ends between 4.9 m and 5.7 m. The methods based on weights also use the odometry as evidence
                        and handle this scenario.</li>
                    <li><strong>No guarantee.</strong> The robust costs have many local minima. In one of the
                        20 runs GNC ended at 1.13 m, where the inliers alone give 0.43 m.</li>
                    <li><strong>Choice of the threshold.</strong> If the covariance of a loop closure is correct, the
                        chi-square distribution determines the share of inliers beyond the threshold, 1% here. In
                        practice front ends often report covariances that are too small, and the threshold has to be
                        larger.</li>
                    <li><strong>Cost.</strong> The weights take constant time per loop closure and iteration. Robust
                        methods need more iterations than least squares on clean data. PCM tests all{" "}
                        <InlineMath math="|L|(|L| - 1)/2"/> pairs once.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Convex loss로는 부족하다.</strong> Huber loss에서는 outlier의 영향이 제한되지만 없어지지는 않는다. 올바른 loop closure 19개에
                        outlier 9개(중앙값)만 섞여도 결과가 dead reckoning보다 나빠진다.</li>
                    <li><strong>남아 있는 weight.</strong> Cauchy의 weight는 <InlineMath math="1/\chi^2"/>에 비례해서만 줄어든다. outlier가 많으면 그 영향이 모여
                        결과가 밀리고, 오차는 outlier의 수에 따라 커진다.</li>
                    <li><strong>Initial guess에 대한 의존.</strong> 논문의 실험에서 쓴 값인 <InlineMath math="\Phi = 1"/>의 DCS와 max-mixture는 dead
                        reckoning과 거의 차이가 없다. initial guess의 drift 때문에 올바른 loop closure의 오차도 크고, weight가 거의 0이 되어 trajectory가 바로잡히지
                        않는다. Sünderhauf &amp; Protzel(2013)도 odometry 오차가 큰 dataset에서 max-mixture가 똑같이 동작한다고 보고했다. 여기서 DCS는{" "}
                        <InlineMath math="\Phi"/>를 키우면 해결된다. GNC는 odometry가 아니라 모든 loop closure를 쓴 해에서 시작한다.</li>
                    <li><strong>서로 일관된 outlier.</strong> PCM은 더 큰 일관된 집합을 남긴다. 둘째 시나리오에서 loop closure 수의 중앙값은 올바른 것 7.5개, 잘못된 것
                        7개다. 잘못된 쪽이 더 많은 실행 7번에서는 모두 PCM이 그쪽을 골라 ATE가 4.9 m와 5.7 m 사이였다. weight를 쓰는 방법은 odometry도 증거로 쓰기 때문에 이
                        시나리오에서도 잘 동작한다.</li>
                    <li><strong>보장이 없다.</strong> robust cost에는 local minimum이 많다. inlier만 쓰면 0.43 m가 나오는 실행에서 GNC가 1.13 m에 머문
                        경우가 20번 가운데 한 번 있었다.</li>
                    <li><strong>Threshold의 선택.</strong> loop closure의 covariance가 맞으면 threshold를 넘는 inlier의 비율은 chi-square 분포로 정해지며
                        여기서는 1%다. 실제 front end는 covariance를 너무 작게 보고하는 일이 많아서 threshold를 더 크게 잡아야 한다.</li>
                    <li><strong>계산량.</strong> weight 계산에는 loop closure와 반복마다 일정한 시간이 든다. outlier가 없는 데이터의 least squares보다 반복이 더 많이
                        필요하다. PCM은 <InlineMath math="|L|(|L| - 1)/2"/>쌍을 한 번 검사한다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The graph and the solver are those of the page <PageLink slug="spa"/>. The methods differ only in
                    the function that maps the error of a loop closure to a weight. Switchable constraints are the
                    exception, because the switches are additional variables.
                </p>}
                ko={<p>
                    그래프와 solver는 <PageLink slug="spa"/> 페이지의 것과 같다. 방법마다 다른 것은 loop closure의 오차에서 weight를 계산하는 함수뿐이다. switchable
                    constraints만은 switch가 변수로 추가되므로 예외다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>PCM selects the loop closures once, before any optimization, and gives weight 0 to the others.</li>
                    <li>Compute the error of every loop closure at the current estimate and from it the weight. For GNC,
                        the first iteration uses weight 1 everywhere, and <InlineMath math="\mu"/> grows from the second
                        one on.</li>
                    <li>Build and solve the normal equations. Odometry edges always have weight 1, which keeps the graph
                        connected even if all loop closures are rejected. Gauss-Newton is used without damping, since
                        the weights and therefore the cost change in every iteration.</li>
                    <li>Stop when the step is small. The final weights are reported. A loop closure with a weight near
                        zero has been classified as an outlier.</li>
                </ol>}
                ko={<ol>
                    <li>PCM은 최적화하기 전에 loop closure를 한 번 고르고 나머지의 weight를 0으로 둔다.</li>
                    <li>현재 추정에서 loop closure마다 오차를 구하고 weight를 계산한다. GNC는 첫 반복에서 weight를 모두 1로 두고, 둘째 반복부터{" "}
                        <InlineMath math="\mu"/>를 키운다.</li>
                    <li>normal equation을 만들어 푼다. odometry edge의 weight는 항상 1이다. 그래서 loop closure가 모두 배제되어도 그래프가 끊어지지 않는다.
                        반복마다 weight와 함께 cost도 달라지므로 damping 없이 Gauss-Newton을 쓴다.</li>
                    <li>스텝이 작아지면 멈추고 마지막 weight를 함께 돌려준다. weight가 0에 가까운 loop closure는 outlier로 분류된 것이다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The simulator produces the correct and the wrong loop closures from the true trajectory. The
                        colors show the true labels, which the estimator does not receive: blue for correct, red for
                        wrong. A loop closure whose weight falls below 0.5 becomes thin. The diagram below the scene
                        shows the error and the weight of each loop closure at the end of the run. The value{" "}
                        <code>p_false</code> is the probability per step of a random wrong loop closure. Changing it
                        leaves the odometry and the correct loop closures unchanged.
                    </p>
                    <p>
                        With <code>quadratic</code>, 12 wrong loop closures raise the ATE from 0.603 m (dead reckoning)
                        to 6.30 m. <code>huber</code> gives 2.68 m, and <code>gnc</code> gives 0.287 m, the same as with
                        the 28 correct loop closures alone. The drift of this run is well below the median of the
                        table, so <code>max_mixture</code> succeeds here as well. With <code>dcs</code> and a threshold of 1, the correct loop
                        closures also lose their weight. In <code>loop01_ambiguous_places</code>, <code>pcm</code> keeps
                        exactly the 8 wrong loop closures, rejects the 5 correct ones and ends at 5.59 m.
                    </p>
                </>}
                ko={<>
                    <p>
                        시뮬레이터는 실제 trajectory에서 올바른 loop closure와 잘못된 loop closure를 만든다. 색은 추정기에 주지 않는 정답으로, 파란색이 올바른 것이고 빨간색이
                        잘못된 것이다. weight가 0.5보다 작아진 loop closure는 가늘어진다. 장면 아래의 그림은 실행이 끝났을 때 loop closure마다의 오차와 weight다.{" "}
                        <code>p_false</code>는 스텝마다 무작위로 잘못된 loop closure가 생길 확률이다. 이 값을 바꿔도 odometry와 올바른 loop closure는 그대로다.
                    </p>
                    <p>
                        <code>quadratic</code>에서는 잘못된 loop closure 12개 때문에 ATE가 0.603 m(dead reckoning)에서 6.30 m로 커진다.{" "}
                        <code>huber</code>는 2.68 m다. <code>gnc</code>는 0.287 m이며, 올바른 loop closure 28개만 썼을 때와 같다. 이 실행은 drift가 표의
                        중앙값보다 훨씬 작아서 <code>max_mixture</code>도 성공한다.{" "}
                        <code>dcs</code>에서 threshold를 1로 낮추면 올바른 loop closure의 weight도 작아진다. <code>loop01_ambiguous_places</code>에서{" "}
                        <code>pcm</code>은 잘못된 loop closure 8개만 남기고 올바른 것 5개를 버려 5.59 m가 된다.
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "loop01_wrong_loops"}, {name: "loop01_ambiguous_places", params: {p_false: 0}}]}
                run={runLive}
                walls={false}
                params={{
                    x0: 1.875, y0: 1.375, theta_deg: 90, sigma_xy: 0.05, sigma_theta: 0.035, loop_sigma_xy: 0.05,
                    loop_sigma_theta: 0.02, method: "gnc", threshold: 11.345, null_weight: 0.1, null_scale: 1e-7,
                    max_iterations: 100, step_tolerance: 1e-8, p_false: 0.1,
                }}
                chips={[
                    {key: "method", values: [...ROBUST_METHODS], spread: true},
                    {key: "p_false", values: [0, 0.1, 0.3, 0.5]},
                    {key: "threshold", values: [11.345, 100, 1]},
                ]}
                summary={(scene, params) => <LoopWeights scene={scene} params={params}/>}
                label={t("Eight methods on the same pose graph with wrong loop closures", "잘못된 loop closure가 섞인 같은 pose graph에서 여덟 가지 방법")}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    The first file builds the graph and selects the method. The second contains the weight functions, the
                    third the consistency check with the maximum clique.
                </p>}
                ko={<p>
                    첫 파일은 그래프를 만들고 방법을 고른다. 둘째 파일에는 weight 함수가, 셋째 파일에는 maximum clique를 쓰는 consistency check가 있다.
                </p>}
            />
            <CodeTabs tabs={[
                {
                    label: "python", lang: "python",
                    files: [
                        file("python/slam/graph_based/robust_backend.py", pyBackend),
                        file("python/slam/graph_based/robust_loss.py", pyLoss),
                        file("python/slam/graph_based/pairwise_consistency.py", pyConsistency),
                    ],
                },
                {
                    label: "c++", lang: "cpp",
                    files: [
                        file("cpp/src/graph_based/robust_backend.cpp", cppBackend),
                        file("cpp/src/graph_based/robust_loss.cpp", cppLoss),
                        file("cpp/src/graph_based/pairwise_consistency.cpp", cppConsistency),
                    ],
                },
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    N. Sünderhauf, P. Protzel,{" "}
                    <a href="https://doi.org/10.1109/IROS.2012.6385590" target="_blank" rel="noopener noreferrer"><em>Switchable
                    Constraints for Robust Pose Graph SLAM</em></a>, Proc. IEEE/RSJ Int. Conf. on Intelligent Robots and
                    Systems (IROS), 1879–1884, 2012.
                </li>
                <li>
                    P. Agarwal, G. D. Tipaldi, L. Spinello, C. Stachniss, W. Burgard,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2013.6630557" target="_blank" rel="noopener noreferrer"><em>Robust Map
                    Optimization Using Dynamic Covariance Scaling</em></a>, Proc. IEEE Int. Conf. on Robotics and
                    Automation (ICRA), 62–69, 2013.
                </li>
                <li>
                    E. Olson, P. Agarwal,{" "}
                    <a href="https://doi.org/10.1177/0278364913479413" target="_blank" rel="noopener noreferrer"><em>Inference on
                    Networks of Mixtures for Robust Robot Mapping</em></a>, International Journal of Robotics Research
                    32(7):826–840, 2013 — max-mixture.
                </li>
                <li>
                    H. Yang, P. Antonante, V. Tzoumas, L. Carlone,{" "}
                    <a href="https://doi.org/10.1109/LRA.2020.2965893" target="_blank" rel="noopener noreferrer"><em>Graduated
                    Non-Convexity for Robust Spatial Perception: From Non-Minimal Solvers to Global Outlier
                    Rejection</em></a>, IEEE Robotics and Automation Letters 5(2):1127–1134, 2020.
                </li>
                <li>
                    M. J. Black, A. Rangarajan,{" "}
                    <a href="https://doi.org/10.1007/BF00131148" target="_blank" rel="noopener noreferrer"><em>On the Unification
                    of Line Processes, Outlier Rejection, and Robust Statistics with Applications in Early
                    Vision</em></a>, International Journal of Computer Vision 19(1):57–91, 1996.
                </li>
                <li>
                    J. G. Mangelson, D. Dominic, R. M. Eustice, R. Vasudevan,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2018.8460217" target="_blank" rel="noopener noreferrer"><em>Pairwise
                    Consistent Measurement Set Maximization for Robust Multi-Robot Map Merging</em></a>, Proc. IEEE Int.
                    Conf. on Robotics and Automation (ICRA), 2916–2923, 2018.
                </li>
                <li>
                    N. Sünderhauf, P. Protzel,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2013.6631320" target="_blank" rel="noopener noreferrer"><em>Switchable
                    Constraints vs. Max-Mixture Models vs. RRR — A Comparison of Three Approaches to Robust Pose Graph
                    SLAM</em></a>, Proc. IEEE Int. Conf. on Robotics and Automation (ICRA), 5198–5203, 2013.
                </li>
                <li>
                    P. J. Huber,{" "}
                    <a href="https://doi.org/10.1214/aoms/1177703732" target="_blank" rel="noopener noreferrer"><em>Robust
                    Estimation of a Location Parameter</em></a>, Annals of Mathematical Statistics 35(1):73–101, 1964 —
                    M-estimators.
                </li>
                <li>
                    E. Tomita, T. Seki,{" "}
                    <a href="https://doi.org/10.1007/3-540-45066-1_22" target="_blank" rel="noopener noreferrer"><em>An Efficient
                    Branch-and-Bound Algorithm for Finding a Maximum Clique</em></a>, Lecture Notes in Computer Science
                    2731, 278–289, 2003.
                </li>
            </ol>
        </>
    )
}

export default RobustBackendPage
