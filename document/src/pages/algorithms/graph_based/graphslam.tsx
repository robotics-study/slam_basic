import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import CanvasFigure from "../../../components/CanvasFigure";
import PageLink from "../../../components/PageLink";
import {SandboxScene} from "../../../components/panels/Sandbox";
import FactorGraphDemo from "../../../components/panels/graph/FactorGraphDemo";
import {inWorker} from "../../../libs/graphEngines";
import pyImpl from "../../../../../python/slam/graph_based/graphslam.py?raw";
import pyFactors from "../../../../../python/slam/core/factors.py?raw";
import cppImpl from "../../../../../cpp/src/graph_based/graphslam.cpp?raw";
import cppFactors from "../../../../../cpp/src/core/factors.cpp?raw";

const PSEUDOCODE = `function GraphSLAM(x_0, odometry u_1..u_T, observations (t, j, r, b)):
    factors = {prior(x_0)}                            # 1
    for t = 1..T:
        x_t = x_{t-1} (+) u_t
        factors += odometry(x_{t-1}, x_t, u_t)
    for each observation (t, j, r, b):                # 2
        if landmark j is new:
            m_j = position seen from x_t at range r, bearing b
        factors += landmark(x_t, m_j, r, b)
    repeat:
        H, b = sum of J' Omega J and J' Omega e over all factors
        for each landmark j:                          # 3
            H_xx -= H_xj inv(H_jj) H_jx
            b_x  -= H_xj inv(H_jj) b_j
        solve H_xx d_x = -b_x                         # 4
        for each landmark j:                          # 5
            d_j = -inv(H_jj) (b_j + H_jx d_x)
        x = x + d_x, wrap the headings;  m = m + d_m
    until |d| < eps
    return x, m, blocks of inv(H)                     # 6`

const runLive = inWorker("graphslam")

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const GraphSlamPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The SLAM posterior over the whole trajectory and the map is a product of simple terms, each of
                    which depends on one or two variables. A factor graph represents this structure. GraphSLAM (Thrun
                    &amp; Montemerlo, 2006) maximizes the posterior by least squares and eliminates the landmarks to
                    obtain a problem that contains only poses. This page derives the factorization, the information
                    matrix that it produces, and the elimination.
                </p>}
                ko={<p>
                    trajectory 전체와 지도에 대한 SLAM의 posterior는 변수 한두 개에만 의존하는 간단한 항들의 곱이다. 이 구조를 나타낸 것이 factor graph다.
                    GraphSLAM(Thrun &amp; Montemerlo, 2006)은 least squares로 posterior를 최대화하며, landmark를 소거해 pose만 남은 문제로 바꾼다. 이
                    페이지에서는 posterior를 factor의 곱으로 나타내고, 거기서 나오는 information matrix와 landmark 소거를 유도한다.
                </p>}
            />

            <h2>{t("The Full Posterior as a Product of Factors", "Factor의 곱으로 나타낸 full posterior")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Given</strong> are a prior on the first pose, the odometry{" "}
                        <InlineMath math="u_{1:T}"/> and observations of point landmarks. Each observation{" "}
                        <InlineMath math="z_k"/> is a range and a bearing taken at a known step{" "}
                        <InlineMath math="t_k"/>, and the landmark <InlineMath math="c_k"/> it belongs to is known.{" "}
                        <strong>Sought</strong> are all poses <InlineMath math="x_{0:T}"/> and all landmark positions{" "}
                        <InlineMath math="m"/>. Two assumptions are made. A pose depends on the past only through the
                        previous pose and the odometry, and an observation depends only on the pose at which it was
                        taken and on the observed landmark. Then
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주어진 것</strong>은 첫 pose의 prior, odometry <InlineMath math="u_{1:T}"/>, 점 landmark의 관측이다. 관측{" "}
                        <InlineMath math="z_k"/>는 스텝 <InlineMath math="t_k"/>에서 잰 range와 bearing이며, 어느 landmark{" "}
                        <InlineMath math="c_k"/>를 본 것인지 안다. <strong>구하는 것</strong>은 모든 pose <InlineMath math="x_{0:T}"/>와 모든
                        landmark의 위치 <InlineMath math="m"/>이다. 두 가지를 가정한다. pose는 직전 pose와 odometry를 통해서만 과거에 의존한다. 관측은 그때의 pose와
                        관측한 landmark에만 의존한다. 그러면 다음이 성립한다.
                    </p>
                </>}
            />
            <BlockMath math="p(x_{0:T}, m \mid z, u) \;\propto\; p(x_0)\,\prod_{t=1}^{T} p(x_t \mid x_{t-1}, u_t)\,\prod_{k} p(z_k \mid x_{t_k}, m_{c_k})"/>
            <Terms items={[
                ["x_{0:T}", t("poses of all steps", "모든 스텝의 pose")],
                ["m", t("positions of all landmarks", "모든 landmark의 위치")],
                ["u_t", <T en={<>odometry from step <InlineMath math="t-1"/> to step <InlineMath math="t"/></>} ko={<>스텝 <InlineMath math="t-1"/>에서 <InlineMath math="t"/>까지의 odometry</>}/>],
                ["z_k,\\ t_k,\\ c_k", <T en={<>the <InlineMath math="k"/>-th observation, its step and the index of the observed landmark</>} ko={<><InlineMath math="k"/>번째 관측과 그 스텝, 관측한 landmark의 번호</>}/>],
                ["p(x_0)", t("prior on the first pose", "첫 pose의 prior")],
            ]}/>
            <Proof title={t("Derivation of the factorization", "Factor로 나누는 과정의 유도")}>
                <T
                    en={<p>
                        Bayes' theorem separates the observations from the trajectory. The prior of the map is assumed
                        to be uniform and independent of the odometry:
                    </p>}
                    ko={<p>
                        Bayes 정리로 관측과 trajectory를 나눈다. 지도의 prior는 uniform이고 odometry와 독립이라고 가정한다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} p(x_{0:T}, m \mid z, u) &\propto p(z \mid x_{0:T}, m, u)\; p(x_{0:T}, m \mid u) \\ &\propto \prod_k p(z_k \mid x_{t_k}, m_{c_k})\; p(x_{0:T} \mid u) \end{aligned}"/>
                <Terms items={[
                    ["z,\\ u", t("all observations and all odometry measurements", "모든 관측과 모든 odometry")],
                    ["x_{t_k},\\ m_{c_k}", t("pose and landmark of the k-th observation", "k번째 관측의 pose와 landmark")],
                ]}/>
                <T
                    en={<p>
                        The second line uses the assumption on the observations. The chain rule and the assumption on
                        the motion give the remaining factor. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        둘째 줄에서는 관측에 대한 가정을 썼다. 나머지 항은 chain rule과 motion에 대한 가정에서 나온다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
                <BlockMath math="p(x_{0:T} \mid u) = p(x_0) \prod_{t=1}^{T} p(x_t \mid x_{0:t-1}, u) = p(x_0) \prod_{t=1}^{T} p(x_t \mid x_{t-1}, u_t)"/>
                <Terms items={[
                    ["x_{0:t-1}", t("all poses before step t", "스텝 t보다 앞선 모든 pose")],
                    ["u_t", t("odometry of step t", "스텝 t의 odometry")],
                ]}/>
            </Proof>
            <T
                en={<p>
                    A <strong>factor graph</strong> (Kschischang et al., 2001) draws such a product as a bipartite
                    graph. One kind of node stands for the variables, the other for the factors, and an edge joins a
                    factor to every variable it depends on. A further measurement, such as a loop closure or a GPS
                    position, is one more factor in the product. The pose graph of the page <PageLink slug="spa"/> is
                    the special case in which all variables are poses and every factor joins two of them.
                </p>}
                ko={<p>
                    <strong>factor graph</strong>(Kschischang et al., 2001)는 이런 곱을 bipartite graph로 그린다. 한 종류의 노드는 변수, 다른 종류의
                    노드는 factor이고, factor는 자신이 의존하는 모든 변수와 edge로 이어진다. loop closure나 GPS 위치처럼 측정이 늘어나면 곱에 factor 하나가
                    추가된다. <PageLink slug="spa"/> 페이지의 pose graph는 변수가 모두 pose이고 factor마다 pose 두 개를 잇는 특수한 경우다.
                </p>}
            />

            <h2>{t("The Factors and Their Jacobians", "Factor와 Jacobian")}</h2>
            <T
                en={<p>
                    With Gaussian errors, every factor has the form{" "}
                    <InlineMath math="\exp(-\tfrac12 e^\top\Omega\,e)"/>. The negative logarithm of the posterior is,
                    up to a constant, half of the sum of <InlineMath math="e^\top\Omega\,e"/> over all factors, and
                    maximizing the posterior is a least-squares problem (see{" "}
                    <PageLink slug="nonlinear_least_squares"/>). The errors of the four factors used here are
                </p>}
                ko={<p>
                    오차가 Gaussian이면 모든 factor는 <InlineMath math="\exp(-\tfrac12 e^\top\Omega\,e)"/> 꼴이다. posterior에 음의 로그를 취하면 상수를
                    빼고 모든 factor의 <InlineMath math="e^\top\Omega\,e"/>를 더한 값의 절반이 되므로, posterior를 최대화하는 일은 least-squares 문제가
                    된다(<PageLink slug="nonlinear_least_squares"/> 참고). 여기서 쓰는 네 factor의 error는 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \text{prior:}\quad & e = \bar x_0 - x_0 \\[2pt] \text{odometry, loop closure:}\quad & e = z_{ij} - \begin{bmatrix} R_i^\top(t_j - t_i) \\ \theta_j - \theta_i \end{bmatrix} \\[2pt] \text{landmark:}\quad & e = \begin{bmatrix} r \\ \beta \end{bmatrix} - \begin{bmatrix} \sqrt{dx^2 + dy^2} \\ \operatorname{atan2}(dy, dx) - \theta \end{bmatrix} \end{aligned}"/>
            <Terms items={[
                ["\\bar x_0", t("mean of the prior", "prior의 평균")],
                ["z_{ij}", <T en={<>measured pose of step <InlineMath math="j"/> in the frame of step <InlineMath math="i"/></>} ko={<>스텝 <InlineMath math="i"/>의 frame에서 측정한 스텝 <InlineMath math="j"/>의 pose</>}/>],
                ["R_i,\\ t_i,\\ \\theta_i", <T en={<>rotation matrix, position and heading of pose <InlineMath math="i"/></>} ko={<>pose <InlineMath math="i"/>의 rotation matrix, 위치, heading</>}/>],
                ["r,\\ \\beta", t("measured range and bearing", "측정한 range와 bearing")],
                ["dx,\\ dy", t("landmark position minus robot position in the world frame", "world frame에서 landmark의 위치에서 로봇의 위치를 뺀 값")],
                ["\\theta", t("heading of the robot at the observation", "관측할 때 로봇의 heading")],
            ]}/>
            <T
                en={<p>
                    All angular components are wrapped. The Jacobian of the prior is{" "}
                    <InlineMath math="-I"/>, and those of the relative poses are derived on the page{" "}
                    <PageLink slug="spa"/>. For the landmark factor, the derivatives of the range are the direction
                    cosines, and those of the bearing follow from{" "}
                    <InlineMath math="d\operatorname{atan2}(dy, dx) = (dx\,d(dy) - dy\,d(dx))/\hat r^2"/>:
                </p>}
                ko={<p>
                    각도 성분은 모두 wrap한다. prior의 Jacobian은 <InlineMath math="-I"/>이고, relative pose의 Jacobian은{" "}
                    <PageLink slug="spa"/> 페이지에서 유도했다. landmark factor에서 range의 미분은 방향 코사인이고, bearing의 미분은{" "}
                    <InlineMath math="d\operatorname{atan2}(dy, dx) = (dx\,d(dy) - dy\,d(dx))/\hat r^2"/>에서 나온다.
                </p>}
            />
            <BlockMath math="\frac{\partial e}{\partial x} = \begin{bmatrix} dx/\hat r & dy/\hat r & 0 \\ -dy/\hat r^2 & dx/\hat r^2 & 1 \end{bmatrix}, \qquad \frac{\partial e}{\partial m} = \begin{bmatrix} -dx/\hat r & -dy/\hat r \\ dy/\hat r^2 & -dx/\hat r^2 \end{bmatrix}"/>
            <Terms items={[
                ["\\partial e/\\partial x", t("new term: Jacobian with respect to the pose (x, y, θ)", "새로 추가된 항. pose (x, y, θ)로 미분한 Jacobian")],
                ["\\partial e/\\partial m", t("new term: Jacobian with respect to the landmark position", "새로 추가된 항. landmark의 위치로 미분한 Jacobian")],
                ["\\hat r", <T en={<>predicted range <InlineMath math="\sqrt{dx^2 + dy^2}"/></>} ko={<>예측한 range <InlineMath math="\sqrt{dx^2 + dy^2}"/></>}/>],
                ["dx,\\ dy", t("landmark position minus robot position", "landmark의 위치에서 로봇의 위치를 뺀 값")],
            ]}/>

            <h2>{t("The Information Matrix", "Information matrix")}</h2>
            <T
                en={<p>
                    The normal equations sum <InlineMath math="J^\top\Omega J"/> over all factors. A factor adds only
                    to the blocks of its own variables. With the poses first and the landmarks last, the matrix has
                    the form
                </p>}
                ko={<p>
                    normal equation은 모든 factor의 <InlineMath math="J^\top\Omega J"/>를 더한 것이다. factor는 자신의 변수에 해당하는 블록에만 값을
                    더한다. pose를 앞에, landmark를 뒤에 두면 행렬은 다음과 같은 꼴이 된다.
                </p>}
            />
            <BlockMath math="\begin{bmatrix} H_{xx} & H_{xm} \\ H_{mx} & H_{mm} \end{bmatrix} \begin{bmatrix} \Delta_x \\ \Delta_m \end{bmatrix} = -\begin{bmatrix} b_x \\ b_m \end{bmatrix}"/>
            <Terms items={[
                ["\\Delta_x,\\ \\Delta_m", t("corrections of all poses and of all landmarks", "모든 pose와 모든 landmark의 보정량")],
                ["H_{xx}", t("pose block. It is block tridiagonal if there are only odometry factors, and each loop closure adds one pair of blocks", "pose 부분. odometry factor만 있으면 block tridiagonal이고, loop closure마다 블록이 한 쌍 추가된다")],
                ["H_{xm}", t("one nonzero 3×2 block for each pair of a pose and a landmark observed from it", "pose와 그 pose에서 관측한 landmark의 쌍마다 0이 아닌 3×2 블록이 하나 있다")],
                ["H_{mm}", t("landmark block. It is block diagonal because no factor contains two landmarks", "landmark 부분. landmark 두 개가 들어 있는 factor가 없으므로 block diagonal이다")],
                ["b_x,\\ b_m", t("corresponding parts of the right-hand side", "우변에서 각각에 해당하는 부분")],
            ]}/>
            <T
                en={<p>
                    A zero block has a probabilistic meaning. In a Gaussian, <InlineMath math="H_{ij} = 0"/> holds
                    exactly if the variables <InlineMath math="i"/> and <InlineMath math="j"/> are independent{" "}
                    <em>given all other variables</em>. Conditioning on the others leaves the block matrix of{" "}
                    <InlineMath math="H_{ii}, H_{ij}, H_{jj}"/> as the information matrix of the pair, and its inverse
                    is block diagonal exactly if <InlineMath math="H_{ij}"/> is zero. Two landmarks are independent if
                    the whole trajectory is given. Their covariance block in <InlineMath math="H^{-1}"/> is nevertheless
                    not zero, because the uncertain trajectory correlates them. This is why the covariance of{" "}
                    <PageLink slug="ekf_slam"/> is dense while the information matrix here is sparse.
                </p>}
                ko={<p>
                    0인 블록에는 확률적인 의미가 있다. Gaussian에서 <InlineMath math="H_{ij} = 0"/>은 <em>나머지 변수가 모두 주어졌을 때</em> 변수{" "}
                    <InlineMath math="i"/>와 <InlineMath math="j"/>가 독립이라는 것과 같다. 나머지를 조건으로 두면{" "}
                    <InlineMath math="H_{ii}, H_{ij}, H_{jj}"/>로 이루어진 행렬이 두 변수의 information matrix가 되고, 그 역행렬은{" "}
                    <InlineMath math="H_{ij}"/>가 0일 때만 block diagonal이기 때문이다. trajectory 전체가 주어지면 두 landmark는 독립이다. 그래도{" "}
                    <InlineMath math="H^{-1}"/>에서 두 landmark의 covariance 블록은 0이 아니다. 불확실한 trajectory 때문에 서로 상관되기 때문이다.{" "}
                    <PageLink slug="ekf_slam"/>의 covariance는 dense하지만 여기의 information matrix는 sparse한 이유가 여기에 있다.
                </p>}
            />

            <h2>{t("Eliminating the Landmarks", "Landmark 소거")}</h2>
            <T
                en={<p>
                    The second row of the system gives{" "}
                    <InlineMath math="\Delta_m = -H_{mm}^{-1}(b_m + H_{mx}\Delta_x)"/>. Inserting it in the first row
                    removes the landmarks:
                </p>}
                ko={<p>
                    둘째 행에서 <InlineMath math="\Delta_m = -H_{mm}^{-1}(b_m + H_{mx}\Delta_x)"/>를 얻는다. 이를 첫 행에 대입하면 landmark가
                    없어진다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \Bigl(H_{xx} - \sum_j H_{xj}H_{jj}^{-1}H_{jx}\Bigr)\,\Delta_x = -\Bigl(b_x - \sum_j H_{xj}H_{jj}^{-1}b_j\Bigr), \\[4pt] \Delta_j = -H_{jj}^{-1}\,(b_j + H_{jx}\,\Delta_x) \end{gathered}"/>
            <Terms items={[
                ["j", t("index of a landmark", "landmark의 번호")],
                ["H_{jj}", <T en={<><InlineMath math="2\times2"/> diagonal block of landmark <InlineMath math="j"/> in <InlineMath math="H_{mm}"/></>} ko={<><InlineMath math="H_{mm}"/>에서 landmark <InlineMath math="j"/>의 <InlineMath math="2\times2"/> diagonal 블록</>}/>],
                ["H_{xj}", <T en={<>column of <InlineMath math="H_{xm}"/> for landmark <InlineMath math="j"/>, and <InlineMath math="H_{jx} = H_{xj}^\top"/></>} ko={<><InlineMath math="H_{xm}"/>에서 landmark <InlineMath math="j"/>에 해당하는 열. <InlineMath math="H_{jx} = H_{xj}^\top"/>이다</>}/>],
                ["H_{xx} - \\sum_j H_{xj}H_{jj}^{-1}H_{jx}", t("new term: Schur complement of the landmark block", "새로 추가된 항. landmark 블록의 Schur complement")],
                ["\\Delta_j,\\ b_j", <T en={<>correction and right-hand side of landmark <InlineMath math="j"/></>} ko={<>landmark <InlineMath math="j"/>의 보정량과 우변</>}/>],
            ]}/>
            <T
                en={<p>
                    Because <InlineMath math="H_{mm}"/> is block diagonal, each landmark is eliminated on its own with
                    the inverse of a <InlineMath math="2\times2"/> matrix. The term of landmark{" "}
                    <InlineMath math="j"/> is nonzero for all pairs of poses that observed it. Every such pair is now
                    linked directly, as if the poses had measured each other.
                </p>}
                ko={<p>
                    <InlineMath math="H_{mm}"/>이 block diagonal이므로 landmark마다 <InlineMath math="2\times2"/> 행렬의 역행렬만으로 따로 소거할 수 있다.
                    landmark <InlineMath math="j"/>의 항은 그 landmark를 관측한 모든 pose 쌍에서 0이 아니다. 소거한 뒤에는 이 pose들이 서로를 직접 측정한
                    것처럼 이어진다.
                </p>}
            />
            <Proof title={t("Proposition (elimination is marginalization)", "명제 (소거는 marginalization이다)")}>
                <T
                    en={<p>
                        <strong>Claim.</strong> Let <InlineMath math="(a, b)"/> be Gaussian with the information matrix{" "}
                        <InlineMath math="H"/>. The marginal of <InlineMath math="a"/> has the information matrix{" "}
                        <InlineMath math="H_{aa} - H_{ab}H_{bb}^{-1}H_{ba}"/>.
                    </p>}
                    ko={<p>
                        <strong>주장.</strong> <InlineMath math="(a, b)"/>가 Gaussian이고 information matrix가 <InlineMath math="H"/>라고 하자.{" "}
                        <InlineMath math="a"/>의 marginal은 information matrix가 <InlineMath math="H_{aa} - H_{ab}H_{bb}^{-1}H_{ba}"/>인
                        Gaussian이다.
                    </p>}
                />
                <T
                    en={<p><strong>Proof.</strong> Take the means as zero and complete the square in <InlineMath math="b"/>:</p>}
                    ko={<p><strong>증명.</strong> 평균을 0으로 두고 <InlineMath math="b"/>에 대해 완전제곱식을 만든다.</p>}
                />
                <BlockMath math="\begin{aligned} & a^\top H_{aa}a + 2\,a^\top H_{ab}\,b + b^\top H_{bb}\,b \\ &\quad = a^\top\bigl(H_{aa} - H_{ab}H_{bb}^{-1}H_{ba}\bigr)a + \bigl(b + H_{bb}^{-1}H_{ba}a\bigr)^\top H_{bb}\bigl(b + H_{bb}^{-1}H_{ba}a\bigr) \end{aligned}"/>
                <Terms items={[
                    ["a,\\ b", t("variables to be kept and to be removed", "남길 변수와 없앨 변수")],
                    ["H_{aa},\\ H_{ab},\\ H_{bb}", <T en={<>blocks of <InlineMath math="H"/>, with <InlineMath math="H_{ba} = H_{ab}^\top"/></>} ko={<><InlineMath math="H"/>의 블록. <InlineMath math="H_{ba} = H_{ab}^\top"/>이다</>}/>],
                ]}/>
                <T
                    en={<p>
                        The integral of <InlineMath math="\exp(-\tfrac12\cdot)"/> of the second term over{" "}
                        <InlineMath math="b"/> does not depend on <InlineMath math="a"/>, because a shift of{" "}
                        <InlineMath math="b"/> does not change it. Only the first term remains.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        둘째 항에 <InlineMath math="\exp(-\tfrac12\cdot)"/>을 취해 <InlineMath math="b"/>로 적분한 값은{" "}
                        <InlineMath math="a"/>에 의존하지 않는다. <InlineMath math="b"/>를 평행 이동해도 적분값은 같기 때문이다. 따라서 첫 항만 남는다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    A filter eliminates the poses instead. Let two landmarks be observed from one pose, with the
                    information matrix over <InlineMath math="(x, l_1, l_2)"/> on the left. Marginalizing the pose
                    creates a link between the landmarks:
                </p>}
                ko={<p>
                    필터는 반대로 pose를 소거한다. 한 pose에서 landmark 두 개를 관측했고 <InlineMath math="(x, l_1, l_2)"/>의 information matrix가 아래
                    왼쪽과 같다고 하자. pose를 marginalize하면 두 landmark 사이에 연결이 생긴다.
                </p>}
            />
            <BlockMath math="\begin{bmatrix} 3 & -1 & -1 \\ -1 & 2 & 0 \\ -1 & 0 & 2 \end{bmatrix} \;\xrightarrow{\ \text{marginalize } x\ }\; \begin{bmatrix} 2 & 0 \\ 0 & 2 \end{bmatrix} - \frac13\begin{bmatrix} 1 & 1 \\ 1 & 1 \end{bmatrix} = \begin{bmatrix} 5/3 & -1/3 \\ -1/3 & 5/3 \end{bmatrix}"/>
            <Terms items={[
                ["x", t("the robot position, first row and column on the left", "로봇의 위치. 왼쪽 행렬의 첫 행과 열이다")],
                ["l_1,\\ l_2", t("the two landmarks, the remaining rows and columns", "두 landmark. 나머지 행과 열이다")],
            ]}/>
            <T
                en={<p>
                    After many steps all landmarks are linked to each other. In GraphSLAM the poses stay in the problem,
                    and this does not happen.
                </p>}
                ko={<p>
                    스텝이 거듭되면 모든 landmark가 서로 이어진다. GraphSLAM에서는 pose가 문제에 남아 있으므로 이런 일이 일어나지 않는다.
                </p>}
            />

            <h2>{t("A Graph Solved by Hand", "손으로 푸는 그래프")}</h2>
            <T
                en={<p>
                    Two poses and a landmark lie on a line. The prior says <InlineMath math="x_0 = 0"/>, the odometry
                    says <InlineMath math="x_1 - x_0 = 1"/>, and the landmark is seen at distance 3 from{" "}
                    <InlineMath math="x_0"/> and at distance 2.3 from <InlineMath math="x_1"/>. All factors have{" "}
                    <InlineMath math="\Omega = 1"/>. The measurements contradict each other by 0.3, because{" "}
                    <InlineMath math="1 + 2.3 \ne 3"/>. All errors are linear. The system for{" "}
                    <InlineMath math="(x_0, x_1, l)"/>, written for the variables themselves, is
                </p>}
                ko={<p>
                    pose 두 개와 landmark 하나가 직선 위에 있다. prior는 <InlineMath math="x_0 = 0"/>, odometry는{" "}
                    <InlineMath math="x_1 - x_0 = 1"/>이고, landmark까지의 거리는 <InlineMath math="x_0"/>에서 3, <InlineMath math="x_1"/>에서
                    2.3으로 측정했다. 모든 factor에서 <InlineMath math="\Omega = 1"/>이다. <InlineMath math="1 + 2.3 \ne 3"/>이므로 측정은 서로 0.3만큼
                    어긋난다. error가 모두 선형이므로 보정량 대신 변수 자체에 대해 <InlineMath math="(x_0, x_1, l)"/>의 연립방정식을 쓰면 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{bmatrix} 3 & -1 & -1 \\ -1 & 2 & -1 \\ -1 & -1 & 2 \end{bmatrix} \begin{bmatrix} x_0 \\ x_1 \\ l \end{bmatrix} = \begin{bmatrix} 0 - 1 - 3 \\ 1 - 2.3 \\ 3 + 2.3 \end{bmatrix} = \begin{bmatrix} -4 \\ -1.3 \\ 5.3 \end{bmatrix}"/>
            <Terms items={[
                ["x_0,\\ x_1,\\ l", t("positions of the two poses and of the landmark", "두 pose와 landmark의 위치")],
                ["3,\\ 2,\\ 2", t("number of factors that touch each variable", "각 변수가 들어 있는 factor의 수")],
                ["-1", t("one factor joins the two variables", "두 변수를 잇는 factor가 하나 있다")],
            ]}/>
            <T
                en={<p>Eliminating <InlineMath math="l"/> adds half of its row to the rows of the two poses:</p>}
                ko={<p><InlineMath math="l"/>을 소거하면서 두 pose의 행에 <InlineMath math="l"/> 행의 절반을 더한다.</p>}
            />
            <BlockMath math="\begin{gathered} \begin{bmatrix} 2.5 & -1.5 \\ -1.5 & 1.5 \end{bmatrix} \begin{bmatrix} x_0 \\ x_1 \end{bmatrix} = \begin{bmatrix} -4 + 2.65 \\ -1.3 + 2.65 \end{bmatrix} = \begin{bmatrix} -1.35 \\ 1.35 \end{bmatrix} \\[6pt] x_0 = 0, \qquad x_1 = 0.9, \qquad l = \tfrac12\,(5.3 + 0 + 0.9) = 3.1 \end{gathered}"/>
            <Terms items={[
                ["-1.5", t("link between the two poses: −1 from the odometry and −1/2 from the landmark", "두 pose 사이의 연결. odometry에서 −1, landmark에서 −1/2이 나온다")],
                ["l", t("recovered from the third row", "셋째 행에서 되찾은 landmark의 위치")],
            ]}/>
            <T
                en={<p>
                    The odometry, the first and the second observation have the errors 0.1, −0.1 and 0.1, and the cost
                    is 0.03. The landmark acts like a second odometry measurement with half the information: it was
                    measured from both poses, and the variances of the two measurements add up to 2. The inverse of the
                    reduced matrix is <InlineMath math="\begin{bmatrix} 1 & 1 \\ 1 & 5/3 \end{bmatrix}"/>. Without the
                    landmark the variance of <InlineMath math="x_1"/> would be 2, and with it the variance is 5/3.
                </p>}
                ko={<p>
                    odometry와 첫째, 둘째 관측의 error는 0.1, −0.1, 0.1이고 cost는 0.03이다. landmark는 information이 절반인 또 하나의 odometry처럼
                    작용한다. 두 pose에서 landmark를 측정했으므로 두 측정의 분산이 더해져 2가 되기 때문이다. 줄어든 행렬의 역행렬은{" "}
                    <InlineMath math="\begin{bmatrix} 1 & 1 \\ 1 & 5/3 \end{bmatrix}"/>이다. <InlineMath math="x_1"/>의 분산은 landmark가 없으면 2,
                    있으면 5/3다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Gauge.</strong> Odometry, landmark and loop closure factors are relative. Without the
                        prior, <InlineMath math="H"/> has a null space of dimension 3 (see{" "}
                        <PageLink slug="spa"/>). The width of the prior changes the covariance of the result but not
                        the estimate itself, because no other factor contradicts it.</li>
                    <li><strong>Cost of the elimination.</strong> A landmark observed from <InlineMath math="k"/> poses
                        contributes <InlineMath math="k^2"/> blocks to the reduced matrix. Eliminating the landmarks
                        first is efficient if there are many landmarks, each seen from a few poses. If a few landmarks
                        are visible from everywhere, the reduced matrix becomes dense. In loop01_ring, four landmarks
                        are each seen from about 31 of the 59 poses, and 1339 of the 1711 pose pairs are linked through
                        a common landmark. With the landmarks first, the Cholesky factor has 14349 nonzero entries.
                        With the landmarks last it has 2082. Both orders give the same solution. The page{" "}
                        <PageLink slug="variable_ordering"/> treats the choice of the order.</li>
                    <li><strong>Relinearization.</strong> Every iteration linearizes all factors at the current
                        estimate. The mixture of linearization points that makes EKF-SLAM inconsistent does not occur
                        as long as no variable is marginalized permanently. The elimination above is repeated in every
                        iteration and discards nothing.</li>
                    <li><strong>Comparison with the filter.</strong> On loop01_ring with the noise of the demo, the
                        median ATE over 41 seeds is 0.124 m for GraphSLAM and 0.172 m for EKF-SLAM. The landmark errors
                        are nearly equal, 0.110 m and 0.113 m. Most of the difference in the trajectory arises because
                        the filter reports each pose with the information available at that step, while GraphSLAM
                        corrects past poses with later observations.</li>
                    <li><strong>Growth.</strong> The number of poses grows with the duration of the run, even in a small
                        area. Practical systems create poses only after a minimum motion (<em>keyframes</em>),
                        marginalize old ones (<PageLink slug="sliding_window"/>), or solve incrementally.</li>
                    <li><strong>Assumptions.</strong> The landmark of each observation must be known. A wrong
                        association is an outlier and pulls on the entire solution.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Gauge.</strong> odometry, landmark, loop closure factor는 모두 상대적인 측정이다. prior가 없으면{" "}
                        <InlineMath math="H"/>의 null space는 3차원이다(<PageLink slug="spa"/> 참고). prior의 표준편차를 바꾸면 결과의 covariance는 달라지지만
                        추정값은 그대로다. prior와 모순되는 factor가 없기 때문이다.</li>
                    <li><strong>소거의 계산량.</strong> pose <InlineMath math="k"/>개에서 관측한 landmark는 줄어든 행렬에 블록{" "}
                        <InlineMath math="k^2"/>개를 더한다. landmark가 많고 각각을 몇 개의 pose에서만 관측했다면 landmark를 먼저 소거하는 것이 효율적이다. 적은 수의
                        landmark가 어디서나 보이면 줄어든 행렬이 dense해진다. loop01_ring에서는 landmark 네 개를 각각 pose 59개 가운데 31개쯤에서 관측하고, pose
                        1711쌍 가운데 1339쌍이 같은 landmark를 통해 이어진다. landmark를 먼저 소거하면 Cholesky factor에서 0이 아닌 원소가 14349개이고, 나중에
                        소거하면 2082개다. 두 순서의 해는 같다. 순서를 고르는 방법은 <PageLink slug="variable_ordering"/> 페이지에서 다룬다.</li>
                    <li><strong>Relinearization.</strong> 반복할 때마다 모든 factor를 현재 추정에서 선형화한다. 변수를 영구히 marginalize하지 않는 한, EKF-SLAM을
                        inconsistent하게 만드는 linearization point의 불일치가 생기지 않는다. 위의 소거는 반복마다 새로 하는 것이며 아무 정보도 버리지 않는다.</li>
                    <li><strong>필터와의 비교.</strong> 데모와 같은 노이즈로 loop01_ring을 seed 41개로 실행했을 때 ATE의 중앙값은 GraphSLAM이 0.124 m, EKF-SLAM이
                        0.172 m다. landmark의 오차는 0.110 m와 0.113 m로 거의 같다. trajectory의 차이는 대부분, 필터가 각 pose를 그 스텝까지의 정보로만 추정하는 데
                        비해 GraphSLAM은 나중의 관측으로 과거의 pose까지 바로잡기 때문에 생긴다.</li>
                    <li><strong>크기의 증가.</strong> 좁은 영역에서 움직이더라도 시간이 지나면 pose가 계속 늘어난다. 실제 시스템에서는 일정 거리 이상 움직였을 때만 pose를
                        추가하거나(<em>keyframe</em>), 오래된 pose를 marginalize하거나(<PageLink slug="sliding_window"/>), incremental하게 푼다.</li>
                    <li><strong>가정.</strong> 관측마다 어느 landmark를 본 것인지 알아야 한다. association이 틀리면 outlier가 되어 해 전체에 영향을 준다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state is a list of poses followed by a list of landmarks. The measurements are stored as
                    factors, and nothing is discarded. The optimization is Gauss-Newton with an elimination order that
                    puts the landmarks first, which reproduces the reduction to poses and the recovery of the map.
                </p>}
                ko={<p>
                    상태는 pose의 목록과 그 뒤에 이어지는 landmark의 목록이다. 측정은 factor로 저장하고 버리지 않는다. 최적화에는 Gauss-Newton을 쓰며, landmark를 앞에
                    두는 순서로 소거한다. 그러면 pose만 남은 식으로 줄인 뒤 지도를 되찾는 과정이 그대로 나온다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Start with the prior and add one odometry factor per step. The initial guess of the poses is dead
                        reckoning.</li>
                    <li>Add one factor per observation. A landmark that is seen for the first time is placed at the
                        measured range and bearing from the initial pose. A poor initial position matters less than
                        in a filter, because the factor is linearized again in every iteration.</li>
                    <li>Eliminate the landmarks. Each needs at least one observation. Otherwise{" "}
                        <InlineMath math="H_{jj}"/> is singular.</li>
                    <li>Solve the system of the poses by sparse Cholesky.</li>
                    <li>Recover the landmarks by back substitution.</li>
                    <li>At the solution, the blocks of <InlineMath math="H^{-1}"/> that belong to the landmarks are the
                        covariances of the map. They are computed from the factor without inverting the whole
                        matrix.</li>
                </ol>}
                ko={<ol>
                    <li>prior에서 시작해 스텝마다 odometry factor를 하나씩 추가한다. pose의 initial guess는 dead reckoning이다.</li>
                    <li>관측마다 factor를 하나씩 추가한다. 처음 보는 landmark는 그때의 pose에서 측정한 range와 bearing 위치에 놓는다. 반복마다 다시 선형화하므로 처음 위치가
                        정확하지 않아도 필터에서만큼 문제가 되지 않는다.</li>
                    <li>landmark를 소거한다. landmark마다 관측이 적어도 하나는 있어야 한다. 그렇지 않으면 <InlineMath math="H_{jj}"/>가 singular다.</li>
                    <li>pose만 남은 연립방정식을 sparse Cholesky로 푼다.</li>
                    <li>후진 대입으로 landmark를 되찾는다.</li>
                    <li>해에서 <InlineMath math="H^{-1}"/>의 landmark 블록이 지도의 covariance다. 전체 역행렬을 구하지 않고 Cholesky factor로 필요한 블록만
                        계산한다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    <strong>Building the graph.</strong> A robot passes through five poses and observes three landmarks.
                    Each button adds or removes one factor. The squares are the nonzero blocks of the information
                    matrix, and the factor added last is outlined. At first only the odometry is active, and{" "}
                    <InlineMath math="H"/> has three undetermined directions. The prior removes them. Its standard
                    deviation and those of the four odometry factors add up to 1.10 m at{" "}
                    <InlineMath math="x_4"/>. The landmarks reduce this value to 0.19 m, and the loop closure to 0.12 m.
                    The other two views show the links that an elimination creates. Eliminating the landmarks links
                    poses, and eliminating <InlineMath math="x_0"/> to <InlineMath math="x_3"/>, as a filter does,
                    links all three landmarks to each other.
                </p>}
                ko={<p>
                    <strong>그래프 만들기.</strong> 로봇이 pose 다섯 개를 지나며 landmark 세 개를 관측한다. 버튼 하나가 factor 하나를 켜고 끈다. 사각형은 information
                    matrix에서 0이 아닌 블록이고, 마지막에 추가한 factor의 블록에는 테두리가 있다. 처음에는 odometry만 켜져 있고 <InlineMath math="H"/>에는 정해지지
                    않은 방향이 세 개 있다. prior를 켜면 없어진다. 이때 prior와 odometry factor 네 개의 불확실성이 쌓여 <InlineMath math="x_4"/>의 표준편차는
                    1.10 m다. landmark를 모두 켜면 0.19 m, loop closure까지 켜면 0.12 m로 줄어든다. 나머지 두 화면에서는 소거할 때 생기는 연결을 볼 수 있다.
                    landmark를 소거하면 pose끼리 이어지고, 필터처럼 <InlineMath math="x_0"/>, <InlineMath math="x_1"/>, <InlineMath math="x_2"/>,{" "}
                    <InlineMath math="x_3"/>을 소거하면 landmark 세 개가 모두 서로 이어진다.
                </p>}
            />
            <CanvasFigure label={t("Factors, estimate and information matrix", "Factor와 추정, information matrix")}>
                <FactorGraphDemo/>
            </CanvasFigure>
            <T
                en={<p>
                    <strong>A full run.</strong> GraphSLAM processes a whole scenario. During the drive only the dead
                    reckoning grows. After the last step each iterate is one event. On loop01_ring the ATE falls from
                    0.294 m to 0.161 m, with a landmark error of 0.137 m. On office01_landmarks, where the path is
                    shorter, the ATE is 0.031 m. Walls can hide landmarks, and the estimate then relies on fewer
                    factors.
                </p>}
                ko={<p>
                    <strong>전체 실행.</strong> 시나리오 하나를 GraphSLAM으로 처리한다. 주행하는 동안에는 dead reckoning만 늘어난다. 마지막 스텝이 지나면 iterate마다
                    이벤트가 하나씩 나온다. loop01_ring에서 ATE는 0.294 m에서 0.161 m로 줄고 landmark의 오차는 0.137 m다. 경로가 짧은 office01_landmarks에서는
                    ATE가 0.031 m다. 벽을 그려 landmark를 가리면 factor가 줄어든 상태로 추정한다.
                </p>}
            />
            <SandboxScene
                presets={[{name: "loop01_ring"}, {name: "office01_landmarks"}]}
                run={runLive}
                params={{
                    x0: 1.875, y0: 1.375, theta_deg: 90, sigma_xy: 0.05, sigma_theta: 0.035, prior_sigma_xy: 0.01,
                    prior_sigma_theta: 0.01, sigma_range: 0.05, sigma_bearing: 0.03, max_iterations: 50, step_tolerance: 1e-8,
                }}
                chips={[
                    {key: "prior_sigma_theta", values: [0.01, 0.1]},
                    {key: "sigma_theta", values: [0.035, 0.35]},
                ]}
                label={t("GraphSLAM with known landmark ids", "landmark id를 아는 GraphSLAM")}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    The estimator collects the factors and calls the solver of the page{" "}
                    <PageLink slug="nonlinear_least_squares"/> with the landmarks first in the elimination order.
                </p>}
                ko={<p>
                    추정기는 factor를 모은 뒤, landmark를 먼저 소거하는 순서로 <PageLink slug="nonlinear_least_squares"/> 페이지의 solver를 부른다.
                </p>}
            />
            <CodeTabs tabs={[
                {
                    label: "python", lang: "python",
                    files: [file("python/slam/graph_based/graphslam.py", pyImpl), file("python/slam/core/factors.py", pyFactors)],
                },
                {
                    label: "c++", lang: "cpp",
                    files: [file("cpp/src/graph_based/graphslam.cpp", cppImpl), file("cpp/src/core/factors.cpp", cppFactors)],
                },
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    S. Thrun, M. Montemerlo,{" "}
                    <a href="https://doi.org/10.1177/0278364906065387" target="_blank" rel="noopener noreferrer"><em>The Graph
                    SLAM Algorithm with Applications to Large-Scale Mapping of Urban Structures</em></a>, International
                    Journal of Robotics Research 25(5–6):403–429, 2006 — elimination of the landmarks.
                </li>
                <li>
                    F. Dellaert, M. Kaess,{" "}
                    <a href="https://doi.org/10.1561/2300000043" target="_blank" rel="noopener noreferrer"><em>Factor Graphs
                    for Robot Perception</em></a>, Foundations and Trends in Robotics 6(1–2):1–139, 2017 — factor graphs
                    and elimination.
                </li>
                <li>
                    F. R. Kschischang, B. J. Frey, H.-A. Loeliger,{" "}
                    <a href="https://doi.org/10.1109/18.910572" target="_blank" rel="noopener noreferrer"><em>Factor Graphs
                    and the Sum-Product Algorithm</em></a>, IEEE Transactions on Information Theory 47(2):498–519, 2001 —
                    definition of the factor graph.
                </li>
                <li>
                    F. Dellaert, M. Kaess,{" "}
                    <a href="https://doi.org/10.1177/0278364906072768" target="_blank" rel="noopener noreferrer"><em>Square
                    Root SAM: Simultaneous Localization and Mapping via Square Root Information Smoothing</em></a>,
                    International Journal of Robotics Research 25(12):1181–1203, 2006 — sparse factorization and
                    variable ordering.
                </li>
            </ol>
        </>
    )
}

export default GraphSlamPage
