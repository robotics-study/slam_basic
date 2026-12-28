import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import CanvasFigure from "../../../components/CanvasFigure";
import PageLink from "../../../components/PageLink";
import LeastSquaresDemo from "../../../components/panels/foundations/LeastSquaresDemo";
import pySolver from "../../../../../python/slam/core/least_squares.py?raw";
import pyExample from "../../../../../python/slam/foundations/nonlinear_least_squares.py?raw";
import cppHeader from "../../../../../cpp/include/slam/core/least_squares.hpp?raw";
import cppSolver from "../../../../../cpp/src/core/least_squares.cpp?raw";
import cppExample from "../../../../../cpp/src/foundations/nonlinear_least_squares.cpp?raw";

const PSEUDOCODE = `function LevenbergMarquardt(x, lambda, eps):
    F = sum_i w_i e_i(x)' Omega_i e_i(x)
    H = sum_i w_i J_i' Omega_i J_i                    # 1
    b = sum_i w_i J_i' Omega_i e_i
    repeat:
        solve (H + lambda D) d = -b                   # 2
        if H + lambda D is not positive definite:
            lambda = 10 lambda;  continue
        y = x [+] d                                   # 3
        accept = F(y) < F(x)
        if accept: x = y
        if |d| < eps: return x                        # 4
        if accept:
            lambda = lambda / 10
            recompute w, F, H, b at x                 # 5
        else:
            lambda = 10 lambda                        # 6`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const NonlinearLeastSquaresPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Localization, mapping and SLAM with Gaussian errors lead to the same numerical problem: find the
                    variables that minimize a weighted sum of squared errors, where the errors are nonlinear functions
                    of the variables. This page derives that problem from the posterior and presents the two standard
                    methods for it, Gauss-Newton and Levenberg-Marquardt. The pages on{" "}
                    <PageLink section="graph_based">graph-based SLAM</PageLink> use the solver implemented here.
                </p>}
                ko={<p>
                    오차가 Gaussian인 localization, mapping, SLAM은 모두 같은 수치 문제로 이어진다. 오차를 가중해 제곱한 합이 최소가 되는 변수를 찾는 문제이며, 오차는 변수의
                    비선형 함수다. 이 페이지에서는 posterior에서 이 문제를 유도하고, 표준적인 두 해법인 Gauss-Newton과 Levenberg-Marquardt를 설명한다.{" "}
                    <PageLink section="graph_based">graph-based SLAM</PageLink>의 페이지들이 여기서 구현한 solver를 쓴다.
                </p>}
            />

            <h2>{t("The MAP Estimate as Least Squares", "MAP 추정과 least squares")}</h2>
            <T
                en={<p>
                    Let <InlineMath math="x"/> collect all unknowns, for example poses and landmark positions. Each
                    measurement depends on some of them, <InlineMath math="z_i = h_i(x) + v_i"/>, and the errors{" "}
                    <InlineMath math="v_i"/> are independent and Gaussian. The{" "}
                    <strong>maximum a posteriori</strong> (MAP) estimate is the value of{" "}
                    <InlineMath math="x"/> with the largest posterior density. By Bayes' theorem the posterior is
                    proportional to the product of the likelihoods. A Gaussian prior has the same form as a
                    measurement of the variable itself, so it is counted among them. Taking the negative logarithm
                    turns the product into a sum:
                </p>}
                ko={<p>
                    <InlineMath math="x"/>는 pose와 landmark 위치 같은 미지수를 모두 모은 벡터다. 각 측정은 그중 일부에 의존하여{" "}
                    <InlineMath math="z_i = h_i(x) + v_i"/>이고, 오차 <InlineMath math="v_i"/>는 서로 독립인 Gaussian이다.{" "}
                    <strong>maximum a posteriori</strong>(MAP) 추정은 posterior 밀도가 가장 큰 <InlineMath math="x"/>다. Bayes 정리에
                    따라 posterior는 likelihood의 곱에 비례한다. Gaussian prior는 그 변수를 직접 측정한 것과 식이 같으므로 측정 가운데 하나로 센다. 음의 로그를 취하면
                    곱이 합이 된다.
                </p>}
            />
            <BlockMath math="\begin{gathered} p(x \mid z) \propto \prod_i \exp\bigl(-\tfrac12\, e_i(x)^\top \Omega_i\, e_i(x)\bigr), \qquad e_i(x) = z_i - h_i(x) \\[6pt] x^* = \arg\max_x\, p(x \mid z) = \arg\min_x F(x), \qquad F(x) = \sum_i e_i(x)^\top \Omega_i\, e_i(x) \end{gathered}"/>
            <Terms items={[
                ["x,\\ x^*", t("all unknowns, and their MAP estimate", "모든 미지수와 그 MAP 추정")],
                ["z_i", <T en={<>the <InlineMath math="i"/>-th measurement, or the mean of a prior</>} ko={<><InlineMath math="i"/>번째 측정값. prior이면 그 평균</>}/>],
                ["h_i", t("function that predicts the measurement from the unknowns", "미지수로부터 측정값을 예측하는 함수")],
                ["e_i", t("residual: measured minus predicted value. For angles the difference is wrapped", "residual. 측정값에서 예측값을 뺀 것이다. 각도이면 차를 wrap한다")],
                ["\\Omega_i", t("information matrix of the measurement, the inverse of its covariance", "측정의 information matrix. covariance의 역행렬이다")],
                ["F", t("the cost. The factor ½ of the exponent is dropped because it does not change the minimizer", "cost. 지수의 ½은 최소가 되는 위치를 바꾸지 않으므로 뺐다")],
            ]}/>
            <T
                en={<p>
                    If all <InlineMath math="h_i"/> are linear, <InlineMath math="F"/> is quadratic and one linear
                    system gives the minimum. Bearings, ranges and rotations are not linear, so the minimum is
                    approached by iteration from an initial guess.
                </p>}
                ko={<p>
                    <InlineMath math="h_i"/>가 모두 선형이면 <InlineMath math="F"/>는 이차식이고, 연립방정식을 한 번 풀면 최솟값을 얻는다. bearing과
                    거리, 회전은 선형이 아니므로 initial guess에서 시작해 반복으로 최솟값에 접근한다.
                </p>}
            />

            <h2>{t("The Gauss-Newton Step", "Gauss-Newton 스텝")}</h2>
            <T
                en={<p>
                    Gauss-Newton replaces every residual by its first-order expansion at the current estimate,{" "}
                    <InlineMath math="e_i(x + d) \approx e_i + J_i d"/>. Inserting this into{" "}
                    <InlineMath math="F"/> gives a quadratic function of the step <InlineMath math="d"/>:
                </p>}
                ko={<p>
                    Gauss-Newton은 각 residual을 현재 추정에서 1차로 전개한 <InlineMath math="e_i(x + d) \approx e_i + J_i d"/>로
                    바꾼다. 이를 <InlineMath math="F"/>에 넣으면 스텝 <InlineMath math="d"/>의 이차 함수가 된다.
                </p>}
            />
            <BlockMath math="\begin{gathered} F(x + d) \approx m(d) = F(x) + 2\,b^\top d + d^\top H\, d, \\[4pt] H = \sum_i J_i^\top \Omega_i J_i, \qquad b = \sum_i J_i^\top \Omega_i\, e_i, \\[6pt] \nabla m(d) = 2b + 2Hd = 0 \quad\Longrightarrow\quad H d = -b \end{gathered}"/>
            <Terms items={[
                ["d", t("new term: the step, added to the current estimate", "새로 추가된 항. 현재 추정에 더하는 스텝")],
                ["J_i", <T en={<>new term: Jacobian <InlineMath math="\partial e_i / \partial x"/> at the current estimate. It has nonzero columns only for the unknowns that measurement <InlineMath math="i"/> depends on</>} ko={<>새로 추가된 항. 현재 추정에서 계산한 Jacobian <InlineMath math="\partial e_i / \partial x"/>. 측정 <InlineMath math="i"/>가 의존하는 미지수의 열만 0이 아니다</>}/>],
                ["m(d)", <T en={<>new term: the quadratic model of <InlineMath math="F"/></>} ko={<>새로 추가된 항. <InlineMath math="F"/>의 이차 모델</>}/>],
                ["H,\\ b", <T en={<>new term: the information matrix of the linearized problem and half of the gradient of <InlineMath math="F"/></>} ko={<>새로 추가된 항. 선형화한 문제의 information matrix와 <InlineMath math="F"/> gradient의 절반</>}/>],
                ["e_i,\\ \\Omega_i", t("residual at the current estimate and its information matrix", "현재 추정에서의 residual과 그 information matrix")],
            ]}/>
            <T
                en={<>
                    <p>
                        The equations <InlineMath math="Hd = -b"/> are the <strong>normal equations</strong>. Newton's
                        method would use the exact second derivative of <InlineMath math="F"/>, half of which is{" "}
                        <InlineMath math="H"/> plus the sum of all residual components, each multiplied by its own
                        second derivative. Gauss-Newton omits that sum. The omission is small when the residuals are
                        small at the minimum or the functions are nearly linear. In return no second derivatives are
                        computed, and <InlineMath math="H"/> is always positive semidefinite. Descent directions, line
                        search and the convergence of Newton's method are treated on the page{" "}
                        <a href="https://robotics-study.github.io/control_and_optimizatin_basic/algo/descent" target="_blank" rel="noopener noreferrer">Gradient
                        Descent and Newton's Method</a> of the control and optimization site.
                    </p>
                    <p>
                        At the solution, <InlineMath math="H^{-1}"/> is the first-order covariance of the estimate,
                        because <InlineMath math="m"/> is the negative exponent of a Gaussian with information matrix{" "}
                        <InlineMath math="H"/>, up to the factor ½ (see the{" "}
                        <PageLink section="foundations">introduction of this section</PageLink>).
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="Hd = -b"/>를 <strong>normal equation</strong>이라고 한다. Newton's method라면{" "}
                        <InlineMath math="F"/>의 정확한 이차 미분을 쓴다. 그 절반은 <InlineMath math="H"/>에, residual의 각 성분에 그 성분의 이차 미분을
                        곱해 모두 더한 값을 합한 것이다. Gauss-Newton은 이 합을 생략한다. 최솟값에서 residual이 작거나 함수가 선형에 가까우면 생략한 양이 작다. 그 대신 이차
                        미분을 계산하지 않아도 되고, <InlineMath math="H"/>는 항상 positive semidefinite다. descent direction, line
                        search, Newton's method의 수렴은 control and optimization 사이트의{" "}
                        <a href="https://robotics-study.github.io/control_and_optimizatin_basic/algo/descent?lang=ko" target="_blank" rel="noopener noreferrer">Gradient
                        Descent and Newton's Method</a> 페이지에서 다룬다.
                    </p>
                    <p>
                        해에서 구한 <InlineMath math="H^{-1}"/>은 추정의 1차 근사 covariance다. <InlineMath math="m"/>이 ½을 제외하면
                        information matrix가 <InlineMath math="H"/>인 Gaussian의 지수에서 부호를 바꾼 것이기 때문이다(
                        <PageLink section="foundations">이 섹션의 소개</PageLink> 참고).
                    </p>
                </>}
            />

            <h2>{t("Levenberg-Marquardt Damping", "Levenberg-Marquardt의 damping")}</h2>
            <T
                en={<p>
                    The linear model holds only near the current estimate. A full Gauss-Newton step may leave that
                    neighborhood and increase the cost. Levenberg (1944) added a damping term to the normal
                    equations, which shortens the step. Marquardt (1963) gave the rule by which the damping is
                    adapted and scaled it by the diagonal of <InlineMath math="H"/>:
                </p>}
                ko={<p>
                    선형 모델은 현재 추정 근처에서만 맞다. Gauss-Newton 스텝을 그대로 쓰면 그 범위를 벗어나 cost가 커질 수 있다. Levenberg(1944)는 normal equation에
                    damping 항을 더해 스텝을 줄였다. Marquardt(1963)는 damping을 조절하는 규칙을 제시하고, damping의 크기를{" "}
                    <InlineMath math="H"/>의 diagonal에 맞추었다.
                </p>}
            />
            <BlockMath math="(H + \lambda D)\,d = -b, \qquad D = I \ \ \text{or} \ \ D = \operatorname{diag}(H)"/>
            <Terms items={[
                ["\\lambda", t("new term: damping parameter, nonnegative. It is lowered after a step that reduces the cost and raised otherwise", "새로 추가된 항. 0 이상인 damping parameter. cost를 줄인 스텝 뒤에는 낮추고, 그렇지 않으면 높인다")],
                ["D", t("new term: scaling of the damping", "새로 추가된 항. damping의 scaling")],
                ["H,\\ b,\\ d", t("matrix and right-hand side of the normal equations, and the step", "normal equation의 행렬과 우변, 그리고 스텝")],
            ]}/>
            <T
                en={<>
                    <p>
                        For <InlineMath math="\lambda \to 0"/> the step is the Gauss-Newton step. For large{" "}
                        <InlineMath math="\lambda"/> it approaches <InlineMath math="-D^{-1}b/\lambda"/>, a short step
                        along the negative gradient, scaled by <InlineMath math="D^{-1}"/>. A sufficiently short step
                        in this direction always lowers <InlineMath math="F"/> unless the gradient is zero, so raising{" "}
                        <InlineMath math="\lambda"/> after a failed trial eventually yields an acceptable step.
                    </p>
                    <p>
                        The choice <InlineMath math="D = \operatorname{diag}(H)"/> makes the iteration independent of
                        the units of the unknowns. If <InlineMath math="x = Sy"/> with a diagonal matrix{" "}
                        <InlineMath math="S"/>, then <InlineMath math="H"/>, <InlineMath math="\operatorname{diag}(H)"/>{" "}
                        and <InlineMath math="b"/> become <InlineMath math="SHS"/>,{" "}
                        <InlineMath math="S\operatorname{diag}(H)S"/> and <InlineMath math="Sb"/>, and the step in{" "}
                        <InlineMath math="y"/> is exactly <InlineMath math="S^{-1}d"/>. With{" "}
                        <InlineMath math="D = I"/> this is not the case, which matters for poses, whose components are
                        meters and radians.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="\lambda \to 0"/>이면 Gauss-Newton 스텝과 같다. <InlineMath math="\lambda"/>가 크면{" "}
                        <InlineMath math="-D^{-1}b/\lambda"/>에 가까워진다. gradient의 반대 방향을 <InlineMath math="D^{-1}"/>로 scaling한 짧은
                        스텝이다. gradient가 0이 아니라면 이 방향으로 충분히 짧게 움직였을 때 <InlineMath math="F"/>는 반드시 줄어든다. 따라서 실패할 때마다{" "}
                        <InlineMath math="\lambda"/>를 높이면 언젠가는 받아들일 수 있는 스텝이 나온다.
                    </p>
                    <p>
                        <InlineMath math="D = \operatorname{diag}(H)"/>를 쓰면 반복이 미지수의 단위에 의존하지 않는다. diagonal 행렬{" "}
                        <InlineMath math="S"/>로 <InlineMath math="x = Sy"/>라고 바꾸면 <InlineMath math="H"/>,{" "}
                        <InlineMath math="\operatorname{diag}(H)"/>, <InlineMath math="b"/>는 각각 <InlineMath math="SHS"/>,{" "}
                        <InlineMath math="S\operatorname{diag}(H)S"/>, <InlineMath math="Sb"/>가 되고, <InlineMath math="y"/>의 스텝은 정확히{" "}
                        <InlineMath math="S^{-1}d"/>다. <InlineMath math="D = I"/>에서는 그렇지 않다. pose는 성분의 단위가 미터와 라디안으로 달라서 이 차이가
                        문제가 된다.
                    </p>
                </>}
            />
            <Proof title={t("Proposition (a damped step is the best step of its length)", "명제 (damping한 스텝은 같은 길이 안에서 가장 좋은 스텝이다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Let <InlineMath math="D = I"/>, <InlineMath math="\lambda > 0"/> and{" "}
                            <InlineMath math="(H + \lambda I)d = -b"/>. Then <InlineMath math="d"/> minimizes the
                            quadratic model <InlineMath math="m"/> among all steps <InlineMath math="p"/> with{" "}
                            <InlineMath math="\lVert p\rVert \le \lVert d\rVert"/>.
                        </p>
                        <p>
                            <strong>Proof.</strong> <InlineMath math="H + \lambda I"/> is positive definite, so{" "}
                            <InlineMath math="d"/> is the unique minimizer of{" "}
                            <InlineMath math="m(p) + \lambda\lVert p\rVert^2"/>. For every{" "}
                            <InlineMath math="p"/> with <InlineMath math="\lVert p\rVert \le \lVert d\rVert"/>,
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> <InlineMath math="D = I"/>, <InlineMath math="\lambda > 0"/>이고{" "}
                            <InlineMath math="(H + \lambda I)d = -b"/>라고 하자. <InlineMath math="d"/>는{" "}
                            <InlineMath math="\lVert p\rVert \le \lVert d\rVert"/>인 모든 스텝 <InlineMath math="p"/> 가운데 이차 모델{" "}
                            <InlineMath math="m"/>을 최소로 한다.
                        </p>
                        <p>
                            <strong>증명.</strong> <InlineMath math="H + \lambda I"/>는 positive definite이므로{" "}
                            <InlineMath math="d"/>는 <InlineMath math="m(p) + \lambda\lVert p\rVert^2"/>을 최소로 하는 유일한 점이다.{" "}
                            <InlineMath math="\lVert p\rVert \le \lVert d\rVert"/>인 모든 <InlineMath math="p"/>에 대해 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="\begin{aligned} m(p) + \lambda\lVert p\rVert^2 &\ge m(d) + \lambda\lVert d\rVert^2 \\[2pt] m(p) &\ge m(d) + \lambda\bigl(\lVert d\rVert^2 - \lVert p\rVert^2\bigr) \ge m(d) \end{aligned}"/>
                <Terms items={[
                    ["m", <T en={<>quadratic model <InlineMath math="F(x) + 2b^\top d + d^\top H d"/> of the cost</>} ko={<>cost의 이차 모델 <InlineMath math="F(x) + 2b^\top d + d^\top H d"/></>}/>],
                    ["p", t("any step that is not longer than d", "d보다 길지 않은 임의의 스텝")],
                    ["\\lambda", t("damping parameter", "damping parameter")],
                ]}/>
                <T
                    en={<p>
                        The parameter <InlineMath math="\lambda"/> thus sets the radius inside which the model is
                        trusted. In the eigenbasis of <InlineMath math="H"/> the squared length is{" "}
                        <InlineMath math="\sum_k \beta_k^2/(\mu_k + \lambda)^2"/>, with the eigenvalues{" "}
                        <InlineMath math="\mu_k"/> and the components <InlineMath math="\beta_k"/> of{" "}
                        <InlineMath math="b"/>, so the radius decreases as <InlineMath math="\lambda"/> grows.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        따라서 <InlineMath math="\lambda"/>는 모델을 신뢰하는 반지름을 정한다. <InlineMath math="H"/>의 eigenvector를 기저로 쓰면
                        스텝 길이의 제곱은 <InlineMath math="\sum_k \beta_k^2/(\mu_k + \lambda)^2"/>이다. <InlineMath math="\mu_k"/>는
                        eigenvalue, <InlineMath math="\beta_k"/>는 그 기저에서 본 <InlineMath math="b"/>의 성분이다.{" "}
                        <InlineMath math="\lambda"/>가 커지면 반지름은 줄어든다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>

            <h2>{t("Cholesky and QR", "Cholesky와 QR")}</h2>
            <T
                en={<p>
                    Each step solves a linear least-squares problem. Scale the rows by a square root of the
                    information matrices and stack them into a matrix <InlineMath math="A"/> and a vector{" "}
                    <InlineMath math="r"/>. The step then minimizes{" "}
                    <InlineMath math="\lVert Ad - r\rVert^2"/>. There are two standard factorizations:
                </p>}
                ko={<p>
                    매 스텝마다 선형 least-squares 문제를 하나 푼다. 각 행에 information matrix의 제곱근을 곱하고 쌓아 행렬 <InlineMath math="A"/>와
                    벡터 <InlineMath math="r"/>을 만들면, 스텝은 <InlineMath math="\lVert Ad - r\rVert^2"/>을 최소로 하는{" "}
                    <InlineMath math="d"/>다. 표준적인 분해는 두 가지다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \text{Cholesky:}\quad & A^\top A = H = LL^\top, && L\,y = A^\top r, \quad L^\top d = y \\[4pt] \text{QR:}\quad & A = Q\begin{bmatrix} R \\ 0 \end{bmatrix}, && R\,d = \bigl(Q^\top r\bigr)_{1:n} \end{aligned}"/>
            <Terms items={[
                ["A", <T en={<>new term: stacked rows <InlineMath math="\Omega_i^{1/2} J_i"/>, with <InlineMath math="m"/> rows and <InlineMath math="n"/> columns</>} ko={<>새로 추가된 항. <InlineMath math="\Omega_i^{1/2} J_i"/>를 쌓은 행렬. 행이 <InlineMath math="m"/>개, 열이 <InlineMath math="n"/>개다</>}/>],
                ["r", <T en={<>new term: stacked entries <InlineMath math="-\Omega_i^{1/2} e_i"/>, so that <InlineMath math="A^\top r = -b"/></>} ko={<>새로 추가된 항. <InlineMath math="-\Omega_i^{1/2} e_i"/>를 쌓은 벡터. <InlineMath math="A^\top r = -b"/>다</>}/>],
                ["L", t("new term: lower triangular Cholesky factor of H", "새로 추가된 항. H의 lower triangular Cholesky factor")],
                ["Q,\\ R", t("new term: orthogonal and upper triangular factor of A", "새로 추가된 항. A의 orthogonal factor와 upper triangular factor")],
                ["y", t("new term: intermediate vector of the two triangular solves", "새로 추가된 항. 삼각 연립방정식 두 개를 풀 때 거치는 중간 벡터")],
            ]}/>
            <T
                en={<>
                    <p>
                        Since <InlineMath math="A^\top A = R^\top R"/>, the factor <InlineMath math="R"/> equals{" "}
                        <InlineMath math="L^\top"/> up to the signs of its rows. The methods differ in cost and
                        accuracy. For a dense matrix with <InlineMath math="m \gg n"/>, forming and factorizing{" "}
                        <InlineMath math="H"/> takes about <InlineMath math="mn^2"/> operations and Householder QR about{" "}
                        <InlineMath math="2mn^2"/>. On the other hand, forming <InlineMath math="A^\top A"/> squares
                        the condition number. An example is the matrix
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="A^\top A = R^\top R"/>이므로 <InlineMath math="R"/>은 행의 부호를 제외하면{" "}
                        <InlineMath math="L^\top"/>과 같다. 두 방법은 계산량과 정확도에서 차이가 난다. dense 행렬에서 <InlineMath math="m \gg n"/>이면{" "}
                        <InlineMath math="H"/>를 만들어 분해하는 데 약 <InlineMath math="mn^2"/>번, Householder QR에는 약{" "}
                        <InlineMath math="2mn^2"/>번의 연산이 필요하다. 반면 <InlineMath math="A^\top A"/>를 만들면 condition number가 제곱이 된다.
                        다음 행렬이 그 예다.
                    </p>
                </>}
            />
            <BlockMath math="A = \begin{bmatrix} 1 & 1 \\ \varepsilon & 0 \\ 0 & \varepsilon \end{bmatrix}, \qquad A^\top A = \begin{bmatrix} 1 + \varepsilon^2 & 1 \\ 1 & 1 + \varepsilon^2 \end{bmatrix}"/>
            <Terms items={[
                ["\\varepsilon", <T en={<>a small number. For <InlineMath math="\varepsilon = 10^{-8}"/>, <InlineMath math="1 + \varepsilon^2"/> is rounded to 1 in double precision</>} ko={<>작은 수. <InlineMath math="\varepsilon = 10^{-8}"/>이면 double precision에서 <InlineMath math="1 + \varepsilon^2"/>은 1로 반올림된다</>}/>],
                ["A", <T en={<>a matrix of rank 2 with condition number about <InlineMath math="\sqrt2/\varepsilon"/></>} ko={<>rank가 2이고 condition number가 약 <InlineMath math="\sqrt2/\varepsilon"/>인 행렬</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        With <InlineMath math="\varepsilon = 10^{-8}"/> the computed <InlineMath math="A^\top A"/> is
                        singular and Cholesky fails, while QR of <InlineMath math="A"/> returns the solution{" "}
                        <InlineMath math="(1, 1)"/> for <InlineMath math="r = (2, \varepsilon, \varepsilon)"/> with an
                        error below <InlineMath math="10^{-7}"/>. In SLAM each measurement involves only a few
                        variables, <InlineMath math="H"/> is sparse, and its conditioning is usually moderate once the
                        gauge is fixed. The solver of this repository therefore uses Cholesky on the normal
                        equations, as most pose-graph solvers do. Square Root SAM (Dellaert &amp; Kaess, 2006)
                        develops both factorizations for SLAM.
                    </p>
                    <p>
                        For a sparse <InlineMath math="H"/> the <strong>elimination order</strong> decides the cost.
                        Eliminating a variable connects all variables that it shares a residual with, and each new
                        connection is a block of <InlineMath math="L"/> that was zero in <InlineMath math="H"/>, called{" "}
                        <strong>fill-in</strong>. Consider one variable connected to four others, each of size 1.
                        If it is eliminated first, the other four become mutually connected and{" "}
                        <InlineMath math="L"/> has 15 nonzero entries, which is the dense count. If it is eliminated
                        last, no fill-in arises and <InlineMath math="L"/> has 9. The page{" "}
                        <PageLink slug="variable_ordering"/> compares elimination orders on larger graphs.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="\varepsilon = 10^{-8}"/>이면 계산된 <InlineMath math="A^\top A"/>는 singular여서 Cholesky가
                        실패한다. 반면 <InlineMath math="A"/>를 QR로 분해하면 <InlineMath math="r = (2, \varepsilon, \varepsilon)"/>의 해{" "}
                        <InlineMath math="(1, 1)"/>을 <InlineMath math="10^{-7}"/>보다 작은 오차로 얻는다. SLAM에서는 측정 하나에 변수 몇 개만 들어가므로{" "}
                        <InlineMath math="H"/>가 sparse하고, gauge를 고정하면 condition number도 대체로 크지 않다. 그래서 이 저장소의 solver는 대부분의 pose
                        graph solver와 같이 normal equation에 Cholesky를 쓴다. Square Root SAM(Dellaert &amp; Kaess, 2006)은 두 분해를 모두 SLAM에
                        적용했다.
                    </p>
                    <p>
                        <InlineMath math="H"/>가 sparse할 때 계산량은 <strong>elimination order</strong>에 달려 있다. 변수 하나를 소거하면 그 변수와
                        residual을 공유하던 변수들이 모두 서로 연결된다. 새 연결마다 <InlineMath math="H"/>에서는 0이던 블록이{" "}
                        <InlineMath math="L"/>에 생기는데, 이를 <strong>fill-in</strong>이라고 한다. 크기가 1인 변수 하나가 다른 변수 네 개와 연결된 경우를 보자.
                        그 변수를 먼저 소거하면 나머지 네 개가 모두 서로 연결되어 <InlineMath math="L"/>의 0이 아닌 원소가 15개, 즉 dense일 때와 같아진다. 마지막에 소거하면
                        fill-in이 없고 9개다. 더 큰 그래프에서 소거 순서를 비교한 내용은 <PageLink slug="variable_ordering"/> 페이지에 있다.
                    </p>
                </>}
            />

            <h2>{t("Variables on a Manifold", "Manifold 위의 변수")}</h2>
            <T
                en={<p>
                    A rotation is not an element of a vector space. The sum of two rotation matrices is not a rotation
                    matrix, and a rotation matrix in space has nine entries but three degrees of freedom. The step is
                    therefore computed in a vector space of the right dimension and applied by a{" "}
                    <strong>retraction</strong>, a smooth map that takes the current value and an increment to a new
                    value on the manifold. The page <PageLink slug="lie_groups"/> derives the exponential used here:
                </p>}
                ko={<p>
                    회전은 vector space의 원소가 아니다. rotation matrix 둘을 더하면 rotation matrix가 아니며, 3차원의 rotation matrix는 원소가 아홉 개지만
                    자유도는 셋이다. 그래서 차원이 맞는 vector space에서 스텝을 구하고 <strong>retraction</strong>으로 적용한다. retraction은 현재 값과 증분을
                    받아 manifold 위의 새 값을 내는 매끄러운 함수다. 여기서 쓰는 exponential은 <PageLink slug="lie_groups"/> 페이지에서 유도한다.
                </p>}
            />
            <BlockMath math="\begin{gathered} x \boxplus 0 = x, \qquad R \boxplus \delta = R\,\exp\bigl([\delta]_\times\bigr), \\[6pt] J_i = \left.\frac{\partial\, e_i(x \boxplus \delta)}{\partial \delta}\right|_{\delta = 0}, \qquad H d = -b, \qquad x \leftarrow x \boxplus d \end{gathered}"/>
            <Terms items={[
                ["\\boxplus", t("new term: the retraction. For an ordinary vector it is addition", "새로 추가된 항. retraction. 보통의 벡터에서는 덧셈이다")],
                ["\\delta", t("new term: increment, with as many components as the variable has degrees of freedom", "새로 추가된 항. 증분. 성분의 수가 변수의 자유도와 같다")],
                ["R", t("new term: a rotation matrix", "새로 추가된 항. rotation matrix")],
                ["[\\delta]_\\times", t("new term: skew-symmetric matrix of the rotation vector δ. Its matrix exponential is the rotation about δ by the angle |δ|", "새로 추가된 항. rotation vector δ의 skew-symmetric matrix. 그 matrix exponential은 δ를 축으로 |δ|만큼 도는 회전이다")],
                ["J_i", t("Jacobian of the residual with respect to the increment, at zero", "residual을 증분으로 미분한 Jacobian. 증분이 0일 때의 값이다")],
                ["H,\\ b,\\ d", t("normal equations built from these Jacobians, and their solution", "이 Jacobian으로 만든 normal equation과 그 해")],
            ]}/>
            <T
                en={<>
                    <p>
                        The normal equations keep their form, and <InlineMath math="H"/> has the size of the increment,
                        3 × 3 for a rotation instead of a singular 9 × 9 matrix. Residuals that contain angles need the
                        same care: the difference must be wrapped to <InlineMath math="[-\pi, \pi)"/>.
                    </p>
                    <p>
                        <strong>Example.</strong> Two compasses report the headings 170° and −170° with equal
                        accuracy. The arithmetic mean is 0°, the opposite of the correct answer. Least squares with
                        wrapped residuals starts at 170°, where the residuals are{" "}
                        <InlineMath math="(0°, 20°)"/>. The step is their mean, 10°, and the result is 180°, where the
                        residuals <InlineMath math="(-10°, 10°)"/> balance. For planar poses this repository updates{" "}
                        <InlineMath math="(x, y, \theta)"/> by addition and wraps the heading.
                    </p>
                </>}
                ko={<>
                    <p>
                        normal equation의 형태는 그대로다. <InlineMath math="H"/>의 크기는 증분의 차원과 같아서, 회전이라면 singular인 9 × 9 행렬 대신 3 × 3
                        행렬이 된다. 각도가 들어간 residual에서도 주의할 점이 있다. 각도의 차를 <InlineMath math="[-\pi, \pi)"/>로 wrap해야 한다.
                    </p>
                    <p>
                        <strong>예제.</strong> 정확도가 같은 나침반 두 개가 heading을 170°와 −170°로 보고했다. 산술 평균은 0°로, 옳은 답과 정반대다. residual을
                        wrap하는 least squares를 170°에서 시작하면 residual은 <InlineMath math="(0°, 20°)"/>다. 스텝은 그 평균인 10°이고 결과는
                        180°다. 이때 residual <InlineMath math="(-10°, 10°)"/>이 균형을 이룬다. 이 저장소에서는 평면 pose{" "}
                        <InlineMath math="(x, y, \theta)"/>를 덧셈으로 갱신하고 heading을 wrap한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Local method.</strong> Both methods find a stationary point near the initial guess. The
                        cost of a SLAM problem generally has several local minima, so the initial guess matters.</li>
                    <li><strong>Convergence rate.</strong> Near the minimum, Gauss-Newton converges quadratically if
                        the residuals vanish there, and linearly otherwise, with a rate that depends on the omitted
                        second-order sum. LM behaves the same once <InlineMath math="\lambda"/> has become small.</li>
                    <li><strong>Monotonicity.</strong> With fixed weights, the cost of LM never increases.
                        Gauss-Newton gives no such guarantee and can diverge.</li>
                    <li><strong>Singular systems.</strong> If the measurements do not determine all variables,{" "}
                        <InlineMath math="H"/> is singular and Gauss-Newton has no unique step. In a pose graph
                        without a fixed pose this is the gauge freedom. Damping makes the matrix invertible, but the
                        undetermined directions remain undetermined, and <InlineMath math="H^{-1}"/> does not exist as
                        a covariance.</li>
                    <li><strong>Cost per iteration.</strong> Linearization is linear in the number of measurements. A
                        dense factorization takes <InlineMath math="n^3/3"/> operations for{" "}
                        <InlineMath math="n"/> unknowns. A sparse one is linear in the number of poses for a chain and
                        grows with the fill-in when loops are closed. A rejected LM trial repeats only the
                        factorization and the evaluation of <InlineMath math="F"/>.</li>
                </ul>}
                ko={<ul>
                    <li><strong>국소적인 방법이다.</strong> 두 방법 모두 initial guess 근처의 stationary point를 찾는다. SLAM 문제의 cost에는 일반적으로
                        local minimum이 여러 개 있으므로 initial guess가 중요하다.</li>
                    <li><strong>수렴 속도.</strong> 최솟값에서 residual이 0이면 Gauss-Newton은 그 근처에서 quadratic convergence를 보인다. 0이 아니면 linear
                        convergence이고, 속도는 생략한 이차 미분의 합에 달려 있다. LM도 <InlineMath math="\lambda"/>가 작아진 뒤에는 같다.</li>
                    <li><strong>단조성.</strong> weight가 고정되어 있으면 LM의 cost는 증가하지 않는다. Gauss-Newton에는 이런 보장이 없고 발산할 수 있다.</li>
                    <li><strong>Singular한 경우.</strong> 측정만으로 모든 변수가 정해지지 않으면 <InlineMath math="H"/>가 singular이고 Gauss-Newton의 스텝은
                        유일하지 않다. pose를 하나도 고정하지 않은 pose graph의 gauge freedom이 그런 경우다. damping을 더하면 행렬은 invertible이 되지만, 정해지지 않은
                        방향은 여전히 정해지지 않는다. 이때 covariance <InlineMath math="H^{-1}"/>은 존재하지 않는다.</li>
                    <li><strong>반복 한 번의 계산량.</strong> 선형화는 측정의 수에 비례한다. dense 분해는 미지수가 <InlineMath math="n"/>개일 때{" "}
                        <InlineMath math="n^3/3"/>번의 연산이 필요하다. sparse 분해의 계산량은 pose가 한 줄로 이어진 그래프에서는 pose의 수에 비례하고, loop closure가
                        있으면 fill-in만큼 늘어난다. LM에서 스텝이 거부되면 분해와 <InlineMath math="F"/> 계산만 다시 한다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The solver receives a list of variables, each with its value, the dimension of its increment and
                    its retraction, and a list of residuals, each with the variables it involves, its information
                    matrix and a function that returns <InlineMath math="e_i"/> and its Jacobians.{" "}
                    <InlineMath math="H"/> is stored as a table of blocks, one per pair of variables that share a
                    residual. Gauss-Newton is the special case in which <InlineMath math="\lambda = 0"/> and every
                    step is accepted.
                </p>}
                ko={<p>
                    solver는 변수의 목록과 residual의 목록을 받는다. 변수에는 값과 증분의 차원, retraction이 있고, residual에는 관련된 변수와 information matrix,{" "}
                    <InlineMath math="e_i"/>와 Jacobian을 계산하는 함수가 있다. <InlineMath math="H"/>는 residual을 공유하는 변수 쌍마다 블록 하나를 두는
                    표로 저장한다. <InlineMath math="\lambda = 0"/>으로 두고 모든 스텝을 받아들이면 Gauss-Newton이 된다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Linearize all residuals and sum the normal equations. The weight{" "}
                        <InlineMath math="w_i"/> is 1 for ordinary least squares. Robust loss functions compute it from
                        the current residual, which gives iteratively reweighted least squares.</li>
                    <li>Factorize the damped matrix by Cholesky. A pivot that is not positive shows that the matrix is
                        not positive definite. The damping is then raised and the factorization repeated.</li>
                    <li>Apply the step with the retraction of each variable and evaluate the cost with the same
                        weights. The step is accepted only if the cost decreases.</li>
                    <li>Stop when the step is shorter than <InlineMath math="\varepsilon"/>. Near the minimum the cost
                        changes by less than its rounding error, so a test on the cost alone would be unreliable, and
                        a very small <InlineMath math="\varepsilon"/> leads to rejected steps instead of a better
                        result. The default is <InlineMath math="10^{-8}"/>.</li>
                    <li>After an accepted step, lower <InlineMath math="\lambda"/>, so that the final iterations are
                        almost Gauss-Newton steps, and linearize again.</li>
                    <li>After a rejected step, <InlineMath math="H"/> and <InlineMath math="b"/> remain valid because
                        the estimate has not moved. Only <InlineMath math="\lambda"/> changes.</li>
                </ol>}
                ko={<ol>
                    <li>모든 residual을 선형화하고 normal equation을 합산한다. 보통의 least squares에서 weight <InlineMath math="w_i"/>는 1이다. robust
                        loss function을 쓰면 현재 residual에서 weight를 계산하며, 이것이 iteratively reweighted least squares다.</li>
                    <li>damping을 더한 행렬을 Cholesky로 분해한다. pivot이 양수가 아니면 positive definite가 아니라는 뜻이므로 damping을 높이고 다시 분해한다.</li>
                    <li>변수마다 자신의 retraction으로 스텝을 적용하고, 같은 weight로 cost를 계산한다. cost가 줄었을 때만 스텝을 받아들인다.</li>
                    <li>스텝이 <InlineMath math="\varepsilon"/>보다 짧으면 멈춘다. 최솟값 근처에서는 cost의 변화가 반올림 오차보다 작아서 cost만으로는 판정하기 어렵다.{" "}
                        <InlineMath math="\varepsilon"/>을 지나치게 작게 잡으면 결과는 나아지지 않고 거부되는 스텝만 늘어난다. 기본값은{" "}
                        <InlineMath math="10^{-8}"/>이다.</li>
                    <li>스텝을 받아들였으면 <InlineMath math="\lambda"/>를 낮추고 다시 선형화한다. 그래서 마지막 반복은 Gauss-Newton 스텝과 거의 같다.</li>
                    <li>스텝을 거부했으면 추정이 움직이지 않았으므로 <InlineMath math="H"/>와 <InlineMath math="b"/>를 그대로 쓴다.{" "}
                        <InlineMath math="\lambda"/>만 바꾼다.</li>
                </ol>}
            />

            <h2>{t("Where Gauss-Newton Diverges", "Gauss-Newton이 발산하는 경우")}</h2>
            <T
                en={<p>
                    A robot moves along a wall, and its position along the wall is <InlineMath math="x"/>. A landmark
                    lies at <InlineMath math="x = 0"/>, 1 m away from the line of motion. The robot measures the angle
                    between the perpendicular to the wall and the landmark and obtains 0, so the correct answer is{" "}
                    <InlineMath math="x = 0"/>. Residual, Jacobian and Gauss-Newton step are
                </p>}
                ko={<p>
                    로봇이 벽을 따라 움직이고, 벽을 따라 잰 위치가 <InlineMath math="x"/>다. landmark는 <InlineMath math="x = 0"/>에서 이동 경로로부터 1 m 떨어진
                    곳에 있다. 로봇이 벽의 수직 방향과 landmark 사이의 각도를 재서 0을 얻었다면 옳은 답은 <InlineMath math="x = 0"/>이다. residual과 Jacobian,
                    Gauss-Newton 스텝은 다음과 같다.
                </p>}
            />
            <BlockMath math="e(x) = -\arctan x, \qquad J = -\frac{1}{1 + x^2}, \qquad x^+ = x - \frac{e}{J} = x - (1 + x^2)\arctan x"/>
            <Terms items={[
                ["x,\\ x^+", t("position before and after one step, in m", "스텝 전과 후의 위치. 단위는 m다")],
                ["e", t("measured angle 0 minus predicted angle", "측정한 각도 0에서 예측한 각도를 뺀 값")],
                ["J", t("derivative of the residual, which falls quickly with the distance", "residual의 미분. 거리가 멀수록 빠르게 작아진다")],
            ]}/>
            <table>
                <thead><tr>
                    <th>{t("iteration", "반복")}</th>
                    <th>{t("GN from 1", "GN, 1에서 시작")}</th>
                    <th>{t("GN from 1.5", "GN, 1.5에서 시작")}</th>
                    <th>{t("LM from 1.5 (λ₀ = 1)", "LM, 1.5에서 시작 (λ₀ = 1)")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>0</td><td>1</td><td>1.5</td><td>1.5</td></tr>
                    <tr><td>1</td><td>−0.5708</td><td>−1.694</td><td>−0.0970</td></tr>
                    <tr><td>2</td><td>0.1169</td><td>2.321</td><td>−0.0083</td></tr>
                    <tr><td>3</td><td>−0.0011</td><td>−5.114</td><td>−0.0001</td></tr>
                    <tr><td>4</td><td>8·10⁻¹⁰</td><td>32.30</td><td>{"< 10⁻⁴"}</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    The angle can never exceed 90°, but the linear model does not know this. Far from the landmark the
                    slope is small and the model predicts that a long step is needed. The iteration alternates between{" "}
                    <InlineMath math="x"/> and <InlineMath math="-x"/> where{" "}
                    <InlineMath math="2x = (1 + x^2)\arctan x"/>, at <InlineMath math="|x| \approx 1.3917"/>. It
                    converges inside and diverges outside. From 1.5, the first step raises the cost{" "}
                    <InlineMath math="e^2"/> from 0.966 to 1.076, which LM would reject. With{" "}
                    <InlineMath math="\lambda = 1"/> and <InlineMath math="D = \operatorname{diag}(H)"/> the first step
                    is half as long, and the iteration converges.
                </p>}
                ko={<p>
                    각도는 90°를 넘을 수 없지만 선형 모델에는 이 사실이 들어 있지 않다. landmark에서 멀면 기울기가 작아서, 모델은 먼 거리를 움직여야 한다고 예측한다.{" "}
                    <InlineMath math="2x = (1 + x^2)\arctan x"/>인 <InlineMath math="|x| \approx 1.3917"/>에서는{" "}
                    <InlineMath math="x"/>와 <InlineMath math="-x"/>를 번갈아 오간다. 그보다 안쪽에서 시작하면 수렴하고 바깥에서 시작하면 발산한다. 1.5에서 시작하면 첫
                    스텝에서 cost <InlineMath math="e^2"/>이 0.966에서 1.076으로 커지며, LM이라면 이 스텝을 거부한다.{" "}
                    <InlineMath math="\lambda = 1"/>, <InlineMath math="D = \operatorname{diag}(H)"/>이면 첫 스텝의 길이가 절반이 되고, 이 반복은
                    수렴한다.
                </p>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        A robot with a known heading measures the directions to four landmarks, with a standard
                        deviation of 0.03 rad. The unknown is its position. Gauss-Newton and Levenberg-Marquardt start
                        at the same point. The yellow robot stands at the true position, and the translucent robots
                        show the current iterates. The thin lines are the measured directions drawn back from the
                        landmarks. Without errors they would meet at the robot.
                    </p>
                    <p>
                        From the far start, the first step lowers the cost and the second one raises it, after which
                        Gauss-Newton leaves the map. LM rejects several trials, raises <InlineMath math="\lambda"/> and
                        reaches (1.50, 4.45) with a cost of 0.93. There, <InlineMath math="H^{-1}"/> gives standard
                        deviations of 0.07 m and 0.10 m, and the distance of 0.055 m to the true position is within
                        them. From the near start both methods take almost the same steps. The second floor shows for
                        every cell whether Gauss-Newton converges when started there.
                    </p>
                </>}
                ko={<>
                    <p>
                        heading을 아는 로봇이 landmark 네 개의 방향을 표준편차 0.03 rad로 측정한다. 미지수는 로봇의 위치다. Gauss-Newton과
                        Levenberg-Marquardt를 같은 점에서 시작한다. 노란 로봇은 실제 위치에 있고, 비쳐 보이는 로봇은 각 방법의 현재 추정이다. 가는 직선은 측정한 방향을
                        landmark에서 거꾸로 그은 것이다. 오차가 없다면 모두 로봇의 위치에서 만난다.
                    </p>
                    <p>
                        먼 시작점에서는 첫 스텝에서 cost가 줄고 둘째 스텝에서 커지며, 그 뒤로 Gauss-Newton은 지도를 벗어난다. LM은 여러 번 시도를 거부하고{" "}
                        <InlineMath math="\lambda"/>를 높인 끝에 (1.50, 4.45)에 도달한다. 이때 cost는 0.93이다. 여기서 구한{" "}
                        <InlineMath math="H^{-1}"/>의 표준편차는 0.07 m와 0.10 m이고, 실제 위치와의 거리 0.055 m는 그보다 작다. 가까운 시작점에서는 두 방법의 스텝이
                        거의 같다. 바닥을 바꾸면 각 셀에서 시작한 Gauss-Newton이 수렴하는지 볼 수 있다.
                    </p>
                </>}
            />
            <CanvasFigure label={t("Gauss-Newton and Levenberg-Marquardt on bearings to four landmarks", "landmark 네 개의 방향으로 비교한 Gauss-Newton과 Levenberg-Marquardt")}>
                <LeastSquaresDemo/>
            </CanvasFigure>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The solver is part of the core module and contains nothing specific to SLAM. The eliminations are
                    written out instead of calling a library, so Python and C++ perform the same operations in the
                    same order and return identical doubles. The second file is the example of the demo.
                </p>}
                ko={<p>
                    solver는 core 모듈에 있으며 SLAM에 특화된 내용은 없다. 라이브러리를 부르지 않고 소거를 직접 작성했기 때문에, Python과 C++은 같은 연산을 같은 순서로
                    수행하고 비트까지 같은 값을 낸다. 나머지 파일은 데모의 예제다.
                </p>}
            />
            <CodeTabs tabs={[
                {
                    label: "python", lang: "python",
                    files: [
                        file("python/slam/core/least_squares.py", pySolver),
                        file("python/slam/foundations/nonlinear_least_squares.py", pyExample),
                    ],
                },
                {
                    label: "c++", lang: "cpp",
                    files: [
                        file("cpp/include/slam/core/least_squares.hpp", cppHeader),
                        file("cpp/src/core/least_squares.cpp", cppSolver),
                        file("cpp/src/foundations/nonlinear_least_squares.cpp", cppExample),
                    ],
                },
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    K. Levenberg,{" "}
                    <a href="https://doi.org/10.1090/qam/10666" target="_blank" rel="noopener noreferrer"><em>A Method for
                    the Solution of Certain Non-Linear Problems in Least Squares</em></a>, Quarterly of Applied
                    Mathematics 2(2):164–168, 1944 — the damped normal equations.
                </li>
                <li>
                    D. W. Marquardt,{" "}
                    <a href="https://doi.org/10.1137/0111030" target="_blank" rel="noopener noreferrer"><em>An Algorithm for
                    Least-Squares Estimation of Nonlinear Parameters</em></a>, Journal of the Society for Industrial and
                    Applied Mathematics 11(2):431–441, 1963 — scaling by the diagonal and the adaptation of the
                    damping.
                </li>
                <li>
                    F. Dellaert, M. Kaess,{" "}
                    <a href="https://doi.org/10.1177/0278364906072768" target="_blank" rel="noopener noreferrer"><em>Square
                    Root SAM: Simultaneous Localization and Mapping via Square Root Information Smoothing</em></a>,
                    International Journal of Robotics Research 25(12):1181–1203, 2006 — Cholesky, QR and elimination
                    orders for SLAM.
                </li>
                <li>
                    F. Dellaert, M. Kaess,{" "}
                    <a href="https://doi.org/10.1561/2300000043" target="_blank" rel="noopener noreferrer"><em>Factor Graphs
                    for Robot Perception</em></a>, Foundations and Trends in Robotics 6(1–2):1–139, 2017 — MAP inference,
                    sparse elimination and optimization on manifolds.
                </li>
                <li>
                    C. Hertzberg, R. Wagner, U. Frese, L. Schröder,{" "}
                    <a href="https://doi.org/10.1016/j.inffus.2011.08.003" target="_blank" rel="noopener noreferrer"><em>Integrating
                    Generic Sensor Fusion Algorithms with Sound State Representations through Encapsulation of
                    Manifolds</em></a>, Information Fusion 14(1):57–77, 2013 — the operator ⊞ and least squares with it.
                </li>
            </ol>
        </>
    )
}

export default NonlinearLeastSquaresPage
