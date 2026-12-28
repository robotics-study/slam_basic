import {Layer, Shape, Stage} from "react-konva";
import {T, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import Proof from "../../components/math/Proof";
import CanvasFigure from "../../components/CanvasFigure";
import PageLink from "../../components/PageLink";
import {useCanvasColors} from "../../libs/useTheme";

// foundations 섹션 소개 — 뒤의 모든 섹션이 쓰는 Gaussian 계산을 모은다. 정적 피겨: range와
// bearing의 오차가 Cartesian 좌표에서 이루는 타원 (본문 예제의 숫자 그대로).

const RANGE = 5;
const [COS, SIN] = [0.8, 0.6];
const [SIGMA_R, SIGMA_B] = [0.05, 0.03];
// 실제 크기로는 보이지 않으므로 타원만 이만큼 키워 그린다. 캡션에 적어 둔다.
const ZOOM = 5;

const PolarErrorFigure = () => {
    const colors = useCanvasColors();
    const t = useTr();
    const [w, h, px] = [300, 240, 52];
    const [ox, oy] = [24, h - 26];
    const [lx, ly] = [ox + RANGE * COS * px, oy - RANGE * SIN * px];
    return (
        <figure className="m-0 my-4">
            <Stage width={w} height={h} listening={false}>
                <Layer>
                    <Shape stroke={colors.muted} strokeWidth={1.4} dash={[5, 4]} sceneFunc={(ctx, shape) => {
                        ctx.beginPath();
                        ctx.moveTo(ox, oy);
                        ctx.lineTo(lx, ly);
                        ctx.fillStrokeShape(shape);
                    }}/>
                    <Shape fill={colors.accent} opacity={0.3} sceneFunc={(ctx, shape) => {
                        ctx.beginPath();
                        ctx.ellipse(lx, ly, SIGMA_R * ZOOM * px, RANGE * SIGMA_B * ZOOM * px,
                            -Math.atan2(SIN, COS), 0, 2 * Math.PI);
                        ctx.fillStrokeShape(shape);
                    }}/>
                    <Shape fill={colors.accent} sceneFunc={(ctx, shape) => {
                        for (const [x, y, r] of [[ox, oy, 6], [lx, ly, 3]]) {
                            ctx.beginPath();
                            ctx.arc(x, y, r, 0, 2 * Math.PI);
                            ctx.fillStrokeShape(shape);
                        }
                    }}/>
                </Layer>
            </Stage>
            <figcaption className="text-xs text-muted text-center mt-1 block">
                {t("one-sigma ellipse of the example, enlarged five times",
                   "예제의 1σ 타원. 다섯 배로 키워 그렸다")}
            </figcaption>
        </figure>
    );
};

const Foundations = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The later sections each present one family of estimators. This section contains what they share:
                    the statement of the SLAM problem, the calculus of Gaussian errors, and the numerical method that
                    solves the resulting optimization problems. Its pages are theory pages. They define and derive a
                    tool and demonstrate it, but most of them contain no estimator that runs on a sensor stream.
                </p>}
                ko={<p>
                    뒤의 섹션들은 각각 한 계열의 추정기를 다룬다. 이 섹션에는 그 추정기들이 공통으로 쓰는 내용을 모았다. SLAM 문제의 정의, Gaussian 오차의 계산,
                    그리고 거기서 나오는 최적화 문제를 푸는 수치 방법이다. 이 섹션의 페이지는 이론 페이지다. 도구를 정의하고 유도하고 데모로 보여 주지만, 대부분은 센서 데이터를
                    받아 실행되는 추정기를 담지 않는다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<>
                    <p>
                        A robot reports how far it moved and what its sensors measured. Both reports contain errors.
                        To combine them, an estimator needs a <strong>motion model</strong>{" "}
                        <InlineMath math="p(x_t \mid x_{t-1}, u_t)"/>, which states how the pose changes under a
                        command, a <strong>measurement model</strong> <InlineMath math="p(z_t \mid x_t, m)"/>, which
                        states what the sensor reads at a pose, and a rule that turns many such statements into one
                        estimate.
                    </p>
                    <p>
                        On this site both models are, with few exceptions, a deterministic function plus a Gaussian
                        error. Three operations on Gaussians are therefore needed everywhere: passing an error through
                        a function, removing a variable that is not of interest, and fixing a variable that has been
                        observed. They are derived below.
                    </p>
                </>}
                ko={<>
                    <p>
                        로봇은 자신이 얼마나 움직였는지와 센서로 무엇을 측정했는지를 보고한다. 두 값에는 모두 오차가 있다. 이들을 결합하려면 추정기에 세 가지가 필요하다. 명령에 따라 pose가
                        어떻게 변하는지 나타내는 <strong>motion model</strong> <InlineMath math="p(x_t \mid x_{t-1}, u_t)"/>,
                        어떤 pose에서 센서가 무엇을 읽는지 나타내는 <strong>measurement model</strong>{" "}
                        <InlineMath math="p(z_t \mid x_t, m)"/>, 그리고 이런 식 여러 개로부터 하나의 추정을 얻는 규칙이다.
                    </p>
                    <p>
                        이 사이트의 두 모델은 몇몇 예외를 빼면 모두 결정적인 함수에 Gaussian 오차를 더한 것이다. 그래서 Gaussian에 대한 세 가지 연산이 어디에서나 쓰인다. 오차를 함수에
                        통과시키는 연산, 관심 없는 변수를 없애는 연산, 관측한 변수의 값을 고정하는 연산이다. 아래에서 차례로 유도한다.
                    </p>
                </>}
            />

            <h2>{t("Gaussian Errors and Their Covariance", "Gaussian 오차와 covariance")}</h2>
            <T
                en={<p>A random vector with a Gaussian distribution has the density</p>}
                ko={<p>Gaussian 분포를 따르는 확률 벡터의 밀도는 다음과 같다.</p>}
            />
            <BlockMath math="p(x) = \frac{1}{\sqrt{\det(2\pi\Sigma)}}\, \exp\Bigl(-\tfrac12\,(x-\mu)^\top \Sigma^{-1} (x-\mu)\Bigr)"/>
            <Terms items={[
                ["x", <T en={<>a random vector of dimension <InlineMath math="n"/></>} ko={<><InlineMath math="n"/>차원 확률 벡터</>}/>],
                ["\\mu", t("new term: the mean", "새로 추가된 항. 평균")],
                ["\\Sigma", <T en={<>new term: the covariance matrix <InlineMath math="E[(x-\mu)(x-\mu)^\top]"/>, symmetric and positive definite</>} ko={<>새로 추가된 항. covariance 행렬 <InlineMath math="E[(x-\mu)(x-\mu)^\top]"/>. symmetric positive definite다</>}/>],
                ["\\Sigma^{-1}", <T en={<>the information matrix, written <InlineMath math="\Omega"/> on many pages</>} ko={<>information matrix. 여러 페이지에서 <InlineMath math="\Omega"/>로 쓴다</>}/>],
            ]}/>
            <T
                en={<p>
                    The exponent contains the squared <strong>Mahalanobis distance</strong>{" "}
                    <InlineMath math="(x-\mu)^\top\Sigma^{-1}(x-\mu)"/>, the squared distance from the mean measured in
                    standard deviations. Points of equal density form an ellipsoid. Its axes are the eigenvectors of{" "}
                    <InlineMath math="\Sigma"/>, and the half-axes of the one-sigma ellipsoid are the square roots of
                    the eigenvalues. The logarithm of the density is a quadratic function of <InlineMath math="x"/>.
                    For this reason, finding the most probable value of a Gaussian model is a least-squares problem,
                    which is the subject of the page <PageLink slug="nonlinear_least_squares"/>.
                </p>}
                ko={<p>
                    지수에는 <strong>Mahalanobis distance</strong>의 제곱{" "}
                    <InlineMath math="(x-\mu)^\top\Sigma^{-1}(x-\mu)"/>이 들어 있다. 평균에서 떨어진 거리를 표준편차 단위로 재서 제곱한 값이다. 밀도가 같은
                    점들은 타원체를 이룬다. 축의 방향은 <InlineMath math="\Sigma"/>의 eigenvector이고, 1σ 타원체의 반축 길이는 eigenvalue의
                    제곱근이다. 밀도의 로그는 <InlineMath math="x"/>의 이차 함수다. 그래서 Gaussian 모델에서 확률이 가장 높은 값을 찾는 일은 least-squares
                    문제가 된다. 이 내용은 <PageLink slug="nonlinear_least_squares"/> 페이지에서 다룬다.
                </p>}
            />

            <h2>{t("Propagating an Error Through a Function", "함수를 통과한 오차")}</h2>
            <T
                en={<p>
                    Let <InlineMath math="y = f(x)"/> with <InlineMath math="x \sim \mathcal N(\mu, \Sigma)"/>. If{" "}
                    <InlineMath math="f"/> is linear, <InlineMath math="y"/> is Gaussian. If it is not, replace it by its
                    first-order expansion at the mean, <InlineMath math="f(x) \approx f(\mu) + J(x - \mu)"/>. Then
                </p>}
                ko={<p>
                    <InlineMath math="x \sim \mathcal N(\mu, \Sigma)"/>이고 <InlineMath math="y = f(x)"/>라고 하자.{" "}
                    <InlineMath math="f"/>가 선형이면 <InlineMath math="y"/>도 Gaussian이다. 선형이 아니면 평균에서 1차로 전개한{" "}
                    <InlineMath math="f(x) \approx f(\mu) + J(x - \mu)"/>로 바꾼다. 그러면 다음을 얻는다.
                </p>}
            />
            <BlockMath math="\begin{aligned} E[y] &\approx f(\mu), \\[4pt] \Sigma_y &= E\bigl[(y - E[y])(y - E[y])^\top\bigr] \approx E\bigl[J(x-\mu)(x-\mu)^\top J^\top\bigr] = J\,\Sigma\,J^\top \end{aligned}"/>
            <Terms items={[
                ["f", t("new term: the function that the uncertain quantity passes through", "새로 추가된 항. 불확실한 값이 통과하는 함수")],
                ["J", <T en={<>new term: Jacobian <InlineMath math="\partial f / \partial x"/>, evaluated at <InlineMath math="\mu"/></>} ko={<>새로 추가된 항. <InlineMath math="\mu"/>에서 계산한 Jacobian <InlineMath math="\partial f / \partial x"/></>}/>],
                ["\\Sigma_y", <T en={<>new term: covariance of <InlineMath math="y"/></>} ko={<>새로 추가된 항. <InlineMath math="y"/>의 covariance</>}/>],
                ["\\mu,\\ \\Sigma", <T en={<>mean and covariance of <InlineMath math="x"/></>} ko={<><InlineMath math="x"/>의 평균과 covariance</>}/>],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> A landmark is seen at range <InlineMath math="r = 5"/> m and bearing{" "}
                    <InlineMath math="\beta"/> with <InlineMath math="\cos\beta = 0.8"/> and{" "}
                    <InlineMath math="\sin\beta = 0.6"/>. The standard deviations are{" "}
                    <InlineMath math="\sigma_r = 0.05"/> m and <InlineMath math="\sigma_\beta = 0.03"/> rad. The position
                    relative to the robot is <InlineMath math="f(r, \beta) = (r\cos\beta,\ r\sin\beta) = (4, 3)"/>, and
                    its covariance is
                </p>}
                ko={<p>
                    <strong>예제.</strong> landmark를 거리 <InlineMath math="r = 5"/> m, bearing <InlineMath math="\beta"/>에서
                    관측했고 <InlineMath math="\cos\beta = 0.8"/>, <InlineMath math="\sin\beta = 0.6"/>이다. 표준편차는{" "}
                    <InlineMath math="\sigma_r = 0.05"/> m, <InlineMath math="\sigma_\beta = 0.03"/> rad다. 로봇에 대한 위치는{" "}
                    <InlineMath math="f(r, \beta) = (r\cos\beta,\ r\sin\beta) = (4, 3)"/>이고 covariance는 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} J = \begin{bmatrix} \cos\beta & -r\sin\beta \\ \sin\beta & r\cos\beta \end{bmatrix} = \begin{bmatrix} 0.8 & -3 \\ 0.6 & 4 \end{bmatrix}, \\[6pt] \Sigma_y = J \begin{bmatrix} 0.0025 & 0 \\ 0 & 0.0009 \end{bmatrix} J^\top = \begin{bmatrix} 0.0097 & -0.0096 \\ -0.0096 & 0.0153 \end{bmatrix} \end{gathered}"/>
            <Terms items={[
                ["r,\\ \\beta", t("measured range and bearing", "측정한 거리와 bearing")],
                ["J", <T en={<>Jacobian of <InlineMath math="f"/>. The first column belongs to the range, the second to the bearing</>} ko={<><InlineMath math="f"/>의 Jacobian. 첫 열은 거리, 둘째 열은 bearing에 해당한다</>}/>],
                ["\\Sigma_y", t("covariance of the position, in m²", "위치의 covariance. 단위는 m²")],
            ]}/>
            <CanvasFigure label={t("A range and bearing measurement in Cartesian coordinates", "Cartesian 좌표로 옮긴 range와 bearing 측정")} tight>
                <PolarErrorFigure/>
            </CanvasFigure>
            <T
                en={<p>
                    The eigenvalues of <InlineMath math="\Sigma_y"/> are 0.0025 along the beam and 0.0225 across it,
                    which are standard deviations of 0.05 m and <InlineMath math="r\sigma_\beta = 0.15"/> m. The bearing
                    error grows with the distance and dominates here. The formula is first-order. It is accurate while{" "}
                    <InlineMath math="f"/> is nearly linear over a few standard deviations. It is inaccurate for a
                    large heading error, because the exact distribution of the positions is then curved.
                </p>}
                ko={<p>
                    <InlineMath math="\Sigma_y"/>의 eigenvalue는 빔 방향이 0.0025, 그에 수직인 방향이 0.0225다. 표준편차로는 0.05 m와{" "}
                    <InlineMath math="r\sigma_\beta = 0.15"/> m다. bearing 오차의 영향은 거리에 비례해 커지며 여기서는 거리 오차보다 크다. 이 식은 1차
                    근사다. 표준편차의 몇 배 범위에서 <InlineMath math="f"/>가 선형에 가까우면 정확하다. heading 오차가 크면 위치의 실제 분포가 휘어지므로 잘 맞지 않는다.
                </p>}
            />

            <h2>{t("Marginal and Conditional of a Gaussian", "Gaussian의 marginal과 conditional")}</h2>
            <T
                en={<p>
                    Split a Gaussian vector into two parts <InlineMath math="a"/> and <InlineMath math="b"/>. The{" "}
                    <strong>marginal</strong> <InlineMath math="p(b)"/> describes <InlineMath math="b"/> when{" "}
                    <InlineMath math="a"/> is unknown. The <strong>conditional</strong>{" "}
                    <InlineMath math="p(b \mid a)"/> describes <InlineMath math="b"/> when the value of{" "}
                    <InlineMath math="a"/> has been observed. Both are Gaussian. The covariance of the marginal is a
                    block of <InlineMath math="\Sigma"/>, and the information matrix of the conditional is a block of{" "}
                    <InlineMath math="\Omega"/>. The other two combinations require an inversion:
                </p>}
                ko={<p>
                    Gaussian 벡터를 두 부분 <InlineMath math="a"/>와 <InlineMath math="b"/>로 나눈다. <strong>marginal</strong>{" "}
                    <InlineMath math="p(b)"/>는 <InlineMath math="a"/>를 모를 때의 <InlineMath math="b"/>를 나타내고,{" "}
                    <strong>conditional</strong> <InlineMath math="p(b \mid a)"/>는 <InlineMath math="a"/>의 값을 관측했을 때의{" "}
                    <InlineMath math="b"/>를 나타낸다. 둘 다 Gaussian이다. marginal의 covariance는 <InlineMath math="\Sigma"/>의 블록이고,
                    conditional의 information matrix는 <InlineMath math="\Omega"/>의 블록이다. 나머지 두 조합에서는 역행렬을 계산해야 한다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \Sigma = \begin{bmatrix} \Sigma_{aa} & \Sigma_{ab} \\ \Sigma_{ba} & \Sigma_{bb} \end{bmatrix}, \qquad \Omega = \Sigma^{-1} = \begin{bmatrix} \Omega_{aa} & \Omega_{ab} \\ \Omega_{ba} & \Omega_{bb} \end{bmatrix} \\[8pt] \begin{aligned} \operatorname{cov}(b) &= \Sigma_{bb}, & \operatorname{cov}(b)^{-1} &= \Omega_{bb} - \Omega_{ba}\Omega_{aa}^{-1}\Omega_{ab} \\[4pt] \operatorname{cov}(b \mid a) &= \Sigma_{bb} - \Sigma_{ba}\Sigma_{aa}^{-1}\Sigma_{ab}, & \operatorname{cov}(b \mid a)^{-1} &= \Omega_{bb} \end{aligned} \end{gathered}"/>
            <Terms items={[
                ["\\Sigma_{aa},\\ \\Sigma_{ab},\\ \\Sigma_{ba},\\ \\Sigma_{bb}", t("new term: blocks of the covariance", "새로 추가된 항. covariance의 블록")],
                ["\\Omega_{aa},\\ \\Omega_{ab},\\ \\Omega_{ba},\\ \\Omega_{bb}", t("new term: blocks of the information matrix, in general not the inverses of the covariance blocks", "새로 추가된 항. information matrix의 블록. 일반적으로 covariance 블록의 역행렬이 아니다")],
                ["\\operatorname{cov}(b)", <T en={<>covariance of the marginal <InlineMath math="p(b)"/></>} ko={<>marginal <InlineMath math="p(b)"/>의 covariance</>}/>],
                ["\\operatorname{cov}(b \\mid a)", <T en={<>covariance of the conditional <InlineMath math="p(b \mid a)"/>. It does not depend on the observed value</>} ko={<>conditional <InlineMath math="p(b \mid a)"/>의 covariance. 관측한 값에는 의존하지 않는다</>}/>],
            ]}/>
            <Proof title={t("Proof", "증명")}>
                <T
                    en={<p>
                        Write <InlineMath math="\delta_a = a - \mu_a"/> and <InlineMath math="\delta_b = b - \mu_b"/>.
                        Subtract from <InlineMath math="\delta_b"/> the part that is predicted from{" "}
                        <InlineMath math="\delta_a"/>:
                    </p>}
                    ko={<p>
                        <InlineMath math="\delta_a = a - \mu_a"/>, <InlineMath math="\delta_b = b - \mu_b"/>로 쓴다.{" "}
                        <InlineMath math="\delta_b"/>에서 <InlineMath math="\delta_a"/>로 예측되는 부분을 뺀다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} e &= \delta_b - \Sigma_{ba}\Sigma_{aa}^{-1}\delta_a, \\[4pt] E[e\,\delta_a^\top] &= \Sigma_{ba} - \Sigma_{ba}\Sigma_{aa}^{-1}\Sigma_{aa} = 0, \\[4pt] E[e\,e^\top] &= \Sigma_{bb} - \Sigma_{ba}\Sigma_{aa}^{-1}\Sigma_{ab} \end{aligned}"/>
                <Terms items={[
                    ["e", <T en={<>new term: the part of <InlineMath math="b"/> that is uncorrelated with <InlineMath math="a"/></>} ko={<>새로 추가된 항. <InlineMath math="b"/>에서 <InlineMath math="a"/>와 상관이 없는 부분</>}/>],
                    ["\\delta_a,\\ \\delta_b", t("deviations of the two parts from their means", "두 부분이 각자의 평균에서 벗어난 양")],
                    ["\\mu_a,\\ \\mu_b", t("means of the two parts", "두 부분의 평균")],
                ]}/>
                <T
                    en={<>
                        <p>
                            <InlineMath math="e"/> and <InlineMath math="\delta_a"/> are linear functions of one
                            Gaussian vector and uncorrelated, so they are independent. Observing{" "}
                            <InlineMath math="a"/> leaves the distribution of <InlineMath math="e"/> unchanged, and{" "}
                            <InlineMath math="b"/> equals <InlineMath math="e"/> plus a known shift. The conditional is
                            therefore Gaussian with the covariance of <InlineMath math="e"/> and the mean{" "}
                            <InlineMath math="\mu_b + \Sigma_{ba}\Sigma_{aa}^{-1}(a - \mu_a)"/>. The covariance of the
                            marginal is <InlineMath math="\Sigma_{bb}"/> by definition.
                        </p>
                        <p>
                            For the information matrices, regard the exponent as a function of{" "}
                            <InlineMath math="b"/> with <InlineMath math="a"/> fixed. Its quadratic term is{" "}
                            <InlineMath math="-\tfrac12\delta_b^\top\Omega_{bb}\delta_b"/>, so the conditional has the
                            information matrix <InlineMath math="\Omega_{bb}"/>. Together with the first part this is
                            the identity{" "}
                            <InlineMath math="\Omega_{bb}^{-1} = \Sigma_{bb} - \Sigma_{ba}\Sigma_{aa}^{-1}\Sigma_{ab}"/>.
                            It holds for every positive definite matrix and its inverse, so the two may be exchanged,
                            which gives{" "}
                            <InlineMath math="\Sigma_{bb}^{-1} = \Omega_{bb} - \Omega_{ba}\Omega_{aa}^{-1}\Omega_{ab}"/>.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="e"/>와 <InlineMath math="\delta_a"/>는 같은 Gaussian 벡터의 선형 함수이고 상관이 없으므로 서로 독립이다.{" "}
                            <InlineMath math="a"/>를 관측해도 <InlineMath math="e"/>의 분포는 그대로고, <InlineMath math="b"/>는{" "}
                            <InlineMath math="e"/>에 알려진 값을 더한 것이다. 따라서 conditional은 Gaussian이며, covariance는{" "}
                            <InlineMath math="e"/>의 covariance이고 평균은{" "}
                            <InlineMath math="\mu_b + \Sigma_{ba}\Sigma_{aa}^{-1}(a - \mu_a)"/>다. marginal의 covariance는 정의에 따라{" "}
                            <InlineMath math="\Sigma_{bb}"/>다.
                        </p>
                        <p>
                            information matrix는 <InlineMath math="a"/>를 고정하고 지수를 <InlineMath math="b"/>의 함수로 보아 구한다. 이차항이{" "}
                            <InlineMath math="-\tfrac12\delta_b^\top\Omega_{bb}\delta_b"/>이므로 conditional의 information
                            matrix는 <InlineMath math="\Omega_{bb}"/>다. 앞의 결과와 합치면 등식{" "}
                            <InlineMath math="\Omega_{bb}^{-1} = \Sigma_{bb} - \Sigma_{ba}\Sigma_{aa}^{-1}\Sigma_{ab}"/>를 얻는다. 이
                            등식은 모든 positive definite 행렬과 그 역행렬에 대해 성립하므로 둘의 역할을 바꿀 수 있고, 그러면{" "}
                            <InlineMath math="\Sigma_{bb}^{-1} = \Omega_{bb} - \Omega_{ba}\Omega_{aa}^{-1}\Omega_{ab}"/>가 된다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<p>
                    <strong>Example on a line.</strong> A robot position <InlineMath math="x"/> has variance 1, and a
                    landmark is measured relative to it with an independent error <InlineMath math="v"/> of variance 1,
                    so <InlineMath math="l = x + z + v"/> with a known reading <InlineMath math="z"/>. In the order{" "}
                    <InlineMath math="(x, l)"/>,
                </p>}
                ko={<p>
                    <strong>직선 위의 예제.</strong> 로봇의 위치 <InlineMath math="x"/>의 분산이 1이고, landmark를 로봇에 대해 측정할 때 분산이 1인 독립적인 오차{" "}
                    <InlineMath math="v"/>가 있다고 하자. 측정값 <InlineMath math="z"/>는 알고 있으므로{" "}
                    <InlineMath math="l = x + z + v"/>다. <InlineMath math="(x, l)"/> 순서로 쓰면 다음과 같다.
                </p>}
            />
            <BlockMath math="\Sigma = \begin{bmatrix} 1 & 1 \\ 1 & 2 \end{bmatrix}, \qquad \Omega = \Sigma^{-1} = \begin{bmatrix} 2 & -1 \\ -1 & 1 \end{bmatrix}"/>
            <Terms items={[
                ["\\Sigma", <T en={<>joint covariance, with <InlineMath math="\operatorname{var}(l) = 1 + 1"/> and <InlineMath math="\operatorname{cov}(x, l) = \operatorname{var}(x) = 1"/></>} ko={<>joint covariance. <InlineMath math="\operatorname{var}(l) = 1 + 1"/>이고 <InlineMath math="\operatorname{cov}(x, l) = \operatorname{var}(x) = 1"/>이다</>}/>],
                ["\\Omega", t("joint information matrix", "joint information matrix")],
            ]}/>
            <T
                en={<>
                    <p>
                        The marginal variance of the landmark is 2. The information matrix gives the inverse of the
                        same number, <InlineMath math="1 - (-1)\cdot\tfrac12\cdot(-1) = \tfrac12"/>. If the landmark
                        position becomes known, the variance of the robot position is{" "}
                        <InlineMath math="1 - 1\cdot\tfrac12\cdot1 = \tfrac12"/>, which the information matrix shows
                        directly as <InlineMath math="1/\Omega_{xx} = \tfrac12"/>. Its mean moves by half of the
                        landmark's deviation from its own mean. Learning about the landmark corrects the robot only
                        because the two are correlated.
                    </p>
                    <p>
                        The two parametrizations divide the later sections. A filter removes the old pose at every
                        step, which costs nothing in the covariance, and <PageLink slug="ekf_slam"/> stores{" "}
                        <InlineMath math="\Sigma"/>. The information matrices of independent measurements add up, and
                        the sum stays sparse as long as nothing is marginalized.{" "}
                        <PageLink section="graph_based">Graph-based SLAM</PageLink> therefore stores{" "}
                        <InlineMath math="\Omega"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        landmark의 marginal 분산은 2다. information matrix로 계산하면{" "}
                        <InlineMath math="1 - (-1)\cdot\tfrac12\cdot(-1) = \tfrac12"/>로 그 역수가 나온다. landmark의 위치를 알게 되면 로봇 위치의
                        분산은 <InlineMath math="1 - 1\cdot\tfrac12\cdot1 = \tfrac12"/>이 되고, information matrix에서는{" "}
                        <InlineMath math="1/\Omega_{xx} = \tfrac12"/>로 바로 읽을 수 있다. 로봇 위치의 평균은 landmark가 자기 평균에서 벗어난 양의 절반만큼
                        옮겨진다. landmark에 대한 정보로 로봇의 위치가 보정되는 것은 둘이 상관되어 있기 때문이다.
                    </p>
                    <p>
                        뒤의 섹션은 둘 가운데 무엇을 저장하는지에 따라 나뉜다. 필터는 스텝마다 이전 pose를 없애는데, covariance에서는 이 연산에 계산이 필요 없다.{" "}
                        <PageLink slug="ekf_slam"/>은 <InlineMath math="\Sigma"/>를 저장한다. 독립인 측정의 information matrix는 서로 더해지고,
                        marginalize하지 않는 한 그 합은 sparse하게 유지된다. 그래서{" "}
                        <PageLink section="graph_based">graph-based SLAM</PageLink>은 <InlineMath math="\Omega"/>를 저장한다.
                    </p>
                </>}
            />

            <h2>{t("Pages in This Section", "이 섹션의 페이지")}</h2>
            <T
                en={<ul>
                    <li><strong><PageLink slug="slam_problem"/></strong>: online and full SLAM as posteriors of a dynamic
                        Bayes network, front end and back end, map types, and the growth of the dead-reckoning
                        error.</li>
                    <li><strong><PageLink slug="motion_models"/></strong>: the distribution of the next pose from
                        noisy velocities and from odometry, its covariance, and the calibration of the wheels.</li>
                    <li><strong><PageLink slug="range_models"/></strong>: the likelihood of a range scan at a pose, with
                        the beam model, its parameters from EM, the likelihood field and the scan correlation.</li>
                    <li><strong><PageLink slug="lie_groups"/></strong>: the exponential, the adjoint and the Jacobians
                        of rotations and poses, and the covariance of a pose.</li>
                    <li><strong><PageLink slug="nonlinear_least_squares"/></strong>: the maximum a posteriori estimate as
                        a least-squares problem, and its solution by Gauss-Newton and Levenberg-Marquardt, also for
                        variables that contain rotations.</li>
                    <li><strong><PageLink slug="trajectory_evaluation"/></strong>: the errors by which trajectories and maps are
                        compared, the alignment they need, and a test of the reported covariance.</li>
                </ul>}
                ko={<ul>
                    <li><strong><PageLink slug="slam_problem"/></strong>: dynamic Bayes network의 posterior로 정의한 online SLAM과
                        full SLAM, front end와 back end, 지도의 종류, dead reckoning 오차의 증가.</li>
                    <li><strong><PageLink slug="motion_models"/></strong>: noise가 있는 속도와 odometry에서 구한 다음 pose의
                        분포와 covariance, 그리고 바퀴의 calibration.</li>
                    <li><strong><PageLink slug="range_models"/></strong>: 어떤 pose에서 range 스캔이 나올 likelihood. beam model과 EM으로
                        구한 parameter, likelihood field, scan correlation을 다룬다.</li>
                    <li><strong><PageLink slug="lie_groups"/></strong>: 회전과 pose의 exponential, adjoint, Jacobian, 그리고 pose의
                        covariance.</li>
                    <li><strong><PageLink slug="nonlinear_least_squares"/></strong>: maximum a posteriori 추정을
                        least-squares 문제로 바꾸고 Gauss-Newton과 Levenberg-Marquardt로 푸는 방법. 회전이 들어 있는 변수도 다룬다.</li>
                    <li><strong><PageLink slug="trajectory_evaluation"/></strong>: trajectory와 지도를 비교할 때 쓰는 오차, 그에 필요한 정렬, 추정기가 출력한
                        covariance의 검정.</li>
                </ul>}
            />

            <h2>{t("References", "References")}</h2>
            <ol>
                <li>
                    S. Thrun, W. Burgard, D. Fox,{" "}
                    <a href="https://mitpress.mit.edu/9780262201629/probabilistic-robotics/" target="_blank" rel="noopener noreferrer">
                        <em>Probabilistic Robotics</em>
                    </a>,
                    MIT Press, 2005 — Ch. 2 and 3: probability, and Gaussians in moments and canonical parametrization.
                </li>
                <li>
                    T. D. Barfoot,{" "}
                    <a href="https://doi.org/10.1017/9781009299909" target="_blank" rel="noopener noreferrer">
                        <em>State Estimation for Robotics</em>
                    </a>,
                    2nd ed., Cambridge University Press, 2024 — Ch. 2: joint, marginal and conditional Gaussians and
                    their passage through nonlinear functions.
                </li>
                <li>
                    R. C. Smith, P. Cheeseman,{" "}
                    <a href="https://doi.org/10.1177/027836498600500404" target="_blank" rel="noopener noreferrer">
                        <em>On the Representation and Estimation of Spatial Uncertainty</em>
                    </a>,
                    International Journal of Robotics Research 5(4):56–68, 1986 — first-order propagation of errors
                    through chains of relative poses.
                </li>
            </ol>
        </>
    )
}

export default Foundations
