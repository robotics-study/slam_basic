import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import EliminationDemo from "../../../components/panels/graph/EliminationDemo";
import pyImpl from "../../../../../python/slam/graph_based/variable_ordering.py?raw";
import cppImpl from "../../../../../cpp/src/graph_based/variable_ordering.cpp?raw";

const PSEUDOCODE = `function Solve(linear factors, graph G):
    order = MinimumDegree(G)
    for v in order:                                   # 1
        rows  = all factors that contain x_v
        S     = the other variables in these rows
        [R_v T d; 0 A' b'] = QR of rows, x_v first    # 2
        net  += (R_v, T, d)
        factors = factors - rows + (A', b')           # 3
    for v in reversed order:                          # 4
        x_v = inv(R_v) (d - T x_S)
    return x

function MinimumDegree(G):
    while G is not empty:                             # 5
        v = the variable with the fewest neighbors
        append v to the order
        link all neighbors of v to each other, remove v
    return order`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const VariableOrderingPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Every iteration of a graph-based back end solves one sparse linear system. The time this takes
                    depends on the order in which the variables are eliminated, although the solution does not. Square
                    Root SAM (Dellaert &amp; Kaess, 2006) describes the elimination as an operation on the factor graph
                    and applies orders known from sparse linear algebra to SLAM. This page derives the elimination of
                    one variable, determines which blocks of the factor become nonzero, and compares orders on a chain,
                    a loop and a grid.
                </p>}
                ko={<p>
                    graph-based back end는 반복할 때마다 sparse한 선형 시스템을 하나 푼다. 해는 변수를 소거하는 순서와 무관하지만, 푸는 데 걸리는 시간은 순서에 따라
                    달라진다. Square Root SAM(Dellaert &amp; Kaess, 2006)은 소거를 factor graph에 대한 연산으로 설명하고, sparse linear algebra에서
                    쓰던 소거 순서를 SLAM에 적용했다. 이 페이지에서는 변수 하나를 소거하는 식을 유도하고, factor의 어느 블록이 0이 아니게 되는지 밝힌 뒤, chain, loop,
                    grid에서 소거 순서를 비교한다.
                </p>}
            />

            <h2>{t("Elimination of One Variable", "변수 하나의 소거")}</h2>
            <T
                en={<p>
                    <strong>Given</strong> is the linearized problem of one iteration, that is, a set of linear factors
                    with unit covariance. Stacked, they form the matrix <InlineMath math="A"/> and the vector{" "}
                    <InlineMath math="b"/> (see <PageLink slug="nonlinear_least_squares"/>).{" "}
                    <strong>Sought</strong> is the maximum of the density
                </p>}
                ko={<p>
                    <strong>주어진 것</strong>은 한 번의 반복에서 선형화한 문제, 곧 공분산이 단위 행렬인 선형 factor들이다. 이를 쌓으면 행렬{" "}
                    <InlineMath math="A"/>와 벡터 <InlineMath math="b"/>가 된다(<PageLink slug="nonlinear_least_squares"/> 참고).{" "}
                    <strong>구하는 것</strong>은 다음 density를 최대로 하는 <InlineMath math="x"/>다.
                </p>}
            />
            <BlockMath math="p(x) \;\propto\; \prod_i \exp\Bigl(-\tfrac12\lVert A_i x - b_i\rVert^2\Bigr) \;=\; \exp\Bigl(-\tfrac12\lVert Ax - b\rVert^2\Bigr)"/>
            <Terms items={[
                ["x", t("all variables, here the updates of poses and landmarks", "모든 변수. 여기서는 pose와 landmark의 증분")],
                ["A_i,\\ b_i", <T en={<>rows of factor <InlineMath math="i"/>, scaled by the square root of its information matrix. Only the blocks of its variables are nonzero</>} ko={<>information matrix의 제곱근을 곱한 factor <InlineMath math="i"/>의 행. 그 factor에 들어 있는 변수의 블록만 0이 아니다</>}/>],
                ["A,\\ b", t("all rows stacked", "모든 행을 쌓은 행렬과 벡터")],
            ]}/>
            <T
                en={<p>
                    To eliminate the variable <InlineMath math="x_v"/>, collect the rows that contain it. Let{" "}
                    <InlineMath math="S_v"/> be the set of the other variables in these rows. Write the collected rows
                    as <InlineMath math="[\,F \;\; G \mid c\,]"/>, with the columns of <InlineMath math="x_v"/> in{" "}
                    <InlineMath math="F"/> and those of <InlineMath math="S_v"/> in <InlineMath math="G"/>. A QR
                    factorization that stops after the columns of <InlineMath math="F"/> gives
                </p>}
                ko={<p>
                    변수 <InlineMath math="x_v"/>를 소거하려면 먼저 이 변수가 들어 있는 행을 모은다. 이 행들에 있는 다른 변수의 집합을{" "}
                    <InlineMath math="S_v"/>라 하자. 모은 행을 <InlineMath math="[\,F \;\; G \mid c\,]"/>로 쓴다.{" "}
                    <InlineMath math="F"/>는 <InlineMath math="x_v"/>의 열, <InlineMath math="G"/>는 <InlineMath math="S_v"/>의 열이다. QR 분해를{" "}
                    <InlineMath math="F"/>의 열까지만 하면 다음을 얻는다.
                </p>}
            />
            <BlockMath math="Q_v^\top \begin{bmatrix} F & G & c \end{bmatrix} = \begin{bmatrix} R_v & T_v & d_v \\ 0 & \tilde A & \tilde b \end{bmatrix}"/>
            <Terms items={[
                ["F,\\ G,\\ c", <T en={<>new term: rows that contain <InlineMath math="x_v"/>, split into the columns of <InlineMath math="x_v"/>, the columns of <InlineMath math="S_v"/> and the right-hand side</>} ko={<>새로 추가된 항. <InlineMath math="x_v"/>가 있는 행을 <InlineMath math="x_v"/>의 열, <InlineMath math="S_v"/>의 열, 우변으로 나눈 것</>}/>],
                ["Q_v", t("new term: orthogonal matrix", "새로 추가된 항. orthogonal 행렬")],
                ["R_v", <T en={<>new term: upper triangular, invertible if the rows determine <InlineMath math="x_v"/> for given <InlineMath math="x_{S_v}"/></>} ko={<>새로 추가된 항. upper triangular 행렬. <InlineMath math="x_{S_v}"/>가 주어졌을 때 이 행들로 <InlineMath math="x_v"/>가 정해지면 invertible이다</>}/>],
                ["T_v,\\ d_v", <T en={<>new term: the rest of the upper rows</>} ko={<>새로 추가된 항. 위쪽 행의 나머지 부분</>}/>],
                ["\\tilde A,\\ \\tilde b", <T en={<>new term: rows that no longer contain <InlineMath math="x_v"/></>} ko={<>새로 추가된 항. <InlineMath math="x_v"/>가 없어진 행</>}/>],
            ]}/>
            <T
                en={<p>An orthogonal matrix preserves lengths, so the product of the collected factors splits into two:</p>}
                ko={<p>orthogonal 행렬은 길이를 보존하므로, 모은 factor의 곱은 둘로 나뉜다.</p>}
            />
            <BlockMath math="\begin{aligned} \lVert F x_v + G x_{S_v} - c\rVert^2 = {}& \underbrace{\lVert R_v x_v + T_v x_{S_v} - d_v\rVert^2}_{\text{conditional}} \\ &+ \underbrace{\lVert \tilde A\,x_{S_v} - \tilde b\rVert^2}_{\text{new factor}} \end{aligned}"/>
            <Terms items={[
                ["x_v,\\ x_{S_v}", <T en={<>eliminated variable and its neighbors in the graph</>} ko={<>소거하는 변수와 그래프에서 이웃한 변수</>}/>],
                ["R_v,\\ T_v,\\ d_v,\\ \\tilde A,\\ \\tilde b", t("blocks of the partial QR factorization above", "위의 부분 QR 분해에서 나온 블록")],
            ]}/>
            <T
                en={<p>
                    For every value of <InlineMath math="x_{S_v}"/> the first term reaches zero at one{" "}
                    <InlineMath math="x_v"/>, and its integral over <InlineMath math="x_v"/> does not depend on{" "}
                    <InlineMath math="x_{S_v}"/>. It is therefore, up to a constant, the negative logarithm of a
                    conditional density, and the second term carries all that the collected factors say about{" "}
                    <InlineMath math="x_{S_v}"/>:
                </p>}
                ko={<p>
                    첫 항은 <InlineMath math="x_{S_v}"/>의 값마다 어떤 한 <InlineMath math="x_v"/>에서 0이 되고, <InlineMath math="x_v"/>로 적분한 값은{" "}
                    <InlineMath math="x_{S_v}"/>와 무관하다. 따라서 이 항은 상수를 빼면 conditional density에 음의 로그를 취한 것이다. 모은 factor에 담긴{" "}
                    <InlineMath math="x_{S_v}"/>의 정보는 모두 둘째 항에 남는다.
                </p>}
            />
            <BlockMath math="p(x_v \mid x_{S_v}) = \mathcal N\bigl(R_v^{-1}(d_v - T_v x_{S_v}),\; (R_v^\top R_v)^{-1}\bigr)"/>
            <Terms items={[
                ["\\mathcal N(\\mu, \\Sigma)", t("Gaussian density with this mean and covariance", "mean과 covariance가 이와 같은 Gaussian density")],
                ["R_v,\\ T_v,\\ d_v", <T en={<>blocks found when <InlineMath math="x_v"/> was eliminated</>} ko={<><InlineMath math="x_v"/>를 소거할 때 얻은 블록</>}/>],
                ["x_{S_v}", <T en={<>neighbors of <InlineMath math="x_v"/> at that moment</>} ko={<>그때 <InlineMath math="x_v"/>의 이웃</>}/>],
            ]}/>
            <T
                en={<p>
                    The product <InlineMath math="\tilde A^\top\tilde A"/> is the Schur complement{" "}
                    <InlineMath math="G^\top G - G^\top F(F^\top F)^{-1}F^\top G"/> that the page{" "}
                    <PageLink slug="graphslam"/> derives for landmarks. QR computes a square root of it without forming
                    the products.
                </p>}
                ko={<p>
                    <InlineMath math="\tilde A^\top\tilde A"/>는 Schur complement{" "}
                    <InlineMath math="G^\top G - G^\top F(F^\top F)^{-1}F^\top G"/>와 같다. <PageLink slug="graphslam"/> 페이지에서 landmark에 대해
                    유도한 식이다. QR은 이 곱을 만들지 않고 제곱근을 바로 계산한다.
                </p>}
            />

            <h2>{t("The Bayes Net", "Bayes net")}</h2>
            <T
                en={<p>
                    Eliminating all variables in an order <InlineMath math="v_1, \dots, v_n"/> turns the factor graph
                    into a product of conditionals. A directed graph with an edge from every variable of{" "}
                    <InlineMath math="S_v"/> to <InlineMath math="v"/> represents it and is called a{" "}
                    <strong>Bayes net</strong>:
                </p>}
                ko={<p>
                    모든 변수를 <InlineMath math="v_1, \dots, v_n"/> 순서로 소거하면 factor graph는 conditional의 곱으로 바뀐다.{" "}
                    <InlineMath math="S_v"/>의 변수마다 <InlineMath math="v"/>로 향하는 edge를 둔 방향 그래프로 이 곱을 나타내며, 이를{" "}
                    <strong>Bayes net</strong>이라고 한다.
                </p>}
            />
            <BlockMath math="p(x) = \prod_{k=1}^{n} p(x_{v_k} \mid x_{S_{v_k}}) \;\propto\; \exp\Bigl(-\tfrac12\lVert R x - d\rVert^2\Bigr)"/>
            <Terms items={[
                ["v_k", <T en={<>variable eliminated in step <InlineMath math="k"/></>} ko={<><InlineMath math="k"/>번째로 소거한 변수</>}/>],
                ["S_{v_k}", t("its neighbors at that step, all eliminated later", "그때의 이웃. 모두 나중에 소거된다")],
                ["R", <T en={<>new term: rows <InlineMath math="[\,R_v \;\; T_v\,]"/> of all conditionals, stacked in the order of elimination</>} ko={<>새로 추가된 항. 모든 conditional의 행 <InlineMath math="[\,R_v \;\; T_v\,]"/>를 소거한 순서대로 쌓은 행렬</>}/>],
                ["d", <T en={<>new term: the vectors <InlineMath math="d_v"/>, stacked in the same order</>} ko={<>새로 추가된 항. <InlineMath math="d_v"/>를 같은 순서로 쌓은 벡터</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        With the columns in the order of elimination, <InlineMath math="R"/> is upper triangular,
                        because <InlineMath math="S_v"/> contains only variables eliminated after{" "}
                        <InlineMath math="v"/>. Each step multiplied the rows by an orthogonal matrix, so{" "}
                        <InlineMath math="R"/> is the triangular factor of the QR factorization of{" "}
                        <InlineMath math="A"/>, and with positive diagonal entries it equals{" "}
                        <InlineMath math="L^\top"/> of the Cholesky factorization{" "}
                        <InlineMath math="A^\top A = LL^\top"/>. Both methods thus have the same pattern of nonzero
                        blocks, and one order serves both. They differ in accuracy, because Cholesky works with{" "}
                        <InlineMath math="A^\top A"/>, whose condition number is the square of that of{" "}
                        <InlineMath math="A"/>, and in cost, because QR takes about twice as many operations when a
                        variable has many more rows than columns.
                    </p>
                    <p>
                        The last conditional has no parents and gives the mean of <InlineMath math="x_{v_n}"/>. Going
                        backward, every <InlineMath math="x_v = R_v^{-1}(d_v - T_v x_{S_v})"/> uses only known values.
                        This is back substitution.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="S_v"/>에는 <InlineMath math="v"/>보다 나중에 소거되는 변수만 있으므로, 열을 소거한 순서로 놓으면{" "}
                        <InlineMath math="R"/>은 upper triangular다. 단계마다 행에 orthogonal 행렬을 곱했을 뿐이므로 <InlineMath math="R"/>은{" "}
                        <InlineMath math="A"/>를 QR 분해한 triangular factor다. diagonal을 양수로 잡으면 Cholesky 분해{" "}
                        <InlineMath math="A^\top A = LL^\top"/>의 <InlineMath math="L^\top"/>과 같다. 따라서 두 방법은 0이 아닌 블록의 위치가 같고, 한
                        방법에 좋은 순서는 다른 방법에도 좋다. 차이는 정확도와 계산량에 있다. Cholesky가 다루는 <InlineMath math="A^\top A"/>의 condition number는{" "}
                        <InlineMath math="A"/>의 제곱이다. 반면 변수의 열보다 행이 훨씬 많으면 QR의 연산이 약 두 배가 된다.
                    </p>
                    <p>
                        마지막 conditional에는 부모가 없으므로 <InlineMath math="x_{v_n}"/>의 mean이 바로 나온다. 거꾸로 거슬러 올라가면{" "}
                        <InlineMath math="x_v = R_v^{-1}(d_v - T_v x_{S_v})"/>에는 이미 구한 값만 들어간다. 이것이 back substitution이다.
                    </p>
                </>}
            />

            <h2>{t("Four Poses Solved by Hand", "손으로 푸는 pose 네 개")}</h2>
            <T
                en={<p>
                    A robot moves on a line and returns. The measured steps are 1, 1.1 and −0.9, and a loop closure
                    places the last pose 0.9 from the first. A prior sets <InlineMath math="x_0 = 0"/> with standard
                    deviation 0.5, and all other standard deviations are 1. The five factors are
                </p>}
                ko={<p>
                    로봇이 직선 위를 갔다가 되돌아온다. 측정한 이동은 차례로 1, 1.1, −0.9이고, loop closure는 마지막 pose가 첫 pose에서 0.9 떨어져 있다고 알려 준다.
                    prior는 표준편차 0.5로 <InlineMath math="x_0 = 0"/>이며 나머지 표준편차는 모두 1이다. factor 다섯 개는 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} 2x_0 = 0, \qquad x_1 - x_0 = 1, \qquad x_2 - x_1 = 1.1, \\ x_3 - x_2 = -0.9, \qquad x_3 - x_0 = 0.9 \end{gathered}"/>
            <Terms items={[
                ["x_0, \\dots, x_3", t("positions on the line, one scalar variable per pose", "직선 위의 위치. pose마다 스칼라 변수 하나다")],
                ["2x_0 = 0", t("the prior, divided by its standard deviation 0.5", "표준편차 0.5로 나눈 prior")],
            ]}/>
            <T
                en={<p>
                    Eliminate in the order <InlineMath math="x_1, x_3, x_0, x_2"/>. Two factors contain{" "}
                    <InlineMath math="x_1"/>, with coefficients 1 and −1. The normalized difference of the two rows
                    holds <InlineMath math="x_1"/>, and in their normalized sum it cancels:
                </p>}
                ko={<p>
                    <InlineMath math="x_1, x_3, x_0, x_2"/> 순서로 소거한다. <InlineMath math="x_1"/>이 들어 있는 factor는 둘이고 계수는 1과 −1이다. 두 행의
                    차를 <InlineMath math="\sqrt2"/>로 나누면 <InlineMath math="x_1"/>이 남고, 합을 <InlineMath math="\sqrt2"/>로 나누면{" "}
                    <InlineMath math="x_1"/>이 없어진다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \sqrt2\,x_1 - \tfrac{1}{\sqrt2}(x_0 + x_2) &= \tfrac{1 - 1.1}{\sqrt2} = -0.0707 \\ \tfrac{1}{\sqrt2}(x_2 - x_0) &= \tfrac{1 + 1.1}{\sqrt2} = 1.4849 \end{aligned}"/>
            <Terms items={[
                ["\\sqrt2,\\ -\\tfrac{1}{\\sqrt2}", <T en={<><InlineMath math="R_v"/> and the two entries of <InlineMath math="T_v"/> for <InlineMath math="v = x_1"/></>} ko={<><InlineMath math="v = x_1"/>일 때 <InlineMath math="R_v"/>와 <InlineMath math="T_v"/>의 두 원소</>}/>],
                ["1.4849", t("right-hand side of the new factor", "새 factor의 우변")],
            ]}/>
            <T
                en={<p>
                    The new factor says that <InlineMath math="x_2 - x_0 = 2.1"/> with variance 2, which is the sum of
                    the two steps with the sum of their variances. It links two poses that had no common factor, so it
                    is fill-in. In the same way <InlineMath math="x_3"/> leaves the conditional{" "}
                    <InlineMath math="\sqrt2\,x_3 - (x_0 + x_2)/\sqrt2 = 0"/> and the factor{" "}
                    <InlineMath math="(x_2 - x_0)/\sqrt2 = 1.2728"/>, which is{" "}
                    <InlineMath math="x_2 - x_0 = 1.8"/> with variance 2. It joins the same two poses and adds no
                    further block. Now <InlineMath math="x_0"/> occurs in the prior and in these two factors:
                </p>}
                ko={<p>
                    새 factor는 <InlineMath math="x_2 - x_0 = 2.1"/>이고 variance가 2라는 뜻이다. 두 이동을 더하고 variance도 더한 결과와 같다. 이 factor는 함께
                    들어간 factor가 없던 두 pose를 이으므로 fill-in이다. 마찬가지로 <InlineMath math="x_3"/>을 소거하면 conditional{" "}
                    <InlineMath math="\sqrt2\,x_3 - (x_0 + x_2)/\sqrt2 = 0"/>과 factor <InlineMath math="(x_2 - x_0)/\sqrt2 = 1.2728"/>이 나온다. 이
                    factor는 variance가 2인 <InlineMath math="x_2 - x_0 = 1.8"/>이며, 같은 두 pose를 잇기 때문에 블록이 더 늘지 않는다. 이제{" "}
                    <InlineMath math="x_0"/>은 prior와 이 두 factor에 들어 있다.
                </p>}
            />
            <BlockMath math="\begin{gathered} R_{x_0} = \sqrt{2^2 + \tfrac12 + \tfrac12} = 2.2361, \qquad T_{x_0} = \tfrac{-1/2 - 1/2}{2.2361} = -0.4472, \\ d_{x_0} = \tfrac{0 - 1.05 - 0.9}{2.2361} = -0.8721 \end{gathered}"/>
            <Terms items={[
                ["R_{x_0}", <T en={<>length of the column <InlineMath math="(2, -\tfrac{1}{\sqrt2}, -\tfrac{1}{\sqrt2})"/> of <InlineMath math="x_0"/></>} ko={<><InlineMath math="x_0"/>의 열 <InlineMath math="(2, -\tfrac{1}{\sqrt2}, -\tfrac{1}{\sqrt2})"/>의 길이</>}/>],
                ["T_{x_0},\\ d_{x_0}", <T en={<>products of the normalized column with the column of <InlineMath math="x_2"/> and with the right-hand side</>} ko={<>정규화한 이 열과 <InlineMath math="x_2"/>의 열, 우변의 내적</>}/>],
            ]}/>
            <T
                en={<p>
                    The two factors carry information <InlineMath math="\tfrac12 + \tfrac12 = 1"/> about{" "}
                    <InlineMath math="x_2"/>, and the elimination of <InlineMath math="x_0"/> leaves{" "}
                    <InlineMath math="1 - 0.4472^2 = 0.8"/>. Hence <InlineMath math="R_{x_2} = \sqrt{0.8} = 0.8944"/>{" "}
                    and <InlineMath math="d_{x_2} = 1.7441"/>. Back substitution gives{" "}
                    <InlineMath math="x_2 = 1.7441/0.8944 = 1.95"/>,{" "}
                    <InlineMath math="x_0 = (-0.8721 + 0.4472\cdot1.95)/2.2361 = 0"/>,{" "}
                    <InlineMath math="x_3 = 0.975"/> and <InlineMath math="x_1 = 0.925"/>. The value 1.95 is the mean
                    of the two measured distances 2.1 and 1.8. The order <InlineMath math="x_0, x_1, x_2, x_3"/> gives a
                    different <InlineMath math="R"/>, also with one fill-in entry, and the same solution.
                </p>}
                ko={<p>
                    두 factor에 담긴 <InlineMath math="x_2"/>의 information은 <InlineMath math="\tfrac12 + \tfrac12 = 1"/>이고,{" "}
                    <InlineMath math="x_0"/>을 소거하면 <InlineMath math="1 - 0.4472^2 = 0.8"/>이 남는다. 따라서{" "}
                    <InlineMath math="R_{x_2} = \sqrt{0.8} = 0.8944"/>, <InlineMath math="d_{x_2} = 1.7441"/>이다. back substitution을 하면{" "}
                    <InlineMath math="x_2 = 1.7441/0.8944 = 1.95"/>, <InlineMath math="x_0 = (-0.8721 + 0.4472\cdot1.95)/2.2361 = 0"/>,{" "}
                    <InlineMath math="x_3 = 0.975"/>, <InlineMath math="x_1 = 0.925"/>이다. 1.95는 측정한 두 거리 2.1과 1.8의 평균이다.{" "}
                    <InlineMath math="x_0, x_1, x_2, x_3"/> 순서로 소거하면 <InlineMath math="R"/>은 달라지지만 fill-in은 역시 하나이고 해도 같다.
                </p>}
            />

            <h2>{t("Which Blocks Become Nonzero", "0이 아니게 되는 블록")}</h2>
            <T
                en={<p>
                    The values are not needed to predict the pattern of <InlineMath math="R"/>. Let{" "}
                    <InlineMath math="\mathcal G"/> be the graph whose nodes are the variables and whose links join
                    variables with a common factor. Eliminating <InlineMath math="v"/> removes the node and links all
                    its neighbors to each other. The links that did not exist before are the fill-in. The final pattern
                    can be read from the original graph (Rose, Tarjan &amp; Lueker, 1976), if entries that cancel by
                    coincidence are counted as nonzero:
                </p>}
                ko={<p>
                    <InlineMath math="R"/>에서 0이 아닌 블록의 위치는 값을 계산하지 않아도 알 수 있다. 변수를 노드로 하고 같은 factor에 들어 있는 변수끼리 이은 그래프를{" "}
                    <InlineMath math="\mathcal G"/>라 하자. <InlineMath math="v"/>를 소거하면 이 노드가 없어지고 이웃들이 모두 서로 이어진다. 이때 새로 생긴 연결이
                    fill-in이다. 값이 우연히 상쇄되어 0이 되는 경우를 무시하면, 최종 위치는 원래 그래프에서 바로 읽을 수 있다(Rose, Tarjan &amp; Lueker, 1976).
                </p>}
            />
            <BlockMath math="\begin{gathered} R_{vu} \ne 0 \iff \mathcal G \text{ has a path from } v \text{ to } u \text{ whose inner nodes} \\ \text{are all eliminated before } v \end{gathered}"/>
            <Terms items={[
                ["R_{vu}", <T en={<>block in the row of <InlineMath math="v"/> and the column of a variable <InlineMath math="u"/> that is eliminated after <InlineMath math="v"/></>} ko={<><InlineMath math="v"/>의 행과, <InlineMath math="v"/>보다 나중에 소거되는 변수 <InlineMath math="u"/>의 열에 있는 블록</>}/>],
                ["\\mathcal G", t("new term: graph of the variables before any elimination. A direct link is a path without inner nodes", "새로 추가된 항. 소거하기 전 변수들의 그래프. 직접 이어진 연결은 중간 노드가 없는 path로 본다")],
            ]}/>
            <Proof title={t("Proof by induction over the eliminated variables", "소거한 변수의 수에 대한 귀납법 증명")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> After the variables of a set <InlineMath math="E"/> are eliminated,
                            two remaining variables <InlineMath math="u, w"/> are linked if and only if{" "}
                            <InlineMath math="\mathcal G"/> has a path between them with all inner nodes in{" "}
                            <InlineMath math="E"/>. The statement above follows with <InlineMath math="E"/> equal to
                            the variables before <InlineMath math="v"/>, since row <InlineMath math="v"/> has the
                            blocks of the neighbors that <InlineMath math="v"/> has at that moment.
                        </p>
                        <p>
                            <strong>Start.</strong> For <InlineMath math="E = \emptyset"/> the paths without inner nodes
                            are the links of <InlineMath math="\mathcal G"/>.
                        </p>
                        <p>
                            <strong>Step.</strong> Let the claim hold for <InlineMath math="E"/> and eliminate{" "}
                            <InlineMath math="v"/>. By the rule of elimination, <InlineMath math="u"/> and{" "}
                            <InlineMath math="w"/> are linked afterward if and only if they were linked before, or both
                            were linked to <InlineMath math="v"/>.
                        </p>
                        <ul>
                            <li>If they are linked, the claim for <InlineMath math="E"/> gives either a path through{" "}
                                <InlineMath math="E"/>, or one path from <InlineMath math="u"/> to{" "}
                                <InlineMath math="v"/> and one from <InlineMath math="v"/> to{" "}
                                <InlineMath math="w"/>. Joined, and with repeated parts removed, they form a path
                                through <InlineMath math="E \cup \{v\}"/>.</li>
                            <li>If there is a path through <InlineMath math="E \cup \{v\}"/>, it either avoids{" "}
                                <InlineMath math="v"/> or is divided by <InlineMath math="v"/> into two paths through{" "}
                                <InlineMath math="E"/>. The claim for <InlineMath math="E"/> gives the link in the first
                                case and the two links to <InlineMath math="v"/> in the second.{" "}
                                <InlineMath math="\blacksquare"/></li>
                        </ul>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 집합 <InlineMath math="E"/>의 변수를 소거한 뒤 남은 두 변수 <InlineMath math="u, w"/>가 이어져 있을 필요충분조건은,
                            중간 노드가 모두 <InlineMath math="E"/>에 속하는 path가 <InlineMath math="\mathcal G"/>에 있는 것이다. <InlineMath math="v"/>의 행에는
                            소거되는 순간의 이웃에 해당하는 블록이 있으므로, <InlineMath math="E"/>를 <InlineMath math="v"/>보다 앞선 변수들로 잡으면 위의 명제가 된다.
                        </p>
                        <p>
                            <strong>시작.</strong> <InlineMath math="E = \emptyset"/>이면 중간 노드가 없는 path는 <InlineMath math="\mathcal G"/>의 연결뿐이다.
                        </p>
                        <p>
                            <strong>귀납 단계.</strong> <InlineMath math="E"/>에 대해 성립한다고 하고 <InlineMath math="v"/>를 소거한다. 소거 규칙에 따라{" "}
                            <InlineMath math="u"/>와 <InlineMath math="w"/>는 전부터 이어져 있었거나 둘 다 <InlineMath math="v"/>와 이어져 있었을 때만 소거 뒤에 이어진다.
                        </p>
                        <ul>
                            <li>두 변수가 이어져 있다고 하자. 귀납 가정에 따라 <InlineMath math="E"/>를 지나는 path가 있거나, <InlineMath math="u"/>에서{" "}
                                <InlineMath math="v"/>까지의 path와 <InlineMath math="v"/>에서 <InlineMath math="w"/>까지의 path가 있다. 두 path를 잇고 겹치는
                                부분을 없애면 <InlineMath math="E \cup \{v\}"/>를 지나는 path가 된다.</li>
                            <li>반대로 <InlineMath math="E \cup \{v\}"/>를 지나는 path가 있다고 하자. 이 path는 <InlineMath math="v"/>를 지나지 않거나,{" "}
                                <InlineMath math="v"/>에서 <InlineMath math="E"/>를 지나는 두 path로 나뉜다. 귀납 가정에 따라 앞의 경우에는 두 변수가 이미 이어져 있고,
                                뒤의 경우에는 둘 다 <InlineMath math="v"/>와 이어져 있다. <InlineMath math="\blacksquare"/></li>
                        </ul>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>Two cases follow directly.</p>
                    <ul>
                        <li><strong>Tree.</strong> A leaf has one neighbor, and its elimination creates no link and
                            leaves a tree. Taking leaves until nothing remains gives no fill-in. A chain, which is
                            odometry without loop closures, is such a tree.</li>
                        <li><strong>One loop.</strong> On a loop of <InlineMath math="n"/> variables, every
                            elimination with at least four variables left links two neighbors that were not linked, and a
                            loop with one variable fewer remains. The last three are already linked to each other. Every
                            order therefore creates exactly <InlineMath math="n - 3"/> fill-in blocks, and none is
                            better than another.</li>
                    </ul>
                </>}
                ko={<>
                    <p>두 경우는 바로 알 수 있다.</p>
                    <ul>
                        <li><strong>Tree.</strong> leaf의 이웃은 하나뿐이므로 소거해도 연결이 생기지 않고, 남은 그래프도 tree다. leaf를 하나씩 소거해 나가면 fill-in이 전혀 없다.
                            loop closure 없이 odometry만 있는 chain도 tree다.</li>
                        <li><strong>Loop 하나.</strong> 변수 <InlineMath math="n"/>개가 loop를 이루면, 변수가 네 개 이상 남아 있는 동안에는 하나를 소거할 때마다 이어져 있지
                            않던 두 이웃이 이어지고 변수가 하나 적은 loop가 남는다. 마지막 세 변수는 이미 서로 이어져 있다. 따라서 어떤 순서로 소거해도 fill-in 블록은
                            정확히 <InlineMath math="n - 3"/>개이며, 더 나은 순서는 없다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Number of Operations", "연산의 수")}</h2>
            <T
                en={<p>
                    Consider scalar columns, with a pose counted as three. Eliminating a column with{" "}
                    <InlineMath math="k"/> nonzero entries, the diagonal included, takes one square root,{" "}
                    <InlineMath math="k - 1"/> divisions and an update of the <InlineMath math="k(k-1)/2"/> entries of
                    a symmetric block, each with one multiplication and one subtraction. The sum is
                </p>}
                ko={<p>
                    pose 하나를 세 개의 스칼라 열로 센다. diagonal까지 0이 아닌 원소가 <InlineMath math="k"/>개인 열을 소거하려면 제곱근 한 번, 나눗셈{" "}
                    <InlineMath math="k - 1"/>번이 필요하고, symmetric 블록의 원소 <InlineMath math="k(k-1)/2"/>개를 갱신하는 데 곱셈과 뺄셈이 한 번씩 든다. 모두 더하면
                    다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \operatorname{nnz}(R) &= \sum_{j} k_j \\ \text{operations} &= \sum_j \Bigl(1 + (k_j - 1) + k_j(k_j - 1)\Bigr) = \sum_j k_j^2 \end{aligned}"/>
            <Terms items={[
                ["k_j", <T en={<>new term: nonzero entries of row <InlineMath math="j"/> of <InlineMath math="R"/>, equal to column <InlineMath math="j"/> of <InlineMath math="L"/></>} ko={<>새로 추가된 항. <InlineMath math="R"/>의 <InlineMath math="j"/>행, 곧 <InlineMath math="L"/>의 <InlineMath math="j"/>열에서 0이 아닌 원소의 수</>}/>],
                ["\\operatorname{nnz}(R)", t("number of stored entries", "저장하는 원소의 수")],
            ]}/>
            <T
                en={<p>
                    In a chain of poses every pose but the last has one later neighbor, so its three columns have 6, 5
                    and 4 entries and cost <InlineMath math="36 + 25 + 16 = 77"/> operations. A chain of 100 poses
                    takes <InlineMath math="99\cdot77 + 14 = 7637"/>. If a loop closure joins its ends, all but the last
                    two poses have two later neighbors and cost <InlineMath math="81 + 64 + 49 = 194"/>, and the total
                    is <InlineMath math="98\cdot194 + 77 + 14 = 19103"/>. The cost stays linear in the number of poses.
                </p>}
                ko={<p>
                    pose의 chain에서는 마지막을 뺀 모든 pose에 나중에 소거될 이웃이 하나씩 있다. 세 열의 원소가 6, 5, 4개이므로 연산은{" "}
                    <InlineMath math="36 + 25 + 16 = 77"/>번이다. pose 100개의 chain에는 <InlineMath math="99\cdot77 + 14 = 7637"/>번이 필요하다. 양 끝을 loop
                    closure로 이으면 마지막 두 개를 뺀 모든 pose에 이웃이 둘씩 있어 하나에 <InlineMath math="81 + 64 + 49 = 194"/>번, 모두{" "}
                    <InlineMath math="98\cdot194 + 77 + 14 = 19103"/>번이 된다. 여전히 pose의 수에 비례한다.
                </p>}
            />

            <h2>{t("Elimination Orders", "소거 순서")}</h2>
            <T
                en={<>
                    <p>
                        Finding the order with the least fill-in is NP-complete (Yannakakis, 1981). Two heuristics are
                        in common use.
                    </p>
                    <ul>
                        <li><strong>Minimum degree</strong> (Tinney &amp; Walker, 1967) eliminates the variable that has
                            the fewest neighbors at the moment. It minimizes the cost of the next step, not of the whole
                            elimination. COLAMD (Davis et al., 2004), which Square Root SAM uses, approximates this rule
                            from the pattern of <InlineMath math="A"/> without forming{" "}
                            <InlineMath math="A^\top A"/>.</li>
                        <li><strong>Nested dissection</strong> (George, 1973) looks for a small set of variables, the
                            separator, whose removal divides the graph into two parts of similar size. Both parts are
                            eliminated first, each ordered by the same rule, and the separator last. By the path
                            theorem no fill-in arises between the two parts, because every path between them passes
                            through the separator.</li>
                    </ul>
                    <p>
                        The difference matters when the robot observes the same places again and again. Suppose it
                        sweeps a floor in <InlineMath math="n"/> parallel lanes with <InlineMath math="n"/> poses each
                        and recognizes the poses of the previous lane beside it. The graph is then an{" "}
                        <InlineMath math="n \times n"/> grid. In the order of the trajectory, about{" "}
                        <InlineMath math="n"/> poses of the current lane and the previous one are always waiting for
                        elimination and become linked to each other. Each of the <InlineMath math="n^2"/> columns has
                        about <InlineMath math="n"/> blocks, and the factorization takes{" "}
                        <InlineMath math="O(n^4)"/> operations. Nested dissection improves this, and no order can be
                        better than <InlineMath math="n^3"/> (George, 1973):
                    </p>
                </>}
                ko={<>
                    <p>
                        fill-in이 가장 적은 순서를 찾는 문제는 NP-complete다(Yannakakis, 1981). 널리 쓰는 heuristic은 두 가지다.
                    </p>
                    <ul>
                        <li><strong>Minimum degree</strong>(Tinney &amp; Walker, 1967)는 그 시점에 이웃이 가장 적은 변수를 소거한다. 다음 한 단계의 계산량을 최소로 할 뿐,
                            전체 계산량을 최소로 하지는 않는다. Square Root SAM이 쓰는 COLAMD(Davis et al., 2004)는 <InlineMath math="A^\top A"/>를 만들지 않고{" "}
                            <InlineMath math="A"/>에서 0이 아닌 원소의 위치만 보고 이 규칙을 근사한다.</li>
                        <li><strong>Nested dissection</strong>(George, 1973)은 제거했을 때 그래프가 비슷한 크기의 두 부분으로 나뉘는 작은 변수 집합을 찾는다. 이 집합을
                            separator라고 한다. 두 부분을 먼저 소거하고 separator를 마지막에 소거하며, 각 부분의 순서도 같은 방법으로 정한다. 두 부분을 잇는 path는 모두
                            separator를 지나므로, 앞의 정리에 따라 두 부분 사이에는 fill-in이 생기지 않는다.</li>
                    </ul>
                    <p>
                        같은 장소를 여러 번 관측하면 순서에 따른 차이가 커진다. 로봇이 바닥을 평행한 <InlineMath math="n"/>줄로 훑고, 한 줄에 pose가{" "}
                        <InlineMath math="n"/>개씩 있으며, 바로 옆에 있는 앞줄의 pose를 알아본다고 하자. 그러면 그래프는 <InlineMath math="n \times n"/> grid다.
                        trajectory 순서로 소거하면 지금 줄과 앞줄에 걸쳐 약 <InlineMath math="n"/>개의 pose가 늘 남아서 서로 이어진다. 열{" "}
                        <InlineMath math="n^2"/>개에 블록이 약 <InlineMath math="n"/>개씩 있으므로 분해에는 <InlineMath math="O(n^4)"/>번의 연산이 필요하다. nested
                        dissection을 쓰면 줄어들지만, 어떤 순서로도 <InlineMath math="n^3"/>보다 나아질 수는 없다(George, 1973).
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} \tfrac13 n^3 \;\le\; \min_{\text{order}} \text{operations} \;\le\; O(n^3) \\ \operatorname{nnz}(R_{\text{dissection}}) = O(n^2\log n) \end{gathered}"/>
            <Terms items={[
                ["n", t("side of the grid. It has n² variables, here scalar", "grid 한 변의 크기. 변수는 n²개이며 여기서는 스칼라로 센다")],
                ["R_{\\text{dissection}}", t("factor for the order of nested dissection", "nested dissection 순서로 구한 factor")],
            ]}/>
            <Proof title={t("Proof of the two bounds", "두 bound의 증명")}>
                <T
                    en={<>
                        <p>
                            <strong>Lower bound.</strong> Consider the first moment at which an order completes a whole
                            row or column of the grid. Let it be a row, and let <InlineMath math="v"/> be its last
                            variable. Just before <InlineMath math="v"/> is eliminated, every column still contains a
                            remaining variable. For each of the other <InlineMath math="n - 1"/> columns, go from{" "}
                            <InlineMath math="v"/> along the row, which is eliminated except for{" "}
                            <InlineMath math="v"/>, and then along the column to the nearest remaining variable. By the
                            path theorem <InlineMath math="v"/> is linked to it. So <InlineMath math="v"/> has at least{" "}
                            <InlineMath math="n - 1"/> neighbors, and eliminating <InlineMath math="v"/> links them to
                            each other. The columns of <InlineMath math="v"/> and of these neighbors then have at least{" "}
                            <InlineMath math="n, n-1, \dots, 1"/> entries:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>Lower bound.</strong> 소거하는 동안 grid의 한 행이나 한 열이 처음으로 모두 소거되는 순간을 본다. 그것이 행이라 하고, 그 행의 마지막 변수를{" "}
                            <InlineMath math="v"/>라 하자. <InlineMath math="v"/>를 소거하기 직전에는 모든 열에 남은 변수가 있다. 나머지 <InlineMath math="n - 1"/>개
                            열마다, <InlineMath math="v"/>에서 출발해 <InlineMath math="v"/> 말고는 모두 소거된 이 행을 따라간 다음, 열을 따라 가장 가까운 남은 변수까지 간다.
                            앞의 정리에 따라 <InlineMath math="v"/>는 그 변수와 이어져 있다. 따라서 <InlineMath math="v"/>의 이웃은 적어도{" "}
                            <InlineMath math="n - 1"/>개이고, <InlineMath math="v"/>를 소거하면 이들이 서로 이어진다. 그러면 <InlineMath math="v"/>와 이 이웃들의 열에는
                            원소가 적어도 <InlineMath math="n, n-1, \dots, 1"/>개씩 있다.
                        </p>
                    </>}
                />
                <BlockMath math="\text{operations} \;\ge\; \sum_{k=1}^{n} k^2 = \tfrac{n(n+1)(2n+1)}{6} \;\ge\; \tfrac{n^3}{3}"/>
                <Terms items={[
                    ["k", t("number of entries of a column, diagonal included", "diagonal까지 센 열의 원소 수")],
                    ["n", t("side of the grid", "grid 한 변의 크기")],
                ]}/>
                <T
                    en={<p>
                        <strong>Upper bound.</strong> Divide the grid by a cross, one row and one column, into four
                        squares, and repeat this in every square. On level <InlineMath math="l"/> there are at most{" "}
                        <InlineMath math="4^l"/> squares of side at most <InlineMath math="s = n/2^l"/>, each with a
                        cross of at most <InlineMath math="2s"/> variables. When a variable of the cross is eliminated,
                        its paths cannot leave the square, because the surrounding crosses are still present. Its
                        neighbors lie in the same cross or among the at most <InlineMath math="4s"/> variables that
                        border the square, so its column has at most <InlineMath math="6s"/> entries. Summing over
                        crosses and levels gives
                    </p>}
                    ko={<p>
                        <strong>Upper bound.</strong> 행 하나와 열 하나로 이루어진 십자 모양의 separator로 grid를 정사각형 네 개로 나누고, 각 정사각형에서 이를 되풀이한다.{" "}
                        <InlineMath math="l"/>단계에는 한 변이 많아야 <InlineMath math="s = n/2^l"/>인 정사각형이 많아야 <InlineMath math="4^l"/>개 있고, 각각의
                        separator에는 변수가 많아야 <InlineMath math="2s"/>개 있다. separator의 변수를 소거할 때 바깥쪽 separator는 아직 남아 있으므로, 이 변수에서 출발한
                        path는 정사각형 밖으로 나가지 못한다. 이웃은 같은 separator에 있거나 정사각형을 둘러싼 많아야 <InlineMath math="4s"/>개의 변수 가운데 있다. 따라서 열의
                        원소는 많아야 <InlineMath math="6s"/>개다. 모든 separator와 단계에 대해 더하면 다음과 같다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \text{operations} &\le \sum_{l \ge 0} 4^l \cdot 2s\,(6s)^2 = 72\,n^3 \sum_{l \ge 0} \frac{4^l}{8^l} = 144\,n^3 \\ \operatorname{nnz}(R) &\le \sum_{l=0}^{\log_2 n} 4^l \cdot 2s \cdot 6s = 12\,n^2\,(1 + \log_2 n) \qquad \blacksquare \end{aligned}"/>
                <Terms items={[
                    ["l", t("level of the division, 0 for the whole grid", "나눈 단계. grid 전체가 0이다")],
                    ["s", <T en={<>side <InlineMath math="n/2^l"/> of a square on level <InlineMath math="l"/></>} ko={<><InlineMath math="l"/>단계에 있는 정사각형의 한 변 <InlineMath math="n/2^l"/></>}/>],
                    ["4^l", t("number of squares on that level", "그 단계에 있는 정사각형의 수")],
                ]}/>
            </Proof>

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<p>
                    The table compares orders for pose graphs with three unknowns per pose. The grids are the lanes
                    described above. The ring is the scenario loop01_ring with 59 steps and four landmarks, and its
                    counts agree with the solver of this repository. The times are for the C++ solver on one core, the best
                    of five factorizations, and depend on the machine.
                </p>}
                ko={<p>
                    pose마다 미지수가 세 개인 pose graph에서 소거 순서를 비교했다. grid는 위에서 설명한 왕복 경로다. ring은 59스텝과 landmark 네 개로 이루어진 시나리오
                    loop01_ring이며, 센 원소의 수는 이 저장소의 solver가 실제로 저장한 수와 같다. 시간은 C++ solver를 코어 하나로 다섯 번 실행해 가장 짧은 것을 적었고, 컴퓨터에 따라
                    달라진다.
                </p>}
            />
            <div className="overflow-x-auto">
                <table>
                    <thead><tr>
                        <th>{t("graph", "그래프")}</th><th>{t("order", "순서")}</th><th>{t("entries of R", "R의 원소")}</th>
                        <th>{t("operations", "연산")}</th><th>{t("time", "시간")}</th>
                    </tr></thead>
                    <tbody>
                        <tr><td>grid 10 × 10</td><td>{t("trajectory", "trajectory")}</td><td>8,781</td><td>270,887</td><td>0.53 ms</td></tr>
                        <tr><td></td><td>minimum degree</td><td>5,154</td><td>104,828</td><td>0.27 ms</td></tr>
                        <tr><td></td><td>nested dissection</td><td>6,720</td><td>180,374</td><td>0.34 ms</td></tr>
                        <tr><td>grid 40 × 40</td><td>{t("trajectory", "trajectory")}</td><td>571,551</td><td>69,129,737</td><td>55 ms</td></tr>
                        <tr><td></td><td>minimum degree</td><td>190,635</td><td>15,936,659</td><td>15 ms</td></tr>
                        <tr><td></td><td>nested dissection</td><td>247,596</td><td>21,229,460</td><td>20 ms</td></tr>
                        <tr><td>loop01_ring</td><td>{t("landmarks first", "landmark 먼저")}</td><td>14,349</td><td>1,369,665</td><td>–</td></tr>
                        <tr><td></td><td>{t("trajectory, landmarks last", "trajectory, landmark 마지막")}</td><td>2,082</td><td>24,484</td><td>–</td></tr>
                        <tr><td></td><td>minimum degree</td><td>1,968</td><td>21,718</td><td>–</td></tr>
                    </tbody>
                </table>
            </div>
            <T
                en={<ul>
                    <li><strong>Growth.</strong> From side 10 to side 40 the operations increase by a factor of 255 in
                        the order of the trajectory, close to <InlineMath math="4^4 = 256"/>, and by 118 for nested
                        dissection. This is above <InlineMath math="4^3 = 64"/>, because the lower-order terms of the
                        bound are still large at these sizes.</li>
                    <li><strong>Minimum degree has no guarantee.</strong> It is best in all rows of the table, but it
                        looks only one step ahead and the result depends on how ties are broken. The bound proved
                        above holds for nested dissection, not for this rule. On a chain it is optimal, whereas nested dissection creates fill-in: 87
                        blocks and 17816 operations for 100 poses, against 7637.</li>
                    <li><strong>Landmarks.</strong> The page <PageLink slug="graphslam"/> eliminates landmarks first.
                        This is good if each landmark is seen from few poses. In loop01_ring four landmarks are seen
                        from most of the trajectory, and that order costs 56 times as many operations as landmarks
                        last.</li>
                    <li><strong>Reuse.</strong> The pattern depends only on the graph. While no factor is added, one
                        order serves all iterations. The implementation searches all remaining variables in every step,
                        which takes <InlineMath math="O(N^2)"/> for <InlineMath math="N"/> variables. For the 40 × 40
                        grid this took 11 ms, comparable to one factorization.</li>
                    <li><strong>Accuracy.</strong> Every order gives the same solution up to rounding, since{" "}
                        <InlineMath math="A^\top A"/> is positive definite and Cholesky needs no pivoting. If a variable
                        is not determined, for example without a prior on the first pose, a diagonal block becomes
                        singular in every order.</li>
                    <li><strong>What ordering cannot do.</strong> A dense graph has a dense factor in any order. If
                        the robot closes loops in one place without end, the only remedy is to keep fewer variables or
                        fewer factors. The page <PageLink slug="sliding_window"/> removes old variables.</li>
                </ul>}
                ko={<ul>
                    <li><strong>증가 속도.</strong> 한 변을 10에서 40으로 늘리면 trajectory 순서의 연산은 255배로 늘어 <InlineMath math="4^4 = 256"/>에 가깝다. nested
                        dissection은 118배다. <InlineMath math="4^3 = 64"/>보다 큰 이유는 이 정도 크기에서는 낮은 차수의 항이 아직 크기 때문이다.</li>
                    <li><strong>Minimum degree에는 보장이 없다.</strong> 표에서는 항상 가장 좋지만, 한 단계 앞만 보고 고르며 이웃의 수가 같을 때 무엇을 고르는지에 따라 결과가
                        달라진다. 앞에서 증명한 bound는 nested dissection에 대한 것이고 이 규칙에는 적용되지 않는다. chain에서는 minimum degree가 최적이고 오히려 nested dissection에 fill-in이 생긴다. pose가 100개일 때
                        fill-in 블록이 87개, 연산이 17816번이며 minimum degree는 7637번이다.</li>
                    <li><strong>Landmark.</strong> <PageLink slug="graphslam"/> 페이지에서는 landmark를 먼저 소거한다. landmark마다 관측한 pose가 적으면 좋은 순서다.
                        loop01_ring에서는 trajectory 대부분에서 landmark 네 개가 보이기 때문에, landmark를 먼저 소거하면 마지막에 소거할 때보다 연산이 56배 많다.</li>
                    <li><strong>재사용.</strong> 0이 아닌 블록의 위치는 그래프만으로 정해진다. factor가 추가되지 않는 한 순서를 한 번만 정해 모든 반복에 쓴다. 이 구현은 단계마다 남은
                        변수를 모두 살펴보므로 변수가 <InlineMath math="N"/>개일 때 <InlineMath math="O(N^2)"/>이다. 40 × 40 grid에서는 11 ms가 걸려 분해 한 번과
                        비슷했다.</li>
                    <li><strong>정확도.</strong> <InlineMath math="A^\top A"/>가 positive definite이면 Cholesky에 pivoting이 필요 없으므로, 어떤 순서로 풀어도 반올림
                        오차를 빼면 해가 같다. 첫 pose에 prior가 없을 때처럼 정해지지 않는 변수가 있으면 어떤 순서에서도 diagonal 블록 하나가 singular가 된다.</li>
                    <li><strong>순서로 해결되지 않는 경우.</strong> 그래프가 dense하면 어떤 순서로도 factor가 dense하다. 로봇이 한 장소에서 loop closure를 끝없이 추가한다면
                        변수나 factor를 줄이는 수밖에 없다. 오래된 변수를 없애는 방법은 <PageLink slug="sliding_window"/> 페이지에서 다룬다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state consists of the current set of factors and the list of finished conditionals. The order is
                    found first, on the graph alone. The numerical elimination then follows it.
                </p>}
                ko={<p>
                    현재의 factor 집합과 완성된 conditional 목록을 유지한다. 그래프만 보고 순서를 먼저 정한 다음, 그 순서대로 수치 계산을 한다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Variables are eliminated one at a time. Only factors that contain <InlineMath math="x_v"/> are
                        touched.</li>
                    <li>The QR factorization stops after the columns of <InlineMath math="x_v"/>. If the collected rows
                        do not determine <InlineMath math="x_v"/>, <InlineMath math="R_v"/> is singular and the problem
                        needs a prior.</li>
                    <li>The new factor contains all variables of <InlineMath math="S"/>. The links it creates are the
                        fill-in.</li>
                    <li>Back substitution runs in the reverse order, so all parents of <InlineMath math="x_v"/> are
                        known.</li>
                    <li>The order is found by the same elimination without numbers. Ties are broken by the index of the
                        variable, so that all implementations return the same order.</li>
                </ol>}
                ko={<ol>
                    <li>변수를 하나씩 소거한다. <InlineMath math="x_v"/>가 들어 있는 factor만 다룬다.</li>
                    <li>QR 분해는 <InlineMath math="x_v"/>의 열까지만 한다. 모은 행으로 <InlineMath math="x_v"/>가 정해지지 않으면 <InlineMath math="R_v"/>가
                        singular가 되므로 prior가 필요하다.</li>
                    <li>새 factor에는 <InlineMath math="S"/>의 모든 변수가 들어 있다. 이 factor가 새로 만든 연결이 fill-in이다.</li>
                    <li>back substitution은 역순으로 하므로 <InlineMath math="x_v"/>의 부모는 모두 이미 구한 값이다.</li>
                    <li>순서를 정할 때는 숫자 없이 같은 소거를 한다. 이웃의 수가 같으면 번호가 작은 변수를 고르므로 모든 구현에서 순서가 같다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    Each cell of the floor is one pose, and the robot stands at the last one. The poses are eliminated
                    one at a time in the chosen order, and red links are fill-in. The matrix shows the blocks of{" "}
                    <InlineMath math="R"/> in the order of elimination, with the rows that are still to come dimmed.
                    Press cells to try an order of your own. On the single loop the counts do not change, and on
                    the parallel lanes they do.
                </p>}
                ko={<p>
                    바닥의 칸 하나가 pose 하나이고 로봇은 마지막 pose에 있다. 고른 순서대로 pose를 하나씩 소거하며, 빨간 연결이 fill-in이다. 행렬은 소거한 순서로 놓은{" "}
                    <InlineMath math="R"/>의 블록이고 아직 계산하지 않은 행은 흐리게 나타냈다. 칸을 눌러 직접 순서를 정할 수 있다. 한 바퀴 도는 경로에서는 어떤 순서로도 수가 변하지 않지만
                    왕복 경로에서는 달라진다.
                </p>}
            />
            <EliminationDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The first part of the module works on the graph alone, and the solver in the core module accepts any
                    of its orders. The second part carries out the elimination with numbers for scalar variables and
                    uses the Householder QR of the core module. The tests compare its result with the Cholesky factor.
                </p>}
                ko={<p>
                    모듈의 앞부분은 그래프만 다루며, 여기서 구한 순서는 core 모듈의 solver에 그대로 넘길 수 있다. 뒷부분은 스칼라 변수에 대해 숫자로 소거를 수행하고 core 모듈의
                    Householder QR을 쓴다. 테스트에서 그 결과를 Cholesky factor와 비교한다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [file("python/slam/graph_based/variable_ordering.py", pyImpl)]},
                {label: "c++", lang: "cpp", files: [file("cpp/src/graph_based/variable_ordering.cpp", cppImpl)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    F. Dellaert, M. Kaess,{" "}
                    <a href="https://doi.org/10.1177/0278364906072768" target="_blank" rel="noopener noreferrer"><em>Square
                    Root SAM: Simultaneous Localization and Mapping via Square Root Information Smoothing</em></a>,
                    International Journal of Robotics Research 25(12):1181–1203, 2006 — factorization and ordering in
                    SLAM.
                </li>
                <li>
                    F. Dellaert, M. Kaess,{" "}
                    <a href="https://doi.org/10.1561/2300000043" target="_blank" rel="noopener noreferrer"><em>Factor Graphs
                    for Robot Perception</em></a>, Foundations and Trends in Robotics 6(1–2):1–139, 2017 — elimination
                    of a factor graph to a Bayes net.
                </li>
                <li>
                    D. J. Rose, R. E. Tarjan, G. S. Lueker,{" "}
                    <a href="https://doi.org/10.1137/0205021" target="_blank" rel="noopener noreferrer"><em>Algorithmic
                    Aspects of Vertex Elimination on Graphs</em></a>, SIAM Journal on Computing 5(2):266–283, 1976 — the
                    path theorem.
                </li>
                <li>
                    A. George,{" "}
                    <a href="https://doi.org/10.1137/0710032" target="_blank" rel="noopener noreferrer"><em>Nested
                    Dissection of a Regular Finite Element Mesh</em></a>, SIAM Journal on Numerical Analysis
                    10(2):345–363, 1973.
                </li>
                <li>
                    M. Yannakakis,{" "}
                    <a href="https://doi.org/10.1137/0602010" target="_blank" rel="noopener noreferrer"><em>Computing the
                    Minimum Fill-In is NP-Complete</em></a>, SIAM Journal on Algebraic and Discrete Methods 2(1):77–79,
                    1981.
                </li>
                <li>
                    W. F. Tinney, J. W. Walker,{" "}
                    <a href="https://doi.org/10.1109/PROC.1967.6011" target="_blank" rel="noopener noreferrer"><em>Direct
                    Solutions of Sparse Network Equations by Optimally Ordered Triangular Factorization</em></a>,
                    Proceedings of the IEEE 55(11):1801–1809, 1967 — minimum degree.
                </li>
                <li>
                    T. A. Davis, J. R. Gilbert, S. I. Larimore, E. G. Ng,{" "}
                    <a href="https://doi.org/10.1145/1024074.1024079" target="_blank" rel="noopener noreferrer"><em>A Column
                    Approximate Minimum Degree Ordering Algorithm</em></a>, ACM Transactions on Mathematical Software
                    30(3):353–376, 2004 — COLAMD.
                </li>
            </ol>
        </>
    )
}

export default VariableOrderingPage
