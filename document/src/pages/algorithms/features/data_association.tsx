import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import AssociationDemo from "../../../components/panels/features/AssociationDemo";
import pyImpl from "../../../../../python/slam/features/data_association.py?raw";
import cppHeader from "../../../../../cpp/include/slam/features/data_association.hpp?raw";
import cppImpl from "../../../../../cpp/src/features/data_association.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `for each detection i:                                         # 1
    C[i] = landmarks k with d2(i, k) <= gate(2), nearest first

best = {}
def search(i, pairs):
    if i == m:                                                # 2
        if pairs is larger than best, or equal in size with smaller D2:
            best = pairs
        return
    for k in C[i], k not in pairs:                            # 3
        grown = pairs + (i, k)
        extend the Cholesky factor of S by two rows           # 4
        if D2(grown) <= gate(2 |grown|) and grown can still replace best:
            search(i + 1, grown)
    if pairs without i can still replace best:                # 5
        search(i + 1, pairs)

search(0, {})`

const DataAssociationPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<>
                    <p>
                        A range sensor reports where something was detected, not which landmark it was. Data
                        association assigns the detections of one step to the landmarks of a map. An error here is
                        worse than sensor noise, because the filter uses a wrong pair as if it were a measurement of the
                        correct landmark.
                    </p>
                    <p>
                        <strong>Given</strong> are a predicted pose with its covariance, the landmark positions and
                        the detections <InlineMath math="z_1, \dots, z_m"/> of one step, each a range and a bearing.{" "}
                        <strong>Sought</strong> is, for every detection, its landmark or the decision that it has
                        none. The page treats the nearest neighbor with a gate, the joint compatibility test with its
                        branch and bound search (JCBB) [1], and the theory of multiple hypotheses [2].
                    </p>
                </>}
                ko={<>
                    <p>
                        range 센서는 무언가를 감지한 위치를 알려 줄 뿐, 그것이 어느 landmark인지는 알려 주지 않는다. data association은 한 스텝의 detection을 지도의
                        landmark에 대응시키는 문제다. 여기서 생긴 오류는 센서 noise보다 해롭다. 필터가 틀린 짝을 올바른 landmark의 측정값처럼 쓰기 때문이다.
                    </p>
                    <p>
                        예측한 pose와 그 covariance, landmark의 위치, 한 스텝의 detection <InlineMath math="z_1, \dots, z_m"/>이{" "}
                        <strong>주어진다</strong>. detection은 range와 bearing이다. detection마다 어느 landmark의 것인지, 또는 어느 것도 아닌지를{" "}
                        <strong>정한다</strong>. 이 페이지에서는 gate를 쓰는 nearest neighbor, joint compatibility test와 그 branch and bound
                        탐색(JCBB) [1], multiple hypotheses의 이론 [2]을 다룬다.
                    </p>
                </>}
            />

            <h2>{t("The Gate of One Pair", "짝 하나의 gate")}</h2>
            <T
                en={<p>
                    Suppose detection <InlineMath math="i"/> shows landmark <InlineMath math="k"/>. The innovation and
                    its covariance follow from the update of <PageLink slug="ekf_localization"/>:
                </p>}
                ko={<p>
                    detection <InlineMath math="i"/>가 landmark <InlineMath math="k"/>에서 왔다고 하자. innovation과 그 covariance는{" "}
                    <PageLink slug="ekf_localization"/>의 update에서와 같다.
                </p>}
            />
            <BlockMath math="y_{ik} = z_i - h_k(\bar x), \qquad S_{ik} = H_k \bar P H_k^\top + R, \qquad d_{ik}^2 = y_{ik}^\top S_{ik}^{-1} y_{ik} \le \chi^2_{2,\,1-\alpha}"/>
            <Terms items={[
                ["z_i,\\ h_k(\\bar x)", t("detection i, and range and bearing of landmark k predicted from the pose", "detection i, 그리고 pose에서 예측한 landmark k의 range와 bearing")],
                ["\\bar x,\\ \\bar P", t("mean and covariance of the predicted pose", "예측한 pose의 평균과 covariance")],
                ["H_k,\\ R", t("measurement Jacobian of landmark k and covariance of the sensor noise", "landmark k의 measurement Jacobian과 센서 noise의 covariance")],
                ["y_{ik},\\ S_{ik}", t("innovation of the pair and its covariance", "이 짝의 innovation과 그 covariance")],
                ["d_{ik}^2", t("squared Mahalanobis distance of the pair", "이 짝의 squared Mahalanobis distance")],
                ["\\chi^2_{2,\\,1-\\alpha}", <T en={<>quantile of the chi-square distribution with 2 degrees of freedom. A correct pair is rejected with probability <InlineMath math="\alpha"/></>} ko={<>degrees of freedom이 2인 chi-square distribution의 quantile. 올바른 짝을 거부할 확률이 <InlineMath math="\alpha"/>다</>}/>],
            ]}/>
            <T
                en={<p>
                    A pair that passes is <strong>individually compatible</strong>. In two dimensions the bound is{" "}
                    <InlineMath math="-2\ln\alpha"/>, which is derived on the page <PageLink slug="ekf_slam"/>: 5.991
                    for 95% and 9.210 for 99%. A detection without a compatible landmark is a false detection, or a
                    new landmark if the map is still being built.
                </p>}
                ko={<p>
                    이 조건을 만족하는 짝을 <strong>individually compatible</strong>하다고 한다. 2차원에서 이 한계는{" "}
                    <InlineMath math="-2\ln\alpha"/>이고 유도는 <PageLink slug="ekf_slam"/> 페이지에 있다. 95%이면 5.991, 99%이면 9.210이다.
                    compatible한 landmark가 없는 detection은 false detection이다. 지도를 만드는 중이라면 새 landmark일 수도 있다.
                </p>}
            />

            <h2>{t("Nearest Neighbor", "Nearest neighbor")}</h2>
            <T
                en={<>
                    <p>
                        The nearest neighbor rule gives each detection the compatible landmark with the smallest{" "}
                        <InlineMath math="d_{ik}^2"/>. Each detection is decided separately.
                    </p>
                    <p>
                        <strong>Example.</strong> The robot is predicted at the origin with heading 0. Its position is
                        exact and its heading has a standard deviation of 0.15 rad. Landmarks A and B lie at 2 m
                        distance at the bearings 0.125 and −0.125 rad, which is 0.5 m apart. The sensor has{" "}
                        <InlineMath math="\sigma_r = 0.05"/> m and <InlineMath math="\sigma_b = 0.03"/> rad. In truth
                        the heading is 0.2 rad, so the detections arrive at the bearings −0.075 (A) and −0.325 (B),
                        both at 2 m. The ranges agree exactly and only the bearings matter. Their variance is{" "}
                        <InlineMath math="0.15^2 + 0.03^2 = 0.0234"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        nearest neighbor 규칙은 detection마다 compatible한 landmark 중 <InlineMath math="d_{ik}^2"/>가 가장 작은 것을 고른다.
                        detection은 하나씩 따로 정한다.
                    </p>
                    <p>
                        <strong>예제.</strong> 로봇이 원점에서 heading 0에 있다고 예측했다. 위치는 정확하고 heading의 표준편차는 0.15 rad다. landmark A와
                        B는 거리 2 m, bearing 0.125 rad와 −0.125 rad에 있어서 서로 0.5 m 떨어져 있다. 센서는{" "}
                        <InlineMath math="\sigma_r = 0.05"/> m, <InlineMath math="\sigma_b = 0.03"/> rad다. 실제 heading은 0.2
                        rad이므로 detection은 bearing −0.075(A)와 −0.325(B)에서 나오고 거리는 둘 다 2 m다. range는 정확히 맞으므로 bearing만 보면
                        된다. 그 분산은 <InlineMath math="0.15^2 + 0.03^2 = 0.0234"/>이다.
                    </p>
                </>}
            />
            <table>
                <thead><tr>
                    <th>detection</th>
                    <th>{t("innovation for A", "A에 대한 innovation")}</th><th><InlineMath math="d^2"/> (A)</th>
                    <th>{t("innovation for B", "B에 대한 innovation")}</th><th><InlineMath math="d^2"/> (B)</th>
                    <th>nearest neighbor</th>
                </tr></thead>
                <tbody>
                    <tr><td><InlineMath math="z_1"/> ({t("from A", "실제로 A")})</td><td>−0.20</td><td>1.709</td><td>0.05</td><td>0.107</td><td>B</td></tr>
                    <tr><td><InlineMath math="z_2"/> ({t("from B", "실제로 B")})</td><td>−0.45</td><td>8.654</td><td>−0.20</td><td>1.709</td><td>B</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    Both detections are assigned to B, although two different detections of one step cannot show the
                    same landmark. Each choice is plausible alone, and together they contradict each other. Forbidding
                    double use is not enough: if B is reserved for <InlineMath math="z_1"/>, the detection{" "}
                    <InlineMath math="z_2"/> has no compatible landmark left, and the wrong pair remains.
                </p>}
                ko={<p>
                    두 detection이 모두 B에 대응한다. 그러나 한 스텝의 서로 다른 detection이 같은 landmark에서 나올 수는 없다. 하나씩 보면 그럴듯하지만 함께 보면 모순이다.
                    landmark를 두 번 쓰지 못하게 하는 것으로는 부족하다. <InlineMath math="z_1"/>이 B를 차지하면 <InlineMath math="z_2"/>에는
                    compatible한 landmark가 남지 않고, 틀린 짝은 그대로 남는다.
                </p>}
            />

            <h2>{t("Joint Compatibility", "Joint compatibility")}</h2>
            <T
                en={<p>
                    The two innovations are not independent. The heading error is the same for both, so it shifts all
                    bearings together. Neira and Tardós [1] therefore test a whole set of pairs{" "}
                    <InlineMath math="\mathcal H = \{(i_1, k_1), \dots, (i_n, k_n)\}"/> at once:
                </p>}
                ko={<p>
                    두 innovation은 독립이 아니다. heading 오차는 둘에 똑같이 들어가므로 모든 bearing을 함께 옮긴다. 그래서 Neira와 Tardós [1]는 짝의 집합{" "}
                    <InlineMath math="\mathcal H = \{(i_1, k_1), \dots, (i_n, k_n)\}"/>을 한꺼번에 검정한다.
                </p>}
            />
            <BlockMath math="D_{\mathcal H}^2 = y_{\mathcal H}^\top S_{\mathcal H}^{-1} y_{\mathcal H} \le \chi^2_{2n,\,1-\alpha}, \qquad S_{\mathcal H} = H_{\mathcal H} \bar P H_{\mathcal H}^\top + \operatorname{diag}(R, \dots, R)"/>
            <Terms items={[
                ["\\mathcal H,\\ n", t("new term: a hypothesis, that is a set of pairs in which no detection and no landmark occurs twice, and its size", "새로 추가된 항. 가설(hypothesis), 곧 detection과 landmark가 한 번씩만 나오는 짝의 집합과 그 크기")],
                ["y_{\\mathcal H},\\ H_{\\mathcal H}", t("new term: innovations and Jacobians of its pairs, stacked", "새로 추가된 항. 짝들의 innovation과 Jacobian을 쌓은 것")],
                ["S_{\\mathcal H}", <T en={<>new term: covariance of the stacked innovation. The blocks <InlineMath math="H_k \bar P H_l^\top"/> outside the diagonal are the correlations caused by the common pose error</>} ko={<>새로 추가된 항. 쌓은 innovation의 covariance. 대각선 밖의 블록 <InlineMath math="H_k \bar P H_l^\top"/>이 공통된 pose 오차에서 생기는 상관이다</>}/>],
                ["D_{\\mathcal H}^2", t("new term: joint squared Mahalanobis distance", "새로 추가된 항. joint squared Mahalanobis distance")],
                ["\\chi^2_{2n,\\,1-\\alpha}", t("quantile for 2n degrees of freedom: 5.991, 9.488, 12.592, 15.507 for n = 1 to 4 at 95%", "degrees of freedom이 2n일 때의 quantile. 95%에서 n = 1, 2, 3, 4이면 5.991, 9.488, 12.592, 15.507")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example, continued.</strong> The covariance of the two bearings has 0.0234 on the
                        diagonal and 0.0225 outside it. Its eigenvectors are the sum and the difference of the
                        bearings:
                    </p>
                </>}
                ko={<p>
                    <strong>예제(계속).</strong> 두 bearing의 covariance는 대각선이 0.0234, 그 밖이 0.0225다. eigenvector는 두 bearing의 합과 차의
                    방향이다.
                </p>}
            />
            <BlockMath math="D^2 = \frac{(y_1 + y_2)^2}{2\,(0.0234 + 0.0225)} + \frac{(y_1 - y_2)^2}{2\,(0.0234 - 0.0225)} = \frac{(y_1 + y_2)^2}{0.0918} + \frac{(y_1 - y_2)^2}{0.0018}"/>
            <Terms items={[
                ["y_1,\\ y_2", t("bearing innovations of the two detections for the landmarks assigned to them", "두 detection의 bearing innovation. 대응시킨 landmark로 계산한다")],
                ["0.0234,\\ 0.0225", t("variance of one bearing innovation, and the part of it that comes from the heading and is common to both", "bearing innovation 하나의 분산, 그리고 그중 heading에서 와서 둘에 공통인 부분")],
                ["D^2", t("joint squared Mahalanobis distance. The two ranges contribute 0", "joint squared Mahalanobis distance. range 두 개의 기여는 0이다")],
            ]}/>
            <T
                en={<p>
                    For the correct pairs <InlineMath math="y = (-0.2, -0.2)"/> and{" "}
                    <InlineMath math="D^2 = 0.16/0.0918 = 1.74"/>, far below 9.488. For the nearest neighbors{" "}
                    <InlineMath math="y = (0.05, -0.2)"/> and{" "}
                    <InlineMath math="D^2 = 0.0225/0.0918 + 0.0625/0.0018 = 34.97"/>. A common shift of 0.2 rad is
                    plausible for this heading uncertainty. A difference of 0.25 rad between two bearings measured with
                    a noise of 0.03 rad is not.
                </p>}
                ko={<p>
                    올바른 짝이면 <InlineMath math="y = (-0.2, -0.2)"/>이고 <InlineMath math="D^2 = 0.16/0.0918 = 1.74"/>로, 9.488보다
                    훨씬 작다. nearest neighbor가 고른 짝이면 <InlineMath math="y = (0.05, -0.2)"/>이고{" "}
                    <InlineMath math="D^2 = 0.0225/0.0918 + 0.0625/0.0018 = 34.97"/>이다. heading의 불확실성을 생각하면 둘이 함께 0.2 rad
                    옮겨지는 일은 있을 만하다. 그러나 noise가 0.03 rad인 두 bearing의 차가 0.25 rad나 어긋날 수는 없다.
                </p>}
            />

            <h2>{t("The Search for the Largest Hypothesis", "가장 큰 가설의 탐색")}</h2>
            <T
                en={<p>
                    Several hypotheses may be jointly compatible. JCBB takes the one with the most pairs and, among
                    equal sizes, the one with the smallest <InlineMath math="D^2"/>. The size comes first because a
                    wrong hypothesis rarely explains many detections at once. All hypotheses form a tree in which level{" "}
                    <InlineMath math="i"/> decides detection <InlineMath math="i"/>. The following property allows the
                    search to skip most of it.
                </p>}
                ko={<p>
                    jointly compatible한 가설은 여러 개일 수 있다. JCBB는 짝이 가장 많은 것을 고르고, 수가 같으면 <InlineMath math="D^2"/>가 가장 작은 것을
                    고른다. 틀린 가설이 많은 detection을 한꺼번에 설명하는 일은 드물기 때문에 짝의 수를 먼저 본다. 모든 가설은 트리를 이루고, 깊이{" "}
                    <InlineMath math="i"/>에서 detection <InlineMath math="i"/>의 짝을 정한다. 다음 성질 덕분에 트리의 대부분을 건너뛸 수 있다.
                </p>}
            />
            <BlockMath math="D_{\mathcal H \cup \{(i,k)\}}^2 = D_{\mathcal H}^2 + e^\top V^{-1} e \ \ge\ D_{\mathcal H}^2, \qquad \begin{aligned} e &= y_{ik} - C S_{\mathcal H}^{-1} y_{\mathcal H} \\ V &= S_{ik} - C S_{\mathcal H}^{-1} C^\top \end{aligned}"/>
            <Terms items={[
                ["\\mathcal H \\cup \\{(i,k)\\}", t("the hypothesis extended by one pair", "짝 하나를 더한 가설")],
                ["C", <T en={<>new term: covariance <InlineMath math="H_k \bar P H_{\mathcal H}^\top"/> between the new innovation and those already in the hypothesis</>} ko={<>새로 추가된 항. 새 innovation과 가설에 이미 있는 innovation 사이의 covariance <InlineMath math="H_k \bar P H_{\mathcal H}^\top"/></>}/>],
                ["e,\\ V", t("new term: the part of the new innovation that the earlier pairs do not predict, and its covariance", "새로 추가된 항. 새 innovation에서 앞의 짝들로 예측되지 않는 부분과 그 covariance")],
                ["y_{ik},\\ S_{ik}", t("innovation of the new pair and its covariance", "새 짝의 innovation과 그 covariance")],
                ["y_{\\mathcal H},\\ S_{\\mathcal H},\\ D_{\\mathcal H}^2", t("stacked innovation of the hypothesis, its covariance and its joint distance", "가설의 쌓은 innovation, 그 covariance, joint distance")],
            ]}/>
            <Proof title={t("Proof", "증명")}>
                <T
                    en={<ol>
                        <li>Write the covariance of the extended hypothesis in blocks and factor it:</li>
                    </ol>}
                    ko={<ol>
                        <li>짝을 더한 가설의 covariance를 블록으로 쓰고 Cholesky 분해한다.</li>
                    </ol>}
                />
                <BlockMath math="\begin{bmatrix} S_{\mathcal H} & C^\top \\ C & S_{ik} \end{bmatrix} = \begin{bmatrix} L & 0 \\ B & M \end{bmatrix}\begin{bmatrix} L & 0 \\ B & M \end{bmatrix}^\top, \qquad L L^\top = S_{\mathcal H}, \quad B = C L^{-\top}, \quad M M^\top = V"/>
                <Terms items={[
                    ["L", t("Cholesky factor of the hypothesis so far. It does not change", "지금까지의 가설의 Cholesky factor. 바뀌지 않는다")],
                    ["B,\\ M", t("the two rows that the new pair adds", "새 짝이 더하는 두 행")],
                    ["S_{\\mathcal H},\\ S_{ik},\\ C,\\ V", t("the covariances defined above", "위에서 정의한 covariance")],
                ]}/>
                <T
                    en={<ol start={2}>
                        <li>Forward substitution gives <InlineMath math="w = L^{-1} y_{\mathcal H}"/> as before and
                            the new entries <InlineMath math="M^{-1}(y_{ik} - B w) = M^{-1} e"/>, since{" "}
                            <InlineMath math="B w = C L^{-\top} L^{-1} y_{\mathcal H} = C S_{\mathcal H}^{-1} y_{\mathcal H}"/>.</li>
                        <li>The distance is the squared length of this vector,{" "}
                            <InlineMath math="\lVert w \rVert^2 + \lVert M^{-1} e \rVert^2 = D_{\mathcal H}^2 + e^\top V^{-1} e"/>.
                            The second term is not negative, because <InlineMath math="V"/> is positive definite.{" "}
                            <InlineMath math="\blacksquare"/></li>
                    </ol>}
                    ko={<ol start={2}>
                        <li>forward substitution을 하면 앞부분은 그대로 <InlineMath math="w = L^{-1} y_{\mathcal H}"/>이고, 새 성분은{" "}
                            <InlineMath math="M^{-1}(y_{ik} - B w) = M^{-1} e"/>다.{" "}
                            <InlineMath math="B w = C L^{-\top} L^{-1} y_{\mathcal H} = C S_{\mathcal H}^{-1} y_{\mathcal H}"/>이기
                            때문이다.</li>
                        <li>distance는 이 벡터의 길이의 제곱{" "}
                            <InlineMath math="\lVert w \rVert^2 + \lVert M^{-1} e \rVert^2 = D_{\mathcal H}^2 + e^\top V^{-1} e"/>다.{" "}
                            <InlineMath math="V"/>가 positive definite이므로 둘째 항은 음수가 아니다. <InlineMath math="\blacksquare"/></li>
                    </ol>}
                />
            </Proof>
            <T
                en={<p>
                    A branch with <InlineMath math="n"/> pairs and <InlineMath math="r"/> undecided detections can
                    reach at most <InlineMath math="n + r"/> pairs. It is abandoned if this is less than the size of
                    the best hypothesis, or if it is equal and <InlineMath math="D^2"/> is already as large. The proof
                    also shows that extending a hypothesis costs only two new rows of the Cholesky factor.
                </p>}
                ko={<p>
                    짝이 <InlineMath math="n"/>개이고 아직 정하지 않은 detection이 <InlineMath math="r"/>개인 가지는 많아야{" "}
                    <InlineMath math="n + r"/>개의 짝에 이른다. 이 수가 지금까지 가장 좋은 가설의 크기보다 작으면 그 가지를 버린다. 같더라도{" "}
                    <InlineMath math="D^2"/>가 이미 그 가설의 값 이상이면 버린다. 증명에서 보듯이, 짝을 더할 때는 Cholesky factor에 두 행만 추가하면 된다.
                </p>}
            />

            <h2>{t("Multiple Hypotheses", "Multiple hypotheses")}</h2>
            <T
                en={<p>
                    JCBB keeps one hypothesis and discards the others for good. Multiple hypothesis tracking (Reid
                    [2]) keeps several, each with its own filter, and lets later measurements decide. The probability
                    of a hypothesis follows from a model of the detector. Each of the visible landmarks is detected with
                    probability <InlineMath math="p_D"/>, and false detections form a Poisson process with density{" "}
                    <InlineMath math="\beta"/> over the measurement space. If all hypotheses expect the same number of
                    visible landmarks <InlineMath math="N"/>, then
                </p>}
                ko={<p>
                    JCBB는 가설 하나만 남기고 나머지는 버리며, 되돌리지 않는다. multiple hypothesis tracking(Reid [2])은 가설 여러 개를 각자의 필터와 함께 유지하고,
                    이후의 측정으로 가려낸다. 가설의 확률은 detector의 모델에서 나온다. 보이는 landmark는 저마다 확률 <InlineMath math="p_D"/>로 감지되고, false
                    detection은 측정 공간에서 밀도가 <InlineMath math="\beta"/>인 Poisson process를 이룬다고 하자. 모든 가설에서 보여야 할 landmark의 수{" "}
                    <InlineMath math="N"/>이 같다면 다음이 성립한다.
                </p>}
            />
            <BlockMath math="\begin{aligned} w_t^{\mathcal H} &\propto w_{t-1}\; p_D^{\,n} (1 - p_D)^{N - n}\, \beta^{\,m - n}\; \mathcal N(y_{\mathcal H};\, 0, S_{\mathcal H}) \\ &\propto w_{t-1} \left(\frac{p_D}{(1 - p_D)\,\beta}\right)^{\!n} \mathcal N(y_{\mathcal H};\, 0, S_{\mathcal H}) \end{aligned}"/>
            <Terms items={[
                ["w_t^{\\mathcal H},\\ w_{t-1}", t("new term: probability of the hypothesis after step t, and of the hypothesis of step t − 1 that it extends", "새로 추가된 항. 스텝 t 이후 가설의 확률과, 그 가설이 이어받은 스텝 t − 1의 가설의 확률")],
                ["n,\\ m,\\ N", t("number of pairs, of detections and of visible landmarks. The factors for missed landmarks and false detections use N − n and m − n", "짝, detection, 보이는 landmark의 수. 놓친 landmark는 N − n개, false detection은 m − n개다")],
                ["p_D", t("new term: probability that a visible landmark is detected", "새로 추가된 항. 보이는 landmark가 감지될 확률")],
                ["\\beta", t("new term: mean number of false detections per unit of the measurement space, in 1/(m·rad)", "새로 추가된 항. 측정 공간의 단위 넓이마다 생기는 false detection 수의 평균. 단위는 1/(m·rad)")],
                ["\\mathcal N(y_{\\mathcal H};\\, 0, S_{\\mathcal H})", t("Gaussian density of the stacked innovation. It is 1 for the empty hypothesis", "쌓은 innovation의 Gaussian 밀도. 빈 가설에서는 1이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> With <InlineMath math="p_D = 0.9"/> and one false detection per step
                        on average over 6 m and <InlineMath math="2\pi"/> rad,{" "}
                        <InlineMath math="\beta = 1/(12\pi) = 0.0265"/>. The factor per pair is 339. In the example of
                        two landmarks, the empty hypothesis has the relative weight 1, the single pair{" "}
                        <InlineMath math="z_1"/>–B has <InlineMath math="6.7\cdot 10^3"/>, and the two correct pairs
                        have <InlineMath math="7.6\cdot 10^7"/>. Normalized over all seven hypotheses, the correct one
                        has probability 0.9998.
                    </p>
                    <p>
                        The number of hypotheses multiplies in every step. With 5 detections and 5 landmarks there are
                        already 1546 in the first one. Practical trackers remove hypotheses of small probability,
                        combine those with similar estimates, and divide the targets into groups that share no
                        detections [2]. A particle filter can also represent several associations, because each particle
                        decides for itself. The page <PageLink slug="fastslam_1"/> treats this.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> <InlineMath math="p_D = 0.9"/>이고 6 m와 <InlineMath math="2\pi"/> rad의 범위에서 스텝마다
                        false detection이 평균 한 개 생긴다면 <InlineMath math="\beta = 1/(12\pi) = 0.0265"/>다. 짝 하나마다 곱해지는 값은 339다.
                        앞의 landmark 두 개 예제에서 빈 가설의 상대적 weight를 1이라고 하면, 짝이 <InlineMath math="z_1"/>–B 하나뿐인 가설은{" "}
                        <InlineMath math="6.7\cdot 10^3"/>, 올바른 짝 두 개인 가설은 <InlineMath math="7.6\cdot 10^7"/>이다. 가설 일곱 개를 모두
                        정규화하면 올바른 가설의 확률은 0.9998이다.
                    </p>
                    <p>
                        가설의 수는 스텝마다 곱으로 늘어난다. detection 5개와 landmark 5개라면 첫 스텝에만 1546개다. 그래서 실제 tracker에서는 확률이 작은 가설을
                        없애고, 추정이 비슷한 가설을 합치고, detection을 공유하지 않는 target끼리 나누어 다룬다 [2]. particle filter도 여러 association을 나타낼 수
                        있다. particle마다 따로 정하기 때문이다. 이 방법은 <PageLink slug="fastslam_1"/> 페이지에서 다룬다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Cost.</strong> The nearest neighbor needs <InlineMath math="O(mK)"/> distances for{" "}
                        <InlineMath math="m"/> detections and <InlineMath math="K"/> landmarks. JCBB is exponential in{" "}
                        <InlineMath math="m"/> in the worst case. The gate and the bound keep it small in practice: on
                        40 runs of <code>office01_unknown_ids</code> with 5.4 detections per step the search visits 13
                        nodes on average and at most 91. Pairing 6 detections freely with 10 landmarks allows 424,051
                        hypotheses.</li>
                    <li><strong>Order of the detections.</strong> The gate grows with the size of the hypothesis, so a
                        set can pass although a part of it fails. The search tests every partial hypothesis and does
                        not find such a set. The order of the detections can therefore affect the result.</li>
                    <li><strong>Level of the gate.</strong> A gate of 95% rejects one correct pair in twenty. A wider
                        gate rejects fewer of them and admits more wrong ones.</li>
                    <li><strong>Limit.</strong> If the landmarks are equally spaced in a row and the pose error is one
                        spacing, the shifted hypothesis fits as well as the correct one. No test within one step can
                        separate them.</li>
                </ul>}
                ko={<ul>
                    <li><strong>계산량.</strong> detection이 <InlineMath math="m"/>개, landmark가 <InlineMath math="K"/>개일 때 nearest
                        neighbor는 distance를 <InlineMath math="O(mK)"/>번 계산한다. JCBB는 최악의 경우 <InlineMath math="m"/>에 대해
                        지수적이다. 실제로는 gate와 bound 덕분에 작게 유지된다. 스텝마다 detection이 평균 5.4개인 <code>office01_unknown_ids</code>를 40번
                        실행했을 때, 탐색한 노드는 평균 13개, 최대 91개였다. detection 6개를 landmark 10개에 자유롭게 대응시키면 가설은 424,051개다.</li>
                    <li><strong>Detection의 순서.</strong> gate는 가설이 클수록 커진다. 그래서 일부만 보면 통과하지 못하는 집합이 전체로는 통과할 수 있다. 탐색은 중간
                        가설을 모두 검정하므로 그런 집합은 찾지 못한다. 따라서 detection의 순서가 결과에 영향을 줄 수 있다.</li>
                    <li><strong>Gate의 수준.</strong> 95% gate는 올바른 짝 스무 개 중 하나를 거부한다. gate를 넓히면 올바른 짝을 덜 거부하는 대신 틀린 짝을 더 많이
                        받아들인다.</li>
                    <li><strong>한계.</strong> landmark가 같은 간격으로 늘어서 있고 pose 오차가 그 간격과 같으면, 한 칸 밀린 가설도 올바른 가설만큼 잘 맞는다. 한 스텝 안의
                        검정으로는 둘을 가려낼 수 없다.</li>
                </ul>}
            />
            <T
                en={<p>
                    The table compares the methods in EKF localization on <code>office01_unknown_ids</code>, which has
                    10 landmarks, misses 10% of the visible ones and adds one false detection per step on average. The
                    start pose is known, the filter is given the true noise levels, the gate is 95%, and every row
                    uses the same 100 noise seeds. A run is lost if its final position error exceeds 0.5 m. With the
                    true ids no run is lost and the mean ATE is 0.037 m in every row.
                </p>}
                ko={<p>
                    표는 <code>office01_unknown_ids</code>에서 EKF localization에 두 방법을 쓴 결과다. landmark는 10개이고, 보이는 것의 10%를 놓치며,
                    스텝마다 false detection이 평균 한 개 더해진다. start pose를 알고, 필터에는 실제 noise 크기를 주었으며, gate는 95%다. 모든 행에서 같은 noise
                    seed 100개를 썼다. 마지막 위치 오차가 0.5 m를 넘으면 실패로 센다. 정답 id를 주면 어느 행에서도 실패가 없고 ATE의 평균은 0.037 m다.
                </p>}
            />
            <table>
                <thead>
                    <tr>
                        <th rowSpan={2}>{t("heading noise (rad)", "heading noise (rad)")}</th>
                        <th colSpan={3}>nearest neighbor</th><th colSpan={3}>JCBB</th>
                    </tr>
                    <tr>
                        <th>{t("wrong pairs", "틀린 짝")}</th><th>{t("lost runs", "실패")}</th><th>{t("mean ATE", "평균 ATE")}</th>
                        <th>{t("wrong pairs", "틀린 짝")}</th><th>{t("lost runs", "실패")}</th><th>{t("mean ATE", "평균 ATE")}</th>
                    </tr>
                </thead>
                <tbody>
                    <tr><td>0.035</td><td>125</td><td>0</td><td>0.045 m</td><td>32</td><td>0</td><td>0.044 m</td></tr>
                    <tr><td>0.07</td><td>195</td><td>2</td><td>0.076 m</td><td>67</td><td>2</td><td>0.076 m</td></tr>
                    <tr><td>0.14</td><td>745</td><td>18</td><td>0.315 m</td><td>216</td><td>9</td><td>0.166 m</td></tr>
                    <tr><td>0.21</td><td>1100</td><td>25</td><td>0.333 m</td><td>190</td><td>11</td><td>0.145 m</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    With small heading noise the two methods perform alike. At 0.14 rad and above JCBB loses half as many runs or
                    fewer, but it still loses some. The gate matters as well: at 0.14 rad a gate of 99% reduces the
                    lost runs to 3 for the nearest neighbor and 2 for JCBB. Once the estimate has left the true pose
                    and the covariance is small, the correct landmarks can lie outside the gate, and the run is lost.
                </p>}
                ko={<p>
                    heading noise가 작으면 두 방법의 결과가 비슷하다. 0.14 rad 이상에서는 JCBB의 실패가 절반 이하지만 없어지지는 않는다. gate도 중요하다. 0.14
                    rad에서 gate를 99%로 하면 실패가 nearest neighbor는 3회, JCBB는 2회로 줄어든다. 추정이 실제 pose에서 벗어난 채 covariance가 작아지면
                    올바른 landmark가 gate 밖에 놓일 수 있고, 그러면 실패로 끝난다.
                </p>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    JCBB is a depth-first search. The state is the current list of pairs with its Cholesky factor, and
                    the best list found so far.
                </p>}
                ko={<p>JCBB는 depth-first search다. 지금까지 정한 짝의 목록과 그 Cholesky factor, 그리고 가장 좋은 목록을 상태로 둔다.</p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Collect the individually compatible landmarks of every detection. Trying the nearest first
                        finds a good hypothesis early, which makes the bound effective.</li>
                    <li>At a leaf all detections are decided. Keep the hypothesis if it has more pairs, or as many
                        with a smaller distance.</li>
                    <li>Try every candidate that is not used yet. This excludes the contradiction of the nearest
                        neighbor.</li>
                    <li>Compute the joint distance from the two new rows and compare it with the quantile for the new
                        number of pairs.</li>
                    <li>Leave the detection unpaired. The bound skips this branch when it cannot reach enough
                        pairs.</li>
                </ol>}
                ko={<ol>
                    <li>detection마다 individually compatible한 landmark를 모은다. 가까운 것부터 시도하면 좋은 가설을 일찍 찾게 되어 bound의 효과가 커진다.</li>
                    <li>leaf에서는 모든 detection이 정해져 있다. 짝이 더 많거나, 수가 같고 distance가 더 작으면 그 가설을 남긴다.</li>
                    <li>아직 쓰지 않은 후보를 하나씩 시도한다. nearest neighbor에서 생기는 모순이 여기서 배제된다.</li>
                    <li>새로 생긴 두 행으로 joint distance를 구하고, 늘어난 짝의 수에 맞는 quantile과 비교한다.</li>
                    <li>detection을 짝 없이 둔다. 짝의 수가 모자라게 될 가지는 bound에 걸려 건너뛴다.</li>
                </ol>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    The robot localizes itself in <code>office01_unknown_ids</code>. The yellow robot is the true pose
                    and the translucent one the prediction. Each detection is drawn where
                    it lies as seen from the prediction, with a line to its landmark. With the initial settings the
                    nearest neighbor makes three wrong pairs at step 3 and ends 3.62 m from the true position. JCBB
                    makes no wrong pair on the same data. Seed 5 shows a similar failure that begins at step 2.
                </p>}
                ko={<p>
                    로봇이 <code>office01_unknown_ids</code>에서 localization을 한다. 노란 로봇이 실제 pose, 비쳐 보이는 로봇이 예측이다.
                    detection은 예측한 pose에서 본 위치에 그리고, 짝지은 landmark와 선으로 잇는다. 처음 설정에서 nearest neighbor는 스텝 3에서 세 개를 틀리게
                    짝짓고, 끝에서는 실제 위치와 3.62 m 떨어진다. JCBB는 같은 데이터에서 하나도 틀리지 않는다. seed 5에서도 스텝 2부터 비슷한 실패가 일어난다.
                </p>}
            />
            <AssociationDemo/>

            <h2>{t("Implementation", "Implementation")}</h2>
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [file("python/slam/features/data_association.py", pyImpl)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/features/data_association.hpp", cppHeader),
                    file("cpp/src/features/data_association.cpp", cppImpl),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    J. Neira, J. D. Tardós,{" "}
                    <a href="https://doi.org/10.1109/70.976019" target="_blank" rel="noopener noreferrer">
                        <em>Data Association in Stochastic Mapping Using the Joint Compatibility Test</em>
                    </a>,
                    IEEE Transactions on Robotics and Automation 17(6):890–897, 2001 — the joint compatibility test and
                    JCBB.
                </li>
                <li>
                    D. B. Reid,{" "}
                    <a href="https://doi.org/10.1109/TAC.1979.1102177" target="_blank" rel="noopener noreferrer">
                        <em>An Algorithm for Tracking Multiple Targets</em>
                    </a>,
                    IEEE Transactions on Automatic Control 24(6):843–854, 1979 — probabilities of association
                    hypotheses and their reduction.
                </li>
            </ol>
        </>
    )
}

export default DataAssociationPage
