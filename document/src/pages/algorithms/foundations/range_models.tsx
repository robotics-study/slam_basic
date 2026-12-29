import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import RangeDemo from "../../../components/panels/foundations/RangeDemo";
import pyImpl from "../../../../../python/slam/foundations/range_models.py?raw";
import cppHeader from "../../../../../cpp/include/slam/foundations/range_models.hpp?raw";
import cppImpl from "../../../../../cpp/src/foundations/range_models.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `def distance_field(map):                              # once per map
    for each row:    g[row, :] = lower_envelope(0 if occupied else inf)      # 1
    for each column: D2[:, col] = lower_envelope(g[:, col])                  # 2
    return resolution * sqrt(D2)

def log_likelihood(x, scan):                          # for every pose
    L = 0
    for (beta, r) in scan:
        if r == r_max: continue                       # 3
        p = x ⊕ (r * cos(beta), r * sin(beta))        # 4
        d = max(interpolate(D, p) - resolution / 2, 0)                       # 5
        L += log(z_hit * normal(d; 0, sigma) + z_rand / r_max)               # 6
    return L`

const RangeModelsPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A range scan contributes to an estimate through its <strong>measurement model</strong>{" "}
                    <InlineMath math="p(z \mid x, m)"/>, the likelihood of the scan at a pose in a map. This page
                    derives the beam model, which describes how a range reading arises, and the fit of its parameters
                    with EM. It then derives the likelihood field and the scan correlation, which score a pose without
                    predicting ranges, and compares where each of them fails.
                </p>}
                ko={<p>
                    range 스캔은 <strong>measurement model</strong> <InlineMath math="p(z \mid x, m)"/>을 통해 추정에 쓰인다. 지도 위의 어떤 pose에서
                    그 스캔이 나올 likelihood다. 이 페이지에서는 먼저 거리 측정값이 생기는 과정을 나타내는 beam model을 유도하고 EM으로 parameter를 구한다. 이어서 거리를
                    예측하지 않고 pose를 평가하는 likelihood field와 scan correlation을 유도하고, 각 모델이 어떤 경우에 맞지 않는지 비교한다.
                </p>}
            />

            <h2>{t("The Likelihood of a Scan", "스캔의 likelihood")}</h2>
            <T
                en={<p>
                    <strong>Given</strong> are a pose <InlineMath math="x"/>, an occupancy grid <InlineMath math="m"/>{" "}
                    and a scan <InlineMath math="z"/> of <InlineMath math="K"/> beams, each with a bearing{" "}
                    <InlineMath math="\beta_k"/> and a measured range <InlineMath math="r_k"/>. A beam without an echo
                    reports <InlineMath math="r_{max}"/>. <strong>Sought</strong> is the likelihood of the scan. If
                    the errors of different beams are independent given the pose and the map, it is a product:
                </p>}
                ko={<p>
                    <strong>주어지는 것</strong>은 pose <InlineMath math="x"/>, occupancy grid <InlineMath math="m"/>, 그리고 빔{" "}
                    <InlineMath math="K"/>개로 이루어진 스캔 <InlineMath math="z"/>다. 빔마다 bearing <InlineMath math="\beta_k"/>와 측정한 거리{" "}
                    <InlineMath math="r_k"/>가 있고, echo가 돌아오지 않은 빔은 <InlineMath math="r_{max}"/>를 보고한다. <strong>구하는 것</strong>은
                    스캔의 likelihood다. pose와 지도가 주어졌을 때 빔마다의 오차가 서로 독립이면 likelihood는 곱이 된다.
                </p>}
            />
            <BlockMath math="p(z \mid x, m) = \prod_{k=1}^{K} p(r_k \mid x, m, \beta_k)"/>
            <Terms items={[
                ["z", t("new term: the scan, a list of beams", "새로 추가된 항. 스캔. 빔의 목록이다")],
                ["x,\\ m", t("pose of the sensor and occupancy grid", "센서의 pose와 occupancy grid")],
                ["r_k,\\ \\beta_k", t("new term: measured range (m) and bearing (rad) of beam k", "새로 추가된 항. 빔 k의 측정 거리 (m)와 bearing (rad)")],
                ["K", t("new term: number of beams", "새로 추가된 항. 빔의 수")],
            ]}/>
            <T
                en={<p>
                    Independence is an approximation, and its consequences are discussed below. The logarithm of the
                    product is computed as a sum, because the product of hundreds of small numbers underflows.
                </p>}
                ko={<p>
                    독립은 근사이며 그 영향은 아래에서 따로 다룬다. 작은 수를 수백 개 곱하면 underflow가 생기므로 실제로는 로그의 합을 계산한다.
                </p>}
            />

            <h2>{t("The Beam Model", "Beam model")}</h2>
            <T
                en={<>
                    <p>
                        A ray cast in the map gives the range <InlineMath math="e"/> that the beam would have without
                        error. Real readings deviate from it for four different reasons, and Thrun, Burgard and Fox [1]
                        assign a density to each:
                    </p>
                    <ul>
                        <li><strong>Correct reading.</strong> The range noise of the sensor gives a Gaussian around{" "}
                            <InlineMath math="e"/>, restricted to the ranges that the sensor can report.</li>
                        <li><strong>Unexpected object.</strong> People or moved furniture can only shorten the range.
                            Suppose that such objects occur independently along the beam, at a rate of{" "}
                            <InlineMath math="\lambda"/> per meter. The first{" "}
                            <InlineMath math="r"/> meters are then free with probability{" "}
                            <InlineMath math="e^{-\lambda r}"/>, and the first object has the density{" "}
                            <InlineMath math="\lambda e^{-\lambda r}"/>. Given that it lies in front of the wall, the
                            density is divided by <InlineMath math="1 - e^{-\lambda e}"/>.</li>
                        <li><strong>Failure.</strong> A black or a mirroring surface returns no echo, and the sensor
                            reports <InlineMath math="r_{max}"/>. This is a point mass.</li>
                        <li><strong>Unexplained reading.</strong> A uniform density covers the rest, such as crosstalk
                            between sensors.</li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        지도에서 raycast를 하면 오차가 없을 때의 거리 <InlineMath math="e"/>를 얻는다. 실제 측정값이 여기서 벗어나는 원인은 네 가지이며, Thrun,
                        Burgard, Fox [1]는 원인마다 density를 하나씩 둔다.
                    </p>
                    <ul>
                        <li><strong>올바른 측정.</strong> 센서의 거리 noise 때문에 <InlineMath math="e"/>를 중심으로 한 Gaussian이 된다. 센서가 보고할 수
                            있는 거리로 범위를 제한한다.</li>
                        <li><strong>예상하지 못한 물체.</strong> 사람이나 옮겨진 가구는 거리를 짧게만 만든다. 이런 물체가 빔을 따라 1 m마다{" "}
                            <InlineMath math="\lambda"/>의 비율로 서로 독립적으로 나타난다고 하자. 처음 <InlineMath math="r"/> m가 비어 있을 확률은{" "}
                            <InlineMath math="e^{-\lambda r}"/>이고, 첫 물체가 나타나는 거리의 density는{" "}
                            <InlineMath math="\lambda e^{-\lambda r}"/>이다. 물체가 벽보다 앞에 있다는 조건을 주면 이 값을{" "}
                            <InlineMath math="1 - e^{-\lambda e}"/>로 나눈다.</li>
                        <li><strong>측정 실패.</strong> 검은 표면이나 거울 같은 표면에서는 echo가 돌아오지 않고, 센서는 <InlineMath math="r_{max}"/>를
                            보고한다. 이 값에 point mass를 둔다.</li>
                        <li><strong>설명할 수 없는 측정.</strong> 센서 사이의 crosstalk처럼 나머지 원인은 균일한 density로 나타낸다.</li>
                    </ul>
                </>}
            />
            <BlockMath math="\begin{gathered} p(r \mid x, m) = z_{hit}\,p_{hit}(r) + z_{short}\,p_{short}(r) + \frac{z_{rand}}{r_{max}}, \qquad 0 \le r < r_{max}, \\[4pt] P(r = r_{max} \mid x, m) = z_{max}, \\[6pt] p_{hit}(r) = \frac{\mathcal N(r;\, e, \sigma_r^2)}{\Phi\bigl(\frac{r_{max} - e}{\sigma_r}\bigr) - \Phi\bigl(\frac{-e}{\sigma_r}\bigr)}, \qquad p_{short}(r) = \frac{\lambda e^{-\lambda r}}{1 - e^{-\lambda e}}\;\mathbf 1[r < e] \end{gathered}"/>
            <Terms items={[
                ["e", <T en={<>new term: range expected at pose <InlineMath math="x"/> in the map <InlineMath math="m"/>, from a ray cast</>} ko={<>새로 추가된 항. 지도 <InlineMath math="m"/>의 pose <InlineMath math="x"/>에서 raycast로 구한 예상 거리</>}/>],
                ["p_{hit},\\ p_{short}", t("new term: densities of a correct reading and of an unexpected object", "새로 추가된 항. 올바른 측정의 density와 예상하지 못한 물체의 density")],
                ["z_{hit},\\ z_{short},\\ z_{max},\\ z_{rand}", t("new term: mixture weights, at least zero, with sum 1", "새로 추가된 항. mixing weight. 0 이상이고 합이 1이다")],
                ["\\Phi", t("new term: CDF of the standard normal distribution. The denominator is the share of the Gaussian inside the range of the sensor", "새로 추가된 항. 표준정규분포의 CDF. 분모는 Gaussian 가운데 센서의 측정 범위 안에 드는 비율이다")],
                ["\\sigma_r,\\ r_{max}", t("new term: standard deviation of the range noise and maximum range (m)", "새로 추가된 항. 거리 noise의 표준편차와 최대 측정 거리 (m)")],
                ["\\lambda", t("new term: rate of unexpected objects (1/m)", "새로 추가된 항. 예상하지 못한 물체가 나타나는 비율 (1/m)")],
                ["\\mathbf 1[\\cdot]", t("1 if the condition holds, otherwise 0", "조건이 성립하면 1, 아니면 0")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Normalization.</strong> The two densities <InlineMath math="p_{hit}"/> and{" "}
                        <InlineMath math="p_{short}"/> each integrate to 1 over <InlineMath math="[0, r_{max})"/> by
                        their denominators, and so does <InlineMath math="1/r_{max}"/>. The total probability is
                        therefore{" "}
                        <InlineMath math="z_{hit} + z_{short} + z_{rand} + z_{max} = 1"/> at every pose. Without this
                        property, poses could be preferred for the size of their integral and not for their agreement
                        with the reading. The denominator of <InlineMath math="p_{hit}"/> matters near the ends of the
                        range: for <InlineMath math="\sigma_r = 0.3"/> m and <InlineMath math="r_{max} = 6.5"/> m it
                        is 1.000 at <InlineMath math="e = 4"/> m and 0.631 at <InlineMath math="e = 6.4"/> m.
                    </p>
                    <p>
                        <strong>Example.</strong> Let <InlineMath math="e = 4"/> m,{" "}
                        <InlineMath math="\sigma_r = 0.3"/> m, <InlineMath math="r_{max} = 6.5"/> m,{" "}
                        <InlineMath math="\lambda = 0.5"/> per meter and weights 0.8, 0.1, 0.05, 0.05 in the order of
                        the list above.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>정규화.</strong> <InlineMath math="p_{hit}"/>와 <InlineMath math="p_{short}"/>는 각자의 분모 덕분에{" "}
                        <InlineMath math="[0, r_{max})"/>에서 적분하면 1이 되고, <InlineMath math="1/r_{max}"/>도 마찬가지다. 따라서 어느 pose에서나
                        전체 확률은 <InlineMath math="z_{hit} + z_{short} + z_{rand} + z_{max} = 1"/>이다. 이 성질이 없으면 측정값과 잘 맞아서가
                        아니라 적분값이 커서 선호되는 pose가 생길 수 있다. <InlineMath math="p_{hit}"/>의 분모는 측정 범위의 양 끝 근처에서 중요하다.{" "}
                        <InlineMath math="\sigma_r = 0.3"/> m, <InlineMath math="r_{max} = 6.5"/> m일 때{" "}
                        <InlineMath math="e = 4"/> m에서는 1.000이지만 <InlineMath math="e = 6.4"/> m에서는 0.631이다.
                    </p>
                    <p>
                        <strong>예제.</strong> <InlineMath math="e = 4"/> m, <InlineMath math="\sigma_r = 0.3"/> m,{" "}
                        <InlineMath math="r_{max} = 6.5"/> m, <InlineMath math="\lambda = 0.5"/> /m이고 weight는 위 목록의 순서대로 0.8, 0.1,
                        0.05, 0.05라고 하자.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th><InlineMath math="r"/> (m)</th>
                    <th><InlineMath math="z_{hit}\,p_{hit}"/></th>
                    <th><InlineMath math="z_{short}\,p_{short}"/></th>
                    <th><InlineMath math="z_{rand}/r_{max}"/></th>
                    <th><InlineMath math="p"/></th>
                    <th><InlineMath math="\ln p"/></th>
                    <th><InlineMath math="\ln p_{hit}"/></th>
                </tr>
                </thead>
                <tbody>
                <tr><td>4.1</td><td>1.0064</td><td>0</td><td>0.0077</td><td>1.014</td><td>0.01</td><td>0.2</td></tr>
                <tr>
                    <td>{t("2.0 (a person in the way)", "2.0 (사람에 가림)")}</td>
                    <td>0.0000</td><td>0.0213</td><td>0.0077</td><td>0.0290</td><td>−3.54</td><td>−21.9</td>
                </tr>
                <tr>
                    <td>{t("6.0 (behind the wall)", "6.0 (벽 뒤쪽)")}</td>
                    <td>0.0000</td><td>0</td><td>0.0077</td><td>0.0077</td><td>−4.87</td><td>−21.9</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<p>
                    With the Gaussian alone, one blocked beam costs the true pose a factor of about{" "}
                    <InlineMath math="e^{22}"/> against a wrong pose that happens to predict 2.0 m. The mixture limits
                    the loss to about <InlineMath math="e^{3.6}"/>, so the remaining beams can outvote it.
                </p>}
                ko={<p>
                    Gaussian만 쓰면 빔 하나가 가려졌을 때 실제 pose의 likelihood가, 우연히 2.0 m를 예측한 틀린 pose에 비해 약{" "}
                    <InlineMath math="e^{22}"/>배 작아진다. 네 성분을 섞으면 손해는 약 <InlineMath math="e^{3.6}"/>배에 그치고, 나머지 빔들이 이를 만회할 수 있다.
                </p>}
            />

            <h2>{t("Fitting the Parameters with EM", "EM으로 parameter 구하기")}</h2>
            <T
                en={<p>
                    The parameters depend on the sensor and on the environment, so they are fitted to recorded readings{" "}
                    <InlineMath math="r_i"/> with known expected ranges <InlineMath math="e_i"/>. If the cause of every
                    reading were known, each component could be fitted to its own readings. The cause is hidden, and{" "}
                    <strong>expectation maximization</strong> (EM) [3] replaces it by its probability under the current
                    parameters:
                </p>}
                ko={<p>
                    parameter는 센서와 환경에 따라 다르므로, 예상 거리 <InlineMath math="e_i"/>를 아는 상태에서 기록한 측정값{" "}
                    <InlineMath math="r_i"/>에 맞춘다. 측정값마다 원인을 안다면 각 성분을 자기 측정값에 맞추면 된다. 그러나 원인은 관측되지 않는다.{" "}
                    <strong>expectation maximization</strong>(EM) [3]은 원인을 현재 parameter에서 구한 확률로 대신한다.
                </p>}
            />
            <BlockMath math="\begin{gathered} w_{ic} = \frac{z_c\, p_c(r_i \mid e_i)}{\sum_{c'} z_{c'}\, p_{c'}(r_i \mid e_i)}, \qquad z_c \leftarrow \frac1n \sum_i w_{ic}, \\[6pt] \sigma_r^2 \leftarrow \frac{\sum_i w_{i,hit}\,(r_i - e_i)^2}{\sum_i w_{i,hit}}, \qquad \sum_i w_{i,short}\left(\frac1\lambda - r_i - \frac{e_i}{e^{\lambda e_i} - 1}\right) = 0 \end{gathered}"/>
            <Terms items={[
                ["w_{ic}", t("new term: probability that reading i was caused by component c, under the current parameters", "새로 추가된 항. 현재 parameter에서 측정값 i의 원인이 성분 c일 확률")],
                ["c", t("new term: one of hit, short, max, rand", "새로 추가된 항. hit, short, max, rand 가운데 하나")],
                ["z_c,\\ p_c", t("weight and density of component c", "성분 c의 weight와 density")],
                ["r_i,\\ e_i,\\ n", t("measured and expected range of reading i, and the number of readings", "측정값 i의 거리와 예상 거리, 측정값의 수")],
                ["\\sigma_r,\\ \\lambda", <T en={<>parameters of the two components. The last equation has one solution, since its left side decreases in <InlineMath math="\lambda"/>, and is solved by bisection</>} ko={<>두 성분의 parameter. 마지막 식은 좌변이 <InlineMath math="\lambda"/>에 대해 감소하므로 해가 하나이고, bisection으로 푼다</>}/>],
            ]}/>
            <Proof title={t("The updates, and why the likelihood never decreases", "갱신식의 유도와 likelihood가 줄지 않는 이유")}>
                <T
                    en={<p>
                        Let <InlineMath math="\vartheta"/> be all parameters and <InlineMath math="\vartheta'"/> their
                        current values, which determine <InlineMath math="w_{ic}"/>. Jensen&apos;s inequality for the
                        concave logarithm gives, for every <InlineMath math="\vartheta"/>,
                    </p>}
                    ko={<p>
                        모든 parameter를 <InlineMath math="\vartheta"/>, 현재 값을 <InlineMath math="\vartheta'"/>이라 하자.{" "}
                        <InlineMath math="w_{ic}"/>는 현재 값으로 정해진다. 로그는 오목하므로 Jensen 부등식에 따라 모든{" "}
                        <InlineMath math="\vartheta"/>에 대해 다음이 성립한다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \ell(\vartheta) &= \sum_i \ln \sum_c w_{ic}\,\frac{z_c\,p_c(r_i \mid e_i)}{w_{ic}} \\ &\ge \sum_i \sum_c w_{ic} \ln \frac{z_c\,p_c(r_i \mid e_i)}{w_{ic}} =: B(\vartheta), \qquad \ell(\vartheta') = B(\vartheta') \end{aligned}"/>
                <Terms items={[
                    ["\\ell", t("new term: log-likelihood of all readings", "새로 추가된 항. 모든 측정값의 log-likelihood")],
                    ["B", t("new term: lower bound that touches the log-likelihood at the current parameters, because the fraction is the same for all c there", "새로 추가된 항. log-likelihood의 하한. 현재 parameter에서는 분수가 모든 c에 대해 같으므로 등호가 성립한다")],
                    ["\\vartheta,\\ \\vartheta'", t("new term: parameters, and their current values", "새로 추가된 항. parameter와 그 현재 값")],
                    ["w_{ic},\\ z_c,\\ p_c", t("probability of the cause, weight and density of a component", "원인의 확률, 성분의 weight와 density")],
                ]}/>
                <T
                    en={<>
                        <p>
                            A maximizer <InlineMath math="\vartheta^*"/> of the bound therefore satisfies{" "}
                            <InlineMath math="\ell(\vartheta^*) \ge B(\vartheta^*) \ge B(\vartheta') = \ell(\vartheta')"/>.
                            The bound separates into one problem per parameter group:
                        </p>
                        <ul>
                            <li>Weights: maximize <InlineMath math="\sum_c (\sum_i w_{ic}) \ln z_c"/> with{" "}
                                <InlineMath math="\sum_c z_c = 1"/>. A Lagrange multiplier gives{" "}
                                <InlineMath math="z_c \propto \sum_i w_{ic}"/>, and the sum over{" "}
                                <InlineMath math="c"/> is <InlineMath math="n"/>.</li>
                            <li>Gaussian: maximize{" "}
                                <InlineMath math="-\sum_i w_{i,hit}\bigl(\ln\sigma_r + (r_i - e_i)^2/(2\sigma_r^2)\bigr)"/>.
                                Setting the derivative to zero gives the weighted mean square. The dependence of the
                                denominator with <InlineMath math="\Phi"/> on <InlineMath math="\sigma_r"/> is
                                neglected. The step is exact when all <InlineMath math="e_i"/> are several{" "}
                                <InlineMath math="\sigma_r"/> away from 0 and <InlineMath math="r_{max}"/>.</li>
                            <li>Exponential: maximize{" "}
                                <InlineMath math="\sum_i w_{i,short}\bigl(\ln\lambda - \lambda r_i - \ln(1 - e^{-\lambda e_i})\bigr)"/>.
                                Its derivative is the left side of the equation above. The function is concave, since a
                                truncated exponential is an exponential family with natural parameter{" "}
                                <InlineMath math="-\lambda"/>. <InlineMath math="\blacksquare"/></li>
                        </ul>
                    </>}
                    ko={<>
                        <p>
                            따라서 하한을 최대로 하는 <InlineMath math="\vartheta^*"/>는{" "}
                            <InlineMath math="\ell(\vartheta^*) \ge B(\vartheta^*) \ge B(\vartheta') = \ell(\vartheta')"/>을
                            만족한다. 하한은 parameter별 문제로 나뉜다.
                        </p>
                        <ul>
                            <li>weight: <InlineMath math="\sum_c z_c = 1"/>에서{" "}
                                <InlineMath math="\sum_c (\sum_i w_{ic}) \ln z_c"/>를 최대로 한다. Lagrange multiplier를 쓰면{" "}
                                <InlineMath math="z_c \propto \sum_i w_{ic}"/>이고, <InlineMath math="c"/>에 대한 합은{" "}
                                <InlineMath math="n"/>이다.</li>
                            <li>Gaussian: <InlineMath math="-\sum_i w_{i,hit}\bigl(\ln\sigma_r + (r_i - e_i)^2/(2\sigma_r^2)\bigr)"/>를
                                최대로 한다. 도함수를 0으로 두면 가중 제곱평균이 나온다. <InlineMath math="\Phi"/>가 들어 있는 분모가{" "}
                                <InlineMath math="\sigma_r"/>에 의존하는 것은 무시했다. 모든 <InlineMath math="e_i"/>가 0과{" "}
                                <InlineMath math="r_{max}"/>에서 <InlineMath math="\sigma_r"/>의 몇 배 이상 떨어져 있으면 사실상 정확하다.</li>
                            <li>지수분포:{" "}
                                <InlineMath math="\sum_i w_{i,short}\bigl(\ln\lambda - \lambda r_i - \ln(1 - e^{-\lambda e_i})\bigr)"/>을
                                최대로 한다. 도함수가 위 식의 좌변이다. 잘린 지수분포는 natural parameter가 <InlineMath math="-\lambda"/>인 exponential
                                family이므로 이 함수는 오목하다. <InlineMath math="\blacksquare"/></li>
                        </ul>
                    </>}
                />
            </Proof>
            <T
                en={<p>
                    <strong>Example.</strong> 1,000 readings are drawn from the model of the previous example, with
                    expected ranges uniform between 1.5 and 5 m. EM starts from equal weights,{" "}
                    <InlineMath math="\sigma_r = 1"/> m and <InlineMath math="\lambda = 1"/> per meter.
                </p>}
                ko={<p>
                    <strong>예제.</strong> 앞 예제의 모델에서 측정값 1,000개를 뽑는다. 예상 거리는 1.5 m와 5 m 사이에서 균일하게 고른다. EM은 weight가 모두 같고{" "}
                    <InlineMath math="\sigma_r = 1"/> m, <InlineMath math="\lambda = 1"/> /m인 상태에서 시작한다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("iteration", "반복")}</th>
                    <th><InlineMath math="z_{hit}"/></th>
                    <th><InlineMath math="z_{short}"/></th>
                    <th><InlineMath math="z_{max}"/></th>
                    <th><InlineMath math="z_{rand}"/></th>
                    <th><InlineMath math="\sigma_r"/></th>
                    <th><InlineMath math="\lambda"/></th>
                    <th><InlineMath math="\ell"/></th>
                </tr></thead>
                <tbody>
                    <tr><td>0</td><td>0.250</td><td>0.250</td><td>0.250</td><td>0.250</td><td>1.000</td><td>1.000</td><td>−1891.7</td></tr>
                    <tr><td>1</td><td>0.566</td><td>0.125</td><td>0.053</td><td>0.256</td><td>0.385</td><td>0.000</td><td>−1038.6</td></tr>
                    <tr><td>2</td><td>0.723</td><td>0.088</td><td>0.053</td><td>0.136</td><td>0.298</td><td>0.000</td><td>−910.8</td></tr>
                    <tr><td>5</td><td>0.791</td><td>0.091</td><td>0.053</td><td>0.065</td><td>0.296</td><td>0.369</td><td>−889.3</td></tr>
                    <tr><td>20</td><td>0.806</td><td>0.099</td><td>0.053</td><td>0.042</td><td>0.302</td><td>0.516</td><td>−886.9</td></tr>
                    <tr><td>{t("true", "실제")}</td><td>0.800</td><td>0.100</td><td>0.050</td><td>0.050</td><td>0.300</td><td>0.500</td><td>–</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The value 0.000 for <InlineMath math="\lambda"/> is the lower limit of the search, at which{" "}
                        <InlineMath math="p_{short}"/> is uniform in front of the wall. The estimate recovers as soon
                        as readings near the wall are assigned to the Gaussian. The textbook gives the shorter update{" "}
                        <InlineMath math="\lambda = \sum_i w_{i,short} / \sum_i w_{i,short}\, r_i"/>, the estimate for
                        an exponential that is not truncated. Applied to the final weights of this example, it gives
                        0.86 instead of 0.52, because the wall cuts off the long distances that a small{" "}
                        <InlineMath math="\lambda"/> would produce.
                    </p>
                    <p>
                        EM finds a local maximum, and the likelihood is unbounded if a component explains a single
                        reading exactly with <InlineMath math="\sigma_r \to 0"/>. The implementation limits{" "}
                        <InlineMath math="\sigma_r"/> from below.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="\lambda"/>의 0.000은 탐색 범위의 하한이고, 이때 <InlineMath math="p_{short}"/>는 벽 앞에서 균일하다. 벽 근처의
                        측정값이 Gaussian에 배정되면 추정값이 제자리를 찾는다. 교과서에는 더 짧은 갱신식{" "}
                        <InlineMath math="\lambda = \sum_i w_{i,short} / \sum_i w_{i,short}\, r_i"/>가 나온다. 잘리지 않은 지수분포의
                        추정값이다. 이 예제의 마지막 weight에 적용하면 0.52가 아니라 0.86이 된다. <InlineMath math="\lambda"/>가 작을 때 나올 먼 거리를 벽이 잘라
                        내기 때문이다.
                    </p>
                    <p>
                        EM은 local maximum을 찾는다. 또 한 성분이 측정값 하나를 정확히 설명하면서 <InlineMath math="\sigma_r \to 0"/>이 되면
                        likelihood는 한없이 커진다. 그래서 구현에서는 <InlineMath math="\sigma_r"/>에 하한을 둔다.
                    </p>
                </>}
            />

            <h2>{t("The Likelihood Field", "Likelihood field")}</h2>
            <T
                en={<p>
                    The beam model needs a ray cast per beam and pose. The expected range also jumps where a ray slips
                    past the edge of an obstacle, so the likelihood is not a continuous function of the pose. The{" "}
                    <strong>likelihood field</strong> [1] avoids both. It transforms the end point of the beam into the
                    map and uses only its distance to the nearest obstacle:
                </p>}
                ko={<p>
                    beam model에서는 pose와 빔마다 raycast가 필요하다. 또 광선이 장애물의 모서리를 벗어나는 순간 예상 거리가 불연속으로 바뀌므로 likelihood는 pose의
                    연속함수가 아니다. <strong>likelihood field</strong> [1]에는 두 문제가 없다. 빔의 끝점을 지도로 옮기고 가장 가까운 장애물까지의 거리만 쓴다.
                </p>}
            />
            <BlockMath math="q(r, \beta \mid x, m) = z_{hit}\,\mathcal N\bigl(d(p);\, 0, \sigma^2\bigr) + \frac{z_{rand}}{r_{max}}, \qquad p = x \oplus (r\cos\beta,\ r\sin\beta)"/>
            <Terms items={[
                ["q", t("new term: score of a beam. It is not a density over ranges, because its integral over r depends on the pose", "새로 추가된 항. 빔의 점수. r에 대해 적분한 값이 pose마다 다르므로 거리에 대한 density가 아니다")],
                ["p", t("new term: end point of the beam in the map", "새로 추가된 항. 지도로 옮긴 빔의 끝점")],
                ["d(p)", t("new term: distance from p to the nearest obstacle surface (m), read from a table", "새로 추가된 항. p에서 가장 가까운 장애물 표면까지의 거리 (m). 표에서 읽는다")],
                ["\\sigma", t("new term: standard deviation of this distance (m), which covers sensor noise and errors of the map", "새로 추가된 항. 이 거리의 표준편차 (m). 센서 noise와 지도의 오차를 함께 나타낸다")],
                ["z_{hit},\\ z_{rand},\\ r_{max}", t("mixture weights and maximum range", "mixing weight와 최대 측정 거리")],
            ]}/>
            <T
                en={<>
                    <p>
                        A beam without an echo has no end point and is skipped. The distance is a continuous function:
                        if <InlineMath math="p"/> moves by <InlineMath math="s"/>, it changes by at most{" "}
                        <InlineMath math="s"/>. The implementation stores the distances between cell centers and
                        interpolates them, because a lookup without interpolation would jump at every cell border.
                    </p>
                    <p>
                        <strong>The table.</strong> Felzenszwalb and Huttenlocher [4] compute the exact Euclidean
                        distance of all cells in linear time. The squared distance separates into the two axes:
                    </p>
                </>}
                ko={<>
                    <p>
                        echo가 없는 빔은 끝점이 없으므로 건너뛴다. 거리는 연속함수다. <InlineMath math="p"/>가 <InlineMath math="s"/>만큼 움직이면 값은 많아야{" "}
                        <InlineMath math="s"/>만큼 변한다. 구현에서는 셀 중심 사이의 거리를 저장하고 보간한다. 보간하지 않고 읽으면 셀의 경계마다 값이 뛴다.
                    </p>
                    <p>
                        <strong>표 만들기.</strong> Felzenszwalb와 Huttenlocher [4]의 방법은 모든 셀의 정확한 Euclidean distance를 선형 시간에 구한다.
                        거리의 제곱은 두 축으로 나뉜다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{aligned} D^2(i, j) &= \min_{(i', j') \in O} \bigl[(i - i')^2 + (j - j')^2\bigr] = \min_{i'} \bigl[(i - i')^2 + g(i', j)\bigr], \\ g(i', j) &= \min_{j' :\, (i', j') \in O} (j - j')^2 \end{aligned}"/>
            <Terms items={[
                ["D^2(i, j)", t("new term: squared distance from cell (i, j) to the nearest occupied cell, in cells", "새로 추가된 항. 셀 (i, j)에서 가장 가까운 occupied cell까지 거리의 제곱. 단위는 셀이다")],
                ["O", t("new term: set of occupied cells", "새로 추가된 항. occupied cell의 집합")],
                ["g(i', j)", t("new term: the same within row i' only, infinite if the row has no occupied cell", "새로 추가된 항. 행 i' 안에서만 구한 같은 값. 그 행에 occupied cell이 없으면 무한대다")],
                ["i,\\ j", t("row and column", "행과 열")],
            ]}/>
            <T
                en={<p>
                    Both steps are the same one-dimensional problem,{" "}
                    <InlineMath math="\min_q (p - q)^2 + f(q)"/>. Each <InlineMath math="q"/> contributes a parabola in{" "}
                    <InlineMath math="p"/>, all of the same shape, so two of them intersect exactly once, at
                </p>}
                ko={<p>
                    두 단계는 같은 1차원 문제 <InlineMath math="\min_q (p - q)^2 + f(q)"/>다. <InlineMath math="q"/>마다{" "}
                    <InlineMath math="p"/>에 대한 포물선이 하나씩 생긴다. 모양이 모두 같으므로 두 포물선은 정확히 한 번 만나고, 만나는 곳은 다음과 같다.
                </p>}
            />
            <BlockMath math="s = \frac{\bigl(f(q) + q^2\bigr) - \bigl(f(v) + v^2\bigr)}{2(q - v)}"/>
            <Terms items={[
                ["s", t("new term: intersection of the parabolas of q and v. To its right the parabola with the larger index is lower", "새로 추가된 항. q의 포물선과 v의 포물선이 만나는 곳. 이보다 오른쪽에서는 번호가 큰 포물선이 더 낮다")],
                ["q,\\ v", t("new term: indices of two parabolas, v < q", "새로 추가된 항. 두 포물선의 번호. v < q다")],
                ["f", t("new term: input values of the row or column", "새로 추가된 항. 행이나 열의 입력값")],
            ]}/>
            <T
                en={<p>
                    The parabolas are added from left to right. If a new one intersects the last one of the envelope to
                    the left of the point where that one began, the last one is nowhere the lowest and is removed. Each
                    parabola is added once and removed at most once, so a map of <InlineMath math="n"/> cells takes{" "}
                    <InlineMath math="O(n)"/> time.
                </p>}
                ko={<p>
                    포물선은 왼쪽에서 오른쪽으로 하나씩 추가한다. 새 포물선이 envelope의 마지막 포물선과 만나는 곳이 그 포물선이 시작된 곳보다 왼쪽이면, 마지막 포물선은 어디에서도 가장
                    낮지 않으므로 제거한다. 포물선마다 추가는 한 번, 제거는 많아야 한 번이므로 셀이 <InlineMath math="n"/>개인 지도에 <InlineMath math="O(n)"/>{" "}
                    시간이 걸린다.
                </p>}
            />

            <h2>{t("Scan Correlation", "Scan correlation")}</h2>
            <T
                en={<p>
                    The likelihood field looks only at end points. The free space along the beams is evidence as well.{" "}
                    <strong>Correlation-based</strong> models draw the scan into a small grid at the pose{" "}
                    <InlineMath math="x"/>: cells at end points are occupied, cells that a beam crossed are free. This
                    local map is compared with the global map over the cells that the scan observed:
                </p>}
                ko={<p>
                    likelihood field는 끝점만 본다. 그러나 빔이 지나간 free space도 정보다. <strong>correlation</strong>을 쓰는 모델에서는 pose{" "}
                    <InlineMath math="x"/>에서 스캔을 작은 grid에 그린다. 끝점이 있는 셀은 occupied, 빔이 지나간 셀은 free다. 이 local map을 전체 지도와,
                    스캔이 관측한 셀에서만 비교한다.
                </p>}
            />
            <BlockMath math="\rho(x) = \frac{\sum_{c \in C} (m_c - \bar m)(l_c - \bar l)}{\sqrt{\sum_{c \in C} (m_c - \bar m)^2 \; \sum_{c \in C} (l_c - \bar l)^2}}"/>
            <Terms items={[
                ["\\rho(x)", t("new term: correlation coefficient, between −1 and 1", "새로 추가된 항. 상관계수. −1과 1 사이다")],
                ["C", t("new term: cells that the scan observes from the pose x", "새로 추가된 항. pose x에서 스캔이 관측한 셀")],
                ["m_c,\\ l_c", t("new term: 1 if cell c is occupied in the global map and in the local map, otherwise 0", "새로 추가된 항. 셀 c가 전체 지도와 local map에서 각각 occupied이면 1, 아니면 0")],
                ["\\bar m,\\ \\bar l", t("new term: their means over C", "새로 추가된 항. C에서의 평균")],
            ]}/>
            <T
                en={<p>
                    The textbook uses a common mean of both maps in place of <InlineMath math="\bar m"/> and{" "}
                    <InlineMath math="\bar l"/> and takes <InlineMath math="\max(\rho, 0)"/> as the likelihood. That
                    choice has no derivation from a noise model. It weights a whole scan like a single observation, so
                    it is far less peaked than the product over beams. Searching for the pose with the best agreement
                    between a scan and a map is the subject of <em>correlative scan matching</em> [5].
                </p>}
                ko={<p>
                    교과서는 <InlineMath math="\bar m"/>과 <InlineMath math="\bar l"/> 대신 두 지도의 공통 평균을 쓰고{" "}
                    <InlineMath math="\max(\rho, 0)"/>을 likelihood로 쓴다. 이 선택은 noise 모델에서 유도한 것이 아니다. 스캔 전체를 관측 하나처럼 다루므로
                    빔마다의 곱보다 훨씬 완만하다. 스캔과 지도가 가장 잘 맞는 pose를 찾는 문제는 <em>correlative scan matching</em> [5]에서 다룬다.
                </p>}
            />

            <h2>{t("Comparison of the Models", "모델의 비교")}</h2>
            <T
                en={<p>
                    One scan with 36 beams over a full circle, a range noise of 0.05 m and{" "}
                    <InlineMath math="r_{max} = 6"/> m was simulated in the office map of the demo at{" "}
                    <InlineMath math="(4.6, 4.4)"/>. All models use <InlineMath math="\sigma = 0.1"/> m. The first
                    column moves the pose along a line of 1 m in steps of 1 cm and gives the largest change of the
                    score in one step, relative to the difference between the highest and the lowest score on the line.
                    The other columns give the distance between the robot and the free cell with the highest score. In
                    the last one, a flat object 0.8 m in front of the robot, which is not in the map, blocks 5 beams.
                </p>}
                ko={<p>
                    데모의 office 지도에서 <InlineMath math="(4.6, 4.4)"/>에 있는 로봇의 스캔 하나를 시뮬레이션했다. 빔 36개가 한 바퀴를 덮고, 거리 noise는
                    0.05 m, <InlineMath math="r_{max} = 6"/> m다. 모든 모델에서 <InlineMath math="\sigma = 0.1"/> m로 두었다. 첫 열은 pose를 1 m
                    길이의 직선을 따라 1 cm씩 옮길 때 한 스텝에서 점수가 가장 크게 변한 정도를, 직선 위 최고점과 최저점의 차이에 대한 비율로 나타낸다. 나머지 두 열은 점수가 가장 높은
                    free cell과 로봇의 거리다. 마지막 열에서는 지도에 없는 평평한 물체가 로봇 앞 0.8 m에서 빔 5개를 가린다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("model", "모델")}</th>
                    <th>{t("largest change in 1 cm", "1 cm에서의 최대 변화")}</th>
                    <th>{t("error, no object", "오차, 물체 없음")}</th>
                    <th>{t("error, object", "오차, 물체 있음")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>{t("Gaussian only", "Gaussian만")}</td><td>43%</td><td>0.04 m</td><td>5.66 m</td></tr>
                    <tr><td>beam model</td><td>8.2%</td><td>0.04 m</td><td>0.04 m</td></tr>
                    <tr><td>likelihood field</td><td>2.5%</td><td>0.04 m</td><td>6.89 m</td></tr>
                    <tr><td>scan correlation</td><td>11%</td><td>0.04 m</td><td>0.04 m</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <ul>
                        <li><strong>Unexpected objects.</strong> The likelihood field has no component for them. The
                            points on the object agree with a wall elsewhere, and nothing penalizes the walls that the
                            other beams would have to cross there. The beam model explains the short readings by{" "}
                            <InlineMath math="z_{short}"/>, and the correlation also uses the free cells.</li>
                        <li><strong>Smoothness.</strong> The likelihood field changes gradually. Optimization by
                            gradients and particle filters with few particles depend on this property. The beam model
                            jumps at edges, and the correlation changes whenever a point enters another cell.</li>
                        <li><strong>Cost per beam.</strong> A ray cast visits every cell up to the obstacle, and so
                            does drawing a beam for the correlation. The field needs one lookup. Expected ranges can be
                            stored too, as on the page <PageLink slug="histogram_filter"/>, but that table has three
                            dimensions and the field has two.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>예상하지 못한 물체.</strong> likelihood field에는 이를 나타내는 성분이 없다. 물체 위의 점들이 다른 곳의 벽과 맞아떨어지고, 그곳에서 다른
                            빔들이 벽을 뚫고 지나가야 한다는 사실에는 아무 penalty도 없다. beam model은 짧은 측정값을 <InlineMath math="z_{short}"/>로
                            설명하고, correlation은 free cell도 함께 비교한다.</li>
                        <li><strong>매끄러움.</strong> likelihood field는 완만하게 변한다. gradient를 쓰는 최적화나 particle이 적은 particle filter에는 이
                            성질이 필요하다. beam model은 모서리에서 값이 뛰고, correlation은 점이 다른 셀로 넘어갈 때마다 변한다.</li>
                        <li><strong>빔당 비용.</strong> raycast는 장애물까지의 모든 셀을 방문하고, correlation에서 빔을 그릴 때도 그렇다. likelihood field는
                            표를 한 번 읽는다. 예상 거리도 <PageLink slug="histogram_filter"/> 페이지처럼 표로 만들어 둘 수 있지만, 그 표는 3차원이고
                            field는 2차원이다.</li>
                    </ul>
                </>}
            />

            <h2>{t("Dependent Beams", "서로 독립이 아닌 빔")}</h2>
            <T
                en={<p>
                    Neighboring beams often share an error. A door that is open in reality and closed in the map
                    shifts all beams that pass through it. If <InlineMath math="k"/> beams carry the same information,
                    the product counts it <InlineMath math="k"/> times. For a Gaussian likelihood this gives
                </p>}
                ko={<p>
                    이웃한 빔들은 오차를 공유하는 일이 많다. 지도에서는 닫혀 있는 문이 실제로 열려 있으면 그 문을 지나는 빔이 모두 영향을 받는다. 빔 <InlineMath math="k"/>개가 같은
                    정보를 담고 있으면 곱에서는 이 정보를 <InlineMath math="k"/>번 센다. Gaussian likelihood에서는 다음과 같다.
                </p>}
            />
            <BlockMath math="\mathcal N(r;\, e(x), \sigma_r^2)^k \;\propto\; \mathcal N\bigl(r;\, e(x), \sigma_r^2 / k\bigr)"/>
            <Terms items={[
                ["k", t("new term: number of beams with the same information", "새로 추가된 항. 같은 정보를 담은 빔의 수")],
                ["e(x)", t("range expected at the pose x", "pose x에서의 예상 거리")],
                ["r,\\ \\sigma_r", t("measured range and standard deviation of its noise", "측정 거리와 그 noise의 표준편차")],
            ]}/>
            <T
                en={<p>
                    The estimated standard deviation is too small by the factor <InlineMath math="\sqrt k"/>. A
                    particle filter then keeps only the few particles that happen to match best. Common remedies are to
                    use only every tenth beam or so, to raise the likelihood to a power below 1, or to choose{" "}
                    <InlineMath math="\sigma_r"/> larger than the sensor noise. The scenario of the
                    pages <PageLink slug="particle_filter"/> and <PageLink slug="mcl"/> has a large sensor noise instead, so
                    that the correct <InlineMath math="\sigma_r"/> already gives a broad likelihood.
                </p>}
                ko={<p>
                    추정한 표준편차가 <InlineMath math="\sqrt k"/>배 작아진다. 그러면 particle filter에는 우연히 가장 잘 맞은 particle 몇 개만 남는다. 흔히 빔을
                    열 개에 하나 정도로 솎아 쓰거나, likelihood를 1보다 작은 수로 거듭제곱하거나, <InlineMath math="\sigma_r"/>을 센서 noise보다 크게 잡는다.{" "}
                    <PageLink slug="particle_filter"/>와 <PageLink slug="mcl"/> 페이지의 시나리오는 센서 noise 자체를 크게 두어, 올바른{" "}
                    <InlineMath math="\sigma_r"/>로도 likelihood가 넓다.
                </p>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The likelihood field is the model with a separate precomputation. For a map with{" "}
                    <InlineMath math="n"/> cells it takes <InlineMath math="O(n)"/> time and memory once, and then{" "}
                    <InlineMath math="O(K)"/> per pose. The beam model replaces steps 4 to 6 by a ray cast and the
                    mixture density.
                </p>}
                ko={<p>
                    likelihood field에는 미리 하는 계산이 따로 있다. 셀이 <InlineMath math="n"/>개인 지도에서 시간과 메모리가 한 번{" "}
                    <InlineMath math="O(n)"/>만큼 들고, 그 뒤로는 pose마다 <InlineMath math="O(K)"/>가 든다. beam model에서는 4~6단계 대신 raycast를 하고
                    혼합 density를 계산한다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Compute the squared distance within each row. A row without an occupied cell stays infinite.</li>
                    <li>Combine the rows along each column. The result is exact, not an approximation by steps between
                        neighbors.</li>
                    <li>Skip beams without an echo. Treating <InlineMath math="r_{max}"/> as an end point would reward
                        poses with an obstacle at exactly this distance.</li>
                    <li>Transform the end point into the map with the pose of the sensor.</li>
                    <li>Interpolate the distance. The centers of occupied cells lie half a cell behind the
                        surface.</li>
                    <li>Add the logarithm. The term <InlineMath math="z_{rand}/r_{max}"/> bounds the penalty of a
                        single beam from below, and it must be positive.</li>
                </ol>}
                ko={<ol>
                    <li>행마다 그 행 안에서 거리의 제곱을 구한다. occupied cell이 없는 행은 무한대로 남는다.</li>
                    <li>열마다 행의 결과를 합친다. 이웃 셀 사이의 걸음 수로 근사한 값이 아니라 정확한 거리다.</li>
                    <li>echo가 없는 빔은 건너뛴다. <InlineMath math="r_{max}"/>를 끝점으로 다루면 정확히 그 거리에 장애물이 있는 pose가 높은 점수를 받는다.</li>
                    <li>센서의 pose로 끝점을 지도에 옮긴다.</li>
                    <li>거리를 보간한다. occupied cell의 중심은 표면보다 셀의 절반만큼 안쪽에 있다.</li>
                    <li>로그를 더한다. <InlineMath math="z_{rand}/r_{max}"/> 항은 빔 하나가 줄 수 있는 penalty를 제한하며, 반드시 양수여야 한다.</li>
                </ol>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    One scan is scored at every free cell of the map, with the heading of the robot plus the chosen
                    error. The height of a cell shows its score between the lowest and the highest value. With the
                    object in front, switch between the beam model and the likelihood field at{" "}
                    <InlineMath math="\sigma = 0.1"/> m. Then remove the object. A larger{" "}
                    <InlineMath math="\sigma"/> widens the peak. It does not affect the correlation, which has no such
                    parameter.
                </p>}
                ko={<p>
                    스캔 하나를 지도의 모든 free cell에서 평가한다. heading은 로봇의 heading에 슬라이더로 정한 오차를 더한 값이다. 셀의 높이는 점수를 최솟값과 최댓값 사이에서
                    나타낸다. 앞에 물체를 둔 상태에서 <InlineMath math="\sigma = 0.1"/> m로 beam model과 likelihood field를 번갈아 선택하고, 이어서 물체를
                    없애 본다. <InlineMath math="\sigma"/>를 키우면 봉우리가 넓어진다. correlation에는 이 parameter가 없으므로 변하지 않는다.
                </p>}
            />
            <RangeDemo/>

            <h2>{t("Implementation", "Implementation")}</h2>
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [file("python/slam/foundations/range_models.py", pyImpl)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/foundations/range_models.hpp", cppHeader),
                    file("cpp/src/foundations/range_models.cpp", cppImpl),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    S. Thrun, W. Burgard, D. Fox,{" "}
                    <a href="https://mitpress.mit.edu/9780262201629/probabilistic-robotics/" target="_blank" rel="noopener noreferrer">
                        <em>Probabilistic Robotics</em>
                    </a>,
                    MIT Press, 2005 — Ch. 6: the beam model with its mixture and EM, the likelihood field and
                    correlation-based models.
                </li>
                <li>
                    D. Fox, W. Burgard, S. Thrun,{" "}
                    <a href="https://doi.org/10.1613/jair.616" target="_blank" rel="noopener noreferrer">
                        <em>Markov Localization for Mobile Robots in Dynamic Environments</em>
                    </a>,
                    Journal of Artificial Intelligence Research 11:391–427, 1999 — range models and localization
                    among people who block the sensor.
                </li>
                <li>
                    A. P. Dempster, N. M. Laird, D. B. Rubin,{" "}
                    <a href="https://doi.org/10.1111/j.2517-6161.1977.tb01600.x" target="_blank" rel="noopener noreferrer">
                        <em>Maximum Likelihood from Incomplete Data via the EM Algorithm</em>
                    </a>,
                    Journal of the Royal Statistical Society, Series B 39(1), 1977 — EM and its monotonicity.
                </li>
                <li>
                    P. F. Felzenszwalb, D. P. Huttenlocher,{" "}
                    <a href="https://doi.org/10.4086/toc.2012.v008a019" target="_blank" rel="noopener noreferrer">
                        <em>Distance Transforms of Sampled Functions</em>
                    </a>,
                    Theory of Computing 8:415–428, 2012 — the exact distance transform in linear time.
                </li>
                <li>
                    E. B. Olson,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.2009.5152375" target="_blank" rel="noopener noreferrer">
                        <em>Real-Time Correlative Scan Matching</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation, 2009 — search for the best pose of a
                    scan.
                </li>
            </ol>
        </>
    )
}

export default RangeModelsPage
