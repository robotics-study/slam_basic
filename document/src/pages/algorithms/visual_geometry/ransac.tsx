import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import RansacDemo from "../../../components/panels/visual_geometry/RansacDemo";
import pyRansac from "../../../../../python/slam/core/ransac.py?raw";
import pyLine from "../../../../../python/slam/visual_geometry/line_fitting.py?raw";
import cppRansac from "../../../../../cpp/include/slam/core/ransac.hpp?raw";
import cppCount from "../../../../../cpp/src/core/ransac.cpp?raw";
import cppLine from "../../../../../cpp/src/visual_geometry/line_fitting.cpp?raw";

const PSEUDOCODE = `function RANSAC(data, s, t, p, N_max):
    best = {};  N = N_max;  k = 0
    while k < N:
        S = s distinct data, drawn uniformly      # 1
        for each model M through S:               # 2
            C = {i : error(M, i) <= t}            # 3
            if |C| > |best|:
                best = C
                w = |best| / |data|               # 4
                N = min(N_max, log(1 - p) / log(1 - w^s))
        k = k + 1
    return LeastSquares(best)                     # 5`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const RansacPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Matches between images contain wrong pairs, and scans contain points of objects that are not in the
                    model. Random sample consensus (RANSAC), introduced by Fischler and Bolles (1981), estimates a model
                    from such data. This page derives how many samples the method needs and uses a line in a planar scan
                    as its example. The page <PageLink slug="epipolar_geometry"/> applies the same code to matched
                    pixels, which come from the methods on the page <PageLink slug="feature_matching"/>.
                </p>}
                ko={<p>
                    영상 사이의 matching에는 틀린 쌍이 섞이고, 스캔에는 모델에 없는 물체의 점이 섞인다. Fischler와 Bolles(1981)가 제안한 random sample
                    consensus(RANSAC)는 이런 데이터에서 모델을 추정하는 방법이다. 이 페이지에서는 필요한 표본의 수를 유도하고, 평면 스캔 속의 직선을 예로 든다.{" "}
                    <PageLink slug="epipolar_geometry"/> 페이지에서는 같은 코드를 matching한 픽셀에 적용한다. 픽셀을 matching하는
                    방법은 <PageLink slug="feature_matching"/> 페이지에 있다.
                </p>}
            />

            <h2>{t("The Effect of an Outlier", "Outlier의 영향")}</h2>
            <T
                en={<>
                    <p>
                        Data that follow the model up to a small Gaussian error are <strong>inliers</strong>. All others are{" "}
                        <strong>outliers</strong>. Least squares is the maximum likelihood estimate for inliers only. It
                        weights an error by its square, so one distant point can move the result without limit.
                    </p>
                    <p>
                        <strong>Example.</strong> Five points lie on the line <InlineMath math="y = 0"/>, at{" "}
                        <InlineMath math="x = 0, 1, 2, 3, 4"/>, and a sixth point is at (4, 10). The line that minimizes the
                        sum of squared perpendicular distances to all six points has an angle of 77.3° to the correct one.
                        A line through two of the first five points contains all five.
                    </p>
                </>}
                ko={<>
                    <p>
                        작은 Gaussian 오차를 제외하고 모델을 따르는 데이터를 <strong>inlier</strong>, 나머지를 <strong>outlier</strong>라고 한다. least squares는 inlier만
                        있을 때의 maximum likelihood 추정이다. 오차를 제곱해서 더하므로 멀리 떨어진 점 하나가 결과를 얼마든지 옮길 수 있다.
                    </p>
                    <p>
                        <strong>예제.</strong> 점 다섯 개가 직선 <InlineMath math="y = 0"/> 위의 <InlineMath math="x = 0, 1, 2, 3, 4"/>에 있고, 여섯째
                        점은 (4, 10)에 있다. 여섯 점까지의 수직 거리 제곱합이 가장 작은 직선은 옳은 직선과 77.3°의 각을 이룬다. 반면 앞의 다섯 점 가운데 둘을 지나는 직선에는 다섯
                        점이 모두 놓인다.
                    </p>
                </>}
            />

            <h2>{t("Minimal Samples and Consensus", "최소 표본과 consensus")}</h2>
            <T
                en={<p>
                    RANSAC reverses the usual order. It takes the smallest sample that determines a model, computes the
                    model, and counts the data that agree with it. This is repeated, and the model with the largest
                    count is kept:
                </p>}
                ko={<p>
                    RANSAC은 보통의 추정과 순서가 반대다. 모델을 정하는 데 필요한 가장 작은 표본을 뽑아 모델을 계산한 뒤, 그 모델에 동의하는 데이터를 센다. 이 과정을 되풀이하고 개수가
                    가장 많은 모델을 남긴다.
                </p>}
            />
            <BlockMath math="C(M) = \{\, i : \epsilon(M, z_i) \le \tau \,\}, \qquad \hat M = \arg\max_{M \in \{M_1, \dots, M_N\}} \lvert C(M) \rvert"/>
            <Terms items={[
                ["z_i", t("datum i, here a point of the scan", "데이터 i. 여기서는 스캔의 점이다")],
                ["M_k", t("model computed from the k-th sample", "k번째 표본으로 계산한 모델")],
                ["\\epsilon(M, z_i)", t("distance of the datum from the model", "데이터와 모델 사이의 거리")],
                ["\\tau", t("threshold on this distance", "이 거리의 threshold")],
                ["C(M)", t("consensus set, the data that agree with the model", "consensus set. 모델에 동의하는 데이터의 집합이다")],
                ["N", t("number of samples", "표본의 수")],
            ]}/>
            <T
                en={<p>
                    The sample is minimal because every additional datum raises the probability that the sample contains
                    an outlier. For a line in the plane the sample size is 2, for a homography 4 and for the eight-point
                    algorithm 8. If the inlier error has the standard deviation <InlineMath math="\sigma"/>, the
                    threshold follows from the distribution of the distance. The distance of a point from a line has one
                    degree of freedom, so <InlineMath math="\tau = 1.96\,\sigma"/> accepts 95% of the inliers and{" "}
                    <InlineMath math="\tau = 3\,\sigma"/> accepts 99.7%.
                </p>}
                ko={<p>
                    최소 표본을 쓰는 이유는 데이터를 하나 더 넣을 때마다 표본에 outlier가 들어갈 확률이 커지기 때문이다. 표본의 크기는 평면 위의 직선이면 2, homography이면 4,
                    eight-point algorithm이면 8이다. inlier 오차의 표준편차가 <InlineMath math="\sigma"/>이면 거리의 분포에서 threshold를 정한다. 점과 직선 사이의 거리는
                    자유도가 1이므로 <InlineMath math="\tau = 1.96\,\sigma"/>이면 inlier의 95%를, <InlineMath math="\tau = 3\,\sigma"/>이면 99.7%를
                    받아들인다.
                </p>}
            />

            <h2>{t("The Number of Samples", "표본의 수")}</h2>
            <T
                en={<p>
                    Let <InlineMath math="w"/> be the fraction of inliers. If the data are drawn independently, a sample of
                    size <InlineMath math="s"/> contains only inliers with probability <InlineMath math="w^s"/>. All{" "}
                    <InlineMath math="N"/> samples contain at least one outlier with probability{" "}
                    <InlineMath math="(1 - w^s)^N"/>. This probability of failure must not exceed{" "}
                    <InlineMath math="1 - p"/>:
                </p>}
                ko={<p>
                    inlier의 비율을 <InlineMath math="w"/>라고 하자. 데이터를 독립적으로 뽑으면 크기가 <InlineMath math="s"/>인 표본이 inlier로만 이루어질 확률은{" "}
                    <InlineMath math="w^s"/>다. 표본 <InlineMath math="N"/>개에 모두 outlier가 하나 이상 들어 있을 확률은{" "}
                    <InlineMath math="(1 - w^s)^N"/>이다. 이 실패 확률이 <InlineMath math="1 - p"/>를 넘지 않아야 한다.
                </p>}
            />
            <BlockMath math="(1 - w^s)^N \le 1 - p \quad\Longleftrightarrow\quad N \ge \frac{\log(1 - p)}{\log(1 - w^s)}"/>
            <Terms items={[
                ["w", t("new term: fraction of inliers in the data", "새로 추가된 항. 데이터에서 inlier의 비율")],
                ["s", t("new term: size of a sample", "새로 추가된 항. 표본의 크기")],
                ["N", t("number of samples", "표본의 수")],
                ["p", t("new term: confidence, the required probability of at least one sample without outliers", "새로 추가된 항. confidence. outlier가 없는 표본이 하나 이상 나올 확률의 요구값이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        The direction of the inequality changes in the division because{" "}
                        <InlineMath math="\log(1 - w^s)"/> is negative. For small <InlineMath math="w^s"/> the
                        denominator is close to <InlineMath math="-w^s"/>, so <InlineMath math="N"/> grows like{" "}
                        <InlineMath math="w^{-s}"/>. The number of data does not appear. For{" "}
                        <InlineMath math="p = 0.99"/>:
                    </p>
                    <table>
                        <thead><tr><th>sample size</th><th>w = 0.9</th><th>0.8</th><th>0.7</th><th>0.5</th><th>0.3</th></tr></thead>
                        <tbody>
                        <tr><td>2 (line)</td><td>3</td><td>5</td><td>7</td><td>17</td><td>49</td></tr>
                        <tr><td>4 (homography)</td><td>5</td><td>9</td><td>17</td><td>72</td><td>567</td></tr>
                        <tr><td>5</td><td>6</td><td>12</td><td>26</td><td>146</td><td>1893</td></tr>
                        <tr><td>8 (eight-point)</td><td>9</td><td>26</td><td>78</td><td>1177</td><td>70188</td></tr>
                        </tbody>
                    </table>
                    <p>
                        <strong>Example, continued.</strong> For the six points above, <InlineMath math="w = 5/6"/> and{" "}
                        <InlineMath math="w^2 = 0.694"/>, which gives <InlineMath math="N = 4"/>. The points of a sample are
                        in fact different, so the probability is <InlineMath math="(5/6)(4/5) = 2/3"/> and{" "}
                        <InlineMath math="N = 5"/>. The difference disappears when there are many more data than{" "}
                        <InlineMath math="s"/>. Ten of the 15 possible pairs find a consensus set of five, and the other five
                        find two.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="\log(1 - w^s)"/>가 음수이므로 나눌 때 부등호의 방향이 바뀐다. <InlineMath math="w^s"/>이 작으면 분모는{" "}
                        <InlineMath math="-w^s"/>에 가까우므로 <InlineMath math="N"/>은 <InlineMath math="w^{-s}"/>처럼 커진다. 데이터의 개수는 식에 나오지
                        않는다. <InlineMath math="p = 0.99"/>일 때 값은 다음과 같다.
                    </p>
                    <table>
                        <thead><tr><th>표본의 크기</th><th>w = 0.9</th><th>0.8</th><th>0.7</th><th>0.5</th><th>0.3</th></tr></thead>
                        <tbody>
                        <tr><td>2 (직선)</td><td>3</td><td>5</td><td>7</td><td>17</td><td>49</td></tr>
                        <tr><td>4 (homography)</td><td>5</td><td>9</td><td>17</td><td>72</td><td>567</td></tr>
                        <tr><td>5</td><td>6</td><td>12</td><td>26</td><td>146</td><td>1893</td></tr>
                        <tr><td>8 (eight-point)</td><td>9</td><td>26</td><td>78</td><td>1177</td><td>70188</td></tr>
                        </tbody>
                    </table>
                    <p>
                        <strong>예제(계속).</strong> 앞의 여섯 점에서는 <InlineMath math="w = 5/6"/>, <InlineMath math="w^2 = 0.694"/>이므로{" "}
                        <InlineMath math="N = 4"/>다. 실제로는 한 표본의 점들이 서로 다르므로 확률은 <InlineMath math="(5/6)(4/5) = 2/3"/>이고{" "}
                        <InlineMath math="N = 5"/>다. 데이터가 <InlineMath math="s"/>보다 훨씬 많으면 이 차이는 사라진다. 가능한 쌍 15개 가운데 10개는 크기가 5인 consensus
                        set을 찾고, 나머지 다섯 개는 크기가 2인 것을 찾는다.
                    </p>
                </>}
            />

            <h2>{t("The Adaptive Stop", "표본 수의 갱신")}</h2>
            <T
                en={<>
                    <p>
                        The fraction <InlineMath math="w"/> is unknown before the search. The largest consensus set found so far
                        provides an estimate, <InlineMath math="w = \lvert C \rvert / n"/>. The search starts with a large
                        limit and recomputes <InlineMath math="N"/> whenever a larger set appears (Hartley and Zisserman 2004,
                        Ch. 4). It ends when the number of samples drawn reaches <InlineMath math="N"/>.
                    </p>
                    <p>
                        While the best set is smaller than the set of inliers, <InlineMath math="w"/> is too low and{" "}
                        <InlineMath math="N"/> is too high, so the search only takes longer. If outliers agree with a wrong
                        model by chance, <InlineMath math="w"/> can be too high, and the search may end early. The confidence
                        is therefore a target and not a guarantee.
                    </p>
                    <p>
                        <strong>Noise.</strong> The formula counts every sample without outliers as a success. With noisy
                        inliers the model through a minimal sample is inaccurate, in particular when the points of the
                        sample are close together, and it misses part of the inliers. The search then needs more samples than
                        the formula predicts. This effect is small for a line and large for the eight-point algorithm, as
                        the measurements on the page <PageLink slug="epipolar_geometry"/> show.
                    </p>
                </>}
                ko={<>
                    <p>
                        탐색을 시작할 때는 비율 <InlineMath math="w"/>를 모른다. 지금까지 찾은 가장 큰 consensus set으로{" "}
                        <InlineMath math="w = \lvert C \rvert / n"/>이라고 추정한다. 처음에는 상한을 크게 두고, 더 큰 집합이 나올 때마다{" "}
                        <InlineMath math="N"/>을 다시 계산한다(Hartley와 Zisserman 2004, 4장). 뽑은 표본의 수가 <InlineMath math="N"/>에 이르면 끝낸다.
                    </p>
                    <p>
                        지금까지의 집합이 inlier 전체보다 작으면 <InlineMath math="w"/>는 실제보다 낮고 <InlineMath math="N"/>은 필요한 것보다 크므로, 탐색이 오래 걸릴
                        뿐이다. outlier들이 우연히 틀린 모델에 동의하면 <InlineMath math="w"/>가 실제보다 높아져 탐색이 일찍 끝날 수 있다. 그래서 confidence는 목표값이며
                        보장된 값이 아니다.
                    </p>
                    <p>
                        <strong>Noise.</strong> 이 식은 outlier가 없는 표본을 모두 성공으로 센다. inlier에 noise가 있으면 최소 표본을 지나는 모델은 부정확하고, 표본의 점들이 서로 가까우면
                        더욱 그렇다. 이런 모델은 inlier의 일부를 놓치므로 식에서 구한 것보다 많은 표본이 필요하다. 직선에서는 이 영향이 작고 eight-point algorithm에서는 크다.{" "}
                        <PageLink slug="epipolar_geometry"/> 페이지에 측정한 값이 있다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>A partial Fisher-Yates shuffle draws <InlineMath math="s"/> different indices with{" "}
                        <InlineMath math="s"/> random numbers.</li>
                    <li>A degenerate sample gives no model, for example two equal points. Some minimal problems have several
                        solutions, and each one is tested.</li>
                    <li>The distance of all <InlineMath math="n"/> data from the model is computed.</li>
                    <li>The adaptive limit. For <InlineMath math="w = 1"/> one sample suffices.</li>
                    <li>The model from the minimal sample carries the noise of <InlineMath math="s"/> data. Least squares
                        over the consensus set averages the noise of all of them.</li>
                </ol>}
                ko={<ol>
                    <li>Fisher-Yates shuffle을 <InlineMath math="s"/>번째까지만 해서 난수 <InlineMath math="s"/>개로 서로 다른 번호{" "}
                        <InlineMath math="s"/>개를 뽑는다.</li>
                    <li>같은 점 두 개처럼 degenerate인 표본에서는 모델이 나오지 않는다. 해가 여러 개인 최소 문제에서는 해를 모두 검사한다.</li>
                    <li>데이터 <InlineMath math="n"/>개와 모델 사이의 거리를 모두 계산한다.</li>
                    <li>표본 수의 상한을 갱신한다. <InlineMath math="w = 1"/>이면 표본 하나로 충분하다.</li>
                    <li>최소 표본으로 구한 모델에는 데이터 <InlineMath math="s"/>개의 noise가 그대로 들어 있다. consensus set 전체로 least squares를 풀면 noise가
                        평균된다.</li>
                </ol>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <p>
                        One sample costs the solution of the minimal problem plus <InlineMath math="n"/> distances, so the
                        total is <InlineMath math="O(N(c_s + n))"/> with <InlineMath math="c_s"/> for the minimal solver. The
                        memory is <InlineMath math="O(n)"/>. The table gives results for scans of 80 points in an area of 8 m
                        × 6 m, with <InlineMath math="\sigma = 0.03"/> m, <InlineMath math="\tau = 0.09"/> m and{" "}
                        <InlineMath math="p = 0.99"/>. The outliers are uniform. Each row is the median over 100 scans.
                    </p>
                    <table>
                        <thead><tr><th>outliers</th><th>samples drawn</th><th>angle error, RANSAC</th><th>angle error, least squares</th></tr></thead>
                        <tbody>
                        <tr><td>0%</td><td>2</td><td>0.07°</td><td>0.06°</td></tr>
                        <tr><td>25%</td><td>6</td><td>0.09°</td><td>2.9°</td></tr>
                        <tr><td>50%</td><td>17</td><td>0.11°</td><td>5.4°</td></tr>
                        <tr><td>75%</td><td>62</td><td>0.18°</td><td>9.1°</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The formula predicts 6, 17 and 72 samples for the last three rows. At 75% the search is shorter
                        because some of the uniform outliers lie near the wall and raise <InlineMath math="w"/>. Without
                        outliers least squares is slightly better, since RANSAC rejects the few inliers beyond{" "}
                        <InlineMath math="3\sigma"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        표본 하나마다 최소 문제를 한 번 풀고 거리를 <InlineMath math="n"/>번 계산한다. 최소 문제를 푸는 비용을 <InlineMath math="c_s"/>라 하면 전체는{" "}
                        <InlineMath math="O(N(c_s + n))"/>이고 메모리는 <InlineMath math="O(n)"/>이다. 표는 8 m × 6 m 영역에서 점 80개를 얻은 스캔의 결과다.{" "}
                        <InlineMath math="\sigma = 0.03"/> m, <InlineMath math="\tau = 0.09"/> m, <InlineMath math="p = 0.99"/>이고 outlier는
                        균일하게 분포한다. 각 행은 스캔 100개의 median이다.
                    </p>
                    <table>
                        <thead><tr><th>outlier</th><th>뽑은 표본 수</th><th>각도 오차, RANSAC</th><th>각도 오차, least squares</th></tr></thead>
                        <tbody>
                        <tr><td>0%</td><td>2</td><td>0.07°</td><td>0.06°</td></tr>
                        <tr><td>25%</td><td>6</td><td>0.09°</td><td>2.9°</td></tr>
                        <tr><td>50%</td><td>17</td><td>0.11°</td><td>5.4°</td></tr>
                        <tr><td>75%</td><td>62</td><td>0.18°</td><td>9.1°</td></tr>
                        </tbody>
                    </table>
                    <p>
                        식으로 구한 표본 수는 마지막 세 행에서 6, 17, 72다. 75%에서 탐색이 더 짧은 것은 균일한 outlier의 일부가 우연히 벽 근처에 있어{" "}
                        <InlineMath math="w"/>를 높이기 때문이다. outlier가 없으면 least squares가 조금 더 정확하다. RANSAC은 <InlineMath math="3\sigma"/>를 넘는
                        소수의 inlier를 버리기 때문이다.
                    </p>
                </>}
            />
            <Proof title={t("The expected number of samples until the first success", "첫 성공까지 걸리는 표본 수의 기댓값")}>
                <T
                    en={<p>
                        With <InlineMath math="q = w^s"/>, the first sample without outliers is the{" "}
                        <InlineMath math="k"/>-th with probability <InlineMath math="(1 - q)^{k-1} q"/>, a geometric
                        distribution. Its mean is{" "}
                        <InlineMath math="\sum_k k (1 - q)^{k-1} q = q \cdot \frac{1}{q^2} = \frac{1}{q}"/>, where the sum is the
                        derivative of the geometric series. For <InlineMath math="w = 0.5"/> and{" "}
                        <InlineMath math="s = 2"/> the mean is 4 samples, and 17 samples are needed for a confidence of 0.99. The
                        ratio of the two numbers approaches <InlineMath math="-\log(1 - p) = 4.6"/> for small{" "}
                        <InlineMath math="q"/>. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <InlineMath math="q = w^s"/>이라고 하면 outlier가 없는 표본이 <InlineMath math="k"/>번째에 처음 나올 확률은{" "}
                        <InlineMath math="(1 - q)^{k-1} q"/>, 곧 기하 분포다. 평균은{" "}
                        <InlineMath math="\sum_k k (1 - q)^{k-1} q = q \cdot \frac{1}{q^2} = \frac{1}{q}"/>이며, 이 합은 기하급수를 미분한 것이다.{" "}
                        <InlineMath math="w = 0.5"/>, <InlineMath math="s = 2"/>이면 평균은 4개이고, confidence 0.99에는 17개가 필요하다.{" "}
                        <InlineMath math="q"/>가 작으면 두 수의 비는 <InlineMath math="-\log(1 - p) = 4.6"/>에 가까워진다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>

            <h2>{t("Limits and Variants", "한계와 변형")}</h2>
            <T
                en={<ul>
                    <li>
                        <strong>Threshold.</strong> If <InlineMath math="\tau"/> is too small, inliers are lost and the number of
                        samples grows. If it is too large, wrong models with a slightly larger count win. The count itself does
                        not distinguish a close fit from a loose one. MSAC replaces it by the sum of{" "}
                        <InlineMath math="\min(\epsilon^2, \tau^2)"/>, and MLESAC uses a likelihood (Torr and Zisserman 2000).
                    </li>
                    <li>
                        <strong>Structured outliers.</strong> The derivation assumes that outliers do not agree with each
                        other. A second wall in the scan, or a moving object in an image, forms a consensus set of its own, and
                        the larger set wins.
                    </li>
                    <li>
                        <strong>Few inliers.</strong> The exponent <InlineMath math="s"/> makes large samples expensive. At{" "}
                        <InlineMath math="w = 0.3"/> the eight-point algorithm needs 70188 samples, and a solver with five
                        points needs 1893.
                    </li>
                    <li>
                        <strong>Large problems.</strong> RANSAC chooses among models with few parameters. In a pose graph every
                        pose is unknown and no small sample determines the model. The page{" "}
                        <PageLink slug="robust_backend"/> treats outliers there with robust cost functions.
                    </li>
                </ul>}
                ko={<ul>
                    <li>
                        <strong>Threshold.</strong> <InlineMath math="\tau"/>가 너무 작으면 inlier를 잃고 필요한 표본이 늘어난다. 너무 크면 개수가 조금 더 많은 틀린 모델이
                        선택된다. 개수만으로는 잘 맞는 모델과 느슨하게 맞는 모델을 구별하지 못한다. MSAC은 개수 대신{" "}
                        <InlineMath math="\min(\epsilon^2, \tau^2)"/>의 합을 쓰고, MLESAC은 likelihood를 쓴다(Torr와 Zisserman 2000).
                    </li>
                    <li>
                        <strong>구조가 있는 outlier.</strong> 유도에서는 outlier끼리 서로 동의하지 않는다고 가정했다. 스캔 속의 다른 벽이나 영상 속의 움직이는 물체는 자기들끼리
                        consensus set을 이루며, 둘 가운데 큰 집합이 선택된다.
                    </li>
                    <li>
                        <strong>적은 inlier.</strong> 표본의 크기 <InlineMath math="s"/>가 지수에 있으므로 표본이 크면 비용이 많이 든다.{" "}
                        <InlineMath math="w = 0.3"/>이면 eight-point algorithm에는 표본이 70188개 필요하고, 점 다섯 개를 쓰는 solver에는 1893개가 필요하다.
                    </li>
                    <li>
                        <strong>큰 문제.</strong> RANSAC은 파라미터가 적은 모델 가운데 하나를 고르는 방법이다. pose graph에서는 모든 pose가 미지수이므로 작은 표본으로 모델을 정할 수
                        없다. 이 경우의 outlier는 <PageLink slug="robust_backend"/> 페이지에서 robust cost function으로 다룬다.
                    </li>
                </ul>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    The scan contains 80 points on a wall and in the open area. Each step draws two points and shows the
                    line through them, the band of the threshold, and the points inside it. The chart shows how the required
                    number of samples falls with each larger consensus set. The search ends where it meets the dashed line.
                </p>}
                ko={<p>
                    스캔에는 벽 위의 점과 벽이 아닌 곳의 점이 모두 80개 있다. 스텝마다 점 두 개를 뽑고, 두 점을 지나는 직선과 threshold의 범위, 그 안에 든 점을 보여 준다. 그래프에서는 더 큰
                    consensus set을 찾을 때마다 필요한 표본 수가 줄어든다. 이 값이 점선과 만나면 탐색이 끝난다.
                </p>}
            />
            <RansacDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    <code>core/ransac</code> does not know the model. The caller passes a function that fits a sample and a
                    function that measures the distance. <code>visual_geometry/line_fitting</code> passes the line of this page,
                    and <code>visual_geometry/epipolar_geometry</code> passes the eight-point algorithm.
                </p>}
                ko={<p>
                    <code>core/ransac</code>은 모델이 무엇인지 알지 못한다. 표본에 모델을 맞추는 함수와 거리를 재는 함수를 호출하는 쪽에서 넘긴다.{" "}
                    <code>visual_geometry/line_fitting</code>은 이 페이지의 직선을, <code>visual_geometry/epipolar_geometry</code>는 eight-point
                    algorithm을 넘긴다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/core/ransac.py", pyRansac),
                    file("python/slam/visual_geometry/line_fitting.py", pyLine),
                ]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/core/ransac.hpp", cppRansac),
                    file("cpp/src/core/ransac.cpp", cppCount),
                    file("cpp/src/visual_geometry/line_fitting.cpp", cppLine),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    M. A. Fischler, R. C. Bolles,{" "}
                    <a href="https://doi.org/10.1145/358669.358692" target="_blank" rel="noopener noreferrer"><em>Random Sample
                    Consensus: A Paradigm for Model Fitting with Applications to Image Analysis and Automated
                    Cartography</em></a>, Communications of the ACM 24(6):381–395, 1981 — the original method.
                </li>
                <li>
                    R. Hartley, A. Zisserman,{" "}
                    <a href="https://doi.org/10.1017/CBO9780511811685" target="_blank" rel="noopener noreferrer"><em>Multiple
                    View Geometry in Computer Vision</em></a>, 2nd ed., Cambridge University Press, 2004 — Ch. 4: thresholds,
                    number of samples and the adaptive stop.
                </li>
                <li>
                    P. H. S. Torr, A. Zisserman,{" "}
                    <a href="https://doi.org/10.1006/cviu.1999.0832" target="_blank" rel="noopener noreferrer"><em>MLESAC: A New
                    Robust Estimator with Application to Estimating Image Geometry</em></a>, Computer Vision and Image
                    Understanding 78(1):138–156, 2000 — cost functions that replace the count.
                </li>
            </ol>
        </>
    )
}

export default RansacPage
