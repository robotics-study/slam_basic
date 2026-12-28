import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import LapsDemo from "../../../components/panels/place_recognition/LapsDemo";
import pyBag from "../../../../../python/slam/core/bag_of_words.py?raw";
import pyFab from "../../../../../python/slam/place_recognition/fab_map.py?raw";
import pyPlaces from "../../../../../python/slam/place_recognition/appearance_based.py?raw";
import cppBag from "../../../../../cpp/src/core/bag_of_words.cpp?raw";
import cppFab from "../../../../../cpp/src/place_recognition/fab_map.cpp?raw";
import cppPlaces from "../../../../../cpp/src/place_recognition/appearance_based.cpp?raw";

const PSEUDOCODE = `function DetectLoop(image t, index, vocabulary):
    D_t = descriptors of image t
    v_t = tfidf(vocabulary.words(D_t)), normalized to sum 1   # 1
    add v_(t-E) to the index                                  # 2
    for each word w of v_t:                                   # 3
        for each entry (j, x) in index[w]:
            s_j = s_j + min(v_t[w], x)
    c_t = argmax_j s_j
    n_t = n_(t-1) + 1 if |c_t - c_(t-1)| <= g else 1          # 4
    if s_(c_t) < s_min or n_t < n_min: return none
    M = matches of D_t with the descriptors of image c_t
    E, inliers = RANSAC(M, essential matrix)                  # 5
    if |inliers| < m_min: return none
    return (t, c_t, relative pose from E)`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const AppearanceBasedPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The error of odometry grows until the robot recognizes a place that it has seen before.
                    Appearance-based place recognition finds such places by comparing images, without using the estimated pose. It
                    therefore works when the pose estimate is wrong by many meters. This page derives the bag-of-words
                    representation and its score, the checks that reject false loop closures, and FAB-MAP, a probabilistic model of
                    the same task.
                </p>}
                ko={<p>
                    odometry의 오차는 로봇이 전에 본 장소를 알아볼 때까지 커진다. appearance-based place recognition은 추정한 pose를 쓰지 않고 영상끼리 비교해 그런 장소를 찾는다.
                    그래서 pose 추정이 수 미터 틀렸을 때도 쓸 수 있다. 이 페이지에서는 bag of words와 그 점수, 틀린 loop closure를 걸러 내는 확인 절차, 같은 문제의 확률 모델인
                    FAB-MAP을 유도한다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    The images <InlineMath math="Z_1, \dots, Z_t"/> arrive in order. For the image <InlineMath math="Z_t"/> the
                    method returns an earlier image <InlineMath math="j \le t - E"/> that shows the same place, or reports that the
                    place is new. The last <InlineMath math="E - 1"/> images are excluded because they always look similar. An
                    accepted pair becomes a loop closure, which is an edge of the pose graph on the page{" "}
                    <PageLink slug="spa"/>.
                </p>}
                ko={<p>
                    영상 <InlineMath math="Z_1, \dots, Z_t"/>가 차례로 들어온다. 영상 <InlineMath math="Z_t"/>에 대해, 같은 장소를 보여 주는 이전 영상{" "}
                    <InlineMath math="j \le t - E"/>를 찾거나 처음 온 장소라고 답한다. 바로 앞의 영상 <InlineMath math="E - 1"/>장은 언제나 비슷해 보이므로 제외한다. 받아들인 쌍은 loop
                    closure가 되며, <PageLink slug="spa"/> 페이지의 pose graph에서 edge 하나가 된다.
                </p>}
            />
            <T
                en={<>
                    <p>
                        The two possible errors have different costs. Consider a chain of <InlineMath math="n"/> odometry steps in
                        one dimension with standard deviation <InlineMath math="\sigma"/> each, and a loop closure with standard
                        deviation <InlineMath math="\sigma_l"/> that is wrong by <InlineMath math="\Delta"/>. The odometry and
                        the loop closure are two independent measurements of the last position, with the variances{" "}
                        <InlineMath math="n\sigma^2"/> and <InlineMath math="\sigma_l^2"/>. Least squares weights them by the
                        inverse variances, so the estimate moves by
                    </p>
                </>}
                ko={<>
                    <p>
                        두 가지 오류의 비용은 서로 다르다. 1차원에서 표준편차가 각각 <InlineMath math="\sigma"/>인 odometry 스텝 <InlineMath math="n"/>개가 이어져 있고, 표준편차가{" "}
                        <InlineMath math="\sigma_l"/>인 loop closure가 <InlineMath math="\Delta"/>만큼 틀렸다고 하자. odometry와 loop closure는 마지막 위치를 서로 독립으로
                        측정한 것이고 variance는 각각 <InlineMath math="n\sigma^2"/>과 <InlineMath math="\sigma_l^2"/>이다. least squares는 두 측정에 variance의 역수를 weight로 주므로 추정한
                        위치는 다음만큼 움직인다.
                    </p>
                </>}
            />
            <BlockMath math="\delta = \Delta\, \frac{n\sigma^2}{n\sigma^2 + \sigma_l^2}"/>
            <Terms items={[
                ["\\delta", t("displacement of the last position by the false loop closure", "틀린 loop closure 때문에 마지막 위치가 움직인 거리")],
                ["\\Delta", t("error of the loop closure", "loop closure의 오차")],
                ["n,\\ \\sigma", t("number of odometry steps and the standard deviation of one step", "odometry 스텝의 수와 한 스텝의 표준편차")],
                ["\\sigma_l", t("standard deviation assigned to the loop closure", "loop closure에 부여한 표준편차")],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> For <InlineMath math="n = 100"/>, <InlineMath math="\sigma = \sigma_l = 0.05"/> m, the
                    standard deviation of the last position without a loop closure is <InlineMath math="\sqrt{100} \cdot 0.05 = 0.5"/>{" "}
                    m. A correct loop closure reduces it to 0.05 m. A false one with <InlineMath math="\Delta = 20"/> m moves the
                    position by 19.8 m. With squared errors as the cost, a correct closure gains 0.25 m² and a false one loses 392
                    m². Accepting is worthwhile only if the pair is correct with a probability above 392 / 392.25 = 0.9994. A missed
                    loop closure can often be made up by the next image. A detector is therefore set to very high precision, and the
                    recall at that precision measures its quality. The page <PageLink slug="robust_backend"/> describes how an
                    optimizer can tolerate the false closures that remain.
                </p>}
                ko={<p>
                    <strong>예제.</strong> <InlineMath math="n = 100"/>, <InlineMath math="\sigma = \sigma_l = 0.05"/> m이면 loop closure가 없을 때 마지막 위치의 표준편차는{" "}
                    <InlineMath math="\sqrt{100} \cdot 0.05 = 0.5"/> m다. 옳은 loop closure가 있으면 0.05 m로 줄어든다. <InlineMath math="\Delta = 20"/> m인 틀린 loop
                    closure는 위치를 19.8 m 옮긴다. 비용을 오차의 제곱으로 보면 옳은 loop closure의 이득은 0.25 m², 틀린 것의 손실은 392 m²이다. 따라서 옳을 확률이 392 / 392.25 =
                    0.9994보다 높을 때만 받아들이는 편이 낫다. 놓친 loop closure는 다음 영상에서 다시 찾을 수 있는 경우가 많다. 그래서 detector는 precision이 매우 높도록 설정하고,
                    그 precision에서의 recall로 성능을 비교한다. 그래도 남는 틀린 loop closure를 견디는 최적화는 <PageLink slug="robust_backend"/> 페이지에서 다룬다.
                </p>}
            />

            <h2>{t("Visual Words", "Visual word")}</h2>
            <T
                en={<p>
                    Matching the descriptors of <InlineMath math="Z_t"/> with those of every stored image, as on the page{" "}
                    <PageLink slug="feature_matching"/>, takes too long for a large map. Sivic and Zisserman (2003) therefore
                    quantize the descriptors. A <strong>vocabulary</strong> is a partition of the descriptor space into{" "}
                    <InlineMath math="K"/> cells, learned from training images, and the number of the cell is the{" "}
                    <strong>visual word</strong> of a descriptor. An image is then described by how often each word occurs, without
                    the positions of the features. This is its <strong>bag of words</strong>.
                </p>}
                ko={<p>
                    <PageLink slug="feature_matching"/> 페이지의 방법으로 <InlineMath math="Z_t"/>의 descriptor를 저장된 모든 영상과 비교하면 지도가 클 때 너무 오래 걸린다. 그래서 Sivic과
                    Zisserman(2003)은 descriptor를 quantization한다. <strong>vocabulary</strong>는 학습 영상을 써서 descriptor 공간을 <InlineMath math="K"/>개의 cell로 나눈 것이고, cell의
                    번호가 descriptor의 <strong>visual word</strong>다. 영상은 feature의 위치를 빼고 word마다 나온 횟수로만 나타낸다. 이것이 영상의 <strong>bag of words</strong>다.
                </p>}
            />
            <T
                en={<p>
                    A vocabulary tree (Nistér and Stewénius 2006) finds the word quickly. The training descriptors are divided into{" "}
                    <InlineMath math="B"/> clusters, each cluster is divided again, and this is repeated for{" "}
                    <InlineMath math="L"/> levels. The leaves are the words. A descriptor descends from the root and moves to the
                    nearest of the <InlineMath math="B"/> centers at each level:
                </p>}
                ko={<p>
                    vocabulary tree(Nistér와 Stewénius 2006)를 쓰면 word를 빨리 찾는다. 학습 descriptor를 <InlineMath math="B"/>개의 cluster로 나누고 각 cluster를 다시 나누는 일을{" "}
                    <InlineMath math="L"/>단계까지 되풀이한다. leaf가 word다. descriptor는 root에서 출발해 단계마다 <InlineMath math="B"/>개의 center 가운데 가장 가까운 것으로 내려간다.
                </p>}
            />
            <BlockMath math="K = B^L, \qquad \text{cost of one descriptor} = B L \ \text{distances instead of}\ B^L"/>
            <Terms items={[
                ["K", <T en={<>number of words, at most <InlineMath math="B^L"/></>} ko={<>word의 수. 많아야 <InlineMath math="B^L"/>개다</>}/>],
                ["B", t("branching factor of the tree", "tree의 branching factor")],
                ["L", t("number of levels", "단계의 수")],
            ]}/>
            <T
                en={<p>
                    For <InlineMath math="B = 10"/> and <InlineMath math="L = 6"/> these are 60 distances for a million words. The
                    descent is greedy, so the word is not always the nearest leaf. For binary descriptors the clusters are computed
                    by k-medians (Gálvez-López and Tardós 2012). The bit string that minimizes the sum of Hamming distances to a
                    cluster is found for each bit separately, and the best value of a bit is the majority of the cluster. The first
                    centers are drawn by k-means++ (Arthur and Vassilvitskii 2007), which chooses each further center with a probability proportional to its squared
                    distance from the centers so far.
                </p>}
                ko={<p>
                    <InlineMath math="B = 10"/>, <InlineMath math="L = 6"/>이면 word가 백만 개일 때 거리를 60번만 계산한다. 단계마다 가장 가까운 쪽으로만 내려가므로 결과가 언제나 가장 가까운
                    leaf인 것은 아니다. binary descriptor의 cluster는 k-medians로 구한다(Gálvez-López와 Tardós 2012). cluster까지의 Hamming distance의 합을 최소화하는 비트열은 비트마다
                    따로 구할 수 있고, 각 비트의 최적값은 cluster 안에서 다수인 값이다. 처음 center는 k-means++(Arthur와 Vassilvitskii 2007)로 뽑는다. 다음 center를 뽑을 확률은 지금까지의 center에서 떨어진
                    거리의 제곱에 비례한다.
                </p>}
            />

            <h2>{t("The tf-idf Score", "tf-idf 점수")}</h2>
            <T
                en={<p>
                    A word that occurs in every image does not help to tell places apart. The term frequency is therefore multiplied
                    by the inverse document frequency, and the vector is divided by its sum:
                </p>}
                ko={<p>
                    모든 영상에 나오는 word는 장소를 구별하는 데 도움이 되지 않는다. 그래서 term frequency에 inverse document frequency를 곱하고, vector를 그 합으로 나눈다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \tilde v_i &= n_i \ln\frac{N}{N_i}, \qquad v_i = \frac{\tilde v_i}{\sum_k \tilde v_k} \\ s(v, w) &= 1 - \tfrac12 \sum_i \lvert v_i - w_i \rvert = \sum_i \min(v_i, w_i) \end{aligned}"/>
            <Terms items={[
                ["n_i", t("number of features of the image with word i", "영상에서 word가 i인 feature의 수")],
                ["N", t("number of training images", "학습 영상의 수")],
                ["N_i", t("number of training images that contain word i", "word i가 있는 학습 영상의 수")],
                ["v,\\ w", t("bag-of-words vectors of two images, with sum 1", "두 영상의 bag-of-words vector. 합은 1이다")],
                ["s(v, w)", t("similarity, between 0 and 1", "similarity. 0과 1 사이의 값이다")],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> Of 100 training images, 10 contain word 1, 50 contain word 2 and all contain word 3.
                    The weights are <InlineMath math="\ln 10 = 2.303"/>, <InlineMath math="\ln 2 = 0.693"/> and 0. An image with the
                    counts (1, 2, 5) has the vector (0.624, 0.376, 0), and an image with the counts (1, 1, 0) has (0.769, 0.231, 0).
                    Their similarity is 0.624 + 0.231 = 0.855.
                </p>}
                ko={<p>
                    <strong>예제.</strong> 학습 영상 100장 가운데 word 1은 10장에, word 2는 50장에, word 3은 모든 영상에 있다. weight는 차례로{" "}
                    <InlineMath math="\ln 10 = 2.303"/>, <InlineMath math="\ln 2 = 0.693"/>, 0이다. word가 (1, 2, 5)번 나온 영상의 vector는 (0.624, 0.376, 0)이고 (1, 1, 0)번 나온 영상의
                    vector는 (0.769, 0.231, 0)이다. 두 영상의 similarity는 0.624 + 0.231 = 0.855다.
                </p>}
            />
            <Proof title={t("The two forms of the score, and the meaning of the logarithm", "점수의 두 식과 log의 의미")}>
                <T
                    en={<>
                        <p>
                            For nonnegative numbers <InlineMath math="|a - b| = a + b - 2\min(a, b)"/>. Summing over all words, with{" "}
                            <InlineMath math="\sum v_i = \sum w_i = 1"/>, gives{" "}
                            <InlineMath math="\sum |v_i - w_i| = 2 - 2 \sum \min(v_i, w_i)"/>, which is the stated identity. Words
                            that are missing in one of the images contribute nothing to the second form.
                        </p>
                        <p>
                            The logarithm is a log-likelihood ratio. Suppose that a word of the stored image is seen again at the
                            same place with a probability <InlineMath math="p_d"/> that is equal for all words, and at another place
                            with its frequency <InlineMath math="N_i / N"/>. If words are independent, a common word{" "}
                            <InlineMath math="i"/> adds <InlineMath math="\ln p_d - \ln (N_i/N)"/> to the logarithm of the ratio
                            between &quot;same place&quot; and &quot;another place&quot;. The second term is the inverse document
                            frequency. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            음이 아닌 두 수에 대해 <InlineMath math="|a - b| = a + b - 2\min(a, b)"/>다. <InlineMath math="\sum v_i = \sum w_i = 1"/>이므로 모든 word에 대해 더하면{" "}
                            <InlineMath math="\sum |v_i - w_i| = 2 - 2 \sum \min(v_i, w_i)"/>이고, 여기서 두 식이 같음을 알 수 있다. 어느 한 영상에 없는 word는 둘째 식에 더하는 값이 없다.
                        </p>
                        <p>
                            log는 log-likelihood ratio에서 나온다. 저장한 영상의 word가 같은 장소에서 다시 보일 확률이 모든 word에서 <InlineMath math="p_d"/>로 같고, 다른 장소에서
                            보일 확률은 그 빈도 <InlineMath math="N_i / N"/>이라고 하자. word끼리 독립이면 두 영상에 함께 있는 word <InlineMath math="i"/>는 &quot;같은 장소&quot;와
                            &quot;다른 장소&quot;의 likelihood 비의 log에 <InlineMath math="\ln p_d - \ln (N_i/N)"/>을 더한다. 둘째 항이 inverse document frequency다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("The Inverted Index", "Inverted index")}</h2>
            <T
                en={<p>
                    The second form of the score leads to an efficient search. The index stores for each word the list of images that
                    contain it, together with the weight in that image. A query reads only the lists of its own words and adds{" "}
                    <InlineMath math="\min(v_i, w_i)"/> to the score of each image in them. The result is the exact score of every
                    stored image, and images without a common word are never read. The gain depends on the size of the vocabulary. In
                    the simulation below, with 216 words and 52 different words per image, a query still reads 34% of all entries. With{" "}
                    a million words the lists are short.
                </p>}
                ko={<p>
                    둘째 식을 쓰면 빨리 검색할 수 있다. index에는 word마다 그 word가 있는 영상과 거기서의 weight를 저장한다. query는 자기가 가진 word의 목록만 읽으며, 목록에 있는 영상의 점수에{" "}
                    <InlineMath math="\min(v_i, w_i)"/>를 더한다. 그러면 저장한 모든 영상의 점수가 정확하게 나오고, 공통된 word가 없는 영상은 읽지 않는다. 이득은 vocabulary의 크기에 달려
                    있다. 아래 시뮬레이션에서는 word가 216개이고 영상마다 서로 다른 word가 52개여서 query 하나가 전체 항목의 34%를 읽는다. word가 백만 개이면 목록이 짧다.
                </p>}
            />

            <h2>{t("Temporal and Geometric Verification", "시간과 기하에 의한 확인")}</h2>
            <T
                en={<>
                    <p>
                        The score ignores the order of the images and the positions of the features. Two checks use this information
                        (Gálvez-López and Tardós 2012).
                    </p>
                    <ul>
                        <li><strong>Temporal consistency.</strong> A robot that drives through a known place sees it in several
                            images. The best images <InlineMath math="c_t"/> of consecutive queries must then be neighbors. The check
                            counts how long <InlineMath math="|c_t - c_{t-1}| \le g"/> has held and requires at least{" "}
                            <InlineMath math="n_{\min}"/> queries. It loses the first <InlineMath math="n_{\min} - 1"/> images of each
                            revisit.</li>
                        <li><strong>Geometric verification.</strong> Two images of the same rigid scene are related by one essential
                            matrix. The descriptors of the two images are matched, and RANSAC looks for a relative pose. The pair is
                            accepted if at least <InlineMath math="m_{\min}"/> matches agree with it. The derivation is on the page{" "}
                            <PageLink slug="epipolar_geometry"/>. The relative pose becomes the measurement of the loop closure, except
                            for the length of its translation.</li>
                    </ul>
                    <p>
                        Gálvez-López and Tardós also divide the score by the similarity of <InlineMath math="Z_t"/> to the image just
                        before it, which should correct for images with few features. In the simulation below this normalization lowers
                        the recall. In the corners of the corridor the view changes quickly, the previous image has little in common
                        with the current one, and dividing by the small similarity raises the score of false candidates.
                    </p>
                </>}
                ko={<>
                    <p>
                        점수에는 영상의 순서와 feature의 위치가 들어 있지 않다. 다음 두 확인 절차가 이 정보를 쓴다(Gálvez-López와 Tardós 2012).
                    </p>
                    <ul>
                        <li><strong>Temporal consistency.</strong> 로봇이 아는 장소를 지나가면 여러 영상에 걸쳐 그 장소가 보인다. 그러면 이어진 query의 가장 비슷한 영상{" "}
                            <InlineMath math="c_t"/>도 서로 이웃해야 한다. <InlineMath math="|c_t - c_{t-1}| \le g"/>가 이어진 횟수를 세고 <InlineMath math="n_{\min}"/> 이상을 요구한다. 장소를
                            다시 찾을 때마다 처음 <InlineMath math="n_{\min} - 1"/>장은 놓친다.</li>
                        <li><strong>Geometric verification.</strong> 움직이지 않는 같은 장면을 본 두 영상 사이에는 essential matrix 하나가 성립한다. 두 영상의 descriptor를 match하고
                            RANSAC으로 relative pose를 찾는다. 여기에 맞는 match가 <InlineMath math="m_{\min}"/>개 이상이면 받아들인다. 유도는{" "}
                            <PageLink slug="epipolar_geometry"/> 페이지에 있다. 이 relative pose가 loop closure의 측정값이 된다. 다만 translation의 길이는 알 수 없다.</li>
                    </ul>
                    <p>
                        Gálvez-López와 Tardós는 점수를 <InlineMath math="Z_t"/>와 바로 앞 영상 사이의 similarity로 나누기도 한다. feature가 적은 영상의 점수를 보정하려는 것이다. 아래
                        시뮬레이션에서는 이 normalization이 recall을 낮춘다. 복도의 모퉁이에서는 시야가 빨리 바뀌어 바로 앞 영상과 겹치는 부분이 적고, 작은 similarity로 나누면 틀린
                        후보의 점수가 커지기 때문이다.
                    </p>
                </>}
            />

            <h2>{t("FAB-MAP", "FAB-MAP")}</h2>
            <T
                en={<p>
                    A similarity is not a probability, and its threshold depends on the environment. FAB-MAP (Cummins and Newman
                    2008) computes the probability that an image comes from each place of the map or from a new place. An observation
                    is the binary vector <InlineMath math="Z = (z_1, \dots, z_K)"/>, where <InlineMath math="z_q = 1"/> if word{" "}
                    <InlineMath math="q"/> occurs in the image. Bayes&apos; rule gives
                </p>}
                ko={<p>
                    similarity는 확률이 아니며 적당한 threshold가 환경에 따라 달라진다. FAB-MAP(Cummins와 Newman 2008)은 영상이 지도의 각 장소에서 나왔을 확률과 새로운 장소에서 나왔을
                    확률을 계산한다. 관측은 binary vector <InlineMath math="Z = (z_1, \dots, z_K)"/>이며, 영상에 word <InlineMath math="q"/>가 있으면{" "}
                    <InlineMath math="z_q = 1"/>이다. Bayes&apos; rule에서 다음 식이 나온다.
                </p>}
            />
            <BlockMath math="p(L_j \mid Z) = \frac{p(Z \mid L_j)\, p(L_j)}{\sum_i p(Z \mid L_i)\, p(L_i) + p(Z \mid \bar L)\, p(\bar L)}, \qquad p(Z \mid \bar L) \approx \frac{1}{N} \sum_{m=1}^{N} p(Z \mid L^{(m)})"/>
            <Terms items={[
                ["L_j", t("the image comes from place j of the map", "영상이 지도의 장소 j에서 나왔다")],
                ["\\bar L", t("the image comes from a place that is not in the map", "영상이 지도에 없는 장소에서 나왔다")],
                ["L^{(m)}", t("place described by training image m, a sample of an unknown place", "학습 영상 m으로 나타낸 장소. 모르는 장소의 표본이다")],
                ["p(\\bar L)", t("prior of a new place, 0.9 here. The rest is divided equally among the places of the map", "새 장소의 prior. 여기서는 0.9다. 나머지는 지도의 장소에 똑같이 나눈다")],
            ]}/>
            <T
                en={<p>
                    Without the term for a new place, the posterior would sum to 1 over the map, and some known place would always
                    receive a high probability.
                </p>}
                ko={<p>새 장소의 항이 없으면 지도에 있는 장소들의 posterior를 더한 값이 1이 되어, 처음 온 장소에서도 아는 장소 가운데 하나의 확률이 높게 나온다.</p>}
            />
            <h3>{t("Dependent Words", "서로 의존하는 word")}</h3>
            <T
                en={<p>
                    Words on the same object appear together. Treating them as independent counts the same evidence several times.
                    The full joint distribution of <InlineMath math="K"/> words has <InlineMath math="2^K - 1"/> parameters. Chow and
                    Liu (1968) approximate it by a tree in which each word depends on one other word:
                </p>}
                ko={<p>
                    같은 물체에 있는 word는 함께 나타난다. 이를 독립으로 보면 같은 증거를 여러 번 세게 된다. word <InlineMath math="K"/>개의 joint distribution에는 parameter가{" "}
                    <InlineMath math="2^K - 1"/>개 필요하다. Chow와 Liu(1968)는 word마다 다른 word 하나에만 의존하는 tree로 이를 근사한다.
                </p>}
            />
            <BlockMath math="\begin{aligned} p(Z) &\approx p_T(Z) = p(z_r) \prod_{q \ne r} p(z_q \mid z_{\pi(q)}) \\ I(z_a; z_b) &= \sum_{z_a, z_b} p(z_a, z_b) \ln \frac{p(z_a, z_b)}{p(z_a)\, p(z_b)} \end{aligned}"/>
            <Terms items={[
                ["T", t("tree over the words with root r", "word를 잇는 tree. root는 r이다")],
                ["\\pi(q)", t("parent of word q in the tree", "tree에서 word q의 parent")],
                ["I(z_a; z_b)", t("mutual information of two words, estimated from the training images", "두 word의 mutual information. 학습 영상에서 추정한다")],
            ]}/>
            <Proof title={t("The best tree is the maximum spanning tree of the mutual information", "최적의 tree는 mutual information의 maximum spanning tree다")}>
                <T
                    en={<p>
                        The approximation is measured by the Kullback-Leibler divergence{" "}
                        <InlineMath math="D(p \,\|\, p_T) = -H(Z) - \mathbb E[\ln p_T(Z)]"/>, where the expectation is under{" "}
                        <InlineMath math="p"/> and <InlineMath math="H"/> is the entropy. For a fixed tree the divergence is smallest
                        when the conditionals of <InlineMath math="p_T"/> are those of <InlineMath math="p"/>. Then{" "}
                        <InlineMath math="\mathbb E[\ln p(z_q \mid z_{\pi(q)})] = I(z_q; z_{\pi(q)}) - H(z_q)"/>, and therefore{" "}
                        <InlineMath math="D = -H(Z) + \sum_q H(z_q) - \sum_{q \ne r} I(z_q; z_{\pi(q)})"/>. Only the last sum depends
                        on the tree. The divergence is minimal when the sum of the mutual information over the edges is maximal. Since
                        the mutual information is symmetric, the choice of the root does not matter, and any algorithm for spanning
                        trees finds the optimum. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        근사의 오차는 Kullback-Leibler divergence <InlineMath math="D(p \,\|\, p_T) = -H(Z) - \mathbb E[\ln p_T(Z)]"/>로 잰다. 기댓값은{" "}
                        <InlineMath math="p"/>에 대한 것이고 <InlineMath math="H"/>는 entropy다. tree를 고정하면 <InlineMath math="p_T"/>의 조건부 확률이 <InlineMath math="p"/>의 것과
                        같을 때 divergence가 가장 작다. 이때 <InlineMath math="\mathbb E[\ln p(z_q \mid z_{\pi(q)})] = I(z_q; z_{\pi(q)}) - H(z_q)"/>이므로{" "}
                        <InlineMath math="D = -H(Z) + \sum_q H(z_q) - \sum_{q \ne r} I(z_q; z_{\pi(q)})"/>이다. tree에 의존하는 것은 마지막 합뿐이다. 따라서 edge의 mutual
                        information의 합이 최대일 때 divergence가 최소다. mutual information은 대칭이므로 root를 어디로 잡아도 되고, spanning tree 알고리즘으로 최적의 tree를 구할 수
                        있다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <h3>{t("The Model of a Place", "장소의 모델")}</h3>
            <T
                en={<p>
                    A detector can miss a word that exists at a place and can report one that does not. FAB-MAP separates the
                    existence <InlineMath math="e_q"/> of a word at a place from its detection <InlineMath math="z_q"/>. The
                    likelihood sums over the existence:
                </p>}
                ko={<p>
                    detector는 장소에 있는 word를 놓치기도 하고 없는 word를 보고하기도 한다. 그래서 FAB-MAP은 word가 장소에 실제로 있는지를 나타내는 <InlineMath math="e_q"/>와 영상에서
                    검출되었는지를 나타내는 <InlineMath math="z_q"/>를 구분한다. likelihood는 <InlineMath math="e_q"/>에 대해 더한 것이다.
                </p>}
            />
            <BlockMath math="\begin{aligned} p(Z \mid L_j) &\approx p(z_r \mid L_j) \prod_{q \ne r} p(z_q \mid z_{\pi(q)}, L_j) \\ p(z_q \mid z_{\pi(q)}, L_j) &= \sum_{e \in \{0, 1\}} p(z_q \mid e_q = e, z_{\pi(q)})\; p(e_q = e \mid L_j) \\ p(z_q \mid e_q, z_{\pi(q)}) &\propto \frac{p(z_q \mid e_q)\, p(z_q \mid z_{\pi(q)})}{p(z_q)} \end{aligned}"/>
            <Terms items={[
                ["e_q", t("new term: 1 if word q exists at the place", "새로 추가된 항. 장소에 word q가 있으면 1이다")],
                ["p(z_q \\mid e_q)", t("detector model: 0.8 for an existing word and 0.07 for a missing one", "detector의 모델. word가 있을 때 0.8, 없을 때 0.07이다")],
                ["p(e_q \\mid L_j)", t("belief that the word exists at place j, from the image taken there by Bayes' rule", "장소 j에 word가 있을 확률. 그곳에서 찍은 영상에서 Bayes' rule로 구한다")],
            ]}/>
            <T
                en={<>
                    <p>
                        The last line assumes that <InlineMath math="e_q"/> and <InlineMath math="z_{\pi(q)}"/> are independent given{" "}
                        <InlineMath math="z_q"/>, and it is normalized over <InlineMath math="z_q \in \{0, 1\}"/>.
                    </p>
                    <p>
                        <strong>Example.</strong> Two words each occur in 10% of the images. Both were seen at place{" "}
                        <InlineMath math="j"/>, and both are seen now. With the detector above, the first word has the likelihood 0.31
                        at the place against 0.10 in general, a ratio of 3.1. If the words were independent, both together would give{" "}
                        <InlineMath math="3.1^2 = 9.6"/>. Suppose instead that the second word occurs in 90% of the images that
                        contain the first one. Its likelihood is then 0.904 at the place against 0.90 in general, a ratio of 1.005.
                        Together they give 3.1, because the second word adds almost no information.
                    </p>
                </>}
                ko={<>
                    <p>
                        마지막 식은 <InlineMath math="z_q"/>가 주어졌을 때 <InlineMath math="e_q"/>와 <InlineMath math="z_{\pi(q)}"/>가 독립이라고 가정한 것이며,{" "}
                        <InlineMath math="z_q \in \{0, 1\}"/>에 대해 합이 1이 되도록 normalization한다.
                    </p>
                    <p>
                        <strong>예제.</strong> 두 word가 각각 영상의 10%에 나온다. 장소 <InlineMath math="j"/>에서 둘 다 보였고 지금도 둘 다 보인다. 위의 detector를 쓰면 첫째 word의
                        likelihood는 이 장소에서 0.31, 일반적으로는 0.10이므로 비가 3.1이다. 두 word가 독립이라면 둘을 합한 비는 <InlineMath math="3.1^2 = 9.6"/>이다. 이번에는 첫째 word가 있는
                        영상의 90%에 둘째 word도 있다고 하자. 그러면 둘째 word의 likelihood는 이 장소에서 0.904, 일반적으로 0.90이고 비는 1.005다. 둘을 합하면 3.1이다. 둘째 word가 더해
                        주는 정보가 거의 없기 때문이다.
                    </p>
                </>}
            />

            <h2>{t("Perceptual Aliasing", "Perceptual aliasing")}</h2>
            <T
                en={<p>
                    Different places can look alike. Corridors with identical doors and rows of equal shelves are common examples,
                    and the effect is called perceptual aliasing. Its strength decides how much the methods above can achieve. The
                    table measures it in a simulation. A robot drives two laps, 90 images at 1 m spacing, in a square corridor whose
                    walls carry objects of eight points. A given share of the objects is drawn from six types that repeat, and the
                    others are unique. The second lap is shifted by 0.3 m. The entries are the largest recall with a precision of
                    100%, averaged over three buildings. A pair counts as the same place within 4 m and with a similar heading.
                </p>}
                ko={<p>
                    서로 다른 장소가 비슷하게 보일 수 있다. 똑같은 문이 늘어선 복도나 같은 선반이 이어진 창고가 흔한 예이며, 이를 perceptual aliasing이라고 한다. 위의 방법들이 얼마나 잘
                    동작하는지는 이 정도에 달려 있다. 표는 시뮬레이션에서 측정한 값이다. 로봇이 정사각형 복도를 두 바퀴 돌며 1 m 간격으로 영상 90장을 찍는다. 벽에는 점 여덟 개로 이루어진
                    물체들이 있고, 그 가운데 정해진 비율은 되풀이되는 여섯 종류에서 뽑고 나머지는 하나뿐이다. 둘째 바퀴의 경로는 0.3 m 벗어난다. 값은 precision이 100%인 가장 큰 recall을 건물
                    세 채에서 평균한 것이다. 4 m 안에 있고 heading이 비슷하면 같은 장소로 센다.
                </p>}
            />
            <T
                en={<>
                    <table>
                        <thead><tr><th>repeated objects</th><th>score only</th><th>3 consecutive images</th><th>12 inliers</th><th>FAB-MAP</th></tr></thead>
                        <tbody>
                        <tr><td>0%</td><td>0.99</td><td>0.93</td><td>1.00</td><td>0.99</td></tr>
                        <tr><td>30%</td><td>0.97</td><td>0.90</td><td>0.99</td><td>0.93</td></tr>
                        <tr><td>60%</td><td>0.58</td><td>0.61</td><td>0.75</td><td>0.50</td></tr>
                        <tr><td>90%</td><td>0.12</td><td>0.16</td><td>0.18</td><td>0.06</td></tr>
                        <tr><td>30%, two identical sides</td><td>0.00</td><td>0.00</td><td>0.00</td><td>0.00</td></tr>
                        </tbody>
                    </table>
                    <p>
                        Geometric verification helps most. If all candidates are accepted regardless of the score, it raises the
                        precision at 60% repeated objects from 0.49 to 0.88 with almost the same recall. The temporal check costs
                        recall when the score alone is sufficient.
                    </p>
                    <p>
                        In the last row the third side of the corridor carries the same objects as the first. The images of the two
                        sides then differ only by noise, their geometry agrees, and the sequence of matches is consistent. Half of the
                        candidates that pass the geometric check are false. FAB-MAP reports 34 of its candidates with a probability
                        above 0.99, and 12 of them are false. No method that uses only the images can decide this case. The
                        estimated pose or a longer path is needed.
                    </p>
                    <p>
                        The simulation has 156 training images and about 215 words. The tree over the words changes the FAB-MAP
                        results only slightly compared with independent words, by at most 0.05 in the first three rows, and it is
                        worse in the fourth (0.06 against 0.15). These numbers do not show the advantage that Cummins and Newman
                        report for large outdoor data sets.
                    </p>
                </>}
                ko={<>
                    <table>
                        <thead><tr><th>되풀이되는 물체</th><th>점수만</th><th>연속 영상 3장</th><th>inlier 12개</th><th>FAB-MAP</th></tr></thead>
                        <tbody>
                        <tr><td>0%</td><td>0.99</td><td>0.93</td><td>1.00</td><td>0.99</td></tr>
                        <tr><td>30%</td><td>0.97</td><td>0.90</td><td>0.99</td><td>0.93</td></tr>
                        <tr><td>60%</td><td>0.58</td><td>0.61</td><td>0.75</td><td>0.50</td></tr>
                        <tr><td>90%</td><td>0.12</td><td>0.16</td><td>0.18</td><td>0.06</td></tr>
                        <tr><td>30%, 똑같은 두 변</td><td>0.00</td><td>0.00</td><td>0.00</td><td>0.00</td></tr>
                        </tbody>
                    </table>
                    <p>
                        geometric verification의 효과가 가장 크다. 점수와 관계없이 모든 후보를 받아들일 때, 되풀이되는 물체가 60%이면 이 절차가 recall을 거의 그대로 두고 precision을
                        0.49에서 0.88로 높인다. temporal consistency는 점수만으로 충분할 때 recall을 낮춘다.
                    </p>
                    <p>
                        마지막 행에서는 복도의 셋째 변에 첫째 변과 같은 물체가 있다. 그러면 두 변의 영상은 noise만 다르고, 기하도 일치하며, 후보도 차례로 이어진다. geometric verification을
                        통과한 후보의 절반이 틀린다. FAB-MAP은 후보 34개에 0.99보다 높은 확률을 주는데 그 가운데 12개가 틀린다. 영상만 쓰는 방법으로는 이 경우를 가려낼 수 없다. 추정한
                        pose나 더 긴 경로가 필요하다.
                    </p>
                    <p>
                        이 시뮬레이션의 학습 영상은 156장이고 word는 215개쯤이다. word를 잇는 tree를 쓴 결과는 word를 독립으로 본 결과와 큰 차이가 없다. 처음 세 행에서는 차이가 0.05를 넘지
                        않고 넷째 행에서는 오히려 낮다(0.06과 0.15). Cummins와 Newman이 넓은 실외 데이터에서 보고한 이점은 이 수치에 나타나지 않는다.
                    </p>
                </>}
            />

            <h2>{t("Learned Global Descriptors", "학습한 global descriptor")}</h2>
            <T
                en={<p>
                    A neural network can map an image directly to one vector, and places are then compared by the distance between
                    two vectors. NetVLAD (Arandjelović et al. 2016) replaces the assignment to a word by a differentiable soft
                    assignment and trains the network with images of the same place at different times. MixVPR (Ali-bey et al. 2023)
                    aggregates the feature maps with a small multilayer perceptron, and AnyLoc (Keetha et al. 2024) uses features of
                    a foundation model without training for place recognition. The surveys by Lowry et al. (2016) and by Masone and
                    Caputo (2021) compare the approaches. The gain is largest under changes of light, season and viewpoint, which
                    the simulation here does not contain. The checks of this page remain necessary, because identical places also
                    receive the same learned descriptor. The repository implements none of these networks.
                </p>}
                ko={<p>
                    신경망으로 영상을 vector 하나로 바꾸고 두 vector의 거리로 장소를 비교할 수도 있다. NetVLAD(Arandjelović et al. 2016)는 word 할당을 미분할 수 있는 soft assignment로
                    바꾸고, 같은 장소를 다른 시간에 찍은 영상으로 신경망을 학습한다. MixVPR(Ali-bey et al. 2023)은 feature map을 작은 multilayer perceptron으로 모으고, AnyLoc(Keetha et al.
                    2024)은 place recognition용으로 따로 학습하지 않은 foundation model의 feature를 쓴다. 여러 방법의 비교는 Lowry et al.(2016)과 Masone과 Caputo(2021)의 survey에 있다.
                    이득은 조명, 계절, 시점이 바뀔 때 가장 크지만 여기의 시뮬레이션에는 이런 변화가 없다. 똑같이 생긴 장소는 학습한 descriptor도 같으므로 이 페이지의 확인 절차는 여전히
                    필요하다. 이 저장소에는 이런 신경망이 구현되어 있지 않다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li>Conversion to words costs <InlineMath math="O(F B L)"/> Hamming distances for <InlineMath math="F"/>{" "}
                        features. A query costs the total length of the lists of its words, which grows linearly with the number of
                        images.</li>
                    <li>FAB-MAP evaluates all <InlineMath math="K"/> words for all places, <InlineMath math="O(K t)"/> per image,
                        because a missing word is evidence as well. FAB-MAP 2.0 (Cummins and Newman 2011) uses an inverted index and
                        handles paths of 1000 km. The tree is computed once, from <InlineMath math="O(K^2)"/> pairs.</li>
                    <li>Neighboring images show the same surroundings and share the posterior. The code therefore reports the sum
                        over the best image and the three images on each side.</li>
                    <li>The likelihood is a product of <InlineMath math="K"/> factors and is computed as a sum of logarithms. Counts
                        of zero would give probabilities of 0 or 1, so one success and one failure are added to every count.</li>
                </ul>}
                ko={<ul>
                    <li>feature가 <InlineMath math="F"/>개이면 word로 바꾸는 데 Hamming distance를 <InlineMath math="O(F B L)"/>번 계산한다. query의 비용은 그 word들의 목록 길이를 모두 더한
                        것이며 영상의 수에 비례해 커진다.</li>
                    <li>FAB-MAP은 보이지 않는 word도 증거로 쓰므로 모든 장소에서 word <InlineMath math="K"/>개를 모두 계산한다. 비용은 영상마다 <InlineMath math="O(K t)"/>다. FAB-MAP
                        2.0(Cummins와 Newman 2011)은 inverted index를 써서 1000 km의 경로를 다룬다. tree는 <InlineMath math="O(K^2)"/>개의 쌍에서 한 번만 계산한다.</li>
                    <li>이웃한 영상은 같은 곳을 보여 주므로 posterior를 나누어 갖는다. 그래서 코드는 가장 그럴듯한 영상과 그 앞뒤 세 장의 확률을 더해 보고한다.</li>
                    <li>likelihood는 <InlineMath math="K"/>개의 곱이므로 log의 합으로 계산한다. 횟수가 0이면 확률이 0이나 1이 되므로 모든 횟수에 성공과 실패를 하나씩 더한다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>The vocabulary and the inverse document frequencies are learned before the drive, here in three other
                        buildings.</li>
                    <li>An image enters the index only when it is <InlineMath math="E"/> images old, with{" "}
                        <InlineMath math="E = 15"/> here.</li>
                    <li>The loop computes the exact score of every stored image.</li>
                    <li>The length of the sequence of neighboring candidates, with <InlineMath math="g = 3"/>.</li>
                    <li>The threshold of RANSAC is 2 pixels. Only candidates that pass the cheaper tests reach this step.</li>
                </ol>}
                ko={<ol>
                    <li>vocabulary와 inverse document frequency는 주행 전에 학습한다. 여기서는 다른 건물 세 채에서 학습한다.</li>
                    <li>영상은 <InlineMath math="E"/>장 전의 것이 된 뒤에 index에 넣는다. 여기서는 <InlineMath math="E = 15"/>다.</li>
                    <li>이 loop를 마치면 저장한 모든 영상의 정확한 점수가 나온다.</li>
                    <li>이웃한 후보가 이어진 길이다. <InlineMath math="g = 3"/>을 쓴다.</li>
                    <li>RANSAC의 threshold는 2픽셀이다. 비용이 적은 검사를 통과한 후보만 이 단계로 온다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The robot of the table drives its two laps. Lines connect an image, drawn above the path, with the earlier image
                    that was accepted. The matrix shows the similarity of all pairs, one row per image, and the second lap appears
                    as a line parallel to the diagonal. Press a row to move the robot there. Raise the share of repeated objects,
                    then add the two checks, and compare the solid curve with the dashed one. With two identical sides the false
                    closures pass every check.
                </p>}
                ko={<p>
                    표를 만들 때 쓴 로봇이 두 바퀴를 돈다. 선은 경로 위로 띄워 그린 영상과, 받아들인 이전 영상을 잇는다. 행렬은 모든 영상 쌍의 similarity이며 한 행이 영상 한 장이다. 둘째 바퀴는
                    대각선과 나란한 선으로 나타난다. 행을 누르면 로봇이 그 위치로 간다. 되풀이되는 물체의 비율을 높이고 두 확인 절차를 더하면서 실선과 점선을 비교해 보자. 두 변이 똑같으면 틀린
                    loop closure가 모든 확인 절차를 통과한다.
                </p>}
            />
            <LapsDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The descriptors are synthetic. Every point of a wall has one of 150 random bit strings in which 8% of the bits
                    are changed, and each observation changes another 5%. Pixels, visibility and occlusion come from the camera
                    model of the simulator, with a detection probability of 0.8 and eight false features per image on average.
                    Changes of light, blur and moving objects are not simulated. The bag of words is in <code>core</code>, because
                    other pages can use it, and the geometric check calls the module of the page{" "}
                    <PageLink slug="epipolar_geometry"/>.
                </p>}
                ko={<p>
                    descriptor는 합성한 것이다. 벽의 점마다 무작위 비트열 150개 가운데 하나를 고르고 비트의 8%를 바꾸며, 관측할 때마다 다시 5%가 바뀐다. 픽셀, 시야, 가림은 시뮬레이터의 카메라
                    모델에서 나온다. detection probability는 0.8이고 영상마다 가짜 feature가 평균 여덟 개 섞인다. 조명의 변화, blur, 움직이는 물체는 시뮬레이션하지 않는다. bag of words는 다른
                    페이지에서도 쓸 수 있도록 <code>core</code>에 두었고, geometric verification은 <PageLink slug="epipolar_geometry"/> 페이지의 모듈을 부른다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/core/bag_of_words.py", pyBag),
                    file("python/slam/place_recognition/fab_map.py", pyFab),
                    file("python/slam/place_recognition/appearance_based.py", pyPlaces),
                ]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/src/core/bag_of_words.cpp", cppBag),
                    file("cpp/src/place_recognition/fab_map.cpp", cppFab),
                    file("cpp/src/place_recognition/appearance_based.cpp", cppPlaces),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>J. Sivic, A. Zisserman, <a href="https://doi.org/10.1109/ICCV.2003.1238663" target="_blank" rel="noopener noreferrer"><em>Video Google: A Text Retrieval Approach to Object Matching in Videos</em></a>, ICCV, pp. 1470–1477, 2003.</li>
                <li>D. Nistér, H. Stewénius, <a href="https://doi.org/10.1109/CVPR.2006.264" target="_blank" rel="noopener noreferrer"><em>Scalable Recognition with a Vocabulary Tree</em></a>, CVPR, pp. 2161–2168, 2006.</li>
                <li>D. Arthur, S. Vassilvitskii, <em>k-means++: The Advantages of Careful Seeding</em>, ACM-SIAM Symposium on Discrete Algorithms, pp. 1027–1035, 2007.</li>
                <li>D. Gálvez-López, J. D. Tardós, <a href="https://doi.org/10.1109/TRO.2012.2197158" target="_blank" rel="noopener noreferrer"><em>Bags of Binary Words for Fast Place Recognition in Image Sequences</em></a>, IEEE T-RO 28(5), pp. 1188–1197, 2012.</li>
                <li>M. Cummins, P. Newman, <a href="https://doi.org/10.1177/0278364908090961" target="_blank" rel="noopener noreferrer"><em>FAB-MAP: Probabilistic Localization and Mapping in the Space of Appearance</em></a>, IJRR 27(6), pp. 647–665, 2008.</li>
                <li>M. Cummins, P. Newman, <a href="https://doi.org/10.1177/0278364910385483" target="_blank" rel="noopener noreferrer"><em>Appearance-Only SLAM at Large Scale with FAB-MAP 2.0</em></a>, IJRR 30(9), pp. 1100–1123, 2011.</li>
                <li>C. K. Chow, C. N. Liu, <a href="https://doi.org/10.1109/TIT.1968.1054142" target="_blank" rel="noopener noreferrer"><em>Approximating Discrete Probability Distributions with Dependence Trees</em></a>, IEEE Trans. Inf. Theory 14(3), pp. 462–467, 1968.</li>
                <li>S. Lowry et al., <a href="https://doi.org/10.1109/TRO.2015.2496823" target="_blank" rel="noopener noreferrer"><em>Visual Place Recognition: A Survey</em></a>, IEEE T-RO 32(1), pp. 1–19, 2016.</li>
                <li>R. Arandjelović, P. Gronat, A. Torii, T. Pajdla, J. Sivic, <a href="https://doi.org/10.1109/CVPR.2016.572" target="_blank" rel="noopener noreferrer"><em>NetVLAD: CNN Architecture for Weakly Supervised Place Recognition</em></a>, CVPR, pp. 5297–5307, 2016.</li>
                <li>C. Masone, B. Caputo, <a href="https://doi.org/10.1109/ACCESS.2021.3054937" target="_blank" rel="noopener noreferrer"><em>A Survey on Deep Visual Place Recognition</em></a>, IEEE Access 9, pp. 19516–19547, 2021.</li>
                <li>A. Ali-bey, B. Chaib-draa, P. Giguère, <a href="https://doi.org/10.1109/WACV56688.2023.00301" target="_blank" rel="noopener noreferrer"><em>MixVPR: Feature Mixing for Visual Place Recognition</em></a>, WACV, pp. 2997–3006, 2023.</li>
                <li>N. Keetha et al., <a href="https://doi.org/10.1109/LRA.2023.3343602" target="_blank" rel="noopener noreferrer"><em>AnyLoc: Towards Universal Visual Place Recognition</em></a>, IEEE RA-L 9(2), pp. 1286–1293, 2024.</li>
            </ol>
        </>
    )
}

export default AppearanceBasedPage
