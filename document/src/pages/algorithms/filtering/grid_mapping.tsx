import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import {SandboxScene} from "../../../components/panels/Sandbox";
import {runGridMapping} from "../../../libs/algorithms/grid-mapping";
import pyImpl from "../../../../../python/slam/filtering/grid_mapping.py?raw";
import cppImpl from "../../../../../cpp/include/slam/filtering/grid_mapping.hpp?raw";
import cppSrc from "../../../../../cpp/src/filtering/grid_mapping.cpp?raw";

const REPO = "https://github.com/robotics-study/slam_basic"

const GridMapping = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The histogram filter estimated the robot's pose on a known map. Here the pose is{" "}
                    <em>given</em>, by integrating noiseless odometry from a declared start pose, and the map is unknown.
                    Each cell stores one number, the belief that it is occupied, which is updated whenever a beam passes
                    through the cell or ends in it. The cells are assumed to be independent, so the joint posterior over
                    the whole map splits into one scalar recursion per cell. Occupancy grids go back to Moravec and Elfes
                    (1985) and Elfes (1989). This page uses the log-odds form of Thrun's textbook.{" "}
                    <PageLink slug="gmapping"/> performs the same mapping along estimated poses.
                </p>}
                ko={<p>
                    histogram filter는 알려진 지도에서 로봇의 pose를 추정했다. 여기서는 pose가 <em>주어지고</em>
                    (선언된 start pose에 노이즈 없는 odometry를 적분한다) 지도가 미지수다. 셀마다 occupied일 확률(belief)을 숫자
                    하나로 저장하고, 빔이 그 셀을 지나거나 그 안에서 끝날 때마다 갱신한다. 셀들은 서로 독립이라고 가정한다.
                    덕분에 지도 전체의 joint posterior가 셀마다 하나씩의 스칼라 재귀로 나뉜다. occupancy grid는 Moravec·Elfes(1985)와
                    Elfes(1989)에서 나왔고, 이 페이지는 Thrun 교과서의 log-odds 형식을 따른다. <PageLink slug="gmapping"/>에서는
                    같은 mapping을 추정한 pose로 수행한다.
                </p>}
            />

            <T
                en={<>
                    <p>
                        <strong>Given</strong> are the poses <InlineMath math="x_1, \dots, x_t"/> and the scans{" "}
                        <InlineMath math="z_1, \dots, z_t"/>. <strong>Sought</strong> is, for each cell, the
                        probability that it is occupied. Three assumptions make the problem tractable: the cells are
                        independent, the world does not change, and a scan depends only on the current pose and the
                        map. The first is known to be false and is examined at the end of the derivation.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주어지는 것</strong>은 pose <InlineMath math="x_1, \dots, x_t"/>와 스캔{" "}
                        <InlineMath math="z_1, \dots, z_t"/>다. <strong>구하는 것</strong>은 셀마다 occupied일 확률이다. 문제를 풀 수 있게
                        하는 가정은 세 가지다. 셀은 서로 독립이다. 세계는 변하지 않는다. 스캔은 현재 pose와 지도에만 의존한다. 첫째 가정은 실제로는 성립하지 않으며, 유도를 마친 뒤
                        그 영향을 살펴본다.
                    </p>
                </>}
            />

            <h2>{t("Bayes Update of a Cell in Log-Odds", "셀별 Bayes update와 log-odds")}</h2>
            <T
                en={<>
                    <p>
                        A map of <InlineMath math="C"/> cells is a vector of binary variables with{" "}
                        <InlineMath math="2^C"/> possible values, so its joint posterior cannot be stored. Assuming
                        that the cells are independent given the data replaces it by a product of{" "}
                        <InlineMath math="C"/> numbers:
                    </p>
                </>}
                ko={<>
                    <p>
                        셀이 <InlineMath math="C"/>개인 지도는 이진 변수 <InlineMath math="C"/>개의 벡터이고 가능한 값이{" "}
                        <InlineMath math="2^C"/>개이므로, joint posterior를 저장할 수 없다. 데이터가 주어졌을 때 셀들이 독립이라고 가정하면 숫자{" "}
                        <InlineMath math="C"/>개의 곱으로 바뀐다.
                    </p>
                </>}
            />
            <BlockMath math="p(m \mid z_{1:t}, x_{1:t}) = \prod_{i=1}^{C} p(m_i \mid z_{1:t}, x_{1:t}), \qquad bel_t(m_i) = \eta\; p(z_t \mid m_i, x_t)\; bel_{t-1}(m_i)"/>
            <Terms items={[
                ["m,\\ m_i", <T en={<>new term: the map, and the state of cell <InlineMath math="i"/>: 1 for occupied, 0 for free</>} ko={<>새로 추가된 항. 지도와 셀 <InlineMath math="i"/>의 상태. occupied이면 1, free이면 0이다</>}/>],
                ["z_{1:t},\\ x_{1:t}", <T en={<>the scans and the known poses up to time <InlineMath math="t"/></>} ko={<>시각 <InlineMath math="t"/>까지의 스캔과 알려진 pose</>}/>],
                ["bel_t(m_i)", <T en={<>posterior of one cell after <InlineMath math="t"/> observations</>} ko={<>관측 <InlineMath math="t"/>개를 반영한 셀 하나의 posterior</>}/>],
                ["\\eta", <T en={<>normalizer, the same for both values of <InlineMath math="m_i"/></>} ko={<>정규화 상수. <InlineMath math="m_i"/>의 두 값에서 같다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        A cell is therefore a binary random variable with its own recursion, and since the map is
                        static there is no motion term. A product that is renormalized at every step becomes a sum in
                        log space. Define the odds <InlineMath math="o = bel/(1-bel)"/> and the{" "}
                        <strong>log-odds</strong> <InlineMath math="l = \log o"/>. Each observation is then a single
                        addition:
                    </p>
                </>}
                ko={<>
                    <p>
                        따라서 셀 하나는 자기만의 재귀를 갖는 이진 확률변수이고, 지도는 움직이지 않으므로 운동 항이 없다. 스텝마다 정규화하는 곱셈은 로그 공간에서 덧셈이 된다. odds{" "}
                        <InlineMath math="o = bel/(1-bel)"/>와 그 로그인 <strong>log-odds</strong>{" "}
                        <InlineMath math="l = \log o"/>를 정의하면 관측 하나가 덧셈 한 번이 된다.
                    </p>
                </>}
            />
            <BlockMath math="l_t = l_{t-1} + \log\frac{p(m_i = 1 \mid z_t, x_t)}{1 - p(m_i = 1 \mid z_t, x_t)} - l_0, \qquad bel = \frac{1}{1 + e^{-l}}"/>
            <Terms items={[
                ["l_t", <T en={<>new term: log-odds of the cell after <InlineMath math="t"/> observations</>} ko={<>새로 추가된 항. 관측 <InlineMath math="t"/>개를 반영한 셀의 log-odds</>}/>],
                ["l_0", t("new term: log-odds of the prior, 0 when the prior probability is 0.5", "새로 추가된 항. prior의 log-odds. prior 확률이 0.5이면 0이다")],
                ["p(m_i = 1 \\mid z_t, x_t)", <T en={<>new term: the <strong>inverse sensor model</strong>: the probability of occupancy judged from this one scan alone</>} ko={<>새로 추가된 항. <strong>inverse sensor model</strong>. 이 스캔 하나만 보고 판단한 occupied의 확률이다</>}/>],
                ["bel", <T en={<>the probability recovered from <InlineMath math="l"/> by the logistic function</>} ko={<>logistic 함수로 <InlineMath math="l"/>에서 되돌린 확률</>}/>],
            ]}/>
            <Proof title={t("Theorem (the update is an addition)", "정리 (갱신은 덧셈 한 번이다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> For a static binary cell, the recursion above is the exact Bayes
                            update.
                        </p>
                        <p>
                            <strong>Proof.</strong> Write the recursion for both values of <InlineMath math="m_i"/>{" "}
                            and divide. The normalizer <InlineMath math="\eta"/> is the same in both, so it cancels:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 변하지 않는 이진 셀에서 위의 재귀는 정확한 Bayes update다.
                        </p>
                        <p>
                            <strong>증명.</strong> <InlineMath math="m_i"/>의 두 값에 대해 재귀를 각각 쓰고 나눈다. 정규화 상수{" "}
                            <InlineMath math="\eta"/>는 양쪽에서 같으므로 약분된다.
                        </p>
                    </>}
                />
                <BlockMath math="\frac{bel_t(1)}{bel_t(0)} = \Lambda_t\,\frac{bel_{t-1}(1)}{bel_{t-1}(0)}, \qquad \Lambda_t = \frac{p(z_t \mid 1, x_t)}{p(z_t \mid 0, x_t)}"/>
                <Terms items={[
                    ["\\Lambda_t", t("new term: likelihood ratio of the scan for an occupied and a free cell", "새로 추가된 항. 셀이 occupied일 때와 free일 때 스캔의 likelihood 비")],
                    ["bel_t(1),\\ bel_t(0)", t("posterior probabilities of occupied and free", "occupied와 free의 posterior 확률")],
                ]}/>
                <T
                    en={<>
                        <p>
                            The likelihood ratio is hard to specify, because it asks for the distribution of a whole
                            range reading given the state of a single cell. Bayes' theorem turns it around. For either
                            value,{" "}
                            <InlineMath math="p(z_t \mid m_i, x_t) = p(m_i \mid z_t, x_t)\,p(z_t \mid x_t)/p(m_i)"/>,
                            where the pose alone says nothing about the map. In the ratio{" "}
                            <InlineMath math="p(z_t \mid x_t)"/> cancels:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            likelihood 비는 직접 정하기 어렵다. 셀 하나의 상태가 주어졌을 때 range 측정 전체의 분포를 묻기 때문이다. Bayes 정리로 방향을 뒤집는다.
                            pose만으로는 지도에 대해 알 수 없으므로 두 값 모두에 대해{" "}
                            <InlineMath math="p(z_t \mid m_i, x_t) = p(m_i \mid z_t, x_t)\,p(z_t \mid x_t)/p(m_i)"/>이고,
                            비를 취하면 <InlineMath math="p(z_t \mid x_t)"/>가 약분된다.
                        </p>
                    </>}
                />
                <BlockMath math="\Lambda_t = \frac{p(m_i = 1 \mid z_t, x_t)}{p(m_i = 0 \mid z_t, x_t)}\cdot\frac{p(m_i = 0)}{p(m_i = 1)}"/>
                <Terms items={[
                    ["\\Lambda_t", t("the likelihood ratio, now expressed by the inverse sensor model and the prior", "likelihood 비. inverse sensor model과 prior로 나타냈다")],
                    ["p(m_i)", t("prior probability of the state of the cell", "셀 상태의 prior 확률")],
                ]}/>
                <T
                    en={<>
                        <p>
                            Taking the logarithm of both sides gives the claim, and the normalizer never has to be
                            computed. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            양변에 로그를 취하면 주장한 식이 된다. 정규화 상수는 계산할 필요가 없다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The prior here is <InlineMath math="bel = 0.5"/>, that is <InlineMath math="l = 0"/>, and a
                        cell counts as occupied only if <InlineMath math="l > 0"/>. A cell no beam has reached keeps{" "}
                        <InlineMath math="l = 0"/> and is reported as <strong>unknown</strong>, not as occupied.
                        Log-odds also behave better numerically than probabilities. In double precision a probability
                        closer to 1 than about <InlineMath math="10^{-16}"/> is rounded to exactly 1 and can never be
                        lowered again by multiplication, while the corresponding log-odds is an ordinary number near
                        37.
                    </p>
                </>}
                ko={<>
                    <p>
                        여기서 prior는 <InlineMath math="bel = 0.5"/>, 즉 <InlineMath math="l = 0"/>이고,{" "}
                        <InlineMath math="l > 0"/>인 셀만 occupied로 본다. 빔이 한 번도 닿지 않은 셀은 <InlineMath math="l = 0"/>으로
                        남으며, occupied로 세지 않고 <strong>unknown</strong>으로 둔다. log-odds는 수치적으로도 확률보다 다루기 좋다. double
                        precision에서 1과의 차이가 약 <InlineMath math="10^{-16}"/>보다 작은 확률은 정확히 1로 반올림되고, 그 뒤로는 곱셈으로 다시 낮출 수
                        없다. 이에 해당하는 log-odds는 37 근처의 평범한 수다.
                    </p>
                </>}
            />

            <h2>{t("The Inverse Sensor Model", "Inverse Sensor Model")}</h2>
            <T
                en={<>
                    <p>
                        One scan point updates two kinds of cells. The cell where the beam <em>ended</em> is probably
                        occupied (probability <InlineMath math="p_{hit}"/>), and every cell the beam{" "}
                        <em>passed through</em> is probably free (probability <InlineMath math="p_{free}"/>). A beam
                        that hits nothing returns no point and updates nothing. This model does not use missed beams
                        as evidence of free space.
                    </p>
                    <p>
                        The implementation uses a symmetric inverse model, <InlineMath math="p_{free} = p_{hit}"/>, so
                        both updates have the same magnitude <InlineMath math="L"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        스캔 점 하나는 두 종류의 셀을 갱신한다. 빔이 <em>끝난</em> 셀은 occupied일 가능성이 높고(확률 <InlineMath math="p_{hit}"/>),
                        도중에 <em>지나간</em> 셀들은 free일 가능성이 높다(확률 <InlineMath math="p_{free}"/>). 아무것도 맞히지 못한 빔은 점을 내지
                        않으므로 갱신도 없다. 이 모델은 빗나간 빔을 free space의 증거로 쓰지 않는다.
                    </p>
                    <p>
                        구현은 <InlineMath math="p_{free} = p_{hit}"/>인 대칭 inverse sensor model을 쓴다. 그래서 두 갱신의 크기가{" "}
                        <InlineMath math="L"/>로 같다.
                    </p>
                </>}
            />
            <BlockMath math="L = \log \frac{p_{hit}}{1 - p_{hit}},\qquad l \leftarrow l + L \text{ (landing)},\qquad l \leftarrow l - L \text{ (pass-through)}"/>
            <Terms items={[
                ["p_{hit}", <T en={<>new term: the probability used by the symmetric inverse model. It should satisfy <InlineMath math="p_{hit} > 0.5"/>. At 0.5 the increment is 0 and nothing is updated</>} ko={<>새로 추가된 항. 대칭 inverse model의 확률. <InlineMath math="p_{hit} > 0.5"/>여야 한다. 0.5이면 증분이 0이 되어 아무것도 갱신되지 않는다</>}/>],
                ["L", <T en={<>new term: added when a beam ends in the cell, subtracted when it passes through. Hence <InlineMath math="\operatorname{sign}(l) = \operatorname{sign}(\#hits - \#passes)"/>: the binary map does not depend on <InlineMath math="p_{hit}"/>, only the confidence of each cell does</>} ko={<>새로 추가된 항. 빔이 셀에서 끝나면 더하고 지나가면 뺀다. 따라서 <InlineMath math="\operatorname{sign}(l) = \operatorname{sign}(\#hits - \#passes)"/>이다. 이진 지도는 <InlineMath math="p_{hit}"/>에 의존하지 않고, 각 셀의 확신도만 달라진다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> Take <InlineMath math="p_{hit} = 0.9"/>, so{" "}
                        <InlineMath math="L = \ln 9 = 2.197"/>, and a wall cell that receives the sequence hit, hit,
                        pass, hit:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> <InlineMath math="p_{hit} = 0.9"/>이면{" "}
                        <InlineMath math="L = \ln 9 = 2.197"/>이다. 벽에 있는 셀이 hit, hit, pass, hit을 차례로 받는다고 하자.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("observation", "관측")}</th>
                    <th>prior</th>
                    <th>hit</th>
                    <th>hit</th>
                    <th>pass</th>
                    <th>hit</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td><InlineMath math="l"/></td>
                    <td>0</td>
                    <td>2.197</td>
                    <td>4.394</td>
                    <td>2.197</td>
                    <td>4.394</td>
                </tr>
                <tr>
                    <td>{t("probability", "확률")}</td>
                    <td>0.5</td>
                    <td>0.900</td>
                    <td>0.988</td>
                    <td>0.900</td>
                    <td>0.988</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        Two net hits give <InlineMath math="e^{2L} = 81"/> to 1. The order of the observations does
                        not matter, since addition is commutative. With <InlineMath math="p_{hit} = 0.6"/> the same
                        sequence ends at <InlineMath math="l = 0.811"/>, a probability of 0.692. The decision is the
                        same and only the confidence differs.
                    </p>
                    <p>
                        Range noise sometimes makes a beam end one cell short of the wall. No special handling is
                        needed. Other beams pass through that free cell on their way to the wall and each subtracts{" "}
                        <InlineMath math="L"/>, so a few stray hits do not turn it into an occupied cell. The reverse
                        error is harder to avoid. A beam that grazes a wall at a small angle passes through several
                        wall cells before it ends in one, and each of them receives evidence of being free. A common
                        remedy is an <em>asymmetric</em> model in which a hit weighs more than a pass. With
                        probabilities 0.7 for a hit and 0.4 for a pass the increments are <InlineMath math="+0.847"/>{" "}
                        and <InlineMath math="-0.405"/>, so one hit outweighs two passes.
                    </p>
                </>}
                ko={<>
                    <p>
                        hit이 pass보다 두 번 많으면 odds는 <InlineMath math="e^{2L} = 81"/> 대 1이다. 덧셈은 교환법칙을 만족하므로 관측 순서는 상관없다.{" "}
                        <InlineMath math="p_{hit} = 0.6"/>이면 같은 순서에서 <InlineMath math="l = 0.811"/>, 확률 0.692가 된다. 판정은
                        같고 확신도만 다르다.
                    </p>
                    <p>
                        거리 노이즈 때문에 빔이 벽보다 한 셀 앞에서 끝날 때도 있다. 따로 처리할 필요는 없다. 벽을 향해 그 free cell을 지나가는 다른 빔들이 매번{" "}
                        <InlineMath math="L"/>을 빼므로, 잘못 맞은 점 몇 개로는 occupied로 바뀌지 않는다. 반대 방향의 오류는 피하기 더 어렵다. 벽을 비스듬히
                        스치는 빔은 한 셀에서 끝나기 전에 벽의 셀 여러 개를 지나고, 이 셀들은 free라는 증거를 받는다. 흔히 쓰는 대책은 hit이 pass보다 큰 <em>비대칭</em>{" "}
                        모델이다. hit의 확률이 0.7, pass의 확률이 0.4이면 증분은 <InlineMath math="+0.847"/>과{" "}
                        <InlineMath math="-0.405"/>이고, hit 한 번이 pass 두 번보다 크다.
                    </p>
                </>}
            />
            <h3>{t("Clamping", "Clamping")}</h3>
            <T
                en={<>
                    <p>
                        Log-odds have no upper limit, so a cell that has been observed often becomes hard to change.
                        In the demo the largest value is 147.2, which is 67 net hits. If the wall were removed, 67
                        beams would have to pass before the cell counted as free. <em>Clamping</em> limits the memory:
                    </p>
                </>}
                ko={<>
                    <p>
                        log-odds에는 상한이 없으므로 자주 관측한 셀은 바꾸기 어려워진다. demo에서 가장 큰 값은 147.2이고, 이는 hit이 pass보다 67번 많다는 뜻이다. 이
                        벽을 치우면 빔이 67번 지나가야 이 셀이 free 쪽으로 넘어간다. <em>clamping</em>은 이런 기억을 제한한다.
                    </p>
                </>}
            />
            <BlockMath math="l_t = \max\bigl(l_{\min},\ \min(l_{\max},\ l_{t-1} + \Delta l_t)\bigr)"/>
            <Terms items={[
                ["l_{\\min},\\ l_{\\max}", t("new term: lower and upper limit of the stored value", "새로 추가된 항. 저장하는 값의 하한과 상한")],
                ["\\Delta l_t", <T en={<>new term: increment of this observation, <InlineMath math="+L"/> or <InlineMath math="-L"/> here</>} ko={<>새로 추가된 항. 이번 관측의 증분. 여기서는 <InlineMath math="+L"/> 또는 <InlineMath math="-L"/>이다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        A cell can then change its state after at most{" "}
                        <InlineMath math="(l_{\max} - l_{\min})/|\Delta l|"/> contrary observations. For example, with{" "}
                        <InlineMath math="l_{\max} = 3.5"/> and a pass increment of <InlineMath math="-0.4"/>, nine
                        passes are enough. The price is that the result is no longer the exact posterior, and that the
                        order of the observations matters. The occupancy octree library OctoMap (Hornung et al., 2013)
                        uses clamping also for compression, since neighboring cells that have reached the same limit
                        can be merged. The implementation on this page does not clamp, because its world is static.
                    </p>
                </>}
                ko={<>
                    <p>
                        이렇게 하면 반대되는 관측이 많아야 <InlineMath math="(l_{\max} - l_{\min})/|\Delta l|"/>번 들어온 뒤에는 셀의 상태가 바뀔 수
                        있다. 예를 들어 <InlineMath math="l_{\max} = 3.5"/>이고 pass의 증분이 <InlineMath math="-0.4"/>이면 pass 아홉
                        번으로 충분하다. 대신 결과는 더 이상 정확한 posterior가 아니고, 관측의 순서에도 의존한다. octree 기반 지도 라이브러리인 OctoMap(Hornung
                        et al., 2013)은 clamping을 압축에도 이용한다. 같은 한계값에 이른 이웃 셀들을 합칠 수 있기 때문이다. 이 페이지의 구현은 세계가 변하지 않으므로
                        clamping을 하지 않는다.
                    </p>
                </>}
            />

            <h2>{t("Finding the Cells Along a Beam", "빔이 지나는 셀 찾기")}</h2>
            <T
                en={<>
                    <p>
                        The cells crossed by a beam are found with the same DDA traversal the simulator uses for
                        raycasting, applied directly to the segment from the robot to the end point. Converting the
                        end point back to an angle and casting a ray again would be unnecessary and would lose the
                        measured end position. Write the segment as <InlineMath math="a + \tau(b - a)"/> with{" "}
                        <InlineMath math="\tau \in [0, 1]"/>. For each axis, two numbers are kept: the parameter of
                        the next grid line and the distance between grid lines.
                    </p>
                </>}
                ko={<>
                    <p>
                        빔이 지나는 셀은 시뮬레이터의 raycast와 같은 DDA 순회로 찾는다. 로봇에서 끝점까지의 선분에 직접 적용한다. 끝점을 다시 각도로 바꿔 광선을 새로 쏘면 불필요한
                        변환이 끼고, 측정된 끝 위치도 잃는다. 선분을 <InlineMath math="a + \tau(b - a)"/>,{" "}
                        <InlineMath math="\tau \in [0, 1]"/>로 쓴다. 축마다 다음 grid line의 파라미터와 grid line 사이의 간격, 두 숫자를
                        유지한다.
                    </p>
                </>}
            />
            <BlockMath math="t_{max,x} = \frac{g_x - a_x}{d_x}, \qquad \Delta_x = \frac{res}{|d_x|}, \qquad d = b - a"/>
            <Terms items={[
                ["t_{max,x}", <T en={<>new term: parameter <InlineMath math="\tau"/> at which the segment meets the next grid line in <InlineMath math="x"/> (and likewise in <InlineMath math="y"/>)</>} ko={<>새로 추가된 항. 선분이 <InlineMath math="x"/>축의 다음 grid line과 만나는 파라미터 <InlineMath math="\tau"/>. <InlineMath math="y"/>축도 마찬가지다</>}/>],
                ["g_x", t("new term: coordinate of that grid line", "새로 추가된 항. 그 grid line의 좌표")],
                ["\\Delta_x", <T en={<>new term: change of <InlineMath math="\tau"/> from one grid line to the next</>} ko={<>새로 추가된 항. grid line 하나를 지날 때마다 <InlineMath math="\tau"/>가 늘어나는 양</>}/>],
                ["a,\\ b,\\ res", t("start point, end point and cell size", "시작점, 끝점, 셀 크기")],
            ]}/>
            <T
                en={<>
                    <p>
                        At every step the axis with the smaller <InlineMath math="t_{max}"/> is crossed next: move one
                        cell along it and add its <InlineMath math="\Delta"/>. <strong>Example.</strong> From{" "}
                        <InlineMath math="(0.5, 0.5)"/> to <InlineMath math="(3.2, 1.9)"/> with cell size 1,{" "}
                        <InlineMath math="d = (2.7, 1.4)"/>, so <InlineMath math="t_{max} = (0.185, 0.357)"/> and{" "}
                        <InlineMath math="\Delta = (0.370, 0.714)"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        스텝마다 <InlineMath math="t_{max}"/>가 작은 축의 grid line을 먼저 만난다. 그 축으로 한 셀 이동하고{" "}
                        <InlineMath math="\Delta"/>를 더한다. <strong>예제.</strong> 셀 크기가 1일 때{" "}
                        <InlineMath math="(0.5, 0.5)"/>에서 <InlineMath math="(3.2, 1.9)"/>로 가면{" "}
                        <InlineMath math="d = (2.7, 1.4)"/>이므로 <InlineMath math="t_{max} = (0.185, 0.357)"/>,{" "}
                        <InlineMath math="\Delta = (0.370, 0.714)"/>이다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th><T en={<>cell <InlineMath math="(x, y)"/></>} ko={<>셀 <InlineMath math="(x, y)"/></>}/></th>
                    <th><InlineMath math="t_{max,x}"/></th>
                    <th><InlineMath math="t_{max,y}"/></th>
                    <th>{t("next step", "다음 이동")}</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>(0, 0)</td>
                    <td>0.185</td>
                    <td>0.357</td>
                    <td>x</td>
                </tr>
                <tr>
                    <td>(1, 0)</td>
                    <td>0.556</td>
                    <td>0.357</td>
                    <td>y</td>
                </tr>
                <tr>
                    <td>(1, 1)</td>
                    <td>0.556</td>
                    <td>1.071</td>
                    <td>x</td>
                </tr>
                <tr>
                    <td>(2, 1)</td>
                    <td>0.926</td>
                    <td>1.071</td>
                    <td>x</td>
                </tr>
                <tr>
                    <td>(3, 1)</td>
                    <td>1.296</td>
                    <td>1.071</td>
                    <td>{t("end cell, stop", "끝 셀, 정지")}</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The first four cells receive <InlineMath math="-L"/> and the last receives{" "}
                        <InlineMath math="+L"/>. An axis along which the segment does not move is never stepped, and a
                        tie steps in Y. Two boundary cases need a rule. A segment that starts outside the grid updates
                        nothing. If the traversal leaves the grid before reaching the end cell, the last cell inside
                        the grid takes the hit.
                    </p>
                </>}
                ko={<>
                    <p>
                        앞의 네 셀은 <InlineMath math="-L"/>을, 마지막 셀은 <InlineMath math="+L"/>을 받는다. 변화량이 0인 축으로는 이동하지 않고,
                        동률이면 Y축으로 이동한다. 경계에서는 두 가지 규칙이 있다. grid 밖에서 시작하는 선분은 아무것도 갱신하지 않는다. 끝 셀에 닿기 전에 grid를 벗어나면 grid
                        안의 마지막 셀이 hit을 받는다.
                    </p>
                </>}
            />

            <h2>{t("Where the Independence Assumption Fails", "독립 가정이 깨지는 경우")}</h2>
            <T
                en={<>
                    <p>
                        Independence is used twice, and both uses can fail.
                    </p>
                    <p>
                        <strong>Between cells.</strong> A measurement often constrains several cells jointly. Suppose
                        a wide sonar beam covers two cells A and B at the same range and reports an echo. At least one
                        of them is occupied. With independent priors of <InlineMath math="\tfrac12"/> the four
                        configurations were equally likely, and the echo excludes one of them:
                    </p>
                </>}
                ko={<>
                    <p>
                        독립 가정은 두 곳에서 쓰이며, 둘 다 깨질 수 있다.
                    </p>
                    <p>
                        <strong>셀 사이의 독립.</strong> 측정 하나가 여러 셀을 함께 제약하는 경우가 많다. 폭이 넓은 sonar 빔이 같은 거리에 있는 두 셀 A, B를 덮고
                        echo를 받았다고 하자. 적어도 하나는 occupied다. prior가 독립이고 <InlineMath math="\tfrac12"/>이면 네 가지 조합의 확률이
                        같았고, echo는 그중 하나를 배제한다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>(A, B)</th>
                    <th>(1, 0)</th>
                    <th>(0, 1)</th>
                    <th>(1, 1)</th>
                    <th>(0, 0)</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>{t("exact posterior", "정확한 posterior")}</td>
                    <td>1/3</td>
                    <td>1/3</td>
                    <td>1/3</td>
                    <td>0</td>
                </tr>
                <tr>
                    <td>{t("product of marginals", "marginal의 곱")}</td>
                    <td>2/9</td>
                    <td>2/9</td>
                    <td>4/9</td>
                    <td>1/9</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        Both cells have the marginal probability <InlineMath math="2/3"/>, and the grid stores only
                        these. It has lost the information that the cells cannot both be free. If a later reading
                        shows A to be free, the exact posterior concludes that B is occupied with probability 1, while
                        the grid leaves B at <InlineMath math="2/3"/>. In a real map this shows up as a doorway closed
                        by wide beams from one side. Beams that clearly pass through it lower the occupancy, but the
                        echo is never reattributed to the door frame. Thrun (2003) proposes to search for the map with
                        the highest likelihood under a <em>forward</em> model instead, which keeps these dependencies.
                        For a laser, whose beam is narrower than a cell, the effect is small.
                    </p>
                    <p>
                        <strong>Between measurements.</strong> The recursion treats scans as independent given the
                        cell. A robot that stands still and receives the same reading five times multiplies the odds
                        by <InlineMath math="9^5 = 59049"/>, although errors with a common cause, such as a glass
                        pane, a wrong pose or a mirror, are repeated and not averaged. The stored confidence is
                        therefore usually too high. Common remedies are to integrate a scan only after the robot has
                        moved, to use a <InlineMath math="p_{hit}"/> closer to 0.5, and to clamp.
                    </p>
                </>}
                ko={<>
                    <p>
                        두 셀의 marginal 확률은 모두 <InlineMath math="2/3"/>이고 grid에는 이것만 저장된다. 둘 다 free일 수는 없다는 정보는 사라진다.
                        나중에 A가 free로 밝혀지면 정확한 posterior에서는 B가 확률 1로 occupied가 되지만, grid의 B는 <InlineMath math="2/3"/>에
                        머문다. 실제 지도에서는 한쪽에서 넓은 빔으로 본 문이 막힌 것처럼 나타난다. 문을 지나간 빔이 occupied 확률을 낮추기는 해도, echo의 원인이 문틀이었다고
                        다시 해석하지는 않는다. Thrun(2003)은 대신 <em>forward</em> model에서 likelihood가 가장 높은 지도를 찾는 방법을 제안했다. 이
                        방법은 이런 의존 관계를 유지한다. 빔이 셀보다 좁은 레이저에서는 영향이 작다.
                    </p>
                    <p>
                        <strong>측정 사이의 독립.</strong> 재귀는 셀의 상태가 주어지면 스캔들이 서로 독립이라고 본다. 로봇이 멈춘 채 같은 측정을 다섯 번 받으면 odds가{" "}
                        <InlineMath math="9^5 = 59049"/>배가 된다. 하지만 유리창, 틀린 pose, 거울처럼 원인이 같은 오류는 평균으로 없어지지 않고 되풀이된다.
                        그래서 저장된 확신도는 대개 지나치게 높다. 흔히 쓰는 대책은 로봇이 움직인 뒤에만 스캔을 반영하기, 0.5에 더 가까운{" "}
                        <InlineMath math="p_{hit}"/> 쓰기, clamping이다.
                    </p>
                </>}
            />

            <h2>{t("Cells That Stay Unknown", "관측되지 않는 셀")}</h2>
            <T
                en={<>
                    <p>
                        A beam stops at the first occupied cell it enters. The inside of a thick wall and corners
                        enclosed on all sides are therefore never observed. Those cells keep the prior{" "}
                        <InlineMath math="l = 0"/> and remain unknown. This is why the demo's IoU stays below 1. Of
                        the 234 occupied cells in the map, 217 are found and 17 are missed, and all 17 are unknown.
                        Five free cells are wrongly marked occupied. This gives{" "}
                        <InlineMath math="217/(217 + 17 + 5) = 0.908"/>.
                    </p>
                    <p>
                        In this scenario the start pose equals the ground truth and the odometry noise is 0, so the
                        pose error is zero up to floating-point rounding. The remaining error in the map comes from
                        range noise, which can shift an end point by a cell. In real SLAM the pose drifts as well, the
                        segments end in the wrong places, and walls become blurred. The filter_based section deals
                        with that by estimating the pose together with the map.
                    </p>
                </>}
                ko={<>
                    <p>
                        빔은 처음 만난 occupied cell에서 멈춘다. 그래서 두꺼운 벽의 내부나 사방이 막힌 모서리는 관측되지 않는다. 이런 셀은 prior{" "}
                        <InlineMath math="l = 0"/>을 유지하며 unknown으로 남는다. demo의 IoU가 1에 못 미치는 이유다. 지도의 occupied cell
                        234개 중 217개를 찾고 17개를 놓치는데, 이 17개는 모두 unknown이다. free cell 다섯 개는 occupied로 잘못 표시된다. 따라서{" "}
                        <InlineMath math="217/(217 + 17 + 5) = 0.908"/>이다.
                    </p>
                    <p>
                        이 시나리오에서는 start pose가 ground truth와 같고 odometry 노이즈가 0이므로, pose 오차는 부동소수점 반올림 수준이다. 지도에 남는 오차는
                        끝점을 한 셀 옮길 수 있는 거리 노이즈에서 온다. 실제 SLAM에서는 pose도 drift하므로 선분이 엉뚱한 곳에서 끝나고 벽이 번진다. filter_based
                        섹션에서는 pose를 지도와 함께 추정해 이 문제를 다룬다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Time.</strong> A beam of length <InlineMath math="r"/> crosses at most{" "}
                            <InlineMath math="r(|\cos\alpha| + |\sin\alpha|)/res + 2 \le \sqrt2\,r/res + 2"/> cells,
                            because each step crosses one grid line. A scan with <InlineMath math="K"/> points costs{" "}
                            <InlineMath math="O(K\,r_{max}/res)"/>, independent of the size of the map. The demo makes
                            129,132 cell visits for 8,330 points, 15.5 per beam on average.
                        </li>
                        <li>
                            <strong>Memory.</strong> One number per cell, <InlineMath math="O(C)"/>. Halving the cell
                            size multiplies the memory by four in the plane and the time by two.
                        </li>
                        <li>
                            <strong>Cell size.</strong> Cells much smaller than the noise of the end point spread one
                            wall over several cells that receive contradictory evidence. Cells much larger than the
                            obstacles close narrow passages. A size close to the range noise plus the expected pose
                            error is a reasonable start. Here <InlineMath math="res = 0.25"/> m.
                        </li>
                        <li>
                            <strong>Exactness.</strong> Under the stated assumptions the result is the exact posterior
                            of every cell. All errors come from the assumptions, the inverse model and the
                            discretization, and not from the recursion.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>시간.</strong> 이동할 때마다 grid line을 하나씩 넘으므로, 길이 <InlineMath math="r"/>인 빔이 지나는 셀은 많아야{" "}
                            <InlineMath math="r(|\cos\alpha| + |\sin\alpha|)/res + 2 \le \sqrt2\,r/res + 2"/>개다. 점이{" "}
                            <InlineMath math="K"/>개인 스캔의 비용은 <InlineMath math="O(K\,r_{max}/res)"/>이고 지도의 크기와 무관하다.
                            demo에서는 점 8,330개에 대해 셀을 129,132번 방문하며, 빔 하나에 평균 15.5개다.
                        </li>
                        <li>
                            <strong>메모리.</strong> 셀마다 숫자 하나로 <InlineMath math="O(C)"/>다. 평면에서 셀 크기를 반으로 줄이면 메모리는 네 배,
                            시간은 두 배가 된다.
                        </li>
                        <li>
                            <strong>셀 크기.</strong> 셀이 끝점의 노이즈보다 훨씬 작으면 벽 하나가 여러 셀에 퍼지고, 이 셀들은 서로 모순되는 증거를 받는다. 셀이
                            장애물보다 훨씬 크면 좁은 통로가 막힌다. range 노이즈에 예상되는 pose 오차를 더한 정도에서 시작하는 것이 무난하다. 여기서는{" "}
                            <InlineMath math="res = 0.25"/> m다.
                        </li>
                        <li>
                            <strong>정확성.</strong> 앞의 가정이 모두 성립하면 결과는 모든 셀의 정확한 posterior다. 오차는 재귀식이 아니라 가정, inverse
                            model, 이산화에서 생긴다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    For each step, the estimator integrates the odometry and then pushes every scan point through the grid.
                </p>}
                ko={<p>
                    스텝마다 odometry를 적분해 pose를 구하고, 스캔 점 하나하나를 grid에 반영한다.
                </p>}
            />
            <Pseudocode code={`init: l[cell] ← 0 for every cell                          # prior = probability 0.5 (unknown)

update(z₁ … z_K at pose x_t):                                   # t = 0: pose = the declared start pose
    pose ← previous pose ⊕ odom                                 # noiseless integration
    for each point z in scan order:                             # beam ascending
        w ← robot_to_world(z, pose)                             # end point back to world frame
        cells ← walk(pose.point → w)                            # DDA below, near → far
        for every cell before the last:  l[cell] −= L           # pass-through → free evidence
        l[last cell] += L                                       # landing     → occupied evidence
    emit pose; emit touched cells row-major sorted

walk(a, b):                                                     # raycast's step rule on the segment
    (r,c) ← cell(a);  if off-raster: return []
    target ← cell(b);  cells ← [(r,c)]
    if (r,c) == target: return cells                            # start and end in the same cell
    tMax_x, tMax_y ← ray parameter of next grid-line crossing   # delta-0 axis never steps; tie → Y
    loop: step the smaller-tMax axis by one cell                # advance that tMax by res/|d|
          off-raster → return cells (last in-bounds cell takes the hit)
          on target  → return cells`}/>
            <T
                en={<ol>
                    <li><strong>Prior.</strong> Every cell starts at log-odds 0, which is probability 0.5. A cell is
                        considered occupied when <InlineMath math="l > 0"/>.</li>
                    <li><strong>Pose.</strong> The pose is integrated, not estimated. Step 0 uses the declared start pose{" "}
                        <InlineMath math="(x_0, y_0, \theta_0)"/>, and later steps compose it with the scenario's noiseless
                        twist.</li>
                    <li><strong>Points.</strong> Each end point is transformed to the world frame with the current pose, and
                        the traversal lists the cells on the segment from near to far.</li>
                    <li><strong>Accumulation.</strong> All cells except the last receive{" "}
                        <InlineMath math="-L"/>, and the last one receives <InlineMath math="+L"/>. If the start and end lie
                        in the same cell, that cell takes the hit.</li>
                    <li><strong>Output.</strong> The pose, followed by the cells whose log-odds changed in this step.</li>
                </ol>}
                ko={<ol>
                    <li><strong>Prior.</strong> 모든 셀은 log-odds 0, 즉 확률 0.5에서 시작한다.{" "}
                        <InlineMath math="l > 0"/>이면 occupied로 본다.</li>
                    <li><strong>Pose.</strong> pose는 추정하지 않고 적분한다. 스텝 0에서는 선언된 start pose{" "}
                        <InlineMath math="(x_0, y_0, \theta_0)"/>를 쓰고, 이후에는 시나리오의 노이즈 없는 twist를 합성한다.</li>
                    <li><strong>점.</strong> 끝점을 현재 pose로 world frame에 옮기고, 선분 위의 셀을 가까운 순서로
                        나열한다.</li>
                    <li><strong>누적.</strong> 마지막 셀을 뺀 나머지에는 <InlineMath math="-L"/>을, 마지막 셀에는{" "}
                        <InlineMath math="+L"/>을 더한다. 시작점과 끝점이 같은 셀에 있으면 그 셀이 hit을 받는다.</li>
                    <li><strong>출력.</strong> pose를 먼저 내보내고, 이번 스텝에 log-odds가 바뀐 셀을 이어서 내보낸다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The sandbox below runs the estimator in your browser. Drag cells to draw or erase walls. The scans
                        change and the estimator runs again from step 0. The preset is a tour through both rooms of the
                        office map. It starts facing west, so the initial heading is <InlineMath math="\pi"/>. The estimated
                        trajectory coincides with ground truth (<InlineMath math="ate_{rmse}"/> is 0 and{" "}
                        <InlineMath math="rpe_{rmse}"/> is about <InlineMath math="10^{-16}"/>, which is rounding error). The
                        map fills in as the walls are observed. Enclosed interiors stay blank, and{" "}
                        <InlineMath math="map\_iou"/> ends at about 0.91.
                    </p>
                    <p>
                        The chip changes <code>p_hit</code>. The metrics do not move, because in the symmetric model the sign
                        of a cell depends only on (#hits − #passes). What changes is the confidence, that is, how saturated
                        the heat map <InlineMath math="\operatorname{sigmoid}(l)"/> looks:{" "}
                        <InlineMath math="L = \log\frac{p}{1-p}"/> is 0.4, 2.2 and 4.6 for{" "}
                        <code>p_hit</code> 0.6, 0.9 and 0.99.
                    </p>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 이 추정기를 브라우저에서 실행한다. 셀을 드래그해 벽을 그리거나 지우면 스캔이 바뀌고
                        추정이 스텝 0부터 다시 돈다. 프리셋은 오피스 지도의 두 방을 돌아보는 경로다. 서쪽을 보고 출발하므로 초기
                        heading은 <InlineMath math="\pi"/>다. 추정 trajectory는 ground truth와 겹친다(
                        <InlineMath math="ate_{rmse}"/>는 0, <InlineMath math="rpe_{rmse}"/>는 반올림 오차 수준인 약{" "}
                        <InlineMath math="10^{-16}"/>). 벽이 관측되는 대로 지도가 채워진다. 막힌 내부는 끝까지 비어 있고,{" "}
                        <InlineMath math="map\_iou"/>는 약 0.91이 된다.
                    </p>
                    <p>
                        칩으로 <code>p_hit</code>을 바꿔도 지표는 변하지 않는다. 대칭 모델에서 셀의 부호는 (hit 수 − 통과
                        수)에만 의존하기 때문이다. 달라지는 것은 확신도, 즉 히트맵{" "}
                        <InlineMath math="\operatorname{sigmoid}(l)"/>의 색이 진해지는 정도다. <code>p_hit</code>이 0.6, 0.9,
                        0.99일 때 <InlineMath math="L = \log\frac{p}{1-p}"/>는 각각 0.4, 2.2, 4.6이다.
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "office01_tour"}]}
                run={runGridMapping}
                params={{p_hit: 0.9, x0: 5.875, y0: 4.375, theta_deg: 180}}
                chips={[{key: "p_hit", values: [0.6, 0.9, 0.99]}]}
                label={t(
                    "Grid mapping: the heat map shows sigmoid(log-odds). Drag to draw walls.",
                    "grid mapping: 색은 sigmoid(log-odds)를 나타낸다. 드래그하면 벽을 그릴 수 있다.",
                )}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    These are the repository's Python and C++ sources. Both perform the same operations in the same order,
                    and the sandbox above runs a TypeScript version of the same algorithm.
                </p>}
                ko={<p>
                    저장소의 Python·C++ 소스다. 두 구현은 같은 연산을 같은 순서로 수행하며, 위 sandbox는 같은 알고리즘을
                    TypeScript로 옮긴 것이다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/slam/filtering/grid_mapping.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/slam/filtering/grid_mapping.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/slam/filtering/grid_mapping.hpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/include/slam/filtering/grid_mapping.hpp`,
                            },
                            {
                                name: "cpp/src/filtering/grid_mapping.cpp",
                                code: cppSrc,
                                href: `${REPO}/blob/main/cpp/src/filtering/grid_mapping.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "Estimator sources from the repository. The demo driver and the trace format are in demos/ and core/.",
                    "저장소의 추정기 소스. 데모 드라이버와 trace 형식은 demos/와 core/에 있다.",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    H. P. Moravec, A. Elfes,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.1985.1087316" target="_blank" rel="noopener noreferrer">
                        <em>High Resolution Maps from Wide Angle Sonar</em>
                    </a>, Proc. IEEE Int.
                    Conf. on Robotics and Automation (ICRA), 116–121, 1985 — the grid map built from sonar readings that
                    led to the occupancy grid.
                </li>
                <li>
                    A. Elfes,{" "}
                    <a href="https://doi.org/10.1109/2.30720" target="_blank" rel="noopener noreferrer">
                        <em>Using Occupancy Grids for Mobile Robot Perception and Navigation</em>
                    </a>,
                    IEEE Computer 22(6):46–57, 1989 — the occupancy grid as a probabilistic map representation, with
                    independent cells.
                </li>
                <li>
                    S. Thrun, W. Burgard, D. Fox,{" "}
                    <a href="https://mitpress.mit.edu/9780262201629/probabilistic-robotics" target="_blank"
                       rel="noopener noreferrer">
                        <em>Probabilistic Robotics</em>
                    </a>,
                    MIT Press, 2005 — Ch. 9: the log-odds form and the general inverse sensor model, of which this page
                    uses the symmetric case.
                </li>
                <li>
                    S. Thrun,{" "}
                    <a href="https://doi.org/10.1023/A:1025584807625" target="_blank" rel="noopener noreferrer">
                        <em>Learning Occupancy Grid Maps with Forward Sensor Models</em>
                    </a>,
                    Autonomous Robots 15(2):111–127, 2003 — the failure of cell independence and a mapping method with
                    a forward model.
                </li>
                <li>
                    A. Hornung, K. M. Wurm, M. Bennewitz, C. Stachniss, W. Burgard,{" "}
                    <a href="https://doi.org/10.1007/s10514-012-9321-0" target="_blank" rel="noopener noreferrer">
                        <em>OctoMap: An Efficient Probabilistic 3D Mapping Framework Based on Octrees</em>
                    </a>,
                    Autonomous Robots 34(3):189–206, 2013 — clamping and its use for compression.
                </li>
            </ol>
        </>
    )
}

export default GridMapping
