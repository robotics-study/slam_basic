import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import PageLink from "../../../components/PageLink";
import CodeTabs from "../../../components/CodeTabs";
import {SandboxScene} from "../../../components/panels/Sandbox";
import {runHistogramFilter} from "../../../libs/algorithms/histogram-filter";
import pyImpl from "../../../../../python/slam/filtering/histogram_filter.py?raw";
import cppImpl from "../../../../../cpp/include/slam/filtering/histogram_filter.hpp?raw";
import cppSrc from "../../../../../cpp/src/filtering/histogram_filter.cpp?raw";

const REPO = "https://github.com/robotics-study/slam_basic"

const HistogramFilter = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The histogram filter runs the recursive Bayes filter on a finite set of states. The pose is discretized
                    into cells × headings, each state holds one probability, and every entry is updated at every step.
                    No samples are drawn. The only approximation is the
                    discretization itself. Robot localization on such a grid of poses was developed in the 1990s
                    (Burgard et al., 1996), and Thrun, Burgard &amp; Fox's textbook presents it as grid localization, an
                    application of the histogram filter. The later algorithms on this site each relax one of its
                    assumptions: particle filters drop the finite state space, and landmark filters drop the grid.
                </p>}
                ko={<p>
                    histogram filter는 recursive Bayes filter를 유한한 상태 집합에서 그대로 계산한다. pose를 셀 × heading으로 이산화하고,
                    상태마다 확률 하나를 두고, 매 스텝 모든 상태를 갱신한다. sample은 뽑지 않는다.
                    근사는 이산화뿐이다. 이렇게 pose grid 위에서 로봇의 위치를 추정하는 방법은 1990년대에 나왔고
                    (Burgard et al., 1996), Thrun·Burgard·Fox 교과서는 이를 histogram filter를 적용한 grid
                    localization으로 소개한다. 이후의 알고리즘은 여기서 가정을 하나씩 완화한다. particle filter는 유한한
                    상태 공간을, landmark 필터는 grid를 버린다.
                </p>}
            />

            <T
                en={<>
                    <p>
                        <strong>Given</strong> are the map, the odometry <InlineMath math="u_t"/> and the scans{" "}
                        <InlineMath math="z_t"/>. <strong>Sought</strong> is the posterior over the pose, starting
                        from complete ignorance. The assumptions are the two of the recursive Bayes filter: the next
                        pose depends only on the current pose and the command, and the scan depends only on the
                        current pose. The Kalman filter solves the same problem in closed form, but only for linear
                        models with Gaussian noise and a single hypothesis. A robot that does not know which of
                        several similar places it is in has a belief with several maxima, and a table of probabilities
                        can represent that.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주어지는 것</strong>은 지도, odometry <InlineMath math="u_t"/>, 스캔 <InlineMath math="z_t"/>다.{" "}
                        <strong>구하는 것</strong>은 아무것도 모르는 상태에서 시작한 pose의 posterior다. 가정은 recursive Bayes filter의 두 가지다.
                        다음 pose는 현재 pose와 명령에만 의존하고, 스캔은 현재 pose에만 의존한다. Kalman filter는 같은 문제를 closed form으로 풀지만, 모델이
                        선형이고 노이즈가 Gaussian이며 가설이 하나일 때만 가능하다. 비슷한 장소 여럿 중 어디에 있는지 모르는 로봇의 belief에는 최댓값이 여러 개 있다. 확률의
                        표로는 이런 belief를 나타낼 수 있다.
                    </p>
                </>}
            />

            <h2>{t("Discretizing the Pose Space", "Pose 공간의 이산화")}</h2>
            <T
                en={<>
                    <p>
                        The state is a discretized pose. Position takes values in the free cells of the map, and heading
                        takes values on an angular lattice whose step equals the sensor's beam spacing{" "}
                        <InlineMath math="w"/>. A state is a pair <InlineMath math="s = (f, b)"/> of a free cell{" "}
                        <InlineMath math="f"/> and a lattice angle <InlineMath math="\theta_b = -\pi + b\,w"/>, and the
                        belief is a vector with one number per state. The robot cannot be inside a wall, so occupied
                        cells are not states and always have zero probability.
                    </p>
                </>}
                ko={<>
                    <p>
                        상태는 이산화한 pose다. 위치는 지도의 free cell 중 하나이고, heading은 센서의 빔 간격{" "}
                        <InlineMath math="w"/>와 같은 간격으로 나눈 각도 grid의 값이다. 상태는 free cell{" "}
                        <InlineMath math="f"/>와 grid 각도 <InlineMath math="\theta_b = -\pi + b\,w"/>의 쌍{" "}
                        <InlineMath math="s = (f, b)"/>이고, belief는 상태마다 숫자 하나를 담은 벡터다. 로봇은 벽 안에
                        있을 수 없으므로 occupied cell은 상태에 넣지 않는다. 그 확률은 항상 0이다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} p(x_t \in s \mid \cdot) = \int_s p(x_t \mid \cdot)\,dx_t, \qquad p(z_t \mid x_t \in s) \approx p(z_t \mid \hat x_s), \\[6pt] p(x_t \in s \mid u_t, x_{t-1} \in s') \approx p(x_t \in s \mid u_t, \hat x_{s'}) \end{gathered}"/>
            <Terms items={[
                ["s,\\ s'", t("new term: regions into which the pose space is divided, one per state", "새로 추가된 항. pose 공간을 나눈 영역. 상태마다 하나씩이다")],
                ["\\hat x_s", t("new term: representative pose of a region: the center of the cell and the lattice angle", "새로 추가된 항. 영역을 대표하는 pose. 셀의 중심과 grid 각도다")],
                ["u_t,\\ z_t", <T en={<>motion command and scan at time <InlineMath math="t"/></>} ko={<>시각 <InlineMath math="t"/>의 이동 명령과 스캔</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The two approximations replace every pose inside a region by its representative. They are good
                        when the likelihood and the motion model vary little within a region, and they are the only
                        approximations in this filter. With them the recursion becomes
                    </p>
                </>}
                ko={<>
                    <p>
                        두 근사는 영역 안의 모든 pose를 대표 pose로 바꾼다. likelihood와 motion model이 영역 안에서 거의 변하지 않으면 좋은 근사이고, 이 필터에
                        다른 근사는 없다. 이를 쓰면 재귀는 다음과 같이 된다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <BlockMath math="bel(x_t) = \eta\; p(z_t \mid x_t)\!\sum_{s' \in S} p(x_t \mid u_t, s')\, bel(s')"/>
                    <Terms items={[
                        ["S", "new term: the set of states: free cells times lattice angles"],
                        ["bel(s')", <>probability of state <InlineMath math="s'"/> after the previous step</>],
                        ["p(x_t \\mid u_t, s')", <>motion model: <InlineMath math="1 - p_{\text{slip}}"/> for the state reached by the command, <InlineMath math="p_{\text{slip}}"/> for staying</>],
                        ["p(z_t \\mid x_t),\\ \\eta", "likelihood of the scan and the normalizer"],
                    ]}/>
                    <p>
                        The integral of the general recursion has become a finite sum, which can be evaluated without
                        further approximation.
                    </p>
                    <p>
                        <strong>Predict</strong> moves the mass of every state by the commanded twist. The hypothesis at{" "}
                        <InlineMath math="(f, \theta_b)"/> is composed with <InlineMath math="u"/> and rounded back to
                        the lattice (nearest center, ties up). With probability{" "}
                        <InlineMath math="p_{\text{slip}}"/> the robot is assumed to have stayed where it was. This is
                        the only motion uncertainty in the model. Odometry noise much smaller than a cell disappears in
                        the rounding and has no effect on a discrete state.
                    </p>
                    <p>
                        <strong>Update</strong> multiplies the prior by the likelihood and renormalizes. One scan
                        multiplies hundreds of beam likelihoods, which would underflow, so the product is accumulated as
                        a sum of logs, and <InlineMath math="m = \max_s L(s)"/> is subtracted before exponentiating.
                    </p>
                </>}
                ko={<>
                    <BlockMath math="bel(x_t) = \eta\; p(z_t \mid x_t)\!\sum_{s' \in S} p(x_t \mid u_t, s')\, bel(s')"/>
                    <Terms items={[
                        ["S", "새로 추가된 항. 상태의 집합. free cell × grid 각도다"],
                        ["bel(s')", <>직전 스텝 뒤 상태 <InlineMath math="s'"/>의 확률</>],
                        ["p(x_t \\mid u_t, s')", <>motion model. 명령대로 도착한 상태는 <InlineMath math="1 - p_{\text{slip}}"/>, 제자리는 <InlineMath math="p_{\text{slip}}"/>이다</>],
                        ["p(z_t \\mid x_t),\\ \\eta", "스캔의 likelihood와 정규화 상수"],
                    ]}/>
                    <p>
                        일반적인 재귀의 적분이 유한 합으로 바뀌었다. 유한 합은 추가 근사 없이 계산할 수 있다.
                    </p>
                    <p>
                        <strong>Predict</strong>에서는 각 상태의 확률을 odometry 명령의 twist만큼 옮긴다.{" "}
                        <InlineMath math="(f, \theta_b)"/>에 있던 가설을 <InlineMath math="u"/>와 합성하고 가장 가까운
                        grid point로 반올림한다(동률이면 올림). 이때 <InlineMath math="p_{\text{slip}}"/>의 확률로 제자리에
                        남았다고 본다. 이 모델에서 운동의 불확실성은 이것뿐이다. 셀보다 훨씬 작은 odometry 노이즈는
                        반올림 과정에서 사라져 이산 상태에 영향을 주지 않는다.
                    </p>
                    <p>
                        <strong>Update</strong>에서는 prior에 likelihood를 곱하고 정규화한다. 스캔 하나에 빔 likelihood가 수백 개
                        곱해지므로 그대로 계산하면 underflow가 난다. 그래서 로그의 합으로 누적하고, 지수를 취하기 전에{" "}
                        <InlineMath math="m = \max_s L(s)"/>를 뺀다.
                    </p>
                </>}
            />

            <h3>{t("A Corridor with Five Cells", "셀 다섯 개짜리 복도")}</h3>
            <T
                en={<>
                    <p>
                        A robot stands in a corridor of five cells, numbered 0 to 4. There are doors at cells 0, 1 and
                        3. The sensor reports "door" with probability 0.8 at a door and 0.2 elsewhere. The robot sees
                        a door, moves one cell to the right (<InlineMath math="p_{\text{slip}} = 0.1"/>; at cell 4 it
                        stays), and sees a door again.
                    </p>
                </>}
                ko={<>
                    <p>
                        로봇이 셀 다섯 개(0–4)로 된 복도에 있다. 문은 셀 0, 1, 3에 있다. 센서는 문이 있는 셀에서 0.8, 없는 셀에서 0.2의 확률로 "문"이라고 알린다.
                        로봇은 문을 보고, 오른쪽으로 한 셀 이동하고(<InlineMath math="p_{\text{slip}} = 0.1"/>, 셀 4에서는 제자리에 남는다), 다시 문을
                        본다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("cell", "셀")}</th>
                    <th>0</th>
                    <th>1</th>
                    <th>2</th>
                    <th>3</th>
                    <th>4</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>prior</td>
                    <td>0.200</td>
                    <td>0.200</td>
                    <td>0.200</td>
                    <td>0.200</td>
                    <td>0.200</td>
                </tr>
                <tr>
                    <td>{t("after seeing a door", "문을 본 뒤")}</td>
                    <td>0.286</td>
                    <td>0.286</td>
                    <td>0.071</td>
                    <td>0.286</td>
                    <td>0.071</td>
                </tr>
                <tr>
                    <td>{t("after the move", "이동 뒤")}</td>
                    <td>0.029</td>
                    <td>0.286</td>
                    <td>0.264</td>
                    <td>0.093</td>
                    <td>0.329</td>
                </tr>
                <tr>
                    <td>{t("after seeing a door again", "문을 다시 본 뒤")}</td>
                    <td>0.051</td>
                    <td><strong>0.515</strong></td>
                    <td>0.119</td>
                    <td>0.167</td>
                    <td>0.148</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The first row is multiplied by 0.8 or 0.2 and divided by the sum 0.56. After the first
                        observation three cells are equally likely. For the move, cell 1 receives{" "}
                        <InlineMath math="0.9\cdot0.286"/> from cell 0 and keeps <InlineMath math="0.1\cdot0.286"/> of
                        its own. The second normalizer is 0.444. Cell 1 is now the most probable, because it is the
                        only door whose left neighbor is also a door. Neither observation could have shown this alone.
                        The motion links the two.
                    </p>
                </>}
                ko={<>
                    <p>
                        첫 행에 0.8 또는 0.2를 곱하고 합 0.56으로 나눈다. 첫 관측 뒤에는 세 셀의 확률이 같다. 이동할 때 셀 1은 셀 0에서{" "}
                        <InlineMath math="0.9\cdot0.286"/>을 받고 자기 확률의 <InlineMath math="0.1\cdot0.286"/>을 남긴다. 둘째 정규화
                        상수는 0.444다. 이제 셀 1의 확률이 가장 높다. 왼쪽 이웃에도 문이 있는 문은 셀 1뿐이기 때문이다. 관측 하나만으로는 알 수 없고, 이동이 두 관측을 이어 준
                        덕분에 알 수 있다.
                    </p>
                </>}
            />

            <h2>{t("Likelihood of a Beam Scan", "빔 스캔의 likelihood")}</h2>
            <T
                en={<>
                    <p>
                        The sensor fires beams and returns hit points in the robot frame. To get the likelihood of one
                        point <InlineMath math="z = (r, \beta)"/> given a state, first recover the beam index from the
                        bearing with the sensor's own rule,{" "}
                        <InlineMath math="j = \mathrm{round}((\beta + \tfrac{fov}{2})/w)"/>. Then compare the measured
                        range with the range beam <InlineMath math="j"/> would return if the robot were at state{" "}
                        <InlineMath math="s"/>. That expected range comes from a table built once at initialization, with
                        one DDA raycast per (free cell, lattice angle):
                    </p>
                    <BlockMath math="H[j][s] = R\big[f(s)\,\big]\big[(b + j - off) \bmod B\big],\qquad p(z \mid s) = \mathcal{N}(r;\, H[j][s],\, \sigma^2)"/>
                    <Terms items={[
                        ["H[j][s]", <>range that beam <InlineMath math="j"/> would return from state <InlineMath math="s"/></>],
                        ["r,\\ \\sigma", "measured range and standard deviation of the range noise"],
                        ["f(s),\\ b", "free cell of the state and index of its heading"],
                        ["R[f][k]", <>precomputed range from the center of cell <InlineMath math="f"/> along lattice angle <InlineMath math="\theta_k"/>; a miss stores the sentinel <InlineMath math="range_{max} + res"/></>],
                        ["B,\\ w,\\ off", <>lattice size <InlineMath math="B = 2\pi/w"/> and offset <InlineMath math="off\,w = fov/2"/>; the lattice is the beam grid extended to a full circle</>],
                        ["(b + j - off) \\bmod B", <>rotation written as index arithmetic: with heading <InlineMath math="b"/>, beam <InlineMath math="j"/> reads the entry at absolute angle <InlineMath math="\theta_b + \text{beam angle}"/></>],
                    ]}/>
                    <p>
                        <InlineMath math="H"/> needs no further raycasting; its entries are those of{" "}
                        <InlineMath math="R"/> rearranged by the rotation. A beam that hits nothing returns no point, so it
                        adds nothing to <InlineMath math="L"/>. The opposite case does count. If a point was observed but
                        the state predicts a miss, the residual is taken against the sentinel and the state receives a
                        large penalty. States that wrongly predict open space are ruled out this way.
                    </p>
                    <p>
                        The heading lattice uses the sensor's angular step so that the true pose can be represented
                        exactly. When the robot stands at a cell center and faces a lattice angle, its beams coincide with
                        the angles in the table, and the residual is range noise only. A coarser heading grid does not
                        have this property. With 20° bins, a beam at a grazing angle can hit an entirely different wall,
                        and even the state nearest to the truth predicts wrong ranges. For the same reason, beams,
                        fov_deg, range_max and sigma_range are not free parameters of the filter; they are taken from the
                        scenario's sensor. The Gaussian used here is one part of the beam model derived on the page{" "}
                        <PageLink slug="range_models"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        센서는 빔을 쏘아 맞은 점을 robot frame으로 돌려준다. 어떤 상태에서 점{" "}
                        <InlineMath math="z = (r, \beta)"/> 하나의 likelihood를 구하려면, 먼저 센서가 쓰는 것과 같은 규칙{" "}
                        <InlineMath math="j = \mathrm{round}((\beta + \tfrac{fov}{2})/w)"/>로 bearing에서 빔 번호를
                        되찾는다. 그리고 로봇이 상태 <InlineMath math="s"/>에 있을 때 빔 <InlineMath math="j"/>가 돌려줄
                        거리를 측정값과 비교한다. 이 예상 거리는 초기화할 때 (free cell, grid 각도)마다 DDA raycast를 한
                        번씩 해서 만들어 둔 표에서 읽는다.
                    </p>
                    <BlockMath math="H[j][s] = R\big[f(s)\,\big]\big[(b + j - off) \bmod B\big],\qquad p(z \mid s) = \mathcal{N}(r;\, H[j][s],\, \sigma^2)"/>
                    <Terms items={[
                        ["H[j][s]", <>상태 <InlineMath math="s"/>에서 빔 <InlineMath math="j"/>가 돌려줄 거리</>],
                        ["r,\\ \\sigma", "측정한 거리와 거리 노이즈의 표준편차"],
                        ["f(s),\\ b", "상태의 free cell과 heading의 인덱스"],
                        ["R[f][k]", <>미리 계산한 거리. 셀 <InlineMath math="f"/>의 중심에서 grid 각도 <InlineMath math="\theta_k"/>로 raycast한 값이며, miss이면 sentinel <InlineMath math="range_{max} + res"/>를 저장한다</>],
                        ["B,\\ w,\\ off", <>grid 크기 <InlineMath math="B = 2\pi/w"/>와 오프셋 <InlineMath math="off\,w = fov/2"/>. 빔 간격을 원 전체로 확장한 grid다</>],
                        ["(b + j - off) \\bmod B", <>회전을 인덱스 연산으로 쓴 것. heading이 <InlineMath math="b"/>이면 빔 <InlineMath math="j"/>는 절대각 <InlineMath math="\theta_b + \text{beam angle}"/>의 항목을 읽는다</>],
                    ]}/>
                    <p>
                        <InlineMath math="H"/>를 만드는 데 raycast는 더 필요하지 않다. <InlineMath math="R"/>의 값을 회전에
                        맞춰 다시 배열하면 된다. 아무것도 맞히지 못한 빔은 점을 내지 않으므로{" "}
                        <InlineMath math="L"/>에 더해지는 것도 없다. 반대 경우는 다르다. 점이 관측되었는데 상태가 miss를
                        예측하면 sentinel과의 차이가 residual이 되어 큰 penalty를 받는다. free space라고 잘못 예측한 상태는 이
                        penalty로 걸러진다.
                    </p>
                    <p>
                        heading grid를 센서의 각도 간격에 맞춘 것은 true pose를 오차 없이 표현하기 위해서다. 로봇이 셀
                        중심에서 grid 각도를 향하면 빔 방향이 표의 각도와 일치하고, residual에는 거리 노이즈만 남는다. 더 굵은
                        heading grid에서는 그렇지 않다. 20° 간격이라면 벽을 스치는 빔이 전혀 다른 벽에 맞을 수 있어서, 참값에
                        가장 가까운 상태조차 거리를 틀리게 예측한다. 같은 이유로 beams, fov_deg, range_max, sigma_range는
                        필터가 자유롭게 정하는 파라미터가 아니다. 시나리오의 센서 설정을 그대로 가져온다. 여기서 쓰는 Gaussian은{" "}
                        <PageLink slug="range_models"/> 페이지에서 유도하는 beam model의 한 성분이다.
                    </p>
                </>}
            />

            <h2>{t("The Error of the Discretization", "이산화 오차")}</h2>
            <T
                en={<>
                    <p>
                        The estimate cannot be better than the grid. Suppose the true position within a cell is
                        uniformly distributed. Reporting the center then makes an error with standard deviation
                    </p>
                </>}
                ko={<>
                    <p>
                        추정은 grid보다 정확할 수 없다. 셀 안에서 실제 위치가 균일하게 분포한다고 하자. 셀 중심을 추정값으로 내면 오차의 표준편차는 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="\sqrt{\frac1{res}\int_{-res/2}^{res/2} \xi^2\,d\xi} = \frac{res}{\sqrt{12}}"/>
            <Terms items={[
                ["res", t("new term: cell size (m)", "새로 추가된 항. 셀 크기(m)")],
                ["\\xi", t("new term: offset of the true position from the center of its cell", "새로 추가된 항. 실제 위치가 셀 중심에서 벗어난 거리")],
            ]}/>
            <T
                en={<>
                    <p>
                        For <InlineMath math="res = 0.5"/> m this is 0.144 m per axis, three times the odometry noise
                        of 0.05 m in the demo. The motion step has two errors of its own.
                    </p>
                    <ul>
                        <li>
                            <strong>Rounding.</strong> The composed pose is moved to the nearest cell center. If the
                            displacement is not a multiple of the cell size, every step adds an error of this order. A
                            displacement below half a cell is rounded to no motion at all, however often it is
                            repeated. A robot that moves 0.2 m per step on a 0.5 m grid would never leave its cell in
                            the prediction. The remedy is to accumulate odometry until the motion is comparable to a
                            cell, or to spread the mass over several neighboring cells in proportion to the overlap.
                        </li>
                        <li>
                            <strong>Likelihood at the center only.</strong> Between the center and the edge of a 0.5 m
                            cell the range to a wall changes by up to 0.25 m, five times the range noise{" "}
                            <InlineMath math="\sigma = 0.05"/> m. If the robot is not at a cell center, even the
                            correct state predicts ranges that are off by many standard deviations and may lose to a
                            wrong one. With a coarse grid <InlineMath math="\sigma"/> must therefore be enlarged to
                            about the size of the cell error.
                        </li>
                    </ul>
                    <p>
                        The scenarios on this page avoid both, as the lemma after the algorithm shows, so the small
                        errors of the demo are not typical of a real robot.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="res = 0.5"/> m이면 축마다 0.144 m이고, demo의 odometry 노이즈 0.05 m의 약 세 배다. 이동 단계에는 두
                        가지 오차가 더 있다.
                    </p>
                    <ul>
                        <li>
                            <strong>반올림.</strong> 합성한 pose를 가장 가까운 셀 중심으로 옮긴다. 변위가 셀 크기의 배수가 아니면 스텝마다 이 정도의 오차가 더해진다.
                            셀의 절반보다 작은 변위는 아무리 되풀이해도 움직이지 않은 것으로 반올림된다. 0.5 m grid에서 스텝마다 0.2 m씩 움직이는 로봇은 prediction에서
                            자기 셀을 결코 벗어나지 못한다. 움직임이 셀 크기와 비슷해질 때까지 odometry를 모으거나, 겹치는 비율에 따라 확률을 이웃한 여러 셀에 나누어 주면 된다.
                        </li>
                        <li>
                            <strong>중심에서만 계산하는 likelihood.</strong> 0.5 m 셀의 중심과 가장자리에서 벽까지의 거리는 최대 0.25 m 차이가 나며, 이는
                            거리 노이즈 <InlineMath math="\sigma = 0.05"/> m의 다섯 배다. 로봇이 셀 중심에 있지 않으면 올바른 상태조차 표준편차의 여러 배만큼
                            어긋난 거리를 예측해 틀린 상태에 질 수 있다. 그래서 grid가 성기면 <InlineMath math="\sigma"/>를 셀 오차 정도로 키워야 한다.
                        </li>
                    </ul>
                    <p>
                        이 페이지의 시나리오에서는 두 문제가 모두 생기지 않는다. 알고리즘 뒤의 보조정리에서 확인한다. 따라서 demo의 작은 오차가 실제 로봇에서도 나온다고 기대해서는 안
                        된다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li><strong>Exact within the discretization.</strong> For the discrete-state model, the recursion
                            computes the posterior itself. When the scenario also lies on the lattice, the estimate matches
                            ground truth to machine precision (<InlineMath math="ate_{rmse} \approx 10^{-16}"/> in the
                            first demo). All error comes from discretizing the state space.</li>
                        <li><strong>Deterministic.</strong> No random numbers are used, so the same input always gives
                            the same result.</li>
                        <li><strong>Cost.</strong> With <InlineMath math="|S| = N_{free} \cdot B"/> states, memory is{" "}
                            <InlineMath math="O(|S|)"/> for the belief, predict is <InlineMath math="O(|S|)"/> per step, and
                            update is <InlineMath math="O(K \cdot |S|)"/> for a scan of <InlineMath math="K"/> points. The
                            first demo map has about 37,000 states and up to 361 points per scan.</li>
                        <li><strong>Limit.</strong> The number of states grows exponentially with the state dimension. A
                            coarse 2D pose grid is already this large, and adding a single landmark to the state would
                            multiply it by the number of landmark positions. In higher dimensions one has to use samples
                            (particle filter) or a factored representation.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>이산화 범위 안에서는 정확하다.</strong> 이산 상태 모델에 대해 이 재귀는 posterior 자체를
                            계산한다. 시나리오까지 grid에 맞으면 추정값은 machine precision 수준으로 ground truth와
                            일치한다(첫 번째 demo에서 <InlineMath math="ate_{rmse} \approx 10^{-16}"/>). 오차는 모두 상태
                            공간을 이산화하는 데서 온다.</li>
                        <li><strong>결정적이다.</strong> 난수를 쓰지 않으므로 같은 입력에는 항상 같은 결과가 나온다.</li>
                        <li><strong>비용.</strong> 상태가 <InlineMath math="|S| = N_{free} \cdot B"/>개일 때 belief의 메모리는{" "}
                            <InlineMath math="O(|S|)"/>, predict는 스텝당 <InlineMath math="O(|S|)"/>, update는 점{" "}
                            <InlineMath math="K"/>개짜리 스캔에 <InlineMath math="O(K \cdot |S|)"/>다. 첫 번째 demo 지도에는
                            상태가 약 37,000개 있고, 스캔 하나에 점이 최대 361개 들어온다.</li>
                        <li><strong>한계.</strong> 상태 수는 차원에 대해 지수적으로 늘어난다. 굵은 grid의 2D pose만으로도
                            이 정도인데, 상태에 landmark를 하나만 추가해도 landmark가 놓일 수 있는 위치 수만큼 곱해진다.
                            차원이 높아지면 sample(particle filter)이나 분해된 표현을 써야 한다.</li>
                    </ul>
                </>}
            />

            <T
                en={<>
                    <p>
                        The table shows how the number of states depends on the map and the grid. Memory is given for
                        8 bytes per state.
                    </p>
                </>}
                ko={<>
                    <p>
                        표는 상태 수가 지도와 grid에 따라 어떻게 달라지는지 보여 준다. 메모리는 상태마다 8바이트로 계산했다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("map", "지도")}</th>
                    <th>grid</th>
                    <th>{t("states", "상태 수")}</th>
                    <th>{t("memory", "메모리")}</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>corridor01 (demo)</td>
                    <td>0.5 m, 1°</td>
                    <td>37,080</td>
                    <td>0.3 MB</td>
                </tr>
                <tr>
                    <td>corridor02 (demo)</td>
                    <td>0.5 m, 1°</td>
                    <td>51,840</td>
                    <td>0.4 MB</td>
                </tr>
                <tr>
                    <td>20 × 20 m</td>
                    <td>0.5 m, 1°</td>
                    <td>576,000</td>
                    <td>4.6 MB</td>
                </tr>
                <tr>
                    <td>20 × 20 m</td>
                    <td>0.1 m, 1°</td>
                    <td>14,400,000</td>
                    <td>115 MB</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The time grows faster than the memory looks: at 0.1 m, one scan of 361 points requires about{" "}
                        <InlineMath math="5\cdot10^9"/> evaluations. Practical systems therefore use few beams, update
                        only states whose probability exceeds a small threshold, or search a coarse grid first and
                        refine the promising regions.
                    </p>
                </>}
                ko={<>
                    <p>
                        메모리보다 시간이 더 문제다. 0.1 m grid에서 점 361개짜리 스캔 하나를 반영하려면 약 <InlineMath math="5\cdot10^9"/>번을 계산해야
                        한다. 실제 시스템에서는 빔을 적게 쓰거나, 확률이 작은 threshold를 넘는 상태만 갱신하거나, 성긴 grid에서 먼저 찾고 유망한 영역만 세분한다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The filter consists of initialization, predict, update and the pose estimate.
                </p>}
                ko={<p>
                    필터는 초기화, predict, update, pose 추정값 계산의 네 단계로 이루어진다.
                </p>}
            />
            <Pseudocode code={`init:  for every free cell f, lattice angle θ_k = −π + k·w:                 # 1
           R[f][k] ← raycast(center(f), θ_k)      miss → range_max + res
           bel[s] ← 1/|S| for all s                          uniform prior

predict(u):                                                                # 2
    for every state s = (f, b) with bel[s] ≠ 0:
        q ← quantize( compose((center(f), θ_b), u) )                       # 3
        new[q] += (1 − p_slip) · bel[s]     occupied/off-grid target → no move
        new[s] += p_slip · bel[s]
    bel ← new

update(z₁ … z_K):                                                          # 4
    for every point (r, β) of the scan, in order:
        j ← clamp(round((β + half)/w), 0, beams − 1)
        L[s] += −½ · ((r − H[j][s])/σ)²      for every state s             # 5
    m ← max_s L(s);   bel′(s) ∝ bel(s) · exp(L(s) − m)                     # 6

estimate: x̂ = Σ_s bel(s)·center(f(s))                                       # 7
         θ̂ = lattice angle of the largest heading-bin marginal (first max wins)
         σ's = population standard deviations over the belief`}/>
            <T
                en={<ol>
                    <li><strong>Init.</strong> One DDA raycast per free-cell center and lattice angle builds{" "}
                        <InlineMath math="R"/>. The prior is uniform over all{" "}
                        <InlineMath math="N_{free} \cdot B"/> states. The lattice must line up with the beams
                        (<InlineMath math="B\,w = 2\pi"/>, <InlineMath math="off\,w = fov/2"/>), and the code asserts
                        this.</li>
                    <li><strong>Predict.</strong> Each state's mass is pushed forward to the state it moves to, so no
                        inverse motion model is needed.</li>
                    <li>If the target cell is occupied or outside the grid, the position stays and only the heading
                        rotates.</li>
                    <li><strong>Update.</strong> For each observed point, the bearing gives the beam index{" "}
                        <InlineMath math="j"/>.</li>
                    <li>The Gaussian log-likelihood of the point is added to every state.</li>
                    <li>The maximum is subtracted before exponentiating, then the belief is normalized. If every product
                        still underflows to zero, because the belief has collapsed onto states the scan contradicts, the
                        belief is left unchanged.</li>
                    <li><strong>Pose estimate.</strong> Position is the belief-weighted mean of the cell centers. Heading is the
                        bin with the largest marginal probability, the first one in case of a tie. The standard deviations
                        are computed from the same table.</li>
                </ol>}
                ko={<ol>
                    <li><strong>Init.</strong> free cell 중심과 grid 각도마다 DDA raycast를 한 번씩 해서{" "}
                        <InlineMath math="R"/>을 만든다. prior는 <InlineMath math="N_{free} \cdot B"/>개 상태에 균일하다.
                        grid가 빔과 맞아야 하므로(<InlineMath math="B\,w = 2\pi"/>, <InlineMath math="off\,w = fov/2"/>)
                        코드에서 assert로 확인한다.</li>
                    <li><strong>Predict.</strong> 각 상태의 확률을 이동한 상태로 보낸다. inverse motion model은 필요 없다.</li>
                    <li>도착할 셀이 occupied이거나 grid 밖이면 위치는 그대로 두고 heading만 회전한다.</li>
                    <li><strong>Update.</strong> 관측된 점마다 bearing에서 빔 번호 <InlineMath math="j"/>를 구한다.</li>
                    <li>그 점의 Gaussian log-likelihood를 모든 상태에 더한다.</li>
                    <li>지수를 취하기 전에 최댓값을 빼고 정규화한다. belief가 스캔과 모순되는 상태에 몰려 있어 모든 곱이
                        0으로 underflow하면 belief를 바꾸지 않는다.</li>
                    <li><strong>Pose estimate.</strong> 위치는 셀 중심을 belief로 가중 평균한 값이다. heading은 marginal probability가 가장 큰
                        bin의 각도이며, 동률이면 앞의 것을 고른다. 표준편차도 같은 표에서 계산한다.</li>
                </ol>}
            />

            <h2>{t("Exactness on the Discrete Model", "이산 모델에서 posterior가 정확한 이유")}</h2>
            <T
                en={<p>
                    Two statements explain why the first demo converges to machine precision and why the second one
                    converges again once its ambiguity is resolved. The first is that the recursion computes the true
                    posterior of the discrete model. The second is that, in these scenarios, the discrete model also
                    describes the true motion without error, because the headings lie on the lattice and the odometry
                    noise is much smaller than a cell.
                </p>}
                ko={<p>
                    첫 번째 demo가 machine precision까지 수렴하고 두 번째 demo가 모호성이 풀린 뒤 다시 수렴하는 이유는 두
                    가지다. 첫째, 재귀는 이산 모델의 posterior를 근사 없이 계산한다. 둘째, 이 시나리오들에서는 heading이
                    grid 위에 있고 odometry 노이즈가 셀보다 훨씬 작아서, 이산 모델이 실제 움직임도 오차 없이 나타낸다.
                </p>}
            />
            <Proof title={t("Theorem (the recursion is the posterior)", "정리 (재귀는 posterior를 계산한다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> If{" "}
                            <InlineMath math="bel_0"/> is uniform over{" "}
                            <InlineMath math="S = \{(\text{free cell}, \theta_b)\}"/> and every step applies
                            the predict/update pair above, then after step{" "}
                            <InlineMath math="t"/>, <InlineMath math="bel_t(s) = p(x_t = s \mid z_{1:t}, u_{1:t})"/>{" "}
                            for every state.
                        </p>
                        <p>
                            <strong>Proof by induction.</strong> At <InlineMath math="t = 0"/> both sides are{" "}
                            <InlineMath math="1/|S|"/>. Assume the claim at <InlineMath math="t-1"/>. Predict
                            distributes each state's mass over its successors:
                        </p>
                        <BlockMath math="\tilde{bel}_t(q) = \sum_{s} p(x_t = q \mid u_t, x_{t-1} = s)\, bel_{t-1}(s)"/>
                        <Terms items={[
                            ["\\tilde{bel}_t(q)", <>new term: probability of state <InlineMath math="q"/> after the prediction</>],
                            ["s", <>a state at time <InlineMath math="t - 1"/></>],
                        ]}/>
                        <p>
                            By the law of total probability this equals{" "}
                            <InlineMath math="p(x_t = q \mid z_{1:t-1}, u_{1:t})"/>. Update then multiplies
                            by the likelihood and renormalizes, which is Bayes' rule on a discrete space:
                        </p>
                        <BlockMath math="bel_t(q) = \frac{p(z_t \mid x_t = q)\;\tilde{bel}_t(q)}{\sum_{q'} p(z_t \mid x_t = q')\,\tilde{bel}_t(q')} = p(x_t = q \mid z_{1:t}, u_{1:t})"/>
                        <Terms items={[
                            ["\\tilde{bel}_t(q),\\ bel_t(q)", <>probability of state <InlineMath math="q"/> before and after the scan is used</>],
                            ["q'", "summation index over all states"],
                        ]}/>
                        <p>
                            Subtracting <InlineMath math="m"/> in log space scales the numerator and the denominator by the
                            same factor, so it does not change the ratio.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> <InlineMath math="bel_0"/>이{" "}
                            <InlineMath math="S = \{(\text{free cell}, \theta_b)\}"/> 위에서 균일하고 매 스텝 위의
                            predict/update를 적용하면, 스텝 <InlineMath math="t"/> 이후 모든 상태에 대해{" "}
                            <InlineMath math="bel_t(s) = p(x_t = s \mid z_{1:t}, u_{1:t})"/>가 성립한다.
                        </p>
                        <p>
                            <strong>증명(귀납법).</strong> <InlineMath math="t = 0"/>에서는 양변이 모두{" "}
                            <InlineMath math="1/|S|"/>이다. <InlineMath math="t-1"/>에서 성립한다고 가정하자.
                            predict는 각 상태의 확률을 다음 상태들에 분배한다.
                        </p>
                        <BlockMath math="\tilde{bel}_t(q) = \sum_{s} p(x_t = q \mid u_t, x_{t-1} = s)\, bel_{t-1}(s)"/>
                        <Terms items={[
                            ["\\tilde{bel}_t(q)", <>새로 추가된 항. prediction 뒤 상태 <InlineMath math="q"/>의 확률</>],
                            ["s", <>시각 <InlineMath math="t - 1"/>의 상태</>],
                        ]}/>
                        <p>
                            law of total probability에 따라 이 값은{" "}
                            <InlineMath math="p(x_t = q \mid z_{1:t-1}, u_{1:t})"/>와 같다. 이어서 update는 likelihood를
                            곱하고 정규화한다. 이산 공간에서의 Bayes 정리다.
                        </p>
                        <BlockMath math="bel_t(q) = \frac{p(z_t \mid x_t = q)\;\tilde{bel}_t(q)}{\sum_{q'} p(z_t \mid x_t = q')\,\tilde{bel}_t(q')} = p(x_t = q \mid z_{1:t}, u_{1:t})"/>
                        <Terms items={[
                            ["\\tilde{bel}_t(q),\\ bel_t(q)", <>스캔을 반영하기 전과 후의 상태 <InlineMath math="q"/>의 확률</>],
                            ["q'", "모든 상태에 대한 합의 인덱스"],
                        ]}/>
                        <p>
                            로그 공간에서 <InlineMath math="m"/>을 빼면 분자와 분모에 같은 배율이 곱해지므로 비는 변하지
                            않는다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Lemma (quantization introduces no error here)", "보조정리 (이 시나리오에서는 양자화 오차가 생기지 않는다)")}>
                <T
                en={<>
                    <p>
                        The scenario places waypoints on cell centers, moves by whole lattice steps, and uses{" "}
                        <InlineMath math="\sigma_\theta = 0"/> for the heading noise. The position noise has a standard
                        deviation of 0.05 m against a cell size of 0.5 m, so it stays below half a cell. Take a
                        hypothesis at the true state and apply the commanded twist. The true motion ends at a cell center,
                        and the noise (<InlineMath math="< res/2"/>) is not enough to round to a different cell. The heading
                        is a lattice point already. The hypothesis therefore lands on the next true state. The only other
                        transition in the model is slip, and the residuals at the true state contain range noise only, so
                        quantization adds no error to the estimate. <InlineMath math="\blacksquare"/>
                    </p>
                </>}
                ko={<>
                    <p>
                        시나리오는 waypoint를 셀 중심에 두고, grid 간격의 정수배만큼 움직이며, heading 노이즈는{" "}
                        <InlineMath math="\sigma_\theta = 0"/>이다. 위치 노이즈의 표준편차는 0.05 m로 셀 크기 0.5 m에 비해
                        작아서 셀 절반을 넘지 않는다. true state에 있는 가설에 명령받은 twist를 적용한다. 실제 이동의 끝은 셀
                        중심이고, 노이즈(<InlineMath math="< res/2"/>)는 다른 셀로 반올림될 만큼 크지 않다. heading은 이미
                        grid point이다. 따라서 가설은 다음 true state에 도착한다. 모델에 있는 다른 전이는 slip뿐이고 true state의
                        residual에는 거리 노이즈만 있으므로, 양자화가 추정에 더하는 오차는 없다. <InlineMath math="\blacksquare"/>
                    </p>
                </>}
            />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The sandbox below runs the filter in your browser. Drag cells to draw or erase walls. The scans
                        change and the estimator runs again from step 0. There are two presets:
                    </p>
                    <ul>
                        <li><code>corridor01_back_and_forth</code>: the pillars are unevenly spaced, so the scan looks
                            different from every position. The first scan already moves the uniform prior onto the true
                            cell, and the estimate then follows ground truth to machine precision
                            (<InlineMath math="ate_{rmse} \approx 10^{-16}"/>).</li>
                        <li><code>corridor02_ambiguous</code>: four identical baffles stand 4 cells apart, and the 2.6 m
                            range does not reach the second-nearest one. Three positions therefore produce the same scan.
                            At step 0 the belief is split equally over three cells, and the position estimate is their{" "}
                            <em>mean</em>, which is not the true position. The ambiguity lasts while the robot sees only
                            the periodic part and is resolved when asymmetric structure comes into range. In the open room
                            at the end, nothing is within <InlineMath math="range_{max}"/> and the belief spreads
                            again.</li>
                    </ul>
                    <p>
                        The chip changes <code>p_slip</code>, the motion uncertainty. Its effect shows in the second preset.
                        At 0, a belief that has collapsed to one cell stays there. At 0.1, slip keeps moving some
                        probability to neighboring cells, so the belief spreads in the open room and needs new observations
                        to converge again.
                    </p>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 이 필터를 브라우저에서 실행한다. 셀을 드래그해 벽을 그리거나 지우면 스캔이 바뀌고
                        추정이 스텝 0부터 다시 돈다. 프리셋은 두 가지다.
                    </p>
                    <ul>
                        <li><code>corridor01_back_and_forth</code>: 기둥 간격이 일정하지 않아 위치마다 스캔이 다르게
                            보인다. 균일했던 prior가 첫 스캔만으로 true cell에 모이고, 이후 추정은 machine precision 수준으로
                            ground truth를 따라간다(<InlineMath math="ate_{rmse} \approx 10^{-16}"/>).</li>
                        <li><code>corridor02_ambiguous</code>: 똑같은 칸막이 4개가 4셀 간격으로 서 있고, 측정 거리 2.6 m로는
                            두 번째로 가까운 칸막이까지 닿지 않는다. 그래서 세 위치에서 같은 스캔이 나온다. 스텝 0에서 belief는
                            세 셀에 똑같이 나뉘고, 위치 추정값은 세 셀의 <em>평균</em>이 되어 실제 위치와 다르다. 모호성은
                            로봇이 주기적인 구간만 보는 동안 계속되다가 비대칭 구조가 측정 거리에 들어오면 풀린다. 끝의 열린
                            공간에서는 <InlineMath math="range_{max}"/> 안에 아무것도 없어 belief가 다시 퍼진다.</li>
                    </ul>
                    <p>
                        칩으로 바꿀 수 있는 값은 운동의 불확실성인 <code>p_slip</code>이다. 효과는 두 번째 프리셋에서 보인다.
                        0이면 한 셀로 모인 belief가 그대로 유지된다. 0.1이면 slip이 확률 일부를 이웃 셀로 계속 옮기므로, 열린
                        공간에서 belief가 퍼지고 새 관측이 들어와야 다시 모인다.
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "corridor01_back_and_forth"}, {name: "corridor02_ambiguous"}]}
                run={runHistogramFilter}
                params={{p_slip: 0.1, beams: 361, fov_deg: 360, range_max: 6, sigma_range: 0.05}}
                chips={[{key: "p_slip", values: [0, 0.1, 0.5]}]}
                label={t(
                    "Histogram filter: the heat map shows the belief summed over heading for each cell. Drag to draw walls.",
                    "histogram filter: 색은 셀별 belief(heading에 대해 합한 값)를 나타낸다. 드래그하면 벽을 그릴 수 있다.",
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
                                name: "python/slam/filtering/histogram_filter.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/slam/filtering/histogram_filter.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/slam/filtering/histogram_filter.hpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/include/slam/filtering/histogram_filter.hpp`,
                            },
                            {
                                name: "cpp/src/filtering/histogram_filter.cpp",
                                code: cppSrc,
                                href: `${REPO}/blob/main/cpp/src/filtering/histogram_filter.cpp`,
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
                    W. Burgard, D. Fox, D. Hennig, T. Schmidt,{" "}
                    <a href="https://cdn.aaai.org/AAAI/1996/AAAI96-133.pdf" target="_blank" rel="noopener noreferrer">
                        <em>Estimating the Absolute Position of a Mobile Robot Using Position Probability Grids</em>
                    </a>,
                    Proc. AAAI, 896–901, 1996 — localization with a probability for every cell of a discretized pose space.
                </li>
                <li>
                    S. Thrun, W. Burgard, D. Fox,{" "}
                    <a href="https://mitpress.mit.edu/9780262201629/probabilistic-robotics" target="_blank"
                       rel="noopener noreferrer">
                        <em>Probabilistic Robotics</em>
                    </a>,
                    MIT Press, 2005 — the recursive Bayes filter (Ch. 2), the histogram filter (Ch. 4) and grid
                    localization (Ch. 8).
                </li>
            </ol>
        </>
    )
}

export default HistogramFilter
