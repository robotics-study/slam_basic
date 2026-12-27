import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import {SandboxScene} from "../../../components/panels/Sandbox";
import {runGridMapping} from "../../../libs/algorithms/grid-mapping";
import pyImpl from "../../../../../python/slam/filtering/grid_mapping.py?raw";
import cppImpl from "../../../../../cpp/include/slam/filtering/grid_mapping.hpp?raw";
import cppSrc from "../../../../../cpp/src/filtering/grid_mapping.cpp?raw";

const REPO = "https://github.com/robotics-study/slam_basic"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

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
                    (1985) and Elfes (1989); this page uses the log-odds form of Thrun's textbook. GMapping, in the
                    filter_based section, performs the same mapping along estimated poses.
                </p>}
                ko={<p>
                    histogram filter는 알려진 지도에서 로봇의 pose를 추정했다. 여기서는 pose가 <em>주어지고</em>
                    (선언된 start pose에 노이즈 없는 odometry를 적분한다) 지도가 미지수다. 셀마다 occupied일 확률(belief)을 숫자
                    하나로 저장하고, 빔이 그 셀을 지나거나 그 안에서 끝날 때마다 갱신한다. 셀들은 서로 독립이라고 가정한다.
                    덕분에 지도 전체의 joint posterior가 셀마다 하나씩의 스칼라 재귀로 나뉜다. occupancy grid는 Moravec·Elfes(1985)와
                    Elfes(1989)에서 나왔고, 이 페이지는 Thrun 교과서의 log-odds 형식을 따른다. filter_based 섹션의 GMapping은
                    같은 mapping을 추정한 pose 위에서 수행한다.
                </p>}
            />

            <h2>{t("Bayes Update of a Cell in Log-Odds", "셀별 Bayes update와 log-odds")}</h2>
            <T
                en={<>
                    <p>
                        A cell is a binary random variable, occupied or free. The general recursion applies to each cell
                        separately because of the independence assumption, and since the map is static there is no motion
                        term:
                    </p>
                    <BlockMath math="bel_t(m) = \eta\; p(z_t \mid m)\; bel_{t-1}(m)"/>
                    <p>
                        A product that is renormalized at every step becomes a sum in log space. Define the odds{" "}
                        <InlineMath math="o = bel/(1-bel)"/> and the <strong>log-odds</strong>{" "}
                        <InlineMath math="l = \log o"/>. Each observation is then a single addition, as proved below. The
                        prior is <InlineMath math="bel = 0.5"/>, that is <InlineMath math="l = 0"/>, and a cell counts as
                        occupied only if <InlineMath math="l > 0"/>. A cell no beam has reached keeps{" "}
                        <InlineMath math="l = 0"/> and is reported as <strong>unknown</strong>, not as occupied.
                    </p>
                </>}
                ko={<>
                    <p>
                        셀 하나는 occupied 또는 free의 값을 갖는 이진 확률변수다. 독립 가정 덕분에 일반적인 재귀를 셀마다 따로
                        적용할 수 있고, 지도는 움직이지 않으므로 운동 항이 없다.
                    </p>
                    <BlockMath math="bel_t(m) = \eta\; p(z_t \mid m)\; bel_{t-1}(m)"/>
                    <p>
                        매 스텝 정규화하는 곱셈은 로그 공간에서 덧셈이 된다. odds{" "}
                        <InlineMath math="o = bel/(1-bel)"/>와 그 로그인 <strong>log-odds</strong>{" "}
                        <InlineMath math="l = \log o"/>를 정의하면, 아래에서 증명하듯 관측 하나가 덧셈 한 번이 된다. prior는{" "}
                        <InlineMath math="bel = 0.5"/>, 즉 <InlineMath math="l = 0"/>이고, <InlineMath math="l > 0"/>인
                        셀만 occupied로 본다. 빔이 한 번도 닿지 않은 셀은 <InlineMath math="l = 0"/>으로 남는다. 이런 셀은 occupied로 세지 않고 <strong>unknown</strong>으로 둔다.
                    </p>
                </>}
            />
            <Proof title={t("Theorem (the update is an addition)", "정리 (갱신은 덧셈 한 번이다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> For a static binary cell and the likelihood ratio{" "}
                            <InlineMath math="\Lambda_t = p(z_t \mid occupied)/p(z_t \mid free)"/>, the odds
                            update is <InlineMath math="l_t = l_{t-1} + \log \Lambda_t"/>.
                        </p>
                        <p>
                            <strong>Proof.</strong> Write the recursion for both values of{" "}
                            <InlineMath math="m"/> and divide. The normalizer <InlineMath math="\eta"/> is the
                            same in both, so it cancels:
                        </p>
                        <BlockMath math="\frac{bel_t(1)}{bel_t(0)} = \frac{p(z_t \mid 1)}{p(z_t \mid 0)} \cdot \frac{bel_{t-1}(1)}{bel_{t-1}(0)},\qquad o_t = \Lambda_t\, o_{t-1}"/>
                        <p>
                            Taking the <InlineMath math="\log"/> of both sides gives{" "}
                            <InlineMath math="l_t = l_{t-1} + \log \Lambda_t"/>, and the normalizer never has to
                            be computed. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 변하지 않는 이진 셀과 likelihood ratio{" "}
                            <InlineMath math="\Lambda_t = p(z_t \mid occupied)/p(z_t \mid free)"/>에 대해 odds 갱신은{" "}
                            <InlineMath math="l_t = l_{t-1} + \log \Lambda_t"/>이다.
                        </p>
                        <p>
                            <strong>증명.</strong> <InlineMath math="m"/>의 두 값에 대해 재귀를 각각 쓰고 나눈다. 정규화
                            상수 <InlineMath math="\eta"/>는 양쪽에서 같으므로 약분된다.
                        </p>
                        <BlockMath math="\frac{bel_t(1)}{bel_t(0)} = \frac{p(z_t \mid 1)}{p(z_t \mid 0)} \cdot \frac{bel_{t-1}(1)}{bel_{t-1}(0)},\qquad o_t = \Lambda_t\, o_{t-1}"/>
                        <p>
                            양변에 <InlineMath math="\log"/>를 취하면{" "}
                            <InlineMath math="l_t = l_{t-1} + \log \Lambda_t"/>가 된다. 정규화 상수는 계산할 필요가 없다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("The Inverse Sensor Model", "Inverse Sensor Model")}</h2>
            <T
                en={<>
                    <p>
                        One scan point updates two kinds of cells. The cell where the beam <em>ended</em> is probably
                        occupied (probability <InlineMath math="p_{hit}"/>), and every cell the beam{" "}
                        <em>passed through</em> is probably free (probability <InlineMath math="p_{free}"/>). A beam that
                        hits nothing returns no point and updates nothing. This model does not use missed beams as evidence
                        of free space.
                    </p>
                    <p>
                        The implementation uses a symmetric inverse model,{" "}
                        <InlineMath math="p_{free} = p_{hit}"/>, so both updates have the same magnitude{" "}
                        <InlineMath math="L"/>. With the prior at 0.5, the inverse-model odds equal the likelihood ratio of
                        the theorem above:
                    </p>
                    <BlockMath math="L = \log \frac{p_{hit}}{1 - p_{hit}},\qquad l \mathrel{+}= +L \text{ (landing)},\qquad l \mathrel{-}= L \text{ (pass-through)}"/>
                    <Terms items={[
                        ["p_{hit}", <>the probability used by the symmetric inverse model. It should satisfy{" "}
                            <InlineMath math="p_{hit} > 0.5"/>; at 0.5 the increment is 0 and nothing is updated</>],
                        ["L", <>added when a beam ends in the cell, subtracted when it passes through. Hence{" "}
                            <InlineMath math="\operatorname{sign}(l) = \operatorname{sign}(\#hits - \#passes)"/>: the binary map does not depend on{" "}
                            <InlineMath math="p_{hit}"/>, only the confidence of each cell does</>],
                    ]}/>
                    <p>
                        Range noise sometimes makes a beam end one cell short of the wall. No special handling is needed.
                        Other beams pass through that free cell on their way to the wall and each subtracts{" "}
                        <InlineMath math="L"/>, so a few stray hits do not turn it into an occupied cell.
                    </p>
                </>}
                ko={<>
                    <p>
                        스캔 점 하나는 두 종류의 셀을 갱신한다. 빔이 <em>끝난</em> 셀은 occupied일 가능성이 높고(확률{" "}
                        <InlineMath math="p_{hit}"/>), 도중에 <em>지나간</em> 셀들은 free일 가능성이 높다(확률{" "}
                        <InlineMath math="p_{free}"/>). 아무것도 맞히지 못한 빔은 점을 내지 않으므로 갱신도 없다. 이 모델은
                        빗나간 빔을 free space의 증거로 쓰지 않는다.
                    </p>
                    <p>
                        구현은 <InlineMath math="p_{free} = p_{hit}"/>인 대칭 inverse sensor model을 쓴다. 그래서 두 갱신의
                        크기가 <InlineMath math="L"/>로 같다. prior가 0.5이면 inverse model의 odds가 위 정리의 likelihood ratio와
                        같으므로 다음 식이 나온다.
                    </p>
                    <BlockMath math="L = \log \frac{p_{hit}}{1 - p_{hit}},\qquad l \mathrel{+}= +L \text{ (landing)},\qquad l \mathrel{-}= L \text{ (pass-through)}"/>
                    <Terms items={[
                        ["p_{hit}", <>대칭 inverse model의 확률. <InlineMath math="p_{hit} > 0.5"/>여야 한다. 0.5이면 증분이 0이
                            되어 아무것도 갱신되지 않는다</>],
                        ["L", <>빔이 셀에서 끝나면 더하고 지나가면 뺀다. 따라서{" "}
                            <InlineMath math="\operatorname{sign}(l) = \operatorname{sign}(\#hits - \#passes)"/>이다. 이진 지도는{" "}
                            <InlineMath math="p_{hit}"/>에 의존하지 않고, 각 셀의 확신도만 달라진다</>],
                    ]}/>
                    <p>
                        거리 노이즈 때문에 빔이 벽보다 한 셀 앞에서 끝날 때도 있다. 따로 처리할 필요는 없다. 벽을 향해 그 자유
                        셀을 지나가는 다른 빔들이 매번 <InlineMath math="L"/>을 빼므로, 잘못 맞은 점 몇 개로는 occupied로 바뀌지
                        않는다.
                    </p>
                </>}
            />

            <h2>{t("Finding the Cells Along a Beam", "빔이 지나는 셀 찾기")}</h2>
            <T
                en={<p>
                    The cells crossed by a beam are found with the same DDA traversal the simulator uses for raycasting,
                    applied directly to the segment from the robot to the end point. Converting the end point back to an
                    angle and casting a ray again would be unnecessary and would lose the measured end position.{" "}
                    <InlineMath math="t_{max}"/> starts at the ray parameter of the next grid-line crossing and advances by{" "}
                    <InlineMath math="res/|d|"/>. An axis along which the segment does not move is never stepped, and a tie
                    steps in Y. Two boundary cases need a rule. A segment that starts outside the grid updates nothing. If
                    the traversal leaves the grid before reaching the end cell, the last cell inside the grid takes the hit.
                </p>}
                ko={<p>
                    빔이 지나는 셀은 시뮬레이터의 raycast와 같은 DDA 순회로 찾는다. 로봇에서 끝점까지의 선분에 직접 적용한다.
                    끝점을 다시 각도로 바꿔 광선을 새로 쏘면 불필요한 변환이 끼고, 측정된 끝 위치도 잃는다.{" "}
                    <InlineMath math="t_{max}"/>는 다음 grid line과 만나는 광선 파라미터에서 시작해{" "}
                    <InlineMath math="res/|d|"/>씩 늘어난다. 변화량이 0인 축으로는 이동하지 않고, 동률이면 Y축으로 이동한다.
                    경계에서는 두 가지 규칙이 있다. grid 밖에서 시작하는 선분은 아무것도 갱신하지 않는다. 끝 셀에 닿기 전에
                    grid를 벗어나면 grid 안의 마지막 셀이 hit을 받는다.
                </p>}
            />

            <h2>{t("Cells That Stay Unknown", "관측되지 않는 셀")}</h2>
            <T
                en={<>
                    <p>
                        A beam stops at the first occupied cell it enters. The inside of a thick wall and corners enclosed on
                        all sides are therefore never observed. Those cells keep the prior{" "}
                        <InlineMath math="l = 0"/> and remain unknown. This is why the demo's IoU stays below 1.
                    </p>
                    <p>
                        In this scenario the start pose equals the ground truth and the odometry noise is 0, so the pose
                        error is zero up to floating-point rounding. The remaining error in the map comes from range noise,
                        which can shift an end point by a cell. In real SLAM the pose drifts as well, the segments end in
                        the wrong places, and walls become blurred. The filter_based section deals with that by estimating
                        the pose together with the map.
                    </p>
                </>}
                ko={<>
                    <p>
                        빔은 처음 만난 occupied cell에서 멈춘다. 그래서 두꺼운 벽의 내부나 사방이 막힌 모서리는 관측되지 않는다. 이런
                        셀은 prior <InlineMath math="l = 0"/>을 유지하며 unknown으로 남는다. demo의 IoU가 1에 못 미치는 이유다.
                    </p>
                    <p>
                        이 시나리오에서는 start pose가 ground truth와 같고 odometry 노이즈가 0이므로, pose 오차는 부동소수점
                        반올림 수준이다. 지도에 남는 오차는 끝점을 한 셀 옮길 수 있는 거리 노이즈에서 온다. 실제 SLAM에서는
                        pose도 drift하므로 선분이 엉뚱한 곳에서 끝나고 벽이 번진다. filter_based 섹션에서는 pose를 지도와
                        함께 추정해 이 문제를 다룬다.
                    </p>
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
            </ol>
        </>
    )
}

export default GridMapping
