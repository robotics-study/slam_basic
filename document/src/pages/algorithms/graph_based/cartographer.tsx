import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {inWorker} from "../../../libs/graphEngines";
import {ParamValue} from "../../../libs/trace/types";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import {SandboxScene} from "../../../components/panels/Sandbox";
import ClosureSearchDemo from "../../../components/panels/graph/ClosureSearchDemo";
import pyImpl from "../../../../../python/slam/graph_based/cartographer.py?raw";
import pySubmap from "../../../../../python/slam/graph_based/submap.py?raw";
import pySearch from "../../../../../python/slam/graph_based/branch_and_bound.py?raw";
import cppImpl from "../../../../../cpp/src/graph_based/cartographer.cpp?raw";
import cppHeader from "../../../../../cpp/include/slam/graph_based/cartographer.hpp?raw";
import cppSubmap from "../../../../../cpp/src/graph_based/submap.cpp?raw";
import cppSearch from "../../../../../cpp/src/graph_based/branch_and_bound.cpp?raw";

const PSEUDOCODE = `function Update(odometry u_t, scan z_t):
    x_t = Match(z_t, older active submap, start = x_{t-1} (+) u_t)       # 1
    if the newer active submap has n scans: start a submap at x_t       # 2
    for each active submap i:
        insert z_t at x_t
        add the edge (i, t, x_i^{-1} x_t)
    for each finished submap i near x_t, left long ago:                  # 3
        xi = BranchAndBound(z_t, submap i, window around x_i^{-1} x_t)
        if xi was found: add the loop closure (i, t, Match(z_t, i, xi))
    if the older active submap has 2n scans: finish it, compute M^0..M^H  # 4

function Finalize():
    solve the pose graph, Huber loss on the loop closures               # 5
    draw the map again with the corrected poses

function BranchAndBound(scan, submap, window):
    best = K * s_min                                                    # 6
    stack = all nodes of height H in the window, largest bound on top
    while stack is not empty:
        c = pop(stack)
        if B(c) <= best: continue                                       # 7
        if height(c) = 0: best = B(c), result = c
        else: push the four children of c, largest bound on top         # 8
    return result, or nothing if no candidate exceeded K * s_min`

const PARAMS: Record<string, ParamValue> = {
    x0: 1.875, y0: 1.375, theta_deg: 90, sigma_xy: 0.05, sigma_theta: 0.035, resolution: 0.15, submap_half_extent: 14,
    submap_scans: 10, p_hit: 0.7, p_miss: 0.4, match_sigma: 0.3, close_loops: true, loop_radius: 2, loop_min_gap: 20,
    window_xy: 1, window_theta: 0.35, branch_depth: 4, min_score: 0.6, submap_sigma_xy: 0.03, submap_sigma_theta: 0.01,
    loop_sigma_xy: 0.05, loop_sigma_theta: 0.02, huber_threshold: 7.815, max_iterations: 30, step_tolerance: 1e-6,
}

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const runLive = inWorker("cartographer")

const CartographerPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Cartographer (Hess, Kohler, Rapp &amp; Andor, 2016) builds a map from laser scans without landmarks. The front
                    end collects consecutive scans in small maps, called submaps. The back end corrects the poses with a
                    pose graph whose loop closures come from a search of the scans in past submaps. This page derives the
                    matching of a scan, the search and the proof that the search finds the best candidate.
                </p>}
                ko={<p>
                    Cartographer(Hess, Kohler, Rapp &amp; Andor, 2016)는 landmark 없이 레이저 스캔으로 지도를 만든다. front end는 연속된 스캔을 submap이라는 작은 지도에
                    모은다. back end는 새 스캔을 과거의 submap에서 찾아 loop closure를 만들고 pose graph로 pose를 보정한다. 이 페이지에서는 스캔을 맞추는 방법과 탐색
                    방법을 유도하고, 탐색이 가장 좋은 후보를 찾는다는 것을 증명한다.
                </p>}
            />

            <h2>{t("Submaps", "Submap")}</h2>
            <T
                en={<p>
                    <strong>Given</strong> are odometry <InlineMath math="u_{1:T}"/> and scans <InlineMath math="z_{0:T}"/>.{" "}
                    <strong>Sought</strong> are the poses <InlineMath math="x_{0:T}"/> and the map.{" "}
                    <PageLink slug="gmapping"/> keeps several complete maps and selects among them. Cartographer keeps one
                    trajectory, but the map is made of rigid pieces. A submap contains <InlineMath math="2n"/> consecutive scans,
                    and a new one starts every <InlineMath math="n"/> scans, so two submaps are active at a time and
                    neighbors share half of their scans. Inside such a short piece the drift is small. The frame of a submap is the pose of
                    its first scan. When the back end corrects this pose, the submap moves as a whole and its content stays
                    valid.
                </p>}
                ko={<p>
                    <strong>주어진 것</strong>은 odometry <InlineMath math="u_{1:T}"/>와 스캔 <InlineMath math="z_{0:T}"/>다. <strong>구하는 것</strong>은 pose{" "}
                    <InlineMath math="x_{0:T}"/>와 지도다. <PageLink slug="gmapping"/>에서는 완전한 지도를 여러 개 두고 그중에서 고른다. Cartographer에서는 trajectory를 하나만 두는
                    대신 지도를 submap으로 나눈다. submap 하나에는 연속된 스캔 <InlineMath math="2n"/>개가 들어가고, <InlineMath math="n"/>개마다 새 submap을
                    시작한다. 따라서 활성 submap은 항상 두 개 이하이고 이웃한 submap은 스캔의 절반을 공유한다. 이렇게 짧은 구간에서는 drift가 작다. submap의 좌표계는 첫 스캔의
                    pose다. back end가 이 pose를 보정하면 submap 전체가 함께 움직이며, 안의 내용은 바뀌지 않는다.
                </p>}
            />
            <T
                en={<p>
                    A submap is a grid of probabilities. The cell of an end point is a hit, and the other cells on the beam are
                    misses. Every cell is updated at most once per scan, by multiplying its odds:
                </p>}
                ko={<p>
                    submap은 확률을 저장한 grid다. 끝점이 들어온 셀은 hit이고, 빔이 지나간 나머지 셀은 miss다. 셀은 스캔마다 최대 한 번, odds를 곱해 갱신한다.
                </p>}
            />
            <BlockMath math="M_{\text{new}} = \operatorname{clamp}\Bigl(\operatorname{odds}^{-1}\bigl(\operatorname{odds}(M_{\text{old}})\cdot \operatorname{odds}(p)\bigr)\Bigr), \qquad \operatorname{odds}(p) = \frac{p}{1-p}"/>
            <Terms items={[
                ["M_{\\text{old}},\\ M_{\\text{new}}", t("probability of the cell that it is occupied, before and after the update", "셀이 occupied일 확률. 갱신하기 전과 후")],
                ["p", t("0.7 for a hit and 0.4 for a miss", "hit이면 0.7, miss이면 0.4")],
                ["\\operatorname{clamp}", t("restriction to [0.1, 0.97], so that a cell can still change after many scans", "[0.1, 0.97]로 제한한다. 스캔이 많이 쌓인 뒤에도 셀의 값이 바뀔 수 있다")],
            ]}/>
            <T
                en={<p>
                    This is the log-odds update of the page <PageLink slug="grid_mapping"/>. Two hits raise a cell from 0.5 to
                    0.7 and 0.845, and a miss lowers it to 0.784. A cell that no beam has reached counts as 0.1 in the
                    matching below.
                </p>}
                ko={<p>
                    <PageLink slug="grid_mapping"/> 페이지의 log-odds 갱신과 같은 식이다. 셀의 확률은 hit 두 번에 0.5에서 0.7, 0.845로 커지고, 이어서 miss가 한 번 있으면
                    0.784로 작아진다. 아래의 matching에서는 빔이 닿지 않은 셀의 확률을 0.1로 본다.
                </p>}
            />

            <h2>{t("Matching a Scan to a Submap", "스캔을 submap에 맞추기")}</h2>
            <T
                en={<p>
                    The new pose is the one that puts the end points on cells with a high probability, while it stays close to the
                    odometry. In the frame of the submap this is a nonlinear least squares problem with three unknowns:
                </p>}
                ko={<p>
                    새 pose는 끝점들이 확률이 높은 셀에 놓이면서 odometry에서도 멀지 않은 pose다. submap의 좌표계에서 미지수가 세 개인 nonlinear least squares 문제가
                    된다.
                </p>}
            />
            <BlockMath math="\xi^* = \arg\min_\xi\ \frac{1}{\sigma_m^2}\sum_{k=1}^{K} \bigl(1 - M_{\text{smooth}}(T_\xi h_k)\bigr)^2 + (\xi - \hat\xi)^\top \Omega_u\, (\xi - \hat\xi)"/>
            <Terms items={[
                ["\\xi = (x, y, \\theta)", t("pose of the scan in the frame of the submap", "submap 좌표계에서 스캔의 pose")],
                ["h_k,\\ K", t("end points in the robot frame and their number", "로봇 좌표계의 끝점과 그 개수")],
                ["T_\\xi", <T en={<>transformation by the pose: <InlineMath math="T_\xi h = R_\theta h + (x, y)"/></>} ko={<>pose에 따른 변환. <InlineMath math="T_\xi h = R_\theta h + (x, y)"/></>}/>],
                ["M_{\\text{smooth}}", t("bicubic interpolation of the probabilities between the cell centers", "셀 중심의 확률을 bicubic으로 보간한 함수")],
                ["\\sigma_m", t("weight of the scan against the odometry, 0.3", "odometry에 대한 스캔의 weight를 정하는 값. 0.3이다")],
                ["\\hat\\xi,\\ \\Omega_u", t("pose predicted by the odometry, and the information of the odometry", "odometry로 예측한 pose와 odometry의 information")],
            ]}/>
            <T
                en={<p>
                    The cost in the paper consists of the first sum alone. The second term is needed here because a scan
                    between two parallel walls does not determine the position along them. Levenberg-Marquardt of the
                    page <PageLink slug="nonlinear_least_squares"/> needs the derivative of the residual{" "}
                    <InlineMath math="e_k = 1 - M_{\text{smooth}}(T_\xi h_k)"/>. With the rotated end point{" "}
                    <InlineMath math="(r_x, r_y) = R_\theta h_k"/>, a rotation moves the point in the direction{" "}
                    <InlineMath math="(-r_y, r_x)"/>, and the chain rule gives
                </p>}
                ko={<p>
                    논문의 비용 함수는 첫 번째 합뿐이다. 나란한 두 벽 사이에서는 스캔만으로 벽을 따라가는 방향의 위치를 정할 수 없으므로 여기서는 두 번째 항을 더했다.{" "}
                    <PageLink slug="nonlinear_least_squares"/> 페이지의 Levenberg-Marquardt로 풀려면 residual <InlineMath math="e_k = 1 - M_{\text{smooth}}(T_\xi h_k)"/>의
                    미분이 필요하다. 회전한 끝점을 <InlineMath math="(r_x, r_y) = R_\theta h_k"/>라고 하면 회전할 때 이 점은{" "}
                    <InlineMath math="(-r_y, r_x)"/> 방향으로 움직인다. chain rule을 쓰면 다음과 같다.
                </p>}
            />
            <BlockMath math="\frac{\partial e_k}{\partial \xi} = -\begin{pmatrix} M_x & M_y & r_x M_y - r_y M_x \end{pmatrix}"/>
            <Terms items={[
                ["e_k", t("residual of end point k: 0 if the map is certain of a wall there", "끝점 k의 residual. 지도에서 그 자리가 확실한 벽이면 0이다")],
                ["M_x,\\ M_y", <T en={<>new term: derivatives of <InlineMath math="M_{\text{smooth}}"/> by the two coordinates at <InlineMath math="T_\xi h_k"/></>} ko={<>새로 추가된 항. <InlineMath math="T_\xi h_k"/>에서 <InlineMath math="M_{\text{smooth}}"/>를 두 좌표로 미분한 값</>}/>],
                ["r_x,\\ r_y", t("new term: end point after the rotation, before the translation", "새로 추가된 항. 회전만 하고 아직 옮기지 않은 끝점")],
            ]}/>
            <T
                en={<p>
                    The influence of a wall ends two cells away from it. Farther away only weak derivatives remain. They come from how often
                    a cell was observed and do not point to the wall. The matching therefore works only if the prediction
                    is already good to about a cell. This holds between consecutive scans, but not after a long loop.
                </p>}
                ko={<p>
                    벽의 영향은 두 셀까지만 미친다. 더 먼 곳에 남는 작은 미분은 셀을 관측한 횟수의 차이에서 생기며 벽을 향하지 않는다. 따라서 예측이 이미 셀 하나 정도의 오차 안에 있어야 맞출 수 있다. 연속한 스캔 사이에서는 이 조건이 성립하지만, 긴 loop를
                    돈 뒤에는 성립하지 않는다.
                </p>}
            />

            <h2>{t("The Pose Graph", "Pose graph")}</h2>
            <T
                en={<p>
                    Every scan is a node. An edge says where scan <InlineMath math="j"/> lies in submap{" "}
                    <InlineMath math="i"/>, whose frame is the pose of its first scan. There are two sets of edges. The front end
                    joins a scan to the one or two submaps into which it was inserted, and the search below joins it to past submaps:
                </p>}
                ko={<p>
                    스캔 하나가 노드 하나다. edge는 스캔 <InlineMath math="j"/>가 submap <InlineMath math="i"/>의 어디에 있는지를 나타내며, submap의 좌표계는 첫 스캔의
                    pose다. edge는 두 종류다. front end는 스캔을 자신이 들어간 submap 한두 개와 잇고, 아래의 탐색은 과거의 submap과 잇는다.
                </p>}
            />
            <BlockMath math="\min_{x_{1:T}}\ \sum_{(i,j)\in\mathcal S} \lVert z_{ij} \ominus (x_i^{-1} x_j)\rVert^2_{\Omega_S} + \sum_{(i,j)\in\mathcal L} \rho\Bigl(\lVert z_{ij} \ominus (x_i^{-1} x_j)\rVert^2_{\Omega_L}\Bigr)"/>
            <Terms items={[
                ["x_i,\\ x_j", <T en={<>pose of the first scan of the submap, and pose of the scan. <InlineMath math="x_0"/> is fixed</>} ko={<>submap 첫 스캔의 pose와 스캔의 pose. <InlineMath math="x_0"/>은 고정한다</>}/>],
                ["z_{ij}", t("measured pose of scan j in submap i", "측정한 relative pose. submap i에서 본 스캔 j의 pose")],
                ["\\ominus", t("difference of two relative poses with the angle wrapped", "두 relative pose의 차. 각도는 wrap한다")],
                ["\\mathcal S,\\ \\Omega_S", t("edges of the front end and their information (0.03 m, 0.01 rad)", "front end의 edge와 그 information (0.03 m, 0.01 rad)")],
                ["\\mathcal L,\\ \\Omega_L", t("loop closures and their information (0.05 m, 0.02 rad)", "loop closure와 그 information (0.05 m, 0.02 rad)")],
                ["\\rho", <T en={<>Huber loss, derived on the page <PageLink slug="robust_backend"/></>} ko={<>Huber loss. <PageLink slug="robust_backend"/> 페이지에서 유도한다</>}/>],
            ]}/>
            <T
                en={<p>
                    The errors, their Jacobians and the sparse solver are those of the page <PageLink slug="spa"/>. Before the first
                    loop closure all errors are zero, because the edges of the front end were computed from the poses
                    themselves.
                </p>}
                ko={<p>
                    error와 Jacobian, sparse solver는 <PageLink slug="spa"/> 페이지의 것과 같다. front end의 edge는 추정한 pose에서 계산한 값이므로, loop closure가
                    생기기 전에는 모든 오차가 0이다.
                </p>}
            />

            <h2>{t("Searching for a Loop Closure", "Loop closure 탐색")}</h2>
            <T
                en={<p>
                    When the robot returns to a place, the pose has drifted by more than the matching above can bridge. So all poses in a
                    window around the estimate are compared by the sum of the probabilities under the end points:
                </p>}
                ko={<p>
                    로봇이 전에 지나간 곳으로 돌아왔을 때는 drift가 위의 matching으로 줄일 수 있는 범위를 넘는다. 그래서 추정한 pose 주위의 범위에 있는 모든 pose를, 끝점이 놓인 셀의 확률을
                    더한 점수로 비교한다.
                </p>}
            />
            <BlockMath math="\xi^* = \arg\max_{\xi\in\mathcal W} S(\xi), \qquad S(\xi) = \sum_{k=1}^{K} M_{\text{near}}(T_\xi h_k)"/>
            <Terms items={[
                ["\\mathcal W", t("new term: search window, a finite set of candidate poses", "새로 추가된 항. search window. 후보 pose의 유한한 집합이다")],
                ["S", t("new term: score of a candidate", "새로 추가된 항. 후보의 점수")],
                ["M_{\\text{near}}", t("new term: probability of the submap cell that contains the point", "새로 추가된 항. 점이 들어 있는 submap 셀의 확률")],
            ]}/>
            <T
                en={<p>
                    The shifts are multiples of the cell size <InlineMath math="r"/>. The step of the rotation is chosen such that the
                    farthest end point, at the distance <InlineMath math="d_{\max}"/>, moves by one cell. The two positions of this
                    point and the robot form an isosceles triangle, and the law of cosines gives{" "}
                    <InlineMath math="r^2 = 2d_{\max}^2 - 2d_{\max}^2\cos\delta_\theta"/>:
                </p>}
                ko={<p>
                    이동은 셀 크기 <InlineMath math="r"/>의 배수로 한다. 회전 간격은 거리 <InlineMath math="d_{\max}"/>에 있는 가장 먼 끝점이 셀 하나만큼 움직이도록
                    정한다. 회전 전후의 이 점과 로봇은 이등변삼각형을 이루므로 law of cosines에서{" "}
                    <InlineMath math="r^2 = 2d_{\max}^2 - 2d_{\max}^2\cos\delta_\theta"/>이다.
                </p>}
            />
            <BlockMath math="\delta_\theta = \arccos\Bigl(1 - \frac{r^2}{2 d_{\max}^2}\Bigr), \qquad |\mathcal W| = \Bigl(2\Bigl\lceil\frac{W}{r}\Bigr\rceil + 1\Bigr)^2 \Bigl(2\Bigl\lceil\frac{W_\theta}{\delta_\theta}\Bigr\rceil + 1\Bigr)"/>
            <Terms items={[
                ["\\delta_\\theta", t("new term: step of the rotation", "새로 추가된 항. 회전의 간격")],
                ["W,\\ W_\\theta", t("new term: half the width of the window in position and in heading", "새로 추가된 항. 위치와 heading에서 window 폭의 절반")],
                ["|\\mathcal W|", t("number of candidates", "후보의 수")],
            ]}/>
            <T
                en={<p>
                    In the demo <InlineMath math="r = 0.15"/> m, <InlineMath math="d_{\max} = 4"/> m,{" "}
                    <InlineMath math="W = 1"/> m and <InlineMath math="W_\theta = 0.35"/> rad. This gives{" "}
                    <InlineMath math="\delta_\theta = 0.0375"/> rad and <InlineMath math="15^2\cdot 21 = 4725"/> candidates. The
                    paper uses cells of 5 cm and a window of ±7 m and ±30°. With a range of 30 m, that is{" "}
                    <InlineMath math="281^2\cdot 631 \approx 5\cdot 10^7"/> candidates for one scan and one submap.
                </p>}
                ko={<p>
                    데모에서는 <InlineMath math="r = 0.15"/> m, <InlineMath math="d_{\max} = 4"/> m, <InlineMath math="W = 1"/> m,{" "}
                    <InlineMath math="W_\theta = 0.35"/> rad이다. 따라서 <InlineMath math="\delta_\theta = 0.0375"/> rad이고 후보는{" "}
                    <InlineMath math="15^2\cdot 21 = 4725"/>개다. 논문에서는 5 cm 셀과 ±7 m, ±30°의 window를 쓴다. 센서의 최대 거리가 30 m이면 스캔 하나와 submap 하나를
                    비교하는 데 후보가 <InlineMath math="281^2\cdot 631 \approx 5\cdot 10^7"/>개다.
                </p>}
            />

            <h2>{t("Branch and Bound", "Branch and bound")}</h2>
            <T
                en={<p>
                    Many candidates can be excluded together. A node <InlineMath math="c = (a, i, j, h)"/> of the search tree stands
                    for the rotation <InlineMath math="a"/> and all shifts by <InlineMath math="i + u"/> rows and{" "}
                    <InlineMath math="j + v"/> columns with <InlineMath math="0 \le u, v < 2^h"/>. For fixed{" "}
                    <InlineMath math="a"/>, let <InlineMath math="(r_k, s_k)"/> be the cell of end point{" "}
                    <InlineMath math="k"/> without a shift. Since a maximum of a sum is at most the sum of the maxima,
                </p>}
                ko={<p>
                    많은 후보를 한꺼번에 제외할 수 있다. 탐색 트리의 노드 <InlineMath math="c = (a, i, j, h)"/>는 회전 <InlineMath math="a"/>와, 행으로{" "}
                    <InlineMath math="i + u"/>, 열로 <InlineMath math="j + v"/>만큼 옮기는 모든 이동(<InlineMath math="0 \le u, v < 2^h"/>)을
                    나타낸다. 회전 <InlineMath math="a"/>에서 이동하지 않은 끝점 <InlineMath math="k"/>의 셀을 <InlineMath math="(r_k, s_k)"/>라고 하자. 합의
                    최댓값은 최댓값의 합보다 클 수 없으므로 다음이 성립한다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \max_{\xi \in \mathcal W_c} S(\xi) &= \max_{0\le u,v<2^h}\ \sum_{k=1}^{K} M(r_k + i + u,\ s_k + j + v) \\ &\le \sum_{k=1}^{K}\ \max_{0\le u,v<2^h} M(r_k + i + u,\ s_k + j + v) \\ &= \sum_{k=1}^{K} M^h(r_k + i,\ s_k + j) = B(c) \end{aligned}"/>
            <Terms items={[
                ["\\mathcal W_c", <T en={<>new term: the <InlineMath math="2^h \times 2^h"/> candidates of the node</>} ko={<>새로 추가된 항. 노드에 속한 <InlineMath math="2^h \times 2^h"/>개의 후보</>}/>],
                ["M(r, s)", t("probability in row r and column s of the submap", "submap의 r행 s열 셀의 확률")],
                ["M^h(r, s)", <T en={<>new term: maximum of <InlineMath math="M"/> over the <InlineMath math="2^h \times 2^h"/> cells that start at <InlineMath math="(r, s)"/></>} ko={<>새로 추가된 항. <InlineMath math="(r, s)"/>에서 시작하는 <InlineMath math="2^h \times 2^h"/> 셀에서 <InlineMath math="M"/>의 최댓값</>}/>],
                ["B(c)", t("new term: upper bound of the node", "새로 추가된 항. 노드의 upper bound")],
            ]}/>
            <T
                en={<p>
                    If <InlineMath math="B(c)"/> does not exceed the best score found so far, the whole node is discarded. Otherwise
                    it is split into four nodes of height <InlineMath math="h-1"/>. At <InlineMath math="h = 0"/> the bound is the
                    score itself. At the border of the window, a node can also cover shifts outside it. Its bound stays valid, and
                    children without a shift inside the window are left out. The grids <InlineMath math="M^h"/> do not depend on the scan and are computed once per submap, each from
                    the previous one with four lookups per cell:
                </p>}
                ko={<p>
                    <InlineMath math="B(c)"/>가 지금까지 찾은 가장 좋은 점수보다 크지 않으면 노드 전체를 버린다. 그렇지 않으면 높이가 <InlineMath math="h-1"/>인 노드 네 개로 나눈다.{" "}
                    <InlineMath math="h = 0"/>이면 bound가 곧 점수다. window의 경계에 있는 노드는 바깥의 이동도 포함할 수 있다. 그래도 bound는 성립하며, window 안의 이동이 하나도 없는
                    자식은 만들지 않는다. <InlineMath math="M^h"/>는 스캔과 무관하므로 submap마다 한 번만 계산한다. 바로 아래 높이의 grid에서
                    셀마다 네 값을 읽으면 된다.
                </p>}
            />
            <BlockMath math="M^{h+1}(r, s) = \max\bigl\{M^h(r, s),\ M^h(r + 2^h, s),\ M^h(r, s + 2^h),\ M^h(r + 2^h, s + 2^h)\bigr\}"/>
            <Terms items={[
                ["M^0 = M", t("the submap itself", "submap 자신")],
                ["2^h", <T en={<>width of the blocks of <InlineMath math="M^h"/>. Four of them tile a block of twice the width</>} ko={<><InlineMath math="M^h"/>에서 블록의 폭. 블록 네 개가 폭이 두 배인 블록을 빈틈없이 채운다</>}/>],
            ]}/>
            <T
                en={<p>
                    A bound therefore costs <InlineMath math="K"/> lookups, as much as the score of a single candidate.
                </p>}
                ko={<p>
                    따라서 bound 하나를 구하는 데는 <InlineMath math="K"/>번 읽는 비용만 든다. 후보 하나의 점수를 구할 때와 같다.
                </p>}
            />
            <Proof title={t("Theorem: the search returns a candidate with the largest score", "정리: 탐색은 점수가 가장 큰 후보를 찾는다")}>
                <T
                    en={<p>
                        <strong>Claim.</strong> Let <InlineMath math="S^* = \max_{\mathcal W} S"/> and let{" "}
                        <InlineMath math="s_0 = K s_{\min}"/> be the threshold. If <InlineMath math="S^* > s_0"/>, the search
                        returns a candidate with the score <InlineMath math="S^*"/>, and otherwise it returns nothing.
                    </p>}
                    ko={<p>
                        <strong>주장.</strong> <InlineMath math="S^* = \max_{\mathcal W} S"/>이고 threshold가{" "}
                        <InlineMath math="s_0 = K s_{\min}"/>이라고 하자. <InlineMath math="S^* > s_0"/>이면 점수가 <InlineMath math="S^*"/>인 후보를
                        돌려주고, 그렇지 않으면 아무것도 돌려주지 않는다.
                    </p>}
                />
                <T
                    en={<ol>
                        <li><em>Termination.</em> The four children of a node partition its candidates and have a smaller height. Hence
                            the tree is finite and every node enters the stack at most once.</li>
                        <li><em>Invariant.</em> Let <InlineMath math="b"/> be the variable best. It starts at{" "}
                            <InlineMath math="s_0"/> and is only replaced by scores of candidates that exceed it. So{" "}
                            <InlineMath math="b \le \max(s_0, S^*)"/> at any time.</li>
                        <li><em>Discarded nodes.</em> Assume <InlineMath math="S^* > s_0"/>, let <InlineMath math="\xi^*"/> have
                            the score <InlineMath math="S^*"/>, and assume that the search ends with{" "}
                            <InlineMath math="b < S^*"/>. Then <InlineMath math="\xi^*"/> was never scored as a leaf with{" "}
                            <InlineMath math="b < S^*"/>, so some node <InlineMath math="c"/> with{" "}
                            <InlineMath math="\xi^* \in \mathcal W_c"/> was discarded. At that moment</li>
                    </ol>}
                    ko={<ol>
                        <li><em>종료.</em> 노드의 자식 네 개는 노드의 후보를 겹치지 않게 나누며 높이가 더 작다. 따라서 트리는 유한하고 노드는 스택에 많아야 한 번 들어간다.</li>
                        <li><em>불변량.</em> 변수 best의 값을 <InlineMath math="b"/>라고 하자. <InlineMath math="s_0"/>에서 시작하고, 이보다 큰 후보의 점수로만 바뀐다. 따라서
                            항상 <InlineMath math="b \le \max(s_0, S^*)"/>이다.</li>
                        <li><em>버린 노드.</em> <InlineMath math="S^* > s_0"/>이고 <InlineMath math="\xi^*"/>의 점수가 <InlineMath math="S^*"/>라고 하자. 탐색이{" "}
                            <InlineMath math="b < S^*"/>인 채로 끝났다고 가정한다. 그러면 <InlineMath math="\xi^*"/>는 leaf로 평가된 적이 없으므로,{" "}
                            <InlineMath math="\xi^* \in \mathcal W_c"/>인 어떤 노드 <InlineMath math="c"/>를 버린 것이다. 그 순간 다음이 성립한다.</li>
                    </ol>}
                />
                <BlockMath math="S^* = S(\xi^*) \le \max_{\xi\in\mathcal W_c} S(\xi) \le B(c) \le b < S^*"/>
                <Terms items={[
                    ["B(c) \\le b", t("the condition for discarding the node", "노드를 버리는 조건")],
                    ["b < S^*", <T en={<>the assumption. It holds at that moment too, because <InlineMath math="b"/> never decreases</>} ko={<>가정. <InlineMath math="b"/>는 줄어들지 않으므로 그 순간에도 성립한다</>}/>],
                ]}/>
                <T
                    en={<p>
                        This is a contradiction, so <InlineMath math="b = S^*"/>. If <InlineMath math="S^* \le s_0"/>, no score
                        exceeds <InlineMath math="b"/> and nothing is returned. The argument also holds for the rounded sums of a
                        computer. The two sums run over the end points in the same order, each term of{" "}
                        <InlineMath math="B(c)"/> is at least as large as the term of <InlineMath math="S(\xi)"/>, and
                        rounding to the nearest number preserves this order in every addition.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        모순이므로 <InlineMath math="b = S^*"/>다. <InlineMath math="S^* \le s_0"/>이면 <InlineMath math="b"/>를 넘는 점수가 없으므로 아무것도 돌려주지
                        않는다. 이 논증은 컴퓨터에서 반올림한 합에도 성립한다. 두 합은 끝점을 같은 순서로 더하고, <InlineMath math="B(c)"/>의 각 항은{" "}
                        <InlineMath math="S(\xi)"/>의 해당 항보다 작지 않으며, 가장 가까운 수로 반올림해도 덧셈마다 이 대소 관계가 유지된다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>

            <h2>{t("An Example with Two Points", "점 두 개로 보는 예제")}</h2>
            <T
                en={<p>
                    Consider a submap with one row of eleven cells and a scan whose two points lie in the cells 0 and 3. The shifts 0 to
                    7 are searched.
                </p>}
                ko={<p>셀 열한 개가 한 줄로 놓인 submap과, 두 점이 0번과 3번 셀에 있는 스캔을 생각한다. 0부터 7까지의 이동을 탐색한다.</p>}
            />
            <div className="overflow-x-auto">
                <table>
                    <thead>
                    <tr><th>{t("cell or shift", "셀 또는 이동")}</th>{[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10].map((k) => <th key={k}>{k}</th>)}</tr>
                    </thead>
                    <tbody>
                    <tr><td><InlineMath math="M"/></td>{["0.1", "0.2", "0.1", "0.6", "0.1", "0.1", "0.9", "0.1", "0.3", "0.8", "0.1"].map((v, k) => <td key={k}>{v}</td>)}</tr>
                    <tr><td><InlineMath math="S"/></td>{["0.7", "0.3", "0.2", "1.5", "0.2", "0.4", "1.7", "0.2", "", "", ""].map((v, k) => <td key={k}>{v}</td>)}</tr>
                    <tr><td><InlineMath math="B,\ h = 1"/></td>{["0.8", "1.5", "0.4", "1.7"].map((v) => <td key={v} colSpan={2}>{v}</td>)}<td colSpan={3}/></tr>
                    <tr><td><InlineMath math="B,\ h = 2"/></td>{["1.5", "1.7"].map((v) => <td key={v} colSpan={4}>{v}</td>)}<td colSpan={3}/></tr>
                    </tbody>
                </table>
            </div>
            <T
                en={<p>
                    For instance, the node of the shifts 0 to 3 has the bound{" "}
                    <InlineMath math="\max(0.1, 0.2, 0.1, 0.6) + \max(0.6, 0.1, 0.1, 0.9) = 1.5"/>. The search evaluates the two nodes
                    of height 2 and splits the one with the bound 1.7 into 0.4 and 1.7. It splits the latter into the scores 1.7 and 0.2, so
                    the best score is 1.7. The remaining bounds 0.4 and 1.5 are lower, and both nodes are discarded. Six evaluations
                    replace eight. The bound 0.8 of the shifts 0 and 1 is not attained by either of them, whose scores are 0.7 and 0.3. The two
                    maxima come from different shifts.
                </p>}
                ko={<p>
                    예를 들어 0부터 3까지의 이동을 묶은 노드의 bound는{" "}
                    <InlineMath math="\max(0.1, 0.2, 0.1, 0.6) + \max(0.6, 0.1, 0.1, 0.9) = 1.5"/>다. 탐색에서는 먼저 높이 2인 노드 두 개를 계산하고, bound가 1.7인 노드를
                    0.4와 1.7로 나눈다. 1.7인 쪽을 다시 나누면 점수 1.7과 0.2가 나오므로 가장 좋은 점수는 1.7이다. 남은 bound 0.4와 1.5는 이보다 작아 두 노드를 모두 버린다.
                    후보 여덟 개를 여섯 번의 계산으로 비교했다. 이동 0과 1을 묶은 bound는 0.8이지만 두 점수는 0.7과 0.3이다. 두 최댓값이 서로 다른 이동에서 나왔기 때문이다.
                </p>}
            />

            <h2>{t("Wrong Loop Closures", "잘못된 loop closure")}</h2>
            <T
                en={<>
                    <p>
                        The search finds the best score, but the best score need not belong to the true pose. In the demo run 21 loop
                        closures are accepted. Of these, 20 are off by about 0.1 m or less. The one of scan 64 lies 0.79 m
                        away along the wall, because halfway along a side the scan shows little more than two parallel walls. Its
                        score is 0.71, and correct matches score between 0.64 and 0.88, so no threshold separates them.
                    </p>
                    <p>
                        The Huber loss reduces the influence of such an edge without deciding whether it is wrong. Its effect becomes clear when also
                        submaps are searched that the robot has just left. These matches are unnecessary, since there is no drift to
                        correct yet, and many of them slide along the walls. Over 100 noise seeds the mean position RMSE is
                    </p>
                </>}
                ko={<>
                    <p>
                        탐색은 점수가 가장 큰 후보를 찾지만, 그 후보가 실제 pose라는 보장은 없다. 데모 실행에서는 loop closure 21개를 받아들인다. 그중 20개는 오차가 0.1 m
                        정도이거나 그보다 작다. 64번 스캔의 loop closure는 벽을 따라 0.79 m 떨어져 있다. 변의 가운데에서는 스캔에 나란한 두 벽 말고는 거의 보이지 않기 때문이다. 이 matching의 점수는 0.71이고
                        올바른 matching의 점수는 0.64에서 0.88 사이이므로, threshold로는 구별할 수 없다.
                    </p>
                    <p>
                        Huber loss는 edge가 틀렸는지 판정하지 않고도 이런 edge의 영향을 줄인다. 로봇이 방금 떠난 submap까지 탐색하면 효과가 뚜렷하다. 이런 matching은 아직 고칠 drift가
                        없으므로 필요하지 않으며, 벽을 따라 미끄러진 것이 많다. 노이즈 시드 100개에서 위치 RMSE의 평균은 다음과 같다.
                    </p>
                </>}
            />
            <div className="overflow-x-auto">
                <table>
                    <thead>
                    <tr>
                        <th>{t("submaps searched", "탐색한 submap")}</th>
                        <th>{t("loop closures per run", "실행당 loop closure")}</th>
                        <th>{t("squared loss", "제곱 loss")}</th>
                        <th>Huber loss</th>
                    </tr>
                    </thead>
                    <tbody>
                    <tr><td>{t("none", "없음")}</td><td>0</td><td colSpan={2}>0.244 m</td></tr>
                    <tr><td>{t("left at least 20 scans ago", "떠난 지 20스캔 이상")}</td><td>22</td><td>0.153 m</td><td>0.152 m</td></tr>
                    <tr><td>{t("all finished ones", "끝난 submap 전체")}</td><td>41</td><td>0.226 m</td><td>0.162 m</td></tr>
                    </tbody>
                </table>
            </div>

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<p>
                    The next table counts the evaluated scores and bounds per accepted loop closure on the same scenario, with cells of
                    0.15 m. The time is that of a complete run of 72 scans in C++ on one core. The first window was measured with 100
                    seeds and the second with 5. All heights <InlineMath math="H"/> gave the same poses, bit for bit.
                </p>}
                ko={<p>
                    다음 표는 같은 시나리오에서 받아들인 loop closure 하나마다 계산한 점수와 bound의 수다. 셀은 0.15 m다. 시간은 스캔 72개를 C++로 코어 하나에서 모두 처리하는 데 걸린 시간이다. 첫 번째
                    window는 시드 100개, 두 번째는 5개로 측정했다. 높이 <InlineMath math="H"/>와 관계없이 pose는 비트 단위로 같았다.
                </p>}
            />
            <div className="overflow-x-auto">
                <table>
                    <thead>
                    <tr>
                        <th>window</th><th><InlineMath math="H"/></th><th>{t("candidates", "후보")}</th>
                        <th>{t("evaluations", "계산 횟수")}</th><th>{t("whole run (ms)", "전체 실행 (ms)")}</th>
                    </tr>
                    </thead>
                    <tbody>
                    <tr><td rowSpan={4}>±1 m, ±0.35 rad</td><td>0</td><td rowSpan={4}>4,523</td><td>4,523</td><td>78</td></tr>
                    <tr><td>1</td><td>1,313</td><td>66</td></tr>
                    <tr><td>3</td><td>251</td><td>63</td></tr>
                    <tr><td>4</td><td>358</td><td>63</td></tr>
                    <tr><td rowSpan={3}>±7 m, ±30°</td><td>0</td><td rowSpan={3}>260,636</td><td>260,636</td><td>697</td></tr>
                    <tr><td>4</td><td>1,968</td><td>68</td></tr>
                    <tr><td>6</td><td>2,097</td><td>70</td></tr>
                    </tbody>
                </table>
            </div>
            <T
                en={<ul>
                    <li><strong>Cost of a search.</strong> Every evaluation costs <InlineMath math="O(K)"/>. How many are
                        needed depends on the submap. In the worst case no node is discarded, and the inner nodes add up to a third to the
                        cost of the exhaustive search, since <InlineMath math="1 + \tfrac14 + \tfrac1{16} + \dots = \tfrac43"/>. A
                        large <InlineMath math="H"/> has loose bounds at the top, so 3 was better than 4 for the small window.</li>
                    <li><strong>Memory.</strong> A finished submap stores <InlineMath math="H + 1"/> grids. They cover only
                        its observed part.</li>
                    <li><strong>Accuracy.</strong> With loop closures the mean position RMSE is 0.152 m at 0.9 ms per scan.{" "}
                        <PageLink slug="gmapping"/> with 10 particles reaches 0.158 m at about 3 ms on the same runs. The cells of its map
                        fit better, however: the IoU with the true map is 0.34 there and 0.27 here. A map drawn from the true poses
                        reaches 0.47, since the inside of the walls is never seen. The least squares of this page pull the end points
                        toward cell centers, which shifts whole walls by a part of a cell, and a constant shift of 0.1 m already
                        lowers the best possible IoU from 0.47 to 0.26. GMapping matches to the mean of the end points in each cell.</li>
                    <li><strong>Cell size.</strong> Without noise and without loop closures, the error between consecutive
                        poses is 0.030, 0.025 and 0.012 m for cells of 0.15, 0.10 and 0.05 m. With noise the smaller cells are not
                        better here: 0.10 m gives an RMSE of 0.203 m. The beams are 5° apart, so at a range of 4 m neighboring end
                        points are 0.35 m apart and leave gaps in a fine grid. In the demo 0.25 m gives a smaller error than 0.15 m
                        because the walls then lie at cell centers. If the grid is shifted by a part of a cell, the advantage
                        disappears.</li>
                    <li><strong>Limits.</strong> The window must contain the true pose, so the drift since the last visit must be
                        smaller than <InlineMath math="W"/>. Repeated structures cause wrong matches with high scores. Moving objects
                        blur the submaps.</li>
                </ul>}
                ko={<ul>
                    <li><strong>탐색의 계산량.</strong> 계산 한 번에 <InlineMath math="O(K)"/>가 든다. 필요한 횟수는 submap에 따라 다르다. 최악의 경우 노드를 하나도 버리지 못하며, 이때
                        내부 노드 때문에 모든 후보를 계산할 때보다 비용이 최대 3분의 1 늘어난다. <InlineMath math="1 + \tfrac14 + \tfrac1{16} + \dots = \tfrac43"/>이기
                        때문이다. <InlineMath math="H"/>가 크면 위쪽 노드의 bound가 느슨하다. 그래서 작은 window에서는 4보다 3이 나았다.</li>
                    <li><strong>메모리.</strong> 끝난 submap마다 grid를 <InlineMath math="H + 1"/>개 저장한다. 관측한 부분만 저장하면 된다.</li>
                    <li><strong>정확도.</strong> loop closure를 쓰면 위치 RMSE의 평균은 0.152 m이고 스캔당 0.9 ms가 걸린다. 같은 실행에서 particle이 10개인{" "}
                        <PageLink slug="gmapping"/>은 0.158 m이고 3 ms쯤 걸린다. 다만 지도의 셀은 GMapping이 더 잘 맞는다. 실제 지도와의 IoU가 GMapping은 0.34, 여기서는
                        0.27이다. 벽의 안쪽은 관측할 수 없으므로 실제 pose로 그린 지도의 IoU도 0.47이다. 이 페이지의 least squares는 끝점을 셀의 중심으로
                        끌어당겨 벽 전체를 셀의 일부만큼 옮긴다. 0.1 m의 일정한 이동만으로도 IoU는 0.47에서 0.26으로 낮아진다. GMapping은 셀마다 끝점의
                        평균에 맞춘다.</li>
                    <li><strong>셀의 크기.</strong> 노이즈가 없고 loop closure를 쓰지 않으면, 셀이 0.15, 0.10, 0.05 m일 때 연속한 pose 사이의 오차는 0.030, 0.025, 0.012 m다.
                        노이즈가 있으면 여기서는 셀이 작다고 더 정확하지 않다. 0.10 m에서 RMSE는 0.203 m다. 빔의 간격이 5°이므로 4 m 거리에서는 이웃한 끝점이 0.35 m 떨어져 있어, 촘촘한 grid에는 빈
                        셀이 생긴다. 데모에서 0.25 m의 오차가 0.15 m보다 작은 것은 이때 벽이 셀의 중심에 놓이기 때문이다. grid를 셀의 일부만큼 옮기면 이 이점은
                        사라진다.</li>
                    <li><strong>한계.</strong> window 안에 실제 pose가 있어야 하므로, 지난번에 지나간 뒤로 쌓인 drift가 <InlineMath math="W"/>보다 작아야 한다. 비슷한 구조가 반복되면 점수가
                        높은 잘못된 matching이 생긴다. 움직이는 물체가 있으면 submap이 흐려진다.</li>
                </ul>}
            />

            <h2>{t("Differences from the Original System", "원래 시스템과의 차이")}</h2>
            <T
                en={<>
                    <p>This page implements the core of the 2D system. It leaves out or simplifies the following.</p>
                    <ul>
                        <li>The paper solves the pose graph every few seconds while the robot moves. Here it is solved once at the
                            end, so the live trajectory shows the drift of the front end.</li>
                        <li>The paper gives submaps poses of their own. Here the frame of a submap is tied to its first scan.</li>
                        <li>The paper considers all finished submaps and nearby scans. Here a scan is compared only with submaps left at
                            least 20 scans ago, and older scans are not compared with a submap that has just been finished.</li>
                        <li>The search and the optimization run in the background in the original. Here everything runs in
                            sequence.</li>
                        <li>The 3D version, the IMU, the filters that thin out the scans, and the correction of the motion during a scan are
                            missing.</li>
                        <li>The final map is drawn again from all scans on the grid of the scenario, so that it can be compared with the
                            true map.</li>
                    </ul>
                </>}
                ko={<>
                    <p>이 페이지의 구현은 2D 시스템의 핵심만 담고 있다. 다음은 생략하거나 단순하게 바꾼 것이다.</p>
                    <ul>
                        <li>논문에서는 로봇이 움직이는 동안 몇 초마다 pose graph를 푼다. 여기서는 마지막에 한 번만 풀므로, 주행 중의 trajectory에는 front end의 drift가 그대로 보인다.</li>
                        <li>논문에서는 submap도 별도의 pose를 변수로 갖는다. 여기서는 submap의 좌표계를 첫 스캔에 고정한다.</li>
                        <li>논문에서는 끝난 submap 전체와 근처의 스캔을 모두 비교한다. 여기서는 떠난 지 20스캔 이상 지난 submap에서만 찾고, 방금 끝난 submap을 예전 스캔과 비교하지 않는다.</li>
                        <li>원래 시스템에서는 탐색과 최적화를 백그라운드에서 실행한다. 여기서는 모두 순서대로 실행한다.</li>
                        <li>3D 버전, IMU, 스캔의 점을 솎아 내는 필터, 스캔 도중의 움직임을 보정하는 과정이 없다.</li>
                        <li>실제 지도와 비교할 수 있도록, 마지막 지도는 모든 스캔을 시나리오의 grid에 다시 그려 만든다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state consists of the pose graph, at most two active submaps, and the finished submaps with their grids{" "}
                    <InlineMath math="M^0, \dots, M^H"/>.
                </p>}
                ko={<p>
                    상태는 pose graph, 두 개 이하의 활성 submap, 끝난 submap과 그 grid <InlineMath math="M^0, \dots, M^H"/>로 이루어진다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>The older of the two submaps has more scans and therefore fewer gaps.</li>
                    <li>The first submap starts with the first scan. From then on a scan belongs to two submaps, which ties
                        neighboring submaps together in the graph.</li>
                    <li>A submap is near if one of its scans was taken within 2 m of the current pose.</li>
                    <li>A finished submap does not change any more, so its grids stay valid.</li>
                    <li>The weights of the loop closures are recomputed before every linearization.</li>
                    <li>The threshold, here <InlineMath math="s_{\min} = 0.6"/>, serves as the first best score. A high threshold also
                        speeds up the search, because more nodes are discarded.</li>
                    <li>Nodes that were promising when they were pushed may be discarded now, since the best score has risen in
                        the meantime.</li>
                    <li>Depth first and the largest bound first, so that a good score is found early.</li>
                </ol>}
                ko={<ol>
                    <li>두 submap 가운데 먼저 시작한 쪽에 스캔이 더 많아 빈 셀이 적다.</li>
                    <li>첫 submap은 첫 스캔에서 시작한다. 두 번째 submap이 시작된 뒤로는 스캔 하나가 submap 두 개에 속하므로, 이웃한 submap이 그래프에서 서로 이어진다.</li>
                    <li>submap의 스캔 가운데 하나라도 지금 pose에서 2 m 안에서 얻은 것이면 가까운 submap으로 본다.</li>
                    <li>끝난 submap은 더 바뀌지 않으므로 grid를 다시 계산할 필요가 없다.</li>
                    <li>loop closure의 weight는 선형화할 때마다 다시 계산한다.</li>
                    <li>threshold <InlineMath math="s_{\min} = 0.6"/>을 첫 최고 점수로 쓴다. threshold가 높으면 버리는 노드가 많아져 탐색도 빨라진다.</li>
                    <li>스택에 넣을 때는 bound가 충분히 컸던 노드도, 그 사이에 최고 점수가 올라갔으면 여기서 버린다.</li>
                    <li>depth-first로, bound가 큰 노드부터 탐색한다. 좋은 점수를 일찍 찾기 위해서다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The robot drives around the block and repeats the first side. Thin gray lines join each scan to the first scan of its
                    submaps, and blue lines are loop closures. After the last scan the pose graph is solved, and the map is drawn
                    again. In this run the position error is 0.090 m, and with <code>close_loops</code> set to false it is
                    0.158 m. Set <code>loop_min_gap</code> to 1 to search all finished submaps. The error is then 0.106 m with the
                    Huber loss and 0.204 m with the squared loss, that is, with a very large <code>huber_threshold</code>.
                </p>}
                ko={<p>
                    로봇이 블록을 한 바퀴 돌고 첫 변을 다시 지난다. 가는 회색 선은 스캔과 그 스캔이 속한 submap의 첫 스캔을 잇고, 파란 선은 loop closure다. 마지막 스캔 뒤에 pose graph를 풀고
                    지도를 다시 그린다. 이 실행의 위치 오차는 0.090 m이고, <code>close_loops</code>를 false로 바꾸면 0.158 m다. <code>loop_min_gap</code>을 1로 바꾸면 끝난
                    submap을 모두 탐색한다. 이때 오차는 Huber loss를 쓰면 0.106 m, <code>huber_threshold</code>를 아주 크게 해 제곱 loss로 만들면 0.204 m다.
                </p>}
            />
            <SandboxScene
                presets={[{name: "loop01_scan_ring"}]}
                run={runLive}
                params={PARAMS}
                chips={[
                    {key: "close_loops", values: [true, false]},
                    {key: "huber_threshold", values: [7.815, 1e6]},
                    {key: "loop_min_gap", values: [20, 1]},
                    {key: "submap_scans", values: [10, 5, 20]},
                    {key: "resolution", values: [0.15, 0.1, 0.25]},
                ]}
                label={t("Cartographer: the submap edges, the loop closures and the corrected map",
                    "Cartographer: submap과 이어진 edge, loop closure, 보정한 지도")}/>
            <T
                en={<p>
                    The second figure opens one of these searches. It shows the rotation of the best candidate. Each square is a shift
                    of the scan by whole cells. At <InlineMath math="h = 4"/> all nodes are evaluated, and most are discarded. Going
                    down, only the children of the split nodes remain. The larger window has 7.5 times as many shifts, but most of the
                    additional ones are discarded near the top.
                </p>}
                ko={<p>
                    두 번째 그림은 이 탐색 가운데 하나를 가장 좋은 후보의 회전에서 본 것이다. 작은 정사각형 하나가 셀 단위의 이동 하나다. <InlineMath math="h = 4"/>에서는 모든 노드를 계산하고 대부분을
                    버린다. 높이를 낮추면 나눈 노드의 자식만 남는다. window를 키우면 이동이 7.5배로 늘지만, 늘어난 이동은 대부분 위쪽 높이에서 버린다.
                </p>}
            />
            <ClosureSearchDemo scenario="loop01_scan_ring" params={PARAMS}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The pose graph, the solver and the robust weights come from the core module, which the other pages of this section use
                    too. Python and C++ give identical results.
                </p>}
                ko={<p>
                    pose graph와 solver, robust weight는 이 섹션의 다른 페이지도 쓰는 core 모듈에 있다. Python과 C++의 결과는 완전히 같다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/graph_based/cartographer.py", pyImpl),
                    file("python/slam/graph_based/submap.py", pySubmap),
                    file("python/slam/graph_based/branch_and_bound.py", pySearch),
                ]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/src/graph_based/cartographer.cpp", cppImpl),
                    file("cpp/include/slam/graph_based/cartographer.hpp", cppHeader),
                    file("cpp/src/graph_based/submap.cpp", cppSubmap),
                    file("cpp/src/graph_based/branch_and_bound.cpp", cppSearch),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    W. Hess, D. Kohler, H. Rapp, D. Andor,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2016.7487258" target="_blank" rel="noopener noreferrer"><em>Real-Time Loop
                    Closure in 2D LIDAR SLAM</em></a>, Proc. IEEE Int. Conf. on Robotics and Automation (ICRA), 1271–1278, 2016 —
                    submaps, scan matching and branch-and-bound loop closure.
                </li>
                <li>
                    K. Konolige, G. Grisetti, R. Kümmerle, W. Burgard, B. Limketkai, R. Vincent,{" "}
                    <a href="https://doi.org/10.1109/IROS.2010.5649043" target="_blank" rel="noopener noreferrer"><em>Efficient Sparse
                    Pose Adjustment for 2D Mapping</em></a>, Proc. IEEE/RSJ Int. Conf. on Intelligent Robots and Systems (IROS),
                    22–29, 2010 — the pose graph optimization.
                </li>
                <li>
                    A. H. Land, A. G. Doig,{" "}
                    <a href="https://www.jstor.org/stable/1910129" target="_blank" rel="noopener noreferrer"><em>An Automatic Method of
                    Solving Discrete Programming Problems</em></a>, Econometrica 28(3):497–520, 1960 — the origin of branch and
                    bound.
                </li>
                <li>
                    E. B. Olson,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.2009.5152375" target="_blank" rel="noopener noreferrer"><em>Real-Time
                    Correlative Scan Matching</em></a>, Proc. IEEE Int. Conf. on Robotics and Automation (ICRA), 4387–4393, 2009 — an
                    exhaustive search with grids of two resolutions.
                </li>
            </ol>
        </>
    )
}

export default CartographerPage
