import {T, useTr} from "../../../libs/i18n"
import {BlockMath, InlineMath} from "../../../components/math/Tex"
import Pseudocode from "../../../components/Pseudocode"
import CodeTabs from "../../../components/CodeTabs"
import {SandboxScene} from "../../../components/panels/Sandbox"
import {runDbscan} from "../../../libs/algorithms/dbscan"
import pyImpl from "../../../../../python/slam/features/dbscan.py?raw"
import cppImpl from "../../../../../cpp/src/features/dbscan.cpp?raw"
import cppHeader from "../../../../../cpp/include/slam/features/dbscan.hpp?raw"

const REPO = "https://github.com/robotics-study/slam_basic"

const DbscanPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The landmark-based algorithms of the filter_based section (EKF-SLAM, FastSLAM) take{" "}
                    <InlineMath math="(id, bearing, range)"/> observations and treat the association as <em>given</em>. This page shows one way
                    to obtain those ids. Raw scan points are clustered by density, and each cluster becomes a landmark candidate. Its id is the
                    order in which it was found, and its position is the mean of its points. The estimator{" "}
                    <strong>does not estimate motion</strong>. Scan points are moved to the world frame with the declared start pose composed with
                    the scenario's odometry. That odometry is noiseless (<InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>), so ATE and RPE are
                    0 by construction and say nothing about the method. The meaningful metric is{" "}
                    <InlineMath math="\text{landmark\_rmse}"/>, computed over the ids that exist in both the estimate and the ground truth.
                </p>}
                ko={<p>
                    filter_based 섹션의 landmark 기반 알고리즘(EKF-SLAM, FastSLAM)은 <InlineMath math="(id, bearing, range)"/> 관측을 입력으로
                    받고 association은 <em>주어졌다</em>고 본다. 이 페이지에서는 그 id를 만드는 방법 하나를 다룬다. 스캔 점들을 밀도에 따라
                    cluster로 묶고, 각 cluster를 landmark 후보로 삼는다. id는 발견된 순서이고 위치는 속한 점들의 평균이다. 이 추정기는{" "}
                    <strong>움직임을 추정하지 않는다</strong>. 스캔 점을 world로 옮길 때는 선언된 start pose에 시나리오의 odometry를 합성한 pose를
                    쓴다. odometry에 노이즈가 없으므로(<InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>) ATE와 RPE는 당연히 0이고, 방법의
                    성능을 말해 주지 않는다. 의미 있는 지표는 추정과 ground truth에 모두 있는 id로 계산한{" "}
                    <InlineMath math="\text{landmark\_rmse}"/>다.
                </p>}
            />

            <h2>{t("Landmark Candidates from Scan Points", "스캔 점에서 landmark 후보 얻기")}</h2>
            <T
                en={<>
                    <p>
                        The scenario is an open field with three blobs, each one cell in size, at (4.75, 1.25), (6.25, 1.75) and (4.75, 2.25). The
                        ground-truth landmarks are listed by bearing from the start pose (A at −7.1°, B at 0°, C at +7.1°). Beams are also ordered
                        by angle, so clusters found in <em>scan order</em> receive the same ids as the ground truth. The robot drives straight east
                        along <InlineMath math="y = 1.75"/> in steps of 0.25 m. At every step the hit points are transformed to the world frame and
                        appended to one growing list, and <em>all</em> accumulated points are clustered again. A blob gets an id only once its
                        points are dense enough. There is no tracking between steps. If a cluster that starts at an earlier index appears later,
                        the ids after it shift.
                    </p>
                    <p>
                        With the default parameters all three blobs are dense enough at step 0. At a range of 4–5 m, neighboring points are{" "}
                        <InlineMath math="r \cdot \Delta\theta \approx 0.07\,\text{m}"/> apart, well within{" "}
                        <InlineMath math="\varepsilon = 0.2"/>. The ids 0, 1 and 2 therefore match the ground truth from the first step. The final
                        cluster centers lie near the <em>faces</em> of the blobs and not at their centers: B is estimated at x = 5.9999, while the
                        cell <em>center</em> is at 6.25. A beam stops at the surface it hits, so the estimate is biased by about half a cell. That
                        bias accounts for most of <InlineMath math="\text{landmark\_rmse} = 0.2389"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        시나리오는 벽이 없는 공간에 셀 하나 크기의 blob 세 개가 (4.75, 1.25), (6.25, 1.75), (4.75, 2.25)에 놓인 것이다. ground truth
                        landmark는 start pose에서 본 bearing 순서로 적혀 있다(A −7.1°, B 0°, C +7.1°). 빔도 각도 순서이므로{" "}
                        <em>스캔 순서</em>대로 발견한 cluster의 id는 ground truth의 id와 같아진다. 로봇은{" "}
                        <InlineMath math="y = 1.75"/>를 따라 동쪽으로 0.25 m씩 직진한다. 스텝마다 빔이 맞은 점을 world로 옮겨 목록 하나에 계속
                        쌓고, <em>쌓인 점 전부</em>를 다시 clustering한다. blob은 점이 충분히 조밀해진 뒤에야 id를 얻는다. 스텝 사이에 tracking은 하지
                        않는다. 그래서 더 앞선 인덱스에서 시작하는 cluster가 나중에 생기면 그 뒤의 id가 하나씩 밀린다.
                    </p>
                    <p>
                        기본 파라미터에서는 세 blob 모두 스텝 0부터 충분히 조밀하다. 4–5 m 거리에서 이웃한 점의 간격은{" "}
                        <InlineMath math="r \cdot \Delta\theta \approx 0.07\,\text{m}"/>로 <InlineMath math="\varepsilon = 0.2"/>보다 훨씬 작다.
                        따라서 id 0, 1, 2가 첫 스텝부터 ground truth와 일치한다. 최종 중심점은 blob의 중심이 아니라 <em>표면</em> 근처에 놓인다. B의
                        추정값은 x = 5.9999이고 셀의 <em>중심</em>은 6.25다. 빔이 표면에서 멈추므로 추정이 반 셀쯤 치우친다.{" "}
                        <InlineMath math="\text{landmark\_rmse} = 0.2389"/>의 대부분은 이 치우침에서 온다.
                    </p>
                </>}
            />

            <h2>{t("A Density-Based Notion of Clusters", "밀도로 정의한 cluster")}</h2>
            <T
                en={<>
                    <p>
                        DBSCAN (Ester, Kriegel, Sander &amp; Xu, KDD 1996) defines clusters by density and not by the distance to a center. A point is
                        a <em>core</em> point if the closed ball of radius <InlineMath math="\varepsilon"/> around it (
                        <InlineMath math="dx^2 + dy^2 \le \varepsilon^2"/>) holds at least <InlineMath math="\text{min\_pts}"/> points,{" "}
                        <em>including itself</em>. A cluster starts from a core point and takes in every point within reach. If a point it takes in is
                        also a core point, the cluster grows on from there. If not, the point is a border point: it belongs to the cluster but does
                        not extend it. A point visited while its neighborhood is too sparse is labeled noise.
                    </p>
                    <BlockMath math="N_\varepsilon(p) = \{q : dx^2 + dy^2 \le \varepsilon^2\}, \qquad \text{core} \iff |N_\varepsilon(p)| \ge \text{min\_pts}, \qquad c_k = \frac{1}{n}\sum_{j \in C_k} x_j"/>
                    <p>
                        This implementation differs from the paper in one respect. In the paper, a point labeled noise can later be added to a cluster
                        as a border point when a core point reaches it. Here <em>a noise label is final</em>, so membership of border points depends on
                        the visiting order. Take four collinear points one unit apart with{" "}
                        <InlineMath math="\varepsilon = 1.0, \text{min\_pts} = 3"/>. In the order ((0,0),(1,0),(2,0),(3,0)) the result is one cluster
                        [(1,0),(2,0),(3,0)]. The point (0,0) has only two points in its neighborhood when it is visited, so it stays noise. In the
                        reverse order, (0,0) is a member and (3,0) is noise. The algorithm of the paper would include all four points in both cases.
                        Cluster ids follow the index of the first core point of each cluster, not its position in space.
                    </p>
                </>}
                ko={<>
                    <p>
                        DBSCAN(Ester, Kriegel, Sander &amp; Xu, KDD 1996)은 중심까지의 거리가 아니라 밀도로 cluster를 정의한다. 어떤 점을 중심으로
                        반지름 <InlineMath math="\varepsilon"/>인 닫힌 원(<InlineMath math="dx^2 + dy^2 \le \varepsilon^2"/>) 안에{" "}
                        <em>자기 자신을 포함해</em> <InlineMath math="\text{min\_pts}"/>개 이상의 점이 있으면 그 점은 <em>core</em> point이다.
                        cluster는 core point 하나에서 시작해 닿는 점을 모두 받아들인다. 받아들인 점도 core이면 거기서 다시 뻗어 나간다. core가 아니면
                        border point이다. border point는 cluster에 속하지만 cluster를 넓히지는 않는다. 방문했을 때 주변이 성긴 점은 noise로 표시한다.
                    </p>
                    <BlockMath math="N_\varepsilon(p) = \{q : dx^2 + dy^2 \le \varepsilon^2\}, \qquad \text{core} \iff |N_\varepsilon(p)| \ge \text{min\_pts}, \qquad c_k = \frac{1}{n}\sum_{j \in C_k} x_j"/>
                    <p>
                        이 구현은 논문과 한 가지가 다르다. 논문에서는 noise로 표시된 점도 나중에 core point에서 닿으면 border point로 cluster에 들어간다.
                        여기서는 <em>한번 noise로 표시하면 바꾸지 않는다</em>. 그래서 border point의 소속이 방문 순서에 따라 달라진다. 간격이 1인 일직선 위의
                        네 점을 <InlineMath math="\varepsilon = 1.0, \text{min\_pts} = 3"/>으로 묶는다고 하자. ((0,0),(1,0),(2,0),(3,0)) 순서로 넣으면
                        cluster 하나 [(1,0),(2,0),(3,0)]이 나온다. (0,0)은 방문할 때 ε-neighborhood에 점이 둘뿐이라 noise로 남는다. 순서를 거꾸로 하면 (0,0)이
                        cluster에 들어가고 (3,0)이 noise가 된다. 논문의 알고리즘이라면 두 경우 모두 네 점이 전부 포함된다. cluster id는 공간상의
                        위치가 아니라 각 cluster에서 처음 방문한 core point의 인덱스 순서를 따른다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Points are visited in index order, which is the order in which they were accumulated. The neighbor list of a cluster grows while it
                    is being traversed. The output has no uncertainty: <InlineMath math="s_x/s_y"/> are not reported. Attaching a covariance to each
                    landmark is the job of the filter_based section.
                </p>}
                ko={<p>
                    점은 인덱스 순서, 즉 쌓인 순서대로 방문한다. cluster의 이웃 목록은 순회하는 도중에 늘어난다. 출력에는 불확실성이 없고{" "}
                    <InlineMath math="s_x/s_y"/>도 내보내지 않는다. landmark마다 covariance를 추정하는 일은 filter_based 섹션에서 한다.
                </p>}
            />
            <Pseudocode code={`cluster(points, eps, min_pts):                                   # after Ester et al.; noise labels are final here
    labels ← UNVISITED for all points
    for i ascending:
        if labels[i] ≠ UNVISITED: continue                         # already a member or noise
        N ← {j : dx² + dy² ≤ eps²}                                 # closed ball; the point counts itself
        if |N| < min_pts: labels[i] ← NOISE; continue
        k ← next id; members ← [p_i]; labels[i] ← k                # id = order of discovery
        j ← 0
        while j < |N|:                                             # N grows during the loop
            q ← N[j]; j ← j + 1
            if labels[q] ≠ UNVISITED: continue                     # the paper would add a NOISE point here
            N_q ← neighborhood(q)
            if |N_q| ≥ min_pts:                                    # only a core point extends the cluster
                append every still-UNVISITED m ∈ N_q to N, ascending
            labels[q] ← k; members.append(p_q)                     # core or border point joins
    return clusters                                                # noise points are left out

run(step):
    t = 0: pose ← declared start pose (x₀, y₀, θ₀)
    t ≥ 1: pose ← pose ⊕ odom_t                                    # the pose comes from odometry
    for each scan point z in beam order: points.append(robotToWorld(z, pose))
    clusters ← cluster(points, eps, min_pts)                        # all accumulated points, every step
    landmark k ← (Σx/n, Σy/n) over its members
    emit pose_estimated(t, pose); emit landmarks_updated(t, landmarks)   # no sx/sy`}
            />
            <T
                en={<ol>
                    <li><strong>Id and position.</strong> The id is the order of discovery (ascending index of the first core point), and the position is
                        the mean of the members.</li>
                    <li><strong>Neighborhood.</strong> The comparisons are <InlineMath math="\le \varepsilon"/> and{" "}
                        <InlineMath math="\ge \text{min\_pts}"/>. A point at distance exactly <InlineMath math="\varepsilon"/> is a neighbor, and the
                        center counts toward min_pts.</li>
                    <li><strong>Pose.</strong> It is the start pose composed with odometry, so the result depends on the odometry. Rebuilding the episode
                        with <InlineMath math="\sigma_{xy} = \sigma_\theta = 5"/> scatters the accumulated points into 33 clusters instead of three. ATE
                        becomes 12.878. The landmark_rmse of 0.2514 looks harmless only because it is computed over matching ids.</li>
                    <li><strong>Output.</strong> The pose, followed by the landmark list, both without uncertainty.</li>
                </ol>}
                ko={<ol>
                    <li><strong>id와 위치.</strong> id는 발견 순서(첫 core point의 인덱스 오름차순)이고, 위치는 속한 점들의 평균이다.</li>
                    <li><strong>Neighborhood.</strong> 거리는 <InlineMath math="\le \varepsilon"/>, 개수는{" "}
                        <InlineMath math="\ge \text{min\_pts}"/>로 비교한다. 거리가 꼭 <InlineMath math="\varepsilon"/>인 점도 이웃이고, 중심점 자신도
                        min_pts에 포함해 센다.</li>
                    <li><strong>Pose.</strong> start pose에 odometry를 합성한 값이므로 결과가 odometry에 의존한다. 같은 에피소드를{" "}
                        <InlineMath math="\sigma_{xy} = \sigma_\theta = 5"/>로 다시 만들면 쌓인 점들이 흩어져 cluster가 세 개가 아니라 33개가 되고 ATE는
                        12.878이 된다. landmark_rmse가 0.2514로 멀쩡해 보이는 것은 id가 일치하는 landmark로만 계산하기 때문이다.</li>
                    <li><strong>출력.</strong> pose를 먼저, landmark 목록을 다음에 내보낸다. 둘 다 불확실성은 없다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The sandbox below runs the estimator in your browser on blobs01_line. With the default values the three clusters exist from step 0
                        with the same ids as the ground truth, and their centers settle on the blob faces (B at x = 5.9999, center 6.25). ATE and RPE are 0,
                        and <InlineMath math="\text{landmark\_rmse} \approx 0.2389"/>, mostly the half-cell offset between face and center.
                    </p>
                    <p>
                        Setting <code>eps</code> from 0.2 to 0.75 merges the two blobs that are 1 m apart in y into one cluster with its center at (4.518,
                        1.75). Id 0 now stands for A and C together, B becomes id 1, and there is no estimate with C's id. As a result{" "}
                        <InlineMath math="\text{landmark\_rmse}"/> rises to 0.4279. Setting <code>min_pts</code> from 4 to 16 leaves no core point at step
                        0. As the robot approaches, A and C appear at step 2 and B at step 3. B then takes id 1, and C moves from id 1 to id 2. The final
                        landmarks hardly change (rmse 0.2404).
                    </p>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 blobs01_line에서 이 추정기를 브라우저로 실행한다. 기본값에서는 세 cluster가 스텝 0부터 ground truth와 같은 id로
                        존재하고, 중심점은 blob의 표면에 자리 잡는다(B는 x = 5.9999, 셀 중심은 6.25). ATE와 RPE는 0이고{" "}
                        <InlineMath math="\text{landmark\_rmse} \approx 0.2389"/>이다. 대부분은 표면과 중심 사이의 반 셀 차이다.
                    </p>
                    <p>
                        <code>eps</code>를 0.2에서 0.75로 키우면 y로 1 m 떨어진 두 blob이 하나의 cluster로 합쳐지고, 중심은 (4.518, 1.75)가 된다. 이제
                        id 0은 A와 C를 함께 나타내고 B는 id 1이 되며, C의 id에 해당하는 추정은 없다. 그 결과{" "}
                        <InlineMath math="\text{landmark\_rmse}"/>가 0.4279로 커진다. <code>min_pts</code>를 4에서 16으로 올리면 스텝 0에는 core point가
                        없다. 로봇이 다가가면서 A와 C가 스텝 2에, B가 스텝 3에 나타난다. 이때 B가 id 1을 차지하고 C는 id 1에서 2로 밀린다. 최종 landmark
                        위치는 거의 변하지 않는다(rmse 0.2404).
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "blobs01_line"}]}
                run={runDbscan}
                params={{x0: 0.75, y0: 1.75, theta_deg: 0, eps: 0.2, min_pts: 4}}
                chips={[{key: "eps", values: [0.2, 0.75]}, {key: "min_pts", values: [4, 16]}]}
                label={t(
                    "DBSCAN on three blobs. With eps = 0.75, A and C merge and rmse rises from 0.2389 to 0.4279. With min_pts = 16, the ids appear later.",
                    "blob 세 개의 DBSCAN. eps를 0.75로 키우면 A와 C가 합쳐져 rmse가 0.2389에서 0.4279로 커지고, min_pts를 16으로 올리면 id가 늦게 생긴다.",
                )}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    These are the repository's Python and C++ sources. Both visit the points in the same order, so they produce the same clusters and ids.
                    The sandbox above runs a TypeScript version of the same algorithm. Besides the start pose, the algorithm has two parameters:{" "}
                    <code>eps</code> and <code>min_pts</code>.
                </p>}
                ko={<p>
                    저장소의 Python·C++ 소스다. 두 구현은 점을 같은 순서로 방문하므로 cluster와 id가 같다. 위 sandbox는 같은 알고리즘을 TypeScript로
                    옮긴 것이다. start pose를 빼면 파라미터는 <code>eps</code>와 <code>min_pts</code> 두 개다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/slam/features/dbscan.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/slam/features/dbscan.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/slam/features/dbscan.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/slam/features/dbscan.hpp`,
                            },
                            {
                                name: "cpp/src/features/dbscan.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/features/dbscan.cpp`,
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
                    M. Ester, H.-P. Kriegel, J. Sander, X. Xu,{" "}
                    <a href="https://cdn.aaai.org/KDD/1996/KDD96-037.pdf" target="_blank" rel="noopener noreferrer">
                        <em>A density-based algorithm for discovering clusters in large spatial databases with noise</em>
                    </a>,
                    Proc. 2nd International Conference on Knowledge Discovery and Data Mining (KDD), 226–231, 1996 — the original algorithm: core points,
                    border points, noise and density-reachability.
                </li>
                <li>
                    H.-P. Kriegel, P. Kröger, J. Sander, A. Zimek,{" "}
                    <a href="https://doi.org/10.1002/widm.30" target="_blank" rel="noopener noreferrer">
                        <em>Density-based clustering</em>
                    </a>,
                    WIREs Data Mining and Knowledge Discovery 1(3):231–240, 2011 — a survey of density-based clustering.
                </li>
            </ol>
        </>
    )
}

export default DbscanPage
