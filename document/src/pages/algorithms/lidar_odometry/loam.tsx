import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import LoamDemo from "../../../components/panels/lidar_odometry/LoamDemo";
import pyImpl from "../../../../../python/slam/lidar_odometry/loam.py?raw";
import pyAlignment from "../../../../../python/slam/core/alignment.py?raw";
import pyFeatures from "../../../../../python/slam/core/lidar_features.py?raw";
import cppHeader from "../../../../../cpp/include/slam/lidar_odometry/loam.hpp?raw";
import cppImpl from "../../../../../cpp/src/lidar_odometry/loam.cpp?raw";
import cppAlignment from "../../../../../cpp/src/core/alignment.cpp?raw";
import cppFeatures from "../../../../../cpp/src/core/lidar_features.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `for each sweep k:
    # 1 features
    c = curvature of every return;  drop unreliable returns
    per ring and sector: 2 edges (largest c), 4 planes (smallest c)

    # 2 odometry, every sweep (10 Hz)
    M = motion of the previous sweep
    repeat:
        y = M * deskewed features
        edge  -> line through 2 edge targets of the previous sweep,   P = I - u u^T
        plane -> plane through 3 plane targets of the previous sweep, P = n n^T
        w = bisquare(|P (y - q)| / sigma) / sigma^2
        H = sum w J^T P J;   b = -sum w J^T P (y - q)
        M = Exp(solution of H x = b in the determined directions) M
    T_odom = T_odom M
    deskew the sweep with M; keep its features as the next targets

    # 3 mapping, every tenth sweep (1 Hz)
    T = T_correction T_odom
    repeat:
        y = T * features
        line or plane fitted to the 5 nearest points of the map
        same H, b and step for T
    T_correction = T T_odom^-1
    insert the features into the map, one point per voxel

    # 4 output, every sweep
    pose = T_correction T_odom`

const LoamPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    LiDAR Odometry and Mapping (LOAM; Zhang &amp; Singh, 2014) estimates the motion of a 3D LiDAR and builds a
                    map without wheel odometry. Two ideas make it fast enough for real time. It aligns a few hundred points
                    on edges and planes instead of all returns, and it divides the work: an odometry step aligns
                    consecutive sweeps at 10 Hz and drifts, and a mapping step aligns to the accumulated map at 1 Hz and
                    removes most of this drift. LeGO-LOAM (Shan &amp; Englot, 2018) adds a segmentation of the ground for
                    robots that drive on it. This page derives the features, the residuals and the two stages.
                </p>}
                ko={<p>
                    LiDAR Odometry and Mapping(LOAM, Zhang &amp; Singh, 2014)은 wheel odometry 없이 3D LiDAR의 움직임을 추정하고 지도를 만든다. 실시간으로 동작하는 이유는 두 가지다. 모든 점 대신 edge와 평면
                    위의 점 수백 개만 정렬한다. 또한 일을 둘로 나눈다. odometry는 연속한 sweep을 10 Hz로 정렬하고 drift가 생긴다. mapping은 누적한 지도에 1 Hz로 정렬해 이 drift를 대부분 없앤다.
                    LeGO-LOAM(Shan &amp; Englot, 2018)은 땅 위를 달리는 로봇을 위해 ground segmentation을 더한다. 이 페이지에서는 feature와 residual, 두 단계를 유도한다.
                </p>}
            />
            <T
                en={<p>
                    <strong>Given</strong> are the sweeps of a spinning LiDAR with a time stamp and a ring for every return, the
                    start pose and the start velocity. <strong>Sought</strong> are the pose at the end of every sweep and a
                    map of edge and plane points. The assumptions are a static scene that contains edges and planes, and a
                    velocity that changes little between two sweeps. Aligning full scans as in <PageLink slug="gicp"/> needs a
                    normal for every point and accumulates the error of every pair. Here the selection of points avoids the
                    first and the map the second.
                </p>}
                ko={<p>
                    <strong>주어지는 것</strong>은 회전하는 LiDAR의 sweep과 점마다의 측정 시각과 ring, 그리고 시작 pose와 시작 속도다. <strong>구하는 것</strong>은 sweep이 끝날 때마다의 pose와, edge 점과
                    plane 점으로 이루어진 지도다. 장면은 정지해 있고 edge와 평면을 포함하며, 이웃한 두 sweep 사이에 속도가 거의 변하지 않는다고 가정한다. <PageLink slug="gicp"/>처럼 스캔 전체를 정렬하면 점마다 normal이 필요하고
                    쌍마다 생긴 오차가 쌓인다. 여기서는 점을 골라 앞의 계산을 피하고, 지도를 써서 뒤의 문제를 줄인다.
                </p>}
            />

            <h2>Curvature</h2>
            <T
                en={<p>
                    LOAM classifies a return by the shape of its ring around it. Let <InlineMath math="\mathcal S_i"/> be the{" "}
                    <InlineMath math="w"/> returns before and the <InlineMath math="w"/> returns after point{" "}
                    <InlineMath math="i"/> on the same ring. The paper calls the following value the smoothness of the local
                    surface, and implementations call it curvature:
                </p>}
                ko={<p>
                    LOAM은 ring에서 점 둘레의 모양을 보고 점을 분류한다. 같은 ring에서 점 <InlineMath math="i"/>의 앞뒤로 <InlineMath math="w"/>개씩인 점들을 <InlineMath math="\mathcal S_i"/>라고 하자. 논문에서는 다음
                    값을 local surface의 smoothness라고 부르고, 구현에서는 curvature라고 부른다.
                </p>}
            />
            <BlockMath math="c_i = \frac{1}{|\mathcal S_i|\,\|p_i\|} \Bigl\| \sum_{j \in \mathcal S_i} (p_i - p_j) \Bigr\|"/>
            <Terms items={[
                ["c_i", t("new term: curvature of point i, without unit", "새로 추가된 항. 점 i의 curvature. 단위가 없다")],
                ["p_i", t("return in the LiDAR frame", "LiDAR frame에서 나타낸 점")],
                ["\\mathcal S_i", t("new term: the w neighbors on either side on the same ring, 2w points", "새로 추가된 항. 같은 ring에서 양쪽으로 w개씩인 이웃. 모두 2w개다")],
                ["\\|p_i\\|", t("range of the return, which compensates the wider spacing at a distance", "점의 range. 멀수록 점 간격이 넓어지는 것을 보정한다")],
            ]}/>
            <T
                en={<p>
                    On a straight wall with equal spacing the differences to the left and to the right cancel and{" "}
                    <InlineMath math="c = 0"/>. At a corner they add up. For example, take{" "}
                    <InlineMath math="w = 2"/> and a right angle at <InlineMath math="p_i = (3, 4, 0)"/> with neighbors at{" "}
                    <InlineMath math="(1,4,0), (2,4,0), (3,3,0), (3,2,0)"/>. The differences sum to{" "}
                    <InlineMath math="(3, 3, 0)"/>, so <InlineMath math="c = \sqrt{18}/(4 \cdot 5) = 0.212"/>. For rays that are{" "}
                    <InlineMath math="\Delta"/> apart, expanding the positions in <InlineMath math="\Delta"/> gives
                </p>}
                ko={<p>
                    곧은 벽에서 점 간격이 같으면 왼쪽과 오른쪽의 차이가 상쇄되어 <InlineMath math="c = 0"/>이다. 모서리에서는 차이가 더해진다. <InlineMath math="w = 2"/>이고{" "}
                    <InlineMath math="p_i = (3, 4, 0)"/>에서 벽이 직각으로 꺾이며 이웃이 <InlineMath math="(1,4,0), (2,4,0), (3,3,0), (3,2,0)"/>인 경우를 계산해 보자. 차이의 합이{" "}
                    <InlineMath math="(3, 3, 0)"/>이므로 <InlineMath math="c = \sqrt{18}/(4 \cdot 5) = 0.212"/>다. 광선 사이의 각도가 <InlineMath math="\Delta"/>일 때 위치를{" "}
                    <InlineMath math="\Delta"/>로 전개하면 다음과 같다.
                </p>}
            />
            <BlockMath math="c_{\text{corner}} \approx \frac{(w+1)\,\Delta}{2}, \qquad c_{\text{wall}} \approx \frac{(w+1)(2w+1)}{6}\,\Delta^2\, \frac{\tan\gamma}{\cos\gamma}"/>
            <Terms items={[
                ["c_{\\text{corner}}", t("curvature of a right-angled corner that is seen symmetrically", "좌우 대칭으로 보이는 직각 모서리의 curvature")],
                ["c_{\\text{wall}}", t("curvature of a plane wall", "평평한 벽의 curvature")],
                ["\\Delta", t("new term: angle between neighboring rays of a ring (rad)", "새로 추가된 항. 한 ring에서 이웃한 광선 사이의 각도 (rad)")],
                ["\\gamma", t("new term: angle between the ray and the normal of the wall", "새로 추가된 항. 광선과 벽의 normal 사이의 각도")],
                ["w", t("number of neighbors on either side", "한쪽 이웃의 개수")],
            ]}/>
            <Proof title={t("Derivation of the two approximations", "두 근사식의 유도")}>
                <T
                    en={<p>
                        Step 1, wall. Put the wall at the distance <InlineMath math="h"/> from the sensor. The ray{" "}
                        <InlineMath math="k"/> steps away hits it at the position{" "}
                        <InlineMath math="h\tan(\gamma + k\Delta)"/> along the wall. The odd terms of the expansion cancel between{" "}
                        <InlineMath math="k"/> and <InlineMath math="-k"/>, and the second derivative of the tangent is{" "}
                        <InlineMath math="2\tan\gamma/\cos^2\gamma"/>:
                    </p>}
                    ko={<p>
                        1단계, 벽. 센서에서 벽까지의 거리를 <InlineMath math="h"/>라고 하자. <InlineMath math="k"/>칸 떨어진 광선은 벽을 따라 <InlineMath math="h\tan(\gamma + k\Delta)"/>인 곳에 맞는다. 전개하면
                        홀수 차수의 항은 <InlineMath math="k"/>와 <InlineMath math="-k"/>에서 상쇄되고, tangent의 이계도함수는 <InlineMath math="2\tan\gamma/\cos^2\gamma"/>다.
                    </p>}
                />
                <BlockMath math="\Bigl\| \sum_{j} (p_i - p_j) \Bigr\| \approx h\, \frac{2\tan\gamma}{\cos^2\gamma}\, \Delta^2 \sum_{k=1}^{w} k^2, \qquad \sum_{k=1}^{w} k^2 = \frac{w(w+1)(2w+1)}{6}"/>
                <Terms items={[
                    ["h", t("distance of the wall from the sensor", "센서에서 벽까지의 거리")],
                    ["\\gamma,\\ \\Delta", t("angle of incidence and angle between neighboring rays", "입사각과 이웃한 광선 사이의 각도")],
                    ["k", t("number of steps between the ray and point i", "점 i의 광선에서 떨어진 칸 수")],
                ]}/>
                <T
                    en={<p>
                        Step 2. Dividing by <InlineMath math="2w\,\|p_i\| = 2w\,h/\cos\gamma"/> gives the second formula.
                    </p>}
                    ko={<p>
                        2단계. <InlineMath math="2w\,\|p_i\| = 2w\,h/\cos\gamma"/>로 나누면 둘째 식이 된다.
                    </p>}
                />
                <T
                    en={<p>
                        Step 3, corner. Both walls make 45° with the central ray. The ray at the angle{" "}
                        <InlineMath math="k\Delta"/> hits a wall about <InlineMath math="\|p_i\|\,k\Delta"/> nearer to the
                        sensor or farther away, on both sides with the same sign. The lateral parts cancel:
                    </p>}
                    ko={<p>
                        3단계, 모서리. 두 벽이 모두 가운데 광선과 45°를 이룬다. 각도 <InlineMath math="k\Delta"/>의 광선은 모서리보다 센서에서 약 <InlineMath math="\|p_i\|\,k\Delta"/>만큼 가깝거나 먼 곳에 맞고, 부호는
                        양쪽에서 같다. 옆 방향 성분은 상쇄된다.
                    </p>}
                />
                <BlockMath math="\Bigl\| \sum_{j} (p_i - p_j) \Bigr\| \approx 2\,\|p_i\|\,\Delta \sum_{k=1}^{w} k = \|p_i\|\,\Delta\, w(w+1)"/>
                <Terms items={[
                    ["\\|p_i\\|", t("range of the corner", "모서리까지의 range")],
                    ["\\Delta,\\ w", t("angle between neighboring rays and number of neighbors on either side", "이웃한 광선 사이의 각도와 한쪽 이웃의 개수")],
                ]}/>
                <T
                    en={<p>
                        Dividing by <InlineMath math="2w\,\|p_i\|"/> gives <InlineMath math="(w+1)\Delta/2"/>.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <InlineMath math="2w\,\|p_i\|"/>로 나누면 <InlineMath math="(w+1)\Delta/2"/>다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    Neither value depends on the distance, so one threshold serves all ranges. With{" "}
                    <InlineMath math="w = 5"/> and <InlineMath math="\Delta = 2°"/> a corner has{" "}
                    <InlineMath math="c \approx 0.10"/> and a wall at 45° has 0.019. The threshold 0.05 separates them. The
                    wall reaches it at an angle of about 60°. A sensor with <InlineMath math="\Delta = 0.2°"/> gives a corner
                    0.010 and the same wall 0.0002, a much larger ratio.
                </p>}
                ko={<p>
                    두 값 모두 거리와 무관하므로 threshold 하나를 모든 range에 쓸 수 있다. <InlineMath math="w = 5"/>, <InlineMath math="\Delta = 2°"/>이면 모서리는 <InlineMath math="c \approx 0.10"/>, 45°로
                    본 벽은 0.019다. threshold 0.05가 둘을 나눈다. 벽도 약 60°로 비스듬히 보면 이 값에 이른다. <InlineMath math="\Delta = 0.2°"/>인 센서에서는 모서리가 0.010, 같은 벽이 0.0002로 두 값의 비가 훨씬
                    크다.
                </p>}
            />

            <h2>{t("Edge and Plane Features", "Edge feature와 plane feature")}</h2>
            <T
                en={<>
                    <p>
                        Returns with a large curvature become <em>edge features</em>, those with a small one{" "}
                        <em>plane features</em>. Each ring is divided into four sectors, and a sector supplies at most two edges
                        and four planes, so that the features surround the robot. A selected return excludes its neighbors within{" "}
                        <InlineMath math="w"/> steps. Two kinds of returns are never selected:
                    </p>
                    <ul>
                        <li>
                            <strong>Boundaries of occluded regions.</strong> Where a near object hides a part of a wall, the
                            visible part of the wall ends. This end looks like an edge, but it moves with the sensor.
                        </li>
                        <li>
                            <strong>Surfaces almost parallel to the beam.</strong> Neighboring returns lie far apart, and small
                            errors of the angle become large errors of the range.
                        </li>
                    </ul>
                    <p>
                        The code detects both by the difference of neighboring ranges. If it exceeds 10% of the nearer range, the{" "}
                        <InlineMath math="w"/> returns on the farther side are dropped. A larger set of returns, up to ten
                        edges per sector and all flat returns thinned to one per 0.4 m on each ring, is stored as the targets
                        for the next sweep. In the hall a sweep of 2880 returns yields on average 98 edges and 221 planes.
                    </p>
                </>}
                ko={<>
                    <p>
                        curvature가 큰 점은 <em>edge feature</em>, 작은 점은 <em>plane feature</em>가 된다. ring마다 네 sector로 나누고 sector 하나에서 edge는 두 개, plane은 네 개까지만 고른다. 그래야 feature가
                        로봇 둘레에 고르게 놓인다. 점을 하나 고르면 <InlineMath math="w"/>칸 안의 이웃은 제외한다. 다음 두 종류의 점은 고르지 않는다.
                    </p>
                    <ul>
                        <li>
                            <strong>가려진 영역의 경계.</strong> 가까운 물체가 벽의 일부를 가리면 벽의 보이는 부분이 거기서 끝난다. 이 끝은 edge처럼 보이지만 센서가 움직이면 함께 움직인다.
                        </li>
                        <li>
                            <strong>빔과 거의 나란한 표면.</strong> 이웃한 점이 멀리 떨어지고, 각도의 작은 오차가 range의 큰 오차가 된다.
                        </li>
                    </ul>
                    <p>
                        코드에서는 둘 다 이웃한 range의 차이로 찾는다. 차이가 가까운 쪽 range의 10%를 넘으면 먼 쪽의 점 <InlineMath math="w"/>개를 버린다. 다음 sweep의 target으로는 더 많은 점을 저장한다. edge는 sector마다
                        10개까지, 평평한 점은 ring마다 0.4 m에 하나씩 남긴다. 홀에서는 점 2880개인 sweep 하나에서 평균 edge 98개와 plane 221개를 얻는다.
                    </p>
                </>}
            />

            <h2>{t("Point-to-Line and Point-to-Plane Distances", "Point-to-line 거리와 point-to-plane 거리")}</h2>
            <T
                en={<p>
                    Let <InlineMath math="y"/> be a feature moved by the current estimate. For an edge feature, let{" "}
                    <InlineMath math="q_1"/> be the nearest edge target of the previous sweep and <InlineMath math="q_2"/> the
                    nearest one on another ring close by. One ring crosses an edge only once, so two rings are needed for the
                    direction of the line. For a plane feature, <InlineMath math="q_1"/> is the nearest plane target,{" "}
                    <InlineMath math="q_2"/> the next one on the same ring and <InlineMath math="q_3"/> one on another ring,
                    so that the three points are not on a line. The distances are
                </p>}
                ko={<p>
                    현재 추정으로 옮긴 feature를 <InlineMath math="y"/>라고 하자. edge feature에서는 직전 sweep에서 가장 가까운 edge target이 <InlineMath math="q_1"/>, 가까운 다른 ring에서 가장 가까운 것이{" "}
                    <InlineMath math="q_2"/>다. ring 하나는 edge와 한 번만 만나므로 직선의 방향을 알려면 ring이 두 개 필요하다. plane feature에서는 가장 가까운 plane target이 <InlineMath math="q_1"/>, 같은 ring의
                    다음 점이 <InlineMath math="q_2"/>, 다른 ring의 점이 <InlineMath math="q_3"/>이다. 그래야 세 점이 한 직선 위에 놓이지 않는다. 거리는 다음과 같다.
                </p>}
            />
            <BlockMath math="d_E = \frac{\|(y - q_1) \times (y - q_2)\|}{\|q_1 - q_2\|}, \qquad d_H = \frac{\bigl|(y - q_1)^\top \bigl( (q_1 - q_2) \times (q_1 - q_3) \bigr)\bigr|}{\|(q_1 - q_2) \times (q_1 - q_3)\|}"/>
            <Terms items={[
                ["d_E", t("new term: distance of an edge feature from its line", "새로 추가된 항. edge feature에서 직선까지의 거리")],
                ["d_H", t("new term: distance of a plane feature from its plane", "새로 추가된 항. plane feature에서 평면까지의 거리")],
                ["y", t("feature moved by the current estimate", "현재 추정으로 옮긴 feature")],
                ["q_1,\\ q_2,\\ q_3", t("new term: target points that define the line or the plane", "새로 추가된 항. 직선이나 평면을 정하는 target 점")],
            ]}/>
            <T
                en={<p>
                    The cross product in <InlineMath math="d_E"/> is the area of a parallelogram with the base{" "}
                    <InlineMath math="\|q_1 - q_2\|"/>, and the triple product in <InlineMath math="d_H"/> the volume of a
                    parallelepiped. With the unit direction <InlineMath math="u"/> of the line, the unit normal{" "}
                    <InlineMath math="n"/> of the plane and <InlineMath math="e = y - q_1"/>, both squares have the form of{" "}
                    <PageLink slug="gicp"/>:
                </p>}
                ko={<p>
                    <InlineMath math="d_E"/>의 cross product는 밑변이 <InlineMath math="\|q_1 - q_2\|"/>인 평행사변형의 넓이이고, <InlineMath math="d_H"/>의 triple product는 평행육면체의 부피다. 직선의 unit
                    direction을 <InlineMath math="u"/>, 평면의 unit normal을 <InlineMath math="n"/>, <InlineMath math="e = y - q_1"/>이라고 하면 두 제곱은 모두 <PageLink slug="gicp"/>에서 본 꼴이다.
                </p>}
            />
            <BlockMath math="d_E^2 = e^\top \underbrace{(I - u u^\top)}_{P_E}\, e, \qquad d_H^2 = e^\top \underbrace{n n^\top}_{P_H}\, e"/>
            <Terms items={[
                ["P_E,\\ P_H", t("new term: projectors on the two directions across the line and on the normal of the plane", "새로 추가된 항. 직선에 수직인 두 방향으로의 projector와 평면의 normal로의 projector")],
                ["e", t("difference between the feature and its first target point", "feature와 첫 target 점의 차이")],
                ["u,\\ n", t("unit direction of the line and unit normal of the plane", "직선의 unit direction과 평면의 unit normal")],
            ]}/>
            <T
                en={<p>
                    A line leaves one direction free and a plane two. The moved point changes by{" "}
                    <InlineMath math="J x"/> with <InlineMath math="J = [\,I\ \ {-[y]_\times}]"/>, so the normal equations are
                    those of <PageLink slug="gicp"/> with <InlineMath math="M = P/\sigma^2"/>. The paper differentiates the scalar
                    distances instead. For <InlineMath math="d_E > 0"/> the gradient is a unit vector:
                </p>}
                ko={<p>
                    직선은 한 방향을, 평면은 두 방향을 구속하지 않는다. 옮긴 점은 <InlineMath math="J = [\,I\ \ {-[y]_\times}]"/>에 대해 <InlineMath math="J x"/>만큼 변하므로, normal equation은 그 페이지의
                    식에서 <InlineMath math="M = P/\sigma^2"/>으로 둔 것과 같다. 논문에서는 스칼라인 거리를 직접 미분한다. <InlineMath math="d_E > 0"/>이면 gradient는 unit vector다.
                </p>}
            />
            <BlockMath math="\frac{\partial d_E}{\partial x} = g^\top J = \begin{bmatrix} g^\top & (y \times g)^\top \end{bmatrix}, \quad g = \frac{P_E\,e}{d_E}, \qquad \frac{\partial d_H}{\partial x} = \pm\begin{bmatrix} n^\top & (y \times n)^\top \end{bmatrix}"/>
            <Terms items={[
                ["g", t("new term: unit vector from the line to the feature, perpendicular to the line", "새로 추가된 항. 직선에서 feature로 향하는, 직선에 수직인 unit vector")],
                ["x", t("change of the pose: translation and rotation vector, applied on the left", "pose의 변화. 병진과 rotation vector이며 왼쪽에 곱한다")],
                ["J", t("3 × 6 Jacobian of the moved point", "옮긴 점의 3 × 6 Jacobian")],
                ["P_E,\\ e,\\ n", t("projector across the line, difference to the first target point, normal of the plane", "직선에 수직인 방향으로의 projector, 첫 target 점과의 차이, 평면의 normal")],
                ["\\pm", t("sign of the distance to the plane before the absolute value is taken", "절댓값을 취하기 전 평면까지 거리의 부호")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> A vertical edge passes through <InlineMath math="q_1 = (4, 0, 0)"/> and{" "}
                        <InlineMath math="q_2 = (4, 0, 1)"/>, and the feature is at{" "}
                        <InlineMath math="y = (4.03, 0.04, 0.5)"/>. Then <InlineMath math="P_E e = (0.03, 0.04, 0)"/>,{" "}
                        <InlineMath math="d_E = 0.05"/> m and <InlineMath math="g = (0.6, 0.8, 0)"/>. With{" "}
                        <InlineMath math="y \times g = (-0.4, 0.3, 3.2)"/> the row is{" "}
                        <InlineMath math="(0.6, 0.8, 0, -0.4, 0.3, 3.2)"/>. The height does not appear, since a vertical edge
                        says nothing about it. The entry 3.2 m belongs to the yaw.
                    </p>
                    <p>
                        Both forms have the same cost and the same gradient, because{" "}
                        <InlineMath math="d_E\,g = P_E\,e"/>. For planes they are identical. For lines the matrices differ:{" "}
                        <InlineMath math="g g^\top"/> has rank one and <InlineMath math="P_E"/> rank two, and{" "}
                        <InlineMath math="P_E - g g^\top"/> is positive semidefinite. The projector counts both directions across
                        the line. It is also defined at <InlineMath math="d_E = 0"/>, where <InlineMath math="g"/> is not, and
                        the code uses it.
                    </p>
                    <p>
                        Each distance gets the bisquare weight <InlineMath math="(1 - d^2/(5\sigma)^2)^2"/>, which is zero beyond{" "}
                        <InlineMath math="5\sigma"/>. The standard deviations are{" "}
                        <InlineMath math="\sigma = 0.15"/> m for lines and 0.03 m for planes. The location of an edge is only
                        known to a fraction of the spacing of the rays, which is 17 cm at 5 m.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> 수직인 edge가 <InlineMath math="q_1 = (4, 0, 0)"/>과 <InlineMath math="q_2 = (4, 0, 1)"/>을 지나고 feature는{" "}
                        <InlineMath math="y = (4.03, 0.04, 0.5)"/>에 있다. <InlineMath math="P_E e = (0.03, 0.04, 0)"/>, <InlineMath math="d_E = 0.05"/> m,{" "}
                        <InlineMath math="g = (0.6, 0.8, 0)"/>이다. <InlineMath math="y \times g = (-0.4, 0.3, 3.2)"/>이므로 Jacobian의 행은{" "}
                        <InlineMath math="(0.6, 0.8, 0, -0.4, 0.3, 3.2)"/>다. 높이 성분은 0이다. 수직인 edge로는 높이를 알 수 없기 때문이다. 3.2 m는 yaw의 성분이다.
                    </p>
                    <p>
                        <InlineMath math="d_E\,g = P_E\,e"/>이므로 두 방식은 비용과 gradient가 같다. 평면에서는 행렬까지 같다. 직선에서는 <InlineMath math="g g^\top"/>의 rank가 1,{" "}
                        <InlineMath math="P_E"/>의 rank가 2이고 <InlineMath math="P_E - g g^\top"/>는 positive semidefinite다. projector는 직선에 수직인 두 방향을 모두 센다. 또한{" "}
                        <InlineMath math="g"/>가 정의되지 않는 <InlineMath math="d_E = 0"/>에서도 쓸 수 있어 코드에서는 projector를 쓴다.
                    </p>
                    <p>
                        거리마다 bisquare weight <InlineMath math="(1 - d^2/(5\sigma)^2)^2"/>을 곱하고, <InlineMath math="5\sigma"/>를 넘으면 0으로 둔다. 표준편차는 직선이{" "}
                        <InlineMath math="\sigma = 0.15"/> m, 평면이 0.03 m다. edge의 위치는 광선 간격보다 조금 나은 정도로만 알 수 있고, 이 간격은 5 m에서 17 cm다.
                    </p>
                </>}
            />

            <h2>{t("The Motion Within the Current Sweep", "이번 sweep 안의 움직임")}</h2>
            <T
                en={<p>
                    The returns of the new sweep have to be deskewed, and the motion for this is the unknown (
                    <PageLink slug="motion_distortion"/>). LOAM solves for it directly. A feature measured at the fraction{" "}
                    <InlineMath math="s"/> of the sweep is moved to the start of the sweep by the fraction{" "}
                    <InlineMath math="s"/> of the motion:
                </p>}
                ko={<p>
                    새 sweep의 점도 deskewing해야 하는데, 거기에 필요한 움직임이 바로 구하려는 값이다(<PageLink slug="motion_distortion"/>). LOAM은 이 값을 직접 푼다. sweep의 비율 <InlineMath math="s"/>에서 측정한
                    feature는 움직임의 <InlineMath math="s"/>만큼만 옮겨 sweep이 시작한 시각으로 보낸다.
                </p>}
            />
            <BlockMath math="y_i = \operatorname{Exp}(s_i\,\xi)\,p_i, \qquad s_i = 1 + \frac{d_i}{D}, \qquad \frac{\partial y_i}{\partial \xi} \approx s_i \begin{bmatrix} I & -[y_i]_\times \end{bmatrix}"/>
            <Terms items={[
                ["\\xi", t("new term: twist of the whole sweep, the unknown", "새로 추가된 항. sweep 전체의 twist. 구하는 값이다")],
                ["s_i", t("new term: fraction of the sweep at which the feature was measured, 0 at the start and 1 at the end", "새로 추가된 항. feature를 측정한 시각의 sweep 안에서의 비율. 시작이 0, 끝이 1이다")],
                ["d_i,\\ D", t("time offset of the feature from the end of the sweep, and duration of the sweep", "sweep의 끝에서 잰 feature의 시각과 sweep의 길이")],
                ["p_i,\\ y_i", t("feature as measured, and in the frame at the start of the sweep", "측정한 그대로의 feature와, sweep이 시작한 시각의 frame에서 나타낸 feature")],
            ]}/>
            <T
                en={<p>
                    The targets come from the previous sweep, which was deskewed with <em>its</em> estimated motion. An error of
                    that motion therefore deforms the targets and acts on the next estimate. How it acts depends on the
                    motion used for the new sweep. The following statement treats translation along one axis with
                    correct pairs.
                </p>}
                ko={<p>
                    target은 직전 sweep에서 왔고, 그 sweep은 <em>자기</em>의 추정된 움직임으로 deskewing했다. 그 움직임이 틀렸으면 target이 일그러지고 다음 추정에 영향을 준다. 어떤 영향을 주는지는 새 sweep에 어떤 움직임을
                    쓰는지에 달려 있다. 다음은 한 축을 따른 병진에서 짝이 모두 맞을 때의 결과다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \text{motion solved jointly:}\quad & \epsilon_k = -\,\frac{\sum_i s_i(1 - s_i)}{\sum_i s_i^2}\ \epsilon_{k-1} \\ \text{motion of the previous sweep:}\quad & \epsilon_k = -\,\overline{(1 - s)}\ (x_k - x_{k-1}) \end{aligned}"/>
            <Terms items={[
                ["\\epsilon_k", t("new term: error of the estimated motion of sweep k", "새로 추가된 항. sweep k의 움직임을 추정한 오차")],
                ["x_k", t("true motion of sweep k along the axis", "그 축을 따른 sweep k의 실제 움직임")],
                ["s_i", t("fraction of the sweep at which pair i was measured, nearly the same in both sweeps", "짝 i를 측정한 시각의 sweep 안에서의 비율. 두 sweep에서 거의 같다")],
                ["\\overline{(1-s)}", t("mean of 1 − s over the pairs, 1/2 for features all around the robot", "짝 전체에서 1 − s의 평균. feature가 로봇 둘레에 고르게 있으면 1/2이다")],
            ]}/>
            <Proof title={t("Derivation of the two recursions", "두 점화식의 유도")}>
                <T
                    en={<p>
                        Step 1, targets. A target measured at the fraction <InlineMath math="s"/> of sweep{" "}
                        <InlineMath math="k-1"/> is moved to the end of that sweep by{" "}
                        <InlineMath math="-(1-s)(x_{k-1} + \epsilon_{k-1})"/>, and the correct shift is{" "}
                        <InlineMath math="-(1-s)\,x_{k-1}"/>. It is displaced by{" "}
                        <InlineMath math="-(1-s)\,\epsilon_{k-1}"/>.
                    </p>}
                    ko={<p>
                        1단계, target. sweep <InlineMath math="k-1"/>의 비율 <InlineMath math="s"/>에서 측정한 target은 <InlineMath math="-(1-s)(x_{k-1} + \epsilon_{k-1})"/>만큼 옮겨 그 sweep의
                        끝으로 보낸다. 올바른 이동은 <InlineMath math="-(1-s)\,x_{k-1}"/>이므로 <InlineMath math="-(1-s)\,\epsilon_{k-1}"/>만큼 어긋난다.
                    </p>}
                />
                <T
                    en={<p>
                        Step 2, joint solution. The new feature at the same place is moved by{" "}
                        <InlineMath math="s\,(x_k + \epsilon_k)"/> and is off by <InlineMath math="s\,\epsilon_k"/>. Least squares
                        over the pairs gives
                    </p>}
                    ko={<p>
                        2단계, 함께 풀 때. 같은 자리의 새 feature는 <InlineMath math="s\,(x_k + \epsilon_k)"/>만큼 옮기므로 <InlineMath math="s\,\epsilon_k"/>만큼 어긋난다. 짝 전체에 대한 least squares의 해는
                        다음과 같다.
                    </p>}
                />
                <BlockMath math="\min_{\epsilon_k} \sum_i \bigl( s_i\,\epsilon_k + (1 - s_i)\,\epsilon_{k-1} \bigr)^2 \quad\Longrightarrow\quad \epsilon_k = -\frac{\sum_i s_i (1 - s_i)}{\sum_i s_i^2}\,\epsilon_{k-1}"/>
                <Terms items={[
                    ["\\epsilon_k,\\ \\epsilon_{k-1}", t("errors of the motions of the two sweeps", "두 sweep의 움직임의 오차")],
                    ["s_i", t("fraction of the sweep at which pair i was measured", "짝 i를 측정한 시각의 sweep 안에서의 비율")],
                ]}/>
                <T
                    en={<p>
                        Step 3, motion of the previous sweep. The new feature is first moved to the end of its own sweep with the
                        estimate <InlineMath math="x_{k-1} + \epsilon_{k-1}"/> in the place of{" "}
                        <InlineMath math="x_k"/>. It is displaced by{" "}
                        <InlineMath math="-(1-s)(x_{k-1} + \epsilon_{k-1} - x_k)"/>. Then the whole sweep is shifted by one
                        motion with the error <InlineMath math="\epsilon_k"/>. In the difference to the target the terms with{" "}
                        <InlineMath math="\epsilon_{k-1}"/> cancel:
                    </p>}
                    ko={<p>
                        3단계, 직전 sweep의 움직임을 쓸 때. 새 feature를 먼저 <InlineMath math="x_k"/> 대신 추정값 <InlineMath math="x_{k-1} + \epsilon_{k-1}"/>로 자기 sweep의 끝으로 옮긴다. 그러면{" "}
                        <InlineMath math="-(1-s)(x_{k-1} + \epsilon_{k-1} - x_k)"/>만큼 어긋난다. 그다음 sweep 전체를 오차가 <InlineMath math="\epsilon_k"/>인 움직임 하나로 옮긴다. target과의 차이에서는{" "}
                        <InlineMath math="\epsilon_{k-1}"/>이 들어간 항이 상쇄된다.
                    </p>}
                />
                <BlockMath math="\min_{\epsilon_k} \sum_i \bigl( \epsilon_k + (1 - s_i)(x_k - x_{k-1}) \bigr)^2 \quad\Longrightarrow\quad \epsilon_k = -\overline{(1 - s)}\,(x_k - x_{k-1})"/>
                <Terms items={[
                    ["x_k - x_{k-1}", t("change of the motion between the two sweeps", "두 sweep 사이에 움직임이 변한 양")],
                    ["\\overline{(1-s)}", t("mean of 1 − s over the pairs", "짝 전체에서 1 − s의 평균")],
                    ["\\epsilon_k", t("error of the motion of sweep k", "sweep k의 움직임의 오차")],
                ]}/>
                <T
                    en={<p>
                        Summed over the sweeps this telescopes to{" "}
                        <InlineMath math="-\overline{(1-s)}\,(x_K - x_0)"/>, so the errors do not accumulate.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        sweep 전체에서 더하면 중간 항이 상쇄되어 <InlineMath math="-\overline{(1-s)}\,(x_K - x_0)"/>만 남는다. 따라서 이 오차는 쌓이지 않는다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    For features spread evenly over the sweep the factor of the joint solution is{" "}
                    <InlineMath math="-1/2"/>, and an error dies out with alternating sign. If a direction is constrained only
                    by features of the first half of the sweep, the factor is <InlineMath math="-2"/> and the error grows. In
                    the simulated hall the RMS position error of the joint solution is 0.08 m in the first 4 s and 5.6 m over the
                    whole run, against 0.05 m with the motion of the previous sweep (medians over 11 random seeds). The
                    solution is lost in the fast turn, where the test of the eigenvalues described below removes a direction
                    and its motion keeps the old value. With a threshold of 0.01 instead of 0.04 the median is 0.18 m
                    and the largest error 1.3 m. The code therefore deskews with the previous motion by default. This
                    is a result for the sensor and the feature selection used here. Zhang and Singh report accurate
                    trajectories for the joint solution with their sensor.
                </p>}
                ko={<p>
                    feature가 sweep 전체에 고르게 있으면 함께 풀 때의 계수는 <InlineMath math="-1/2"/>이고, 오차는 부호를 바꾸며 줄어든다. 어떤 방향이 sweep의 앞 절반에서 측정한 feature로만 정해지면 계수가{" "}
                    <InlineMath math="-2"/>가 되어 오차가 커진다. 시뮬레이션한 홀에서 함께 풀면 위치 오차의 RMS가 처음 4 s 동안 0.08 m, 전체 실행에서 5.6 m다. 직전 sweep의 움직임을 쓰면 전체에서
                    0.05 m다(random seed 11개의 median). 빠르게 회전할 때 아래에서 설명하는 eigenvalue 검사가 한 방향을 갱신에서 빼고, 그 방향의 움직임이 예전 값에 머물러 추정이 실패한다. threshold를 0.04에서 0.01로 낮추면 오차의 median은 0.18 m, 최댓값은 1.3 m다. 그래서 코드의 기본값은 직전 움직임으로
                    deskewing하는 것이다. 이는 여기서 쓴 센서와 feature 선택에 대한 결과다. Zhang과 Singh은 자신들의 센서에서 함께 푸는 방법으로 정확한 trajectory를 얻었다고 보고했다.
                </p>}
            />

            <h2>{t("Odometry and Mapping at Two Rates", "서로 다른 주기로 도는 odometry와 mapping")}</h2>
            <T
                en={<p>
                    Odometry aligns each sweep to the previous one and composes the motions, so its errors add up. Mapping
                    aligns a sweep to all points collected so far. A place that was seen earlier fixes the pose again, and the
                    error does not grow while the robot stays in the mapped area. This alignment has more points to search
                    and runs once per ten sweeps. The two results are combined through a correction:
                </p>}
                ko={<p>
                    odometry는 sweep마다 직전 sweep에 정렬하고 움직임을 합성하므로 오차가 쌓인다. mapping은 지금까지 모은 모든 점에 sweep을 정렬한다. 전에 본 곳이 보이면 pose가 다시 정해지므로, 지도에 있는 영역에 머무는 동안에는
                    오차가 커지지 않는다. 이 정렬은 더 많은 점을 탐색해야 하므로 sweep 열 개마다 한 번 한다. 두 결과는 보정 항을 통해 합친다.
                </p>}
            />
            <BlockMath math="T_k = T^{\text{corr}}\, T^{\text{odom}}_k, \qquad T^{\text{odom}}_k = T^{\text{odom}}_{k-1} M_k, \qquad T^{\text{corr}} \leftarrow T^{\text{map}}_k \bigl(T^{\text{odom}}_k\bigr)^{-1} \ \text{after each mapping}"/>
            <Terms items={[
                ["T_k", t("new term: pose reported for sweep k, at the rate of the odometry", "새로 추가된 항. sweep k에서 내보내는 pose. odometry와 같은 주기로 나온다")],
                ["T^{\\text{odom}}_k", t("new term: composition of all motions of the odometry", "새로 추가된 항. odometry의 움직임을 모두 합성한 것")],
                ["M_k", t("motion of sweep k", "sweep k의 움직임")],
                ["T^{\\text{corr}}", t("new term: correction that maps the odometry frame into the world. It changes only when the mapping runs", "새로 추가된 항. odometry의 좌표계를 world로 옮기는 보정. mapping을 할 때만 바뀐다")],
                ["T^{\\text{map}}_k", t("new term: pose of sweep k aligned to the map", "새로 추가된 항. 지도에 정렬한 sweep k의 pose")],
            ]}/>
            <T
                en={<>
                    <p>
                        The map stores edge points and plane points separately. For each feature the five nearest map points within
                        1 m are taken, and their covariance has the eigenvalues{" "}
                        <InlineMath math="\lambda_1 \ge \lambda_2 \ge \lambda_3"/>. An edge feature is paired with the line
                        through the mean along the first eigenvector if <InlineMath math="\lambda_1 > 3\lambda_2"/>. A plane
                        feature is paired with the plane whose normal is the third eigenvector if{" "}
                        <InlineMath math="\lambda_3 < 0.01"/> m². The residuals, the weights and the step are those of the
                        odometry. A voxel grid keeps one edge point per 0.2 m and one plane point per 0.4 m, so the map grows
                        with the area and not with the time.
                    </p>
                    <p>The effect in the hall over 23.5 s, as medians over 11 random seeds. The position error is an RMS:</p>
                    <table>
                        <thead><tr><th>Mapping</th><th>position error</th><th>error at the end</th><th>time per sweep</th></tr></thead>
                        <tbody>
                            <tr><td>every sweep</td><td>0.022 m</td><td>0.014 m</td><td>26 ms</td></tr>
                            <tr><td>every 5 sweeps</td><td>0.035 m</td><td>0.012 m</td><td>15 ms</td></tr>
                            <tr><td>every 10 sweeps</td><td>0.053 m</td><td>0.026 m</td><td>13 ms</td></tr>
                            <tr><td>every 20 sweeps</td><td>0.098 m</td><td>0.044 m</td><td>13 ms</td></tr>
                            <tr><td>never</td><td>0.438 m</td><td>0.631 m</td><td>12 ms</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The times are those of the TypeScript version on a laptop. The robot returns to its start, so the final error
                        shows the effect of the map. Between two mapping steps the pose is only as good as the odometry. In the
                        fast turn the heading is wrong by up to 8.5° when the mapping runs every 10 sweeps, and by up to 1.2°
                        when it runs every sweep. The mapping of LOAM does not recognize a place after a large drift. If the
                        accumulated error exceeds the search radius of the pairs, the sweep is aligned to wrong points or a
                        second copy of the scene is built, and a loop closure is needed.
                    </p>
                </>}
                ko={<>
                    <p>
                        지도에는 edge 점과 plane 점을 따로 저장한다. feature마다 1 m 안에서 가장 가까운 지도 점 다섯 개를 찾고, covariance의 eigenvalue를{" "}
                        <InlineMath math="\lambda_1 \ge \lambda_2 \ge \lambda_3"/>이라고 한다. <InlineMath math="\lambda_1 > 3\lambda_2"/>이면 edge feature를, 평균을 지나고 첫 eigenvector와 나란한 직선과
                        짝짓는다. <InlineMath math="\lambda_3 < 0.01"/> m²이면 plane feature를, 셋째 eigenvector가 normal인 평면과 짝짓는다. residual, weight, 갱신은 odometry와 같다. voxel
                        grid로 edge 점은 0.2 m마다, plane 점은 0.4 m마다 하나씩만 남긴다. 그래서 지도의 크기는 시간이 아니라 지나간 넓이에 비례한다.
                    </p>
                    <p>홀에서 23.5 s 동안 실행해 효과를 비교하면 다음과 같다. 위치 오차는 RMS이고, 값은 모두 random seed 11개의 median이다.</p>
                    <table>
                        <thead><tr><th>Mapping</th><th>위치 오차</th><th>끝에서의 오차</th><th>sweep당 시간</th></tr></thead>
                        <tbody>
                            <tr><td>sweep마다</td><td>0.022 m</td><td>0.014 m</td><td>26 ms</td></tr>
                            <tr><td>5개마다</td><td>0.035 m</td><td>0.012 m</td><td>15 ms</td></tr>
                            <tr><td>10개마다</td><td>0.053 m</td><td>0.026 m</td><td>13 ms</td></tr>
                            <tr><td>20개마다</td><td>0.098 m</td><td>0.044 m</td><td>13 ms</td></tr>
                            <tr><td>하지 않음</td><td>0.438 m</td><td>0.631 m</td><td>12 ms</td></tr>
                        </tbody>
                    </table>
                    <p>
                        시간은 노트북에서 TypeScript 구현으로 잰 값이다. 로봇이 출발점으로 돌아오므로 끝에서의 오차에 지도의 효과가 드러난다. mapping과 mapping 사이의 pose는 odometry만큼만 정확하다. 빠르게 회전할 때 heading 오차는 mapping을 sweep 10개마다 하면 최대 8.5°, sweep마다 하면 최대 1.2°다. LOAM의 mapping은 drift가 커진 뒤에 전에 본 장소를 알아보지는 못한다. 쌓인 오차가 짝을 찾는 반경보다 커지면
                        틀린 점에 정렬하거나 같은 장면을 지도에 한 번 더 만든다. 이때는 loop closure가 필요하다.
                    </p>
                </>}
            />

            <h2>{t("Ground Segmentation in LeGO-LOAM", "LeGO-LOAM의 ground segmentation")}</h2>
            <T
                en={<>
                    <p>
                        LeGO-LOAM is designed for a ground vehicle with a horizontally mounted sensor. The returns form an image with
                        one row per ring and one column per azimuth. In each column two vertically adjacent returns{" "}
                        <InlineMath math="p_a, p_b"/> below the sensor belong to the ground if the segment between them is nearly
                        horizontal:
                    </p>
                </>}
                ko={<>
                    <p>
                        LeGO-LOAM은 센서를 수평으로 단 지상 차량을 위해 설계했다. 점들을 행이 ring, 열이 azimuth인 image로 본다. 열마다 센서보다 아래에 있는 위아래로 이웃한 두 점 <InlineMath math="p_a, p_b"/>를 잇는 선분이
                        거의 수평이면 ground로 분류한다.
                    </p>
                </>}
            />
            <BlockMath math="\left| \operatorname{atan2}\Bigl( z_b - z_a,\ \sqrt{(x_b - x_a)^2 + (y_b - y_a)^2} \Bigr) \right| \le 10°"/>
            <Terms items={[
                ["p_a = (x_a, y_a, z_a)", t("return of one ring, in the LiDAR frame", "한 ring의 점. LiDAR frame에서 나타낸다")],
                ["p_b = (x_b, y_b, z_b)", t("return of the next ring in the same column", "같은 열에서 바로 위 ring의 점")],
                ["10°", t("largest slope accepted as ground in this implementation", "이 구현에서 ground로 보는 가장 큰 경사")],
            ]}/>
            <T
                en={<>
                    <p>
                        Plane features are taken from the ground only and edge features only from the other returns. The solution is
                        split into two steps. The ground determines the height, the roll and the pitch, and with these fixed the
                        edges determine x, y and the yaw. Each step solves a 3 × 3 system. Shan and Englot report about 35%
                        less computation time for the odometry at a similar accuracy.
                    </p>
                    <p>
                        The corridor example of <PageLink slug="gicp"/> shows why this split is possible: a horizontal plane has
                        the row <InlineMath math="(0, 0, 1, y, -x, 0)"/>, with entries for exactly these three
                        components. The vertical edges of walls have zero in the height.
                    </p>
                    <p>
                        The assumptions matter. The sensor of the hall scenario is carried at a height of 1.3 m and tilts with
                        the walking body by up to 5°. The lowest ring reaches the floor only beyond 4.9 m, and a sweep gives 25
                        plane features instead of 221. The walls, which carry most of the information about x, y and yaw, are
                        used only at their edges. The position error is 0.26 m instead of 0.053 m, and the run takes a quarter of
                        the time.
                    </p>
                </>}
                ko={<>
                    <p>
                        plane feature는 ground에서만, edge feature는 나머지 점에서만 고른다. 풀이는 두 단계로 나눈다. ground로 높이, roll, pitch를 정하고, 이 셋을 고정한 채 edge로 x, y, yaw를 정한다. 단계마다 3 × 3
                        연립방정식을 푼다. Shan과 Englot은 정확도가 비슷하면서 odometry의 계산 시간이 약 35% 줄었다고 보고했다.
                    </p>
                    <p>
                        이렇게 나눌 수 있는 이유는 <PageLink slug="gicp"/>의 복도 예제에 나온다. 수평면의 Jacobian은 <InlineMath math="(0, 0, 1, y, -x, 0)"/>으로, 바로 이 세 성분에만 값이 있다. 벽의 수직
                        edge는 높이 성분이 0이다.
                    </p>
                    <p>
                        다만 가정이 맞아야 한다. 홀 시나리오의 센서는 1.3 m 높이에 있고 걷는 몸과 함께 최대 5° 기운다. 가장 낮은 ring도 4.9 m보다 먼 바닥에만 닿아 sweep마다 plane feature가 221개가 아니라 25개다. x, y, yaw의 정보를 대부분
                        가진 벽은 edge로만 쓰인다. 위치 오차는 0.053 m가 아니라 0.26 m이고, 실행 시간은 4분의 1이다.
                    </p>
                </>}
            />

            <h2>{t("The Behavior in the Corridor", "복도에서의 동작")}</h2>
            <T
                en={<>
                    <p>
                        In a corridor without doors the planes have normals across the corridor or vertical, and the edges between
                        walls, floor and ceiling run along it. Neither constrains the motion along the corridor. The scenario
                        corridor04_lidar_degenerate is 39.5 m long, and the sensor sees 12 m. In 170 of the 201 sweeps no
                        plane feature lies on an end wall.
                    </p>
                    <p>
                        Both stages use the eigenvalue test of <PageLink slug="gicp"/> on{" "}
                        <InlineMath math="H/\textstyle\sum w"/>. In the odometry the smallest eigenvalue lies between 0.010 and
                        0.035 in the middle of the corridor and above 0.054 in the hall, with the threshold 0.04. In the
                        mapping it is below 0.007 in the corridor and above 0.02 in the hall except in one of 23 steps, with
                        the threshold 0.01. In 181 of 199 sweeps the
                        odometry updates five directions and keeps the previous velocity along the corridor.
                    </p>
                    <p>The RMS position error over the run, as the median over 11 random seeds:</p>
                    <table>
                        <thead><tr><th>Corridor, 20 s</th><th>odometry</th><th>with mapping</th></tr></thead>
                        <tbody>
                            <tr><td>LOAM, weak direction left out</td><td>3.1 m</td><td>2.7 m</td></tr>
                            <tr><td>LOAM, all directions updated</td><td>15.4 m</td><td>16.8 m</td></tr>
                            <tr><td>LeGO-LOAM, weak direction left out</td><td>15.9 m</td><td>16.9 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The test limits the error and does not remove it. The velocity along the corridor is never measured, so its
                        error is integrated until an end wall supplies features. With the test the error lies between 0.6 m and 6.1 m, depending on
                        the seed. Mapping makes no clear difference, because the map lacks the same information.
                    </p>
                    <p>
                        The mapping adds an error in the height. The floor and the ceiling of the narrow corridor supply few
                        features, so in 13 of 19 mapping steps the height is left out as a second direction. The pitch is
                        then fitted while the height keeps the value of the odometry. The RMS error of the height is 0.9 m in the
                        median and 3.7 m in the worst run, against 0.2 m without mapping. A threshold of
                        0.001 in the mapping reduces it to 0.1 m, but the error along the corridor grows to
                        14.9 m. A single threshold for all directions cannot remove both.
                    </p>
                    <p>
                        LeGO-LOAM finds only five ground points per sweep between the narrow
                        walls. A sensor that measures the motion along the corridor is required, such as wheel odometry or a
                        camera. An IMU helps for a few seconds, until its own drift has grown (<PageLink slug="imu_model"/>, <PageLink slug="fast_lio"/>).
                    </p>
                </>}
                ko={<>
                    <p>
                        문이 없는 복도에서 평면의 normal은 복도를 가로지르거나 수직이고, 벽과 바닥, 천장이 만나는 edge는 복도를 따라 뻗는다. 둘 다 복도 방향의 움직임을 구속하지 못한다. corridor04_lidar_degenerate는 길이가 39.5 m인
                        복도다. 센서는 12 m까지만 보며, sweep 201개 가운데 170개에는 끝 벽 위의 plane feature가 하나도 없다.
                    </p>
                    <p>
                        두 단계 모두 <InlineMath math="H/\textstyle\sum w"/>에 <PageLink slug="gicp"/>의 eigenvalue 검사를 쓴다. odometry에서 가장 작은 eigenvalue는 복도 가운데에서 0.010과 0.035 사이,
                        홀에서는 0.054 이상이며 threshold는 0.04다. mapping에서는 복도에서 0.007 이하, 홀에서는 23번 가운데 한 번을 빼고 0.02 이상이며 threshold는 0.01이다. sweep 199개 가운데 181개에서 odometry는 다섯 방향만 갱신하고 복도
                        방향으로는 직전 속도를 유지한다.
                    </p>
                    <p>전체 실행에서 위치 오차의 RMS를 random seed 11개의 median으로 적었다.</p>
                    <table>
                        <thead><tr><th>복도, 20 s</th><th>odometry</th><th>mapping까지</th></tr></thead>
                        <tbody>
                            <tr><td>LOAM, 약한 방향을 뺌</td><td>3.1 m</td><td>2.7 m</td></tr>
                            <tr><td>LOAM, 모든 방향을 갱신</td><td>15.4 m</td><td>16.8 m</td></tr>
                            <tr><td>LeGO-LOAM, 약한 방향을 뺌</td><td>15.9 m</td><td>16.9 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        검사를 하면 오차가 줄지만 없어지지는 않는다. 복도 방향의 속도는 측정된 적이 없으므로, 끝 벽에서 feature를 얻을 때까지 속도의 오차가 계속 적분된다. 검사를 할 때의 오차는 seed에 따라 0.6 m와 6.1 m 사이다. 지도에도 같은 정보가 없어 mapping을 해도 뚜렷한 차이가 없다.
                    </p>
                    <p>
                        mapping 때문에 높이 오차가 생기기도 한다. 좁은 복도의 바닥과 천장에서는 feature가 적게 나와, mapping 19번 가운데 13번은 높이도 갱신에서 빠진다. 높이를 odometry의 값에 둔 채 pitch를 맞추기 때문이다. 높이 오차의 RMS는
                        median이 0.9 m, 가장 큰 실행이 3.7 m이고, mapping을 하지 않으면 0.2 m다. mapping의 threshold를 0.001로 낮추면 0.1 m로 줄지만 복도 방향의 오차가 14.9 m로 커진다. 모든 방향에 threshold 하나를 쓰면 두 오차를
                        함께 줄일 수 없다.
                    </p>
                    <p>
                        LeGO-LOAM은
                        좁은 벽 사이에서 sweep마다 ground 점을 다섯 개쯤만 찾는다. 복도 방향의 움직임을 재는 센서, 예를 들어 wheel odometry나 카메라가 필요하다. IMU는 자신의 drift가 커지기 전까지 몇 초 동안만 도움이 된다(
                        <PageLink slug="imu_model"/>, <PageLink slug="fast_lio"/>).
                    </p>
                </>}
            />

            <h2>{t("Differences from the Published Systems", "발표된 시스템과의 차이")}</h2>
            <T
                en={<>
                    <p>The implementation keeps the structure of the two papers and leaves out the following parts.</p>
                    <ul>
                        <li><strong>Solver.</strong> The papers use Levenberg-Marquardt on the scalar distances. The code uses
                            Gauss-Newton with projectors and leaves out weak directions.</li>
                        <li><strong>Deskewing.</strong> LOAM solves for the motion of the current sweep jointly and repeats the
                            estimation during the sweep as points arrive. The code runs once per sweep and deskews with the
                            previous motion. The joint form can be selected.</li>
                        <li><strong>Map.</strong> LOAM uses ten times more features for the mapping than for the odometry, a voxel size of 5
                            cm, and stores the map in cubes of 10 m, of which only those near the robot are searched. The code
                            uses the same features for both and searches one k-d tree.</li>
                        <li><strong>IMU.</strong> Both systems can use the orientation of an IMU as a prior. The code uses the LiDAR
                            alone.</li>
                        <li><strong>LeGO-LOAM.</strong> After the ground is removed, the original groups the remaining returns into
                            clusters on the range image, drops clusters of fewer than 30 points, matches only features with the same
                            label, and can add loop closures in a pose graph. The code has the ground segmentation and the
                            two-step solution only.</li>
                    </ul>
                    <p>The results above therefore describe this version and are not a comparison of the two published systems.</p>
                </>}
                ko={<>
                    <p>구현은 두 논문의 구조를 따르되 다음 부분을 뺐다.</p>
                    <ul>
                        <li><strong>풀이.</strong> 논문은 스칼라인 거리에 Levenberg-Marquardt를 쓴다. 코드는 projector로 Gauss-Newton을 하고 약한 방향을 뺀다.</li>
                        <li><strong>Deskewing.</strong> LOAM은 이번 sweep의 움직임을 함께 풀고, sweep이 끝나기 전에도 점이 들어올 때마다 추정을 되풀이한다. 코드는 sweep마다 한 번 실행하고 직전 움직임으로 deskewing한다.
                            함께 푸는 방식도 선택할 수 있다.</li>
                        <li><strong>지도.</strong> LOAM은 mapping에 odometry보다 열 배 많은 feature와 5 cm voxel을 쓰고, 지도를 10 m 정육면체로 나누어 로봇 근처의 것만 탐색한다. 코드는 두 단계에 같은 feature를 쓰고 k-d
                            tree 하나를 탐색한다.</li>
                        <li><strong>IMU.</strong> 두 시스템 모두 IMU의 자세를 prior로 쓸 수 있다. 코드는 LiDAR만 쓴다.</li>
                        <li><strong>LeGO-LOAM.</strong> 원래 시스템은 ground를 뺀 나머지 점을 range image에서 cluster로 묶어 30개보다 작은 cluster를 버리고, 같은 label끼리만 짝지으며, pose graph로 loop closure를
                            더할 수 있다. 코드에는 ground segmentation과 두 단계 풀이만 있다.</li>
                    </ul>
                    <p>따라서 앞의 결과는 이 구현의 결과이며, 발표된 두 시스템을 비교한 것이 아니다.</p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Cost.</strong> The curvature costs <InlineMath math="O(nw)"/> for <InlineMath math="n"/> returns, and
                        the selection sorts the sectors in <InlineMath math="O(n \log n)"/>. An iteration costs{" "}
                        <InlineMath math="O(f \log m)"/> for <InlineMath math="f"/> features and{" "}
                        <InlineMath math="m"/> targets. The odometry needs 7 iterations per sweep in the hall and 10 in the
                        corridor. The map contains 1041 edge and 2559 plane points after the run.</li>
                    <li><strong>Drift.</strong> The error is bounded in a mapped area and grows on new terrain, there more slowly than
                        with sweep-to-sweep alignment, since each sweep overlaps with many earlier ones.</li>
                    <li><strong>Numerical issues.</strong> The normal through three neighboring points is dominated by noise if they
                        are close together, so the plane targets are thinned to one per 0.4 m. In the mapping the rotation is
                        measured about the initial position of the robot. About a distant origin a small rotation looks like a
                        translation, and the eigenvalues of <InlineMath math="H"/> lose their meaning.</li>
                    <li><strong>Choice of the parameters.</strong> The curvature threshold follows from the angular resolution by the
                        formulas above. The voxel size of the map limits the detail that can be matched, and the pairs need
                        several map points within 1 m. The threshold of the eigenvalues is chosen from runs in a
                        well-structured and in a degenerate scene.</li>
                </ul>}
                ko={<ul>
                    <li><strong>비용.</strong> 점이 <InlineMath math="n"/>개일 때 curvature는 <InlineMath math="O(nw)"/>, sector를 정렬해 고르는 데는 <InlineMath math="O(n \log n)"/>이 든다. 반복 한 번은
                        feature <InlineMath math="f"/>개와 target <InlineMath math="m"/>개에 대해 <InlineMath math="O(f \log m)"/>이다. odometry는 sweep마다 홀에서 평균 7번, 복도에서 10번 반복한다.
                        실행이 끝났을 때 지도에는 edge 점 1041개와 plane 점 2559개가 있다.</li>
                    <li><strong>Drift.</strong> 지도에 있는 영역에서는 오차가 일정한 범위에 머물고, 처음 가는 곳에서는 커진다. sweep마다 앞의 여러 sweep과 겹치므로 직전 sweep에만 맞출 때보다 천천히 커진다.</li>
                    <li><strong>수치적인 주의점.</strong> 가까이 붙은 세 점을 지나는 평면의 normal은 noise에 좌우된다. 그래서 plane target을 0.4 m에 하나씩만 남긴다. mapping에서는 로봇의 처음 위치를 회전의 중심으로 둔다. 먼
                        원점을 중심으로 하면 작은 회전이 병진처럼 보여 <InlineMath math="H"/>의 eigenvalue로 방향을 판단할 수 없다.</li>
                    <li><strong>파라미터 정하기.</strong> curvature의 threshold는 위의 식으로 각도 분해능에서 정한다. 지도의 voxel이 크면 세부를 맞출 수 없고, 짝을 지으려면 1 m 안에 지도 점이 여러 개 있어야 한다. eigenvalue의
                        threshold는 구조가 뚜렷한 장면과 degenerate한 장면에서 실행해 보고 정한다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state consists of the composed odometry, the correction, the motion and the targets of the last sweep, and
                    the two parts of the map. Both alignments call the same solver and differ in how a feature finds its line
                    or plane.
                </p>}
                ko={<p>
                    상태는 합성한 odometry, 보정 항, 직전 sweep의 움직임과 target, 지도의 두 부분으로 이루어진다. 두 정렬은 같은 풀이를 쓰며, feature가 직선이나 평면을 찾는 방법만 다르다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Select the features on the raw sweep. The rings are intact there, and neighbors on a ring are measured
                        only 0.6 ms apart, so the distortion hardly changes the curvature.</li>
                    <li>Align to the previous sweep, starting from its motion. The pairs are searched again in every iteration. The
                        directions with small eigenvalues keep the start value. Then the sweep is deskewed again with the
                        new motion, since its features become the targets.</li>
                    <li>Align to the map, starting from the corrected odometry. The first sweep only fills the map. The
                        features are inserted at the pose that the mapping has found and not at that of the odometry.</li>
                    <li>Report a pose for every sweep. It jumps when the correction changes. A controller that needs a smooth
                        pose uses the odometry.</li>
                </ol>}
                ko={<ol>
                    <li>보정하지 않은 sweep에서 feature를 고른다. 여기서는 ring이 그대로 있고, ring에서 이웃한 점의 측정 시각은 0.6 ms밖에 차이 나지 않아 왜곡이 curvature에 거의 영향을 주지 않는다.</li>
                    <li>직전 sweep의 움직임에서 시작해 직전 sweep에 정렬한다. 짝은 반복마다 다시 찾는다. eigenvalue가 작은 방향은 시작값을 유지한다. 그 뒤 feature가 다음 target이 되므로 새 움직임으로 sweep을 다시
                        deskewing한다.</li>
                    <li>보정한 odometry에서 시작해 지도에 정렬한다. 첫 sweep은 지도를 채우기만 한다. feature는 odometry의 pose가 아니라 mapping으로 구한 pose로 지도에 넣는다.</li>
                    <li>sweep마다 pose를 내보낸다. 보정 항이 바뀌면 이 pose가 갑자기 변한다. 매끄러운 pose가 필요한 제어기에는 odometry를 쓴다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The whole run is computed in the background, which takes a few seconds, and is then replayed. The large pink and
                    blue points are the edge and plane features of the sweep, and the small gray points the other returns. The
                    red line is the odometry alone and the green one the result with mapping. The transparent robot stands at
                    the estimated pose. The purple points are the map built so far, darker with height, and the gray surfaces the
                    true walls and obstacles. Choose the corridor to see the error along its axis, and turn the mapping off to
                    compare. Points near the ceiling are not drawn.
                </p>}
                ko={<p>
                    전체 실행을 background에서 몇 초 동안 계산한 뒤 재생한다. 분홍색과 파란색의 큰 점은 sweep의 edge feature와 plane feature이고, 작은 회색 점은 나머지 점이다. 빨간 선은 odometry만의 결과, 초록 선은 mapping까지 한
                    결과다. 비쳐 보이는 로봇은 추정한 pose에 서 있다. 보라색 점은 지금까지 만든 지도로 높을수록 진하고, 회색 면은 실제 벽과 장애물이다. 복도를 선택하면 복도 방향으로 생기는 오차를 볼 수 있다. mapping을 끄고 비교할 수도 있다. 천장 근처의 점은 그리지 않는다.
                </p>}
            />
            <LoamDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The module loam contains the lines and planes through the targets of the previous sweep, the ground
                    segmentation and the two stages. The feature selection and the lines and planes of the map are in core and
                    shared with <PageLink slug="fast_lio"/>. The normal equations, the truncated solution, the k-d tree and the
                    deskewing are core modules shared with <PageLink slug="gicp"/> and <PageLink slug="motion_distortion"/>.
                </p>}
                ko={<p>
                    loam 모듈에는 직전 sweep의 target으로 직선과 평면을 만드는 과정, ground segmentation, 두 단계가 들어 있다. feature 선택과 지도의 직선과 평면을 찾는 과정은 core에 있고 <PageLink slug="fast_lio"/>와 함께 쓴다. normal equation, 약한 방향을 뺀 풀이, k-d tree, deskewing은 core에 있고 <PageLink slug="gicp"/>,{" "}
                    <PageLink slug="motion_distortion"/>과 함께 쓴다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/lidar_odometry/loam.py", pyImpl), file("python/slam/core/lidar_features.py", pyFeatures),
                    file("python/slam/core/alignment.py", pyAlignment)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/lidar_odometry/loam.hpp", cppHeader), file("cpp/src/lidar_odometry/loam.cpp", cppImpl),
                    file("cpp/src/core/lidar_features.cpp", cppFeatures), file("cpp/src/core/alignment.cpp", cppAlignment)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    J. Zhang, S. Singh,{" "}
                    <a href="https://doi.org/10.15607/RSS.2014.X.007" target="_blank" rel="noopener noreferrer"><em>LOAM: Lidar
                    Odometry and Mapping in Real-Time</em></a>, Robotics: Science and Systems X, 2014 — {t("features, distances and the two stages", "feature, 거리, 두 단계")}.
                </li>
                <li>
                    J. Zhang, S. Singh,{" "}
                    <a href="https://doi.org/10.1007/s10514-016-9548-2" target="_blank" rel="noopener noreferrer"><em>Low-Drift
                    and Real-Time Lidar Odometry and Mapping</em></a>, Autonomous Robots 41(2):401–416, 2017 — {t("extended version", "확장판")}.
                </li>
                <li>
                    T. Shan, B. Englot,{" "}
                    <a href="https://doi.org/10.1109/IROS.2018.8594299" target="_blank" rel="noopener noreferrer"><em>LeGO-LOAM:
                    Lightweight and Ground-Optimized Lidar Odometry and Mapping on Variable Terrain</em></a>, Proc. IEEE/RSJ
                    Int. Conf. on Intelligent Robots and Systems (IROS), 4758–4765, 2018 — {t("ground segmentation and the two-step solution", "ground segmentation과 두 단계 풀이")}.
                </li>
                <li>
                    J. Zhang, M. Kaess, S. Singh,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2016.7487211" target="_blank" rel="noopener noreferrer"><em>On Degeneracy
                    of Optimization-Based State Estimation Problems</em></a>, Proc. IEEE Int. Conf. on Robotics and
                    Automation (ICRA), 809–816, 2016 — {t("the test of the eigenvalues", "eigenvalue 검사")}.
                </li>
                <li>
                    D. Lee, M. Jung, W. Yang, A. Kim,{" "}
                    <a href="https://arxiv.org/abs/2312.17487" target="_blank" rel="noopener noreferrer"><em>LiDAR Odometry Survey:
                    Recent Advancements and Remaining Challenges</em></a>, arXiv:2312.17487, 2023 — {t("later systems", "이후의 시스템")}.
                </li>
            </ol>
        </>
    )
}

export default LoamPage
