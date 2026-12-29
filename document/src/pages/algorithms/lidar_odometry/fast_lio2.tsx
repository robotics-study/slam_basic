import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import FastLio2Demo from "../../../components/panels/lidar_odometry/FastLio2Demo";
import IkdTreeDemo from "../../../components/panels/lidar_odometry/IkdTreeDemo";
import pyImpl from "../../../../../python/slam/lidar_odometry/fast_lio2.py?raw";
import pyTree from "../../../../../python/slam/core/ikdtree.py?raw";
import pyFilter from "../../../../../python/slam/core/lidar_inertial.py?raw";
import cppHeader from "../../../../../cpp/include/slam/lidar_odometry/fast_lio2.hpp?raw";
import cppImpl from "../../../../../cpp/src/lidar_odometry/fast_lio2.cpp?raw";
import cppTreeHeader from "../../../../../cpp/include/slam/core/ikdtree.hpp?raw";
import cppTree from "../../../../../cpp/src/core/ikdtree.cpp?raw";
import cppFilter from "../../../../../cpp/src/core/lidar_inertial.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `x, P = start pose and velocity, zero biases, gravity downward
T = empty ikd-Tree;  B = cube of side L around the LiDAR
for each sweep:
    forward propagation of x and P with the IMU samples

    # 1 map region
    c = position of the LiDAR
    for each axis on which the ball (c, gamma R) touches a side of B:
        move B away from that side by (gamma - 1) R
        delete the box that B no longer covers from T

    # 2 registration of the raw points
    points = every third return, moved to the end of the sweep
             by backward propagation
    iterated update of x and P with the planes through
             the nearest points in T

    # 3 map update
    for each point p, moved to the world with x:
        C = cube of edge l that contains p
        if p is nearer to the center of C than all points of T in C:
            delete the points in C from T
            insert p into T
    output x

after every insertion or deletion, for each visited node upwards:
    rebuild its subtree if it violates one of the two criteria`

const FastLio2Page = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    FAST-LIO2 (Xu et al., 2022) is an odometry for a 3D LiDAR and an inertial measurement unit (IMU). It keeps the
                    iterated error-state Kalman filter of <PageLink slug="fast_lio"/> and changes two things. The raw points of
                    a sweep are registered to the map without selecting features. The map is stored in an incremental k-d tree, the
                    ikd-Tree (Cai, Xu &amp; Zhang, 2021), which inserts and deletes points without being built again for every
                    sweep. This page describes both changes, derives the height of the tree and the cost of its operations, and
                    compares the accuracy with FAST-LIO.
                </p>}
                ko={<p>
                    FAST-LIO2(Xu et al., 2022)는 3D LiDAR와 inertial measurement unit(IMU)을 쓰는 odometry다. <PageLink slug="fast_lio"/>의 iterated error-state Kalman filter를
                    그대로 쓰면서 두 가지를 바꾼다. 첫째, feature를 고르지 않고 sweep의 raw point를 지도에 registration한다. 둘째, 지도를 incremental k-d tree인 ikd-Tree(Cai, Xu &amp; Zhang, 2021)에
                    저장한다. ikd-Tree는 sweep마다 새로 만들지 않고 점을 넣고 지운다. 이 페이지에서는 두 변화를 설명하고, tree의 높이와 연산의 비용을 유도하고, 정확도를 FAST-LIO와 비교한다.
                </p>}
            />
            <T
                en={<p>
                    <strong>Given</strong> are the samples of the IMU, the sweeps of the LiDAR with a time stamp for every point, the
                    pose of the LiDAR on the robot, the noise densities, and the start pose and velocity.{" "}
                    <strong>Sought</strong> are the pose and the velocity at the end of every sweep, the biases of the IMU, the gravity
                    vector, and a map of points. As in FAST-LIO, the scene is static and contains surfaces that are locally planar.
                </p>}
                ko={<p>
                    <strong>주어지는 것</strong>은 IMU의 sample, 점마다 측정 시각이 있는 LiDAR의 sweep, 로봇에 달린 LiDAR의 pose, noise density, 시작 pose와 시작 속도다.{" "}
                    <strong>구하는 것</strong>은 sweep이 끝날 때마다의 pose와 속도, IMU의 bias, gravity 벡터, 그리고 점으로 된 지도다. FAST-LIO에서와 같이 장면은 정지해 있고 국소적으로 평면인 표면을 포함한다고 가정한다.
                </p>}
            />

            <h2>{t("Raw Points Instead of Features", "Feature 대신 raw point")}</h2>
            <T
                en={<>
                    <p>
                        LOAM and FAST-LIO compute a curvature along each ring and keep the points where it is small or large. This selection
                        depends on the scan pattern: a LiDAR with a small field of view and a non-repeating pattern has no rings, and
                        the thresholds must be found again for every sensor. It also drops returns. On foliage or rubble hardly any
                        point passes the test, although each of them was measured with an accuracy of a few centimeters.
                    </p>
                    <p>
                        FAST-LIO2 uses the returns as they are. To limit the number of measurements it keeps one of several consecutive
                        returns, by default one of four. The code keeps one of three. The simulated LiDAR has 16 rings that fire together,
                        and a step of four would always select the same four rings.
                    </p>
                    <p>
                        The motion compensation, the residual and the update are those of <PageLink slug="fast_lio"/>. A compensated
                        point <InlineMath math="p_j"/> is moved to the world, a plane is fitted to its nearest map points, and the
                        distance to this plane is the measurement:
                    </p>
                </>}
                ko={<>
                    <p>
                        LOAM과 FAST-LIO는 ring을 따라 curvature를 구해, 그 값이 작거나 큰 점만 쓴다. 이 선택은 스캔 패턴에 의존한다. field of view가 좁고 패턴이 반복되지 않는 LiDAR에는 ring이 없으며, threshold는 센서마다 다시 정해야 한다. 버려지는 점도 많다. 나뭇잎이나 돌무더기에서는
                        점 하나하나가 몇 cm 정확도로 측정되었는데도 검사를 통과하는 점이 거의 없다.
                    </p>
                    <p>
                        FAST-LIO2는 return을 그대로 쓴다. 측정의 수를 줄이기 위해 연속한 return 몇 개마다 하나만 남기며, 기본값은 네 개마다 하나다. 코드에서는 세 개마다 하나를 남긴다. 시뮬레이션의 LiDAR는 ring 16개를 함께 발사하므로 네 개마다 고르면 늘 같은 ring 네 개만 남는다.
                    </p>
                    <p>
                        Motion compensation과 residual, update는 <PageLink slug="fast_lio"/>와 같다. 보정한 점 <InlineMath math="p_j"/>를 world로 옮기고, 가장 가까운 지도 점들에 평면을 맞춘 뒤, 이 평면까지의
                        거리를 측정으로 쓴다.
                    </p>
                </>}
            />
            <BlockMath math="r_j = -u_j^\top\bigl(\hat R\,p_j + \hat p - q_j\bigr), \qquad K = \bigl(H^\top R^{-1} H + P^{-1}\bigr)^{-1} H^\top R^{-1}"/>
            <Terms items={[
                ["r_j", t("residual of the point j, the negative distance to its plane", "점 j의 residual. 평면까지의 거리에 음의 부호를 붙인 값이다")],
                ["u_j,\\ q_j", t("unit normal of the plane and mean of the map points it is fitted to", "평면의 unit normal과, 평면을 맞춘 지도 점들의 평균")],
                ["\\hat R,\\ \\hat p,\\ p_j", t("orientation and position of the current estimate, and the compensated point in the body frame", "지금 추정한 자세와 위치, 그리고 body frame에서 나타낸 보정한 점")],
                ["H,\\ R,\\ P", t("derivatives of all distances with respect to the error of the state, covariance of the distances, and covariance of the propagated state", "모든 거리를 상태의 오차로 미분한 행렬, 거리의 covariance, propagation한 상태의 covariance")],
                ["K", t("Kalman gain in the form that inverts a matrix of the size of the state", "상태의 크기인 행렬만 역행렬을 구하는 꼴의 Kalman gain")],
            ]}/>
            <T
                en={<p>
                    The search for the nearest map points is the most frequent operation: about a thousand points per sweep and several
                    iterations. FAST-LIO builds a static k-d tree from the whole map before every update, so its cost grows with the
                    map even if the sweep adds only a few points. The rest of this page is about the structure that avoids it.
                </p>}
                ko={<p>
                    가장 자주 하는 연산은 가까운 지도 점을 찾는 것이다. sweep마다 점이 천 개쯤이고 iteration도 여러 번 한다. FAST-LIO는 update 전마다 지도 전체로 static k-d tree를 만든다. 그래서 sweep이 더하는 점이 몇 개뿐이어도 비용이 지도의 크기에 따라 커진다. 아래에서는 이를 피하는 자료
                    구조를 다룬다.
                </p>}
            />

            <h2>{t("The Map Region", "지도의 영역")}</h2>
            <T
                en={<p>
                    The map covers a cube of side <InlineMath math="L"/>, which is centered at the first position of the LiDAR.
                    Everything the LiDAR can measure lies in a ball around it. If this ball, enlarged by a factor, touches a side of
                    the cube, the cube moves away from that side:
                </p>}
                ko={<p>
                    지도는 한 변이 <InlineMath math="L"/>인 정육면체를 덮고, 처음에는 LiDAR의 첫 위치가 그 중심이다. LiDAR가 측정할 수 있는 것은 모두 LiDAR를 둘러싼 구 안에 있다. 조금 키운 이 구가 정육면체의 면에 닿으면 정육면체를 그
                    면에서 멀어지는 쪽으로 옮긴다.
                </p>}
            />
            <BlockMath math="r = \gamma R, \qquad d = (\gamma - 1) R, \qquad L > 2\gamma R"/>
            <Terms items={[
                ["R", t("largest range of the LiDAR, 15 m in the hall and 12 m in the corridor", "LiDAR의 최대 거리. 홀에서 15 m, 복도에서 12 m다")],
                ["r,\\ \\gamma", t("radius of the detection ball, and the relaxation parameter, a factor larger than 1. Here it is 1.2", "detection ball의 반지름과 1보다 큰 relaxation parameter. 여기서는 1.2다")],
                ["d", t("distance by which the region moves", "영역을 옮기는 거리")],
                ["L", t("side of the region: 1000 m by default in the paper, 40 m here", "영역의 한 변. 논문의 기본값은 1000 m이고 여기서는 40 m다")],
            ]}/>
            <T
                en={<p>
                    “Touches” means that the distance from the LiDAR to the side is at most <InlineMath math="r"/>. After the move it is
                    about <InlineMath math="r + d"/>, so the robot must advance by <InlineMath math="d"/> before the next one. The points in the
                    slab that the cube leaves behind are deleted. In the corridor the region moves ten times by 2.4 m, the first
                    time after 3.6 s. From the seventh move on the slab contains map points, and the map shrinks by about 100 points
                    each time.
                </p>}
                ko={<p>
                    “닿는다”는 LiDAR에서 면까지의 거리가 <InlineMath math="r"/> 이하라는 뜻이다. 옮긴 뒤에는 이 거리가 약 <InlineMath math="r + d"/>이므로 로봇이 <InlineMath math="d"/>만큼 더 가야 다음 이동이 일어난다.
                    정육면체가 벗어난 판 모양의 영역에 있는 점은 지운다. 복도에서는 영역이 2.4 m씩 열 번 움직이고, 첫 이동은 3.6 s에 일어난다. 일곱 번째 이동부터는 벗어난 영역에 지도의 점이 있어 이동마다 점이 100개쯤 줄어든다.
                </p>}
            />

            <h2>{t("The Nodes of the ikd-Tree", "ikd-Tree의 node")}</h2>
            <T
                en={<>
                    <p>
                        A k-d tree (Bentley, 1975) divides the points recursively by planes perpendicular to a coordinate axis. The
                        k-d tree of <PageLink slug="gicp"/> stores the points in its leaves. In the ikd-Tree every node holds one point, and this
                        point defines the dividing plane of the node:
                    </p>
                    <ul>
                        <li>the point, the axis of division, and the two children. Points with a smaller coordinate on this axis than the
                            point of the node are in the left subtree, all others in the right one.</li>
                        <li>the number of nodes in the subtree and how many of them are deleted.</li>
                        <li>the smallest axis-aligned box that contains the points of the subtree that are not deleted.</li>
                        <li>labels for deletion: whether the point of the node is deleted, and whether the whole subtree is.</li>
                    </ul>
                    <p>
                        Building a subtree from a list of points chooses the axis along which they spread most and makes the median of
                        their coordinates the root. The two halves are built in the same way. This takes{" "}
                        <InlineMath math="O(n \log n)"/> expected time with selection of the median, and the code sorts instead, which adds another
                        logarithm. Both children receive at most <InlineMath math="n/2"/> points.
                    </p>
                </>}
                ko={<>
                    <p>
                        k-d tree(Bentley, 1975)는 좌표축에 수직인 평면으로 점들을 재귀적으로 나눈다. <PageLink slug="gicp"/>의 k-d tree는 점을 leaf에 저장한다. ikd-Tree에서는 모든 node가 점을 하나씩 가지고, 이 점이 node의 분할 평면을 정한다.
                        node에는 다음이 들어 있다.
                    </p>
                    <ul>
                        <li>점, 분할하는 축, 두 자식. 이 축의 좌표가 node의 점보다 작은 점은 왼쪽 subtree에, 나머지는 오른쪽 subtree에 있다.</li>
                        <li>subtree의 node 수와, 그 가운데 지운 node의 수.</li>
                        <li>subtree에서 지우지 않은 점을 모두 담는 가장 작은 축 정렬 상자(bounding box).</li>
                        <li>지웠다는 label. node의 점을 지웠는지와 subtree 전체를 지웠는지를 나타낸다.</li>
                    </ul>
                    <p>
                        점의 목록으로 subtree를 만들 때는 점들이 가장 넓게 퍼진 축을 고르고, 그 축에서 좌표의 중앙값인 점을 root로 한다. 두 반쪽도 같은 방법으로 만든다. 중앙값을 selection으로 찾으면 평균 <InlineMath math="O(n \log n)"/>이 걸린다. 코드는 정렬로 찾으므로 로그가
                        하나 더 붙는다. 두 자식에는 점이 <InlineMath math="n/2"/>개 이하로 들어간다.
                    </p>
                </>}
            />

            <h2>{t("Insertion with Downsampling", "Downsampling을 함께 하는 insertion")}</h2>
            <T
                en={<>
                    <p>
                        A new point descends from the root. At each node it goes to the left or to the right depending on its coordinate on
                        the axis of the node, and it becomes a new leaf. The axis of the leaf is the one that follows the axis of its
                        parent. On the way back the counts and the boxes of the visited nodes are updated.
                    </p>
                    <p>
                        Inserting all points of all sweeps would fill the map with repeated measurements of the same surfaces. The space is
                        therefore divided into cubes of edge <InlineMath math="l"/>, and each cube keeps the point nearest to its
                        center:
                    </p>
                </>}
                ko={<>
                    <p>
                        새 점은 root에서 내려간다. node마다 그 축의 좌표를 비교해 왼쪽이나 오른쪽으로 가고, 끝에서 새 leaf가 된다. leaf의 축은 부모의 축 다음 축이다. 돌아오는 길에 지나온 node의 개수와 상자를 갱신한다.
                    </p>
                    <p>
                        모든 sweep의 모든 점을 넣으면 같은 표면을 거듭 측정한 점으로 지도가 가득 찬다. 그래서 공간을 한 변이 <InlineMath math="l"/>인 정육면체로 나누고, 정육면체마다 중심에 가장 가까운 점 하나만 남긴다.
                    </p>
                </>}
            />
            <BlockMath math="c = l\,\bigl(\lfloor p / l \rfloor + \tfrac12 \mathbf 1\bigr), \qquad p_{\text{keep}} = \operatorname*{arg\,min}_{q\, \in\, \{p\}\, \cup\, S} \lVert q - c \rVert"/>
            <Terms items={[
                ["p", t("new point in the world", "world에서 나타낸 새 점")],
                ["l", t("edge of the cubes, 0.5 m", "정육면체의 한 변. 0.5 m다")],
                ["c", t("center of the cube that contains p. The rounding is applied to each coordinate, and 1 is the vector of ones", "p를 담는 정육면체의 중심. 내림은 좌표마다 하고, 1은 성분이 모두 1인 벡터다")],
                ["S", t("points of the tree in this cube, found by a box search", "이 정육면체 안에 있는 tree의 점들. box search로 찾는다")],
            ]}/>
            <T
                en={<p>
                    If the new point is the nearest one, the points <InlineMath math="S"/> are deleted and it is inserted. Otherwise the tree
                    does not change. <strong>Example.</strong> With <InlineMath math="l = 0.5"/> the point{" "}
                    <InlineMath math="p = (0.30, 0.10, 0.02)"/> lies in the cube with center <InlineMath math="(0.25, 0.25, 0.25)"/>,
                    at a squared distance of <InlineMath math="0.0025 + 0.0225 + 0.0529 = 0.0779"/>. The tree contains{" "}
                    <InlineMath math="(0.20, 0.20, 0.01)"/> with <InlineMath math="0.0025 + 0.0025 + 0.0576 = 0.0626"/>. This point is
                    nearer, so the new one is discarded.
                </p>}
                ko={<p>
                    새 점이 가장 가까우면 <InlineMath math="S"/>의 점을 지우고 새 점을 넣는다. 그렇지 않으면 tree는 변하지 않는다. <strong>예.</strong> <InlineMath math="l = 0.5"/>일 때 점{" "}
                    <InlineMath math="p = (0.30, 0.10, 0.02)"/>는 중심이 <InlineMath math="(0.25, 0.25, 0.25)"/>인 정육면체에 있고, 중심까지의 제곱 거리는{" "}
                    <InlineMath math="0.0025 + 0.0225 + 0.0529 = 0.0779"/>다. tree에 이미 있는 점 <InlineMath math="(0.20, 0.20, 0.01)"/>의 제곱 거리는{" "}
                    <InlineMath math="0.0025 + 0.0025 + 0.0576 = 0.0626"/>이다. 이 점이 더 가까우므로 새 점을 버린다.
                </p>}
            />

            <h2>{t("Box-Wise Deletion", "Box-wise deletion")}</h2>
            <T
                en={<>
                    <p>
                        The map region and the downsampling both delete all points in a box. The deletion compares the box with the bounding
                        box of each visited subtree:
                    </p>
                    <ul>
                        <li>The two boxes are disjoint: nothing in the subtree is deleted.</li>
                        <li>The box contains the bounding box: the whole subtree is labeled as deleted, without visiting its nodes.</li>
                        <li>Otherwise the point of the node is tested, and the deletion continues in both children.</li>
                    </ul>
                    <p>
                        The nodes stay in the tree, and only labels change. This is called a lazy delete. If a whole subtree is
                        labeled, its children do not know it yet. The label is handed down to them when an insertion or a later deletion passes
                        the node. Deleted nodes are removed when a subtree that contains them is built again.
                    </p>
                </>}
                ko={<>
                    <p>
                        지도의 영역을 옮길 때와 downsampling을 할 때는 상자 안의 점을 모두 지운다. 지우는 연산은 들르는 subtree마다 그 bounding box를 상자와 비교한다.
                    </p>
                    <ul>
                        <li>두 상자가 겹치지 않으면 subtree에서 지울 점이 없다.</li>
                        <li>상자가 bounding box를 포함하면 안의 node를 들르지 않고 subtree 전체에 지웠다는 label을 단다.</li>
                        <li>그 밖에는 node의 점을 검사하고 두 자식에서 계속한다.</li>
                    </ul>
                    <p>
                        node는 tree에 남고 label만 바뀐다. 이를 lazy delete라고 한다. subtree 전체에 label을 달았을 때 그 자식들은 아직 이를 모른다. 나중에 insertion이나 deletion이 이 node를 지날 때 label을 자식에게 넘긴다. 지운 node는 자신이 속한
                        subtree를 다시 만들 때 없어진다.
                    </p>
                </>}
            />

            <h2>{t("Rebalancing by Partial Rebuilding", "부분 rebuild로 균형 맞추기")}</h2>
            <T
                en={<p>
                    A robot that moves forward inserts its points on one side of the map. They all descend to the same region of the
                    tree, which becomes deep there. Points inserted in ascending order along an axis even produce a list. After every
                    insertion and deletion the two criteria are therefore tested for each visited node <InlineMath math="T"/>:
                </p>}
                ko={<p>
                    앞으로 가는 로봇은 지도의 한쪽에만 점을 넣는다. 이 점들은 모두 tree의 같은 곳으로 내려가고 그쪽만 깊어진다. 한 축을 따라 오름차순으로 넣으면 tree가 list가 된다. 그래서 insertion과 deletion 뒤에는 지나온 node <InlineMath math="T"/>마다 두
                    조건을 검사한다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \max\bigl(S(T_{\text{left}}),\ S(T_{\text{right}})\bigr) &< \alpha_{\text{bal}}\,\bigl(S(T) - 1\bigr), \\ I(T) &< \alpha_{\text{del}}\, S(T) \end{aligned}"/>
            <Terms items={[
                ["S(T),\\ I(T)", t("number of nodes in the subtree with the root T, and the number of deleted ones among them", "root가 T인 subtree의 node 수와, 그 가운데 지운 node의 수")],
                ["T_{\\text{left}},\\ T_{\\text{right}}", t("children of T. A missing child has size 0", "T의 두 자식. 자식이 없으면 크기는 0이다")],
                ["\\alpha_{\\text{bal}}", t("largest share of one child, between 0.5 and 1. The default is 0.6", "한쪽 자식이 차지할 수 있는 비율. 0.5와 1 사이이며 기본값은 0.6이다")],
                ["\\alpha_{\\text{del}}", t("largest share of deleted nodes, between 0 and 1. The default is 0.5", "지운 node의 비율. 0과 1 사이이며 기본값은 0.5다")],
            ]}/>
            <T
                en={<p>
                    A subtree that violates one of them is flattened to a list of its points without the deleted ones, and built again.
                    The rest of the tree is not touched. The code never rebuilds subtrees of ten nodes or fewer, because two nodes
                    alone cannot satisfy the first criterion. <strong>Example.</strong> The points 1, 2, …, 11 are inserted in this order.
                    After ten insertions the tree is a list of height 10. The eleventh gives the root{" "}
                    <InlineMath math="S(T) = 11"/> and one child with 10 nodes. The first criterion requires fewer than{" "}
                    <InlineMath math="0.6 \cdot 10 = 6"/>, so the tree is rebuilt with the root 6, and its height is 4.
                </p>}
                ko={<p>
                    조건을 어긴 subtree는 지운 점을 빼고 점의 목록으로 펼친 뒤 다시 만든다. tree의 나머지는 건드리지 않는다. node 두 개로는 첫 조건을 만족할 수 없으므로 코드에서는 node가 열 개 이하인 subtree를 다시 만들지 않는다. <strong>예.</strong> 점 1, 2, …, 11을
                    이 순서로 넣자. 열 개를 넣으면 tree는 높이가 10인 list다. 열한 번째 점을 넣으면 root에서 <InlineMath math="S(T) = 11"/>이고 자식 하나의 node가 10개다. 첫 조건에 따르면 자식의 node가{" "}
                    <InlineMath math="0.6 \cdot 10 = 6"/>개보다 적어야 하므로 tree를 다시 만든다. root는 6이 되고 높이는 4가 된다.
                </p>}
            />
            <T
                en={<p>
                    <strong>Property 1.</strong> If the first criterion holds at every node, a tree with <InlineMath math="n"/> nodes has a
                    height of at most
                </p>}
                ko={<p>
                    <strong>성질 1.</strong> 모든 node에서 첫 조건이 성립하면 node가 <InlineMath math="n"/>개인 tree의 높이는 다음 값을 넘지 않는다.
                </p>}
            />
            <BlockMath math="h \le \log_{1/\alpha_{\text{bal}}}(n) + 1"/>
            <Terms items={[
                ["h", t("height, the number of nodes on the longest path from the root", "높이. root에서 시작하는 가장 긴 경로의 node 수")],
                ["n", t("number of nodes, including the deleted ones", "지운 node를 포함한 node 수")],
            ]}/>
            <Proof title={t("Proof of the height", "높이의 증명")}>
                <T
                    en={<p>
                        Step 1. By the criterion every child of a node with the size <InlineMath math="s"/> has fewer than{" "}
                        <InlineMath math="\alpha_{\text{bal}}(s-1) < \alpha_{\text{bal}}\,s"/> nodes.
                    </p>}
                    ko={<p>
                        1단계. 조건에 따라 크기가 <InlineMath math="s"/>인 node의 자식은 모두 node가 <InlineMath math="\alpha_{\text{bal}}(s-1) < \alpha_{\text{bal}}\,s"/>개보다 적다.
                    </p>}
                />
                <T
                    en={<p>
                        Step 2. A node that is <InlineMath math="k"/> edges below the root therefore has a subtree of fewer than{" "}
                        <InlineMath math="\alpha_{\text{bal}}^k\, n"/> nodes for <InlineMath math="k \ge 1"/>. The subtree contains at least
                        the node itself, so <InlineMath math="1 \le \alpha_{\text{bal}}^k\, n"/>.
                    </p>}
                    ko={<p>
                        2단계. 따라서 root에서 간선 <InlineMath math="k \ge 1"/>개만큼 아래에 있는 node의 subtree는 node가 <InlineMath math="\alpha_{\text{bal}}^k\, n"/>개보다 적다. subtree에는
                        적어도 자기 자신이 있으므로 <InlineMath math="1 \le \alpha_{\text{bal}}^k\, n"/>이다.
                    </p>}
                />
                <T
                    en={<p>
                        Step 3. Taking logarithms gives <InlineMath math="k \le \log_{1/\alpha_{\text{bal}}}(n)"/>. The height counts nodes and is
                        one larger than the largest <InlineMath math="k"/>. ∎
                    </p>}
                    ko={<p>
                        3단계. 양변에 로그를 취하면 <InlineMath math="k \le \log_{1/\alpha_{\text{bal}}}(n)"/>이다. 높이는 node를 세므로 가장 큰 <InlineMath math="k"/>보다 1 크다. ∎
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    The exempt small subtrees add at most nine levels. <strong>Property 2.</strong> A rebuild is paid for by the insertions
                    and deletions that made it necessary. With <InlineMath math="O(s \log s)"/> for building a subtree, an insertion costs{" "}
                    <InlineMath math="O(\log^2 n)"/> on average over any sequence of insertions.
                </p>}
                ko={<p>
                    조건을 검사하지 않는 작은 subtree 때문에 높이가 많아야 9만큼 늘 수 있다. <strong>성질 2.</strong> rebuild의 비용은 그것을 필요하게 만든 insertion과 deletion이 나누어 낸다. subtree를 만드는 데{" "}
                    <InlineMath math="O(s \log s)"/>가 든다면, 어떤 순서로 넣더라도 insertion 하나의 비용은 평균 <InlineMath math="O(\log^2 n)"/>이다.
                </p>}
            />
            <Proof title={t("Proof of the average cost of an insertion", "Insertion의 평균 비용의 증명")}>
                <T
                    en={<p>
                        Step 1. Right after a build with <InlineMath math="s_0"/> nodes each child has at most{" "}
                        <InlineMath math="s_0/2"/> nodes. Suppose the criterion fails after <InlineMath math="m"/> further insertions. All of
                        them went at most into the larger child, so
                    </p>}
                    ko={<p>
                        1단계. node <InlineMath math="s_0"/>개로 막 만든 subtree에서 자식의 node는 <InlineMath math="s_0/2"/>개 이하다. 그 뒤 점을 <InlineMath math="m"/>개 넣고 나서 조건이 깨졌다고 하자. 많아야 이
                        점들이 모두 큰 쪽 자식에 들어갔으므로 다음이 성립한다.
                    </p>}
                />
                <BlockMath math="\alpha_{\text{bal}}(s_0 + m - 1) \le \frac{s_0}{2} + m \quad\Longrightarrow\quad m \ge \frac{(\alpha_{\text{bal}} - \tfrac12)\,s_0 - \alpha_{\text{bal}}}{1 - \alpha_{\text{bal}}}"/>
                <Terms items={[
                    ["s_0", t("new term: size of the subtree when it was built", "새로 추가된 항. subtree를 만들었을 때의 크기")],
                    ["m", t("new term: number of insertions into it since then", "새로 추가된 항. 그 뒤로 이 subtree에 넣은 점의 수")],
                ]}/>
                <T
                    en={<p>
                        Step 2. For <InlineMath math="\alpha_{\text{bal}} = 0.6"/> this is <InlineMath math="m \ge s_0/4 - 1.5"/>. The
                        number of insertions since the last build is thus proportional to the size{" "}
                        <InlineMath math="s = s_0 + m"/> of the subtree. Dividing the cost{" "}
                        <InlineMath math="O(s\log s)"/> among them gives <InlineMath math="O(\log s)"/> for each.
                    </p>}
                    ko={<p>
                        2단계. <InlineMath math="\alpha_{\text{bal}} = 0.6"/>이면 <InlineMath math="m \ge s_0/4 - 1.5"/>이다. 곧, 마지막으로 만든 뒤에 넣은 점의 수가 subtree의 크기{" "}
                        <InlineMath math="s = s_0 + m"/>에 비례한다. 비용 <InlineMath math="O(s\log s)"/>를 이 점들에 나누면 하나에 <InlineMath math="O(\log s)"/>다.
                    </p>}
                />
                <T
                    en={<p>
                        Step 3. An insertion lies in the subtrees of all nodes on its path. By Property 1 these are{" "}
                        <InlineMath math="O(\log n)"/>, and it pays <InlineMath math="O(\log n)"/> for each. The descent itself costs{" "}
                        <InlineMath math="O(\log n)"/>. ∎
                    </p>}
                    ko={<p>
                        3단계. 넣은 점은 경로에 있는 모든 node의 subtree에 속한다. 성질 1에 따라 이런 node는 <InlineMath math="O(\log n)"/>개이고, 하나마다 <InlineMath math="O(\log n)"/>을 낸다. 내려가는 비용은{" "}
                        <InlineMath math="O(\log n)"/>이다. ∎
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    A single rebuild near the root is still expensive. The paper rebuilds subtrees above a certain size, 1500 nodes in
                    its experiments, in a second thread. Operations that arrive meanwhile are logged and applied to the new subtree before
                    it replaces the old one. The code here rebuilds everything in one thread.
                </p>}
                ko={<p>
                    그래도 root 근처의 rebuild 한 번은 비싸다. 논문은 일정한 크기보다 큰 subtree를 두 번째 thread에서 다시 만들며, 실험에서는 이 크기를 node 1500개로 두었다. 그동안 들어온 연산은 기록해 두었다가 새 subtree에 적용한 뒤 옛것과 바꾼다. 여기의 코드는 모두 한 thread에서 다시
                    만든다.
                </p>}
            />

            <h2>{t("Nearest Neighbor Search", "Nearest neighbor 탐색")}</h2>
            <T
                en={<p>
                    The search keeps the <InlineMath math="k"/> nearest points found so far, sorted by distance. It starts at the root,
                    tests the point of the node if it is not deleted, and visits the child with the nearer bounding box first. A subtree is
                    skipped if its box is farther away than the worst of the <InlineMath math="k"/> points:
                </p>}
                ko={<p>
                    탐색은 지금까지 찾은 가장 가까운 점 <InlineMath math="k"/>개를 거리순으로 보관한다. root에서 시작해, 지우지 않은 node이면 그 점을 검사하고, bounding box가 더 가까운 자식을 먼저 들른다. 상자가 점{" "}
                    <InlineMath math="k"/>개 가운데 가장 먼 것보다도 멀면 그 subtree는 건너뛴다.
                </p>}
            />
            <BlockMath math="\operatorname{dist}^2(y, B) = \sum_{a \in \{x,y,z\}} \max\bigl(b^{\min}_a - y_a,\ y_a - b^{\max}_a,\ 0\bigr)^2 > d_k^2 \quad\Longrightarrow\quad \text{skip}"/>
            <Terms items={[
                ["y,\\ y_a", t("query point and its coordinate on the axis a", "질의점과 그 점의 축 a 좌표")],
                ["B,\\ b^{\\min},\\ b^{\\max}", t("bounding box of the subtree and its two extreme corners", "subtree의 bounding box와 양 끝 꼭짓점")],
                ["d_k", t("distance of the k-th neighbor found so far, or the search radius as long as fewer than k are known", "지금까지 찾은 k번째 이웃의 거리. k개를 아직 못 찾았으면 탐색 반지름이다")],
            ]}/>
            <T
                en={<p>
                    The answer is exact. Every point <InlineMath math="q"/> of the subtree satisfies{" "}
                    <InlineMath math="b^{\min}_a \le q_a \le b^{\max}_a"/>, so <InlineMath math="|q_a - y_a|"/> is at least the term of the sum
                    for each axis, and <InlineMath math="\lVert q - y\rVert \ge \operatorname{dist}(y, B) > d_k"/>. No skipped point can
                    be among the <InlineMath math="k"/> nearest. For points in general position the expected cost is{" "}
                    <InlineMath math="O(\log n)"/> (Friedman, Bentley &amp; Finkel, 1977).
                </p>}
                ko={<p>
                    답은 정확하다. subtree의 모든 점 <InlineMath math="q"/>는 <InlineMath math="b^{\min}_a \le q_a \le b^{\max}_a"/>를 만족하므로 축마다 <InlineMath math="|q_a - y_a|"/>가 위 합의 항
                    이상이고, <InlineMath math="\lVert q - y\rVert \ge \operatorname{dist}(y, B) > d_k"/>다. 따라서 건너뛴 점은 가장 가까운 <InlineMath math="k"/>개에 들 수 없다. 점들이 특별한 배치에 있지 않으면 기대 비용은{" "}
                    <InlineMath math="O(\log n)"/>이다(Friedman, Bentley &amp; Finkel, 1977).
                </p>}
            />

            <h2>{t("An ikd-Tree in Motion", "움직이는 로봇의 ikd-Tree")}</h2>
            <T
                en={<p>
                    The robot below walks along a passage and inserts 14 points of the floor and the walls for each meter. The lower figure shows
                    the tree with the root at the top and the points in their order from left to right. Move on several times with{" "}
                    <InlineMath math="\alpha_{\text{bal}} = 0.6"/> and then without rebuilding. The
                    new points all hang below the same few nodes, and the height becomes more than twice as large. Deleting a box behind the robot leaves empty circles until a rebuild removes them. The boxes of the
                    chosen depth are drawn around the points that they contain.
                </p>}
                ko={<p>
                    아래 로봇은 통로를 걸으며 1 m마다 바닥과 벽의 점 14개를 넣는다. 아래쪽 그림은 tree다. 맨 위가 root이고 점은 왼쪽부터 순서대로 놓여 있다. <InlineMath math="\alpha_{\text{bal}} = 0.6"/>으로 여러 번 앞으로 간 뒤 rebuild를 하지 않는 경우와 비교해
                    보자. 새 점이 모두 몇 개 안 되는 node 아래에 매달려 높이가 두 배 넘게 커진다. 로봇 뒤의 상자를 지우면 rebuild가 걷어 낼 때까지 빈 원이 남는다. 고른 깊이의 bounding box는 그 안의 점들을 둘러싸게 그렸다.
                </p>}
            />
            <IkdTreeDemo/>

            <h2>{t("Results", "결과")}</h2>
            <T
                en={<>
                    <p>
                        Both estimators run on the two simulated LiDAR scenarios with the same filter parameters. The table shows the root mean
                        square (RMS) of the 3D position error over eleven random seeds.
                    </p>
                    <table>
                        <thead><tr><th>median (smallest to largest)</th><th>FAST-LIO</th><th>FAST-LIO2</th></tr></thead>
                        <tbody>
                            <tr><td>hall, ×1</td><td>0.008 m (0.004 to 0.012)</td><td>0.016 m (0.005 to 0.026)</td></tr>
                            <tr><td>hall, ×2</td><td>0.012 m (0.004 to 0.017)</td><td>0.010 m (0.006 to 0.021)</td></tr>
                            <tr><td>hall, ×4</td><td>0.012 m (0.006 to 0.025)</td><td>0.013 m (0.009 to 0.025)</td></tr>
                            <tr><td>corridor, ×1</td><td>0.39 m (0.07 to 1.58)</td><td>0.58 m (0.07 to 0.82)</td></tr>
                        </tbody>
                    </table>
                    <p>
                        In the hall both stay within a few centimeters at all speeds. The scene consists of planes and the sensor has rings, which
                        are the conditions for which the features were designed, so the raw points bring no gain here. The paper reports
                        its gains with sensors and scenes where features are scarce. In the corridor no plane constrains the motion along
                        the axis for most of the run, and the position there depends on the IMU alone in both cases.
                    </p>
                </>}
                ko={<>
                    <p>
                        시뮬레이션의 LiDAR 시나리오 두 개에 같은 filter 파라미터로 두 추정기를 실행했다. 표의 값은 random seed 열한 개에서 구한 3D 위치 오차의 root mean square(RMS)다.
                    </p>
                    <table>
                        <thead><tr><th>중앙값 (최솟값과 최댓값)</th><th>FAST-LIO</th><th>FAST-LIO2</th></tr></thead>
                        <tbody>
                            <tr><td>홀, ×1</td><td>0.008 m (0.004, 0.012)</td><td>0.016 m (0.005, 0.026)</td></tr>
                            <tr><td>홀, ×2</td><td>0.012 m (0.004, 0.017)</td><td>0.010 m (0.006, 0.021)</td></tr>
                            <tr><td>홀, ×4</td><td>0.012 m (0.006, 0.025)</td><td>0.013 m (0.009, 0.025)</td></tr>
                            <tr><td>복도, ×1</td><td>0.39 m (0.07, 1.58)</td><td>0.58 m (0.07, 0.82)</td></tr>
                        </tbody>
                    </table>
                    <p>
                        홀에서는 어느 속도에서나 둘 다 오차가 몇 cm를 넘지 않는다. 이 장면은 평면으로 되어 있고 센서에는 ring이 있다. feature는 바로 이런 조건을 위해 설계된 것이므로 여기서는 raw point를 쓰는 이득이 없다. 논문이 보고한 이득은 feature가 적은 센서와 장면에서 나온다. 복도에서는
                        대부분의 시간 동안 축 방향을 구속하는 평면이 없어, 두 방법 모두 이 방향의 위치를 IMU에만 의존해 구한다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        The next table shows the work of the ikd-Tree as the map grows. A tree is built from <InlineMath math="n"/> points on a
                        floor, 1000 points are inserted in one part of it, and the points in all rebuilt subtrees are counted. A static k-d
                        tree is built from all points each time.
                    </p>
                    <table>
                        <thead><tr><th>map points <InlineMath math="n"/></th><th>rebuilt for 1000 insertions</th><th>static tree</th><th>height</th></tr></thead>
                        <tbody>
                            <tr><td>1000</td><td>5113</td><td>2000</td><td>14</td></tr>
                            <tr><td>4000</td><td>2872</td><td>5000</td><td>16</td></tr>
                            <tr><td>16 000</td><td>1449</td><td>17 000</td><td>17</td></tr>
                            <tr><td>64 000</td><td>702</td><td>65 000</td><td>19</td></tr>
                            <tr><td>256 000</td><td>446</td><td>257 000</td><td>20</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The larger the map, the less the same number of new points disturbs its balance. For a small map, however, the static
                        tree is cheaper. The maps of the two scenarios have 1000 to 4000 points and lie at this limit.
                    </p>
                </>}
                ko={<>
                    <p>
                        다음 표는 지도가 커질 때 ikd-Tree가 하는 일의 양이다. 바닥 위의 점 <InlineMath math="n"/>개로 tree를 만들고, 그 일부 구역에 점 1000개를 넣으면서 다시 만든 subtree의 점을 모두 센다. static k-d tree는 매번 모든 점으로 만든다.
                    </p>
                    <table>
                        <thead><tr><th>지도의 점 <InlineMath math="n"/></th><th>1000개를 넣을 때 rebuild한 점</th><th>static tree</th><th>높이</th></tr></thead>
                        <tbody>
                            <tr><td>1000</td><td>5113</td><td>2000</td><td>14</td></tr>
                            <tr><td>4000</td><td>2872</td><td>5000</td><td>16</td></tr>
                            <tr><td>16 000</td><td>1449</td><td>17 000</td><td>17</td></tr>
                            <tr><td>64 000</td><td>702</td><td>65 000</td><td>19</td></tr>
                            <tr><td>256 000</td><td>446</td><td>257 000</td><td>20</td></tr>
                        </tbody>
                    </table>
                    <p>
                        지도가 클수록 같은 수의 새 점이 균형을 덜 흐트러뜨린다. 반대로 지도가 작으면 static tree가 더 싸다. 두 시나리오의 지도는 점이 1000개에서 4000개 사이라 그 경계에 있다.
                    </p>
                </>}
            />

            <h2>{t("Limits", "한계")}</h2>
            <T
                en={<>
                    <p>
                        <strong>The point nearest to the center is not the most accurate one.</strong> The floor of the hall lies on the boundary
                        between two layers of cubes. Range noise puts its points above or below, and in either cube a point farther from the
                        floor is nearer to the center. Over three seeds the floor of the map lies 8 mm too high on average, against 1 mm if the first
                        point of a cube is kept instead. With that rule the median error in the hall at ×1 falls from 0.016 m to 0.006 m.
                        The published rule has the advantage that the result does not depend on the order of the points.
                    </p>
                    <p>
                        <strong>Directions without planes and overconfidence.</strong> The filter is that of <PageLink slug="fast_lio"/>, so
                        the axis of a long corridor remains unconstrained, and the map is treated as exact. In the corridor the filter
                        reports a standard deviation of a few millimeters along the axis, while the error is as large as 1.5 m.
                    </p>
                    <p>
                        <strong>No loop closure.</strong> Points that leave the region are lost. If the robot returns, the region is mapped again
                        at the drifted pose. A pose graph (<PageLink slug="spa"/>) or a submap method is needed to correct a loop.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>중심에 가장 가까운 점이 가장 정확한 점은 아니다.</strong> 홀의 바닥은 정육면체의 두 층이 만나는 경계에 놓여 있다. range noise 때문에 바닥의 점은 경계의 위나 아래로 가고, 어느 쪽 정육면체에서든 바닥에서 더 벗어난 점이 중심에 더 가깝다. seed 세 개로 재면 지도의 바닥이 평균 8 mm
                        높다. 정육면체에 처음 들어온 점을 남기면 1 mm다. 그렇게 하면 홀의 ×1에서 오차의 중앙값이 0.016 m에서 0.006 m로 줄어든다. 논문의 규칙에는 결과가 점의 순서에 의존하지 않는다는 장점이 있다.
                    </p>
                    <p>
                        <strong>평면이 없는 방향과 지나치게 작은 covariance.</strong> filter가 <PageLink slug="fast_lio"/>와 같으므로 긴 복도의 축 방향은 여전히 구속되지 않고, 지도는 정확한 값으로 다루어진다. 복도에서 filter가 내놓는 축 방향의 표준편차는 몇 mm인데 오차는 1.5 m까지
                        커진다.
                    </p>
                    <p>
                        <strong>Loop closure가 없음.</strong> 영역을 벗어난 점은 사라진다. 로봇이 돌아오면 drift가 생긴 pose에서 그 구역의 지도를 다시 만든다. loop를 바로잡으려면 pose graph(<PageLink slug="spa"/>)나 submap을 쓰는 방법이 필요하다.
                    </p>
                </>}
            />

            <h2>{t("Differences from the Published System", "발표된 시스템과의 차이")}</h2>
            <T
                en={<ul>
                    <li><strong>State.</strong> The paper estimates the pose of the LiDAR relative to the IMU together with the rest, which gives
                        an error with 24 components. Here this pose is known, and the error has 18.</li>
                    <li><strong>Planes.</strong> The paper fits them to five map points. The code uses ten, within 2 m. With five, the range noise of the
                        sparse map tilts the normals, and the median error in the hall rises from 0.016 m to 0.058 m.</li>
                    <li><strong>Region.</strong> The side is 40 m instead of 1000 m, so that the deletion can be observed in a building.</li>
                    <li><strong>Rebuilding.</strong> There is no second thread. The order of equally distant neighbors is fixed by the index of
                        the points, which makes the three implementations return identical neighbors.</li>
                    <li><strong>Start.</strong> The pose and the velocity at the start are given, as on the page of FAST-LIO.</li>
                </ul>}
                ko={<ul>
                    <li><strong>상태.</strong> 논문은 IMU에서 본 LiDAR의 pose도 함께 추정하므로 오차의 성분이 24개다. 여기서는 이 pose를 안다고 보므로 18개다.</li>
                    <li><strong>평면.</strong> 논문은 지도 점 다섯 개에 평면을 맞춘다. 코드는 2 m 안의 열 개를 쓴다. 다섯 개를 쓰면 성긴 지도에서 range noise 때문에 normal이 기울어, 홀의 오차의 중앙값이 0.016 m에서 0.058 m로 커진다.</li>
                    <li><strong>영역.</strong> 건물 안에서도 deletion을 볼 수 있도록 한 변을 1000 m가 아니라 40 m로 두었다.</li>
                    <li><strong>Rebuild.</strong> 두 번째 thread가 없다. 거리가 같은 이웃의 순서를 점의 번호로 정하므로 세 언어의 구현이 똑같은 이웃을 돌려준다.</li>
                    <li><strong>시작.</strong> FAST-LIO 페이지에서와 같이 시작 pose와 시작 속도가 주어진다.</li>
                </ul>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <table>
                        <thead><tr><th>operation on a map of <InlineMath math="n"/> points</th><th>static k-d tree</th><th>ikd-Tree</th></tr></thead>
                        <tbody>
                            <tr><td>adding a point</td><td><InlineMath math="O(n \log n)"/>, new tree</td><td><InlineMath math="O(\log^2 n)"/> on average</td></tr>
                            <tr><td>deleting a box</td><td><InlineMath math="O(n \log n)"/>, new tree</td><td>labels, at most <InlineMath math="O(n)"/></td></tr>
                            <tr><td>nearest neighbors</td><td><InlineMath math="O(\log n)"/> expected</td><td><InlineMath math="O(\log n)"/> expected</td></tr>
                            <tr><td>memory</td><td><InlineMath math="O(n)"/></td><td><InlineMath math="O(n)"/>, plus deleted nodes, fewer than the valid ones</td></tr>
                        </tbody>
                    </table>
                    <ul>
                        <li><strong>Work per sweep.</strong> In the hall 960 returns are used per sweep, 508 of them find a plane, and the update takes 2.9 iterations. On average 51 points are inserted and 263 points rebuilt per sweep, at most 6665 in one sweep. In the corridor the numbers are 940, 801, 4.2, 37, 198 and 3155.</li>
                        <li><strong>Choice of the cube.</strong> With <InlineMath math="l = 0.25"/> m the map of the hall has 13 200 points instead of
                            3100 and the median error is 0.009 m. With 1 m only 840 points remain, the ten neighbors span several surfaces, and
                            the error rises to 0.26 m.</li>
                        <li><strong>Choice of the criteria.</strong> A smaller <InlineMath math="\alpha_{\text{bal}}"/> gives a lower tree and more
                            rebuilding. A smaller <InlineMath math="\alpha_{\text{del}}"/> removes deleted nodes earlier. The estimate does not
                            depend on either, since the search is exact for every shape of the tree.</li>
                    </ul>
                </>}
                ko={<>
                    <table>
                        <thead><tr><th>점이 <InlineMath math="n"/>개인 지도의 연산</th><th>static k-d tree</th><th>ikd-Tree</th></tr></thead>
                        <tbody>
                            <tr><td>점 하나 넣기</td><td><InlineMath math="O(n \log n)"/>, tree를 새로 만든다</td><td>평균 <InlineMath math="O(\log^2 n)"/></td></tr>
                            <tr><td>상자 지우기</td><td><InlineMath math="O(n \log n)"/>, tree를 새로 만든다</td><td>label만 단다. 많아야 <InlineMath math="O(n)"/></td></tr>
                            <tr><td>nearest neighbor</td><td>기댓값 <InlineMath math="O(\log n)"/></td><td>기댓값 <InlineMath math="O(\log n)"/></td></tr>
                            <tr><td>메모리</td><td><InlineMath math="O(n)"/></td><td><InlineMath math="O(n)"/>. 지운 node가 더 있지만 남은 점보다 적다</td></tr>
                        </tbody>
                    </table>
                    <ul>
                        <li><strong>Sweep마다의 작업.</strong> 홀에서는 sweep마다 return 960개를 쓰고 그 가운데 508개가 평면을 찾으며, update는 평균 2.9번 iteration한다. sweep마다 평균 51개를 넣고 263개를 다시 만들며, 한 sweep에서 가장 많이 다시 만든 것은 6665개다. 복도에서는 차례로 940, 801, 4.2, 37, 198, 3155다.</li>
                        <li><strong>정육면체의 크기.</strong> <InlineMath math="l = 0.25"/> m이면 홀의 지도는 점이 3100개가 아니라 13 200개이고 오차의 중앙값은 0.009 m다. 1 m이면 840개만 남아 이웃 열 개가 여러 표면에 걸치고 오차가 0.26 m로 커진다.</li>
                        <li><strong>두 조건의 값.</strong> <InlineMath math="\alpha_{\text{bal}}"/>이 작을수록 tree가 낮고 rebuild가 많다. <InlineMath math="\alpha_{\text{del}}"/>이 작을수록 지운 node를 빨리 걷어 낸다. tree의 모양과
                            상관없이 탐색이 정확하므로 추정 결과는 두 값에 의존하지 않는다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The filter keeps the state, its covariance, the tree and the map region. The details of the propagation and of the iterated
                    update are those of <PageLink slug="fast_lio"/>.
                </p>}
                ko={<p>
                    filter는 상태와 covariance, tree, 지도의 영역을 보관한다. propagation과 iterated update의 자세한 내용은 <PageLink slug="fast_lio"/>와 같다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>The region is tested with the predicted position, before the points of the sweep are used.</li>
                    <li>The planes are searched again in every iteration. The tree does not change during the update.</li>
                    <li>The points enter the map one after another at the corrected pose. The first sweep has no map and skips the update.</li>
                </ol>}
                ko={<ol>
                    <li>영역은 sweep의 점을 쓰기 전에 예측한 위치로 검사한다.</li>
                    <li>평면은 iteration마다 다시 찾는다. update를 하는 동안 tree는 변하지 않는다.</li>
                    <li>점은 보정한 pose에서 하나씩 지도에 넣는다. 첫 sweep에는 지도가 없으므로 update를 건너뛴다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    FAST-LIO2 and FAST-LIO are computed in the background in a few seconds and then replayed. The large blue points are the
                    raw points on planes, the purple points the map in the tree, darker with height, and the gray surfaces the true walls and
                    obstacles. The pink rectangle is the outline of the map region on the floor. In the corridor it follows the robot, and from 14 s on
                    the map behind the robot disappears. Switch to FAST-LIO to see that its features cover fewer points of the sweep and
                    its map keeps everything. Points near the ceiling are not drawn.
                </p>}
                ko={<p>
                    FAST-LIO2와 FAST-LIO를 background에서 몇 초 동안 계산한 뒤 재생한다. 큰 파란 점은 평면 위의 raw point, 보라색 점은 tree에 있는 지도로 높을수록 진하고, 회색 면은 실제 벽과 장애물이다. 분홍색 사각형은 지도의 영역을 바닥에 그린 윤곽이다. 복도에서는 이 영역이 로봇을 따라가며, 14 s부터
                    로봇 뒤의 지도가 사라진다. FAST-LIO로 바꾸면 지도에 있는 점이 하나도 지워지지 않는다. 천장 근처의 점은 그리지 않는다.
                </p>}
            />
            <FastLio2Demo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The module fast_lio2 contains the map region and the order of the stages. The ikd-Tree is a module of its own in core and answers
                    the same queries as the static k-d tree. The filter in lidar_inertial is shared with{" "}
                    <PageLink slug="fast_lio"/>.
                </p>}
                ko={<p>
                    fast_lio2 모듈에는 지도의 영역과 단계의 순서가 들어 있다. ikd-Tree는 core의 독립된 모듈이고 static k-d tree와 같은 질의에 답한다. lidar_inertial의 filter는 <PageLink slug="fast_lio"/>와 함께 쓴다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/lidar_odometry/fast_lio2.py", pyImpl), file("python/slam/core/ikdtree.py", pyTree),
                    file("python/slam/core/lidar_inertial.py", pyFilter)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/lidar_odometry/fast_lio2.hpp", cppHeader), file("cpp/src/lidar_odometry/fast_lio2.cpp", cppImpl),
                    file("cpp/include/slam/core/ikdtree.hpp", cppTreeHeader), file("cpp/src/core/ikdtree.cpp", cppTree),
                    file("cpp/src/core/lidar_inertial.cpp", cppFilter)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    W. Xu, Y. Cai, D. He, J. Lin, F. Zhang,{" "}
                    <a href="https://doi.org/10.1109/TRO.2022.3141876" target="_blank" rel="noopener noreferrer"><em>FAST-LIO2: Fast
                    Direct LiDAR-Inertial Odometry</em></a>, IEEE Transactions on Robotics 38(4):2053–2073, 2022 — {t("the system, the map region and the use of raw points", "전체 시스템, 지도의 영역, raw point의 사용")}.
                </li>
                <li>
                    Y. Cai, W. Xu, F. Zhang,{" "}
                    <a href="https://arxiv.org/abs/2102.10808" target="_blank" rel="noopener noreferrer"><em>ikd-Tree: An Incremental K-D
                    Tree for Robotic Applications</em></a>, arXiv:2102.10808, 2021 — {t("the tree, its criteria and its complexity", "tree와 두 조건, 복잡도")}.
                </li>
                <li>
                    J. L. Bentley,{" "}
                    <a href="https://doi.org/10.1145/361002.361007" target="_blank" rel="noopener noreferrer"><em>Multidimensional Binary
                    Search Trees Used for Associative Searching</em></a>, Communications of the ACM 18(9):509–517, 1975 — {t("the k-d tree", "k-d tree")}.
                </li>
                <li>
                    J. H. Friedman, J. L. Bentley, R. A. Finkel,{" "}
                    <a href="https://doi.org/10.1145/355744.355745" target="_blank" rel="noopener noreferrer"><em>An Algorithm for Finding
                    Best Matches in Logarithmic Expected Time</em></a>, ACM Transactions on Mathematical Software 3(3):209–226, 1977 — {t("the expected cost of the search", "탐색의 기대 비용")}.
                </li>
            </ol>
        </>
    )
}

export default FastLio2Page
