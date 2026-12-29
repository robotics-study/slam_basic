import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import VisualDemo from "../../../components/panels/visual_slam/VisualDemo";
import pyImpl from "../../../../../python/slam/visual_slam/orb_slam.py?raw";
import pyFront from "../../../../../python/slam/visual_slam/front_end.py?raw";
import pyMap from "../../../../../python/slam/visual_slam/feature_map.py?raw";
import pySimilarity from "../../../../../python/slam/core/similarity.py?raw";
import cppHeader from "../../../../../cpp/include/slam/visual_slam/orb_slam.hpp?raw";
import cppImpl from "../../../../../cpp/src/visual_slam/orb_slam.cpp?raw";
import cppMap from "../../../../../cpp/src/visual_slam/feature_map.cpp?raw";
import cppSimilarity from "../../../../../cpp/src/core/similarity.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `for each frame with features F:
    # 1 tracking
    predict T with the last motion
    L = points seen from the local map K1 + K2 of the last keyframe
    match F to L within 40 px of the predicted pixels
    T = RANSAC(P3P);  refine T on the inliers
    if F keeps more than 90 % of the points of the last keyframe: next frame

    # 2 local mapping
    insert keyframe k;  join it to the spanning tree
    remove points with fewer than 3 keyframes, two keyframes after their creation
    new points from the disparities and from the covisible keyframes
    bundle adjustment of K1 and its points, other keyframes fixed

    # 3 loop detection
    s_min = smallest bag-of-words score of k with its covisible keyframes
    candidates = keyframes outside the local map with a score >= s_min

    for each candidate c, at most 3:
        # 4 similarity transform
        match the points of k to the points around c
        S = RANSAC(alignment of 3 point pairs)
        if fewer than 8 inliers: next candidate
        refine the pose of k on the points around c

        # 5 loop correction
        optimize all keyframes over the essential graph with the new edge (c, k)
        move every point and every frame with its keyframe
        merge the points that show the same place
        bundle adjustment of the whole map
        break`

const OrbSlamPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    ORB-SLAM (Mur-Artal, Montiel &amp; Tardós, 2015) extends feature-based <PageLink slug="visual_odometry"/> to a
                    complete SLAM system. The same ORB features serve to track the camera, to build the map and to recognize places.
                    Keyframes are connected by the points they share, and this graph decides which part of the map each task
                    uses. ORB-SLAM2 (2017) added stereo and RGB-D cameras, and ORB-SLAM3 (2021) an IMU and several maps. This
                    page derives the graph, the detection of a loop and its correction with similarity transforms, and runs a
                    reduced version on simulated features. What the version leaves out is listed below.
                </p>}
                ko={<p>
                    ORB-SLAM(Mur-Artal, Montiel &amp; Tardós, 2015)은 feature를 쓰는 <PageLink slug="visual_odometry"/>를 완전한 SLAM 시스템으로 넓힌 것이다. 카메라를 tracking하고, 지도를 만들고, 장소를 알아보는 데 같은 ORB feature를 쓴다.
                    keyframe은 함께 보는 점으로 연결되고, 이 graph로 작업마다 지도의 어느 부분을 쓸지 정한다. ORB-SLAM2(2017)는 stereo와 RGB-D 카메라를, ORB-SLAM3(2021)는 IMU와 여러 지도를 더했다. 이 페이지에서는 graph와 loop의 검출,
                    similarity transform으로 하는 보정을 유도하고, 줄인 구현을 시뮬레이션한 feature로 실행한다. 이 구현에서 뺀 것은 뒤에 적었다.
                </p>}
            />

            <h2>{t("Three Tasks on One Map", "하나의 지도를 쓰는 세 작업")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Given</strong> are frames with features, each a pixel and a binary descriptor, and with a stereo camera the
                        column in the right image. <strong>Sought</strong> are the pose of every frame and a map of points in which
                        a place visited twice appears only once. The work is divided by its urgency:
                    </p>
                    <table>
                        <thead><tr><th>Task</th><th>Runs</th><th>Variables</th></tr></thead>
                        <tbody>
                            <tr><td>tracking</td><td>every frame</td><td>pose of the frame</td></tr>
                            <tr><td>local mapping</td><td>every keyframe</td><td>neighboring keyframes and their points</td></tr>
                            <tr><td>loop closing</td><td>every keyframe, corrects rarely</td><td>all keyframes</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The original system runs them in three threads, following the separation of tracking and mapping in PTAM (Klein
                        &amp; Murray, 2007). A long optimization then does not delay the pose of the next frame.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주어진 것</strong>은 feature가 있는 frame이다. feature는 픽셀과 binary descriptor이고 stereo 카메라에서는 오른쪽 영상의 열도 있다. <strong>구하는 것</strong>은 frame마다의 pose와, 두 번 지나간 장소가 한 번만 나타나는
                        점 지도다. 얼마나 급한지에 따라 일을 나눈다.
                    </p>
                    <table>
                        <thead><tr><th>작업</th><th>실행</th><th>변수</th></tr></thead>
                        <tbody>
                            <tr><td>tracking</td><td>frame마다</td><td>frame의 pose</td></tr>
                            <tr><td>local mapping</td><td>keyframe마다</td><td>이웃 keyframe과 그 점</td></tr>
                            <tr><td>loop closing</td><td>keyframe마다. 보정은 드물다</td><td>모든 keyframe</td></tr>
                        </tbody>
                    </table>
                    <p>
                        원래 시스템은 PTAM(Klein &amp; Murray, 2007)이 tracking과 mapping을 나눈 것을 이어받아 세 작업을 세 thread에서 실행한다. 그래서 오래 걸리는 최적화가 다음 frame의 pose를 늦추지 않는다.
                    </p>
                </>}
            />

            <h2>{t("Covisibility Graph", "Covisibility graph")}</h2>
            <T
                en={<p>
                    Visual odometry uses the latest keyframes. When the robot returns to a place, older keyframes show the same
                    points and are more useful. ORB-SLAM therefore selects keyframes by the points they share. The{" "}
                    <strong>covisibility graph</strong> has the keyframes as nodes and an edge for every pair that shares enough of
                    them:
                </p>}
                ko={<p>
                    visual odometry는 가장 최근의 keyframe을 쓴다. 그러나 로봇이 전에 온 곳으로 돌아오면 같은 점이 보이는 옛 keyframe이 더 쓸모 있다. 그래서 ORB-SLAM은 함께 보는 점으로 keyframe을 고른다. <strong>covisibility graph</strong>는
                    keyframe을 node로 하고, 함께 보는 점이 충분히 많은 쌍을 edge로 잇는다.
                </p>}
            />
            <BlockMath math="\begin{gathered} w_{ij} = \lvert \mathcal P_i \cap \mathcal P_j \rvert, \qquad \mathcal N(i) = \{\, j \ne i : w_{ij} \ge \theta \,\}, \\[4pt] \mathcal K_1 = \{k\} \cup \mathcal N(k), \qquad \mathcal K_2 = \bigcup_{i \in \mathcal K_1} \mathcal N(i) \setminus \mathcal K_1 \end{gathered}"/>
            <Terms items={[
                ["\\mathcal P_i", t("new term: set of map points that keyframe i sees", "새로 추가된 항. keyframe i가 보는 지도 점의 집합")],
                ["w_{ij}", t("new term: weight of the edge, the number of shared points", "새로 추가된 항. edge의 가중치. 함께 보는 점의 수다")],
                ["\\theta", t("new term: smallest weight of an edge, 15 in the paper and 8 here", "새로 추가된 항. edge가 되는 가장 작은 가중치. 논문은 15, 여기서는 8이다")],
                ["\\mathcal N(i)", t("new term: neighbors of keyframe i in the graph", "새로 추가된 항. graph에서 keyframe i의 이웃")],
                ["\\mathcal K_1,\\ \\mathcal K_2", t("new term: the newest keyframe k with its neighbors, and the neighbors of these. Together they form the local map", "새로 추가된 항. 가장 새로운 keyframe k와 그 이웃, 그리고 그 이웃의 이웃. 둘을 합친 것이 local map이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> Keyframe 1 sees the points a to j, keyframe 2 sees c to l, and keyframe 3 sees i to r. Then{" "}
                        <InlineMath math="w_{12} = 8"/>, <InlineMath math="w_{23} = 4"/> and{" "}
                        <InlineMath math="w_{13} = 2"/>. With <InlineMath math="\theta = 8"/> only 1 and 2 are neighbors.
                    </p>
                    <p>
                        The covisibility graph has many edges. For the correction of a loop, ORB-SLAM uses a subset with the same nodes,
                        the <strong>essential graph</strong>. It consists of a spanning tree, of the edges with a high weight and
                        of the loop edges. The spanning tree joins each new keyframe to the earlier one with which it shares the
                        most points, so the graph is always connected. The weight for the second kind is 100 in the
                        paper and 20 here. At the end of the run shown in the demo, 44 keyframes have 230 covisibility edges and 95
                        edges in the essential graph.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예.</strong> keyframe 1이 점 a~j를, 2가 c~l을, 3이 i~r을 본다고 하자. 그러면 <InlineMath math="w_{12} = 8"/>, <InlineMath math="w_{23} = 4"/>, <InlineMath math="w_{13} = 2"/>다.{" "}
                        <InlineMath math="\theta = 8"/>이면 1과 2만 이웃이다.
                    </p>
                    <p>
                        covisibility graph에는 edge가 많다. ORB-SLAM은 loop를 보정할 때 node는 그대로 두고 edge를 줄인 <strong>essential graph</strong>를 쓴다. spanning tree, 가중치가 큰 edge, loop edge로 이루어진다. spanning tree는 새 keyframe을
                        가장 많은 점을 함께 보는 앞의 keyframe에 이으므로 graph는 언제나 연결되어 있다. 둘째 종류의 가중치 기준은 논문이 100, 여기서는 20이다. 데모의 첫 실행이 끝났을 때 keyframe 44개에 covisibility edge가 230개, essential graph의 edge가
                        95개 있다.
                    </p>
                </>}
            />

            <h2>Tracking</h2>
            <T
                en={<>
                    <p>
                        The camera is predicted with the motion between the last two frames. Each point of the local map is projected with
                        this pose, and only features within 40 px of the predicted pixel are compared with its descriptor. The guided
                        search has two advantages over a comparison with all features. It is faster, and a similar
                        descriptor elsewhere in the image causes no wrong match.
                    </p>
                    <p>
                        The pose follows from the reprojection error of the matches, as in <PageLink slug="visual_odometry"/>. ORB-SLAM
                        starts this optimization at the predicted pose. With only some thirty matches a few wrong ones pull this
                        solution away, so the version here first removes them with P3P inside RANSAC. If the search fails, all points
                        of the local map are matched without the prediction. A frame becomes a keyframe when it sees fewer than 90 %
                        of the points of the last one.
                    </p>
                </>}
                ko={<>
                    <p>
                        직전 두 frame 사이의 움직임으로 카메라의 pose를 예측한다. 이 pose로 local map의 점을 영상에 투영하고, 예측한 픽셀에서 40 px 안에 있는 feature하고만 descriptor를 비교한다. 이렇게 하면 모든 feature와 비교할 때보다 빠르고, 영상의
                        다른 곳에 있는 비슷한 descriptor와 잘못 짝지어지지 않는다.
                    </p>
                    <p>
                        pose는 <PageLink slug="visual_odometry"/>처럼 match의 reprojection error로 구한다. ORB-SLAM은 예측한 pose에서 바로 이 최적화를 시작한다. 그러나 match가 서른 개 남짓이면 틀린 match 몇 개에도 해가 크게 끌려간다. 그래서 여기서는
                        먼저 P3P를 넣은 RANSAC으로 틀린 match를 제거한다. 탐색에 실패하면 예측을 쓰지 않고 local map의 모든 점과 짝짓는다. 마지막 keyframe의 점 가운데 90%보다 적게 보이면 그 frame을 keyframe으로 삼는다.
                    </p>
                </>}
            />

            <h2>{t("Local Mapping", "Local mapping")}</h2>
            <T
                en={<>
                    <p>
                        A new keyframe adds points generously, from its disparities and by triangulation with all its neighbors. Points that
                        turn out to be wrong are removed soon afterward. A point has to be seen from at least three keyframes by the
                        time two further keyframes have been inserted. A correct point usually passes this test, while a point
                        from a wrong match rarely fits a third view.
                    </p>
                    <p>
                        Local bundle adjustment then refines <InlineMath math="\mathcal K_1"/> and all points it sees. Other keyframes that
                        see these points take part with a fixed pose. The cost function is that of visual odometry with another
                        choice of the variables. After a loop has been closed, <InlineMath math="\mathcal K_1"/> also contains keyframes from
                        the first visit, and new keyframes are held in place by the old part of the map.
                    </p>
                </>}
                ko={<>
                    <p>
                        새 keyframe은 disparity와, 모든 이웃 keyframe과의 triangulation으로 점을 넉넉히 만든다. 잘못된 점은 곧 제거한다. 점을 만든 뒤 keyframe이 두 개 더 들어올 때까지 적어도 세 keyframe에서 보여야 한다. 올바른 점은 대개 이 검사를 통과하고,
                        틀린 match로 만든 점은 셋째 시점에 맞는 일이 드물다.
                    </p>
                    <p>
                        그다음 local bundle adjustment로 <InlineMath math="\mathcal K_1"/>과 거기서 보이는 모든 점을 다듬는다. 같은 점을 보는 다른 keyframe은 pose를 고정한 채 참여한다. cost function은 visual odometry와 같고 변수의 선택만 다르다.
                        loop를 닫은 뒤에는 처음 지날 때의 keyframe도 <InlineMath math="\mathcal K_1"/>에 들어가므로, 지도의 옛 부분이 새 keyframe을 제자리에 붙잡아 둔다.
                    </p>
                </>}
            />

            <h2>{t("Detecting a Loop", "Loop의 검출")}</h2>
            <T
                en={<p>
                    Every keyframe is described by a vector of visual words, and an inverted index returns the similarity to all earlier
                    keyframes (<PageLink slug="appearance_based"/>). A fixed threshold for this score does not suit all scenes. ORB-SLAM
                    takes the threshold from the keyframe itself, from the scores with its neighbors, which certainly show the
                    same place:
                </p>}
                ko={<p>
                    keyframe마다 visual word의 벡터를 만들고, inverted index로 앞의 모든 keyframe과의 유사도를 구한다(<PageLink slug="appearance_based"/>). 이 점수의 threshold를 하나로 정하면 모든 장면에 맞지는 않는다. ORB-SLAM은 같은 장소를 보는 것이 확실한
                    이웃과의 점수에서 threshold를 얻는다.
                </p>}
            />
            <BlockMath math="s_{\min}(k) = \min_{i \in \mathcal N(k)} s(v_k, v_i), \qquad \mathcal C(k) = \{\, c < k : s(v_k, v_c) \ge s_{\min}(k),\ c \notin \mathcal K_1 \cup \mathcal K_2,\ w_{ck} = 0 \,\}"/>
            <Terms items={[
                ["v_k", t("new term: bag-of-words vector of keyframe k", "새로 추가된 항. keyframe k의 bag-of-words 벡터")],
                ["s(\\cdot,\\cdot)", t("new term: similarity of two such vectors, between 0 and 1", "새로 추가된 항. 두 벡터의 유사도. 0과 1 사이다")],
                ["\\mathcal N(k),\\ \\mathcal K_1 \\cup \\mathcal K_2", t("neighbors of k and its local map, which are excluded because they are already connected to k", "k의 이웃과 local map. 이미 k와 이어져 있으므로 후보에서 뺀다")],
                ["w_{ck}", t("number of points that c and k share", "c와 k가 함께 보는 점의 수")],
                ["\\mathcal C(k)", t("new term: candidates. The three with the highest scores are examined", "새로 추가된 항. 후보. 점수가 높은 셋을 검사한다")],
            ]}/>
            <T
                en={<p>
                    A candidate is only a similar view. A geometric test decides, since a wrong loop would bend the whole map
                    (<PageLink slug="robust_backend"/>). The points seen by keyframe <InlineMath math="k"/> are matched by descriptor
                    to the points around the candidate, and one transform has to explain enough of the pairs.
                </p>}
                ko={<p>
                    후보는 비슷하게 보이는 장면일 뿐이다. 잘못된 loop 하나가 지도 전체를 휘게 할 수 있으므로(<PageLink slug="robust_backend"/>) 기하 검사로 받아들일지 정한다. keyframe <InlineMath math="k"/>가 보는 점을 후보 주변의 점과 descriptor로 짝짓고,
                    하나의 변환으로 충분히 많은 쌍이 맞아야 한다.
                </p>}
            />

            <h2>{t("The Similarity Transform of a Loop", "Loop의 similarity transform")}</h2>
            <T
                en={<p>
                    With a single camera the scale drifts, so the same place has one size at the start of the loop and another at its
                    end. The two copies differ by a <strong>similarity transform</strong> with seven degrees of freedom
                    (Strasdat, Montiel &amp; Davison, 2010). These transforms form the group Sim(3):
                </p>}
                ko={<p>
                    카메라가 한 대면 scale에 drift가 생기므로 같은 장소의 크기가 loop의 시작과 끝에서 다르다. 두 사본은 자유도가 7인 <strong>similarity transform</strong>만큼 차이가 난다(Strasdat, Montiel &amp; Davison, 2010). 이 변환들은 group Sim(3)을
                    이룬다.
                </p>}
            />
            <BlockMath math="\begin{gathered} S = (s, R, t): \quad S\,x = s R x + t, \\[4pt] S_1 S_2 = (s_1 s_2,\ R_1 R_2,\ s_1 R_1 t_2 + t_1), \qquad S^{-1} = \bigl(\tfrac1s,\ R^\top,\ -\tfrac1s R^\top t\bigr) \end{gathered}"/>
            <Terms items={[
                ["s,\\ R,\\ t", t("new term: scale, rotation and translation. For s = 1 the transform is a pose", "새로 추가된 항. scale, 회전, 병진. s = 1이면 pose다")],
                ["S\\,x", t("new term: transform applied to a point x", "새로 추가된 항. 점 x에 적용한 변환")],
                ["S_1 S_2,\\ S^{-1}", t("new term: composition and inverse", "새로 추가된 항. 합성과 역원")],
            ]}/>
            <T
                en={<p>
                    Let <InlineMath math="x_i"/> be the matched points of keyframe <InlineMath math="k"/> in its camera frame, and{" "}
                    <InlineMath math="y_i"/> their partners near the candidate in the world frame. Three pairs that are not on a line
                    determine the transform. The least-squares solution has a closed form (Horn, 1987):
                </p>}
                ko={<p>
                    keyframe <InlineMath math="k"/>에서 짝지은 점의 카메라 좌표를 <InlineMath math="x_i"/>, 후보 근처에 있는 짝의 world 좌표를 <InlineMath math="y_i"/>라 하자. 한 직선 위에 있지 않은 세 쌍이면 변환이 정해진다. least-squares 해는 closed form으로
                    구한다(Horn, 1987).
                </p>}
            />
            <BlockMath math="\begin{gathered} \min_{s, R, t} \sum_i \lVert y_i - (s R x_i + t) \rVert^2: \qquad R = \arg\max_{R \in SO(3)} \operatorname{tr}\bigl(R^\top H\bigr), \quad H = \sum_i \tilde y_i \tilde x_i^\top, \\[4pt] s = \frac{\operatorname{tr}(R^\top H)}{\sum_i \lVert \tilde x_i \rVert^2}, \qquad t = \bar y - s R \bar x \end{gathered}"/>
            <Terms items={[
                ["x_i,\\ y_i", t("new term: point pair i, in the camera frame of k and in the world frame", "새로 추가된 항. i번째 점 쌍. 각각 k의 카메라 좌표와 world 좌표다")],
                ["\\bar x,\\ \\bar y", t("new term: means of the two sets", "새로 추가된 항. 두 집합의 평균")],
                ["\\tilde x_i,\\ \\tilde y_i", t("new term: points after subtraction of the mean", "새로 추가된 항. 평균을 뺀 점")],
                ["H", t("new term: 3 × 3 matrix whose singular value decomposition gives R", "새로 추가된 항. 3 × 3 행렬. singular value decomposition으로 R을 얻는다")],
                ["s,\\ R,\\ t", t("the transform sought. With a stereo camera s = 1", "구하는 변환. stereo 카메라에서는 s = 1로 둔다")],
            ]}/>
            <T
                en={<p>
                    <PageLink slug="icp"/> derives the rotation and <PageLink slug="trajectory_evaluation"/> the scale. RANSAC draws three
                    pairs, computes <InlineMath math="S"/> and counts the pairs that fit in both directions, the earlier point
                    in keyframe <InlineMath math="k"/> and the point of <InlineMath math="k"/> in the earlier keyframe. If at least
                    8 pairs agree, the pose is refined on the earlier points and the scale is computed again from the
                    inliers.
                </p>}
                ko={<p>
                    회전은 <PageLink slug="icp"/>에서, scale은 <PageLink slug="trajectory_evaluation"/>에서 유도한다. RANSAC은 세 쌍을 뽑아 <InlineMath math="S"/>를 구하고, 앞의 점을 keyframe <InlineMath math="k"/>에 투영했을 때와{" "}
                    <InlineMath math="k"/>의 점을 앞의 keyframe에 투영했을 때 모두 맞는 쌍을 센다. 8쌍 이상 맞으면 앞의 점으로 pose를 다듬고 inlier로 scale을 다시 구한다.
                </p>}
            />

            <h2>{t("Correcting the Essential Graph", "Essential graph의 보정")}</h2>
            <T
                en={<p>
                    The verified loop says where keyframe <InlineMath math="k"/> belongs. The difference to its present pose has to be
                    distributed over all keyframes between the two visits. Every keyframe becomes a node{" "}
                    <InlineMath math="S_i \in"/> Sim(3) with scale 1 at the start. The edges keep the relative poses of the present
                    map, except for the new one:
                </p>}
                ko={<p>
                    검증한 loop는 keyframe <InlineMath math="k"/>가 있어야 할 자리를 알려 준다. 지금 pose와의 차이를 두 방문 사이의 모든 keyframe에 나누어야 한다. keyframe마다 node <InlineMath math="S_i \in"/> Sim(3)을 두고 scale 1에서 시작한다. 새 edge를 뺀 나머지
                    edge는 지금 지도의 relative pose를 유지하려 한다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \min_{S_1, \dots, S_K} \sum_{(i,j) \in \mathcal E} \lVert e_{ij} \rVert^2, \qquad E_{ij} = Z_{ij}^{-1}\, S_i^{-1} S_j, \\[4pt] e_{ij} = \begin{bmatrix} t(E_{ij}) \\ \operatorname{Log} R(E_{ij}) \\ \ln s(E_{ij}) \end{bmatrix} \in \mathbb R^7, \qquad Z_{ij} = \begin{cases} \hat S_i^{-1}\,S_k^{*} & \text{new loop edge} \\ \hat S_i^{-1}\,\hat S_j & \text{otherwise} \end{cases} \end{gathered}"/>
            <Terms items={[
                ["S_i", t("new term: node of keyframe i. Keyframe 0 is fixed", "새로 추가된 항. keyframe i의 node. keyframe 0은 고정한다")],
                ["\\mathcal E", t("new term: edges of the essential graph with the new loop edge", "새로 추가된 항. 새 loop edge를 포함한 essential graph의 edge")],
                ["\\hat S_i,\\ S_k^{*}", <T en={<>new term: keyframe i before the correction. In the new loop edge, <InlineMath math="S_k^{*}"/> is the transform found for keyframe k</>} ko={<>새로 추가된 항. 보정하기 전의 keyframe i. 새 loop edge의 <InlineMath math="S_k^{*}"/>는 keyframe k에 대해 구한 변환이다</>}/>],
                ["Z_{ij},\\ E_{ij}", t("new term: relative transform that edge (i, j) asks for, and the deviation from it", "새로 추가된 항. edge (i, j)가 요구하는 relative transform과 거기서 벗어난 정도")],
                ["e_{ij}", <T en={<>new term: error vector from the translation, the rotation vector and the logarithm of the scale of <InlineMath math="E_{ij}"/></>} ko={<>새로 추가된 항. <InlineMath math="E_{ij}"/>의 병진, rotation vector, scale의 log로 만든 오차 벡터</>}/>],
            ]}/>
            <T
                en={<p>
                    This is the pose graph of <PageLink slug="spa"/> with one more coordinate per node. For a stereo camera the last
                    row is left out, and all scales stay 1. After the optimization every point moves with the first keyframe that
                    saw it:
                </p>}
                ko={<p>
                    node마다 좌표가 하나 늘어난 <PageLink slug="spa"/>의 pose graph다. stereo 카메라에서는 마지막 행을 빼고 모든 scale을 1로 둔다. 최적화한 뒤에는 점마다 그 점을 처음 본 keyframe을 따라 옮긴다.
                </p>}
            />
            <BlockMath math="X' = S_i\,\hat S_i^{-1} X, \qquad T_i' = (R(S_i),\ t(S_i))"/>
            <Terms items={[
                ["X,\\ X'", t("new term: point before and after the correction", "새로 추가된 항. 보정하기 전과 뒤의 점")],
                ["\\hat S_i,\\ S_i", t("its keyframe before and after the optimization", "그 점이 따르는 keyframe의 최적화 전과 뒤")],
                ["T_i'", t("new term: new pose of the keyframe, without the scale", "새로 추가된 항. scale을 뺀 keyframe의 새 pose")],
            ]}/>
            <T
                en={<p>
                    <strong>Theorem 1.</strong> The correction does not change the pixel of the point in keyframe{" "}
                    <InlineMath math="i"/>. The scale of the node can therefore be dropped after it has been applied to the points.
                </p>}
                ko={<p>
                    <strong>정리 1.</strong> 이 보정은 keyframe <InlineMath math="i"/>에서 점의 픽셀을 바꾸지 않는다. 따라서 node의 scale은 점에 적용한 다음 버려도 된다.
                </p>}
            />
            <Proof title={t("Proof of Theorem 1", "정리 1의 증명")}>
                <T
                    en={<p>Let <InlineMath math="x = \hat S_i^{-1} X"/> be the point in the camera frame before the correction, where{" "}
                        <InlineMath math="\hat S_i"/> has scale 1. With <InlineMath math="S_i = (s, R, t)"/> the new camera frame
                        contains it at</p>}
                    ko={<p>보정하기 전의 카메라 좌표를 <InlineMath math="x = \hat S_i^{-1} X"/>라 하자. <InlineMath math="\hat S_i"/>의 scale은 1이다. <InlineMath math="S_i = (s, R, t)"/>로 쓰면 새 카메라 좌표는 다음과
                        같다.</p>}
                />
                <BlockMath math="x' = R^\top (X' - t) = R^\top \bigl( s R x + t - t \bigr) = s\,x, \qquad \pi(x') = \pi(s\,x) = \pi(x)"/>
                <Terms items={[
                    ["x,\\ x'", t("new term: the point in the camera frame of keyframe i before and after the correction", "새로 추가된 항. 보정 전과 뒤에 keyframe i의 카메라 좌표로 나타낸 점")],
                    ["s,\\ R,\\ t", t("scale, rotation and translation of the optimized node", "최적화한 node의 scale, 회전, 병진")],
                    ["\\pi", t("new term: projection to the pixel, which divides by the depth", "새로 추가된 항. 픽셀로 옮기는 projection. 깊이로 나눈다")],
                ]}/>
                <T
                    en={<p>The factor <InlineMath math="s > 0"/> cancels in the division by the depth. A keyframe{" "}
                        <InlineMath math="j \ne i"/> also sees the point at its old pixel if{" "}
                        <InlineMath math="S_j \hat S_j^{-1} = S_i \hat S_i^{-1}"/>. This holds approximately for neighbors, because the
                        optimization changes their relative transform only a little.</p>}
                    ko={<p>깊이로 나눌 때 <InlineMath math="s > 0"/>가 사라진다. 다른 keyframe <InlineMath math="j \ne i"/>에서는 <InlineMath math="S_j \hat S_j^{-1} = S_i \hat S_i^{-1}"/>이면 픽셀이 그대로다. 최적화는 이웃 사이의 relative transform을
                        조금만 바꾸므로 이웃끼리는 이 식이 근사적으로 성립한다.</p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> Eight keyframes lie on a circle, each 1 m and 45° after the previous one, and every one of the
                        seven edges shrinks the map by 3 %. The last keyframe then has the scale{" "}
                        <InlineMath math="0.97^7 = 0.81"/>, and the RMS position error is 16.6 cm. The edge back to the start demands
                        the scale 1. Over the loop the logarithms of the scale have to add up to zero, and they add up to{" "}
                        <InlineMath math="7 \ln 0.97 = -0.213"/>. If only the scale mattered, each of the eight edges would take
                        the share <InlineMath math="0.213/8 = 0.027"/>, as <PageLink slug="spa"/> shows for equal weights. The
                        complete solution over Sim(3) leaves 0.024 for the loop edge, since the translations contribute as
                        well. The smallest scale is 0.976, and the position error is 2.5 cm.
                    </p>
                    <p>
                        With poses in place of similarity transforms, the same loop is closed as well, but the short steps keep their
                        length and the position error stays at 14.1 cm.
                    </p>
                    <p>
                        The correction uses only relative transforms with equal weights and ignores the pixels. The points seen in both
                        visits are therefore merged, and a bundle adjustment of all keyframes and points follows, as in
                        ORB-SLAM2. The merged points also connect the two parts of the covisibility graph, so the next keyframes
                        are tracked and adjusted against both.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예.</strong> keyframe 여덟 개가 원 위에 있다. 이웃한 keyframe은 1 m, 45°씩 떨어져 있고, 일곱 edge마다 지도가 3%씩 작아진다. 마지막 keyframe의 scale은 <InlineMath math="0.97^7 = 0.81"/>이고 위치 오차의 RMS는 16.6 cm다. 시작으로
                        돌아가는 edge는 scale 1을 요구한다. loop를 한 바퀴 돌면 scale의 log를 더한 값이 0이어야 하는데, 측정값의 합은 <InlineMath math="7 \ln 0.97 = -0.213"/>이다. scale만 생각하면 <PageLink slug="spa"/>에서 보인 대로 가중치가 같은 여덟
                        edge가 <InlineMath math="0.213/8 = 0.027"/>씩 나누어 갖는다. Sim(3) 전체에서 풀면 병진도 함께 맞추므로 loop edge의 몫은 0.024가 된다. 가장 작은 scale은 0.976이고 위치 오차는 2.5 cm다.
                    </p>
                    <p>
                        similarity transform 대신 pose를 쓰면 loop는 닫히지만 짧아진 스텝의 길이가 그대로 남아 위치 오차가 14.1 cm에 머문다.
                    </p>
                    <p>
                        이 보정은 가중치가 모두 같은 relative transform만 쓰고 픽셀은 쓰지 않는다. 그래서 두 번 지나는 동안 모두 본 점을 하나로 합치고, ORB-SLAM2처럼 모든 keyframe과 점을 bundle adjustment로 다듬는다. 합친 점은 covisibility graph의 두 부분도 이어
                        주므로, 다음 keyframe부터는 양쪽 모두를 기준으로 tracking하고 adjustment한다.
                    </p>
                </>}
            />

            <h2>{t("Measured Effect of a Loop Closure", "Loop closure의 효과")}</h2>
            <T
                en={<>
                    <p>
                        The drive is that of <PageLink slug="visual_odometry"/>: 13.2 m around a block, 54 frames with about 47 features,
                        a pixel noise of 1 px and 5 % of the features at a wrong pixel. The robot passes its start and
                        continues for 1.3 m. The table contains medians over the same 40 seeds. The aligned ATE is computed after the
                        best similarity transform, and the end error is the distance of the last position from the true one.
                        All values are in centimeters.
                    </p>
                    <table>
                        <thead><tr><th></th><th colSpan={3}>Stereo</th><th colSpan={3}>Monocular</th></tr>
                            <tr><th></th><th>ATE</th><th>aligned</th><th>end</th><th>ATE</th><th>aligned</th><th>end</th></tr></thead>
                        <tbody>
                            <tr><td>visual odometry</td><td>4.3</td><td>2.3</td><td>4.8</td><td>32.6</td><td>8.8</td><td>25.8</td></tr>
                            <tr><td>without loop closing</td><td>4.5</td><td>2.3</td><td>6.2</td><td>35.3</td><td>8.0</td><td>24.1</td></tr>
                            <tr><td>essential graph only</td><td>5.2</td><td>2.7</td><td>3.6</td><td>26.7</td><td>5.0</td><td>14.9</td></tr>
                            <tr><td>with full bundle adjustment</td><td>2.7</td><td>1.6</td><td>1.8</td><td>15.3</td><td>2.9</td><td>6.5</td></tr>
                        </tbody>
                    </table>
                    <ul>
                        <li><strong>Single camera.</strong> The loop back to the start changed the scale of the last keyframe by factors between
                            0.87 and 1.46. The correction makes the shape of the path almost three times as accurate. The
                            overall size remains wrong, since a loop only compares the map with itself.</li>
                        <li><strong>Stereo camera.</strong> The drift over one lap is as small as the error of the loop transform, which comes from
                            some ten points. The essential graph alone therefore makes the ATE worse. The full bundle
                            adjustment weighs all pixels and gives the best result.</li>
                        <li><strong>Lost tracking.</strong> In five of the 40 runs the single camera lost the map after 13 to 19 frames and
                            found it again 28 to 32 frames later, back at the start. Nothing was mapped in between, and the aligned
                            error of these runs is 10 to 100 cm. ORB-SLAM3 starts a new map in this case and merges it later.</li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        <PageLink slug="visual_odometry"/>와 같은 주행이다. 기둥 둘레 13.2 m에서 frame 54개를 찍고, frame마다 feature가 약 47개 있으며, 픽셀 noise는 1 px, 엉뚱한 픽셀에 있는 feature는 5%다. 로봇은 출발한 곳을 지나 1.3 m를 더 간다. 표는 같은 seed 40개의 중앙값이다. 정렬한 ATE는 가장 잘 맞는 similarity transform을 적용한 뒤의 값이고, 끝 오차는 마지막 위치와 실제 위치의 거리다. 단위는 모두 cm다.
                    </p>
                    <table>
                        <thead><tr><th></th><th colSpan={3}>Stereo</th><th colSpan={3}>Monocular</th></tr>
                            <tr><th></th><th>ATE</th><th>정렬</th><th>끝</th><th>ATE</th><th>정렬</th><th>끝</th></tr></thead>
                        <tbody>
                            <tr><td>visual odometry</td><td>4.3</td><td>2.3</td><td>4.8</td><td>32.6</td><td>8.8</td><td>25.8</td></tr>
                            <tr><td>loop closing 없음</td><td>4.5</td><td>2.3</td><td>6.2</td><td>35.3</td><td>8.0</td><td>24.1</td></tr>
                            <tr><td>essential graph만</td><td>5.2</td><td>2.7</td><td>3.6</td><td>26.7</td><td>5.0</td><td>14.9</td></tr>
                            <tr><td>full bundle adjustment까지</td><td>2.7</td><td>1.6</td><td>1.8</td><td>15.3</td><td>2.9</td><td>6.5</td></tr>
                        </tbody>
                    </table>
                    <ul>
                        <li><strong>카메라 한 대.</strong> 출발한 곳과 잇는 loop에서 마지막 keyframe의 scale이 0.87배에서 1.46배까지 바뀌었다. 보정하고 나면 경로의 모양이 세 배 가까이 정확해진다. 전체 크기는 여전히 틀리다. loop는 지도를 지도 자신과 비교할 뿐이기
                            때문이다.</li>
                        <li><strong>Stereo 카메라.</strong> 한 바퀴의 drift가 loop transform 자체의 오차만큼 작다. loop transform은 점 열 개 남짓으로 구한다. 그래서 essential graph만 보정하면 ATE가 오히려 커진다. 모든 픽셀을 함께 쓰는 full bundle adjustment까지 하면
                            가장 정확하다.</li>
                        <li><strong>Tracking의 실패.</strong> 40번 가운데 다섯 번은 카메라 한 대가 13–19 frame 뒤에 지도를 놓쳤고, 28–32 frame이 지나 출발한 곳에 돌아와서야 다시 찾았다. 그 사이는 지도에 들어가지 않았고, 이 실행들의 정렬한 오차는 10–100 cm다. ORB-SLAM3는 이럴 때 새 지도를 시작해 나중에 합친다.</li>
                    </ul>
                </>}
            />

            <h2>{t("Differences from the Published System", "발표된 시스템과의 차이")}</h2>
            <T
                en={<>
                    <p>The version on this page keeps the graph, the three tasks and the correction of a loop. It differs in the following points:</p>
                    <ul>
                        <li><strong>Images.</strong> There are none. The simulator supplies the pixels, random descriptors with 5 % flipped bits and the
                            column in the right image. The checks that need an image are missing: the scale of the image pyramid,
                            the viewing angle and the orientation of a feature.</li>
                        <li><strong>Vocabulary.</strong> It is trained on random descriptors, has 1000 words and gives every word the same weight.
                            ORB-SLAM uses a large vocabulary trained on images with tf-idf weights.</li>
                        <li><strong>Threads.</strong> The three tasks run one after another, so the result is reproducible.</li>
                        <li><strong>Start with one camera.</strong> Only the essential matrix is computed, not the homography that the paper
                            compares with it. The first distance comes from the wheel odometry.</li>
                        <li><strong>Tracking.</strong> RANSAC precedes the refinement, as described above. A lost camera is compared only with the last local
                            map and not with all keyframes.</li>
                        <li><strong>Culling.</strong> Points are tested by the number of keyframes only, not by how often tracking finds them.
                            Redundant keyframes are not removed.</li>
                        <li><strong>Loop detection.</strong> One candidate is sufficient. The paper asks for consistent candidates in three consecutive keyframes.
                            Its final step also minimizes the reprojection error in both images over Sim(3), while here the pose and the
                            scale are computed one after the other. The matches of a loop may deviate by twice the reprojection
                            threshold used elsewhere, because both copies of the points contain errors.</li>
                        <li><strong>Thresholds.</strong> With 47 features per frame, the numbers of shared points are 8 and 20 instead of 15 and 100.
                            Local bundle adjustment moves the latest keyframe and at most the eight that share the most points with it, while
                            the paper moves all connected keyframes.</li>
                    </ul>
                    <p>
                        The IMU and the atlas of several maps in ORB-SLAM3 are not implemented. All numbers on this page were measured with
                        this version. They say nothing about the accuracy of ORB-SLAM on real images, which the papers report
                        on public datasets.
                    </p>
                </>}
                ko={<>
                    <p>이 페이지의 구현은 graph, 세 작업, loop의 보정을 그대로 따른다. 다른 점은 다음과 같다.</p>
                    <ul>
                        <li><strong>영상.</strong> 영상이 없다. 픽셀, 비트의 5%가 뒤집힌 무작위 descriptor, 오른쪽 영상의 열을 시뮬레이터가 준다. 그래서 image pyramid의 scale, 보는 각도, feature의 방향처럼 영상이 있어야 하는 검사를 하지 않는다.</li>
                        <li><strong>Vocabulary.</strong> 무작위 descriptor로 학습하고, word가 1000개이며, 모든 word의 가중치가 같다. ORB-SLAM은 영상으로 학습한 큰 vocabulary와 tf-idf 가중치를 쓴다.</li>
                        <li><strong>Thread.</strong> 세 작업을 차례로 실행한다. 그래서 결과를 재현할 수 있다.</li>
                        <li><strong>카메라 한 대의 시작.</strong> essential matrix만 구하고, 논문에서 함께 비교하는 homography는 구하지 않는다. 첫 거리는 wheel odometry에서 얻는다.</li>
                        <li><strong>Tracking.</strong> 앞에서 설명한 대로 refinement 전에 RANSAC을 한다. tracking을 잃으면 마지막 local map하고만 비교하고, 모든 keyframe에서 찾는 relocalization은 하지 않는다.</li>
                        <li><strong>Culling.</strong> 점은 keyframe의 수로만 검사하고, tracking에서 얼마나 자주 찾았는지는 보지 않는다. 중복된 keyframe은 제거하지 않는다.</li>
                        <li><strong>Loop 검출.</strong> 후보 하나면 된다. 논문은 연속한 세 keyframe에서 일관된 후보가 나오기를 요구한다. 또 논문은 마지막에 두 영상의 reprojection error를 Sim(3)에서 함께 최소화하지만, 여기서는 pose와 scale을 차례로
                            구한다. 점의 두 사본에 모두 오차가 있으므로, loop의 match에는 다른 곳에서 쓰는 reprojection threshold의 두 배까지 허용한다.</li>
                        <li><strong>Threshold.</strong> feature가 frame마다 47개이므로 함께 보는 점의 수를 15와 100 대신 8과 20으로 낮추었다. local bundle adjustment에서 움직이는 keyframe은 최신 keyframe과, 그것과 점을 가장 많이 공유하는 여덟 개까지다. 논문은 이어진 keyframe을 모두 움직인다.</li>
                    </ul>
                    <p>
                        ORB-SLAM3의 IMU와 여러 지도를 관리하는 atlas는 구현하지 않았다. 이 페이지의 수치는 모두 이 구현으로 측정한 것이다. 실제 영상에서 ORB-SLAM이 얼마나 정확한지는 알려 주지 않으며, 그 결과는 논문이 공개 dataset으로 보고한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Tracking and local mapping.</strong> Their cost depends on the size of the local map and not on that of the
                        whole map. In a room that is visited repeatedly, both remain constant.</li>
                    <li><strong>Loop detection.</strong> The inverted index visits only keyframes that share a word with the new one.</li>
                    <li><strong>Loop correction.</strong> The essential graph has <InlineMath math="O(K)"/> edges for{" "}
                        <InlineMath math="K"/> keyframes and seven unknowns per node, so it is solved with sparse matrices. The
                        full bundle adjustment is the most expensive step. ORB-SLAM2 runs it in a separate thread and applies the
                        result later.</li>
                    <li><strong>Measured time.</strong> The C++ program needs 0.47 s for the 54 frames, including the simulation and the training of the
                        vocabulary, compared with 0.32 s for visual odometry (Apple M1 Max).</li>
                    <li><strong>Numerical issue.</strong> One keyframe has to stay fixed in every optimization, and the correction must not
                        move it before the optimization either. Otherwise the whole map shifts although its shape is correct.</li>
                    <li><strong>Failure cases.</strong> Two places that look alike can pass the test if their points have a similar arrangement. A map
                        without a loop drifts like visual odometry. Scenes with little texture or fast motion give too
                        few features, and tracking fails.</li>
                    <li><strong>Choice of the parameters.</strong> The covisibility threshold scales with the number of features. The search radius has
                        to exceed the error of the prediction in pixels. For the inliers of a loop, a high number is safer, since a
                        missed loop can be found in the next keyframe and a wrong one damages the map.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Tracking과 local mapping.</strong> 비용이 지도 전체가 아니라 local map의 크기에 달려 있다. 같은 방을 되풀이해 돌면 둘 다 일정하게 유지된다.</li>
                    <li><strong>Loop 검출.</strong> inverted index는 새 keyframe과 같은 word가 있는 keyframe만 살펴본다.</li>
                    <li><strong>Loop 보정.</strong> keyframe이 <InlineMath math="K"/>개면 essential graph의 edge는 <InlineMath math="O(K)"/>개이고 node마다 미지수가 7개이므로 sparse matrix로 푼다. 비용이 가장 큰 단계는 full bundle adjustment다. ORB-SLAM2는 이를 별도의
                        thread에서 실행하고 나중에 결과를 반영한다.</li>
                    <li><strong>측정한 시간.</strong> C++ 프로그램은 시뮬레이션과 vocabulary의 학습까지 포함해 frame 54개를 0.47 s에 처리한다. 같은 조건에서 visual odometry는 0.32 s다(Apple M1 Max).</li>
                    <li><strong>수치적인 주의점.</strong> 모든 최적화에서 keyframe 하나를 고정해야 하고, 보정의 초기값을 정할 때도 그 keyframe을 옮기면 안 된다. 옮기면 지도의 모양은 맞아도 전체가 밀린다.</li>
                    <li><strong>실패하는 경우.</strong> 비슷하게 생긴 두 장소에서 점의 배치까지 비슷하면 검사를 통과할 수 있다. loop가 없으면 visual odometry처럼 drift가 생긴다. 무늬가 적은 장면이나 빠른 움직임에서는 feature가 모자라 tracking에 실패한다.</li>
                    <li><strong>파라미터 정하기.</strong> covisibility의 threshold는 feature의 수에 비례해 정한다. 탐색 반경은 예측 오차를 픽셀로 나타낸 값보다 커야 한다. loop의 inlier 수는 크게 잡는 편이 안전하다. 놓친 loop는 다음 keyframe에서 다시 찾을 수
                        있지만 틀린 loop는 지도를 망가뜨리기 때문이다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state consists of the keyframes and points of <PageLink slug="visual_odometry"/>, the parent of every keyframe in the
                    spanning tree, the bag-of-words vectors with their inverted index, and the loops found so far. The covisibility graph is
                    not stored. Its weights are counted from the observations when they are needed.
                </p>}
                ko={<p>
                    상태는 <PageLink slug="visual_odometry"/>의 keyframe과 점, spanning tree에서 keyframe마다의 부모, bag-of-words 벡터와 inverted index, 지금까지 찾은 loop로 이루어진다. covisibility graph는 저장하지 않고, 필요할 때 관측에서 가중치를
                    센다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Track the frame against the local map. After a loop has been closed, this map contains keyframes of both visits.</li>
                    <li>Extend the map. The points are culled before the bundle adjustment, so wrong points do not influence it.</li>
                    <li>Look for a loop. Keyframes that already share points with <InlineMath math="k"/> are excluded, since they contain no
                        new information.</li>
                    <li>Verify the candidate. The transform is computed between two sets of points of the map, so it includes the scale. The
                        test in both images rejects a transform that shrinks all points to a small area.</li>
                    <li>Correct the map. The neighbors of <InlineMath math="k"/> start at their corrected poses. Every frame between two keyframes keeps
                        its pose relative to its keyframe, with the translation multiplied by the scale. The merged points then
                        serve the bundle adjustment as common observations of both visits.</li>
                </ol>}
                ko={<ol>
                    <li>frame을 local map으로 tracking한다. loop를 닫은 뒤에는 이 지도에 두 번의 방문에서 만든 keyframe이 모두 들어 있다.</li>
                    <li>지도를 넓힌다. bundle adjustment 전에 점을 culling하므로 틀린 점이 결과에 영향을 주지 않는다.</li>
                    <li>loop를 찾는다. 이미 <InlineMath math="k"/>와 점을 함께 보는 keyframe은 새 정보가 없으므로 제외한다.</li>
                    <li>후보를 확인한다. 지도의 두 점 집합 사이에서 변환을 구하므로 scale까지 알 수 있다. 두 영상에서 모두 검사하기 때문에 모든 점을 좁은 곳으로 모으는 변환은 통과하지 못한다.</li>
                    <li>지도를 보정한다. <InlineMath math="k"/>의 이웃은 보정한 pose에서 시작한다. keyframe 사이의 frame은 자기 keyframe을 기준으로 한 pose를 유지하고 병진에만 scale을 곱한다. 합친 점은 두 방문에서 함께 관측한 점이 되어 bundle adjustment에
                        쓰인다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The scene shows the true path, the estimated path with its keyframes, the map points and the essential graph. Loop closures are drawn as thick lines. Choose the single camera, align the path with the truth and
                    move the slider over the last ten frames: the path jumps into place when the loop is closed. Then switch loop
                    closing off to compare. In the chart, the error at the time of each frame keeps the drift that the final map
                    no longer contains.
                </p>}
                ko={<p>
                    장면에는 실제 경로, 추정한 경로와 keyframe, 지도 점, essential graph를 함께 그렸다. 굵은 선은 loop closure다. monocular를 고르고 실제 경로에 맞춘 다음 마지막 열 frame 사이에서 slider를 움직이면, loop를 닫는 순간
                    경로가 제자리로 옮겨 간다. loop closing을 끄고 비교해 본다. 그래프에서 frame이 들어온 때의 오차에는 최종 지도에서 사라진 drift가 남아 있다.
                </p>}
            />
            <VisualDemo algorithm="orb_slam"/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The module orb_slam contains the graph, the guided search and the loop closing. The handling of a frame and the map are
                    shared with <PageLink slug="visual_odometry"/>. The similarity transforms and their graph residual are in core,
                    and the vocabulary and the inverted index are those of <PageLink slug="appearance_based"/>.
                </p>}
                ko={<p>
                    orb_slam 모듈에는 graph, 예측을 이용한 탐색, loop closing이 들어 있다. frame의 처리와 지도는 <PageLink slug="visual_odometry"/>와 함께 쓴다. similarity transform과 graph의 residual은 core에 있고, vocabulary와 inverted index는{" "}
                    <PageLink slug="appearance_based"/>의 것을 쓴다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/visual_slam/orb_slam.py", pyImpl), file("python/slam/visual_slam/front_end.py", pyFront),
                    file("python/slam/visual_slam/feature_map.py", pyMap), file("python/slam/core/similarity.py", pySimilarity)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/visual_slam/orb_slam.hpp", cppHeader), file("cpp/src/visual_slam/orb_slam.cpp", cppImpl),
                    file("cpp/src/visual_slam/feature_map.cpp", cppMap), file("cpp/src/core/similarity.cpp", cppSimilarity)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    R. Mur-Artal, J. M. M. Montiel, J. D. Tardós,{" "}
                    <a href="https://doi.org/10.1109/TRO.2015.2463671" target="_blank" rel="noopener noreferrer"><em>ORB-SLAM: A
                    Versatile and Accurate Monocular SLAM System</em></a>, IEEE Transactions on Robotics 31(5):1147–1163, 2015 — {t("the system of this page", "이 페이지의 시스템")}.
                </li>
                <li>
                    R. Mur-Artal, J. D. Tardós,{" "}
                    <a href="https://doi.org/10.1109/TRO.2017.2705103" target="_blank" rel="noopener noreferrer"><em>ORB-SLAM2: An
                    Open-Source SLAM System for Monocular, Stereo, and RGB-D Cameras</em></a>, IEEE Transactions on Robotics
                    33(5):1255–1262, 2017 — {t("stereo cameras and full bundle adjustment after a loop", "stereo 카메라와, loop를 닫은 뒤의 full bundle adjustment")}.
                </li>
                <li>
                    C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel, J. D. Tardós,{" "}
                    <a href="https://doi.org/10.1109/TRO.2021.3075644" target="_blank" rel="noopener noreferrer"><em>ORB-SLAM3: An
                    Accurate Open-Source Library for Visual, Visual-Inertial, and Multimap SLAM</em></a>, IEEE Transactions on
                    Robotics 37(6):1874–1890, 2021 — {t("IMU and several maps", "IMU와 여러 지도")}.
                </li>
                <li>
                    G. Klein, D. Murray,{" "}
                    <a href="https://doi.org/10.1109/ISMAR.2007.4538852" target="_blank" rel="noopener noreferrer"><em>Parallel
                    Tracking and Mapping for Small AR Workspaces</em></a>, Proc. IEEE/ACM Int. Symp. on Mixed and Augmented
                    Reality (ISMAR), 2007 — {t("tracking and mapping in separate threads", "tracking과 mapping을 나눈 thread")}.
                </li>
                <li>
                    H. Strasdat, J. M. M. Montiel, A. J. Davison,{" "}
                    <a href="https://doi.org/10.15607/RSS.2010.VI.010" target="_blank" rel="noopener noreferrer"><em>Scale
                    Drift-Aware Large Scale Monocular SLAM</em></a>, Robotics: Science and Systems VI, 2010 — {t("pose graph over Sim(3)", "Sim(3) 위의 pose graph")}.
                </li>
                <li>
                    B. K. P. Horn,{" "}
                    <a href="https://doi.org/10.1364/JOSAA.4.000629" target="_blank" rel="noopener noreferrer"><em>Closed-Form
                    Solution of Absolute Orientation Using Unit Quaternions</em></a>, Journal of the Optical Society of America
                    A 4(4):629–642, 1987 — {t("alignment of two point sets", "두 점 집합의 정렬")}.
                </li>
                <li>
                    D. Gálvez-López, J. D. Tardós,{" "}
                    <a href="https://doi.org/10.1109/TRO.2012.2197158" target="_blank" rel="noopener noreferrer"><em>Bags of Binary
                    Words for Fast Place Recognition in Image Sequences</em></a>, IEEE Transactions on Robotics
                    28(5):1188–1197, 2012 — {t("the vocabulary of binary descriptors", "binary descriptor의 vocabulary")}.
                </li>
            </ol>
        </>
    )
}

export default OrbSlamPage
