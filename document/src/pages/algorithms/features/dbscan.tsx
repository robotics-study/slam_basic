import {T, useTr} from "../../../libs/i18n"
import {BlockMath, InlineMath} from "../../../components/math/Tex"
import Terms from "../../../components/math/Terms"
import Proof from "../../../components/math/Proof"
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
                en={<>
                    <p>
                        The landmark-based algorithms of the filter_based section (EKF-SLAM, FastSLAM) take{" "}
                        <InlineMath math="(id, bearing, range)"/> observations and treat the association as{" "}
                        <em>given</em>. This page shows one way to obtain those ids. Raw scan points are clustered by
                        density, and each cluster becomes a landmark candidate. Its id is the order in which it was
                        found, and its position is the mean of its points.
                    </p>
                    <p>
                        <strong>Given</strong> is a finite set of points in the plane. <strong>Sought</strong> is a
                        partition of a part of them into groups, one per object, with the remaining points declared
                        noise. The number of objects is not known, their outlines are arbitrary (a wall segment, an
                        L-shaped corner, a pole), and some points belong to nothing. Methods that assign every point
                        to the nearest of <InlineMath math="k"/> centers, such as k-means, need <InlineMath math="k"/>{" "}
                        in advance, produce convex groups and have no notion of noise. DBSCAN (Ester, Kriegel, Sander
                        &amp; Xu, KDD 1996) instead defines a cluster as a connected region of high point density.
                    </p>
                    <p>
                        The estimator on this page <strong>does not estimate motion</strong>. Scan points are moved to
                        the world frame with the declared start pose composed with the scenario's odometry. That
                        odometry is noiseless (<InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>), so ATE and RPE
                        are 0 by construction and say nothing about the method. The meaningful metric is{" "}
                        <InlineMath math="\text{landmark\_rmse}"/>, computed over the ids that exist in both the
                        estimate and the ground truth.
                    </p>
                </>}
                ko={<>
                    <p>
                        filter_based 섹션의 landmark 기반 알고리즘(EKF-SLAM, FastSLAM)은{" "}
                        <InlineMath math="(id, bearing, range)"/> 관측을 입력으로 받고 association은 <em>주어졌다</em>고 본다. 이 페이지에서는
                        그 id를 만드는 방법 하나를 다룬다. 스캔 점들을 밀도에 따라 cluster로 묶고, 각 cluster를 landmark 후보로 삼는다. id는 발견된 순서이고 위치는
                        속한 점들의 평균이다.
                    </p>
                    <p>
                        <strong>주어지는 것</strong>은 평면 위의 유한한 점 집합이다. <strong>구하는 것</strong>은 그중 일부를 물체마다 하나씩의 묶음으로 나누고
                        나머지를 noise로 분류하는 것이다. 물체가 몇 개인지 모르고, 윤곽도 일정하지 않으며(벽의 일부, ㄱ자 모서리, 기둥), 어느 물체에도 속하지 않는 점이 있다.
                        k-means처럼 모든 점을 <InlineMath math="k"/>개의 중심 중 가장 가까운 곳에 배정하는 방법은 <InlineMath math="k"/>를 미리
                        정해야 하고, 볼록한 묶음만 만들며, noise라는 개념이 없다. DBSCAN(Ester, Kriegel, Sander &amp; Xu, KDD 1996)은 이와 달리
                        점의 밀도가 높고 서로 이어진 영역을 cluster로 정의한다.
                    </p>
                    <p>
                        이 페이지의 추정기는 <strong>움직임을 추정하지 않는다</strong>. 스캔 점을 world로 옮길 때는 선언된 start pose에 시나리오의 odometry를
                        합성한 pose를 쓴다. odometry에 노이즈가 없으므로(<InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>) ATE와
                        RPE는 당연히 0이고, 방법의 성능을 말해 주지 않는다. 의미 있는 지표는 추정과 ground truth에 모두 있는 id로 계산한{" "}
                        <InlineMath math="\text{landmark\_rmse}"/>다.
                    </p>
                </>}
            />

            <h2>{t("A Density-Based Notion of Clusters", "밀도로 정의한 cluster")}</h2>
            <T
                en={<>
                    <p>
                        Two parameters fix what "dense" means: a radius <InlineMath math="\varepsilon"/> and a number
                        of points <InlineMath math="\text{min\_pts}"/>. The definitions below follow the paper. Let{" "}
                        <InlineMath math="D"/> be the set of points and <InlineMath math="\operatorname{dist}"/> the
                        Euclidean distance.
                    </p>
                </>}
                ko={<>
                    <p>
                        "조밀하다"의 뜻은 반지름 <InlineMath math="\varepsilon"/>과 점의 개수 <InlineMath math="\text{min\_pts}"/> 두
                        파라미터로 정한다. 아래 정의는 논문을 따른다. <InlineMath math="D"/>는 점의 집합이고{" "}
                        <InlineMath math="\operatorname{dist}"/>는 Euclidean distance다.
                    </p>
                </>}
            />
            <BlockMath math="N_\varepsilon(p) = \{q \in D : \operatorname{dist}(p, q) \le \varepsilon\}, \qquad p \text{ is core} \iff |N_\varepsilon(p)| \ge \text{min\_pts}"/>
            <Terms items={[
                ["D", t("the finite set of points to be clustered", "clustering할 점의 유한 집합")],
                ["N_\\varepsilon(p)", <T en={<>the ε-neighborhood of <InlineMath math="p"/>: a closed disk, so a point at distance exactly <InlineMath math="\varepsilon"/> is included, and <InlineMath math="p"/> itself is always included</>} ko={<><InlineMath math="p"/>의 ε-neighborhood. 닫힌 원이므로 거리가 꼭 <InlineMath math="\varepsilon"/>인 점도 들어가고, <InlineMath math="p"/> 자신은 항상 들어간다</>}/>],
                ["\\varepsilon", t("the radius within which points count as neighbors (m)", "이웃으로 칠 거리의 상한(m)")],
                ["\\text{min\\_pts}", <T en={<>the least number of points, counting <InlineMath math="p"/> itself, that makes <InlineMath math="p"/> a core point</>} ko={<><InlineMath math="p"/>가 core point가 되는 데 필요한 최소 점의 개수. <InlineMath math="p"/> 자신을 포함해 센다</>}/>],
            ]}/>
            <T
                en={<>
                    <ol>
                        <li>
                            <strong>Directly density-reachable.</strong> <InlineMath math="q"/> is directly
                            density-reachable from <InlineMath math="p"/> if <InlineMath math="p"/> is a core point
                            and <InlineMath math="q \in N_\varepsilon(p)"/>. The relation is not symmetric:{" "}
                            <InlineMath math="q"/> need not be a core point, and then <InlineMath math="p"/> is not
                            directly density-reachable from <InlineMath math="q"/>.
                        </li>
                        <li>
                            <strong>Density-reachable.</strong> <InlineMath math="q"/> is density-reachable from{" "}
                            <InlineMath math="p"/> if there is a chain{" "}
                            <InlineMath math="p = p_1, p_2, \dots, p_m = q"/> in which each{" "}
                            <InlineMath math="p_{i+1}"/> is directly density-reachable from <InlineMath math="p_i"/>.
                            All points of the chain except possibly the last are core points.
                        </li>
                        <li>
                            <strong>Density-connected.</strong> <InlineMath math="p"/> and <InlineMath math="q"/> are
                            density-connected if both are density-reachable from some point <InlineMath math="o"/>.
                            This relation is symmetric.
                        </li>
                        <li>
                            <strong>Cluster.</strong> A cluster <InlineMath math="C"/> is a nonempty subset of{" "}
                            <InlineMath math="D"/> that is <em>maximal</em> (if <InlineMath math="p \in C"/> and{" "}
                            <InlineMath math="q"/> is density-reachable from <InlineMath math="p"/>, then{" "}
                            <InlineMath math="q \in C"/>) and <em>connected</em> (any two points of{" "}
                            <InlineMath math="C"/> are density-connected).
                        </li>
                        <li>
                            <strong>Border point and noise.</strong> A border point belongs to a cluster without being
                            a core point. A point that belongs to no cluster is noise.
                        </li>
                    </ol>
                </>}
                ko={<>
                    <ol>
                        <li>
                            <strong>Directly density-reachable.</strong> <InlineMath math="p"/>가 core point이고{" "}
                            <InlineMath math="q \in N_\varepsilon(p)"/>이면 <InlineMath math="q"/>는{" "}
                            <InlineMath math="p"/>에서 directly density-reachable하다. 이 관계는 대칭이 아니다.{" "}
                            <InlineMath math="q"/>는 core point가 아닐 수 있고, 그때 <InlineMath math="p"/>는{" "}
                            <InlineMath math="q"/>에서 directly density-reachable하지 않다.
                        </li>
                        <li>
                            <strong>Density-reachable.</strong> <InlineMath math="p = p_1, p_2, \dots, p_m = q"/>인 점의
                            열에서 각 <InlineMath math="p_{i+1}"/>이 <InlineMath math="p_i"/>에서 directly
                            density-reachable하면 <InlineMath math="q"/>는 <InlineMath math="p"/>에서 density-reachable하다.
                            마지막 점을 빼면 열의 모든 점은 core point다.
                        </li>
                        <li>
                            <strong>Density-connected.</strong> <InlineMath math="p"/>와 <InlineMath math="q"/>가 모두 어떤
                            점 <InlineMath math="o"/>에서 density-reachable하면 둘은 density-connected하다. 이 관계는 대칭이다.
                        </li>
                        <li>
                            <strong>Cluster.</strong> cluster <InlineMath math="C"/>는 다음 두 조건을 만족하는, 비어 있지 않은{" "}
                            <InlineMath math="D"/>의 부분집합이다. <em>maximality</em>: <InlineMath math="p \in C"/>이고{" "}
                            <InlineMath math="q"/>가 <InlineMath math="p"/>에서 density-reachable하면{" "}
                            <InlineMath math="q \in C"/>다. <em>connectivity</em>: <InlineMath math="C"/>의 어느 두 점도
                            density-connected하다.
                        </li>
                        <li>
                            <strong>Border point와 noise.</strong> cluster에 속하지만 core point가 아닌 점이 border point다. 어느
                            cluster에도 속하지 않는 점은 noise다.
                        </li>
                    </ol>
                </>}
            />
            <T
                en={<>
                    <p>
                        These definitions say what a cluster is but not how to find one. Two lemmas connect them to an
                        algorithm: a cluster can be collected by starting at any one of its core points and following
                        density-reachability.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 정의는 cluster가 무엇인지는 말하지만 어떻게 찾는지는 말하지 않는다. 정의와 알고리즘을 잇는 것은 다음 두 보조정리다. cluster는 자기 core point
                        가운데 아무 점에서나 출발해 density-reachability를 따라가며 모을 수 있다.
                    </p>
                </>}
            />
            <Proof title={t("Lemma 1 (the points reachable from a core point form a cluster)", "보조정리 1 (core point에서 닿는 점들은 cluster를 이룬다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Let <InlineMath math="p"/> be a core point and{" "}
                            <InlineMath math="O"/> the set of points density-reachable from <InlineMath math="p"/>.
                            Then <InlineMath math="O"/> is a cluster.
                        </p>
                        <p>
                            <strong>Proof.</strong> <InlineMath math="O"/> is nonempty, since{" "}
                            <InlineMath math="p \in N_\varepsilon(p)"/>. <em>Maximal:</em> let{" "}
                            <InlineMath math="q \in O"/> and let <InlineMath math="r"/> be density-reachable from{" "}
                            <InlineMath math="q"/>. Joining the chain from <InlineMath math="p"/> to{" "}
                            <InlineMath math="q"/> with the chain from <InlineMath math="q"/> to{" "}
                            <InlineMath math="r"/> gives a chain from <InlineMath math="p"/> to{" "}
                            <InlineMath math="r"/>, so <InlineMath math="r \in O"/>. The joined chain is valid because{" "}
                            <InlineMath math="q"/>, as the start of the second chain, is a core point (when{" "}
                            <InlineMath math="r = q"/> there is nothing to show). <em>Connected:</em> any two points
                            of <InlineMath math="O"/> are both density-reachable from <InlineMath math="p"/>, so they
                            are density-connected with <InlineMath math="o = p"/>. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> <InlineMath math="p"/>가 core point이고 <InlineMath math="O"/>가{" "}
                            <InlineMath math="p"/>에서 density-reachable한 점들의 집합이면, <InlineMath math="O"/>는 cluster다.
                        </p>
                        <p>
                            <strong>증명.</strong> <InlineMath math="p \in N_\varepsilon(p)"/>이므로{" "}
                            <InlineMath math="O"/>는 비어 있지 않다. <em>maximality</em>: <InlineMath math="q \in O"/>이고{" "}
                            <InlineMath math="r"/>이 <InlineMath math="q"/>에서 density-reachable하다고 하자.{" "}
                            <InlineMath math="p"/>에서 <InlineMath math="q"/>로 가는 열과 <InlineMath math="q"/>에서{" "}
                            <InlineMath math="r"/>로 가는 열을 이으면 <InlineMath math="p"/>에서 <InlineMath math="r"/>로 가는 열이
                            되므로 <InlineMath math="r \in O"/>다. 둘째 열의 시작점인 <InlineMath math="q"/>는 core point이므로 이어 붙인
                            열도 정의를 만족한다(<InlineMath math="r = q"/>이면 보일 것이 없다). <em>connectivity</em>:{" "}
                            <InlineMath math="O"/>의 두 점은 모두 <InlineMath math="p"/>에서 density-reachable하므로{" "}
                            <InlineMath math="o = p"/>로 density-connected하다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Lemma 2 (any core point of a cluster recovers the whole cluster)", "보조정리 2 (cluster의 어떤 core point에서 출발해도 같은 cluster가 나온다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Let <InlineMath math="C"/> be a cluster and <InlineMath math="p"/>{" "}
                            any core point in <InlineMath math="C"/>. Then <InlineMath math="C"/> equals the set{" "}
                            <InlineMath math="O"/> of points density-reachable from <InlineMath math="p"/>.
                        </p>
                        <p>
                            <strong>Proof.</strong> <InlineMath math="O \subseteq C"/> is the maximality of{" "}
                            <InlineMath math="C"/>. For <InlineMath math="C \subseteq O"/> take{" "}
                            <InlineMath math="q \in C"/>. By connectivity there is a point <InlineMath math="o"/> from
                            which both <InlineMath math="p"/> and <InlineMath math="q"/> are density-reachable. It
                            remains to show that <InlineMath math="o"/> can be reached backwards from{" "}
                            <InlineMath math="p"/>. In the chain <InlineMath math="o = p_1, \dots, p_m = p"/> every
                            point is a core point: the ones before the last by definition of the chain, and the last
                            because <InlineMath math="p"/> is a core point by assumption. For two core points,{" "}
                            <InlineMath math="p_{i+1} \in N_\varepsilon(p_i)"/> implies{" "}
                            <InlineMath math="p_i \in N_\varepsilon(p_{i+1})"/> since the distance is symmetric, so
                            the reversed chain is also valid. Hence <InlineMath math="o"/> is density-reachable from{" "}
                            <InlineMath math="p"/>, <InlineMath math="q"/> is density-reachable from{" "}
                            <InlineMath math="o"/>, and by transitivity <InlineMath math="q \in O"/>.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> <InlineMath math="C"/>가 cluster이고 <InlineMath math="p"/>가{" "}
                            <InlineMath math="C"/> 안의 임의의 core point이면, <InlineMath math="C"/>는{" "}
                            <InlineMath math="p"/>에서 density-reachable한 점들의 집합 <InlineMath math="O"/>와 같다.
                        </p>
                        <p>
                            <strong>증명.</strong> <InlineMath math="O \subseteq C"/>는 <InlineMath math="C"/>의
                            maximality다. <InlineMath math="C \subseteq O"/>를 보이기 위해 <InlineMath math="q \in C"/>를 잡는다.
                            connectivity에 따라 <InlineMath math="p"/>와 <InlineMath math="q"/>가 모두 density-reachable한 점{" "}
                            <InlineMath math="o"/>가 있다. 이제 <InlineMath math="p"/>에서 거꾸로 <InlineMath math="o"/>에 닿을 수
                            있음을 보이면 된다. 열 <InlineMath math="o = p_1, \dots, p_m = p"/>의 모든 점은 core point다. 마지막을 뺀 점들은
                            열의 정의에서, 마지막 점은 <InlineMath math="p"/>가 core point라는 가정에서 나온다. 거리는 대칭이므로 두 core point
                            사이에서는 <InlineMath math="p_{i+1} \in N_\varepsilon(p_i)"/>이면{" "}
                            <InlineMath math="p_i \in N_\varepsilon(p_{i+1})"/>이다. 따라서 거꾸로 읽은 열도 정의를 만족한다.{" "}
                            <InlineMath math="o"/>는 <InlineMath math="p"/>에서, <InlineMath math="q"/>는{" "}
                            <InlineMath math="o"/>에서 density-reachable하므로 transitivity에 따라{" "}
                            <InlineMath math="q \in O"/>다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        Lemma 2 fails for a border point as the starting point, because nothing is density-reachable
                        from it. This is why the algorithm opens a cluster only at a core point. The lemmas also
                        settle what is unique. Between core points, "density-reachable" is reflexive, symmetric and
                        transitive, so it is an equivalence relation, and its classes are the core points of the
                        clusters. The set of core points, their grouping and the set of noise points are therefore
                        determined by the data alone. What is not determined is the owner of a border point that lies
                        within <InlineMath math="\varepsilon"/> of core points of two clusters. By the definitions it
                        belongs to both, and an algorithm that gives each point one label has to choose.
                    </p>
                </>}
                ko={<>
                    <p>
                        출발점이 border point이면 보조정리 2가 성립하지 않는다. border point에서는 어떤 점도 density-reachable하지 않기 때문이다. 알고리즘이
                        core point에서만 cluster를 시작하는 이유다. 무엇이 유일하게 정해지는지도 이 보조정리로 알 수 있다. core point 사이에서
                        density-reachable은 반사적, 대칭적, 추이적이므로 동치관계이고, 그 동치류가 각 cluster의 core point들이다. 따라서 core point의
                        집합과 그 묶음, noise의 집합은 데이터만으로 정해진다. 정해지지 않는 것은 두 cluster의 core point에서 모두{" "}
                        <InlineMath math="\varepsilon"/> 안에 있는 border point의 소속이다. 정의로는 양쪽에 다 속하지만, 점마다 label을 하나만 붙이는
                        알고리즘은 한쪽을 골라야 한다.
                    </p>
                </>}
            />
            <h3>{t("An Example by Hand", "손으로 따라가는 예제")}</h3>
            <T
                en={<>
                    <p>
                        Take eight points on a line at 0, 0.5, 1, 2, 3, 3.5, 4 and 6, with{" "}
                        <InlineMath math="\varepsilon = 1"/> and <InlineMath math="\text{min\_pts} = 4"/>. Counting
                        the neighbors within distance 1, including the point itself:
                    </p>
                </>}
                ko={<>
                    <p>
                        직선 위의 여덟 점 0, 0.5, 1, 2, 3, 3.5, 4, 6을 <InlineMath math="\varepsilon = 1"/>,{" "}
                        <InlineMath math="\text{min\_pts} = 4"/>로 묶는다. 자기 자신을 포함해 거리 1 안의 점을 센다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("point", "점")}</th>
                    <th><InlineMath math="N_\varepsilon"/></th>
                    <th>{t("size", "개수")}</th>
                    <th>{t("type", "종류")}</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>0</td>
                    <td>0, 0.5, 1</td>
                    <td>3</td>
                    <td>border</td>
                </tr>
                <tr>
                    <td>0.5</td>
                    <td>0, 0.5, 1</td>
                    <td>3</td>
                    <td>border</td>
                </tr>
                <tr>
                    <td>1</td>
                    <td>0, 0.5, 1, 2</td>
                    <td>4</td>
                    <td><strong>core</strong></td>
                </tr>
                <tr>
                    <td>2</td>
                    <td>1, 2, 3</td>
                    <td>3</td>
                    <td>border</td>
                </tr>
                <tr>
                    <td>3</td>
                    <td>2, 3, 3.5, 4</td>
                    <td>4</td>
                    <td><strong>core</strong></td>
                </tr>
                <tr>
                    <td>3.5</td>
                    <td>3, 3.5, 4</td>
                    <td>3</td>
                    <td>border</td>
                </tr>
                <tr>
                    <td>4</td>
                    <td>3, 3.5, 4</td>
                    <td>3</td>
                    <td>border</td>
                </tr>
                <tr>
                    <td>6</td>
                    <td>6</td>
                    <td>1</td>
                    <td>noise</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        There are two core points, 1 and 3. They are 2 apart, and the only point between them is not a
                        core point, so neither is density-reachable from the other. The clusters are {'{'}0, 0.5, 1,
                        2{'}'} and {'{'}2, 3, 3.5, 4{'}'}. The point 2 is a border point of both. The algorithm of the
                        paper visits the points in some order and gives it to the cluster found first: with ascending
                        order the clusters are {'{'}0, 0.5, 1, 2{'}'} and {'{'}3, 3.5, 4{'}'}, with means 0.875 and
                        3.5. With descending order they are {'{'}2, 3, 3.5, 4{'}'} and {'{'}0, 0.5, 1{'}'}, with means
                        3.125 and 0.5. One border point shifts both landmarks by 0.375 m if the unit is a meter.
                    </p>
                </>}
                ko={<>
                    <p>
                        core point는 1과 3 두 개다. 둘은 2만큼 떨어져 있고 사이에 있는 유일한 점은 core point가 아니므로, 서로 density-reachable하지
                        않다. cluster는 {'{'}0, 0.5, 1, 2{'}'}와 {'{'}2, 3, 3.5, 4{'}'}이고, 점 2는 양쪽 모두의 border point다. 논문의
                        알고리즘은 점을 어떤 순서로 방문하면서 이 점을 먼저 발견한 cluster에 준다. 오름차순이면 {'{'}0, 0.5, 1, 2{'}'}와 {'{'}3, 3.5,
                        4{'}'}이고 평균은 0.875와 3.5다. 내림차순이면 {'{'}2, 3, 3.5, 4{'}'}와 {'{'}0, 0.5, 1{'}'}이고 평균은 3.125와
                        0.5다. 단위가 미터라면 border point 하나 때문에 두 landmark가 모두 0.375 m씩 움직인다.
                    </p>
                </>}
            />
            <h3>{t("Difference from the Paper", "논문과 다른 점")}</h3>
            <T
                en={<>
                    <p>
                        This implementation differs from the paper in one respect. In the paper, a point labeled noise
                        can later be added to a cluster as a border point when a core point reaches it. Here{" "}
                        <em>a noise label is final</em>. In the example, ascending order visits 0 and 0.5 before the
                        core point 1 and labels them noise, so the clusters are {'{'}1, 2{'}'} and {'{'}3, 3.5,
                        4{'}'}. In descending order 4 and 3.5 are lost in the same way, and the clusters are {'{'}3,
                        2{'}'} and {'{'}1, 0.5, 0{'}'}. The core points and their grouping are the same in both
                        versions. Only border points visited early are left out, which matters little for a dense scan
                        and simplifies the code. Cluster ids follow the index of the first core point of each cluster,
                        not its position in space.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 구현은 논문과 한 가지가 다르다. 논문에서는 noise로 표시된 점도 나중에 core point에서 닿으면 border point로 cluster에 들어간다.
                        여기서는 <em>한번 noise로 표시하면 바꾸지 않는다</em>. 위 예제를 오름차순으로 돌리면 core point 1보다 먼저 방문한 0과 0.5가 noise로
                        표시되어 cluster가 {'{'}1, 2{'}'}와 {'{'}3, 3.5, 4{'}'}가 된다. 내림차순이면 같은 이유로 4와 3.5가 빠져 {'{'}3,
                        2{'}'}와 {'{'}1, 0.5, 0{'}'}이 된다. core point와 그 묶음은 두 방식에서 같다. 일찍 방문한 border point만 빠지는 것이며,
                        스캔이 조밀하면 영향이 작고 코드는 단순해진다. cluster id는 공간상의 위치가 아니라 각 cluster에서 처음 방문한 core point의 인덱스 순서를
                        따른다.
                    </p>
                </>}
            />

            <h2>{t("Choosing ε and min_pts", "ε과 min_pts 정하기")}</h2>
            <T
                en={<>
                    <p>
                        The core condition can be read in terms of distances instead of counts. Let the{" "}
                        <em>k-distance</em> of <InlineMath math="p"/> be the distance to its <InlineMath math="k"/>-th
                        nearest neighbor, not counting <InlineMath math="p"/>. Then{" "}
                        <InlineMath math="N_\varepsilon(p)"/> holds at least <InlineMath math="\text{min\_pts}"/>{" "}
                        points exactly when the <InlineMath math="(\text{min\_pts}-1)"/>-th neighbor is within{" "}
                        <InlineMath math="\varepsilon"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        core 조건은 개수 대신 거리로 읽을 수 있다. <InlineMath math="p"/>를 빼고 셌을 때 <InlineMath math="k"/>번째로 가까운 점까지의
                        거리를 <InlineMath math="p"/>의 <em>k-distance</em>라고 하자. <InlineMath math="N_\varepsilon(p)"/>에
                        점이 <InlineMath math="\text{min\_pts}"/>개 이상 있다는 것은 <InlineMath math="(\text{min\_pts}-1)"/>번째
                        이웃이 <InlineMath math="\varepsilon"/> 안에 있다는 것과 같다.
                    </p>
                </>}
            />
            <BlockMath math="|N_\varepsilon(p)| \ge \text{min\_pts} \iff d_k(p) \le \varepsilon, \qquad k = \text{min\_pts} - 1"/>
            <Terms items={[
                ["d_k(p)", <T en={<>new term: k-distance: distance from <InlineMath math="p"/> to its <InlineMath math="k"/>-th nearest other point</>} ko={<>새로 추가된 항. k-distance. <InlineMath math="p"/>에서 <InlineMath math="k"/>번째로 가까운 다른 점까지의 거리</>}/>],
                ["k", <T en={<>new term: <InlineMath math="\text{min\_pts}"/> minus one, because the neighborhood counts <InlineMath math="p"/> itself</>} ko={<>새로 추가된 항. <InlineMath math="\text{min\_pts}"/>에서 1을 뺀 값. neighborhood가 <InlineMath math="p"/> 자신을 세기 때문이다</>}/>],
                ["N_\\varepsilon(p),\\ \\varepsilon,\\ \\text{min\\_pts}", t("the closed neighborhood, its radius and the count that makes a core point", "닫힌 neighborhood, 그 반지름, core point가 되는 개수")],
            ]}/>
            <T
                en={<>
                    <p>
                        Ester et al. use this to choose <InlineMath math="\varepsilon"/>. Fix{" "}
                        <InlineMath math="\text{min\_pts}"/>, compute the k-distance of every point, sort the values
                        in descending order and plot them (the <em>sorted k-dist graph</em>). A horizontal line at
                        height <InlineMath math="\varepsilon"/> separates the points: those to the right, at or below
                        the line, are core points. Points in clusters have small, similar k-distances, while noise
                        points have large ones, so the curve falls steeply and then flattens. The first point of the
                        flat part gives <InlineMath math="\varepsilon"/>. For the example above with{" "}
                        <InlineMath math="k = 3"/> the sorted values are 3, 2, 2, 1.5, 1.5, 1.5, 1, 1, and the line at{" "}
                        <InlineMath math="\varepsilon = 1"/> leaves the two core points. Raising it to 1.5 would make
                        0.5, 2 and 3.5 core points as well and join everything except 6 into one cluster.
                    </p>
                    <p>
                        The parameter <InlineMath math="\text{min\_pts}"/> smooths the density estimate. With{" "}
                        <InlineMath math="\text{min\_pts} \le 2"/> every point that has a neighbor is a core point, no
                        border points exist, and clustering reduces to linking all points closer than{" "}
                        <InlineMath math="\varepsilon"/>. A thin row of stray points can then connect two objects. The
                        paper uses <InlineMath math="k = 4"/> for two-dimensional data, since larger values changed
                        the graph little and cost more.
                    </p>
                </>}
                ko={<>
                    <p>
                        Ester et al.은 이 관계로 <InlineMath math="\varepsilon"/>을 고른다.{" "}
                        <InlineMath math="\text{min\_pts}"/>를 정하고, 모든 점의 k-distance를 구해 내림차순으로 정렬한 다음 그래프로
                        그린다(<em>sorted k-dist graph</em>). 높이 <InlineMath math="\varepsilon"/>에 수평선을 그으면 점들이 나뉜다. 선
                        아래, 즉 오른쪽에 있는 점들이 core point다. cluster에 속한 점들의 k-distance는 작고 서로 비슷하며 noise의 값은 크다. 그래서 곡선은
                        급하게 내려가다가 평평해진다. 평평해지기 시작하는 점의 값을 <InlineMath math="\varepsilon"/>으로 쓴다. 위 예제에서{" "}
                        <InlineMath math="k = 3"/>이면 정렬한 값은 3, 2, 2, 1.5, 1.5, 1.5, 1, 1이고,{" "}
                        <InlineMath math="\varepsilon = 1"/>에 선을 그으면 core point 두 개가 남는다. 1.5로 올리면 0.5, 2, 3.5도 core
                        point가 되어 6을 뺀 모든 점이 cluster 하나로 이어진다.
                    </p>
                    <p>
                        <InlineMath math="\text{min\_pts}"/>는 밀도 추정을 매끄럽게 하는 역할을 한다.{" "}
                        <InlineMath math="\text{min\_pts} \le 2"/>이면 이웃이 하나라도 있는 점은 모두 core point이고 border point는 없다.
                        clustering은 <InlineMath math="\varepsilon"/>보다 가까운 점을 전부 잇는 것과 같아진다. 이때는 가늘게 늘어선 점 몇 개가 두 물체를
                        이어 버릴 수 있다. 논문은 2차원 데이터에 <InlineMath math="k = 4"/>를 쓴다. 더 큰 값은 그래프를 거의 바꾸지 않으면서 계산만 늘린다고 보았다.
                    </p>
                </>}
            />

            <h2>{t("Landmark Candidates from Scan Points", "스캔 점에서 landmark 후보 얻기")}</h2>
            <T
                en={<>
                    <p>
                        For a laser scan the point density is not arbitrary. It follows from the geometry of the
                        sensor. Consider a flat wall at perpendicular distance <InlineMath math="d"/> and a beam that
                        hits it at incidence angle <InlineMath math="\varphi"/>, measured from the wall normal. The
                        hit is at <InlineMath math="d\tan\varphi"/> along the wall, and the range is{" "}
                        <InlineMath math="r = d/\cos\varphi"/>. Differentiating with respect to the beam angle gives
                        the spacing of neighboring points:
                    </p>
                </>}
                ko={<>
                    <p>
                        레이저 스캔에서 점의 밀도는 임의로 정해지지 않고 센서의 기하에서 나온다. 수직 거리 <InlineMath math="d"/>에 평평한 벽이 있고, 빔이 벽의 법선에
                        대해 입사각 <InlineMath math="\varphi"/>로 맞는다고 하자. 맞은 점은 벽을 따라 <InlineMath math="d\tan\varphi"/>{" "}
                        위치에 있고 거리는 <InlineMath math="r = d/\cos\varphi"/>다. 이를 빔 각도로 미분하면 이웃한 점의 간격이 나온다.
                    </p>
                </>}
            />
            <BlockMath math="s = \frac{d}{\cos^2\varphi}\,\Delta\theta = \frac{r\,\Delta\theta}{\cos\varphi}"/>
            <Terms items={[
                ["s", t("new term: distance between neighboring points on the wall (m)", "새로 추가된 항. 벽 위에서 이웃한 점 사이의 거리(m)")],
                ["d,\\ r", t("new term: perpendicular distance to the wall and range of the beam (m)", "새로 추가된 항. 벽까지의 수직 거리와 빔의 거리(m)")],
                ["\\varphi", t("new term: incidence angle between the beam and the wall normal", "새로 추가된 항. 빔과 벽의 법선 사이의 입사각")],
                ["\\Delta\\theta", t("new term: angle between neighboring beams (rad)", "새로 추가된 항. 이웃한 빔 사이의 각도(rad)")],
            ]}/>
            <T
                en={<>
                    <p>
                        Density falls with range and with grazing incidence. This bounds the distance at which an
                        object can be detected. A point in the middle of a row with spacing <InlineMath math="s"/> has
                        neighbors at <InlineMath math="\pm s, \pm 2s"/>, so with{" "}
                        <InlineMath math="\text{min\_pts} = 4"/> it is a core point only if{" "}
                        <InlineMath math="2s \le \varepsilon"/>. For <InlineMath math="\Delta\theta = 1°"/> and{" "}
                        <InlineMath math="\varepsilon = 0.2"/> m this means <InlineMath math="r \le 5.7"/> m at normal
                        incidence and <InlineMath math="r \le 2.9"/> m at 60°. An object also has to be hit by at
                        least <InlineMath math="\text{min\_pts}"/> beams, so its angular width must exceed about{" "}
                        <InlineMath math="(\text{min\_pts} - 1)\Delta\theta"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        점의 밀도는 거리가 멀수록, 빔이 벽을 비스듬히 맞을수록 낮아진다. 이로부터 물체를 찾아낼 수 있는 거리의 한계가 나온다. 간격{" "}
                        <InlineMath math="s"/>로 늘어선 점들 가운데에 있는 점은 <InlineMath math="\pm s, \pm 2s"/>에 이웃이 있으므로,{" "}
                        <InlineMath math="\text{min\_pts} = 4"/>일 때 <InlineMath math="2s \le \varepsilon"/>이어야 core
                        point가 된다. <InlineMath math="\Delta\theta = 1°"/>, <InlineMath math="\varepsilon = 0.2"/> m이면
                        수직으로 맞을 때 <InlineMath math="r \le 5.7"/> m, 입사각 60°에서는 <InlineMath math="r \le 2.9"/> m다. 물체에
                        맞는 빔도 <InlineMath math="\text{min\_pts}"/>개 이상이어야 하므로, 물체가 차지하는 각도가 대략{" "}
                        <InlineMath math="(\text{min\_pts} - 1)\Delta\theta"/>보다 커야 한다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        The scenario is an open field with three blobs, each one cell in size, at (4.75, 1.25), (6.25,
                        1.75) and (4.75, 2.25). The ground-truth landmarks are listed by bearing from the start pose
                        (A at −7.1°, B at 0°, C at +7.1°). Beams are also ordered by angle, so clusters found in{" "}
                        <em>scan order</em> receive the same ids as the ground truth. The robot drives straight east
                        along <InlineMath math="y = 1.75"/> in steps of 0.25 m. At every step the hit points are
                        transformed to the world frame and appended to one growing list, and <em>all</em> accumulated
                        points are clustered again. A blob gets an id only once its points are dense enough. There is
                        no tracking between steps. If a cluster that starts at an earlier index appears later, the ids
                        after it shift.
                    </p>
                    <p>
                        With the default parameters all three blobs are dense enough at step 0. At a range of 4–5 m,
                        neighboring points are <InlineMath math="r\,\Delta\theta \approx 0.07"/> m to 0.09 m apart,
                        well within <InlineMath math="\varepsilon = 0.2"/>. The first scan has 21 hits, whose
                        3-distances lie between 0.13 and 0.28 m with a median of 0.14 m. With{" "}
                        <InlineMath math="\text{min\_pts} = 4"/> every <InlineMath math="\varepsilon"/> from 0.2 to
                        0.5 gives three clusters on this scan, 0.15 misses the farthest blob, and 0.55 merges A and C,
                        whose facing edges are 0.5 m apart. After 11 steps 373 points have accumulated, and the points
                        of the two blobs come within 0.49 m of each other. The working interval then ends between 0.45
                        and 0.5. At its lower end, 0.1 still separates the blobs but splits off two small clusters of
                        six points on their sides.
                    </p>
                </>}
                ko={<>
                    <p>
                        시나리오는 벽이 없는 공간에 셀 하나 크기의 blob 세 개가 (4.75, 1.25), (6.25, 1.75), (4.75, 2.25)에 놓인 것이다. ground
                        truth landmark는 start pose에서 본 bearing 순서로 적혀 있다(A −7.1°, B 0°, C +7.1°). 빔도 각도 순서이므로{" "}
                        <em>스캔 순서</em>대로 발견한 cluster의 id는 ground truth의 id와 같아진다. 로봇은 <InlineMath math="y = 1.75"/>를
                        따라 동쪽으로 0.25 m씩 직진한다. 스텝마다 빔이 맞은 점을 world로 옮겨 목록 하나에 계속 쌓고, <em>쌓인 점 전부</em>를 다시 clustering한다.
                        blob은 점이 충분히 조밀해진 뒤에야 id를 얻는다. 스텝 사이에 tracking은 하지 않는다. 그래서 더 앞선 인덱스에서 시작하는 cluster가 나중에 생기면 그
                        뒤의 id가 하나씩 밀린다.
                    </p>
                    <p>
                        기본 파라미터에서는 세 blob 모두 스텝 0부터 충분히 조밀하다. 4–5 m 거리에서 이웃한 점의 간격은{" "}
                        <InlineMath math="r\,\Delta\theta \approx 0.07"/>–0.09 m로{" "}
                        <InlineMath math="\varepsilon = 0.2"/>보다 훨씬 작다. 첫 스캔에는 맞은 점이 21개 있고, 3-distance는 0.13 m와 0.28
                        m 사이이며 중앙값은 0.14 m다. <InlineMath math="\text{min\_pts} = 4"/>일 때 이 스캔에서는{" "}
                        <InlineMath math="\varepsilon"/>이 0.2와 0.5 사이의 어떤 값이어도 cluster가 세 개다. 0.15이면 가장 먼 blob을 놓치고,
                        0.55이면 마주 보는 면이 0.5 m 떨어진 A와 C가 합쳐진다. 11 스텝이 지나면 점이 373개 쌓이고 두 blob의 점 사이가 가장 가까운 곳에서 0.49 m가
                        된다. 이때는 <InlineMath math="\varepsilon"/>의 상한이 0.45와 0.5 사이로 내려간다. 하한 쪽에서는 0.1이어도 blob이 구분되지만,
                        옆면에서 점 여섯 개짜리 작은 cluster 두 개가 떨어져 나온다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        The landmark is the centroid of the member points:
                    </p>
                </>}
                ko={<>
                    <p>
                        landmark의 위치는 속한 점들의 centroid다.
                    </p>
                </>}
            />
            <BlockMath math="c_k = \frac{1}{n_k}\sum_{j \in C_k} x_j, \qquad \operatorname{Cov}[c_k] = \frac{\sigma^2}{n_k} I \quad\text{(independent noise of variance } \sigma^2\text{)}"/>
            <Terms items={[
                ["c_k", <T en={<>new term: position of landmark <InlineMath math="k"/></>} ko={<>새로 추가된 항. landmark <InlineMath math="k"/>의 위치</>}/>],
                ["C_k,\\ n_k", <T en={<>new term: the member points of cluster <InlineMath math="k"/> and their number</>} ko={<>새로 추가된 항. cluster <InlineMath math="k"/>에 속한 점들과 그 개수</>}/>],
                ["x_j", t("a member point in world coordinates", "속한 점의 world 좌표")],
                ["\\sigma^2", t("new term: noise variance of one point, per coordinate", "새로 추가된 항. 점 하나의 좌표별 노이즈 분산")],
            ]}/>
            <T
                en={<>
                    <p>
                        The covariance formula describes only the random part of the error, which becomes negligible
                        after a few scans. The dominant part is systematic. A beam stops at the surface it hits, so
                        all points lie on the visible side and the centroid is not the center of the object. The final
                        cluster centers lie near the <em>faces</em> of the blobs: B is estimated at x = 5.9999, while
                        the cell <em>center</em> is at 6.25. This bias of about half a cell accounts for most of{" "}
                        <InlineMath math="\text{landmark\_rmse} = 0.2389"/>, and no amount of averaging removes it. It
                        also depends on the viewpoint. A blob seen from another side would have its centroid near
                        another face, which a landmark filter would have to absorb as if it were noise. Fitting a
                        shape, such as a circle for a pole or two lines for a corner, avoids the bias when the shape
                        is known.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 covariance 식은 오차의 무작위 성분만 나타내며, 이 성분은 스캔이 몇 번 쌓이면 무시할 만큼 작아진다. 큰 쪽은 체계적인 오차다. 빔은 맞은 표면에서
                        멈추므로 모든 점이 보이는 면 위에 있고, centroid는 물체의 중심이 아니다. 최종 중심점은 blob의 <em>표면</em> 근처에 놓인다. B의 추정값은 x =
                        5.9999이고 셀의 <em>중심</em>은 6.25다. 반 셀 정도인 이 bias가{" "}
                        <InlineMath math="\text{landmark\_rmse} = 0.2389"/>의 대부분을 차지하며, 평균을 아무리 많이 내도 없어지지 않는다. bias는
                        보는 위치에 따라서도 달라진다. 같은 blob을 다른 쪽에서 보면 centroid가 다른 면 근처로 옮겨 가고, landmark 필터는 이 차이를 노이즈처럼 떠안아야
                        한다. 모양을 안다면 기둥에는 원을, 모서리에는 두 직선을 맞추는 식으로 bias를 피할 수 있다.
                    </p>
                </>}
            />

            <h2>{t("Where One Density Is Not Enough", "밀도 하나로 부족한 경우")}</h2>
            <T
                en={<>
                    <p>
                        DBSCAN applies the same <InlineMath math="\varepsilon"/> and{" "}
                        <InlineMath math="\text{min\_pts}"/> everywhere, so it cannot separate clusters of very
                        different density. A small configuration shows that no choice works. Put two rows of points
                        with spacing 0.1 near each other, separated by a gap of 0.5, and a third row with spacing 1.0
                        far away. For <InlineMath math="\text{min\_pts} = 3"/> an interior point of the sparse row is
                        a core point only if <InlineMath math="\varepsilon \ge 1.0"/>. But for{" "}
                        <InlineMath math="\varepsilon \ge 0.5"/> the end points of the two dense rows are neighbors
                        and both are core points, so these rows merge. Every <InlineMath math="\varepsilon"/>{" "}
                        therefore either loses the sparse row or joins the dense ones.
                    </p>
                    <p>
                        Laser scans have exactly this structure, because the spacing grows as{" "}
                        <InlineMath math="r\Delta\theta/\cos\varphi"/>. Two table legs 0.3 m apart at close range need{" "}
                        <InlineMath math="\varepsilon < 0.3"/>. A wall at 10 m seen at 60° has points 0.35 m apart and
                        dissolves into noise with that value. Two remedies are common. One is to make the threshold
                        proportional to the expected spacing,{" "}
                        <InlineMath math="\varepsilon(r) \propto r\,\Delta\theta"/>, which removes the range
                        dependence but gives up the uniform definition on which the lemmas rest. The other is OPTICS
                        (Ankerst et al., 1999), which orders the points so that the clusters for all smaller values of{" "}
                        <InlineMath math="\varepsilon"/> can be read from one run.
                    </p>
                    <p>
                        On a single scan the points arrive sorted by angle, and there is a cheaper alternative: start
                        a new segment whenever the distance between consecutive points exceeds a threshold. It takes
                        linear time, but it depends on the ordering, so it does not apply to points accumulated over
                        several scans as on this page, and a thin object in front of a wall cuts the wall into two
                        segments.
                    </p>
                </>}
                ko={<>
                    <p>
                        DBSCAN은 모든 곳에 같은 <InlineMath math="\varepsilon"/>과 <InlineMath math="\text{min\_pts}"/>를 쓰므로
                        밀도가 크게 다른 cluster를 함께 구분하지 못한다. 어떤 값으로도 안 되는 간단한 예가 있다. 간격 0.1로 늘어선 점의 줄 두 개를 0.5만큼 띄워 놓고, 간격이
                        1.0인 셋째 줄을 멀리 둔다. <InlineMath math="\text{min\_pts} = 3"/>이면 성긴 줄 안쪽의 점은{" "}
                        <InlineMath math="\varepsilon \ge 1.0"/>이어야 core point가 된다. 그런데{" "}
                        <InlineMath math="\varepsilon \ge 0.5"/>이면 조밀한 두 줄의 마주 보는 끝점이 서로 이웃이고 둘 다 core point이므로 두 줄이
                        합쳐진다. 따라서 어떤 <InlineMath math="\varepsilon"/>을 써도 성긴 줄을 잃거나 조밀한 두 줄이 붙는다.
                    </p>
                    <p>
                        레이저 스캔이 바로 이런 구조다. 간격이 <InlineMath math="r\Delta\theta/\cos\varphi"/>로 커지기 때문이다. 가까이에 0.3 m
                        떨어져 있는 탁자 다리 두 개를 구분하려면 <InlineMath math="\varepsilon < 0.3"/>이어야 한다. 이 값으로는 10 m 거리에서 60°로
                        비스듬히 본 벽의 점들이 0.35 m 간격이어서 noise로 흩어진다. 흔히 쓰는 해결책은 두 가지다. 하나는 threshold를 예상 간격에 비례하도록{" "}
                        <InlineMath math="\varepsilon(r) \propto r\,\Delta\theta"/>로 두는 것이다. 거리의 영향은 없어지지만 보조정리의 바탕인
                        균일한 정의는 포기하게 된다. 다른 하나는 OPTICS(Ankerst et al., 1999)다. 점들을 특별한 순서로 정렬해, 더 작은 모든{" "}
                        <InlineMath math="\varepsilon"/>에 대한 cluster를 한 번의 실행으로 읽어 낼 수 있게 한다.
                    </p>
                    <p>
                        스캔 하나만 다룰 때는 점이 각도 순으로 들어오므로 더 싼 방법이 있다. 연속한 두 점 사이의 거리가 threshold를 넘을 때마다 새 segment를 시작하는
                        것이다. 선형 시간에 끝나지만 순서에 의존하므로, 이 페이지처럼 여러 스캔에서 쌓은 점에는 쓸 수 없다. 벽 앞에 가는 물체가 있으면 벽이 두 segment로 갈라지기도
                        한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <p>
                        Each point has its neighborhood computed exactly once, either when it is visited by the outer
                        loop or when a cluster reaches it, because it is labeled at that moment and never queried
                        again. DBSCAN therefore performs <InlineMath math="n"/> neighborhood queries, and everything
                        else is proportional to the total size of the neighborhoods.
                    </p>
                </>}
                ko={<>
                    <p>
                        각 점의 neighborhood는 꼭 한 번만 계산한다. 바깥 루프가 방문할 때이거나 cluster가 그 점에 닿을 때인데, 그 순간 label이 붙어 다시는 조회되지
                        않기 때문이다. 따라서 DBSCAN은 neighborhood 조회를 <InlineMath math="n"/>번 수행하고, 나머지 작업은 neighborhood 크기의
                        합에 비례한다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("neighborhood query", "neighborhood 조회")}</th>
                    <th>{t("total", "전체")}</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>{t("linear scan (this page)", "모든 점과 비교 (이 페이지)")}</td>
                    <td><InlineMath math="\Theta(n^2)"/></td>
                </tr>
                <tr>
                    <td>{t("spatial index, small neighborhoods", "공간 인덱스, neighborhood가 작을 때")}</td>
                    <td><T en={<><InlineMath math="O(n \log n)"/> on average</>} ko={<>평균 <InlineMath math="O(n \log n)"/></>}/></td>
                </tr>
                <tr>
                    <td>{t("spatial index, worst case", "공간 인덱스, 최악의 경우")}</td>
                    <td><InlineMath math="O(n^2)"/></td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The <InlineMath math="O(n \log n)"/> figure stated in the original paper assumes a tree index
                        and neighborhoods that are small compared with <InlineMath math="n"/>. It is not a worst-case
                        bound: if <InlineMath math="\varepsilon"/> exceeds the diameter of the data, every query
                        returns all <InlineMath math="n"/> points. Gan &amp; Tao (2015) point this out and argue that
                        in three or more dimensions the exact problem is unlikely to have an{" "}
                        <InlineMath math="O(n\log n)"/> algorithm, because one would also give a much faster solution
                        than is known for a long-studied problem of computational geometry. Schubert et al. (2017),
                        including authors of the original paper, answer that with an index and reasonable parameters
                        DBSCAN is fast in practice. In the plane a grid with cells of side{" "}
                        <InlineMath math="\varepsilon"/> is a simple index: all neighbors of a point lie in its own
                        cell or the eight around it.
                    </p>
                    <p>
                        The estimator here compares each point with all others and repeats the clustering at every
                        step. With <InlineMath math="m"/> hits per scan, step <InlineMath math="t"/> costs{" "}
                        <InlineMath math="(tm)^2"/>, and a run of <InlineMath math="T"/> steps costs{" "}
                        <InlineMath math="\Theta(T^3m^2)"/>. For the demo that is about 458,000 distance evaluations,
                        which is acceptable for 373 points but not for a long run. Memory is <InlineMath math="O(n)"/>{" "}
                        for the labels, plus the neighbor list, which may hold a point several times.
                    </p>
                </>}
                ko={<>
                    <p>
                        원 논문에 나오는 <InlineMath math="O(n \log n)"/>은 트리 인덱스가 있고 neighborhood가 <InlineMath math="n"/>에
                        비해 작다고 가정한 값이다. 최악의 경우에 대한 한계는 아니다. <InlineMath math="\varepsilon"/>이 데이터의 지름보다 크면 조회할 때마다{" "}
                        <InlineMath math="n"/>개 점이 모두 나온다. Gan &amp; Tao(2015)는 이 점을 지적하고, 3차원 이상에서 이 문제를 정확히 푸는{" "}
                        <InlineMath math="O(n\log n)"/> 알고리즘은 있을 가능성이 낮다고 보았다. 그런 알고리즘이 있다면 오래 연구된 계산기하 문제도 지금 알려진 것보다
                        훨씬 빨리 풀리기 때문이다. 원 논문의 저자들이 포함된 Schubert et al.(2017)은 인덱스와 적절한 파라미터를 쓰면 DBSCAN이 실제로는 빠르다고 답했다.
                        평면에서는 한 변이 <InlineMath math="\varepsilon"/>인 grid가 간단한 인덱스가 된다. 어떤 점의 이웃은 모두 그 점이 속한 셀과 그 둘레의
                        여덟 셀 안에 있다.
                    </p>
                    <p>
                        이 페이지의 추정기는 점마다 다른 모든 점과 비교하고, 스텝마다 clustering을 처음부터 다시 한다. 스캔마다 <InlineMath math="m"/>개가 맞으면
                        스텝 <InlineMath math="t"/>의 비용은 <InlineMath math="(tm)^2"/>이고, <InlineMath math="T"/> 스텝 전체로는{" "}
                        <InlineMath math="\Theta(T^3m^2)"/>이다. demo에서는 거리 계산이 약 458,000번이다. 점 373개에는 문제가 없지만 긴 실행에는 맞지
                        않는다. 메모리는 label에 <InlineMath math="O(n)"/>이 들고, 같은 점이 여러 번 들어갈 수 있는 이웃 목록이 더해진다.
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
                <li>
                    M. Ankerst, M. M. Breunig, H.-P. Kriegel, J. Sander,{" "}
                    <a href="https://doi.org/10.1145/304181.304187" target="_blank" rel="noopener noreferrer">
                        <em>OPTICS: Ordering Points To Identify the Clustering Structure</em>
                    </a>,
                    ACM SIGMOD Record 28(2):49–60, 1999 — an ordering of the points from which density-based clusters
                    for a range of ε can be extracted.
                </li>
                <li>
                    J. Gan, Y. Tao,{" "}
                    <a href="https://doi.org/10.1145/2723372.2737792" target="_blank" rel="noopener noreferrer">
                        <em>DBSCAN Revisited: Mis-Claim, Un-Fixability, and Approximation</em>
                    </a>,
                    Proc. ACM SIGMOD Int. Conf. on Management of Data, 519–530, 2015 — on the worst-case running time
                    of DBSCAN.
                </li>
                <li>
                    E. Schubert, J. Sander, M. Ester, H.-P. Kriegel, X. Xu,{" "}
                    <a href="https://doi.org/10.1145/3068335" target="_blank" rel="noopener noreferrer">
                        <em>DBSCAN Revisited, Revisited: Why and How You Should (Still) Use DBSCAN</em>
                    </a>,
                    ACM Transactions on Database Systems 42(3), article 19, 2017 — running time in practice and advice
                    on choosing the parameters.
                </li>
            </ol>
        </>
    )
}

export default DbscanPage
