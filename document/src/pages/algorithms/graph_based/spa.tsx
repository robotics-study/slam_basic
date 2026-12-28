import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import CanvasFigure from "../../../components/CanvasFigure";
import PageLink from "../../../components/PageLink";
import {SandboxScene} from "../../../components/panels/Sandbox";
import SparsityFigure from "../../../components/panels/graph/SparsityFigure";
import {inWorker} from "../../../libs/graphEngines";
import pySpa from "../../../../../python/slam/graph_based/spa.py?raw";
import pyGraph from "../../../../../python/slam/core/pose_graph.py?raw";
import pyFactors from "../../../../../python/slam/core/factors.py?raw";
import cppSpa from "../../../../../cpp/src/graph_based/spa.cpp?raw";
import cppGraph from "../../../../../cpp/src/core/pose_graph.cpp?raw";
import cppFactors from "../../../../../cpp/src/core/factors.cpp?raw";

const PSEUDOCODE = `function SPA(x_0, odometry u_1..u_T, loop closures (i, j, z)):
    for t = 1..T:                                     # 1
        x_t = x_{t-1} (+) u_t
        add edge (t-1, t, u_t, Omega_u)
        for each loop closure (i, t, z): add edge (i, t, z, Omega_l)
    lambda = lambda_0
    repeat:
        for each edge (i, j, z, Omega):               # 2
            e = z - h(x_i, x_j), wrap the angle
            A = de/dx_i,  B = de/dx_j
            H_ii += A' Omega A;   H_ij += A' Omega B;   H_jj += B' Omega B
            b_i  += A' Omega e;   b_j  += B' Omega e
        delete the rows and columns of x_0            # 3
        solve (H + lambda diag(H)) d = -b             # 4
        y = x + d, wrap the headings                  # 5
        if F(y) < F(x): x = y, lambda = lambda / 10
        else: lambda = 10 lambda
    until |d| < eps                                   # 6
    return x`

const runLive = inWorker("spa")

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const SpaPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A pose graph contains the poses of the whole trajectory as nodes and measured relative poses as
                    edges. Sparse Pose Adjustment (SPA, Konolige et al., 2010) computes the trajectory that fits all
                    edges best, by Levenberg-Marquardt on sparse normal equations. This page derives the error of an
                    edge and its Jacobians, the structure of the linear system and its null space, and the way in
                    which a loop closure distributes the accumulated error.
                </p>}
                ko={<p>
                    pose graph는 trajectory의 모든 pose를 노드로, 측정한 relative pose를 edge로 두는 그래프다. Sparse Pose Adjustment(SPA, Konolige et
                    al., 2010)는 모든 edge에 가장 잘 맞는 trajectory를 구한다. sparse한 normal equation을 만들어 Levenberg-Marquardt로 푼다. 이
                    페이지에서는 edge의 error와 Jacobian, 연립방정식의 구조와 null space를 유도하고, loop closure가 누적된 오차를 어떻게 나누는지 살펴본다.
                </p>}
            />

            <h2>{t("The Pose Graph", "Pose graph")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Given</strong> are the first pose, the odometry between consecutive steps, and loop
                        closures, which are relative poses between steps that are far apart in time but close in
                        space. Each measurement has independent Gaussian errors with a known covariance.{" "}
                        <strong>Sought</strong> is the trajectory with the largest posterior density. By the argument
                        on the page <PageLink slug="nonlinear_least_squares"/>, it minimizes the sum of squared
                        Mahalanobis errors:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주어진 것</strong>은 첫 pose, 연속한 스텝 사이의 odometry, 그리고 loop closure다. loop closure는 시간상 멀리 떨어져 있지만
                        같은 장소 근처에 있는 두 스텝 사이의 relative pose다. 각 측정의 오차는 서로 독립인 Gaussian이고 covariance를 안다.{" "}
                        <strong>구하는 것</strong>은 posterior 밀도가 가장 큰 trajectory다. <PageLink slug="nonlinear_least_squares"/>{" "}
                        페이지에서 유도했듯이, 이 trajectory는 제곱 Mahalanobis 오차의 합을 최소로 한다.
                    </p>
                </>}
            />
            <BlockMath math="x^* = \arg\min_x F(x), \qquad F(x) = \sum_{(i,j)\in E} e_{ij}^\top\,\Omega_{ij}\,e_{ij}, \qquad e_{ij} = z_{ij} - h(x_i, x_j)"/>
            <Terms items={[
                ["x_i", <T en={<>pose <InlineMath math="(t_i, \theta_i)"/> of step <InlineMath math="i"/>: position in the world frame, in m, and heading</>} ko={<>스텝 <InlineMath math="i"/>의 pose <InlineMath math="(t_i, \theta_i)"/>. world frame에서의 위치(m)와 heading이다</>}/>],
                ["E", t("set of edges, one per odometry measurement and per loop closure", "edge의 집합. odometry 측정과 loop closure마다 하나씩 있다")],
                ["z_{ij}", <T en={<>measured pose of node <InlineMath math="j"/> in the frame of node <InlineMath math="i"/></>} ko={<>노드 <InlineMath math="i"/>의 frame에서 측정한 노드 <InlineMath math="j"/>의 pose</>}/>],
                ["h", t("function that predicts this relative pose from the two nodes", "두 노드로부터 이 relative pose를 예측하는 함수")],
                ["e_{ij}", t("error of an edge. Its angle is wrapped", "edge의 error. 각도 성분은 wrap한다")],
                ["\\Omega_{ij}", t("information matrix of the measurement, the inverse of its covariance", "측정의 information matrix. covariance의 역행렬이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        A filter would marginalize every pose except the current one. A loop closure could then
                        correct the current pose, but not the poses of the past, and each nonlinear function would
                        have been linearized only once. Here all poses remain variables, and every iteration
                        linearizes all edges again.
                    </p>
                    <p>
                        The edges are inputs. Detecting that the robot has returned to a known place is a separate
                        problem, the task of the <em>front end</em>. In the experiments on this page the front end is
                        simulated. When the true position of the robot is within 0.75 m of a pose that is at least 20
                        steps older, the simulator reports the true relative pose to the nearest such pose, with
                        Gaussian noise of 0.05 m and 0.02 rad. The estimator never sees the true poses.
                    </p>
                </>}
                ko={<>
                    <p>
                        필터라면 현재 pose를 뺀 나머지를 모두 marginalize한다. 그러면 loop closure로 현재 pose는 바로잡을 수 있어도 과거의 pose는 바로잡지 못하고,
                        비선형 함수도 한 번만 선형화한다. 여기서는 모든 pose가 변수로 남아 있고, 반복할 때마다 모든 edge를 다시 선형화한다.
                    </p>
                    <p>
                        edge는 입력으로 주어진다. 로봇이 아는 장소로 돌아왔다는 사실을 알아내는 일은 <em>front end</em>가 맡는 별개의 문제다. 이 페이지의 실험에서는 front
                        end를 시뮬레이션한다. 로봇의 실제 위치에서 0.75 m 안에 20스텝 이상 지난 pose가 있으면, 시뮬레이터는 그중 가장 가까운 pose와의 실제 relative
                        pose에 표준편차 0.05 m, 0.02 rad의 Gaussian 노이즈를 더해 알려 준다. 추정기에는 실제 pose를 주지 않는다.
                    </p>
                </>}
            />

            <h2>{t("Error of an Edge and Its Jacobians", "Edge의 error와 Jacobian")}</h2>
            <T
                en={<p>
                    The position of node <InlineMath math="j"/> in the frame of node <InlineMath math="i"/> is the
                    difference of the two positions, rotated by <InlineMath math="-\theta_i"/>. Written out:
                </p>}
                ko={<p>
                    노드 <InlineMath math="i"/>의 frame에서 본 노드 <InlineMath math="j"/>의 위치는 두 위치의 차를{" "}
                    <InlineMath math="-\theta_i"/>만큼 회전한 것이다. 성분으로 쓰면 다음과 같다.
                </p>}
            />
            <BlockMath math="h(x_i, x_j) = \begin{bmatrix} R_i^\top (t_j - t_i) \\ \theta_j - \theta_i \end{bmatrix} = \begin{bmatrix} c\,dx + s\,dy \\ -s\,dx + c\,dy \\ \theta_j - \theta_i \end{bmatrix}"/>
            <Terms items={[
                ["R_i", <T en={<>rotation matrix of the heading <InlineMath math="\theta_i"/></>} ko={<>heading <InlineMath math="\theta_i"/>의 rotation matrix</>}/>],
                ["t_i,\\ t_j", t("positions of the two nodes in the world frame", "world frame에서 두 노드의 위치")],
                ["dx,\\ dy", <T en={<>components of <InlineMath math="t_j - t_i"/></>} ko={<><InlineMath math="t_j - t_i"/>의 성분</>}/>],
                ["c,\\ s", <T en={<><InlineMath math="\cos\theta_i"/> and <InlineMath math="\sin\theta_i"/></>} ko={<><InlineMath math="\cos\theta_i"/>와 <InlineMath math="\sin\theta_i"/></>}/>],
            ]}/>
            <T
                en={<p>
                    The derivatives with respect to the positions are <InlineMath math="\mp R_i^\top"/>. The
                    derivative of the first two components with respect to <InlineMath math="\theta_i"/> is{" "}
                    <InlineMath math="(-s\,dx + c\,dy,\ -c\,dx - s\,dy)"/>. The error contains{" "}
                    <InlineMath math="-h"/>, so all signs are reversed:
                </p>}
                ko={<p>
                    위치로 미분하면 <InlineMath math="\mp R_i^\top"/>이 나온다. 앞의 두 성분을 <InlineMath math="\theta_i"/>로 미분하면{" "}
                    <InlineMath math="(-s\,dx + c\,dy,\ -c\,dx - s\,dy)"/>다. error에는 <InlineMath math="-h"/>가 들어가므로 부호가 모두
                    반대가 된다.
                </p>}
            />
            <BlockMath math="A_{ij} = \frac{\partial e_{ij}}{\partial x_i} = \begin{bmatrix} c & s & s\,dx - c\,dy \\ -s & c & c\,dx + s\,dy \\ 0 & 0 & 1 \end{bmatrix}, \qquad B_{ij} = \frac{\partial e_{ij}}{\partial x_j} = \begin{bmatrix} -c & -s & 0 \\ s & -c & 0 \\ 0 & 0 & -1 \end{bmatrix}"/>
            <Terms items={[
                ["A_{ij},\\ B_{ij}", t("new term: Jacobians of the error with respect to the first and the second node", "새로 추가된 항. error를 첫째 노드와 둘째 노드로 미분한 Jacobian")],
                ["dx,\\ dy", t("difference of the two positions in the world frame, in m", "world frame에서 두 위치의 차. 단위는 m다")],
                ["c,\\ s", t("cosine and sine of the heading of the first node", "첫째 노드 heading의 cos과 sin")],
            ]}/>
            <T
                en={<>
                    <p>
                        The third column of <InlineMath math="A_{ij}"/> grows with the distance between the nodes. An
                        error in the heading of an early pose therefore moves all later poses, and the correction of
                        headings is what makes the problem nonlinear.
                    </p>
                    <p>
                        The step is added in the world frame, <InlineMath math="t \leftarrow t + \Delta t"/> and{" "}
                        <InlineMath math="\theta \leftarrow \operatorname{wrap}(\theta + \Delta\theta)"/>. The page{" "}
                        <PageLink slug="nonlinear_least_squares"/> discusses other choices. The error is
                        expressed in the frame of node <InlineMath math="i"/>, as the odometry is, so its information
                        matrix is constant and does not have to be rotated during the iteration.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="A_{ij}"/>의 셋째 열은 두 노드의 거리에 비례해 커진다. 그래서 앞쪽 pose의 heading 오차는 그 뒤의 모든 pose를 옮겨 놓는다. 이
                        문제가 비선형인 것도 heading 때문이다.
                    </p>
                    <p>
                        스텝은 world frame에서 더한다. <InlineMath math="t \leftarrow t + \Delta t"/>,{" "}
                        <InlineMath math="\theta \leftarrow \operatorname{wrap}(\theta + \Delta\theta)"/>이다. 다른 방법은{" "}
                        <PageLink slug="nonlinear_least_squares"/> 페이지에서 다룬다. error는 odometry와 마찬가지로 노드{" "}
                        <InlineMath math="i"/>의 frame에서 나타낸 값이다. 따라서 information matrix가 상수이고, 반복하는 동안 회전할 필요가 없다.
                    </p>
                </>}
            />

            <h2>{t("The Sparse Normal Equations", "Sparse normal equation")}</h2>
            <T
                en={<p>
                    Gauss-Newton solves <InlineMath math="H\Delta = -b"/> in every iteration. Each edge adds four
                    blocks to <InlineMath math="H"/> and two to <InlineMath math="b"/>:
                </p>}
                ko={<p>
                    Gauss-Newton은 반복할 때마다 <InlineMath math="H\Delta = -b"/>를 푼다. edge 하나는 <InlineMath math="H"/>에 블록 네 개를,{" "}
                    <InlineMath math="b"/>에 블록 두 개를 더한다.
                </p>}
            />
            <BlockMath math="\begin{aligned} H_{ii} &\mathrel{+}= A^\top\Omega A, & H_{ij} &\mathrel{+}= A^\top\Omega B, & b_i &\mathrel{+}= A^\top\Omega\,e, \\ H_{ji} &\mathrel{+}= B^\top\Omega A, & H_{jj} &\mathrel{+}= B^\top\Omega B, & b_j &\mathrel{+}= B^\top\Omega\,e \end{aligned}"/>
            <Terms items={[
                ["H_{ij}", <T en={<>new term: <InlineMath math="3\times3"/> block of <InlineMath math="H"/> in the rows of node <InlineMath math="i"/> and the columns of node <InlineMath math="j"/></>} ko={<>새로 추가된 항. <InlineMath math="H"/>에서 노드 <InlineMath math="i"/>의 행과 노드 <InlineMath math="j"/>의 열에 있는 <InlineMath math="3\times3"/> 블록</>}/>],
                ["b_i", <T en={<>new term: part of the right-hand side that belongs to node <InlineMath math="i"/></>} ko={<>새로 추가된 항. 우변에서 노드 <InlineMath math="i"/>에 해당하는 부분</>}/>],
                ["A,\\ B,\\ \\Omega,\\ e", <T en={<>Jacobians, information matrix and error of the edge <InlineMath math="(i, j)"/> at the current estimate</>} ko={<>현재 추정에서 계산한 edge <InlineMath math="(i, j)"/>의 Jacobian, information matrix, error</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        A block <InlineMath math="H_{ij}"/> with <InlineMath math="i \ne j"/> is nonzero only if an
                        edge joins the two nodes. A trajectory of <InlineMath math="n"/> poses with{" "}
                        <InlineMath math="l"/> loop closures has <InlineMath math="n"/> diagonal blocks and at most{" "}
                        <InlineMath math="n - 1 + l"/> pairs of off-diagonal blocks. Their number is linear in the
                        length of the trajectory, not quadratic. SPA stores only these blocks and solves the system by
                        a sparse Cholesky factorization <InlineMath math="H = LL^\top"/>.
                    </p>
                    <p>
                        The factor <InlineMath math="L"/> can have nonzero blocks where <InlineMath math="H"/> has
                        none. They are called <strong>fill-in</strong>. Eliminating a node links all its remaining
                        neighbors to each other. In a chain, a node has only one remaining neighbor, and no fill-in
                        occurs. A loop closure <InlineMath math="(i, j)"/> keeps node <InlineMath math="j"/> as a
                        second neighbor while the nodes between <InlineMath math="i"/> and{" "}
                        <InlineMath math="j"/> are eliminated, and row <InlineMath math="j"/> fills up.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="i \ne j"/>인 블록 <InlineMath math="H_{ij}"/>는 두 노드를 잇는 edge가 있을 때만 0이 아니다. pose가{" "}
                        <InlineMath math="n"/>개, loop closure가 <InlineMath math="l"/>개인 trajectory에는 diagonal 블록{" "}
                        <InlineMath math="n"/>개와 많아야 <InlineMath math="n - 1 + l"/>쌍의 off-diagonal 블록이 있다. 블록의 수는 trajectory 길이의
                        제곱이 아니라 길이에 비례한다. SPA는 이 블록만 저장하고, sparse Cholesky 분해 <InlineMath math="H = LL^\top"/>로 연립방정식을 푼다.
                    </p>
                    <p>
                        <InlineMath math="H"/>에서 0인 블록이 <InlineMath math="L"/>에서는 0이 아닐 수 있다. 이런 블록을 <strong>fill-in</strong>이라고
                        한다. 노드 하나를 소거하면 남아 있는 이웃들이 모두 서로 연결된다. 한 줄로 이어진 그래프에서는 남은 이웃이 하나뿐이어서 fill-in이 생기지 않는다. loop
                        closure <InlineMath math="(i, j)"/>가 있으면 <InlineMath math="i"/>와 <InlineMath math="j"/> 사이의 노드를 소거하는 동안{" "}
                        <InlineMath math="j"/>가 두 번째 이웃으로 남아 있으므로 <InlineMath math="j"/>행이 채워진다.
                    </p>
                </>}
            />
            <CanvasFigure label={t("H and its Cholesky factor for 12 poses and the loop closures (2, 9) and (4, 12)", "pose 12개와 loop closure (2, 9), (4, 12)에서 H와 Cholesky factor")}>
                <SparsityFigure/>
            </CanvasFigure>

            <h2>{t("Gauge Freedom", "Gauge freedom")}</h2>
            <T
                en={<p>
                    All edges measure relative poses. Moving and rotating the whole trajectory leaves every error
                    unchanged, so the edges cannot determine where the graph lies. This is the{" "}
                    <strong>gauge freedom</strong>, and it makes <InlineMath math="H"/> singular.
                </p>}
                ko={<p>
                    모든 edge는 relative pose를 측정한다. trajectory 전체를 옮기고 회전해도 error는 하나도 바뀌지 않으므로, edge만으로는 그래프가 어디에 놓이는지 정할 수 없다.
                    이를 <strong>gauge freedom</strong>이라고 하며, 이 때문에 <InlineMath math="H"/>는 singular다.
                </p>}
            />
            <Proof title={t("Proposition (the null space of H has dimension 3)", "명제 (H의 null space는 3차원이다)")}>
                <T
                    en={<p>
                        <strong>Claim.</strong> If the graph is connected and all{" "}
                        <InlineMath math="\Omega_{ij}"/> are positive definite, the null space of{" "}
                        <InlineMath math="H"/> has dimension 3 at every state <InlineMath math="x"/>, not only at the
                        solution. It is spanned by the columns of
                    </p>}
                    ko={<p>
                        <strong>주장.</strong> 그래프가 연결되어 있고 모든 <InlineMath math="\Omega_{ij}"/>가 positive definite이면, 해가 아닌 곳을 포함한
                        모든 상태 <InlineMath math="x"/>에서 <InlineMath math="H"/>의 null space는 3차원이다. 다음 행렬의 열들이 그 기저다.
                    </p>}
                />
                <BlockMath math="N = \begin{bmatrix} N_0 \\ \vdots \\ N_{n-1} \end{bmatrix}, \qquad N_i = \begin{bmatrix} 1 & 0 & -y_i \\ 0 & 1 & x_i \\ 0 & 0 & 1 \end{bmatrix}"/>
                <Terms items={[
                    ["N_i", <T en={<>change of pose <InlineMath math="i"/> under a translation along each axis (columns 1 and 2) and a small rotation about the origin (column 3)</>} ko={<>각 축 방향의 평행 이동(1열, 2열)과 원점을 중심으로 한 작은 회전(3열)에 대한 pose <InlineMath math="i"/>의 변화</>}/>],
                    ["x_i,\\ y_i", <T en={<>position of node <InlineMath math="i"/></>} ko={<>노드 <InlineMath math="i"/>의 위치</>}/>],
                    ["n", t("number of poses", "pose의 수")],
                ]}/>
                <T
                    en={<p>
                        <strong>Proof.</strong> Since every <InlineMath math="\Omega_{ij}"/> is positive definite,{" "}
                        <InlineMath math="v^\top H v = \sum \lVert A_{ij}v_i + B_{ij}v_j\rVert^2_{\Omega_{ij}}"/> is
                        zero exactly if <InlineMath math="A_{ij}v_i + B_{ij}v_j = 0"/> for every edge. The columns of{" "}
                        <InlineMath math="N"/> satisfy this. For the first two, the position blocks cancel. For the
                        third, the first component is
                    </p>}
                    ko={<p>
                        <strong>증명.</strong> 모든 <InlineMath math="\Omega_{ij}"/>가 positive definite이므로{" "}
                        <InlineMath math="v^\top H v = \sum \lVert A_{ij}v_i + B_{ij}v_j\rVert^2_{\Omega_{ij}}"/>는 모든 edge에서{" "}
                        <InlineMath math="A_{ij}v_i + B_{ij}v_j = 0"/>일 때만 0이다. <InlineMath math="N"/>의 열은 이 조건을 만족한다. 1열과 2열에서는
                        위치에 해당하는 블록이 서로 상쇄된다. 3열에서 첫 성분은 다음과 같다.
                    </p>}
                />
                <BlockMath math="\underbrace{-c\,y_i + s\,x_i + s\,dx - c\,dy}_{A_{ij}N_i} + \underbrace{c\,y_j - s\,x_j}_{B_{ij}N_j} = c\,(y_j - y_i - dy) - s\,(x_j - x_i - dx) = 0"/>
                <Terms items={[
                    ["dx,\\ dy", <T en={<><InlineMath math="x_j - x_i"/> and <InlineMath math="y_j - y_i"/></>} ko={<><InlineMath math="x_j - x_i"/>와 <InlineMath math="y_j - y_i"/></>}/>],
                    ["c,\\ s", <T en={<>cosine and sine of <InlineMath math="\theta_i"/></>} ko={<><InlineMath math="\theta_i"/>의 cos과 sin</>}/>],
                ]}/>
                <T
                    en={<p>
                        The second component vanishes in the same way, and the third is <InlineMath math="1 - 1"/>. The
                        null space therefore has at least dimension 3. For the converse, let{" "}
                        <InlineMath math="Hv = 0"/>. The matrix <InlineMath math="B_{ij}"/> is invertible, so{" "}
                        <InlineMath math="v_j = -B_{ij}^{-1}A_{ij}v_i"/> along every edge, and{" "}
                        <InlineMath math="A_{ij}"/> is invertible as well. In a connected graph,{" "}
                        <InlineMath math="v_0"/> then determines all other blocks, and the null space has at most
                        dimension 3. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        둘째 성분도 같은 방법으로 0이 되고, 셋째 성분은 <InlineMath math="1 - 1"/>이다. 따라서 null space는 적어도 3차원이다. 역으로{" "}
                        <InlineMath math="Hv = 0"/>이라고 하자. <InlineMath math="B_{ij}"/>는 invertible이므로 모든 edge에서{" "}
                        <InlineMath math="v_j = -B_{ij}^{-1}A_{ij}v_i"/>이고, <InlineMath math="A_{ij}"/>도 invertible이다. 그래프가 연결되어 있으면{" "}
                        <InlineMath math="v_0"/>이 나머지 블록을 모두 결정하므로 null space는 많아야 3차원이다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    SPA holds the first pose fixed by deleting its rows and columns. By the proposition, a null vector
                    with <InlineMath math="v_0 = 0"/> is zero, so the reduced matrix is positive definite. The choice
                    of the fixed pose does not change the cost or the shape of the trajectory, only its placement.
                    Damping alone does not have the same effect. <InlineMath math="H + \lambda D"/> can be factorized,
                    but the placement is then decided by the initial guess, and <InlineMath math="H^{-1}"/>, the
                    covariance, does not exist. Another remedy, a prior on one pose, is used on the page{" "}
                    <PageLink slug="graphslam"/>.
                </p>}
                ko={<p>
                    SPA는 첫 pose를 고정하고 그 행과 열을 지운다. 명제에 따라 <InlineMath math="v_0 = 0"/>인 null vector는 0뿐이므로 남은 행렬은 positive
                    definite다. 어느 pose를 고정하든 cost와 trajectory의 모양은 같고 놓이는 자리만 달라진다. damping만으로는 같은 효과를 얻지 못한다.{" "}
                    <InlineMath math="H + \lambda D"/>는 분해할 수 있지만 놓이는 자리는 initial guess가 정하고, covariance인{" "}
                    <InlineMath math="H^{-1}"/>은 존재하지 않는다. pose 하나에 prior를 두는 방법도 있으며, <PageLink slug="graphslam"/> 페이지에서 쓴다.
                </p>}
            />

            <h2>{t("Pose Graphs Solved by Hand", "손으로 푸는 pose graph")}</h2>
            <T
                en={<p>
                    <strong>On a line.</strong> Three poses <InlineMath math="x_0 = 0"/> (fixed),{" "}
                    <InlineMath math="x_1"/>, <InlineMath math="x_2"/>. Odometry says <InlineMath math="z_{01} = 1"/>{" "}
                    and <InlineMath math="z_{12} = 1"/>, and a loop closure says <InlineMath math="z_{02} = 2.3"/>. All
                    have <InlineMath math="\Omega = 1"/>. The initial guess from odometry is{" "}
                    <InlineMath math="x_1 = 1"/>, <InlineMath math="x_2 = 2"/>, so the errors are{" "}
                    <InlineMath math="e = (0, 0, 0.3)"/> and the cost is 0.09. With respect to{" "}
                    <InlineMath math="(x_1, x_2)"/>, the rows of the Jacobian are <InlineMath math="(-1, 0)"/>,{" "}
                    <InlineMath math="(1, -1)"/> and <InlineMath math="(0, -1)"/>, which gives
                </p>}
                ko={<p>
                    <strong>직선 위에서.</strong> pose는 <InlineMath math="x_0 = 0"/>(고정), <InlineMath math="x_1"/>,{" "}
                    <InlineMath math="x_2"/> 세 개다. odometry에서 <InlineMath math="z_{01} = 1"/>, <InlineMath math="z_{12} = 1"/>을, loop
                    closure에서 <InlineMath math="z_{02} = 2.3"/>을 얻었다. <InlineMath math="\Omega"/>는 모두 1이다. odometry로 만든 initial
                    guess는 <InlineMath math="x_1 = 1"/>, <InlineMath math="x_2 = 2"/>이므로 error는{" "}
                    <InlineMath math="e = (0, 0, 0.3)"/>, cost는 0.09다. <InlineMath math="(x_1, x_2)"/>에 대한 Jacobian의 행은{" "}
                    <InlineMath math="(-1, 0)"/>, <InlineMath math="(1, -1)"/>, <InlineMath math="(0, -1)"/>이고, 여기서 다음을 얻는다.
                </p>}
            />
            <BlockMath math="\begin{gathered} H = \begin{bmatrix} 2 & -1 \\ -1 & 2 \end{bmatrix}, \qquad b = \begin{bmatrix} 0 \\ -0.3 \end{bmatrix}, \\[6pt] \Delta = -H^{-1}b = \frac13\begin{bmatrix} 2 & 1 \\ 1 & 2 \end{bmatrix}\begin{bmatrix} 0 \\ 0.3 \end{bmatrix} = \begin{bmatrix} 0.1 \\ 0.2 \end{bmatrix} \end{gathered}"/>
            <Terms items={[
                ["H,\\ b", <T en={<><InlineMath math="J^\top J"/> and <InlineMath math="J^\top e"/>, summed over the three edges</>} ko={<>세 edge에 대해 더한 <InlineMath math="J^\top J"/>와 <InlineMath math="J^\top e"/></>}/>],
                ["\\Delta", <T en={<>correction of <InlineMath math="x_1"/> and <InlineMath math="x_2"/></>} ko={<><InlineMath math="x_1"/>과 <InlineMath math="x_2"/>의 보정량</>}/>],
                ["H^{-1}", <T en={<>also the covariance of the estimate, with the variance <InlineMath math="2/3"/> for each pose</>} ko={<>추정의 covariance이기도 하다. 두 pose의 분산은 각각 <InlineMath math="2/3"/>다</>}/>],
            ]}/>
            <T
                en={<p>
                    The solution is <InlineMath math="x_1 = 1.1"/>, <InlineMath math="x_2 = 2.2"/>. The errors are now{" "}
                    <InlineMath math="-0.1"/>, <InlineMath math="-0.1"/> and <InlineMath math="0.1"/>, and the cost is
                    0.03. The error function is linear here, so one iteration is exact. If the loop closure has four
                    times the information, <InlineMath math="\Omega_{02} = 4"/>, the solution is{" "}
                    <InlineMath math="x_1 = 1.133"/>, <InlineMath math="x_2 = 2.267"/>. Both cases follow from a general
                    formula:
                </p>}
                ko={<p>
                    해는 <InlineMath math="x_1 = 1.1"/>, <InlineMath math="x_2 = 2.2"/>다. error는 <InlineMath math="-0.1"/>,{" "}
                    <InlineMath math="-0.1"/>, <InlineMath math="0.1"/>이 되고 cost는 0.03이다. 이 예에서는 error가 선형이므로 한 번의 반복으로 정확한 해를
                    얻는다. loop closure의 information이 네 배여서 <InlineMath math="\Omega_{02} = 4"/>이면 해는{" "}
                    <InlineMath math="x_1 = 1.133"/>, <InlineMath math="x_2 = 2.267"/>이다. 두 경우 모두 다음 일반식에서 나온다.
                </p>}
            />
            <Proof title={t("Proposition (a loop closure distributes the error in proportion to the variances)", "명제 (loop closure는 오차를 분산에 비례해 나눈다)")}>
                <T
                    en={<p>
                        <strong>Claim.</strong> Let the poses lie on a line. The odometry edges{" "}
                        <InlineMath math="k = 1, \dots, m"/> have the variances <InlineMath math="\sigma_k^2"/>, and one
                        loop closure joins the ends with the variance <InlineMath math="s^2"/>. If the loop closure
                        differs from the summed odometry by <InlineMath math="d"/>, the minimum changes edge{" "}
                        <InlineMath math="k"/> by <InlineMath math="u_k"/>, with
                    </p>}
                    ko={<p>
                        <strong>주장.</strong> pose들이 직선 위에 있고, odometry edge <InlineMath math="k = 1, \dots, m"/>의 분산은{" "}
                        <InlineMath math="\sigma_k^2"/>이며, 분산이 <InlineMath math="s^2"/>인 loop closure 하나가 양 끝을 잇는다고 하자. loop closure와
                        odometry의 합이 <InlineMath math="d"/>만큼 다르면, 최솟값에서 edge <InlineMath math="k"/>가 바뀌는 양{" "}
                        <InlineMath math="u_k"/>와 cost는 다음과 같다.
                    </p>}
                />
                <BlockMath math="u_k = \frac{\sigma_k^2}{S}\,d, \qquad F_{\min} = \frac{d^2}{S}, \qquad S = \sum_{k=1}^{m}\sigma_k^2 + s^2"/>
                <Terms items={[
                    ["u_k", t("change of odometry edge k at the minimum", "최솟값에서 odometry edge k가 바뀐 양")],
                    ["d", t("loop closure minus the sum of the odometry", "loop closure에서 odometry의 합을 뺀 값")],
                    ["\\sigma_k^2,\\ s^2", t("variances of the odometry edges and of the loop closure", "odometry edge와 loop closure의 분산")],
                    ["S", t("variance of the whole cycle", "고리 전체의 분산")],
                ]}/>
                <T
                    en={<p>
                        <strong>Proof.</strong> Let <InlineMath math="v"/> be the remaining error of the loop closure.
                        The changes must add up to <InlineMath math="\sum_k u_k + v = d"/>. By the Cauchy-Schwarz
                        inequality,
                    </p>}
                    ko={<p>
                        <strong>증명.</strong> loop closure에 남는 error를 <InlineMath math="v"/>라고 하면{" "}
                        <InlineMath math="\sum_k u_k + v = d"/>여야 한다. Cauchy-Schwarz 부등식에 따라 다음이 성립한다.
                    </p>}
                />
                <BlockMath math="d^2 = \Bigl(\sum_k \frac{u_k}{\sigma_k}\,\sigma_k + \frac{v}{s}\,s\Bigr)^{2} \le \Bigl(\sum_k \frac{u_k^2}{\sigma_k^2} + \frac{v^2}{s^2}\Bigr)\,S = F\,S"/>
                <Terms items={[
                    ["F", t("cost of the changes, the sum of the squared errors divided by their variances", "변화의 cost. 제곱 error를 분산으로 나눈 값의 합이다")],
                    ["v", t("remaining error of the loop closure", "loop closure에 남은 error")],
                    ["d,\\ S", t("discrepancy and variance of the cycle", "고리의 불일치와 분산")],
                ]}/>
                <T
                    en={<p>
                        Equality holds exactly if <InlineMath math="u_k/\sigma_k^2"/> and{" "}
                        <InlineMath math="v/s^2"/> have the same value, which must be <InlineMath math="d/S"/>.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        모든 <InlineMath math="u_k/\sigma_k^2"/>와 <InlineMath math="v/s^2"/>이 같을 때만 등호가 성립하고, 그 값은{" "}
                        <InlineMath math="d/S"/>여야 한다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        With equal variances, <InlineMath math="u_k = 0.3/3 = 0.1"/>. With{" "}
                        <InlineMath math="s^2 = 1/4"/>, <InlineMath math="u_k = 0.3/2.25 = 0.133"/>, and the loop closure
                        keeps an error of <InlineMath math="0.25\cdot0.3/2.25 = 0.033"/>. Over a long trajectory{" "}
                        <InlineMath math="S"/> is large, and each edge changes only a little.
                    </p>
                    <p>
                        <strong>In the plane.</strong> Four poses are the corners of a unit square, driven
                        counterclockwise. Each of the three odometry edges measures{" "}
                        <InlineMath math="(1, 0, 100°)"/> although the true turn is 90°, and a loop closure from the
                        last pose to the first measures <InlineMath math="(1, 0, 90°)"/> correctly. All edges have{" "}
                        <InlineMath math="\Omega = \mathrm{diag}(100, 100, 400)"/>. Composing the odometry gives{" "}
                        <InlineMath math="x_3 = (-0.113,\ 0.643,\ 300°)"/>. The odometry edges have no error there.
                        The loop closure has
                    </p>
                </>}
                ko={<>
                    <p>
                        분산이 모두 같으면 <InlineMath math="u_k = 0.3/3 = 0.1"/>이다. <InlineMath math="s^2 = 1/4"/>이면{" "}
                        <InlineMath math="u_k = 0.3/2.25 = 0.133"/>이고, loop closure에는{" "}
                        <InlineMath math="0.25\cdot0.3/2.25 = 0.033"/>의 error가 남는다. trajectory가 길면 <InlineMath math="S"/>가 커져서 edge마다
                        조금씩만 바뀐다.
                    </p>
                    <p>
                        <strong>평면에서.</strong> 네 pose는 단위 정사각형의 꼭짓점이고 반시계 방향으로 돈다. 실제 회전은 90°인데 odometry edge 세 개는 모두{" "}
                        <InlineMath math="(1, 0, 100°)"/>로 측정했다. 마지막 pose에서 첫 pose로 가는 loop closure는{" "}
                        <InlineMath math="(1, 0, 90°)"/>로 정확하다. 모든 edge에서 <InlineMath math="\Omega = \mathrm{diag}(100, 100, 400)"/>이다.
                        odometry를 이어 붙이면 <InlineMath math="x_3 = (-0.113,\ 0.643,\ 300°)"/>이다. 이때 odometry edge의 error는 0이고, loop
                        closure의 error와 Jacobian은 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} e_{30} = \begin{bmatrix} 1 \\ 0 \\ 90° \end{bmatrix} - \begin{bmatrix} 0.613 \\ -0.223 \\ 60° \end{bmatrix} = \begin{bmatrix} 0.387 \\ 0.223 \\ 0.524\ \mathrm{rad} \end{bmatrix}, \\[6pt] A_{30} = \begin{bmatrix} 0.5 & -0.866 & 0.223 \\ 0.866 & 0.5 & 0.613 \\ 0 & 0 & 1 \end{bmatrix}, \qquad b_3 = A_{30}^\top\,\Omega\,e_{30} = \begin{bmatrix} 38.7 \\ -22.3 \\ 231.8 \end{bmatrix} \end{gathered}"/>
            <Terms items={[
                ["e_{30}", t("measured minus predicted pose of node 0 in the frame of node 3", "노드 3의 frame에서 본 노드 0의 pose. 측정값에서 예측값을 뺀 것이다")],
                ["A_{30}", t("Jacobian of this error with respect to node 3, the first node of the edge", "edge의 첫째 노드인 노드 3으로 이 error를 미분한 Jacobian")],
                ["b_3", t("the only nonzero block of the right-hand side", "우변에서 유일하게 0이 아닌 블록")],
                ["\\Omega", t("information matrix of the loop closure", "loop closure의 information matrix")],
            ]}/>
            <T
                en={<p>
                    The cost is <InlineMath math="100\,(0.387^2 + 0.223^2) + 400\cdot0.524^2 = 129.6"/>. Node 0 is
                    fixed, so its block does not appear. The Gauss-Newton iteration then proceeds as follows. Each row
                    gives the state before its correction is applied:
                </p>}
                ko={<p>
                    cost는 <InlineMath math="100\,(0.387^2 + 0.223^2) + 400\cdot0.524^2 = 129.6"/>이다. 노드 0은 고정되어 있으므로 그 블록은 나오지
                    않는다. 이후 Gauss-Newton의 반복은 다음 표와 같다. 각 행은 그 행의 보정량을 적용하기 전의 상태다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("iteration", "반복")}</th>
                    <th>cost</th>
                    <th>{t("headings", "heading")}</th>
                    <th>{t("largest correction", "가장 큰 보정량")}</th>
                    <th>{t("largest position error (m)", "가장 큰 위치 오차(m)")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>0</td><td>129.596</td><td>100.0°, 200.0°, 300.0°</td><td>0.397</td><td>0.375</td></tr>
                    <tr><td>1</td><td>29.620</td><td>92.7°, 184.9°, 277.3°</td><td>0.0987</td><td>0.222</td></tr>
                    <tr><td>2</td><td>27.759</td><td>92.5°, 184.7°, 277.2°</td><td>0.00034</td><td>0.108</td></tr>
                    <tr><td>3</td><td>27.759</td><td>92.5°, 184.7°, 277.2°</td><td>0.000007</td><td>0.108</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    The measured turns add up to <InlineMath math="3\cdot100° + 90° = 390°"/>. The excess of 30° is
                    distributed almost evenly over the four edges, about 7.5° each, as the proposition predicts for equal
                    variances. The cost does not reach zero, because the edges contradict each other, and a position
                    error of 0.108 m remains. The optimizer cannot know that the loop closure was right and the odometry
                    wrong, except through the information matrices.
                </p>}
                ko={<p>
                    측정한 회전의 합은 <InlineMath math="3\cdot100° + 90° = 390°"/>다. 남는 30°는 네 edge에 거의 고르게 약 7.5°씩 나뉜다. 분산이 같을 때
                    명제가 예측하는 값이다. edge끼리 모순되므로 cost는 0이 되지 않고, 위치 오차도 0.108 m 남는다. loop closure가 맞고 odometry가 틀렸다는 사실을 최적화는
                    information matrix를 통해서만 알 수 있다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Cost per iteration.</strong> Linearization takes constant time per edge. For a chain of{" "}
                        <InlineMath math="n"/> poses the factorization is <InlineMath math="O(n)"/>. If the nodes are
                        eliminated in the order of the trajectory and at most <InlineMath math="k"/> loop closures
                        span any given node, each column of <InlineMath math="L"/> has at most{" "}
                        <InlineMath math="k + 1"/> blocks below the diagonal, and the factorization takes{" "}
                        <InlineMath math="O(n(k+1)^2)"/>. Other elimination orders can reduce the fill-in
                        (<PageLink slug="variable_ordering"/>). A dense
                        factorization would need <InlineMath math="(3n)^3/3"/> operations, which is{" "}
                        <InlineMath math="9\cdot10^9"/> for 1000 poses.</li>
                    <li><strong>Initial guess.</strong> The cost has local minima because of the headings. Dead reckoning
                        is usually good enough. In 40 runs on loop01_ring with the standard deviations of the demo,
                        Gauss-Newton and Levenberg-Marquardt reached the same minimum every time. When the noise of
                        the odometry heading was raised from 0.035 to 0.3 rad per step, the two methods ended at
                        different costs in 3 of 40 runs, and in one of them Levenberg-Marquardt stopped at a cost of
                        635, where about 6 is expected.</li>
                    <li><strong>Cost at the minimum.</strong> There are 3 equations per edge and 3 unknowns per free
                        pose. A graph with <InlineMath math="l"/> loop closures has{" "}
                        <InlineMath math="3l"/> more equations than unknowns, and if the covariances are correct, the
                        minimal cost is, to first order, chi-square distributed with <InlineMath math="3l"/> degrees of
                        freedom. In loop01_ring <InlineMath math="l = 2"/>, so the expected value is 6. The median
                        over 40 seeds is 6.2. A much larger cost indicates wrong edges or wrong covariances.</li>
                    <li><strong>Accuracy.</strong> Without loop closures the minimum is the dead reckoning itself, with
                        cost zero. Only loop closures add information about the accumulated drift.</li>
                    <li><strong>Outliers.</strong> A squared error has no limit, so a single wrong loop closure can deform the whole
                        trajectory. The page <PageLink slug="robust_backend"/> treats this case.</li>
                </ul>}
                ko={<ul>
                    <li><strong>반복 한 번의 계산량.</strong> 선형화에는 edge마다 일정한 시간이 든다. pose <InlineMath math="n"/>개가 한 줄로 이어져 있으면 분해는{" "}
                        <InlineMath math="O(n)"/>이다. trajectory의 순서대로 소거하고 어느 노드에서든 그 앞뒤를 잇는 loop closure가 많아야{" "}
                        <InlineMath math="k"/>개라면, <InlineMath math="L"/>의 열마다 diagonal 아래에 블록이 많아야{" "}
                        <InlineMath math="k + 1"/>개 있고 분해는 <InlineMath math="O(n(k+1)^2)"/>이다. 소거 순서를 바꾸면 fill-in을 줄일 수 있다(<PageLink slug="variable_ordering"/>).
                        dense 분해라면 <InlineMath math="(3n)^3/3"/>번의 연산이 필요하며, pose가 1000개일 때{" "}
                        <InlineMath math="9\cdot10^9"/>번이다.</li>
                    <li><strong>Initial guess.</strong> heading 때문에 cost에는 local minimum이 있다. 대개는 dead reckoning에서 시작하면 충분하다. 데모와 같은
                        표준편차로 loop01_ring을 40번 실행했을 때 Gauss-Newton과 Levenberg-Marquardt는 매번 같은 최솟값에 도달했다. odometry heading의
                        노이즈를 스텝마다 0.035 rad에서 0.3 rad로 키우면 40번 가운데 3번은 두 방법의 cost가 서로 달랐다. 그중 한 번은 약 6이어야 할 cost가 635인
                        곳에서 Levenberg-Marquardt가 멈췄다.</li>
                    <li><strong>최솟값에서의 cost.</strong> 방정식은 edge마다 3개, 미지수는 고정하지 않은 pose마다 3개다. loop closure가{" "}
                        <InlineMath math="l"/>개이면 방정식이 미지수보다 <InlineMath math="3l"/>개 많다. covariance가 맞다면 최소 cost는 1차 근사로 자유도{" "}
                        <InlineMath math="3l"/>인 chi-square 분포를 따른다. loop01_ring에서는 <InlineMath math="l = 2"/>이므로 기댓값이 6이고, seed
                        40개의 중앙값은 6.2다. cost가 이보다 훨씬 크면 잘못된 edge가 있거나 covariance가 틀린 것이다.</li>
                    <li><strong>정확도.</strong> loop closure가 없으면 dead reckoning이 곧 최솟값이고 cost는 0이다. 누적된 drift에 대한 정보는 loop closure에만
                        들어 있다.</li>
                    <li><strong>Outlier.</strong> 제곱 오차는 한없이 커지므로 잘못된 loop closure 하나가 trajectory 전체를 변형할 수 있다.{" "}
                        <PageLink slug="robust_backend"/> 페이지에서 이 경우를 다룬다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    While the robot moves, the algorithm only extends the graph. The nodes are stored in a list with
                    their initial poses, and each edge holds its two node numbers, the measurement and the information
                    matrix. The optimization runs once at the end, on all poses. In an online system it would be
                    repeated after new loop closures, starting from the previous solution.
                </p>}
                ko={<p>
                    로봇이 움직이는 동안에는 그래프를 늘리기만 한다. 노드는 처음 pose와 함께 목록에 저장하고, edge는 노드 번호 두 개와 측정값, information matrix를 가진다.
                    최적화는 마지막에 한 번, 모든 pose에 대해 실행한다. 온라인 시스템이라면 loop closure가 새로 생길 때마다 앞의 해에서 시작해 다시 최적화한다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Create one node per step and set its initial pose by composing the odometry. Add the odometry
                        edge and the loop closures that arrive at this step.</li>
                    <li>Linearize every edge at the current estimate. The angle of the error must be wrapped to{" "}
                        <InlineMath math="[-\pi, \pi)"/>. Otherwise an edge that crosses ±180° produces an error of
                        almost 360°.</li>
                    <li>Hold the first pose fixed. Its rows and columns are never built.</li>
                    <li>Solve the damped system by block Cholesky. The solver is the one of the page{" "}
                        <PageLink slug="nonlinear_least_squares"/>.</li>
                    <li>Accept the step only if the cost decreases, and adapt the damping.</li>
                    <li>Stop when the norm of the step is below the tolerance. In loop01_ring this takes five
                        accepted steps, and the first one already lowers the cost from 565.0 to 2.93.</li>
                </ol>}
                ko={<ol>
                    <li>스텝마다 노드를 하나 만들고, odometry를 이어 붙여 처음 pose를 정한다. odometry edge와 그 스텝에 들어온 loop closure를 추가한다.</li>
                    <li>모든 edge를 현재 추정에서 선형화한다. error의 각도는 <InlineMath math="[-\pi, \pi)"/>로 wrap해야 한다. 그러지 않으면 ±180°를 넘어가는
                        edge에서 거의 360°의 error가 나온다.</li>
                    <li>첫 pose는 고정한다. 해당하는 행과 열은 처음부터 만들지 않는다.</li>
                    <li>damping을 더한 연립방정식을 block Cholesky로 푼다. solver는 <PageLink slug="nonlinear_least_squares"/> 페이지의 것이다.</li>
                    <li>cost가 줄었을 때만 스텝을 받아들이고 damping을 조절한다.</li>
                    <li>스텝의 norm이 tolerance보다 작아지면 멈춘다. loop01_ring에서는 스텝을 다섯 번 받아들이면 끝나고, 첫 스텝에서 이미 cost가 565.0에서 2.93으로
                        줄어든다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The robot drives once around a block. Until the end there are only odometry edges, and the
                        estimate drifts. The last two poses lie near the first one and receive one loop closure each.
                        Then the optimization starts, and every iterate is one event of the timeline. The faint line
                        is the dead reckoning. The thin gray edges are odometry, and the blue edges are loop closures.
                    </p>
                    <p>
                        In this run the ATE falls from 0.294 m to 0.221 m. Over 41 seeds the median falls from 1.00 m
                        to 0.35 m, and in 40 of them the optimized trajectory is better. The relative error (RPE)
                        hardly changes, 0.079 m against 0.078 m in the median, because each edge moves only a little.
                        The standard deviations assigned to the loop closures can be changed. With{" "}
                        <code>loop_sigma_theta</code> at 0.2 rad the optimizer trusts their headings less, and the ATE
                        of this run stays at 0.288 m. With <code>loop_sigma_xy</code> at 0.5 m it is 0.230 m. The
                        measured heading of a loop closure carries most of the information here. In{" "}
                        <code>loop01_wrong_loops</code> the simulator adds 12 wrong loop closures to 28 correct ones,
                        and the ATE rises from 0.603 m to 6.30 m.
                    </p>
                </>}
                ko={<>
                    <p>
                        로봇이 블록 주위를 한 바퀴 돈다. 마지막 직전까지는 odometry edge뿐이어서 추정에 drift가 쌓인다. 마지막 두 pose는 첫 pose 근처에 있고 loop closure가
                        하나씩 생긴다. 그 뒤 최적화가 시작되며, 타임라인에서 이벤트 하나가 iterate 하나다. 옅은 선은 dead reckoning이다. 가는 회색 edge는 odometry, 파란
                        edge는 loop closure다.
                    </p>
                    <p>
                        이 실행에서 ATE는 0.294 m에서 0.221 m로 줄어든다. seed 41개의 중앙값은 1.00 m에서 0.35 m로 줄고, 그중 40개에서 최적화한 trajectory가 더
                        정확하다. relative error(RPE)의 중앙값은 0.079 m와 0.078 m로 거의 같다. edge마다 조금씩만 바뀌기 때문이다. loop closure에 주는 표준편차를 바꿔
                        볼 수 있다. <code>loop_sigma_theta</code>를 0.2 rad로 키우면 최적화가 loop closure의 heading을 덜 신뢰하고, 이 실행의 ATE는 0.288 m에
                        머문다. <code>loop_sigma_xy</code>를 0.5 m로 키우면 0.230 m다. 여기서는 loop closure의 정보가 대부분 heading에 있다는 뜻이다.{" "}
                        <code>loop01_wrong_loops</code>에서는 시뮬레이터가 올바른 loop closure 28개에 잘못된 것 12개를 섞으며, ATE가 0.603 m에서 6.30 m로
                        커진다.
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "loop01_ring"}, {name: "loop01_wrong_loops"}]}
                run={runLive}
                walls={false}
                params={{
                    x0: 1.875, y0: 1.375, theta_deg: 90, sigma_xy: 0.05, sigma_theta: 0.035, loop_sigma_xy: 0.05,
                    loop_sigma_theta: 0.02, method: "lm", lambda_init: 1e-4, max_iterations: 50, step_tolerance: 1e-8,
                }}
                chips={[
                    {key: "loop_sigma_theta", values: [0.02, 0.2]},
                    {key: "loop_sigma_xy", values: [0.05, 0.5]},
                    {key: "method", values: ["lm", "gn"]},
                ]}
                label={t("Pose graph optimization on simulated loop closures", "시뮬레이션한 loop closure로 실행한 pose graph optimization")}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    The estimator builds the graph and calls the solver of the core module. The errors and Jacobians
                    are shared with the other pages of this section.
                </p>}
                ko={<p>
                    추정기는 그래프를 만들고 core 모듈의 solver를 부른다. error와 Jacobian은 이 섹션의 다른 페이지와 함께 쓴다.
                </p>}
            />
            <CodeTabs tabs={[
                {
                    label: "python", lang: "python",
                    files: [
                        file("python/slam/graph_based/spa.py", pySpa), file("python/slam/core/pose_graph.py", pyGraph),
                        file("python/slam/core/factors.py", pyFactors),
                    ],
                },
                {
                    label: "c++", lang: "cpp",
                    files: [
                        file("cpp/src/graph_based/spa.cpp", cppSpa), file("cpp/src/core/pose_graph.cpp", cppGraph),
                        file("cpp/src/core/factors.cpp", cppFactors),
                    ],
                },
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    K. Konolige, G. Grisetti, R. Kümmerle, W. Burgard, B. Limketkai, R. Vincent,{" "}
                    <a href="https://doi.org/10.1109/IROS.2010.5649043" target="_blank" rel="noopener noreferrer"><em>Efficient
                    Sparse Pose Adjustment for 2D Mapping</em></a>, Proc. IEEE/RSJ Int. Conf. on Intelligent Robots and
                    Systems (IROS), 22–29, 2010 — SPA.
                </li>
                <li>
                    G. Grisetti, R. Kümmerle, C. Stachniss, W. Burgard,{" "}
                    <a href="https://doi.org/10.1109/MITS.2010.939925" target="_blank" rel="noopener noreferrer"><em>A Tutorial
                    on Graph-Based SLAM</em></a>, IEEE Intelligent Transportation Systems Magazine 2(4):31–43, 2010 —
                    Jacobians, structure of the linear system and gauge freedom.
                </li>
                <li>
                    F. Lu, E. Milios,{" "}
                    <a href="https://doi.org/10.1023/A:1008854305733" target="_blank" rel="noopener noreferrer"><em>Globally
                    Consistent Range Scan Alignment for Environment Mapping</em></a>, Autonomous Robots 4(4):333–349,
                    1997 — an early formulation with relative poses between scans.
                </li>
            </ol>
        </>
    )
}

export default SpaPage
