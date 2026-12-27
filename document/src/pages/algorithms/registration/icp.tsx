import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import {SandboxScene} from "../../../components/panels/Sandbox";
import {runIcp} from "../../../libs/algorithms/icp";
import pyImpl from "../../../../../python/slam/registration/icp.py?raw";
import cppImpl from "../../../../../cpp/src/registration/icp.cpp?raw";
import cppHeader from "../../../../../cpp/include/slam/registration/icp.hpp?raw";

const REPO = "https://github.com/robotics-study/slam_basic"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const IcpPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The filters so far were all <em>driven by odometry</em>: the motion command moved the estimate, and the
                    sensor corrected it. This page uses no motion model and no map. It takes{" "}
                    <strong>two scans of the same walls and aligns them</strong>. At every step the new scan is the{" "}
                    <em>source</em> and the previous scan is the <em>target</em>. Solving for the SE(2) transform that carries the
                    source onto the target gives the motion between the two scans, and composing these motions gives the pose. The
                    method is Iterative Closest Point (Besl &amp; McKay, 1992) in its point-to-point form, applied{" "}
                    <em>scan-to-scan</em> rather than scan-to-map.
                </p>}
                ko={<p>
                    지금까지의 필터는 모두 <em>odometry를 바탕으로</em> 동작했다. 이동 명령으로 추정을 옮기고 센서로 바로잡는
                    방식이다. 이 페이지에서는 motion model도 지도도 쓰지 않는다. <strong>같은 벽을 본 두 스캔을 정렬할 뿐이다.</strong>{" "}
                    매 스텝 새 스캔이 <em>source</em>, 직전 스캔이 <em>target</em>이다. source를 target에 겹치는 SE(2) 변환을 구하면
                    두 스캔 사이의 움직임이 되고, 이를 계속 합성하면 pose가 된다. 방법은 Iterative Closest Point(Besl &amp; McKay,
                    1992)의 point-to-point 형태이며, 스캔을 지도에 맞추는 대신 <em>스캔끼리</em> 맞춘다.
                </p>}
            />

            <h2>{t("Scan-to-Scan Matching", "Scan-to-Scan Matching")}</h2>
            <T
                en={<>
                    <p>
                        Scan matching measures relative motion only, so the absolute start pose has to be{" "}
                        <strong>declared</strong> with the parameters <InlineMath math="x_0, y_0, \theta_0"/>. Step 0 outputs that
                        pose, since there is no earlier scan to align with, and every later step composes one recovered motion. The
                        scenario sets its odometry noise to <InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>. This gives the
                        estimator no advantage, because it never reads <InlineMath math="u_t"/>. Any deviation from ground truth is
                        registration error.
                    </p>
                    <p>
                        Each source point <InlineMath math="q_j"/>, given in the robot frame of its own scan, is transformed by the
                        current estimate and paired with the nearest target point. The pair is kept only if the distance is at most{" "}
                        <InlineMath math="d_{\max}"/>. Then the rigid transform that best fits the kept pairs is computed, the points
                        are paired again under the improved estimate, and so on until the estimate stops changing. Pairing has to be
                        repeated because the correct pairs are not known in advance. The result is a fixed point of{" "}
                        <em>pair, then solve</em>.
                    </p>
                </>}
                ko={<>
                    <p>
                        scan matching으로는 상대적인 움직임만 알 수 있다. 그래서 절대 좌표의 start pose는 파라미터{" "}
                        <InlineMath math="x_0, y_0, \theta_0"/>로 <strong>선언해 준다</strong>. 스텝 0에는 비교할 이전 스캔이 없으므로
                        이 pose를 그대로 출력하고, 이후에는 스텝마다 구한 움직임을 합성한다. 시나리오의 odometry 노이즈는{" "}
                        <InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>이다. 추정기가 <InlineMath math="u_t"/>를 읽지 않으므로 이
                        설정이 추정에 유리하게 작용하지는 않는다. ground truth에서 벗어난 만큼이 registration error다.
                    </p>
                    <p>
                        각 source 점 <InlineMath math="q_j"/>(자기 스캔의 robot frame)를 현재 추정으로 변환하고 가장 가까운 target
                        점과 짝짓는다. 거리가 <InlineMath math="d_{\max}"/> 이하인 쌍만 남긴다. 남은 쌍에 가장 잘 맞는 rigid transform을 구한
                        다음, 나아진 추정으로 다시 짝짓는다. 추정이 더 변하지 않을 때까지 이 과정을 되풀이한다. 올바른 짝을 미리 알 수
                        없으므로 반복이 필요하다. 결과는 <em>짝짓고 푸는</em> 과정의 fixed point다.
                    </p>
                </>}
            />

            <h2>{t("The Closed-Form Solution in 2D", "2D에서의 closed-form solution")}</h2>
            <T
                en={<>
                    <p>
                        For fixed pairs, the best rotation and translation minimize the point-to-point error, and the minimum can be
                        found without linearization:
                    </p>
                    <BlockMath math="(\hat R, \hat t) = \arg\min_{R \in SO(2),\, t} \sum_j \lVert R q_j + t - p_j \rVert^2"/>
                    <p>
                        In 3D, Besl &amp; McKay obtain the rotation as a unit quaternion from an eigenvalue problem on a 4×4 matrix,
                        and Arun et al. obtain it from an SVD of the cross-covariance (orthogonal Procrustes). In 2D both reduce to a
                        simple formula. The translation separates out: the error is minimal at{" "}
                        <InlineMath math="t = \bar p - R\,\bar q"/>, where the centroids are taken over the kept pairs. What remains is
                        a maximization over the rotation angle. With centered points <InlineMath math="z_j = q_j - \bar q"/>,{" "}
                        <InlineMath math="w_j = p_j - \bar p"/> and{" "}
                        <InlineMath math="R(\theta) = \begin{pmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{pmatrix}"/>:
                    </p>
                    <BlockMath math="\max_\theta \sum_j \langle R z_j, w_j\rangle = \max_\theta \left[\cos\theta \underbrace{\textstyle\sum_j (z_x w_x + z_y w_y)}_{\text{den}} + \sin\theta \underbrace{\textstyle\sum_j (z_x w_y - z_y w_x)}_{\text{num}}\right]"/>
                    <BlockMath math="\hat\theta = \operatorname{atan2}(\text{num}, \text{den})"/>
                </>}
                ko={<>
                    <p>
                        짝이 고정되어 있으면 point-to-point 오차를 최소로 하는 회전과 translation을 선형화 없이 구할 수 있다.
                    </p>
                    <BlockMath math="(\hat R, \hat t) = \arg\min_{R \in SO(2),\, t} \sum_j \lVert R q_j + t - p_j \rVert^2"/>
                    <p>
                        3D에서 Besl &amp; McKay는 4×4 행렬의 eigenvalue 문제를 풀어 회전을 unit quaternion으로 구하고, Arun 등은
                        cross-covariance의 SVD로 구한다(orthogonal Procrustes). 2D에서는 둘 다 간단한 식으로 줄어든다. 먼저 translation이 분리된다.
                        오차는 <InlineMath math="t = \bar p - R\,\bar q"/>에서 최소이며, 중심은 남은 쌍에 대해서만 계산한다. 이제
                        회전각에 대한 최대화만 남는다. 중심을 뺀 점 <InlineMath math="z_j = q_j - \bar q"/>,{" "}
                        <InlineMath math="w_j = p_j - \bar p"/>와{" "}
                        <InlineMath math="R(\theta) = \begin{pmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{pmatrix}"/>에
                        대해 다음이 성립한다.
                    </p>
                    <BlockMath math="\max_\theta \sum_j \langle R z_j, w_j\rangle = \max_\theta \left[\cos\theta \underbrace{\textstyle\sum_j (z_x w_x + z_y w_y)}_{\text{den}} + \sin\theta \underbrace{\textstyle\sum_j (z_x w_y - z_y w_x)}_{\text{num}}\right]"/>
                    <BlockMath math="\hat\theta = \operatorname{atan2}(\text{num}, \text{den})"/>
                </>}
            />

            <Proof title={t("Proposition (why the 2D solve is one atan2)", "명제 (2D의 해가 atan2 하나로 나오는 이유)")}>
                <T
                    en={<p>
                        Expand the inner product with <InlineMath math="Rz = (\cos\theta\, z_x - \sin\theta\, z_y,\; \sin\theta\, z_x + \cos\theta\, z_y)"/>:{" "}
                        <InlineMath math="\langle Rz_j, w_j\rangle = \cos\theta(z_x w_x + z_y w_y) + \sin\theta(z_x w_y - z_y w_x)"/>.
                        Summing over <InlineMath math="j"/> gives <InlineMath math="D\cos\theta + N\sin\theta"/>, whose maximum{" "}
                        <InlineMath math="\sqrt{N^2+D^2}"/> is attained at <InlineMath math="\hat\theta = \operatorname{atan2}(N, D)"/>.
                        For the translation, substitute the optimal <InlineMath math="t"/> back into the error. The cross terms with
                        the centroids vanish because <InlineMath math="\sum z_j = \sum w_j = 0"/>, and{" "}
                        <InlineMath math="\sum \lVert z_j \rVert^2 + \sum \lVert w_j \rVert^2"/> does not depend on{" "}
                        <InlineMath math="\theta"/>. Minimizing the error is therefore the same as maximizing the sum above. No matrix
                        decomposition is needed. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <InlineMath math="Rz = (\cos\theta\, z_x - \sin\theta\, z_y,\; \sin\theta\, z_x + \cos\theta\, z_y)"/>를 넣어
                        내적을 전개하면{" "}
                        <InlineMath math="\langle Rz_j, w_j\rangle = \cos\theta(z_x w_x + z_y w_y) + \sin\theta(z_x w_y - z_y w_x)"/>이다.{" "}
                        <InlineMath math="j"/>에 대해 더하면 <InlineMath math="D\cos\theta + N\sin\theta"/> 꼴이고, 최댓값{" "}
                        <InlineMath math="\sqrt{N^2+D^2}"/>은 <InlineMath math="\hat\theta = \operatorname{atan2}(N, D)"/>에서
                        나온다. translation은 최적의 <InlineMath math="t"/>를 오차에 다시 대입해 확인한다.{" "}
                        <InlineMath math="\sum z_j = \sum w_j = 0"/>이므로 중심과의 교차항이 사라지고,{" "}
                        <InlineMath math="\sum \lVert z_j \rVert^2 + \sum \lVert w_j \rVert^2"/>은 <InlineMath math="\theta"/>와
                        무관하다. 따라서 오차를 최소화하는 것은 위의 합을 최대화하는 것과 같다. 행렬 분해는 필요 없다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>

            <h2>{t("Rejecting Pairs, Wrong Correspondences, and Local Convergence", "쌍 제거, 잘못된 correspondence, local convergence")}</h2>
            <T
                en={<>
                    <p>
                        The quality of ICP depends on its correspondences, and two things can go wrong.{" "}
                        <strong>The first is a point with no counterpart.</strong> When a wall enters the field of view, some of its
                        points do not exist in the other scan. If they were paired anyway, the wrong pairs would distort the
                        least-squares solution. Pairs farther apart than <InlineMath math="d_{\max}"/> are therefore discarded. The
                        original paper uses every point; rejecting pairs by distance was added in later variants. A small example shows
                        the effect. Take source <InlineMath math="(1, 0.5), (9, 0.5)"/> and target{" "}
                        <InlineMath math="(1.25, 0.5), (2, 0.5)"/>. With <InlineMath math="d_{\max}=1"/> the far pair is dropped and
                        the solution is the displacement of the remaining pair, +0.25. With <InlineMath math="d_{\max}=20"/> both pairs
                        are kept and the solution is −3.375, with no indication that anything is wrong. In the demo{" "}
                        <InlineMath math="d_{\max}"/> hardly matters: any value from 0.4 to 2.0 gives the same metrics.
                    </p>
                    <p>
                        <strong>The second is a wrong correspondence, which occurs when points are spaced more finely than the displacement.</strong> The beams are
                        1° apart, so neighboring points on a wall are{" "}
                        <InlineMath math="\approx r\,\Delta\beta \approx 0.05\,\text{m}"/> apart, a fifth of the 0.25 m step. The first
                        pairing starts from the <em>identity</em>. A point on a wall parallel to the motion is then paired not with its
                        physical counterpart but with another point of the same wall that happens to be near. Such pairs bias the solution toward the current estimate. Only the end wall, perpendicular to the motion, contributes correct information from
                        the first pass. Iteration resolves this: as the estimate improves, so do the pairs, and once it is within half a
                        point spacing of the truth, the nearest point is the physical counterpart. With a single iteration the first step
                        comes out as +0.11 instead of +0.25, and ATE rises from 0.021 to 0.477. If <em>every</em> pair is wrong in this way, iteration does not help. For points spaced 1.0 apart and displaced by 0.6, ICP converges to +0.1. ICP is a local method and only finds the right answer from a sufficiently close initial guess.
                    </p>
                    <p>
                        For this reason the scenario is a straight path through an empty room. With baffles, points lose their counterparts. With the same sensor on <code>corridor01</code> and 0.5 m steps, the step that enters the first
                        gap (x from 2.75 to 3.25) recovers 0 instead of 0.5: the baffle had hidden everything behind it, so no point has a
                        partner within <code>d_max</code>. At the second gap only 48 of 82 points find a partner, and the result is 0.87.
                        An instantaneous 90° turn cannot be recovered either: with a 90° field of
                        view, the scans before and after share almost no physical points. Even without range noise (
                        <InlineMath math="\sigma_r = 0"/>) ATE is about 0.0032 and not zero, because the beams sample the walls at discrete
                        angles and the two scans do not hit the same points.
                    </p>
                </>}
                ko={<>
                    <p>
                        ICP의 결과는 correspondence의 질에 달려 있고, 문제가 생기는 경우는 크게 두 가지다.{" "}
                        <strong>첫째는 짝이 없는 점이다.</strong> 벽이 새로 시야에 들어오면 그 점들 가운데 일부는 다른 스캔에 존재하지
                        않는다. 억지로 짝지으면 잘못된 쌍이 least-squares 해를 왜곡한다. 그래서 거리가{" "}
                        <InlineMath math="d_{\max}"/>보다 먼 쌍은 버린다. 원 논문은 모든 점을 사용했고, 거리로 쌍을 버리는 방법은 이후의
                        변형에서 나왔다. 간단한 예로 효과를 볼 수 있다. source가 <InlineMath math="(1, 0.5), (9, 0.5)"/>이고 target이{" "}
                        <InlineMath math="(1.25, 0.5), (2, 0.5)"/>라고 하자. <InlineMath math="d_{\max}=1"/>이면 먼 쌍이 버려지고 남은
                        쌍의 변위 +0.25가 해가 된다. <InlineMath math="d_{\max}=20"/>이면 두 쌍이 모두 남아 해가 −3.375가 되는데, 잘못된
                        결과라는 표시는 어디에도 없다. demo에서는 <InlineMath math="d_{\max}"/>의 영향이 거의 없다. 0.4와 2.0 사이의 어떤 값을 써도 지표가 같다.
                    </p>
                    <p>
                        <strong>둘째는 점 간격이 변위보다 작을 때 생기는 잘못된 correspondence다.</strong> 빔 간격이 1°이므로 벽 위에서 이웃한 점의
                        간격은 <InlineMath math="\approx r\,\Delta\beta \approx 0.05\,\text{m}"/>로, 스텝 0.25 m의 5분의 1이다. 첫
                        짝짓기는 <em>identity transform</em>에서 시작한다. 그러면 진행 방향과 평행한 벽의 점은 물리적으로 같은 점이 아니라 근처에
                        있는 같은 벽의 다른 점과 짝지어진다. 이런 쌍이 있으면 해가 현재 추정 쪽으로 치우친다. 처음부터 올바른 정보를 주는 것은
                        진행 방향에 수직인 끝벽뿐이다. 이 문제는 반복으로 풀린다. 추정이 나아지면 짝도 나아지고, 추정이 참값에서 점 간격의
                        절반 안으로 들어오면 closest point가 실제로 같은 점이 된다. 반복을 한 번만 하면 첫 스텝이 +0.25가 아니라 +0.11로
                        나오고 ATE는 0.021에서 0.477로 커진다. <em>모든</em> 쌍이 이렇게 잘못되면 반복해도 풀리지 않는다. 간격이 1.0인
                        점들을 0.6만큼 옮기면 ICP는 +0.1로 수렴한다. ICP는 local method여서 initial guess가 충분히 가까울 때만 옳은 답을
                        찾는다.
                    </p>
                    <p>
                        시나리오를 빈 방을 곧게 지나는 경로로 정한 것도 이 때문이다. 칸막이가 있으면 짝이 없는 점이 많아진다. 같은 센서로{" "}
                        <code>corridor01</code>을 0.5 m씩 지나가 보면, 첫 칸막이 사이로 들어가는 스텝(x = 2.75 → 3.25)에서 변위가 0.5가 아니라 0으로
                        나온다. 칸막이 뒤쪽이 직전 스캔에서 가려져 있어서 <code>d_max</code> 안에 짝이 있는 점이 하나도 없기 때문이다. 두
                        번째 칸막이에서는 82개 점 중 48개만 짝을 찾고, 결과는 0.87이다.
                        제자리에서 순간적으로 90° 도는 움직임도 복원할 수 없다. field of view가 90°여서 회전 전후의 스캔에 공통으로 보이는 점이 거의
                        없다. 거리 노이즈가 없어도(<InlineMath math="\sigma_r = 0"/>) ATE는 0이 아니라 약 0.0032다. 빔이 벽을 띄엄띄엄한
                        각도로 샘플링하므로 두 스캔이 같은 점을 맞히지 않는다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Each step solves one pairwise registration and composes the result with the pose. The loop stops when{" "}
                    <InlineMath math="\max(\lvert\Delta dx\rvert, \lvert\Delta dy\rvert, \lvert\Delta d\theta\rvert)"/> falls to the
                    tolerance. ICP has no noise model and outputs no covariance. The algorithms of the filter_based section also estimate
                    the uncertainty.
                </p>}
                ko={<p>
                    스텝마다 스캔 한 쌍을 맞추고 그 결과를 pose에 합성한다.{" "}
                    <InlineMath math="\max(\lvert\Delta dx\rvert, \lvert\Delta dy\rvert, \lvert\Delta d\theta\rvert)"/>가 허용 오차
                    이하가 되면 반복을 멈춘다. ICP에는 노이즈 모델이 없고 covariance도 출력하지 않는다. 불확실성까지 추정하는 방법은
                    filter_based 섹션에서 다룬다.
                </p>}
            />
            <Pseudocode code={`solve(source, target, d_max, eps, max_iters):        # one pairwise registration
    if source empty or target empty: return identity
    (ax, ay, ang) ← 0                                    # relative motion: start from the identity
    repeat ≤ max_iters:
        for q in source (scan order):
            q' ← R(ang)·q + (ax, ay)
            j* ← argmin_j |q' − target[j]|²              # tie → lower index
            keep (q, target[j*]) iff |q' − target[j*]|² ≤ d_max²      # reject distant pairs
        if nothing kept: return current estimate
        z_j ← q_j − q̄;  w_j ← p_j − p̄                    # centroids over the kept pairs
        θ ← atan2( Σ z_x w_y − z_y w_x , Σ z_x w_x + z_y w_y )         # the closed form
        (ax, ay) ← p̄ − R(θ)·q̄ ;  ang ← θ
        stop when max(|Δdx|, |Δdy|, |Δθ|) ≤ eps
    return (ax, ay, ang)

run(step):
    t = 0: pose ← declared start pose (x₀, y₀, θ₀); prev ← scan
    t ≥ 1: twist ← solve(scan_t, prev_scan);  pose ← pose ⊕ twist   # odometry is not used`}
            />
            <T
                en={<ol>
                    <li><strong>Start pose.</strong> It is declared with{" "}
                        <InlineMath math="x_0/y_0/\theta_0"/>, since registration measures relative motion only. Every later pose is
                        composed from scans alone.</li>
                    <li><strong>Pairing.</strong> Distances are compared as squares, including the check against{" "}
                        <InlineMath math="d_{\max}"/>, so no square root is needed.</li>
                    <li><strong>Convergence.</strong> The loop stops when no component changes by more than{" "}
                        <InlineMath math="\varepsilon"/>. It converges to a fixed point, which is not guaranteed to be the true motion,
                        and <code>max_iters</code> bounds the running time.</li>
                    <li><strong>Output.</strong> One pose per step, without covariance.</li>
                </ol>}
                ko={<ol>
                    <li><strong>Start pose.</strong> registration은 상대 운동만 측정하므로{" "}
                        <InlineMath math="x_0/y_0/\theta_0"/>로 선언해 준다. 이후의 pose는 스캔만으로 합성한다.</li>
                    <li><strong>짝짓기.</strong> <InlineMath math="d_{\max}"/>와의 비교를 포함해 거리는 모두 제곱으로 비교하므로
                        제곱근을 계산하지 않아도 된다.</li>
                    <li><strong>수렴.</strong> 어느 성분도 <InlineMath math="\varepsilon"/>보다 크게 변하지 않으면 멈춘다. 도달하는
                        곳은 fixed point이고, 그것이 참 움직임이라는 보장은 없다. <code>max_iters</code>는 반복 횟수를 제한한다.</li>
                    <li><strong>출력.</strong> 스텝마다 pose 하나를 내보내며 covariance는 없다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The sandbox below runs the estimator in your browser on the straight, empty room. The estimated trajectory follows
                        ground truth with <code>ate_rmse</code> ≈ 0.021 (RPE ≈ 0.020). About 0.0032 of the error remains even without range
                        noise; the rest comes from the noise.
                    </p>
                    <p>
                        Setting <code>max_iters</code> from 64 to 1 allows a single pass starting from the identity. The wrong pairs then dominate, the first step is recovered as +0.11 instead of +0.25, and ATE rises to 0.477. Setting{" "}
                        <code>d_max</code> from 1.0 to 0.25 changes ATE only slightly, to about 0.020, because this scenario has few points
                        without a counterpart.
                    </p>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 빈 방을 곧게 지나는 시나리오에서 이 추정기를 브라우저로 실행한다. 추정 trajectory는{" "}
                        <code>ate_rmse</code> ≈ 0.021(RPE ≈ 0.020)로 ground truth를 따라간다. 거리 노이즈가 없어도 약 0.0032의 오차는
                        남으며, 나머지는 노이즈에서 온다.
                    </p>
                    <p>
                        <code>max_iters</code>를 64에서 1로 바꾸면 identity transform에서 시작해 한 번만 계산한다. 잘못된 쌍의 영향이 커져서 첫
                        스텝이 +0.25가 아니라 +0.11로 나오고 ATE는 0.477까지 커진다. <code>d_max</code>를 1.0에서 0.25로 바꾸면 ATE가 약
                        0.020으로 조금 변할 뿐이다. 이 시나리오에는 짝이 없는 점이 적기 때문이다.
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "room01_straight"}]}
                run={runIcp}
                params={{x0: 1.25, y0: 1.75, theta_deg: 0, d_max: 1, eps: 1e-9, max_iters: 64}}
                chips={[{key: "d_max", values: [1.0, 0.25]}, {key: "max_iters", values: [64, 1]}]}
                label={t(
                    "ICP between consecutive scans in an empty room. With max_iters = 1, ATE rises from 0.021 to 0.477.",
                    "빈 방에서 연속한 스캔을 맞추는 ICP. max_iters를 1로 낮추면 ATE가 0.021에서 0.477로 커진다.",
                )}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    These are the repository's Python and C++ sources. Both perform the same operations in the same order, and the sandbox
                    above runs a TypeScript version of the same algorithm. Besides the start pose, the algorithm has three parameters:{" "}
                    <code>d_max</code>, <code>eps</code> and <code>max_iters</code>.
                </p>}
                ko={<p>
                    저장소의 Python·C++ 소스다. 두 구현은 같은 연산을 같은 순서로 수행하며, 위 sandbox는 같은 알고리즘을 TypeScript로
                    옮긴 것이다. start pose를 빼면 파라미터는 <code>d_max</code>, <code>eps</code>, <code>max_iters</code> 세 개다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/slam/registration/icp.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/slam/registration/icp.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/slam/registration/icp.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/slam/registration/icp.hpp`,
                            },
                            {
                                name: "cpp/src/registration/icp.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/registration/icp.cpp`,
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
                    P. J. Besl, N. D. McKay,{" "}
                    <a href="https://ieeexplore.ieee.org/document/121791" target="_blank" rel="noopener noreferrer">
                        <em>A method for registration of 3-D shapes</em>
                    </a>,
                    IEEE Trans. Pattern Analysis and Machine Intelligence 14(2):239–256, 1992 — the iterative closest point algorithm and
                    the proof that it converges monotonically to a local minimum. The proof covers the original version, which uses all
                    points.
                </li>
                <li>
                    K. S. Arun, T. S. Huang, S. D. Blostein,{" "}
                    <a href="https://doi.org/10.1109/TPAMI.1987.4767965" target="_blank" rel="noopener noreferrer">
                        <em>Least-Squares Fitting of Two 3-D Point Sets</em>
                    </a>,
                    IEEE Trans. Pattern Analysis and Machine Intelligence PAMI-9(5):698–700, 1987 — the closed-form least-squares solution
                    (centroid alignment and optimal rotation).
                </li>
                <li>
                    Z. Zhang,{" "}
                    <a href="https://doi.org/10.1007/BF01427149" target="_blank" rel="noopener noreferrer">
                        <em>Iterative point matching for registration of free-form curves and surfaces</em>
                    </a>,
                    International Journal of Computer Vision 13(2):119–152, 1994 — an ICP variant that rejects pairs by distance.
                </li>
                <li>
                    S. Rusinkiewicz, M. Levoy,{" "}
                    <a href="https://ieeexplore.ieee.org/document/924423" target="_blank" rel="noopener noreferrer">
                        <em>Efficient variants of the ICP algorithm</em>
                    </a>,
                    Proc. International Conference on 3-D Digital Imaging and Modeling (3DIM), 145–152, 2001 — a comparison of ICP variants,
                    including point selection, pair rejection and point-to-plane error.
                </li>
            </ol>
        </>
    )
}

export default IcpPage
