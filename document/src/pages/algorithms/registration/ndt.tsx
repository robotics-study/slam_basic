import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import {SandboxScene} from "../../../components/panels/Sandbox";
import {runNdt} from "../../../libs/algorithms/ndt";
import pyImpl from "../../../../../python/slam/registration/ndt.py?raw";
import cppImpl from "../../../../../cpp/src/registration/ndt.cpp?raw";
import cppHeader from "../../../../../cpp/include/slam/registration/ndt.hpp?raw";

const REPO = "https://github.com/robotics-study/slam_basic"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const NdtPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    ICP pairs every source point with a target point. The Normal Distributions Transform (Biber &amp; Strasser, 2003){" "}
                    <strong>does not pair points</strong>. The reference scan is divided into grid cells, and every cell with enough points
                    stores a normal distribution, given by a mean and a scatter matrix. The new scan is scored against these distributions:
                    each transformed point looks up the cell it falls in and adds the value of that cell's Gaussian. The alignment is the
                    pose with the highest total score. As in ICP, odometry is not used. Step 0 takes the declared start pose, and every
                    later step composes one recovered SE(2) motion.
                </p>}
                ko={<p>
                    ICP는 source의 점마다 target의 점을 하나씩 짝지었다. Normal Distributions Transform(Biber &amp; Strasser, 2003)은{" "}
                    <strong>점을 짝짓지 않는다</strong>. 기준 스캔을 grid 셀로 나누고, 점이 충분히 들어 있는 셀마다 정규분포 하나를
                    저장한다. 분포는 평균과 scatter matrix로 나타낸다. 새 스캔은 이 분포들로 score를 계산한다. 변환된 점마다 자기가 떨어진 셀을 찾아 그
                    셀의 Gaussian 값을 더한다. score의 합이 가장 큰 pose가 정렬 결과다. ICP처럼 odometry는 쓰지 않는다. 스텝 0에서는 선언된
                    start pose를 쓰고, 이후에는 스텝마다 구한 SE(2) 움직임을 합성한다.
                </p>}
            />

            <h2>{t("A Normal Distribution per Cell", "셀별 정규분포")}</h2>
            <T
                en={<>
                    <p>
                        The distributions are built once per step from the target scan. Points are grouped into cells by the key{" "}
                        <InlineMath math="(\lfloor x/c\rfloor, \lfloor y/c\rfloor)"/>. A cell with fewer than three points stores no
                        distribution, because two points cannot define a spread in the plane. A cell whose scatter determinant is exactly
                        zero, such as points lying exactly on an axis-parallel line, stores none either. Every other cell{" "}
                        <InlineMath math="k"/> stores
                    </p>
                    <BlockMath math="\mu_k = \frac{1}{n}\sum_j x_j, \qquad S_k = \sum_j (x_j - \mu_k)(x_j - \mu_k)^{\mathsf T} \quad\text{(not divided by } n\text{)}"/>
                    <p>
                        and a pose <InlineMath math="a = (t, \varphi)"/> is scored as
                    </p>
                    <BlockMath math="\operatorname{score}(a) = \sum_i \exp\!\left(-\tfrac{1}{2}\, q_i^{\mathsf T} S_{k(i)}^{-1} q_i\right), \qquad q_i = R(\varphi)\,x_i + t - \mu_{k(i)}"/>
                    <p>
                        The paper uses the normalized covariance <InlineMath math="\Sigma = S/n"/>. This implementation uses{" "}
                        <InlineMath math="S"/> itself. Since <InlineMath math="\Sigma^{-1} = n\,S^{-1}"/>, the Gaussians are{" "}
                        <InlineMath math="\sqrt{n}"/> times wider than the normalized ones, which helps them cover a displacement of 0.25 m.
                        With the normalized covariance the same scenario gave a larger error: ATE 0.078 instead of 0.052, and step 2
                        recovered +0.365 where the true motion is +0.25.
                    </p>
                    <p>
                        NDT has no distance threshold like ICP's <InlineMath math="d_{\max}"/>. How far away it can converge from depends on the width of the Gaussians. This is why the sensor noise matters here. With{" "}
                        <InlineMath math="\sigma_r = 0"/> ATE gets <em>worse</em> (0.149 instead of 0.052). Points measured without noise lie
                        exactly on the wall face, the scatter determinant is zero, and those cells store no distribution. Range noise gives a
                        cluster its thickness in the direction normal to the wall.
                    </p>
                </>}
                ko={<>
                    <p>
                        정규분포는 스텝마다 target 스캔에서 한 번 만든다. 점을{" "}
                        <InlineMath math="(\lfloor x/c\rfloor, \lfloor y/c\rfloor)"/> 키에 따라 셀로 묶는다. 점이 세 개보다 적은 셀에는
                        분포를 두지 않는다. 점 두 개로는 평면에서의 퍼짐을 정할 수 없기 때문이다. scatter matrix의 determinant가 0인 셀, 예를 들어 점들이 축에
                        평행한 직선 위에 놓인 셀에도 분포를 두지 않는다. 나머지 셀 <InlineMath math="k"/>에는 다음 값을 저장한다.
                    </p>
                    <BlockMath math="\mu_k = \frac{1}{n}\sum_j x_j, \qquad S_k = \sum_j (x_j - \mu_k)(x_j - \mu_k)^{\mathsf T} \quad\text{(not divided by } n\text{)}"/>
                    <p>
                        pose <InlineMath math="a = (t, \varphi)"/>의 score는 다음과 같이 계산한다.
                    </p>
                    <BlockMath math="\operatorname{score}(a) = \sum_i \exp\!\left(-\tfrac{1}{2}\, q_i^{\mathsf T} S_{k(i)}^{-1} q_i\right), \qquad q_i = R(\varphi)\,x_i + t - \mu_{k(i)}"/>
                    <p>
                        논문은 정규화한 covariance <InlineMath math="\Sigma = S/n"/>을 쓰지만 이 구현은 <InlineMath math="S"/>를 그대로 쓴다.{" "}
                        <InlineMath math="\Sigma^{-1} = n\,S^{-1}"/>이므로 Gaussian의 폭은 정규화했을 때보다{" "}
                        <InlineMath math="\sqrt{n}"/>배 넓고, 0.25 m의 변위도 덮기 쉽다. 같은 시나리오에서 정규화한 covariance를 쓰면 오차가 더
                        컸다. ATE는 0.052 대신 0.078이었고, 스텝 2의 움직임은 참값 +0.25 대신 +0.365로 나왔다.
                    </p>
                    <p>
                        NDT에는 ICP의 <InlineMath math="d_{\max}"/> 같은 거리 threshold가 없다. 얼마나 먼 initial guess에서 수렴할 수 있는지는
                        Gaussian의 폭에 달려 있다. 센서 노이즈가 중요한 것도 이 때문이다. <InlineMath math="\sigma_r = 0"/>으로 두면 ATE가
                        오히려 <em>나빠진다</em>(0.052 대신 0.149). 노이즈가 없으면 점들이 벽면 위에 일직선으로 놓여 scatter matrix의 determinant가 0이 되고,
                        그 셀에는 분포가 저장되지 않는다. 거리 노이즈가 있어야 벽에 수직인 방향으로 두께가 생긴다.
                    </p>
                </>}
            />
            <T
                en={<p>
                    A source point that lands in a cell without a distribution contributes 0. There is no nearest-neighbor search and no distance threshold. The score is smooth in the pose except where a point moves from one cell to another.
                </p>}
                ko={<p>
                    분포가 없는 셀에 떨어진 source 점은 0을 더한다. nearest neighbor 탐색도 거리 threshold도 없다. score는 점이 한 셀에서 다른 셀로 넘어가는
                    곳을 빼면 pose에 대해 매끄럽다.
                </p>}
            />

            <h2>{t("Maximizing the Score with Newton's Method", "Newton's method로 score 최대화")}</h2>
            <T
                en={<>
                    <p>
                        Maximizing the score means minimizing <InlineMath math="f = -\operatorname{score}"/>, which is done with a damped
                        Newton method. With <InlineMath math="E = \exp(-\tfrac12 q^{\mathsf T}S^{-1}q)"/> and{" "}
                        <InlineMath math="u_j = (S^{-1}q)\cdot J_j"/>, where <InlineMath math="J_1 = e_1"/>,{" "}
                        <InlineMath math="J_2 = e_2"/> and <InlineMath math="J_3 = \partial R(\varphi)x/\partial\varphi"/>, the gradient and
                        the Hessian are sums over the source points:
                    </p>
                    <BlockMath math="g_j = \sum_i E_i\,u_j^{(i)}, \qquad H_{jk} = \sum_i E_i\left(-u_j u_k + W_{jk}\right)"/>
                    <p>
                        Away from the maximum, <InlineMath math="H"/> is often indefinite, and a plain Newton step could then go in the wrong
                        direction. In the second iteration of step 1 in the demo, for example, it has eigenvalues{" "}
                        <InlineMath math="-859"/> and <InlineMath math="+70675"/>. The solver therefore adds a damping term. Starting at{" "}
                        <InlineMath math="\lambda_0 = 10^{-6}"/>, <InlineMath math="\lambda"/> is doubled until{" "}
                        <InlineMath math="H + \lambda I"/> is positive definite, which is checked with the leading principal minors
                        (Sylvester's criterion). In the example this takes 30 doublings and ends at about 1.07×10³. A backtracking line search
                        follows. The step Δ is accepted only if <InlineMath math="f(a+\Delta) < f(a)"/>, and is halved otherwise. When{" "}
                        <InlineMath math="\max(\lvert\Delta dx\rvert,\lvert\Delta dy\rvert,\lvert\Delta d\theta\rvert) \le \varepsilon"/>, the
                        solver stops. The point it reaches is a local solution and need not be the true motion. The four steps of the demo take
                        8, 13, 6 and 11 iterations, well below the limit of 64.
                    </p>
                </>}
                ko={<>
                    <p>
                        score의 최대화는 <InlineMath math="f = -\operatorname{score}"/>의 최소화와 같으며, damped Newton's method로 푼다.{" "}
                        <InlineMath math="E = \exp(-\tfrac12 q^{\mathsf T}S^{-1}q)"/>, <InlineMath math="u_j = (S^{-1}q)\cdot J_j"/>라고 하고{" "}
                        <InlineMath math="J_1 = e_1"/>, <InlineMath math="J_2 = e_2"/>,{" "}
                        <InlineMath math="J_3 = \partial R(\varphi)x/\partial\varphi"/>라고 하면, gradient와 Hessian은 source 점들에 대한
                        합으로 나온다.
                    </p>
                    <BlockMath math="g_j = \sum_i E_i\,u_j^{(i)}, \qquad H_{jk} = \sum_i E_i\left(-u_j u_k + W_{jk}\right)"/>
                    <p>
                        최댓값에서 떨어진 곳에서는 <InlineMath math="H"/>가 indefinite인 경우가 많고, 이때 Newton step을 그대로
                        쓰면 엉뚱한 방향으로 갈 수 있다. 예를 들어 demo의 스텝 1, 두 번째 반복에서는 eigenvalue가{" "}
                        <InlineMath math="-859"/>와 <InlineMath math="+70675"/>다. 그래서 damping term을 더한다.{" "}
                        <InlineMath math="\lambda"/>를 <InlineMath math="\lambda_0 = 10^{-6}"/>에서 시작해{" "}
                        <InlineMath math="H + \lambda I"/>가 positive definite가 될 때까지 두 배씩 키운다. 판정에는 leading principal minor(Sylvester
                        판정법)을 쓴다. 위의 예에서는 30번 키워 약 1.07×10³이 된다. 이어서 backtracking line search를 한다.{" "}
                        <InlineMath math="f(a+\Delta) < f(a)"/>일 때만 스텝 Δ를 받아들이고, 아니면 절반으로 줄인다.{" "}
                        <InlineMath math="\max(\lvert\Delta dx\rvert,\lvert\Delta dy\rvert,\lvert\Delta d\theta\rvert) \le \varepsilon"/>이면
                        멈춘다. 이렇게 도달한 점은 local solution이며 참 움직임이라는 보장은 없다. demo의 네 스텝은 각각 8, 13, 6, 11번 만에 끝나
                        상한 64에 한참 못 미친다.
                    </p>
                </>}
            />
            <Proof title={t("Proposition (why the gradient is Σ E·u)", "명제 (gradient가 Σ E·u인 이유)")}>
                <T
                    en={<p>
                        One point contributes <InlineMath math="f_i = -E(q)"/> with{" "}
                        <InlineMath math="E(q) = \exp(-\tfrac12 q^{\mathsf T}S^{-1}q)"/> and{" "}
                        <InlineMath math="q(a) = R(\varphi)x + t - \mu"/>, where <InlineMath math="\partial q/\partial a_j = J_j"/>. Since{" "}
                        <InlineMath math="S^{-1}"/> is symmetric,{" "}
                        <InlineMath math="\partial_q(\tfrac12 q^{\mathsf T}S^{-1}q) = S^{-1}q"/>, and the chain rule gives{" "}
                        <InlineMath math="\partial E/\partial a_j = -E\,u_j"/>. Hence{" "}
                        <InlineMath math="\partial f_i/\partial a_j = E_i\,u_j"/>, and summing over the points gives{" "}
                        <InlineMath math="g_j = \sum E_i u_j"/>. For the Hessian, apply the product rule once more:{" "}
                        <InlineMath math="\partial_k(E\,u_j) = (\partial_k E)u_j + E\,\partial_k u_j = -E\,u_k u_j + E\,W_{jk}"/> with{" "}
                        <InlineMath math="W_{jk} = J_k^{\mathsf T} S^{-1} J_j + (S^{-1}q)\cdot\partial J_j/\partial a_k"/>, evaluated at the
                        same <InlineMath math="a"/>. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        점 하나의 기여는 <InlineMath math="f_i = -E(q)"/>이다. 여기서{" "}
                        <InlineMath math="E(q) = \exp(-\tfrac12 q^{\mathsf T}S^{-1}q)"/>,{" "}
                        <InlineMath math="q(a) = R(\varphi)x + t - \mu"/>이고 <InlineMath math="\partial q/\partial a_j = J_j"/>다.{" "}
                        <InlineMath math="S^{-1}"/>가 대칭이므로{" "}
                        <InlineMath math="\partial_q(\tfrac12 q^{\mathsf T}S^{-1}q) = S^{-1}q"/>이고, chain rule에서{" "}
                        <InlineMath math="\partial E/\partial a_j = -E\,u_j"/>를 얻는다. 따라서{" "}
                        <InlineMath math="\partial f_i/\partial a_j = E_i\,u_j"/>이고, 모든 점에 대해 더하면{" "}
                        <InlineMath math="g_j = \sum E_i u_j"/>가 된다. Hessian은 곱의 미분을 한 번 더 적용한다.{" "}
                        <InlineMath math="\partial_k(E\,u_j) = (\partial_k E)u_j + E\,\partial_k u_j = -E\,u_k u_j + E\,W_{jk}"/>이고,{" "}
                        <InlineMath math="W_{jk} = J_k^{\mathsf T} S^{-1} J_j + (S^{-1}q)\cdot\partial J_j/\partial a_k"/>는 같은{" "}
                        <InlineMath math="a"/>에서 계산한 값이다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    The maximum of the score is not always unique. Take a single cluster of four points in a cross shape, and let the source be
                    the same cross shifted by −0.25 in x. The scatter of this cross is isotropic (
                    <InlineMath math="\sigma_{\text{eff}} = \sqrt{0.125} \approx 0.354"/> in every direction), so rotating the source about its
                    center does not change the score. The solver ends at dx = 0.4000, dy = −0.2037 and a rotation of 0.0936 rad. This moves the
                    center of the cross by +0.25 as it should, but the rotation is arbitrary. Its score equals that of the pure translation. One
                    round cluster fixes the position and not the heading; several cells, or elongated ones, are needed for that.
                </p>}
                ko={<p>
                    score의 최댓값이 항상 한 곳에만 있는 것은 아니다. 점 네 개가 십자 모양을 이루는 cluster 하나가 있고, source는 그 십자를 x로
                    −0.25 옮긴 것이라고 하자. 이 십자의 산포는 모든 방향으로 같다(
                    <InlineMath math="\sigma_{\text{eff}} = \sqrt{0.125} \approx 0.354"/>). 그래서 source를 중심점 둘레로 돌려도 score가
                    변하지 않는다. solver는 dx = 0.4000, dy = −0.2037, 회전 0.0936 rad에서 멈춘다. 십자의 중심은 +0.25만큼 옮겨져 제자리에
                    오지만 회전은 임의로 정해진 값이고, score는 순수 translation과 같다. 둥근 cluster 하나는 위치만 정할 수 있고 방향은 정하지 못한다.
                    방향까지 정하려면 셀이 여러 개 있거나 분포가 길쭉해야 한다.
                </p>}
            />

            <h2>{t("Why the Scenario Uses a Staircase Room", "시나리오에 계단형 방을 쓴 이유")}</h2>
            <T
                en={<>
                    <p>
                        On room01_straight, the map used for ICP, all walls are parallel to the axes and this estimator performs poorly. Six of
                        the eight steps are recovered, but at step 2 the result is close to the identity (dx = −0.0011 where the truth is
                        +0.25). The gradient at that step shows why: <InlineMath math="\lvert\partial\text{score}/\partial x\rvert = 0.037"/>{" "}
                        against <InlineMath math="\lvert\partial\text{score}/\partial y\rvert = 169"/> and 220 for the heading. The points of a
                        long wall fill the cells along its length, so sliding the scan <em>along</em> the wall barely changes the score. Whether
                        a step is recovered depends on what happens at the ends of the visible part. ATE is 0.334, compared with 0.021 for ICP on
                        the same map.
                    </p>
                    <p>
                        In the staircase room every riser is only one row high, so the clusters are bounded in <em>both</em> directions and the
                        score constrains both x and y. The estimator recovers dx = +0.2439, +0.2211, +0.2377 and +0.2593 for the four steps of
                        0.25 m. The path ends at x = 2.75 because the free space in that row ends at the face x = 3.5. Extending it to x = 3.25
                        still works, but the last step has larger errors in y and θ (twist +0.2498/+0.0498/+0.0103, ATE 0.055 instead of 0.052),
                        because the riser straight ahead fills most of the view and hides the treads.
                    </p>
                </>}
                ko={<>
                    <p>
                        ICP에서 쓴 지도 room01_straight에서는 모든 벽이 축에 평행하고, 이 추정기의 성능이 좋지 않다. 여덟 스텝 중 여섯은
                        복원되지만 스텝 2의 결과는 identity transform에 가깝다(참값 +0.25에 대해 dx = −0.0011). 그 스텝의 gradient를 보면 이유를 알 수
                        있다. heading 쪽 gradient는 220이고 <InlineMath math="\lvert\partial\text{score}/\partial y\rvert = 169"/>인데{" "}
                        <InlineMath math="\lvert\partial\text{score}/\partial x\rvert = 0.037"/>에 불과하다. 긴 벽의 점들은 벽을 따라 셀을
                        채우므로, 스캔을 벽 <em>방향으로</em> 밀어도 score가 거의 변하지 않는다. 스텝이 복원되는지는 보이는 구간의 양 끝이 어떻게
                        걸리느냐에 좌우된다. ATE는 0.334이고, 같은 지도에서 ICP는 0.021이다.
                    </p>
                    <p>
                        계단형 방에서는 계단의 수직면이 한 행 높이밖에 되지 않는다. cluster가 <em>두 방향 모두</em> 짧게 끊기므로 score가 x와 y를
                        함께 구속한다. 0.25 m씩 네 스텝에서 dx = +0.2439, +0.2211, +0.2377, +0.2593이 복원된다. 경로는 x = 2.75에서 끝난다. 그
                        행의 free space가 x = 3.5의 면에서 끝나기 때문이다. x = 3.25까지 늘려도 동작하지만 마지막 스텝의 y와 θ 오차가
                        커진다(twist +0.2498/+0.0498/+0.0103, ATE 0.052 대신 0.055). 정면의 수직면이 시야를 거의 채워 수평면이 가려지기 때문이다.
                    </p>
                </>}
            />
            <T
                en={<p>
                    The two algorithms thus work well in different scenes. The end wall of the straight room gives ICP enough correct pairs, while NDT
                    needs clusters that are bounded in both directions.
                </p>}
                ko={<p>
                    두 알고리즘에 유리한 장면은 이처럼 다르다. 곧은 방에서 ICP는 끝벽 덕분에 올바른 짝을 충분히 얻지만, NDT에는 두 방향으로 모두
                    짧게 끊긴 cluster가 필요하다.
                </p>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Each step builds the distributions from the previous scan, maximizes the score of the new scan, and composes the result with the pose.
                    Like ICP, NDT as implemented here has no noise model and outputs no covariance.
                </p>}
                ko={<p>
                    스텝마다 직전 스캔으로 셀별 정규분포를 만들고, 새 스캔의 score를 최대화한 다음, 결과를 pose에 합성한다. ICP와 마찬가지로 이
                    구현에는 노이즈 모델이 없고 covariance도 출력하지 않는다.
                </p>}
            />
            <Pseudocode code={`build_field(points, cell):                                  # one distribution per cell
    bucket points into (⌊x/cell⌋, ⌊y/cell⌋) in scan order
    for each bucket with n ≥ 3:                                     # fewer than three → no distribution
        μ ← sum / n;  S ← Σ (x−μ)(x−μ)ᵀ                             # raw scatter, not S/n
        skip the cell if det(S) is exactly 0.0                        # points on an axis-parallel line

score(a) = Σ_i exp(−½ q_iᵀ S⁻¹ q_i),  q_i = R(φ)x_i + t − μ_k(i)    # empty cell → contributes 0

solve(source, target, cell, λ₀, eps, max_iters):                    # one pairwise registration
    if source or target empty: return identity
    field ← build_field(target); (ax, ay, ang) ← 0                   # relative motion: start from the identity
    repeat ≤ max_iters:
        g_j ← Σ E·u_j and H_jk ← Σ E(−u_j u_k + W_jk)                # gradient and Hessian of f = −score
        λ ← λ₀; while H+λI is not positive definite: λ ← 2λ          # Sylvester's criterion
        Δ ← solution of (H + λI)Δ = −g                               # Cramer's rule, 3×3
        while score(a+Δ) ≤ score(a):                                 # backtracking line search
            if max|Δ| ≤ eps: return current estimate
            Δ ← Δ/2
        a ← a + Δ;  stop when max|Δ| ≤ eps
    return (ax, ay, ang)

run(step):
    t = 0: pose ← declared start pose (x₀, y₀, θ₀); prev ← scan
    t ≥ 1: twist ← solve(scan_t, prev_scan);  pose ← pose ⊕ twist   # odometry is not used`}
            />
            <T
                en={<ol>
                    <li><strong>Start pose.</strong> As in ICP, it is declared with{" "}
                        <InlineMath math="x_0/y_0/\theta_0"/>, and later poses are composed from scans alone. The scenario's{" "}
                        <InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/> has no influence, because the estimator never reads{" "}
                        <InlineMath math="u_t"/>.</li>
                    <li><strong>Score.</strong> No list of correspondences is kept. A point in a cell without a distribution contributes 0,
                        and the others contribute the value of their cell's Gaussian.</li>
                    <li><strong>Damped Newton.</strong> λ is doubled until H+λI is positive definite, and the line search accepts only steps
                        that improve the score. Convergence is to a local solution, and <code>max_iters</code> bounds the running time.</li>
                    <li><strong>Output.</strong> One pose per step, without covariance.</li>
                </ol>}
                ko={<ol>
                    <li><strong>Start pose.</strong> ICP와 같이 <InlineMath math="x_0/y_0/\theta_0"/>로 선언하고, 이후의 pose는 스캔만으로
                        합성한다. 추정기가 <InlineMath math="u_t"/>를 읽지 않으므로 시나리오의{" "}
                        <InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>은 결과에 영향을 주지 않는다.</li>
                    <li><strong>Score.</strong> correspondence 목록을 만들지 않는다. 분포가 없는 셀의 점은 0을, 나머지 점은 자기 셀의 Gaussian 값을
                        더한다.</li>
                    <li><strong>Damped Newton.</strong> H+λI가 positive definite가 될 때까지 λ를 두 배씩 키우고, line search는 score가 좋아지는
                        스텝만 받아들인다. local solution으로 수렴하며, <code>max_iters</code>는 반복 횟수를 제한한다.</li>
                    <li><strong>출력.</strong> 스텝마다 pose 하나를 내보내며 covariance는 없다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The sandbox below runs the estimator in your browser on the staircase room. The recovered dx is +0.2439, +0.2211, +0.2377
                        and +0.2593 against a true +0.25, with ATE ≈ 0.052 and RPE ≈ 0.062.
                    </p>
                    <p>
                        <code>cell_size</code> has a clear effect here. Widening it from 0.5 to 1.0 makes the clusters larger and the Gaussians
                        wider, and ATE drops to about 0.030. (A size of 0.25, which is not on the chip, gives about 0.040.) Setting{" "}
                        <code>max_iters</code> from 64 to 1 leaves a single Newton step per scan, and ATE rises to about 0.216. Setting{" "}
                        <code>lam0</code> from 1e-6 to 1e-3 raises the initial damping by three orders of magnitude, and ATE becomes about 0.087.
                        A different λ changes the steps, and the solver can end at a different local solution.
                    </p>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 계단형 방에서 이 추정기를 브라우저로 실행한다. 복원된 dx는 참값 +0.25에 대해 +0.2439, +0.2211, +0.2377,
                        +0.2593이고, ATE ≈ 0.052, RPE ≈ 0.062다.
                    </p>
                    <p>
                        <code>cell_size</code>의 영향이 뚜렷하다. 0.5에서 1.0으로 키우면 cluster가 커지고 Gaussian이 넓어져 ATE가 약 0.030으로
                        줄어든다(칩에는 없지만 0.25로 줄이면 약 0.040이다). <code>max_iters</code>를 64에서 1로 바꾸면 스캔마다 Newton step을 한
                        번만 밟아 ATE가 약 0.216으로 커진다. <code>lam0</code>를 1e-6에서 1e-3으로 바꾸면 초기 감쇠가 천 배 커지고 ATE는 약
                        0.087이 된다. λ가 달라지면 스텝이 달라져 다른 local solution에 도달할 수 있다.
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "room02_diagonal"}]}
                run={runNdt}
                params={{x0: 1.75, y0: 1.75, theta_deg: 0, cell_size: 0.5, lam0: 1e-6, eps: 1e-9, max_iters: 64}}
                chips={[{key: "cell_size", values: [0.5, 1.0]}, {key: "max_iters", values: [64, 1]}, {key: "lam0", values: [1e-6, 1e-3]}]}
                label={t(
                    "NDT on the staircase room. cell_size = 1.0 lowers ATE from 0.052 to 0.030; max_iters = 1 raises it to 0.216.",
                    "계단형 방의 NDT. cell_size를 1.0으로 키우면 ATE가 0.052에서 0.030으로 줄고, max_iters를 1로 낮추면 0.216으로 커진다.",
                )}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    These are the repository's Python and C++ sources. Both perform the same operations in the same order, and the sandbox above
                    runs a TypeScript version of the same algorithm. Besides the start pose, the algorithm has four parameters:{" "}
                    <code>cell_size</code>, <code>lam0</code>, <code>eps</code> and <code>max_iters</code>.
                </p>}
                ko={<p>
                    저장소의 Python·C++ 소스다. 두 구현은 같은 연산을 같은 순서로 수행하며, 위 sandbox는 같은 알고리즘을 TypeScript로 옮긴
                    것이다. start pose를 빼면 파라미터는 <code>cell_size</code>, <code>lam0</code>, <code>eps</code>, <code>max_iters</code> 네
                    개다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/slam/registration/ndt.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/slam/registration/ndt.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/slam/registration/ndt.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/slam/registration/ndt.hpp`,
                            },
                            {
                                name: "cpp/src/registration/ndt.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/registration/ndt.cpp`,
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
                    P. Biber, W. Strasser,{" "}
                    <a href="https://ieeexplore.ieee.org/document/1249285" target="_blank" rel="noopener noreferrer">
                        <em>The normal distributions transform: a new approach to laser scan matching</em>
                    </a>,
                    Proc. IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), 2743–2748, 2003 — the original method: a
                    grid of normal distributions and Newton's method on the score.
                </li>
                <li>
                    M. Magnusson, A. Lilienthal, T. Duckett,{" "}
                    <a href="https://doi.org/10.1002/rob.20204" target="_blank" rel="noopener noreferrer">
                        <em>Scan registration for autonomous mining vehicles using 3D-NDT</em>
                    </a>,
                    Journal of Field Robotics 24(10):803–827, 2007 — the extension of NDT to 3D scans.
                </li>
                <li>
                    M. Magnusson, A. Nüchter, C. Lörken, A. J. Lilienthal, J. Hertzberg,{" "}
                    <a href="https://ieeexplore.ieee.org/document/5152538" target="_blank" rel="noopener noreferrer">
                        <em>Evaluation of 3D registration reliability and speed — a comparison of ICP and NDT</em>
                    </a>,
                    Proc. IEEE International Conference on Robotics and Automation (ICRA), 3907–3912, 2009 — an experimental comparison of the two
                    methods in this section.
                </li>
            </ol>
        </>
    )
}

export default NdtPage
