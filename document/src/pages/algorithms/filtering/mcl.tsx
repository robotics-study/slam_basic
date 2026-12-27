import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import {SandboxScene} from "../../../components/panels/Sandbox";
import {runMcl} from "../../../libs/algorithms/mcl";
import pyImpl from "../../../../../python/slam/filtering/mcl.py?raw";
import pyStats from "../../../../../python/slam/core/stats.py?raw";
import cppImpl from "../../../../../cpp/include/slam/filtering/mcl.hpp?raw";
import cppSrc from "../../../../../cpp/src/filtering/mcl.cpp?raw";

const REPO = "https://github.com/robotics-study/slam_basic"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const MclPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The previous page used a fixed number of particles. With too few, no sample may land near the true pose.
                    With too many, raycasts are wasted once the belief has narrowed. The previous demo showed the second case:
                    at <InlineMath math="t=0"/> the cloud covers two headings, but after the first eastward move hundreds of
                    samples describe a single narrow cluster. <strong>Monte Carlo Localization with KLD-sampling</strong>{" "}
                    keeps the same filter (uniform prior over the declared cell × full heading, bootstrap motion model, beam likelihood, weighted-mean pose estimate) and changes one thing: the number of samples is decided at every step.
                    Samples are drawn <em>one at a time</em>. When a sample falls in a bin that was empty, the required number
                    goes up. Drawing stops once enough samples have been drawn to bound the approximation error{" "}
                    <em>statistically</em>. Only the sample count adapts. The prior is the same as before, so this is still
                    local localization.
                </p>}
                ko={<p>
                    앞 페이지에서는 particle 수를 고정했다. 너무 적으면 true pose 근처에 sample이 하나도 없을 수 있고, 너무 많으면
                    belief가 좁아진 뒤에도 raycast를 낭비한다. 앞의 demo가 두 번째 경우였다. <InlineMath math="t=0"/>에는
                    particle들이 두 heading에 걸쳐 있지만, 첫 동쪽 이동 뒤에는 수백 개의 sample이 좁은 무리 하나를 나타낼 뿐이다.{" "}
                    <strong>KLD-sampling을 쓰는 Monte Carlo Localization</strong>은 같은 필터(선언된 셀 × 전체 heading의 균일
                    prior, bootstrap motion model, 빔 likelihood, 가중 평균)를 그대로 쓰고 한 가지만 바꾼다. sample 수를 스텝마다
                    정하는 것이다. sample은 <em>하나씩</em> 뽑는다. 비어 있던 bin에 sample이 떨어지면 필요한 sample 수가 늘어난다.
                    근사 오차를 <em>통계적으로</em> 보장할 만큼 sample이 모이면 멈춘다. 달라지는 것은 sample 수뿐이고 prior는
                    앞과 같으므로, 여전히 local localization이다.
                </p>}
            />

            <h2>{t("Choosing the Number of Samples", "Sample 수 정하기")}</h2>
            <T
                en={<>
                    <p>
                        A fixed <InlineMath math="N"/> has to be chosen for the worst case. The <em>complexity</em> of the
                        belief, however, changes from step to step. Once the heading ambiguity is resolved, the belief occupies
                        a small region that a few dozen samples describe well enough. To decide what "enough" means, discretize
                        pose space into boxes of size{" "}
                        <InlineMath math="\text{bin}_{xy} \times \text{bin}_{xy} \times \text{bin}_\theta"/> (0.5 m × 0.5 m ×
                        10° here, the size used in Fox's experiments). Let <InlineMath math="p"/> be the true belief discretized
                        over these bins. If <InlineMath math="n"/> samples are drawn i.i.d. from <InlineMath math="p"/>, the bin
                        counts follow a multinomial distribution, and the empirical distribution{" "}
                        <InlineMath math="\hat p"/> is a consistent estimator of <InlineMath math="p"/>. The question becomes:
                        how large must <InlineMath math="n"/> be so that{" "}
                        <InlineMath math="\mathrm{KL}(\hat p \,\|\, p) \le \varepsilon"/> with probability{" "}
                        <InlineMath math="1 - \delta"/>?
                    </p>
                    <p>
                        The next section derives the answer. The required number is{" "}
                        <InlineMath math="\propto 1/(2\varepsilon)"/> and grows with the number of occupied bins{" "}
                        <InlineMath math="k"/>. A belief concentrated in two bins needs tens of samples, and one spread over
                        forty needs hundreds. The filter counts the bins its samples occupy and stops drawing as follows:
                    </p>
                    <BlockMath math="\text{stop when } n \ge n_\chi(k) \;\text{and}\; n \ge n_{\min},\quad\text{or at the hard cap } N_{\max}"/>
                    <p>
                        Two limitations follow. First, the filter does not know <InlineMath math="p"/> or its support. It uses
                        the number of bins its <em>own samples</em> occupy as <InlineMath math="k"/>, and those samples come
                        from the predictive belief, not from the posterior. If the bound is loose, drawing can stop before all
                        relevant bins have been found. Second, the bins are fixed in world coordinates. A cluster that crosses a
                        bin boundary, or the <InlineMath math="\pm\pi"/> heading boundary, occupies more bins and the sample
                        count rises even though the uncertainty did not. The demo shows the second effect.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="N"/>을 고정하려면 최악의 경우에 맞춰야 한다. 그런데 belief의 <em>복잡도</em>는
                        스텝마다 달라진다. heading의 모호성이 풀리면 belief는 좁은 영역에 모이고, sample 수십 개로도 충분히 나타낼
                        수 있다. "충분하다"의 기준을 정하기 위해 pose 공간을{" "}
                        <InlineMath math="\text{bin}_{xy} \times \text{bin}_{xy} \times \text{bin}_\theta"/> 크기의 빈으로
                        나눈다. 여기서는 0.5 m × 0.5 m × 10°이며 Fox의 실험에서 쓴 크기와 같다. true belief를 이 bin 위에서 이산화한
                        분포를 <InlineMath math="p"/>라고 하자. <InlineMath math="p"/>에서 sample <InlineMath math="n"/>개를
                        i.i.d.로 뽑으면 bin별 개수는 multinomial distribution을 따르고, 그 비율로 만든 empirical distribution <InlineMath math="\hat p"/>는{" "}
                        <InlineMath math="p"/>의 consistent estimator이다. 이제 질문은 다음과 같다.{" "}
                        <InlineMath math="\mathrm{KL}(\hat p \,\|\, p) \le \varepsilon"/>이 확률{" "}
                        <InlineMath math="1 - \delta"/>로 성립하려면 <InlineMath math="n"/>이 얼마나 커야 하는가?
                    </p>
                    <p>
                        답은 다음 절에서 유도한다. 필요한 sample 수는 <InlineMath math="\propto 1/(2\varepsilon)"/>이고 점유된 bin의
                        수 <InlineMath math="k"/>가 많을수록 커진다. belief가 bin 두 개에 모여 있으면 수십 개, 마흔 개에 퍼져 있으면
                        수백 개가 필요하다. 필터는 sample이 점유한 bin을 세면서 다음 조건에서 멈춘다.
                    </p>
                    <BlockMath math="\text{stop when } n \ge n_\chi(k) \;\text{and}\; n \ge n_{\min},\quad\text{or at the hard cap } N_{\max}"/>
                    <p>
                        이 방법에는 한계가 두 가지 있다. 첫째, 필터는 <InlineMath math="p"/>도, <InlineMath math="p"/>가 어느
                        bin에 걸쳐 있는지도 모른다. 그래서 <em>자기 sample</em>이 점유한 bin의 수를 <InlineMath math="k"/>로 쓴다.
                        그 sample도 posterior가 아니라 prediction 단계의 belief에서 나온 것이다. 기준이 느슨하면 필요한 bin을 다 찾기 전에 멈출 수
                        있다. 둘째, bin은 world 좌표에 고정되어 있다. particle 무리가 bin 경계나 heading의{" "}
                        <InlineMath math="\pm\pi"/> 경계에 걸치면, 불확실성이 그대로여도 점유된 bin이 늘어 sample 수가 올라간다. 두 번째
                        현상은 demo에서 볼 수 있다.
                    </p>
                </>}
            />

            <h2>{t("Deriving the Sample Size Bound", "Sample size bound 유도")}</h2>
            <T
                en={<>
                    <p>
                        The argument is a likelihood-ratio test. Take <InlineMath math="k"/> occupied bins, counts{" "}
                        <InlineMath math="x_1, \dots, x_k"/> and the true discretized belief{" "}
                        <InlineMath math="p = (p_1, \dots, p_k)"/>. The likelihood of the counts under{" "}
                        <InlineMath math="p"/> is multinomial. Among all distributions <InlineMath math="q"/> on these bins,
                        the maximum-likelihood estimate is the empirical one, <InlineMath math="\hat p_i = x_i/n"/>. The
                        generalized likelihood ratio is therefore:
                    </p>
                    <BlockMath math="\lambda_n = \prod_{i=1}^{k} \left(\frac{\hat p_i}{p_i}\right)^{x_i}
                        \qquad\Longrightarrow\qquad
                        \log \lambda_n = \sum_i x_i \log \frac{\hat p_i}{p_i} = n\,\mathrm{KL}(\hat p \,\|\, p)"/>
                    <p>
                        The last step uses <InlineMath math="x_i = n \hat p_i"/> and the definition of KL:{" "}
                        <InlineMath math="\sum_i x_i \log(\hat p_i / p_i) = n \sum_i \hat p_i \log(\hat p_i / p_i)"/>. When
                        the samples really come from <InlineMath math="p"/>, Wilks' theorem says that twice the log-likelihood
                        ratio converges in distribution to a chi-square whose degrees of freedom equal the number of free
                        parameters. A distribution over <InlineMath math="k"/> bins has <InlineMath math="k - 1"/> of them:
                    </p>
                    <BlockMath math="2 \log \lambda_n = 2 n\,\mathrm{KL}(\hat p \,\|\, p) \;\xrightarrow{\;d\;}\; \chi^2_{k-1}"/>
                    <p>
                        Solving for <InlineMath math="n"/>: if{" "}
                        <InlineMath math="n \ge \chi^2_{k-1,\,1-\delta} / (2\varepsilon)"/>, then approximately{" "}
                        <InlineMath math="P\big(\mathrm{KL}(\hat p \,\|\, p) > \varepsilon\big) \le \delta"/>. The filter
                        applies this condition at every step. With <InlineMath math="\varepsilon = 0.1"/> and{" "}
                        <InlineMath math="1 - \delta = 0.99"/>, a belief in two bins needs 33 samples and one in 41 bins needs
                        319. Fox also used 0.99 for <InlineMath math="1 - \delta"/> and varied{" "}
                        <InlineMath math="\varepsilon"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        유도에는 likelihood ratio test를 쓴다. 점유된 bin이 <InlineMath math="k"/>개이고 bin별 개수가{" "}
                        <InlineMath math="x_1, \dots, x_k"/>, 이산화한 true belief가{" "}
                        <InlineMath math="p = (p_1, \dots, p_k)"/>라고 하자. <InlineMath math="p"/> 아래에서 이 개수가 나올
                        likelihood는 multinomial distribution으로 주어진다. 이 bin 위의 모든 분포 <InlineMath math="q"/> 가운데 likelihood를 최대로 하는 것은
                        empirical distribution <InlineMath math="\hat p_i = x_i/n"/>이다. 따라서 generalized likelihood ratio는 다음과 같다.
                    </p>
                    <BlockMath math="\lambda_n = \prod_{i=1}^{k} \left(\frac{\hat p_i}{p_i}\right)^{x_i}
                        \qquad\Longrightarrow\qquad
                        \log \lambda_n = \sum_i x_i \log \frac{\hat p_i}{p_i} = n\,\mathrm{KL}(\hat p \,\|\, p)"/>
                    <p>
                        마지막 등식은 <InlineMath math="x_i = n \hat p_i"/>와 KL의 정의에서 나온다.{" "}
                        <InlineMath math="\sum_i x_i \log(\hat p_i / p_i) = n \sum_i \hat p_i \log(\hat p_i / p_i)"/>이기
                        때문이다. sample이 실제로 <InlineMath math="p"/>에서 나왔다면, Wilks 정리에 따라 log-likelihood ratio의 두 배는
                        chi-square distribution으로 수렴한다(convergence in distribution). degrees of freedom은 자유 파라미터의 수와 같고, bin <InlineMath math="k"/>개 위의
                        분포에서는 <InlineMath math="k - 1"/>이다.
                    </p>
                    <BlockMath math="2 \log \lambda_n = 2 n\,\mathrm{KL}(\hat p \,\|\, p) \;\xrightarrow{\;d\;}\; \chi^2_{k-1}"/>
                    <p>
                        이를 <InlineMath math="n"/>에 대해 풀면,{" "}
                        <InlineMath math="n \ge \chi^2_{k-1,\,1-\delta} / (2\varepsilon)"/>일 때 근사적으로{" "}
                        <InlineMath math="P\big(\mathrm{KL}(\hat p \,\|\, p) > \varepsilon\big) \le \delta"/>가 성립한다.
                        필터는 스텝마다 이 조건을 적용한다. <InlineMath math="\varepsilon = 0.1"/>,{" "}
                        <InlineMath math="1 - \delta = 0.99"/>이면 belief가 bin 두 개에 있을 때 33개, 41개에 있을 때 319개의 sample이
                        필요하다. Fox의 실험도 <InlineMath math="1 - \delta"/>는 0.99로 두고{" "}
                        <InlineMath math="\varepsilon"/>을 바꿔 가며 비교했다.
                    </p>
                </>}
            />

            <Proof title={t("Proposition (why the log-likelihood ratio is n·KL)", "명제 (log-likelihood ratio가 n·KL인 이유)")}>
                <T
                    en={<p>
                        The multinomial likelihood of counts <InlineMath math="x"/> under{" "}
                        <InlineMath math="q"/> is proportional to <InlineMath math="\prod_i q_i^{x_i}"/>, and the factorial
                        constant cancels in the ratio. The maximum over all <InlineMath math="q"/> on the simplex is attained at{" "}
                        <InlineMath math="\hat p"/>. Substituting <InlineMath math="q = \hat p"/> in the numerator and{" "}
                        <InlineMath math="q = p"/> in the denominator gives{" "}
                        <InlineMath math="\lambda_n = \prod_i (\hat p_i / p_i)^{x_i}"/>, so{" "}
                        <InlineMath math="\log \lambda_n = \sum_i x_i \log(\hat p_i/p_i) = n \sum_i (x_i/n) \log(\hat p_i / p_i) = n\,\mathrm{KL}(\hat p \,\|\, p)"/>.
                        Wilks' theorem applies with degrees of freedom equal to the dimension of the simplex,{" "}
                        <InlineMath math="k - 1"/>. For large <InlineMath math="n"/>, the event{" "}
                        <InlineMath math="\{\mathrm{KL} > \varepsilon\}"/> therefore has probability at most about{" "}
                        <InlineMath math="\delta"/> once{" "}
                        <InlineMath math="2n\varepsilon \ge \chi^2_{k-1,\,1-\delta}"/>. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <InlineMath math="q"/> 아래에서 개수 <InlineMath math="x"/>의 multinomial likelihood는{" "}
                        <InlineMath math="\prod_i q_i^{x_i}"/>에 비례하고, 팩토리얼 상수는 비를 취할 때 약분된다. simplex 위의
                        모든 <InlineMath math="q"/> 가운데 likelihood를 최대로 하는 것은 <InlineMath math="\hat p"/>다. 분자에{" "}
                        <InlineMath math="q = \hat p"/>를, 분모에 <InlineMath math="q = p"/>를 넣으면{" "}
                        <InlineMath math="\lambda_n = \prod_i (\hat p_i / p_i)^{x_i}"/>이고, 따라서{" "}
                        <InlineMath math="\log \lambda_n = \sum_i x_i \log(\hat p_i/p_i) = n \sum_i (x_i/n) \log(\hat p_i / p_i) = n\,\mathrm{KL}(\hat p \,\|\, p)"/>이다.
                        여기에 Wilks 정리를 적용한다. degrees of freedom은 simplex의 차원인 <InlineMath math="k - 1"/>이다. 그러므로{" "}
                        <InlineMath math="n"/>이 충분히 크고{" "}
                        <InlineMath math="2n\varepsilon \ge \chi^2_{k-1,\,1-\delta}"/>이면 사건{" "}
                        <InlineMath math="\{\mathrm{KL} > \varepsilon\}"/>의 확률은 근사적으로 <InlineMath math="\delta"/>{" "}
                        이하다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>

            <h2>{t("The Wilson–Hilferty Approximation", "Wilson–Hilferty 근사")}</h2>
            <T
                en={<>
                    <p>
                        The chi-square quantile has no closed form in general. The implementation uses the cube-root
                        approximation of Wilson &amp; Hilferty (1931), which is accurate enough even for few degrees of
                        freedom:
                    </p>
                    <BlockMath math="n_\chi(k) = \frac{\nu}{2\varepsilon} \left[ \left(1 - \frac{2}{9\nu}\right) + z_q \sqrt{\frac{2}{9\nu}} \right]^{3},\qquad \nu = k - 1,\quad q = 1-\delta"/>
                    <p>
                        Here <InlineMath math="z_q = \Phi^{-1}(1-\delta)"/> is the standard-normal quantile. It is computed once
                        per configuration with Acklam's rational approximation, whose relative error is below{" "}
                        <InlineMath math="1.15 \times 10^{-9}"/>. The approximation is a rational function of{" "}
                        <InlineMath math="\sqrt{-2\log p}"/> in the tails and of <InlineMath math="q = p - 0.5"/> in the
                        center. For <InlineMath math="k \le 1"/> the bound is defined as 0, so a belief in a single bin only
                        has to reach <InlineMath math="n_{\min}"/>. Since the bound is proportional to{" "}
                        <InlineMath math="1/\varepsilon"/>, halving <InlineMath math="\varepsilon"/> doubles it. The bound uses
                        the <em>current</em> <InlineMath math="k"/> and is evaluated after every sample. Whenever a sample
                        enters a new bin, <InlineMath math="k"/> increases and <InlineMath math="n_\chi"/> goes up with it.
                    </p>
                </>}
                ko={<>
                    <p>
                        chi-square quantile은 일반적으로 closed form으로 쓸 수 없다. 구현에서는 Wilson &amp; Hilferty(1931)의 세제곱근
                        근사를 쓴다. degrees of freedom이 작아도 충분히 정확하다.
                    </p>
                    <BlockMath math="n_\chi(k) = \frac{\nu}{2\varepsilon} \left[ \left(1 - \frac{2}{9\nu}\right) + z_q \sqrt{\frac{2}{9\nu}} \right]^{3},\qquad \nu = k - 1,\quad q = 1-\delta"/>
                    <p>
                        <InlineMath math="z_q = \Phi^{-1}(1-\delta)"/>는 표준정규분포의 quantile이다. 설정마다 한 번, Acklam의 유리식
                        근사로 계산하며 상대 오차는 <InlineMath math="1.15 \times 10^{-9}"/> 미만이다. 이 근사는 꼬리에서는{" "}
                        <InlineMath math="\sqrt{-2\log p}"/>의 유리식, 가운데에서는 <InlineMath math="q = p - 0.5"/>의 유리식을
                        쓴다. <InlineMath math="k \le 1"/>이면 필요한 sample 수를 0으로 정의한다. belief가 bin 하나에 모여 있으면{" "}
                        <InlineMath math="n_{\min}"/>만 채우면 된다는 뜻이다. 필요한 sample 수는{" "}
                        <InlineMath math="1/\varepsilon"/>에 비례하므로 <InlineMath math="\varepsilon"/>을 반으로 줄이면 두
                        배가 된다. 이 값은 sample을 뽑을 때마다 <em>현재</em> <InlineMath math="k"/>로 계산한다. sample이 새로운 bin에
                        들어가면 <InlineMath math="k"/>가 커지고 <InlineMath math="n_\chi"/>도 함께 커진다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The motion model, the likelihood and the pose estimate are the same as on the previous page. The difference is that
                    resampling, moving and weighting happen inside one loop that draws samples until the stopping rule holds.
                </p>}
                ko={<p>
                    motion model, likelihood, 추정값 계산은 앞 페이지와 같다. 다른 점은 resampling, 이동, weight 계산을 루프 하나 안에서
                    sample 단위로 수행하고, 정지 조건을 만족할 때까지 sample을 뽑는다는 것이다.
                </p>}
            />
            <Pseudocode code={`init(t = 0): for i = 1..N_max:
      x^i ← ox + (col₀ + u₁)·res          # the declared start cell, uniform inside it
      y^i ← oy + (h − 1 − row₀ + u₂)·res
      θ^i ← u₃·2π − π                      # heading: everything from −π to π
      w^i ← 1/N_max                        # fixed size here; the count adapts from t = 1

kld_update(u, z₁ … z_K):                   # every step after the first
    points ← (r, β) per scan point, in order; k ← 0; n ← 0; seen ← ∅; n_chi ← +∞
    loop one sample at a time:
        u₁ ~ U(0,1); walk the old cumulative weights → ancestor x_old  # multinomial resampling
        ε ~ N(0, diag(σ_xy², σ_θ²));  x_new ← x_old ⊕ (u + ε)          # same motion model as before
        ll ← Σ_beams −½·((r − raycast(x_new, θ+β)) / σ_r)²             # miss → sentinel
        key ← (⌊x/bin_xy⌋, ⌊y/bin_xy⌋, ⌊θ/bin_θ⌋);  key ∉ seen → add it, k ← k + 1
        n ← n + 1
        if n ≥ n_min: n_chi ← (k−1)/(2ε) · ((1 − 2/(9(k−1))) + z_q·√(2/(9(k−1))))³   # 0 if k ≤ 1
        stop when (n ≥ n_chi and n ≥ n_min) or n ≥ N_max
    w^i ← exp(ll^i − m)/Σ                  # old weights were used up by the ancestor draw

estimate: unchanged from the particle_filter page (weighted mean, circular heading, population std)`}/>
            <T
                en={<ol>
                    <li><strong>The prior has a fixed size.</strong> At{" "}
                        <InlineMath math="t=0"/>, <InlineMath math="N_{\max}"/> particles are drawn uniformly over the declared
                        cell × full heading. The count starts to adapt at the next step.</li>
                    <li><strong>Samples are drawn one at a time.</strong> The bin key{" "}
                        <InlineMath math="(\lfloor x/\text{bin}_{xy}\rfloor, \lfloor y/\text{bin}_{xy}\rfloor, \lfloor \theta/\text{bin}_\theta\rfloor)"/>
                        {" "}of each sample can raise <InlineMath math="k"/> and with it the required number, so the count cannot
                        be fixed in advance. Ancestors are chosen by ordinary multinomial resampling (one uniform draw against
                        the cumulative weights, advancing while it is <InlineMath math="\gt;"/> the running sum). KLD-sampling
                        only decides <em>when</em> to stop.</li>
                    <li><strong>The stopping rule has a lower and an upper limit.</strong> At least{" "}
                        <InlineMath math="n \ge n_{\min}"/> samples are drawn (default 10), and never more than{" "}
                        <InlineMath math="N_{\max}"/>. When the required number exceeds{" "}
                        <InlineMath math="N_{\max}"/>, computation time takes priority and the error bound no longer holds.</li>
                    <li><strong>Output.</strong> The pose with its standard deviations, followed by the particles{" "}
                        ([x, y, θ, w] each) of the same step. The length of that list is{" "}
                        <InlineMath math="n(t)"/>.</li>
                </ol>}
                ko={<ol>
                    <li><strong>prior의 sample 수는 고정이다.</strong> <InlineMath math="t=0"/>에서는{" "}
                        <InlineMath math="N_{\max}"/>개를 선언된 셀 × 전체 heading에서 균일하게 뽑는다. sample 수는 다음 스텝부터
                        조절된다.</li>
                    <li><strong>sample은 하나씩 뽑는다.</strong> 각 sample의 bin 키{" "}
                        <InlineMath math="(\lfloor x/\text{bin}_{xy}\rfloor, \lfloor y/\text{bin}_{xy}\rfloor, \lfloor \theta/\text{bin}_\theta\rfloor)"/>가{" "}
                        <InlineMath math="k"/>를 올리면 필요한 sample 수도 늘어나므로, 개수를 미리 정할 수 없다. ancestor는 보통의
                        multinomial resampling으로 고른다. 균일 난수 하나가 누적합보다 크면(<InlineMath math="\gt;"/>) 다음 particle로
                        넘어가는 방식이다. KLD-sampling은 <em>언제</em> 멈출지만 정한다.</li>
                    <li><strong>sample 수에는 하한과 상한이 있다.</strong> 최소한 <InlineMath math="n \ge n_{\min}"/>이 될 때까지
                        뽑고(기본값 10), <InlineMath math="N_{\max}"/>을 넘지는 않는다. 필요한 수가{" "}
                        <InlineMath math="N_{\max}"/>보다 크면 계산 시간을 우선하는 셈이며, 이때 오차 보장은 성립하지 않는다.</li>
                    <li><strong>출력.</strong> pose와 표준편차를 먼저 내보내고, 같은 스텝의 particle 목록(particle마다{" "}
                        [x, y, θ, w])을 이어서 내보낸다. 이 목록의 길이가 <InlineMath math="n(t)"/>다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The sandbox below runs the estimator in your browser. Watch the number of particles,{" "}
                        <InlineMath math="n(t)"/>. At <InlineMath math="t=0"/> it is the full 800, with both headings present
                        (427 particles face east). At <InlineMath math="t=1"/> the samples occupy{" "}
                        <InlineMath math="k=41"/> bins and drawing stops at 319. The west-facing group then disappears,{" "}
                        <InlineMath math="k"/> falls to 2, and most later steps use{" "}
                        <InlineMath math="\lceil n_\chi(2)\rceil = 33"/> samples, about 4% of the maximum. During the U-turn the
                        cluster crosses position bins and the <InlineMath math="\pm\pi"/> boundary. In three of those steps{" "}
                        <InlineMath math="k"/> rises to 4, 5 and 3, and the count goes to 57, 67 and 47 before returning to 33.
                    </p>
                    <p>
                        <code>ate_rmse</code> is about 0.052 here and about 0.057 for the particle filter with 500 particles on
                        the same scenario. The accuracy is similar with roughly 15 times fewer samples in most steps, because in
                        this scenario the broad <InlineMath math="\sigma_r"/> limits the accuracy (on the order of{" "}
                        <InlineMath math="\sigma_r/\sqrt{m}"/> for <InlineMath math="m"/> informative beams), not the number of
                        samples. The large <code>rpe_rmse</code> ≈ 1.05 again comes from the heading jump when the west-facing
                        group disappears. Try the <code>epsilon</code> chip. At <InlineMath math="\varepsilon = 0.01"/> every
                        bound becomes ten times larger (33 → 330 for <InlineMath math="k=2"/>). If <code>max_particles</code> is
                        also set to 200, nearly every step stops at the cap and the error bound does not hold.
                    </p>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 이 추정기를 브라우저에서 실행한다. particle 수 <InlineMath math="n(t)"/>의 변화를 볼 수 있다.{" "}
                        <InlineMath math="t=0"/>에는 최대치인 800개이고 두 방향이 모두 남아 있다(동쪽을 보는 particle이 427개).{" "}
                        <InlineMath math="t=1"/>에서는 sample이 <InlineMath math="k=41"/>개의 bin을 점유해 319개에서 멈춘다. 이후
                        서쪽을 보는 무리가 사라지면 <InlineMath math="k"/>가 2로 줄고, 대부분의 스텝에서{" "}
                        <InlineMath math="\lceil n_\chi(2)\rceil = 33"/>개만 뽑는다. 최대치의 약 4%다. U턴하는 동안에는 particle
                        무리가 위치 bin의 경계와 <InlineMath math="\pm\pi"/> 경계를 지난다. 그중 세 스텝에서{" "}
                        <InlineMath math="k"/>가 4, 5, 3으로 늘어 sample 수도 57, 67, 47이 되었다가 다시 33으로 돌아온다.
                    </p>
                    <p>
                        <code>ate_rmse</code>는 약 0.052다. 같은 시나리오에서 particle 500개를 쓴 particle filter는 약 0.057이었다.
                        대부분의 스텝에서 sample을 약 15분의 1만 쓰고도 정확도가 비슷하다. 이 시나리오에서 정확도를 제한하는 것은
                        sample 수가 아니라 넓게 잡은 <InlineMath math="\sigma_r"/>이기 때문이다(유효한 빔이{" "}
                        <InlineMath math="m"/>개일 때 대략 <InlineMath math="\sigma_r/\sqrt{m}"/> 수준).{" "}
                        <code>rpe_rmse</code>가 ≈ 1.05로 큰 것은 앞 페이지와 마찬가지로 서쪽을 보는 무리가 사라질 때 추정
                        heading이 크게 바뀌기 때문이다. <code>epsilon</code> 칩을 <InlineMath math="\varepsilon = 0.01"/>로 바꾸면
                        필요한 sample 수가 모두 열 배가 된다(<InlineMath math="k=2"/>에서 33 → 330). 여기에{" "}
                        <code>max_particles</code>까지 200으로 낮추면 거의 모든 스텝이 상한에서 멈추고, 오차 보장은 성립하지
                        않는다.
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "corridor03_drift"}]}
                run={runMcl}
                params={{x0: 4.25, y0: 1.75, epsilon: 0.1, delta: 0.01, bin_xy: 0.5, bin_theta: 0.17453292519943295, n_min: 10, max_particles: 800, range_max: 2.5, sigma_range: 0.3, sigma_xy: 0.05, sigma_theta: 0.05, seed: 42}}
                chips={[{key: "epsilon", values: [0.1, 0.01]}, {key: "max_particles", values: [800, 200]}]}
                label={t(
                    "MCL with KLD-sampling: the number of particles drops to 33 once the heading is resolved and rises briefly during the U-turn.",
                    "KLD-sampling MCL: 방향이 정해지면 particle 수가 33개로 줄고, U턴하는 동안 잠시 늘어난다.",
                )}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    These are the repository's Python and C++ sources. Both draw random numbers in the same order from the same
                    generator, so the same seed gives the same samples and the same counts. The sandbox above runs a TypeScript
                    version of the same algorithm. The normal quantile <InlineMath math="z_q"/> is computed in{" "}
                    <code>stats.py</code>. The seed comes from the scenario. The simulator and the filter use the same value but
                    separate random streams.
                </p>}
                ko={<p>
                    저장소의 Python·C++ 소스다. 두 구현은 같은 난수 생성기에서 같은 순서로 난수를 뽑으므로, 시드가 같으면 sample과
                    sample 수도 같다. 위 sandbox는 같은 알고리즘을 TypeScript로 옮긴 것이다. 정규분포 quantile{" "}
                    <InlineMath math="z_q"/>는 <code>stats.py</code>에서 계산한다. 시드는 시나리오에서 가져온다. 시뮬레이터와 필터는
                    시드 값만 공유하고 난수 스트림은 따로 쓴다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/slam/filtering/mcl.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/slam/filtering/mcl.py`,
                            },
                            {
                                name: "python/slam/core/stats.py",
                                code: pyStats,
                                href: `${REPO}/blob/main/python/slam/core/stats.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/slam/filtering/mcl.hpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/include/slam/filtering/mcl.hpp`,
                            },
                            {
                                name: "cpp/src/filtering/mcl.cpp",
                                code: cppSrc,
                                href: `${REPO}/blob/main/cpp/src/filtering/mcl.cpp`,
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
                    D. Fox, W. Burgard, F. Dellaert, S. Thrun,{" "}
                    <a href="https://aaai.org/papers/050-aaai99-050-monte-carlo-localization-efficient-position-estimation-for-mobile-robots/"
                       target="_blank" rel="noopener noreferrer">
                        <em>Monte Carlo Localization: Efficient Position Estimation for Mobile Robots</em>
                    </a>,
                    Proc. AAAI, 1999 — the particle filter applied to robot localization.
                </li>
                <li>
                    D. Fox,{" "}
                    <a href="https://journals.sagepub.com/doi/10.1177/0278364903022012001" target="_blank"
                       rel="noopener noreferrer">
                        <em>Adapting the Sample Size in Particle Filters Through KLD-Sampling</em>
                    </a>,
                    Int. J. Robotics Research 22(12):985–1003, 2003 — the likelihood-ratio argument, the{" "}
                    <InlineMath math="\chi^2_{k-1}"/> bound, and the bin size (50 cm × 50 cm × 10°) used on this page.
                </li>
                <li>
                    E. B. Wilson, M. M. Hilferty,{" "}
                    <a href="https://www.pnas.org/doi/10.1073/pnas.17.12.684" target="_blank" rel="noopener noreferrer">
                        <em>The distribution of chi-square</em>
                    </a>,
                    Proc. National Academy of Sciences 17(12):684–688, 1931 — the cube-root approximation of the chi-square
                    distribution.
                </li>
                <li>
                    P. J. Acklam,{" "}
                    <a href="https://web.archive.org/web/20151030215612/http://home.online.no/~pjacklam/notes/invnorm/"
                       target="_blank" rel="noopener noreferrer">
                        <em>An algorithm for computing the inverse normal cumulative distribution function</em>
                    </a>
                    {" "}(archived) — the rational approximation used for{" "}
                    <InlineMath math="z_q = \Phi^{-1}(1-\delta)"/>.
                </li>
                <li>
                    S. Thrun, W. Burgard, D. Fox,{" "}
                    <a href="https://mitpress.mit.edu/9780262201629/probabilistic-robotics" target="_blank"
                       rel="noopener noreferrer">
                        <em>Probabilistic Robotics</em>
                    </a>,
                    MIT Press, 2005 — Ch. 8: KLD-sampling MCL, including{" "}
                    <InlineMath math="n_{\min}"/> and the Wilson–Hilferty form of the bound.
                </li>
            </ol>
        </>
    )
}

export default MclPage
