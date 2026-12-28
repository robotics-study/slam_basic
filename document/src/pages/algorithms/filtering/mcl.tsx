import {T, useTr} from "../../../libs/i18n";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import {SandboxScene} from "../../../components/panels/Sandbox";
import {runMcl} from "../../../libs/algorithms/mcl";
import pyImpl from "../../../../../python/slam/filtering/mcl.py?raw";
import pyStats from "../../../../../python/slam/core/stats.py?raw";
import cppImpl from "../../../../../cpp/include/slam/filtering/mcl.hpp?raw";
import cppSrc from "../../../../../cpp/src/filtering/mcl.cpp?raw";

const REPO = "https://github.com/robotics-study/slam_basic"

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

            <T
                en={<>
                    <p>
                        <strong>Given</strong> are a map, the odometry <InlineMath math="u_t"/> and the scans{" "}
                        <InlineMath math="z_t"/>. <strong>Sought</strong> is the belief over the pose{" "}
                        <InlineMath math="(x, y, \theta)"/>. Three versions of the problem are distinguished by what
                        is known at the start. In <em>position tracking</em> the start pose is known up to a small
                        error. In <em>global localization</em> the robot may be anywhere on the map. In the{" "}
                        <em>kidnapped robot problem</em> a well-localized robot is moved without being told, so the
                        filter is certain and wrong. This page derives the two models that every version needs, then
                        the choice of the number of samples, and at the end what has to be added for the second and
                        third version.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주어지는 것</strong>은 지도, odometry <InlineMath math="u_t"/>, 스캔 <InlineMath math="z_t"/>다.{" "}
                        <strong>구하는 것</strong>은 pose <InlineMath math="(x, y, \theta)"/>의 belief다. 처음에 무엇을 아는지에 따라 문제를
                        세 가지로 나눈다. <em>position tracking</em>에서는 start pose를 작은 오차 안에서 안다.{" "}
                        <em>global localization</em>에서는 로봇이 지도의 어디에나 있을 수 있다. <em>kidnapped robot problem</em>에서는 위치를
                        잘 알던 로봇이 자기도 모르게 옮겨진다. 필터는 확신하고 있지만 틀린 상태다. 이 페이지에서는 세 경우에 모두 필요한 두 모델을 먼저 다루고, 이어서 sample 수를
                        정하는 방법을 유도한다. 둘째와 셋째 경우에 더 필요한 것은 마지막에 설명한다.
                    </p>
                </>}
            />

            <h2>{t("Sampling the Motion Model", "Motion model에서 sampling하기")}</h2>
            <T
                en={<>
                    <p>
                        A particle filter never evaluates the density of the motion model. It only has to draw from
                        it. The implementation perturbs the measured displacement in the robot frame and composes it
                        with the pose of the particle:
                    </p>
                </>}
                ko={<>
                    <p>
                        particle filter는 motion model의 확률밀도를 계산하지 않는다. 그 분포에서 뽑기만 하면 된다. 이 구현은 robot frame에서 측정한 이동량에
                        노이즈를 더하고, 그것을 particle의 pose에 합성한다.
                    </p>
                </>}
            />
            <BlockMath math="x_t^{i} = x_{t-1}^{i} \oplus (u_t + \varepsilon^{i}), \qquad \varepsilon^{i} \sim \mathcal N\bigl(0,\ \mathrm{diag}(\sigma_{xy}^2, \sigma_{xy}^2, \sigma_\theta^2)\bigr)"/>
            <Terms items={[
                ["x_t^{i}", <T en={<>pose of particle <InlineMath math="i"/> at time <InlineMath math="t"/></>} ko={<>시각 <InlineMath math="t"/>의 particle <InlineMath math="i"/>의 pose</>}/>],
                ["u_t", <T en={<>the measured displacement <InlineMath math="(dx, dy, d\theta)"/> in the robot frame</>} ko={<>robot frame에서 측정한 이동량 <InlineMath math="(dx, dy, d\theta)"/></>}/>],
                ["\\varepsilon^{i}", t("noise drawn separately for every particle", "particle마다 따로 뽑는 노이즈")],
                ["\\oplus", t("pose composition: the displacement is rotated by the heading of the particle before it is added", "pose의 합성. 이동량을 particle의 heading만큼 돌려서 더한다")],
            ]}/>
            <T
                en={<>
                    <p>
                        Each step is Gaussian, but after several steps the distribution is not. Every particle travels
                        along its own heading, so the cloud bends into an arc around the start. After{" "}
                        <InlineMath math="n"/> steps of length <InlineMath math="s"/> without scans, the lateral
                        standard deviation for small angles is
                    </p>
                </>}
                ko={<>
                    <p>
                        한 스텝의 노이즈는 Gaussian이지만 여러 스텝이 지난 뒤의 분포는 그렇지 않다. particle마다 자기 heading을 따라 가므로 전체가 출발점 둘레로 휘어진
                        호 모양이 된다. 스캔 없이 길이 <InlineMath math="s"/>인 스텝을 <InlineMath math="n"/>번 움직였을 때, 각도가 작으면 옆 방향
                        표준편차는 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="\sigma_\perp = \sqrt{s^2\sigma_\theta^2\,\frac{(n-1)\,n\,(2n-1)}{6} + n\,\sigma_{xy}^2}"/>
            <Terms items={[
                ["\\sigma_\\perp", t("new term: standard deviation of the position across the direction of travel", "새로 추가된 항. 진행 방향에 수직인 위치의 표준편차")],
                ["s,\\ n", t("step length (m) and number of steps", "스텝 길이(m)와 스텝 수")],
                ["\\sigma_{xy},\\ \\sigma_\\theta", t("standard deviations of the motion noise per step", "스텝마다 더하는 motion noise의 표준편차")],
            ]}/>
            <T
                en={<>
                    <p>
                        The first term collects the heading noise: the noise of a step is carried along all later
                        steps. For <InlineMath math="n = 10"/>, <InlineMath math="s = 0.5"/> m and{" "}
                        <InlineMath math="\sigma_{xy} = \sigma_\theta = 0.05"/> the formula gives 0.451 m, and a
                        simulation with the same model gives 0.447 m. The noise of the filter should be somewhat
                        larger than that of the real odometry. If it is smaller, no particle follows the true motion.
                        If it is much larger, many particles are wasted.
                    </p>
                </>}
                ko={<>
                    <p>
                        첫 항은 heading 노이즈의 누적이다. 한 스텝의 노이즈가 이후의 모든 스텝을 따라 이어지기 때문이다. <InlineMath math="n = 10"/>,{" "}
                        <InlineMath math="s = 0.5"/> m, <InlineMath math="\sigma_{xy} = \sigma_\theta = 0.05"/>이면 식의
                        값은 0.451 m이고, 같은 모델로 시뮬레이션한 값은 0.447 m다. 필터의 노이즈는 실제 odometry의 노이즈보다 조금 크게 잡는 편이 좋다. 더 작으면 실제
                        움직임을 따라가는 particle이 없고, 훨씬 크면 많은 particle이 낭비된다.
                    </p>
                </>}
            />

            <h2>{t("Measurement Models for a Range Scan", "Range 스캔의 measurement model")}</h2>
            <T
                en={<>
                    <p>
                        The weight of a particle is the likelihood of the scan at its pose. The beams are treated as
                        independent given the pose and the map, so the likelihood is a product over beams. Two models
                        for one beam are in common use.
                    </p>
                    <p>
                        <strong>Beam model.</strong> The expected range <InlineMath math="e"/> is found by raycasting
                        in the map, and the measured range <InlineMath math="r"/> is compared with it. A Gaussian
                        alone is too strict, because real readings have other causes than range noise. The model in{" "}
                        <em>Probabilistic Robotics</em> (Ch. 6) mixes four densities:
                    </p>
                </>}
                ko={<>
                    <p>
                        particle의 weight는 그 pose에서 스캔이 나올 likelihood다. pose와 지도가 주어지면 빔들이 서로 독립이라고 보므로 likelihood는
                        빔마다의 곱이 된다. 빔 하나에 대해 흔히 쓰는 모델은 두 가지다.
                    </p>
                    <p>
                        <strong>Beam model.</strong> 지도에서 raycast로 예상 거리 <InlineMath math="e"/>를 구하고 측정한 거리{" "}
                        <InlineMath math="r"/>과 비교한다. Gaussian만으로는 너무 엄격하다. 실제 측정값에는 거리 노이즈 말고도 다른 원인이 있기 때문이다.{" "}
                        <em>Probabilistic Robotics</em> 6장의 모델은 네 가지 밀도를 섞는다.
                    </p>
                </>}
            />
            <BlockMath math="p(r \mid x, m) = z_{hit}\,\mathcal N(r;\, e, \sigma_r^2) + z_{short}\,\frac{\lambda e^{-\lambda r}}{1 - e^{-\lambda e}}\,\mathbf 1[r \le e] + z_{max}\,\mathbf 1[r = r_{max}] + z_{rand}\,\frac{1}{r_{max}}"/>
            <Terms items={[
                ["e", <T en={<>new term: range expected at pose <InlineMath math="x"/> in the map <InlineMath math="m"/>, from raycasting</>} ko={<>새로 추가된 항. 지도 <InlineMath math="m"/>의 pose <InlineMath math="x"/>에서 raycast로 구한 예상 거리</>}/>],
                ["z_{hit},\\ z_{short},\\ z_{max},\\ z_{rand}", <T en={<>new term: mixture weights, which sum to 1. The third belongs to a point mass at <InlineMath math="r_{max}"/>, the reading returned when nothing is hit</>} ko={<>새로 추가된 항. mixing weight. 합이 1이다. 셋째는 아무것도 맞지 않았을 때 나오는 값 <InlineMath math="r_{max}"/>에 놓인 point mass의 weight다</>}/>],
                ["\\lambda", t("new term: rate of unexpected obstacles in front of the wall, such as people", "새로 추가된 항. 사람처럼 벽 앞에 예상치 못한 장애물이 나타나는 비율")],
                ["\\sigma_r,\\ r_{max}", t("standard deviation of the range noise and maximum range (m)", "거리 노이즈의 표준편차와 최대 측정 거리(m)")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> Let <InlineMath math="e = 4"/> m,{" "}
                        <InlineMath math="\sigma_r = 0.3"/> m, <InlineMath math="r_{max} = 6.5"/> m,{" "}
                        <InlineMath math="\lambda = 0.5"/> and weights 0.8, 0.1, 0.05, 0.05.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> <InlineMath math="e = 4"/> m, <InlineMath math="\sigma_r = 0.3"/> m,{" "}
                        <InlineMath math="r_{max} = 6.5"/> m, <InlineMath math="\lambda = 0.5"/>이고 weight는 0.8, 0.1,
                        0.05, 0.05라고 하자.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th><InlineMath math="r"/> (m)</th>
                    <th><T en={<>mixture <InlineMath math="p"/></>} ko={<>혼합 <InlineMath math="p"/></>}/></th>
                    <th><InlineMath math="\ln p"/></th>
                    <th><T en={<>Gaussian only, <InlineMath math="\ln p"/></>} ko={<>Gaussian만, <InlineMath math="\ln p"/></>}/></th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>4.1</td>
                    <td>1.014</td>
                    <td>0.01</td>
                    <td>0.23</td>
                </tr>
                <tr>
                    <td>{t("2.0 (a person in the way)", "2.0 (사람에 가림)")}</td>
                    <td>0.0290</td>
                    <td>−3.54</td>
                    <td>−21.9</td>
                </tr>
                <tr>
                    <td>{t("6.0 (behind the wall)", "6.0 (벽 뒤쪽)")}</td>
                    <td>0.0077</td>
                    <td>−4.87</td>
                    <td>−21.9</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        With the Gaussian alone, one blocked beam costs the true pose a factor of about{" "}
                        <InlineMath math="e^{22}"/> against a wrong pose that happens to predict 2.0 m. The mixture
                        limits the loss to about <InlineMath math="e^{3.6}"/>.
                    </p>
                    <p>
                        <strong>Likelihood-field model.</strong> The end point of the beam is transformed into the
                        map, and only its distance to the nearest obstacle matters:
                    </p>
                </>}
                ko={<>
                    <p>
                        Gaussian만 쓰면 빔 하나가 가려졌을 때 true pose의 weight가, 우연히 2.0 m를 예측한 틀린 pose에 비해 약{" "}
                        <InlineMath math="e^{22}"/>배 작아진다. 혼합 모델에서는 이 손해가 약 <InlineMath math="e^{3.6}"/>배로 제한된다.
                    </p>
                    <p>
                        <strong>Likelihood-field model.</strong> 빔의 끝점을 지도로 옮기고, 가장 가까운 장애물까지의 거리만 본다.
                    </p>
                </>}
            />
            <BlockMath math="p(r, \beta \mid x, m) = z_{hit}\,\mathcal N\bigl(d(x \oplus (r\cos\beta, r\sin\beta));\ 0, \sigma^2\bigr) + \frac{z_{rand}}{r_{max}}"/>
            <Terms items={[
                ["d(\\cdot)", t("new term: distance from a point to the nearest occupied cell, computed once for the whole map and stored", "새로 추가된 항. 한 점에서 가장 가까운 occupied cell까지의 거리. 지도 전체에 대해 한 번 계산해 저장해 둔다")],
                ["r,\\ \\beta", t("range and bearing of the beam", "빔의 거리와 bearing")],
                ["\\sigma", t("new term: width of the band around obstacles in which an end point is considered plausible (m)", "새로 추가된 항. 끝점이 그럴듯하다고 보는, 장애물 둘레 띠의 폭(m)")],
            ]}/>
            <T
                en={<>
                    <p>
                        The lookup replaces a raycast, so a beam costs <InlineMath math="O(1)"/>. The result also
                        varies smoothly with the pose, while the raycast range jumps when a ray slips past an edge. On
                        the other hand the model ignores what lies between the robot and the end point, so it accepts
                        readings that pass through walls, and it is not a probability density over ranges.
                    </p>
                    <p>
                        This page uses the Gaussian part of the beam model with a large <InlineMath math="\sigma_r"/>.
                        The simulator produces neither people nor random readings, so the other components are not
                        needed. In both models neighboring beams are not really independent, because they share map
                        errors. Common countermeasures are to use every tenth beam or so, or to raise the likelihood
                        to a power below 1.
                    </p>
                </>}
                ko={<>
                    <p>
                        raycast 대신 표를 한 번 읽으므로 빔 하나의 비용이 <InlineMath math="O(1)"/>이다. raycast 거리는 광선이 모서리를 벗어나는 순간
                        불연속으로 바뀌지만, 이 값은 pose에 따라 매끄럽게 변한다. 반면 로봇과 끝점 사이에 무엇이 있는지는 보지 않으므로 벽을 통과한 측정도 받아들이고, 거리에 대한
                        확률밀도도 아니다.
                    </p>
                    <p>
                        이 페이지에서는 beam model의 Gaussian 항만 쓰고 <InlineMath math="\sigma_r"/>을 크게 잡는다. 시뮬레이터에는 사람도 무작위
                        측정값도 없으므로 나머지 항이 필요 없다. 두 모델에서 이웃한 빔들은 지도 오차를 공유하므로 실제로는 독립이 아니다. 열 개에 하나 정도로 빔을 솎아 쓰거나
                        likelihood를 1보다 작은 수로 거듭제곱하는 방법을 흔히 쓴다.
                    </p>
                </>}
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
                    <Terms items={[
                        ["n,\\ n_{\\min},\\ N_{\\max}", "number of samples drawn so far, its lower limit and its upper limit"],
                        ["n_\\chi(k)", <>new term: number of samples required for <InlineMath math="k"/> occupied bins, derived in the next section</>],
                        ["k", "new term: number of bins that contain at least one sample"],
                    ]}/>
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
                    <Terms items={[
                        ["n,\\ n_{\\min},\\ N_{\\max}", "지금까지 뽑은 sample 수, 하한, 상한"],
                        ["n_\\chi(k)", <>새로 추가된 항. 점유된 bin이 <InlineMath math="k"/>개일 때 필요한 sample 수. 다음 절에서 유도한다</>],
                        ["k", "새로 추가된 항. sample이 하나라도 들어 있는 bin의 수"],
                    ]}/>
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
                    <Terms items={[
                        ["\\lambda_n", "new term: likelihood ratio of the empirical distribution against the true one"],
                        ["x_i,\\ \\hat p_i,\\ p_i", <>count, empirical probability and true probability of bin <InlineMath math="i"/></>],
                        ["\\mathrm{KL}(\\hat p \\,\\|\\, p)", <>new term: Kullback–Leibler divergence <InlineMath math="\sum_i \hat p_i\log(\hat p_i/p_i)"/></>],
                    ]}/>
                    <p>
                        The last step uses <InlineMath math="x_i = n \hat p_i"/> and the definition of KL:{" "}
                        <InlineMath math="\sum_i x_i \log(\hat p_i / p_i) = n \sum_i \hat p_i \log(\hat p_i / p_i)"/>. When
                        the samples really come from <InlineMath math="p"/>, Wilks' theorem says that twice the log-likelihood
                        ratio converges in distribution to a chi-square whose degrees of freedom equal the number of free
                        parameters. A distribution over <InlineMath math="k"/> bins has <InlineMath math="k - 1"/> of them:
                    </p>
                    <BlockMath math="2 \log \lambda_n = 2 n\,\mathrm{KL}(\hat p \,\|\, p) \;\xrightarrow{\;d\;}\; \chi^2_{k-1}"/>
                    <Terms items={[
                        ["\\chi^2_{k-1}", <>new term: chi-square distribution with <InlineMath math="k - 1"/> degrees of freedom</>],
                        ["n,\\ \\lambda_n", "number of samples and the likelihood ratio above"],
                    ]}/>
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
                    <Terms items={[
                        ["\\lambda_n", "새로 추가된 항. empirical distribution과 실제 분포의 likelihood 비"],
                        ["x_i,\\ \\hat p_i,\\ p_i", <>bin <InlineMath math="i"/>의 개수, 경험적 확률, 실제 확률</>],
                        ["\\mathrm{KL}(\\hat p \\,\\|\\, p)", <>새로 추가된 항. Kullback–Leibler divergence <InlineMath math="\sum_i \hat p_i\log(\hat p_i/p_i)"/></>],
                    ]}/>
                    <p>
                        마지막 등식은 <InlineMath math="x_i = n \hat p_i"/>와 KL의 정의에서 나온다.{" "}
                        <InlineMath math="\sum_i x_i \log(\hat p_i / p_i) = n \sum_i \hat p_i \log(\hat p_i / p_i)"/>이기
                        때문이다. sample이 실제로 <InlineMath math="p"/>에서 나왔다면, Wilks 정리에 따라 log-likelihood ratio의 두 배는
                        chi-square distribution으로 수렴한다(convergence in distribution). degrees of freedom은 자유 파라미터의 수와 같고, bin <InlineMath math="k"/>개 위의
                        분포에서는 <InlineMath math="k - 1"/>이다.
                    </p>
                    <BlockMath math="2 \log \lambda_n = 2 n\,\mathrm{KL}(\hat p \,\|\, p) \;\xrightarrow{\;d\;}\; \chi^2_{k-1}"/>
                    <Terms items={[
                        ["\\chi^2_{k-1}", <>새로 추가된 항. degrees of freedom이 <InlineMath math="k - 1"/>인 chi-square distribution</>],
                        ["n,\\ \\lambda_n", "sample 수와 위에서 정의한 likelihood 비"],
                    ]}/>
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

            <Proof title={t("Proposition (why 2n·KL is chi-square distributed)", "명제 (2n·KL이 chi-square distribution을 따르는 이유)")}>
                <T
                    en={<>
                        <p>
                            Wilks' theorem can be checked directly in this case. Let{" "}
                            <InlineMath math="d_i = x_i - np_i"/>, so that <InlineMath math="\sum_i d_i = 0"/>. Expand{" "}
                            <InlineMath math="\log(x_i/(np_i)) = \log(1 + d_i/(np_i))"/> to second order:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            이 경우에는 Wilks 정리를 직접 확인할 수 있다. <InlineMath math="d_i = x_i - np_i"/>라고 하면{" "}
                            <InlineMath math="\sum_i d_i = 0"/>이다.{" "}
                            <InlineMath math="\log(x_i/(np_i)) = \log(1 + d_i/(np_i))"/>를 이차항까지 전개한다.
                        </p>
                    </>}
                />
                <BlockMath math="2n\,\mathrm{KL} = 2\sum_i (np_i + d_i)\left(\frac{d_i}{np_i} - \frac{d_i^2}{2n^2p_i^2} + \cdots\right) \approx 2\sum_i d_i + \sum_i \frac{d_i^2}{np_i} = \sum_i \frac{(x_i - np_i)^2}{np_i}"/>
                <Terms items={[
                    ["d_i", <T en={<>deviation of the count of bin <InlineMath math="i"/> from its expected value</>} ko={<>bin <InlineMath math="i"/>의 개수가 기댓값에서 벗어난 양</>}/>],
                    ["x_i,\\ p_i,\\ n", <T en={<>count and true probability of bin <InlineMath math="i"/>, and number of samples</>} ko={<>bin <InlineMath math="i"/>의 개수와 실제 확률, sample 수</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            The right side is Pearson's statistic. The vector with entries{" "}
                            <InlineMath math="d_i/\sqrt{np_i}"/> has mean zero and covariance{" "}
                            <InlineMath math="I - \sqrt p\sqrt p^\top"/>, where <InlineMath math="\sqrt p"/> has the
                            entries <InlineMath math="\sqrt{p_i}"/> and length 1. This matrix is a projection of rank{" "}
                            <InlineMath math="k - 1"/>. By the central limit theorem the vector becomes Gaussian for
                            large <InlineMath math="n"/>, and the squared length of a Gaussian vector with such a
                            covariance is the sum of <InlineMath math="k - 1"/> squared independent standard normal
                            variables, which is the definition of <InlineMath math="\chi^2_{k-1}"/>.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            For example, for two bins with <InlineMath math="p = (0.5, 0.5)"/> and counts{" "}
                            <InlineMath math="(20, 13)"/> the exact value is{" "}
                            <InlineMath math="2n\,\mathrm{KL} = 1.496"/> and Pearson's statistic is 1.485.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            우변은 Pearson의 통계량이다. 성분이 <InlineMath math="d_i/\sqrt{np_i}"/>인 벡터는 평균이 0이고 covariance가{" "}
                            <InlineMath math="I - \sqrt p\sqrt p^\top"/>이다. <InlineMath math="\sqrt p"/>는 성분이{" "}
                            <InlineMath math="\sqrt{p_i}"/>이고 길이가 1인 벡터이므로, 이 행렬은 rank가 <InlineMath math="k - 1"/>인
                            projection이다. central limit theorem에 따라 <InlineMath math="n"/>이 크면 이 벡터는 Gaussian에 가까워진다.
                            covariance가 이런 projection인 Gaussian 벡터의 길이 제곱은 서로 독립인 표준정규 변수 <InlineMath math="k - 1"/>개의
                            제곱합이고, 이것이 <InlineMath math="\chi^2_{k-1}"/>의 정의다. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            예를 들어 bin이 두 개, <InlineMath math="p = (0.5, 0.5)"/>, 개수가 <InlineMath math="(20, 13)"/>이면
                            정확한 값은 <InlineMath math="2n\,\mathrm{KL} = 1.496"/>이고 Pearson의 통계량은 1.485다.
                        </p>
                    </>}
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
                    <Terms items={[
                        ["\\nu", "new term: degrees of freedom, one less than the number of occupied bins"],
                        ["z_q", <>new term: quantile of the standard normal distribution, 2.326 for <InlineMath math="\delta = 0.01"/></>],
                        ["\\varepsilon,\\ \\delta", "allowed KL divergence and allowed probability of exceeding it"],
                    ]}/>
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
                    <Terms items={[
                        ["\\nu", "새로 추가된 항. degrees of freedom. 점유된 bin의 수보다 하나 작다"],
                        ["z_q", <>새로 추가된 항. 표준정규분포의 quantile. <InlineMath math="\delta = 0.01"/>이면 2.326이다</>],
                        ["\\varepsilon,\\ \\delta", "허용하는 KL divergence와 이를 넘을 확률의 허용값"],
                    ]}/>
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

            <T
                en={<>
                    <p>
                        The table compares the approximation with the exact quantile for{" "}
                        <InlineMath math="\varepsilon = 0.1"/> and <InlineMath math="\delta = 0.01"/>. The error is
                        below 1% for two bins and vanishes as <InlineMath math="k"/> grows.
                    </p>
                </>}
                ko={<>
                    <p>
                        표는 <InlineMath math="\varepsilon = 0.1"/>, <InlineMath math="\delta = 0.01"/>에서 근사값을 정확한
                        quantile과 비교한 것이다. bin이 두 개일 때도 오차가 1%보다 작고, <InlineMath math="k"/>가 커지면 거의 없어진다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th><InlineMath math="k"/></th>
                    <th>2</th>
                    <th>3</th>
                    <th>5</th>
                    <th>10</th>
                    <th>41</th>
                    <th>100</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td><InlineMath math="n_\chi(k)"/></td>
                    <td>32.9</td>
                    <td>46.1</td>
                    <td>66.5</td>
                    <td>108.5</td>
                    <td>318.6</td>
                    <td>673.3</td>
                </tr>
                <tr>
                    <td><InlineMath math="\chi^2_{k-1,\,0.99}/(2\varepsilon)"/></td>
                    <td>33.2</td>
                    <td>46.1</td>
                    <td>66.4</td>
                    <td>108.3</td>
                    <td>318.5</td>
                    <td>673.2</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The chi-square limit itself is also an approximation, since <InlineMath math="n"/> is finite.
                        Drawing repeatedly from a uniform distribution with the prescribed number of samples, the KL
                        divergence exceeded 0.1 in 0.9% of the trials for <InlineMath math="k = 2"/>, 1.1% for{" "}
                        <InlineMath math="k = 5"/> and 1.4% for <InlineMath math="k = 41"/>, close to the intended 1%.
                        In the filter the guarantee is weaker, because <InlineMath math="k"/> is estimated from the
                        same samples.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="n"/>이 유한하므로 chi-square 극한 자체도 근사다. 균일 분포에서 정해진 수만큼 sample을 뽑는 실험을 되풀이했을 때 KL
                        divergence가 0.1을 넘은 비율은 <InlineMath math="k = 2"/>에서 0.9%, <InlineMath math="k = 5"/>에서 1.1%,{" "}
                        <InlineMath math="k = 41"/>에서 1.4%로, 목표인 1%에 가까웠다. 필터에서는 <InlineMath math="k"/>를 같은 sample로
                        추정하므로 보장이 이보다 약하다.
                    </p>
                </>}
            />

            <h2>{t("Global Localization and the Kidnapped Robot", "Global localization과 kidnapped robot")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Global localization.</strong> With a uniform prior over the whole map, the first
                        condition for success is that at least one particle starts near the true pose. If the
                        acceptable region has the fraction <InlineMath math="v"/> of the volume of pose space,{" "}
                        <InlineMath math="N"/> independent samples all miss it with probability{" "}
                        <InlineMath math="(1 - v)^N"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>Global localization.</strong> 지도 전체에 균일한 prior로 시작하면, 우선 particle이 적어도 하나는 true pose
                        근처에서 출발해야 한다. 받아들일 수 있는 영역이 pose 공간 부피에서 차지하는 비율이 <InlineMath math="v"/>이면, 독립인 sample{" "}
                        <InlineMath math="N"/>개가 모두 빗나갈 확률은 <InlineMath math="(1 - v)^N"/>이다.
                    </p>
                </>}
            />
            <BlockMath math="1 - (1 - v)^N \ge 1 - \alpha \quad\Longleftrightarrow\quad N \ge \frac{\ln\alpha}{\ln(1 - v)} \approx \frac{\ln(1/\alpha)}{v}"/>
            <Terms items={[
                ["v", t("new term: fraction of the pose space that counts as close enough", "새로 추가된 항. pose 공간에서 충분히 가깝다고 볼 영역의 비율")],
                ["\\alpha", t("new term: allowed probability that no particle starts there", "새로 추가된 항. 그 영역에서 출발하는 particle이 하나도 없을 확률의 허용값")],
                ["N", t("number of particles", "particle 수")],
            ]}/>
            <T
                en={<>
                    <p>
                        For a map of 20 × 10 m and a region of 0.5 m × 0.5 m × 10°,{" "}
                        <InlineMath math="v = 2.5/72000 = 3.5\cdot10^{-5}"/>. For <InlineMath math="\alpha = 0.01"/>{" "}
                        this requires about 133,000 particles. KLD-sampling arrives at a similar number: if all 28,800
                        bins of this size are occupied, the bound is about 147,000. Once the belief has contracted to
                        a few bins, a few dozen samples are enough. This large ratio between the beginning and the
                        rest of a run is the case for which adaptive sample sizes were developed. The demo on this
                        page avoids the problem with a prior restricted to one cell.
                    </p>
                    <p>
                        <strong>Kidnapped robot.</strong> After convergence all particles are in one place. If the
                        robot is moved elsewhere, no particle is there, and resampling only copies existing
                        hypotheses. Recovery requires new hypotheses. A simple method adds particles drawn uniformly
                        from the map, in a proportion that rises when the measurements fit badly.{" "}
                        <em>Probabilistic Robotics</em> (Ch. 8) measures this with two running averages of the mean
                        likelihood of the particles:
                    </p>
                </>}
                ko={<>
                    <p>
                        20 × 10 m 지도에서 0.5 m × 0.5 m × 10° 영역이면{" "}
                        <InlineMath math="v = 2.5/72000 = 3.5\cdot10^{-5}"/>이다. <InlineMath math="\alpha = 0.01"/>이면
                        particle이 약 133,000개 필요하다. KLD-sampling도 비슷한 수를 요구한다. 이 크기의 bin 28,800개가 모두 점유되면 bound는 약
                        147,000이다. belief가 bin 몇 개로 줄어든 뒤에는 sample 수십 개로 충분하다. 처음과 나머지의 차이가 이렇게 크기 때문에 sample 수를 조절하는
                        방법이 나왔다. 이 페이지의 demo는 prior를 셀 하나로 제한해 이 문제를 피한다.
                    </p>
                    <p>
                        <strong>Kidnapped robot.</strong> 수렴한 뒤에는 모든 particle이 한곳에 모여 있다. 로봇이 다른 곳으로 옮겨지면 그곳에는
                        particle이 없고, resampling은 이미 있는 가설을 복사할 뿐이다. 회복하려면 새로운 가설이 필요하다. 간단한 방법은 지도에서 균일하게 뽑은
                        particle을 섞는 것이며, 측정이 잘 맞지 않을수록 그 비율을 높인다. <em>Probabilistic Robotics</em> 8장은 particle들의 평균
                        likelihood에 대한 두 가지 이동 평균으로 이를 판단한다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} w_{slow} \leftarrow w_{slow} + \alpha_{slow}(\bar w - w_{slow}), \quad w_{fast} \leftarrow w_{fast} + \alpha_{fast}(\bar w - w_{fast}), \\[6pt] p_{inject} = \max\!\left(0,\ 1 - \frac{w_{fast}}{w_{slow}}\right) \end{gathered}"/>
            <Terms items={[
                ["\\bar w", t("new term: mean likelihood of the current scan over all particles, before normalization", "새로 추가된 항. 정규화하기 전, 현재 스캔에 대한 모든 particle의 평균 likelihood")],
                ["w_{slow},\\ w_{fast}", <T en={<>new term: long-term and short-term average of <InlineMath math="\bar w"/>, with rates <InlineMath math="0 \le \alpha_{slow} \ll \alpha_{fast}"/></>} ko={<>새로 추가된 항. <InlineMath math="\bar w"/>의 장기 평균과 단기 평균. 비율은 <InlineMath math="0 \le \alpha_{slow} \ll \alpha_{fast}"/>이다</>}/>],
                ["p_{inject}", t("new term: probability with which a particle is replaced by one drawn uniformly from the map", "새로 추가된 항. particle을 지도에서 균일하게 뽑은 것으로 바꿀 확률")],
            ]}/>
            <T
                en={<>
                    <p>
                        With <InlineMath math="\alpha_{slow} = 0.01"/>, <InlineMath math="\alpha_{fast} = 0.1"/> and a
                        mean likelihood that falls from 1 to 0.2 and stays there, five steps give{" "}
                        <InlineMath math="w_{fast} = 0.672"/> and <InlineMath math="w_{slow} = 0.961"/>, so 30% of the
                        particles are injected. The comparison with a long-term average matters: a scan that is hard
                        to explain everywhere, such as one in a crowd, lowers both averages in time and the injection
                        ends. Thrun et al. (2001) follow another route and draw part of the particles from the
                        measurement itself, weighting them with the motion model. The estimator on this page does
                        neither. If it loses the true pose, it cannot recover.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="\alpha_{slow} = 0.01"/>, <InlineMath math="\alpha_{fast} = 0.1"/>이고 평균
                        likelihood가 1에서 0.2로 떨어져 유지된다면, 다섯 스텝 뒤 <InlineMath math="w_{fast} = 0.672"/>,{" "}
                        <InlineMath math="w_{slow} = 0.961"/>이므로 particle의 30%를 새로 넣는다. 장기 평균과 비교하는 데에는 이유가 있다. 사람이 많은
                        곳처럼 어디에서도 설명하기 어려운 스캔이 이어지면 두 평균이 함께 낮아지고 주입이 멈춘다. Thrun et al.(2001)은 다른 방법으로, particle 일부를
                        측정에서 직접 뽑고 motion model로 weight를 준다. 이 페이지의 추정기는 어느 쪽도 하지 않는다. true pose를 한번 잃으면 회복하지 못한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Cost.</strong> A step with <InlineMath math="n(t)"/> samples and{" "}
                            <InlineMath math="K"/> beams costs <InlineMath math="O(n(t)\,K)"/> raycasts, and each
                            raycast is proportional to the number of cells it crosses. Choosing an ancestor walks the
                            old cumulative weights, which adds <InlineMath math="O(n(t)\,n(t-1))"/> simple operations.
                            A binary search would reduce this to <InlineMath math="O(n(t)\log n(t-1))"/>. The set of
                            occupied bins is a hash set with <InlineMath math="O(1)"/> per sample.
                        </li>
                        <li>
                            <strong>Bins.</strong> Halving all three bin sizes multiplies the number of occupied bins
                            by up to 8, and the number of samples grows almost in proportion. The bins should be about
                            as large as the accuracy needed.
                        </li>
                        <li>
                            <strong>Choice of ε and δ.</strong> The bound is proportional to{" "}
                            <InlineMath math="1/\varepsilon"/>, but depends on <InlineMath math="\delta"/> only
                            through the quantile. For <InlineMath math="k = 2"/>, going from{" "}
                            <InlineMath math="\delta = 0.05"/> to <InlineMath math="0.01"/> raises{" "}
                            <InlineMath math="\chi^2_1"/> from 3.84 to 6.63.
                        </li>
                        <li>
                            <strong>Repeatability.</strong> The number of raycasts, and thus the computing time,
                            varies between steps. A real-time system uses <InlineMath math="N_{\max}"/> to limit it.
                        </li>
                        <li>
                            <strong>What is not guaranteed.</strong> The bound concerns the distance between the
                            samples and the distribution from which they are drawn. It does not cover errors of the
                            motion model, the map or the likelihood, or a prior that excludes the true pose.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>비용.</strong> sample이 <InlineMath math="n(t)"/>개, 빔이 <InlineMath math="K"/>개인 스텝의
                            비용은 raycast <InlineMath math="O(n(t)\,K)"/>번이고, raycast 하나는 지나는 셀 수에 비례한다. ancestor를 고를 때
                            이전 weight의 누적합을 처음부터 따라가므로 간단한 연산이 <InlineMath math="O(n(t)\,n(t-1))"/>번 더해진다. 이진 탐색을 쓰면{" "}
                            <InlineMath math="O(n(t)\log n(t-1))"/>로 줄어든다. 점유된 bin은 hash set으로 관리하므로 sample마다{" "}
                            <InlineMath math="O(1)"/>이다.
                        </li>
                        <li>
                            <strong>Bin.</strong> 세 방향의 bin 크기를 모두 반으로 줄이면 점유된 bin이 최대 여덟 배가 되고 sample 수도 거의 비례해 늘어난다.
                            bin은 필요한 정확도와 비슷한 크기로 잡는다.
                        </li>
                        <li>
                            <strong>ε과 δ 정하기.</strong> bound는 <InlineMath math="1/\varepsilon"/>에 비례하지만{" "}
                            <InlineMath math="\delta"/>에는 quantile을 통해서만 의존한다. <InlineMath math="k = 2"/>에서{" "}
                            <InlineMath math="\delta"/>를 0.05에서 0.01로 줄이면 <InlineMath math="\chi^2_1"/>이 3.84에서 6.63으로
                            커진다.
                        </li>
                        <li>
                            <strong>계산 시간.</strong> raycast 횟수가 스텝마다 달라지므로 계산 시간도 달라진다. 실시간 시스템에서는{" "}
                            <InlineMath math="N_{\max}"/>로 이를 제한한다.
                        </li>
                        <li>
                            <strong>보장하지 않는 것.</strong> bound는 sample과 그 sample을 뽑은 분포 사이의 거리에 관한 것이다. motion model,
                            지도, likelihood의 오차나 true pose를 제외한 prior는 다루지 않는다.
                        </li>
                    </ul>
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
                        the cumulative weights, advancing while it is <InlineMath math=">"/> the running sum). KLD-sampling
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
                        multinomial resampling으로 고른다. 균일 난수 하나가 누적합보다 크면(<InlineMath math=">"/>) 다음 particle로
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
                <li>
                    S. Thrun, D. Fox, W. Burgard, F. Dellaert,{" "}
                    <a href="https://doi.org/10.1016/S0004-3702(01)00069-8" target="_blank" rel="noopener noreferrer">
                        <em>Robust Monte Carlo Localization for Mobile Robots</em>
                    </a>,
                    Artificial Intelligence 128(1–2):99–141, 2001 — global localization, the kidnapped robot, and
                    particles drawn from the measurement.
                </li>
                <li>
                    S. S. Wilks,{" "}
                    <a href="https://doi.org/10.1214/aoms/1177732360" target="_blank" rel="noopener noreferrer">
                        <em>The Large-Sample Distribution of the Likelihood Ratio for Testing Composite Hypotheses</em>
                    </a>,
                    Annals of Mathematical Statistics 9(1):60–62, 1938 — the chi-square limit used in the derivation.
                </li>
            </ol>
        </>
    )
}

export default MclPage
