import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {inWorker} from "../../../libs/graphEngines";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import {SandboxScene} from "../../../components/panels/Sandbox";
import pyImpl from "../../../../../python/slam/filter_based/gmapping.py?raw";
import cppImpl from "../../../../../cpp/src/filter_based/gmapping.cpp?raw";
import cppHeader from "../../../../../cpp/include/slam/filter_based/gmapping.hpp?raw";

const PSEUDOCODE = `function Update(odometry u_t, scan z_t):
    for i = 1..M:
        x' = x_{t-1}^i (+) u_t
        x_hat = argmax p(z_t | m^i, x) p(x | x_{t-1}^i, u_t)   # 1
        if fewer than half of the beams match at x_hat:       # 2
            draw x_t^i from the motion model
            w^i = w^i * p(z_t | m^i, x_t^i)
        else:
            for each lattice point x_j around x_hat:          # 3
                q_j = p(z_t | m^i, x_j) p(x_j | x_{t-1}^i, u_t)
            eta = s_x s_y s_theta * sum of q_j
            mu, Sigma = mean and covariance of x_j weighted by q_j
            draw x_t^i from N(mu, Sigma)                      # 4
            w^i = w^i * eta
        m^i = m^i with the scan z_t added at x_t^i            # 5
    normalize the weights
    if N_eff < M / 2: resample                                # 6`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

// 엔진이 0.5초 가까이 걸리므로 worker에서 돌린다.
const runLive = inWorker("gmapping")

const GMappingPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    GMapping (Grisetti, Stachniss &amp; Burgard, 2007) is a Rao-Blackwellized particle filter in which every
                    particle carries its own occupancy grid. It needs no landmarks and works on raw laser scans. Since every
                    particle costs a whole map, the method aims at few particles: it draws the new pose from a distribution
                    that already contains the current scan, and it resamples only when the weights have become uneven.
                </p>}
                ko={<p>
                    GMapping(Grisetti, Stachniss &amp; Burgard, 2007)은 particle마다 occupancy grid를 하나씩 갖는 Rao-Blackwellized particle
                    filter다. landmark가 필요 없고 레이저 스캔을 그대로 쓴다. particle 하나에 지도가 하나씩 필요하므로 particle 수를 줄이는 것이 중요하다. 그래서 현재 스캔까지
                    반영한 분포에서 새 pose를 뽑고, weight가 고르지 않을 때만 resampling한다.
                </p>}
            />

            <h2>{t("A Grid Map for Every Particle", "Particle마다 가진 grid map")}</h2>
            <T
                en={<p>
                    <strong>Given</strong> are odometry <InlineMath math="u_{1:t}"/> and laser scans{" "}
                    <InlineMath math="z_{1:t}"/>. <strong>Sought</strong> is the posterior of the trajectory and the map. It
                    factorizes as on the page <PageLink slug="fastslam_1"/>, with an occupancy grid in place of the
                    landmarks:
                </p>}
                ko={<p>
                    <strong>주어진 것</strong>은 odometry <InlineMath math="u_{1:t}"/>와 레이저 스캔 <InlineMath math="z_{1:t}"/>다.{" "}
                    <strong>구하는 것</strong>은 trajectory와 지도의 posterior다. <PageLink slug="fastslam_1"/> 페이지에서와 같이 분해되며, landmark 자리에
                    occupancy grid가 들어간다.
                </p>}
            />
            <BlockMath math="p(x_{1:t}, m \mid z_{1:t}, u_{1:t}) = p(m \mid x_{1:t}, z_{1:t})\; p(x_{1:t} \mid z_{1:t}, u_{1:t})"/>
            <Terms items={[
                ["x_{1:t},\\ m", t("trajectory and occupancy grid", "trajectory와 occupancy grid")],
                ["p(m \\mid x_{1:t}, z_{1:t})", <T en={<>map for a known trajectory. The page <PageLink slug="grid_mapping"/> computes it cell by cell</>} ko={<>trajectory를 알 때의 지도. <PageLink slug="grid_mapping"/> 페이지의 방법으로 셀마다 계산한다</>}/>],
                ["p(x_{1:t} \\mid z_{1:t}, u_{1:t})", t("posterior of the trajectory, represented by particles", "trajectory의 posterior. particle로 나타낸다")],
            ]}/>
            <T
                en={<p>
                    A particle therefore consists of a trajectory, a weight and the map that this trajectory
                    produces. Besides its log-odds, every cell stores the mean of the end points that fell into it. The mean
                    tells where inside the cell the surface is, so a scan can be matched more finely than the cell size of
                    0.25 m used here.
                </p>}
                ko={<p>
                    따라서 particle은 trajectory, weight, 그리고 그 trajectory로 만든 지도로 이루어진다. 셀에는 log-odds와 함께 그 셀에 떨어진 끝점들의 평균을 저장한다. 평균은 표면이
                    셀 안의 어디에 있는지 알려 주므로, 여기서 쓰는 0.25 m 셀보다 세밀하게 스캔을 맞출 수 있다.
                </p>}
            />

            <h2>{t("Likelihood of a Scan in an Unfinished Map", "만드는 중인 지도에서의 스캔 likelihood")}</h2>
            <T
                en={<p>
                    The particle needs <InlineMath math="p(z_t \mid m, x)"/>, the likelihood of the scan if the robot were at{" "}
                    <InlineMath math="x"/>. As in the likelihood field of the page <PageLink slug="range_models"/>, each end
                    point is compared with the nearest obstacle. That page computes the distances for a whole known map in
                    advance. Here the map changes with every scan and differs between particles, so the nearest wall is
                    searched only in the 3 × 3 cells around the end point:
                </p>}
                ko={<p>
                    particle마다 로봇이 <InlineMath math="x"/>에 있을 때의 스캔 likelihood <InlineMath math="p(z_t \mid m, x)"/>가 필요하다.{" "}
                    <PageLink slug="range_models"/> 페이지의 likelihood field처럼 끝점을 가장 가까운 장애물과 비교한다. 그 페이지에서는 아는 지도 전체의 거리를 미리
                    계산한다. 여기서는 지도가 스캔마다 바뀌고 particle마다 다르므로, 끝점 주위의 3 × 3 셀에서만 가장 가까운 벽을 찾는다.
                </p>}
            />
            <BlockMath math="\log p(z \mid m, x) = -\frac{1}{2\sigma^2}\sum_{k=1}^{K} \min\bigl(d_k(x)^2,\ \delta^2\bigr) + \text{const}"/>
            <Terms items={[
                ["K", t("number of beams that returned an echo", "echo가 돌아온 빔의 수")],
                ["d_k(x)", <T en={<>distance between the end point of beam <InlineMath math="k"/>, placed in the world with the pose <InlineMath math="x"/>, and the nearest wall of the map</>} ko={<>pose <InlineMath math="x"/>로 world에 옮긴 빔 <InlineMath math="k"/>의 끝점과 지도에서 가장 가까운 벽의 거리</>}/>],
                ["\\sigma", t("standard deviation of the distance, 0.1 m here. It covers the range noise and the error of the map", "거리의 표준편차. 여기서는 0.1 m이며, 거리 노이즈와 지도의 오차를 함께 나타낸다")],
                ["\\delta", t("largest distance that counts, one cell. An end point in unexplored space costs this much and not more", "최대 거리. 셀 하나의 크기다. 아직 탐색하지 않은 곳에 떨어진 끝점의 비용은 여기서 멈춘다")],
            ]}/>
            <T
                en={<p>
                    A wall is drawn as straight segments between the mean points of neighboring occupied cells. If the single
                    points were used instead, a wall would be a row of dots, and the likelihood would hold the robot in place
                    along the wall although the scan says nothing about that direction. In a test with ten noise
                    seeds the segments lowered the average position error from 0.22 m to 0.17 m.
                </p>}
                ko={<p>
                    벽은 이웃한 occupied cell의 평균점을 이은 선분으로 나타낸다. 점을 그대로 쓰면 벽이 점의 줄이 된다. 그러면 스캔이 벽을 따라가는 방향의 위치를 알려 주지 못하는데도
                    likelihood가 그 방향으로 로봇을 붙잡는다. 노이즈 시드 10개로 비교했을 때 선분을 쓰면 평균 위치 오차가 0.22 m에서 0.17 m로 줄었다.
                </p>}
            />

            <h2>{t("The Improved Proposal", "개선한 proposal distribution")}</h2>
            <T
                en={<p>
                    <PageLink slug="fastslam_1"/> draws the new pose from the motion model and corrects with the weight. A laser
                    scan is far more accurate than odometry, so most of these samples land where the scan does not fit. The
                    page <PageLink slug="particle_filter"/> shows that the best proposal given the previous particle also
                    conditions on <InlineMath math="z_t"/>. With the map of the particle and Bayes' rule it is
                </p>}
                ko={<p>
                    <PageLink slug="fastslam_1"/>에서는 새 pose를 motion model에서 뽑고 weight로 보정한다. 레이저 스캔은 odometry보다 훨씬 정확하므로, 이렇게 뽑은 sample은
                    대부분 스캔과 맞지 않는 곳에 놓인다. <PageLink slug="particle_filter"/> 페이지에서 보았듯이 직전 particle이 주어졌을 때 가장 좋은 proposal은{" "}
                    <InlineMath math="z_t"/>까지 조건으로 둔 분포다. particle의 지도와 Bayes' rule을 쓰면 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} p(x_t \mid m_{t-1}^i, x_{t-1}^i, z_t, u_t) &= \frac{p(z_t \mid m_{t-1}^i, x_t)\; p(x_t \mid x_{t-1}^i, u_t)}{\eta^i} \\ \eta^i &= \int p(z_t \mid m_{t-1}^i, x)\; p(x \mid x_{t-1}^i, u_t)\, dx \end{aligned}"/>
            <Terms items={[
                ["x_{t-1}^i,\\ m_{t-1}^i", <T en={<>previous pose and map of particle <InlineMath math="i"/></>} ko={<>particle <InlineMath math="i"/>의 직전 pose와 지도</>}/>],
                ["p(z_t \\mid m_{t-1}^i, x)", t("likelihood of the scan, from the previous section", "앞 절의 스캔 likelihood")],
                ["p(x \\mid x_{t-1}^i, u_t)", <T en={<>motion model: the odometry <InlineMath math="u_t"/> plus Gaussian noise</>} ko={<>motion model. odometry <InlineMath math="u_t"/>에 Gaussian noise를 더한 것</>}/>],
                ["\\eta^i", <T en={<>new term: normalizer, equal to <InlineMath math="p(z_t \mid m_{t-1}^i, x_{t-1}^i, u_t)"/></>} ko={<>새로 추가된 항. normalizer. <InlineMath math="p(z_t \mid m_{t-1}^i, x_{t-1}^i, u_t)"/>와 같다</>}/>],
            ]}/>
            <T
                en={<p>
                    The weight is multiplied by target over proposal, in which everything but the normalizer cancels:
                </p>}
                ko={<p>weight에는 target을 proposal로 나눈 값을 곱한다. normalizer만 남고 모두 약분된다.</p>}
            />
            <BlockMath math="w_t^i = w_{t-1}^i\, \frac{p(z_t \mid m_{t-1}^i, x_t^i)\; p(x_t^i \mid x_{t-1}^i, u_t)}{p(x_t^i \mid m_{t-1}^i, x_{t-1}^i, z_t, u_t)} = w_{t-1}^i\, \eta^i"/>
            <Terms items={[
                ["w_t^i", <T en={<>weight of particle <InlineMath math="i"/> before normalization</>} ko={<>정규화하기 전 particle <InlineMath math="i"/>의 weight</>}/>],
                ["x_t^i", t("pose drawn from the proposal", "proposal에서 뽑은 pose")],
                ["\\eta^i", t("normalizer of the proposal", "proposal의 normalizer")],
            ]}/>
            <T
                en={<>
                    <p>
                        The product has no closed form, because the likelihood depends on the map. Grisetti et al. approximate
                        it by a Gaussian around its mode. A scan matcher first finds the mode{" "}
                        <InlineMath math="\hat x"/>, and then the product is evaluated at points{" "}
                        <InlineMath math="x_j"/> around it. The points here form a 5 × 5 × 5 lattice in{" "}
                        <InlineMath math="(x, y, \theta)"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        likelihood가 지도에 의존하므로 이 곱은 closed form이 없다. Grisetti 등은 mode 주위의 Gaussian으로 근사한다. 먼저 scan matcher로 mode{" "}
                        <InlineMath math="\hat x"/>를 찾고, 그 주위의 점 <InlineMath math="x_j"/>에서 곱을 계산한다. 여기서는{" "}
                        <InlineMath math="(x, y, \theta)"/>의 5 × 5 × 5 lattice를 쓴다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{aligned} q_j &= p(z_t \mid m_{t-1}^i, x_j)\; p(x_j \mid x_{t-1}^i, u_t), \qquad \eta^i \approx s_x s_y s_\theta \sum_j q_j \\ \mu^i &= \frac{\sum_j q_j\, x_j}{\sum_j q_j} \\ \Sigma^i &= \frac{\sum_j q_j\,(x_j - \mu^i)(x_j - \mu^i)^\top}{\sum_j q_j} + \tfrac{1}{12}\operatorname{diag}(s_x^2, s_y^2, s_\theta^2) \end{aligned}"/>
            <Terms items={[
                ["x_j", <T en={<>new term: lattice point, the mode <InlineMath math="\hat x"/> moved by a multiple of the spacing along each axis</>} ko={<>새로 추가된 항. lattice의 점. mode <InlineMath math="\hat x"/>에서 축마다 간격의 배수만큼 옮긴 pose</>}/>],
                ["q_j", t("new term: value of the product at this point", "새로 추가된 항. 그 점에서 계산한 곱")],
                ["\\eta^i", t("the integral as a sum over the lattice times the volume of a lattice cell", "적분을 합으로 바꾼 값. lattice의 합에 한 칸의 부피를 곱한다")],
                ["\\mu^i,\\ \\Sigma^i", t("mean and covariance of the Gaussian from which the pose is drawn", "pose를 뽑을 Gaussian의 mean과 covariance")],
                ["s_x, s_y, s_\\theta", <T en={<>new term: spacing, 0.03 m, 0.03 m and 0.005 rad. A point stands for an interval of width <InlineMath math="s"/>, and a uniform distribution on it has the variance <InlineMath math="s^2/12"/></>} ko={<>새로 추가된 항. 간격. 0.03 m, 0.03 m, 0.005 rad이다. 점 하나가 너비 <InlineMath math="s"/>인 구간을 대표하며, 그 구간에서 균일한 분포의 분산이 <InlineMath math="s^2/12"/>다</>}/>],
            ]}/>
            <T
                en={<p>
                    The shape of <InlineMath math="\Sigma^i"/> follows the surroundings. At the corners of the demo track the
                    standard deviation is about 0.02 m in both directions. Halfway along a side, where the scan sees only
                    walls parallel to the motion, it is 0.036 m along the walls and 0.015 m across them. Along the walls the
                    pose is then determined mostly by the odometry, with <InlineMath math="\sigma_{xy} = 0.05"/> m, and by the
                    part of the block that is still in range.
                </p>}
                ko={<p>
                    <InlineMath math="\Sigma^i"/>의 모양은 주변 환경에 따라 달라진다. 데모 경로의 모서리에서는 표준편차가 두 방향 모두 0.02 m쯤이다. 변의 가운데에서는 진행 방향과 나란한 벽만
                    보이므로, 벽을 따라가는 방향은 0.036 m, 벽에 수직인 방향은 0.015 m다. 이때 벽을 따라가는 방향의 위치는 주로{" "}
                    <InlineMath math="\sigma_{xy} = 0.05"/> m인 odometry와 아직 보이는 블록의 일부가 정한다.
                </p>}
            />

            <h2>{t("An Example in One Dimension", "1차원 예제")}</h2>
            <T
                en={<p>
                    A robot drives toward a wall that the map places at 3.00 m. Two beams both measure 1.96 m, so the scan fits
                    best at <InlineMath math="x = 1.04"/>. The motion noise is <InlineMath math="\sigma_u = 0.05"/> and{" "}
                    <InlineMath math="\sigma = 0.1"/>. Odometry puts particle A at 1.00 and particle B at 0.90. For A the
                    logarithm of the product and its mode are
                </p>}
                ko={<p>
                    로봇이 벽을 향해 달린다. 지도에서 벽은 3.00 m에 있다. 빔 두 개가 모두 1.96 m를 측정했으므로 스캔은 <InlineMath math="x = 1.04"/>에서 가장 잘 맞는다. motion
                    noise는 <InlineMath math="\sigma_u = 0.05"/>, <InlineMath math="\sigma = 0.1"/>이다. odometry로 예측한 위치는 particle A가 1.00,
                    particle B가 0.90이다. A에 대한 곱의 로그와 mode는 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \log q(x) &= -\tfrac12\Bigl(\frac{(x - 1.00)^2}{0.05^2} + 2\,\frac{(x - 1.04)^2}{0.1^2}\Bigr) \\ \hat x_A &= \frac{400\cdot 1.00 + 200\cdot 1.04}{600} = 1.0133, \qquad \log q(\hat x_A) = -0.1067 \end{aligned}"/>
            <Terms items={[
                ["400,\\ 200", <T en={<>information of the odometry, <InlineMath math="1/0.05^2"/>, and of the two beams, <InlineMath math="2/0.1^2"/></>} ko={<>odometry의 information <InlineMath math="1/0.05^2"/>과 두 빔의 information <InlineMath math="2/0.1^2"/></>}/>],
                ["\\hat x_A", t("mode of the product for particle A", "particle A에서 곱의 mode")],
                ["q", t("product of likelihood and motion model, without constant factors", "likelihood와 motion model의 곱. 상수는 뺐다")],
            ]}/>
            <T
                en={<p>
                    On the lattice with spacing 0.03 m the values relative to the mode are{" "}
                    <InlineMath math="e^{-300\cdot 0.03^2} = 0.763"/> and <InlineMath math="e^{-300\cdot 0.06^2} = 0.340"/> on
                    each side:
                </p>}
                ko={<p>
                    간격이 0.03 m인 lattice에서 mode를 기준으로 한 값은 양쪽이 같으며 <InlineMath math="e^{-300\cdot 0.03^2} = 0.763"/>과{" "}
                    <InlineMath math="e^{-300\cdot 0.06^2} = 0.340"/>이다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \eta_A &= e^{-0.1067}\,(1 + 2\cdot 0.763 + 2\cdot 0.340) = 0.899 \cdot 3.206 = 2.88 \\ \Sigma_A &= \frac{2\cdot 0.763\cdot 0.03^2 + 2\cdot 0.340\cdot 0.06^2}{3.206} + \frac{0.03^2}{12} = 0.00127 = 0.036^2 \end{aligned}"/>
            <Terms items={[
                ["\\eta_A", t("sum for particle A. The volume and the constant factors are the same for both particles and are left out here", "particle A의 합. 한 칸의 부피와 상수는 두 particle에서 같으므로 여기서는 뺐다")],
                ["\\Sigma_A", <T en={<>variance of its proposal. The exact value is <InlineMath math="1/600 = 0.041^2"/>, a little larger because the lattice ends at 0.06 m</>} ko={<>A의 proposal의 분산. 정확한 값은 <InlineMath math="1/600 = 0.041^2"/>이다. lattice가 0.06 m에서 끝나므로 조금 작게 나온다</>}/>],
            ]}/>
            <T
                en={<p>
                    Particle B has its mode at 0.947 with <InlineMath math="\log q = -1.307"/> and the same relative values, so{" "}
                    <InlineMath math="\eta_B = 0.868"/>. Starting from equal weights, the normalized weights are 0.769 and 0.231,
                    and <InlineMath math="N_{\text{eff}} = 1/(0.769^2 + 0.231^2) = 1.55"/>. The weights compare the predictions
                    of the two particles with the scan. They do not depend on the random numbers of this step.
                </p>}
                ko={<p>
                    particle B의 mode는 0.947이고 <InlineMath math="\log q = -1.307"/>이다. mode를 기준으로 한 값은 A와 같으므로{" "}
                    <InlineMath math="\eta_B = 0.868"/>이다. 두 weight가 같았다면 정규화한 weight는 0.769와 0.231이 되고,{" "}
                    <InlineMath math="N_{\text{eff}} = 1/(0.769^2 + 0.231^2) = 1.55"/>다. 이 weight는 두 particle의 예측이 스캔과 얼마나 맞는지를 비교한 값이며, 이번 스텝에서
                    뽑은 난수와는 무관하다.
                </p>}
            />

            <h2>{t("Finding the Mode by Scan Matching", "Scan matching으로 mode 찾기")}</h2>
            <T
                en={<>
                    <p>
                        The matcher starts at the odometry prediction and tries six moves: forward, back, left, right and a turn
                        to either side. It takes the best move as long as one improves the product. Otherwise it halves the step
                        sizes. It starts with 0.08 m and 0.04 rad and halves four times. The result is a local maximum, so the prediction
                        must lie near the right one. With the noise of the demo, 0.05 m and 2° per step, this holds. After wheel slip
                        of half a meter it may not. An exhaustive search over a window avoids this restriction, and the
                        page <PageLink slug="cartographer"/> shows how to do it efficiently.
                    </p>
                    <p>
                        The matcher cannot help where the map is still empty. If fewer than half of the beams end within one cell
                        of a wall at <InlineMath math="\hat x"/>, the particle falls back to the motion model, and its weight is
                        multiplied by <InlineMath math="p(z_t \mid m^i, x_t^i)"/>. In the demo scenario, whose scans overlap strongly,
                        this did not happen in any of 710 updates.
                    </p>
                </>}
                ko={<>
                    <p>
                        matcher는 odometry로 예측한 pose에서 시작해 앞, 뒤, 왼쪽, 오른쪽과 양방향 회전의 여섯 가지 이동을 시험한다. 곱이 커지는 이동이 있으면 그중 가장 좋은 것을
                        택하고, 없으면 스텝을 반으로 줄인다. 0.08 m와 0.04 rad에서 시작해 네 번 줄인다. 결과는 local maximum이므로 예측이 올바른 maximum 가까이에 있어야 한다. 스텝마다
                        노이즈가 0.05 m와 2°인 데모에서는 이 조건이 성립한다. 바퀴가 0.5 m쯤 미끄러진 뒤에는 성립하지 않을 수 있다. 정해진 범위를 모두 탐색하면 이 제한이 없으며, 이를 효율적으로 하는
                        방법은 <PageLink slug="cartographer"/> 페이지에서 다룬다.
                    </p>
                    <p>
                        지도가 아직 비어 있는 곳에서는 matcher가 쓸모없다. <InlineMath math="\hat x"/>에서 벽의 한 셀 이내에 끝나는 빔이 절반보다 적으면 motion model에서 pose를
                        뽑고 weight에 <InlineMath math="p(z_t \mid m^i, x_t^i)"/>를 곱한다. 데모 시나리오는 스캔이 많이 겹치므로 갱신 710번 가운데 한 번도 이런 경우가 없었다.
                    </p>
                </>}
            />

            <h2>{t("Adaptive Resampling", "Adaptive resampling")}</h2>
            <T
                en={<>
                    <p>
                        Resampling removes unlikely particles, but it also reduces the number of different trajectories, as derived
                        on the page <PageLink slug="fastslam_1"/>. GMapping resamples only if{" "}
                        <InlineMath math="N_{\text{eff}} = 1/\sum_i (w^i)^2"/> falls below <InlineMath math="M/2"/>. While the
                        robot explores, all particles explain the scans about equally well. When it returns to a place that it has
                        already mapped, the scan must fit the old part of the map. This holds only for trajectories with little
                        drift, so their weights grow and the next resampling closes the loop.
                    </p>
                    <p>
                        In 100 runs with 10 particles about 40 of 71 steps resampled. The weights become uneven sooner than the paper
                        intends, because the likelihood multiplies all beams as if they were independent and is therefore
                        too sharp. On this short loop the threshold had little effect. The average position error was 0.158 m
                        with <InlineMath math="M/2"/>, 0.174 m when resampling in every step and 0.147 m when never resampling. Without
                        resampling the weights collapse onto one particle eventually, which matters on longer runs.
                    </p>
                </>}
                ko={<>
                    <p>
                        resampling은 가능성이 낮은 particle을 없애지만, <PageLink slug="fastslam_1"/> 페이지에서 유도했듯이 서로 다른 trajectory의 수도 줄인다. GMapping은{" "}
                        <InlineMath math="N_{\text{eff}} = 1/\sum_i (w^i)^2"/>가 <InlineMath math="M/2"/>보다 작을 때만 resampling한다. 새로운 곳을 탐색하는 동안에는 모든
                        particle이 스캔을 비슷하게 잘 설명한다. 이미 지도에 그린 곳으로 돌아오면 스캔이 예전에 그린 부분과 맞아야 한다. drift가 작은 trajectory만 맞으므로 그 particle의
                        weight가 커지고, 다음 resampling에서 loop가 닫힌다.
                    </p>
                    <p>
                        particle 10개로 100번 실행했을 때 71스텝 가운데 약 40스텝에서 resampling했다. likelihood가 모든 빔을 독립으로 보고 곱하므로 실제보다 날카롭고, 그래서 weight가 논문에서
                        의도한 것보다 빨리 고르지 않게 된다. 이 짧은 loop에서는 문턱의 영향이 작았다. 평균 위치 오차는 <InlineMath math="M/2"/>일 때 0.158 m, 스텝마다 resampling할 때
                        0.174 m, 한 번도 하지 않을 때 0.147 m였다. resampling하지 않으면 결국 weight가 particle 하나에 몰리며, 긴 주행에서는 이것이 문제가 된다.
                    </p>
                </>}
            />

            <h2>{t("Sharing the Maps in Memory", "지도의 메모리 공유")}</h2>
            <T
                en={<p>
                    Copying a map for every resampled particle would cost as much as the map is large. The implementation divides the map into
                    tiles of 8 × 8 cells. A map is a list of references to tiles. Adding a scan creates new tiles where the scan passes
                    and keeps the references to all others. Copying a particle copies only the list. Particles with a common
                    ancestor therefore share every tile that neither has changed since. At the end of the 100 runs above, the
                    maps of the 10 particles referred to 281 tiles, of which 116 existed in memory. With 50 particles it was 499 of
                    1402. A long trajectory profits more, since a scan touches only the tiles within the range of the sensor.
                </p>}
                ko={<p>
                    resampling한 particle마다 지도를 복사하면 지도의 크기만큼 비용이 든다. 여기서는 지도를 8 × 8 셀의 타일로 나누고, 타일을 가리키는 참조의 목록을 지도로 쓴다. 스캔을 더할 때는
                    스캔이 지나는 타일만 새로 만들고 나머지는 참조를 그대로 둔다. particle을 복사할 때는 목록만 복사한다. 따라서 조상이 같은 particle들은 그 뒤로 어느 쪽도 바꾸지 않은 타일을 공유한다. 위의
                    100번 실행이 끝났을 때 particle 10개의 지도가 참조하는 타일은 281개였고, 실제로 메모리에 있는 타일은 116개였다. particle이 50개이면 1402개 중 499개였다. 스캔은 센서가 닿는
                    범위의 타일만 바꾸므로 trajectory가 길수록 절약되는 비율이 커진다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<p>
                    The table compares the two proposals on loop01_scan_ring: 72 steps around a block and once more along the first
                    side, 73 beams with a range of 4 m, <InlineMath math="\sigma_{xy} = 0.05"/> m,{" "}
                    <InlineMath math="\sigma_\theta = 0.035"/> rad, 100 seeds, C++ on one core. The error is the position RMSE of the
                    best particle at each step. Odometry alone gives 1.27 m.
                </p>}
                ko={<p>
                    표는 loop01_scan_ring에서 두 proposal을 비교한 결과다. 블록을 한 바퀴 돌고 첫 변을 한 번 더 지나는 72스텝이며, 빔은 73개, 센서의 최대 거리는 4 m,{" "}
                    <InlineMath math="\sigma_{xy} = 0.05"/> m, <InlineMath math="\sigma_\theta = 0.035"/> rad이다. 시드 100개를 C++로 코어 하나에서 실행했다. 오차는
                    스텝마다 가장 좋은 particle의 위치 RMSE다. odometry만 쓰면 1.27 m다.
                </p>}
            />
            <div className="overflow-x-auto">
                <table>
                    <thead>
                    <tr>
                        <th rowSpan={2}>{t("particles", "particle 수")}</th>
                        <th colSpan={2}>{t("improved proposal", "개선한 proposal")}</th>
                        <th colSpan={2}>{t("motion model as proposal", "motion model을 proposal로")}</th>
                    </tr>
                    <tr>
                        <th>{t("RMSE (m)", "RMSE (m)")}</th><th>{t("ms per step", "스텝당 ms")}</th>
                        <th>{t("RMSE (m)", "RMSE (m)")}</th><th>{t("ms per step", "스텝당 ms")}</th>
                    </tr>
                    </thead>
                    <tbody>
                    <tr><td>1</td><td>0.184</td><td>0.3</td><td>1.76</td><td>0.02</td></tr>
                    <tr><td>5</td><td>0.165</td><td>1.4</td><td>0.533</td><td>0.1</td></tr>
                    <tr><td>10</td><td>0.158</td><td>3</td><td>0.381</td><td>0.2</td></tr>
                    <tr><td>50</td><td>0.145</td><td>16</td><td>0.220</td><td>1.2</td></tr>
                    <tr><td>200</td><td>–</td><td>–</td><td>0.194</td><td>4.6</td></tr>
                    </tbody>
                </table>
            </div>
            <T
                en={<ul>
                    <li><strong>Fewer particles.</strong> Five particles with the improved proposal were better than 200 drawn from the
                        motion model, with 40 times fewer maps and a third of the time per step.</li>
                    <li><strong>Accuracy.</strong> The error is a little more than half a cell of 0.25 m. The estimated map had an IoU of 0.34 with the true
                        one, compared with 0.47 when the true poses were given. Cells inside the block can never be observed and count as
                        errors in both cases.</li>
                    <li><strong>Cost.</strong> A step takes <InlineMath math="O(MKE)"/> for matching, where <InlineMath math="E"/>{" "}
                        is the number of evaluated poses, about 125 on the lattice plus those of the climb, and{" "}
                        <InlineMath math="O(MKL)"/> for the map, where <InlineMath math="L"/> is the number of cells on a beam. The
                        length of the trajectory does not enter.</li>
                    <li><strong>Limits.</strong> The filter can only select among the trajectories it still has. If no particle
                        has the right shape when a large loop is closed, the map stays inconsistent, because old poses are
                        never corrected. <PageLink slug="cartographer"/> and the other methods with a pose graph correct them. Moving
                        objects and long corridors without features violate the assumptions of the likelihood.</li>
                    <li><strong>Differences from the original.</strong> The implementation of the paper samples the points{" "}
                        <InlineMath math="x_j"/> and works with cells of about 5 cm. The lattice, the wall segments and the larger cells
                        are choices of this page.</li>
                </ul>}
                ko={<ul>
                    <li><strong>적은 particle.</strong> 개선한 proposal을 쓴 particle 5개가 motion model에서 뽑은 particle 200개보다 정확했다. 지도의 수는 40분의 1이고 스텝당 시간은
                        3분의 1이다.</li>
                    <li><strong>정확도.</strong> 오차는 0.25 m 셀의 절반을 조금 넘는다. 추정한 지도와 실제 지도의 IoU는 0.34였고, 실제 pose를 주었을 때는 0.47이었다. 블록 안쪽 셀은 관측할 수 없어 두 경우
                        모두 오차로 센다.</li>
                    <li><strong>계산량.</strong> 한 스텝의 matching에 <InlineMath math="O(MKE)"/>가 든다. <InlineMath math="E"/>는 계산하는 pose의 수이며, lattice의 125개에
                        mode를 찾는 동안 계산한 pose를 더한 것이다. 지도 갱신에는 <InlineMath math="O(MKL)"/>이 들고, <InlineMath math="L"/>은 빔 하나가 지나는 셀의 수다. trajectory의
                        길이와는 무관하다.</li>
                    <li><strong>한계.</strong> 필터는 아직 남아 있는 trajectory 중에서만 고를 수 있다. 큰 loop를 닫을 때 올바른 모양의 particle이 하나도 없으면 지도는 계속 어긋나 있다. 과거의 pose를 고치지
                        않기 때문이다. <PageLink slug="cartographer"/>처럼 pose graph를 쓰는 방법은 과거의 pose도 고친다. 움직이는 물체나 특징 없는 긴 복도에서는 likelihood의 가정이 성립하지 않는다.</li>
                    <li><strong>원래 구현과의 차이.</strong> 논문의 구현은 점 <InlineMath math="x_j"/>를 sampling하고 5 cm 정도의 셀을 쓴다. lattice와 벽의 선분, 큰 셀은 이 페이지에서 정한 것이다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    A particle consists of a pose, a weight and the list of its map tiles. The start pose is known, so the first scan is
                    added at the same pose for all particles, and they share one map.
                </p>}
                ko={<p>
                    particle은 pose, weight, 지도 타일의 목록으로 이루어진다. 출발 pose를 알고 있으므로 첫 스캔은 모든 particle에서 같은 pose에 더하고, 이때 지도 하나를 공유한다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>The mode is searched in the product and not in the likelihood alone. Along a wall the likelihood is flat, and the
                        odometry decides.</li>
                    <li>A failed match would give a narrow proposal at a wrong pose. The fallback keeps the spread of the motion model.
                        Its weight factor is the likelihood at the drawn pose. It can be compared with{" "}
                        <InlineMath math="\eta"/> only if both contain the same constants, so the volume of the lattice
                        cell and the normalizer of the motion model must not be dropped from <InlineMath math="\eta"/>.</li>
                    <li>The logarithms are shifted by their maximum before they are exponentiated, since a product over 73 beams may
                        underflow.</li>
                    <li>The draw uses the Cholesky factor of <InlineMath math="\Sigma"/>, which is always positive definite because of the term{" "}
                        <InlineMath math="s^2/12"/>.</li>
                    <li>The scan is added after the weight has been computed. In the opposite order the scan would be compared with
                        itself.</li>
                    <li>Systematic resampling with one random number. The particle with the largest weight before resampling
                        provides the reported pose and map.</li>
                </ol>}
                ko={<ol>
                    <li>likelihood만이 아니라 곱의 mode를 찾는다. 벽을 따라가는 방향으로는 likelihood가 평평하므로 odometry가 위치를 정한다.</li>
                    <li>matching에 실패했는데도 그 결과를 쓰면 틀린 pose 주위의 좁은 proposal이 된다. motion model에서 뽑으면 원래의 폭이 유지된다. 이때 weight에는
                        뽑은 pose의 likelihood를 곱한다. 이 값을 <InlineMath math="\eta"/>와 비교하려면 상수까지 맞아야 하므로, <InlineMath math="\eta"/>에서
                        lattice 한 칸의 부피와 motion model의 normalizer를 빼면 안 된다.</li>
                    <li>빔 73개의 곱은 underflow할 수 있으므로, 로그에서 최댓값을 뺀 뒤 지수를 취한다.</li>
                    <li><InlineMath math="\Sigma"/>의 Cholesky factor로 pose를 뽑는다. <InlineMath math="s^2/12"/> 항이 있으므로 항상 positive definite다.</li>
                    <li>스캔은 weight를 계산한 뒤에 지도에 더한다. 순서가 바뀌면 스캔을 자기 자신과 비교하게 된다.</li>
                    <li>난수 하나로 systematic resampling을 한다. resampling하기 전에 weight가 가장 큰 particle의 pose와 지도를 결과로 내보낸다.</li>
                </ol>}
            />
            <Proof title={t("Check of the weight for a proposal that is only approximate", "근사한 proposal에서의 weight")}>
                <T
                    en={<p>
                        The pose is drawn from the Gaussian and not from the exact product, so the exact importance weight still
                        depends on the draw:
                    </p>}
                    ko={<p>pose는 정확한 곱이 아니라 Gaussian에서 뽑으므로, 정확한 importance weight에는 뽑은 값에 의존하는 인수가 남는다.</p>}
                />
                <BlockMath math="\frac{p(z_t \mid m, x_t)\,p(x_t \mid x_{t-1}, u_t)}{\mathcal N(x_t;\ \mu, \Sigma)} = \eta \cdot \frac{p(x_t \mid m, x_{t-1}, z_t, u_t)}{\mathcal N(x_t;\ \mu, \Sigma)}"/>
                <Terms items={[
                    ["\\mathcal N(x_t; \\mu, \\Sigma)", t("the Gaussian from which the pose was drawn", "pose를 뽑은 Gaussian")],
                    ["p(x_t \\mid m, x_{t-1}, z_t, u_t)", t("the exact optimal proposal", "정확한 optimal proposal")],
                    ["\\eta", t("its normalizer", "그 normalizer")],
                ]}/>
                <T
                    en={<p>
                        The last fraction has the mean 1 under the Gaussian, because both densities integrate to 1. Following the
                        paper, the algorithm replaces it by this mean and uses <InlineMath math="\eta"/>. The error is small if the
                        product is close to a Gaussian, that is, if it has one mode within the lattice.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        두 밀도의 적분이 모두 1이므로 마지막 분수를 Gaussian으로 평균한 값은 1이다. 논문과 마찬가지로 이 분수를 평균으로 바꾸어 <InlineMath math="\eta"/>만 쓴다. 곱이 Gaussian에
                        가까우면, 즉 lattice 안에 mode가 하나뿐이면 오차가 작다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The robot maps the hall with its laser and no prior map. The violet cells are the map of the best particle, and the thin
                    lines are the trajectories of all particles. They merge into one line where the particles have a common ancestor.
                    Set <code>improved_proposal</code> to false to draw from the motion model. The trajectory then moves
                    sideways from step to step, parts of the walls appear twice, and the position error of this run grows from
                    0.13 m to 0.19 m. A single run says little about the number of particles. With this noise sequence 5 and 10
                    particles give almost the same error (0.134 m and 0.132 m), and 20 give 0.096 m.
                </p>}
                ko={<p>
                    로봇이 지도 없이 출발해 레이저로 지도를 만든다. 보라색 셀이 가장 좋은 particle의 지도이고, 가는 선이 모든 particle의 trajectory다. 조상이 같은 구간에서는 선이 하나로 합쳐진다.
                    <code>improved_proposal</code>을 false로 바꾸면 motion model에서 뽑는다. 그러면 trajectory가 스텝마다 옆으로 흔들리고 벽의 일부가 두 겹으로 나타나며,
                    이 실행의 위치 오차는 0.13 m에서 0.19 m로 커진다. 한 번의 실행으로는 particle 수의 효과를 판단하기 어렵다. 이 노이즈에서는 particle이 5개일 때와
                    10개일 때의 오차가 거의 같고(0.134 m, 0.132 m), 20개일 때는 0.096 m다.
                </p>}
            />
            <SandboxScene
                presets={[{name: "loop01_scan_ring"}]}
                run={runLive}
                params={{
                    seed: 42, n_particles: 10, resample_threshold: 0.5, improved_proposal: true, x0: 1.875, y0: 1.375, theta_deg: 90,
                    sigma_xy: 0.05, sigma_theta: 0.035, p_hit: 0.9, sigma_hit: 0.1, min_match: 0.5, search_xy: 0.08,
                    search_theta: 0.04, search_halvings: 4, lattice_xy: 0.03, lattice_theta: 0.005,
                }}
                chips={[
                    {key: "n_particles", values: [10, 1, 5, 20]},
                    {key: "improved_proposal", values: [true, false]},
                    {key: "resample_threshold", values: [0.5, 1, 0]},
                    {key: "sigma_hit", values: [0.1, 0.2, 0.05]},
                ]}
                label={t("GMapping: the map of the best particle and the trajectories of all particles",
                    "GMapping: 가장 좋은 particle의 지도와 모든 particle의 trajectory")}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The walk of a beam through the cells, the resampling and the random numbers come from the core module, which the
                    other filters use too. Both languages draw the same random numbers in the same order and give
                    identical results.
                </p>}
                ko={<p>
                    빔이 지나는 셀의 계산, resampling, 난수는 다른 필터도 쓰는 core 모듈에 있다. 두 언어는 같은 난수를 같은 순서로 뽑으며 결과가 완전히 같다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [file("python/slam/filter_based/gmapping.py", pyImpl)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/src/filter_based/gmapping.cpp", cppImpl),
                    file("cpp/include/slam/filter_based/gmapping.hpp", cppHeader),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    G. Grisetti, C. Stachniss, W. Burgard,{" "}
                    <a href="https://doi.org/10.1109/TRO.2006.889486" target="_blank" rel="noopener noreferrer"><em>Improved Techniques
                    for Grid Mapping With Rao-Blackwellized Particle Filters</em></a>, IEEE Transactions on Robotics
                    23(1):34–46, 2007 — the improved proposal and adaptive resampling.
                </li>
                <li>
                    A. Doucet, S. Godsill, C. Andrieu,{" "}
                    <a href="https://doi.org/10.1023/A:1008935410038" target="_blank" rel="noopener noreferrer"><em>On Sequential Monte
                    Carlo Sampling Methods for Bayesian Filtering</em></a>, Statistics and Computing 10:197–208, 2000 — the
                    optimal proposal.
                </li>
                <li>
                    S. Thrun, W. Burgard, D. Fox,{" "}
                    <a href="https://mitpress.mit.edu/9780262201629/probabilistic-robotics/" target="_blank" rel="noopener noreferrer"><em>Probabilistic
                    Robotics</em></a>, MIT Press, 2005 — likelihood fields and grid-based FastSLAM.
                </li>
            </ol>
        </>
    )
}

export default GMappingPage
