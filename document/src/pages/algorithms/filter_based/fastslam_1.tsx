import {Layer, Line, Rect, Stage, Text} from "react-konva"
import {T, useTr} from "../../../libs/i18n"
import {BlockMath, InlineMath} from "../../../components/math/Tex"
import Terms from "../../../components/math/Terms"
import Proof from "../../../components/math/Proof"
import Pseudocode from "../../../components/Pseudocode"
import CanvasFigure, {modalScale} from "../../../components/CanvasFigure"
import CodeTabs from "../../../components/CodeTabs"
import PageLink from "../../../components/PageLink"
import {SandboxScene} from "../../../components/panels/Sandbox"
import {runFastSlam1} from "../../../libs/algorithms/fastslam-1"
import {useCanvasColors} from "../../../libs/useTheme"
import pyImpl from "../../../../../python/slam/filter_based/fastslam_1.py?raw"
import cppImpl from "../../../../../cpp/src/filter_based/fastslam_1.cpp?raw"
import cppHeader from "../../../../../cpp/include/slam/filter_based/fastslam_1.hpp?raw"

const REPO = "https://github.com/robotics-study/slam_basic"

const TREE = {width: 340, height: 190}

// landmark 8개의 tree에서 landmark 하나를 갱신한 결과. 진한 부분이 새로 만든 노드이고, 옅은 부분은 이전 tree와 공유한다.
const TreeFigure = ({scale = 1}: {scale?: number}) => {
    const colors = useCanvasColors()
    const updated = 2
    const x = (level: number, i: number) => 20 + (i + 0.5) * 300 / 2 ** level
    const y = (level: number) => 38 + 46 * level
    const nodes = [0, 1, 2, 3].flatMap((level) => Array.from({length: 2 ** level}, (_, i) => ({level, i})))
    const isNew = (level: number, i: number) => updated >> (3 - level) === i
    return (
        <Stage width={TREE.width * scale} height={TREE.height * scale} listening={false}>
            <Layer scaleX={scale} scaleY={scale}>
                {nodes.filter(({level}) => level > 0).map(({level, i}) => {
                    const fresh = isNew(level - 1, i >> 1)
                    return <Line key={`e${level}-${i}`} stroke={fresh ? colors.accent : colors.muted} strokeWidth={fresh ? 1.8 : 1}
                                 dash={fresh && !isNew(level, i) ? [4, 3] : undefined} opacity={fresh ? 1 : 0.5}
                                 points={[x(level - 1, i >> 1), y(level - 1), x(level, i), y(level)]}/>
                })}
                {nodes.map(({level, i}) => {
                    const fresh = isNew(level, i)
                    const w = level === 3 ? 30 : 18
                    return <Rect key={`n${level}-${i}`} x={x(level, i) - w / 2} y={y(level) - 9} width={w} height={18}
                                 cornerRadius={level === 3 ? 3 : 9} fill={fresh ? colors.accent : colors.surface}
                                 stroke={fresh ? colors.accent : colors.muted} strokeWidth={1}/>
                })}
                {Array.from({length: 8}, (_, i) => (
                    <Text key={`t${i}`} x={x(3, i) - 15} y={y(3) - 5} width={30} align="center" fontSize={11}
                          text={i === updated ? "2′" : String(i)} fill={i === updated ? colors.bg : colors.text}/>
                ))}
            </Layer>
        </Stage>
    )
}

const FastSlam1Page = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<>
                    <p>
                        <PageLink slug="ekf_slam">EKF-SLAM</PageLink> keeps one covariance over the pose and all
                        landmarks, so every observation costs <InlineMath math="O(N^2)"/> for{" "}
                        <InlineMath math="N"/> landmarks. It also commits to one Gaussian and to one association per
                        observation. FastSLAM (Montemerlo, Thrun, Koller &amp; Wegbreit, 2002) uses a property of the
                        problem that this covariance hides: if the trajectory of the robot were known, the landmarks
                        would be independent of each other. It represents the trajectory by particles and gives every
                        particle a small Kalman filter for each landmark. This page derives the filter, its weights and
                        its data structure, and then measures the limits of representing a trajectory by particles.
                    </p>
                    <p>
                        <strong>Given</strong> are the start pose, the odometry <InlineMath math="u_1, \dots, u_t"/>{" "}
                        and the landmark observations <InlineMath math="z_1, \dots, z_t"/> as range and bearing.
                        The landmark ids are given at first, and a later section removes them. <strong>Sought</strong>{" "}
                        is the posterior over the trajectory and the map. The assumptions are the same as for EKF-SLAM:
                        landmarks do not move, and motion and measurement noise are Gaussian and independent over time.
                        The version treated here draws new poses from the motion model and is called FastSLAM 1.0 since
                        the publication of FastSLAM 2.0.
                    </p>
                </>}
                ko={<>
                    <p>
                        <PageLink slug="ekf_slam">EKF-SLAM</PageLink>은 pose와 모든 landmark에 대해 covariance 하나를 유지한다. 그래서
                        landmark가 <InlineMath math="N"/>개이면 관측 하나를 처리하는 데 <InlineMath math="O(N^2)"/>이 든다. 또한 posterior를
                        Gaussian 하나로 나타내고, 관측마다 association도 하나만 고른다. FastSLAM(Montemerlo, Thrun, Koller &amp;
                        Wegbreit, 2002)은 이 covariance에서는 드러나지 않는 성질을 이용한다. 로봇의 trajectory를 안다면 landmark들은 서로 독립이다.
                        그래서 trajectory는 particle로 나타내고, particle마다 landmark별로 작은 Kalman filter를 둔다. 이 페이지에서는 필터와 weight, 자료구조를
                        유도한 다음, trajectory를 particle로 나타낼 때 생기는 한계를 측정한다.
                    </p>
                    <p>
                        <strong>주어지는 것</strong>은 start pose, odometry <InlineMath math="u_1, \dots, u_t"/>, 그리고 range와
                        bearing으로 된 landmark 관측 <InlineMath math="z_1, \dots, z_t"/>다. 처음에는 landmark의 id도 주어진다고 보고, 뒤의
                        절에서 이 가정을 없앤다. <strong>구하는 것</strong>은 trajectory와 지도의 posterior다. 가정은 EKF-SLAM과 같다. landmark는
                        움직이지 않고, motion noise와 measurement noise는 시간에 대해 독립인 Gaussian이다. 여기서 다루는 것은 새 pose를 motion
                        model에서 뽑는 방식이며, FastSLAM 2.0이 발표된 뒤로 FastSLAM 1.0이라고 부른다.
                    </p>
                </>}
            />

            <h2>{t("Factorization of the Posterior", "Posterior의 분해")}</h2>
            <T
                en={<p>
                    Two landmarks are correlated in EKF-SLAM because both were placed from the same uncertain poses.
                    Conditioned on those poses, the source of the correlation is gone. The posterior over the
                    trajectory and the map then splits into one factor for the trajectory and one per landmark:
                </p>}
                ko={<p>
                    EKF-SLAM에서 두 landmark 사이에 correlation이 생기는 것은 둘 다 같은 불확실한 pose에서 관측했기 때문이다. 그 pose들이 조건으로 주어지면
                    correlation의 원인이 없어진다. 따라서 trajectory와 지도의 posterior는 trajectory의 인수 하나와 landmark마다 하나씩인 인수의 곱으로 나뉜다.
                </p>}
            />
            <BlockMath math="p(x_{1:t}, m \mid z_{1:t}, u_{1:t}) = p(x_{1:t} \mid z_{1:t}, u_{1:t}) \prod_{k=1}^{N} p(m_k \mid x_{1:t}, z_{1:t})"/>
            <Terms items={[
                ["x_{1:t}", <T en={<>the trajectory: the poses <InlineMath math="(p_x, p_y, \theta)"/> of steps 1 to <InlineMath math="t"/></>} ko={<>trajectory. 스텝 1에서 <InlineMath math="t"/>까지의 pose <InlineMath math="(p_x, p_y, \theta)"/></>}/>],
                ["m,\\ m_k", <T en={<>the map, and the position of landmark <InlineMath math="k"/>, one of <InlineMath math="N"/></>} ko={<>지도, 그리고 landmark <InlineMath math="N"/>개 중 <InlineMath math="k"/>번째의 위치</>}/>],
                ["z_{1:t},\\ u_{1:t}", t("all observations and all odometry readings", "모든 관측과 모든 odometry")],
            ]}/>
            <Proof title={t("Proof of the factorization", "분해의 증명")}>
                <T
                    en={<>
                        <p>
                            <strong>Assumptions.</strong> The landmarks are independent a priori, they do not move,
                            and each observation involves one landmark, whose identity <InlineMath math="k"/> is
                            known.
                        </p>
                        <p>
                            <strong>Induction.</strong> The first factor is the chain rule, so it remains to show that{" "}
                            <InlineMath math="p(m \mid x_{1:t}, z_{1:t})"/> is a product. At{" "}
                            <InlineMath math="t = 0"/> it is the product of the priors. Suppose it holds at{" "}
                            <InlineMath math="t-1"/> and that <InlineMath math="z_t"/> observes landmark{" "}
                            <InlineMath math="k"/>. Knowing the new pose <InlineMath math="x_t"/> without the
                            observation says nothing about the map, so by Bayes' theorem
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> landmark들은 사전에 서로 독립이고 움직이지 않으며, 관측 하나는 landmark 하나에 관한 것이고 그 번호{" "}
                            <InlineMath math="k"/>를 안다.
                        </p>
                        <p>
                            <strong>귀납법.</strong> 첫 인수는 chain rule에서 바로 나오므로, <InlineMath math="p(m \mid x_{1:t}, z_{1:t})"/>가
                            곱으로 쓰이는 것만 보이면 된다. <InlineMath math="t = 0"/>에서는 prior의 곱이다. <InlineMath math="t-1"/>에서
                            성립하고 <InlineMath math="z_t"/>가 landmark <InlineMath math="k"/>의 관측이라고 하자. 관측 없이 새 pose{" "}
                            <InlineMath math="x_t"/>만 안다고 해서 지도에 대해 알게 되는 것은 없으므로, Bayes 정리에 따라 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="\begin{aligned} p(m \mid x_{1:t}, z_{1:t}) &\propto p(z_t \mid x_t, m_k)\prod_{j} p(m_j \mid x_{1:t-1}, z_{1:t-1}) \\[6pt] &= \underbrace{p(z_t \mid x_t, m_k)\,p(m_k \mid x_{1:t-1}, z_{1:t-1})}_{\text{depends on } m_k \text{ only}}\ \prod_{j \ne k} p(m_j \mid x_{1:t-1}, z_{1:t-1}) \end{aligned}"/>
                <Terms items={[
                    ["z_t", <T en={<>the new observation, which depends only on <InlineMath math="x_t"/> and <InlineMath math="m_k"/></>} ko={<>새 관측. <InlineMath math="x_t"/>와 <InlineMath math="m_k"/>에만 의존한다</>}/>],
                    ["m_j", <T en={<>position of landmark <InlineMath math="j"/></>} ko={<>landmark <InlineMath math="j"/>의 위치</>}/>],
                    ["x_{1:t}", t("the trajectory, a fixed condition here", "trajectory. 여기서는 고정된 조건이다")],
                ]}/>
                <T
                    en={<p>
                        The result is again a product with one factor per landmark, and only the factor of the observed
                        landmark has changed. Several observations in one step are processed one after another in the
                        same way. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        결과는 다시 landmark마다 인수가 하나인 곱이고, 바뀐 것은 관측한 landmark의 인수뿐이다. 한 스텝에 관측이 여럿이면 같은 과정을 하나씩
                        반복한다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The factorization is exact, and Montemerlo et al. credit it to Murphy (1999). It decides what
                        has to be sampled. The landmark factors are two-dimensional and close to Gaussian, so a Kalman
                        filter handles them. Only the trajectory needs particles. Computing part of a posterior in
                        closed form and sampling the rest is called <strong>Rao-Blackwellization</strong> (Doucet et
                        al., 2000).
                    </p>
                    <p>
                        It never increases the variance of the estimate. For any function{" "}
                        <InlineMath math="f"/> of the trajectory and the map, the law of total variance separates two
                        contributions:
                    </p>
                </>}
                ko={<>
                    <p>
                        이 분해는 근사가 아니며, Montemerlo et al.은 이를 Murphy(1999)의 결과로 소개한다. 무엇을 sampling해야 하는지도 여기서 정해진다.
                        landmark의 인수는 2차원이고 Gaussian에 가까우므로 Kalman filter로 다룬다. particle이 필요한 것은 trajectory뿐이다. posterior의 일부를
                        closed form으로 계산하고 나머지만 sampling하는 방법을 <strong>Rao-Blackwellization</strong>이라고 한다(Doucet et al.,
                        2000).
                    </p>
                    <p>
                        이렇게 하면 추정의 분산이 커지는 일이 없다. trajectory와 지도의 임의의 함수 <InlineMath math="f"/>에 대해, law of total variance는 분산을 두
                        부분으로 나눈다.
                    </p>
                </>}
            />
            <BlockMath math="\operatorname{Var}[f] = \underbrace{\operatorname{Var}\bigl[\,E[f \mid x_{1:t}]\,\bigr]}_{\text{trajectory}} + \underbrace{E\bigl[\operatorname{Var}[f \mid x_{1:t}]\bigr]}_{\text{map given the trajectory}}"/>
            <Terms items={[
                ["f", <T en={<>new term: any quantity computed from <InlineMath math="(x_{1:t}, m)"/>, for example the position of a landmark</>} ko={<>새로 추가된 항. <InlineMath math="(x_{1:t}, m)"/>에서 계산하는 임의의 양. 예를 들어 landmark의 위치</>}/>],
                ["E[f \\mid x_{1:t}]", t("its expectation over the map for one trajectory, which the Kalman filters provide without sampling", "trajectory 하나가 주어졌을 때 지도에 대한 기댓값. sampling 없이 Kalman filter로 구한다")],
            ]}/>
            <T
                en={<p>
                    Independent samples of the pair <InlineMath math="(x_{1:t}, m)"/> would carry both terms. Sampling
                    only the trajectory leaves the first.
                </p>}
                ko={<p>
                    <InlineMath math="(x_{1:t}, m)"/>을 함께 독립적으로 sampling하면 두 항이 모두 남는다. trajectory만 sampling하면 첫째 항만 남는다.
                </p>}
            />

            <h2>{t("One EKF per Landmark", "Landmark별 EKF")}</h2>
            <T
                en={<p>
                    Particle <InlineMath math="i"/> holds a pose <InlineMath math="x_t^{[i]}"/> and{" "}
                    <InlineMath math="N"/> Gaussians <InlineMath math="\mathcal N(\mu_k^{[i]}, \Sigma_k^{[i]})"/>. When
                    landmark <InlineMath math="k"/> is observed, its Gaussian is updated as if the pose of the particle
                    were exact:
                </p>}
                ko={<p>
                    particle <InlineMath math="i"/>는 pose <InlineMath math="x_t^{[i]}"/>와 Gaussian{" "}
                    <InlineMath math="N"/>개 <InlineMath math="\mathcal N(\mu_k^{[i]}, \Sigma_k^{[i]})"/>을 가진다. landmark{" "}
                    <InlineMath math="k"/>를 관측하면 그 particle의 pose가 정확하다고 보고 해당 Gaussian을 갱신한다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \hat z = h(x_t^{[i]}, \mu_k), \qquad S = B\Sigma_k B^\top + R, \qquad K = \Sigma_k B^\top S^{-1} \\[4pt] \mu_k' = \mu_k + K(z_t - \hat z), \qquad \Sigma_k' = (I - KB)\,\Sigma_k \end{gathered}"/>
            <Terms items={[
                ["h", t("the measurement model: range and bearing from a pose to a landmark", "measurement model. pose에서 본 landmark의 range와 bearing")],
                ["\\mu_k,\\ \\Sigma_k", <T en={<>new term: 2-vector mean and 2×2 covariance of landmark <InlineMath math="k"/> in the map of this particle (the index <InlineMath math="[i]"/> is left out)</>} ko={<>새로 추가된 항. 이 particle의 지도에서 landmark <InlineMath math="k"/>의 평균(2차원)과 2×2 covariance. 번호 <InlineMath math="[i]"/>는 생략했다</>}/>],
                ["B", <T en={<>2×2 Jacobian <InlineMath math="\partial h / \partial m_k"/> at <InlineMath math="\mu_k"/></>} ko={<><InlineMath math="\mu_k"/>에서의 2×2 Jacobian <InlineMath math="\partial h / \partial m_k"/></>}/>],
                ["R", <T en={<>measurement noise covariance <InlineMath math="\operatorname{diag}(\sigma_r^2, \sigma_b^2)"/></>} ko={<>measurement noise covariance <InlineMath math="\operatorname{diag}(\sigma_r^2, \sigma_b^2)"/></>}/>],
                ["\\hat z,\\ S,\\ K", t("predicted observation, innovation covariance and Kalman gain, all of size 2 or 2×2", "예측한 관측, innovation covariance, Kalman gain. 크기는 모두 2 또는 2×2다")],
            ]}/>
            <T
                en={<>
                    <p>
                        This is the update of <PageLink slug="ekf_slam">EKF-SLAM</PageLink> without the pose columns of
                        the Jacobian. A landmark seen for the first time is placed by inverting{" "}
                        <InlineMath math="h"/>, with covariance <InlineMath math="B^{-1}RB^{-\top}"/>. EKF-SLAM adds the
                        pose covariance to this block. Here the pose uncertainty is not in the Gaussians at all: it is
                        the difference between the maps of different particles.
                    </p>
                    <p>
                        Two consequences follow. The filter linearizes <InlineMath math="h"/> only in the landmark
                        position. The heading, whose nonlinearity makes EKF-SLAM inconsistent, enters every prediction
                        exactly as the particle holds it. And one observation changes one 2×2 block per particle,
                        whatever the number of landmarks.
                    </p>
                </>}
                ko={<>
                    <p>
                        <PageLink slug="ekf_slam">EKF-SLAM</PageLink>의 update에서 Jacobian의 pose 열을 없앤 식이다. 처음 본 landmark는{" "}
                        <InlineMath math="h"/>를 거꾸로 풀어 놓고, covariance는 <InlineMath math="B^{-1}RB^{-\top}"/>로 둔다. EKF-SLAM은
                        이 블록에 pose의 covariance도 더한다. 여기서는 pose의 불확실성이 Gaussian에 들어 있지 않다. particle마다 지도가 다르다는 것이 그 불확실성을
                        나타낸다.
                    </p>
                    <p>
                        여기서 두 가지가 따라 나온다. 첫째, <InlineMath math="h"/>는 landmark의 위치에 대해서만 선형화한다. EKF-SLAM이 inconsistent해지는 원인인
                        heading의 비선형성은 근사하지 않으며, particle이 가진 heading을 예측에 그대로 쓴다. 둘째, landmark가 몇 개이든 관측 하나는
                        particle마다 2×2 블록 하나만 바꾼다.
                    </p>
                </>}
            />

            <h2>{t("The Importance Weight", "Importance weight")}</h2>
            <T
                en={<p>
                    FastSLAM 1.0 extends every trajectory by a pose drawn from the motion model,{" "}
                    <InlineMath math="x_t^{[i]} \sim p(x_t \mid x_{t-1}^{[i]}, u_t)"/>. This proposal does not know the
                    new observation. As in the <PageLink slug="particle_filter">particle filter</PageLink>, the weight
                    corrects for it as the ratio of the target distribution to the proposal:
                </p>}
                ko={<p>
                    FastSLAM 1.0은 motion model에서 뽑은 pose <InlineMath math="x_t^{[i]} \sim p(x_t \mid x_{t-1}^{[i]}, u_t)"/>를
                    trajectory마다 하나씩 덧붙인다. 이 proposal distribution에는 새 관측이 반영되어 있지 않다.{" "}
                    <PageLink slug="particle_filter">particle filter</PageLink>에서처럼 weight로 이를 보정하며, weight는 target
                    distribution과 proposal의 비다.
                </p>}
            />
            <BlockMath math="\begin{aligned} w_t^{[i]} &= \frac{p(x_{1:t}^{[i]} \mid z_{1:t}, u_{1:t})}{p(x_{1:t}^{[i]} \mid z_{1:t-1}, u_{1:t})} \;\propto\; p(z_t \mid x_{1:t}^{[i]}, z_{1:t-1}) \\[6pt] &= \int p(z_t \mid x_t^{[i]}, m_k)\; p(m_k \mid x_{1:t-1}^{[i]}, z_{1:t-1})\, dm_k \end{aligned}"/>
            <Terms items={[
                ["w_t^{[i]}", <T en={<>new term: weight of particle <InlineMath math="i"/> for the observation <InlineMath math="z_t"/>. The weights are normalized to sum to 1</>} ko={<>새로 추가된 항. 관측 <InlineMath math="z_t"/>에 대한 particle <InlineMath math="i"/>의 weight. 합이 1이 되도록 정규화한다</>}/>],
                ["x_{1:t}^{[i]}", <T en={<>the trajectory of particle <InlineMath math="i"/></>} ko={<>particle <InlineMath math="i"/>의 trajectory</>}/>],
                ["m_k", t("the observed landmark. Its position is unknown, so it is integrated out", "관측한 landmark. 위치를 모르므로 적분해 없앤다")],
            ]}/>
            <T
                en={<p>
                    The first step is Bayes' theorem. The second inserts the landmark, whose factor in the posterior is
                    the Gaussian this particle already stores. With <InlineMath math="h"/> linearized at{" "}
                    <InlineMath math="\mu_k"/>, the integral is a convolution of two Gaussians:
                </p>}
                ko={<p>
                    첫 줄은 Bayes 정리다. 둘째 줄에서는 landmark를 넣고 적분하는데, posterior에서 landmark의 인수는 이 particle이 이미 가지고 있는
                    Gaussian이다. <InlineMath math="h"/>를 <InlineMath math="\mu_k"/>에서 선형화하면 이 적분은 두 Gaussian의 convolution이 된다.
                </p>}
            />
            <BlockMath math="w_t^{[i]} \propto \mathcal N(z_t;\ \hat z, S) = \frac{1}{2\pi\sqrt{\det S}}\, \exp\!\Bigl(-\tfrac12 (z_t - \hat z)^\top S^{-1} (z_t - \hat z)\Bigr)"/>
            <Terms items={[
                ["\\hat z", <T en={<>the observation that particle <InlineMath math="i"/> predicts from its pose and its map</>} ko={<>particle <InlineMath math="i"/>가 자기 pose와 지도로 예측한 관측</>}/>],
                ["S", <T en={<><InlineMath math="B\Sigma_k B^\top + R"/>, evaluated before the update. A landmark that is still uncertain gives a wide density, so it distinguishes the particles less</>} ko={<><InlineMath math="B\Sigma_k B^\top + R"/>. update 전의 값을 쓴다. 아직 불확실한 landmark는 밀도가 넓게 퍼지므로 particle을 덜 구별한다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        Several landmarks observed in one step are independent given the trajectory, so their
                        likelihoods multiply. Weights also multiply over the steps until the particles are resampled.
                    </p>
                    <p>
                        <strong>A landmark seen for the first time</strong> has no stored Gaussian. With a uniform prior,
                        substituting polar coordinates around the robot gives
                    </p>
                </>}
                ko={<>
                    <p>
                        한 스텝에서 관측한 여러 landmark는 trajectory가 주어지면 독립이므로 likelihood를 곱하면 된다. weight는 resampling을 할 때까지
                        스텝마다 계속 곱해진다.
                    </p>
                    <p>
                        <strong>처음 본 landmark</strong>에는 저장된 Gaussian이 없다. prior를 uniform으로 두고 로봇을 중심으로 한 극좌표로 치환하면 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="\int \mathcal N\bigl(z_t;\ h(x_t^{[i]}, m), R\bigr)\,dm = \int\!\!\int \mathcal N\bigl(z_t;\ (r, \beta), R\bigr)\; r\,dr\,d\beta = z_r"/>
            <Terms items={[
                ["(r, \\beta)", <T en={<>new term: range and bearing of the point <InlineMath math="m"/> seen from <InlineMath math="x_t^{[i]}"/>, with area element <InlineMath math="dm = r\,dr\,d\beta"/></>} ko={<>새로 추가된 항. <InlineMath math="x_t^{[i]}"/>에서 본 점 <InlineMath math="m"/>의 range와 bearing. 면적 요소는 <InlineMath math="dm = r\,dr\,d\beta"/>다</>}/>],
                ["z_r", <T en={<>the measured range, which is the mean of <InlineMath math="r"/> under the Gaussian (the negligible part with <InlineMath math="r < 0"/> is ignored)</>} ko={<>측정한 range. Gaussian에 대한 <InlineMath math="r"/>의 평균이다(<InlineMath math="r < 0"/>인 부분은 매우 작으므로 무시한다)</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The value does not depend on the particle. A new landmark with a known id therefore leaves the
                        normalized weights unchanged.
                    </p>
                    <p>
                        <strong>Example.</strong> On a line, two particles with equal weights are at{" "}
                        <InlineMath math="x = 1.0"/> and <InlineMath math="x = 1.5"/>. Both have the landmark at{" "}
                        <InlineMath math="\mathcal N(4, 0.5)"/>, and the measured distance is{" "}
                        <InlineMath math="z = 2.6"/> with <InlineMath math="R = 0.5"/>. In one dimension{" "}
                        <InlineMath math="h = m - x"/> and <InlineMath math="B = 1"/>, so{" "}
                        <InlineMath math="S = 0.5 + 0.5 = 1"/> and <InlineMath math="K = 0.5"/> for both.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 값은 particle과 무관하다. 따라서 id를 아는 새 landmark는 정규화한 weight를 바꾸지 않는다.
                    </p>
                    <p>
                        <strong>예제.</strong> 직선 위에서 weight가 같은 particle 두 개가 <InlineMath math="x = 1.0"/>과{" "}
                        <InlineMath math="x = 1.5"/>에 있다. 두 지도에서 landmark는 모두 <InlineMath math="\mathcal N(4, 0.5)"/>이고, 측정한
                        거리는 <InlineMath math="z = 2.6"/>, <InlineMath math="R = 0.5"/>다. 1차원에서는{" "}
                        <InlineMath math="h = m - x"/>, <InlineMath math="B = 1"/>이므로 두 particle 모두{" "}
                        <InlineMath math="S = 0.5 + 0.5 = 1"/>, <InlineMath math="K = 0.5"/>다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>particle</th>
                    <th><InlineMath math="\hat z = 4 - x"/></th>
                    <th><InlineMath math="z - \hat z"/></th>
                    <th><InlineMath math="e^{-(z-\hat z)^2/2S}"/></th>
                    <th><InlineMath math="w"/></th>
                    <th><InlineMath math="\mu'"/></th>
                    <th><InlineMath math="\Sigma'"/></th>
                </tr>
                </thead>
                <tbody>
                <tr><td><InlineMath math="x = 1.0"/></td><td>3.0</td><td>−0.4</td><td>0.923</td><td>0.481</td><td>3.80</td><td>0.25</td></tr>
                <tr><td><InlineMath math="x = 1.5"/></td><td>2.5</td><td>0.1</td><td>0.995</td><td>0.519</td><td>4.05</td><td>0.25</td></tr>
                </tbody>
            </table>

            <h2>{t("Correlations Between Landmarks", "Landmark 사이의 correlation")}</h2>
            <T
                en={<p>
                    No particle stores a correlation between two landmarks or between a landmark and the pose. The
                    set of particles contains it all the same. The estimated posterior is a mixture with one component
                    per particle, and the law of total covariance gives for two quantities that are independent within
                    each component
                </p>}
                ko={<p>
                    두 landmark 사이나 landmark와 pose 사이의 correlation을 저장하는 particle은 없다. 그러나 particle의 집합에는 correlation이 들어
                    있다. 추정한 posterior는 particle마다 성분이 하나인 mixture다. 각 성분 안에서 독립인 두 양의 covariance는 law of total covariance에 따라 다음과
                    같다.
                </p>}
            />
            <BlockMath math="\operatorname{Cov}(m_j, m_k) = \sum_{i=1}^{M} w^{[i]} \bigl(\mu_j^{[i]} - \bar\mu_j\bigr)\bigl(\mu_k^{[i]} - \bar\mu_k\bigr)^{\!\top}, \qquad \bar\mu_k = \sum_{i=1}^{M} w^{[i]} \mu_k^{[i]} \qquad (j \ne k)"/>
            <Terms items={[
                ["M", t("new term: number of particles", "새로 추가된 항. particle 수")],
                ["w^{[i]}", <T en={<>normalized weight of particle <InlineMath math="i"/></>} ko={<>particle <InlineMath math="i"/>의 정규화한 weight</>}/>],
                ["\\bar\\mu_k", <T en={<>new term: mean of landmark <InlineMath math="k"/> over all particles</>} ko={<>새로 추가된 항. 모든 particle에 대한 landmark <InlineMath math="k"/>의 평균</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        For <InlineMath math="j = k"/> the average of the covariances{" "}
                        <InlineMath math="\sum_i w^{[i]} \Sigma_k^{[i]}"/> is added. In the example above the pose has
                        mean 1.259 and variance 0.062, the landmark has mean 3.930 and variance{" "}
                        <InlineMath math="0.25 + 0.016 = 0.266"/>, and their covariance is{" "}
                        <InlineMath math="0.481 \cdot 0.519 \cdot 0.5 \cdot 0.25 = 0.031"/>, a correlation of 0.24.
                        Before the observation it was 0.
                    </p>
                    <p>
                        The formula also shows what the method depends on. If all particles have the same past, the maps
                        built from that past are identical, their differences vanish, and with them the correlations and
                        the part of the uncertainty that came from the pose.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="j = k"/>이면 covariance의 평균 <InlineMath math="\sum_i w^{[i]} \Sigma_k^{[i]}"/>를 더한다.
                        위 예제에서 pose의 평균은 1.259, 분산은 0.062이고, landmark의 평균은 3.930, 분산은{" "}
                        <InlineMath math="0.25 + 0.016 = 0.266"/>이다. 둘의 covariance는{" "}
                        <InlineMath math="0.481 \cdot 0.519 \cdot 0.5 \cdot 0.25 = 0.031"/>이고 correlation은 0.24다. 관측하기 전에는 0이었다.
                    </p>
                    <p>
                        이 식에서 방법의 한계도 알 수 있다. 모든 particle의 과거가 같으면 그 과거에서 만든 지도도 같다. 그러면 지도 사이의 차이가 없어지고, correlation과
                        pose에서 온 불확실성도 함께 없어진다.
                    </p>
                </>}
            />

            <h2>{t("Data Association per Particle", "Particle별 data association")}</h2>
            <T
                en={<p>
                    A real sensor does not report which landmark it saw. EKF-SLAM has to decide once for the whole
                    filter, and a wrong decision cannot be undone. In FastSLAM every particle decides for itself, given
                    its own pose and map. Montemerlo et al. (2002) use the <strong>maximum likelihood</strong> rule:
                </p>}
                ko={<p>
                    실제 센서는 어느 landmark를 보았는지 알려 주지 않는다. EKF-SLAM은 필터 전체에 대해 association을 하나 정해야 하고, 잘못 정하면 되돌릴 수
                    없다. FastSLAM에서는 particle마다 자기 pose와 지도를 가지고 따로 정한다. Montemerlo et al.(2002)은 <strong>maximum
                    likelihood</strong> 규칙을 쓴다.
                </p>}
            />
            <BlockMath math="\hat n^{[i]} = \arg\max_{n}\ \mathcal N\bigl(z_t;\ \hat z_n^{[i]}, S_n^{[i]}\bigr), \qquad \text{new landmark if } \max_n \mathcal N\bigl(z_t;\ \hat z_n^{[i]}, S_n^{[i]}\bigr) \le p_0"/>
            <Terms items={[
                ["\\hat n^{[i]}", <T en={<>new term: the landmark that particle <InlineMath math="i"/> assigns to the observation</>} ko={<>새로 추가된 항. particle <InlineMath math="i"/>가 관측에 대응시킨 landmark</>}/>],
                ["\\hat z_n^{[i]},\\ S_n^{[i]}", <T en={<>predicted observation and innovation covariance for landmark <InlineMath math="n"/> of that particle</>} ko={<>그 particle의 landmark <InlineMath math="n"/>에 대한 예측 관측과 innovation covariance</>}/>],
                ["p_0", t("new term: likelihood threshold for a new landmark, a density in 1/(m·rad)", "새로 추가된 항. 새 landmark로 판단하는 likelihood threshold. 단위가 1/(m·rad)인 밀도다")],
            ]}/>
            <T
                en={<>
                    <p>
                        The weight is multiplied by the likelihood of the chosen landmark. If the landmark is new, the
                        factor is <InlineMath math="p_0"/> itself. Unlike in the case of known ids, this constant must
                        not be left out, because some particles may treat the same observation as new and others not.
                        The rule compares likelihoods, so it is a gate on the squared Mahalanobis distance that adapts
                        to <InlineMath math="S"/>: a match requires{" "}
                        <InlineMath math="d^2 < -2\ln\bigl(2\pi p_0 \sqrt{\det S}\bigr)"/>. EKF-SLAM uses a fixed gate,
                        derived on <PageLink slug="ekf_slam">its page</PageLink>. A test of all detections of a step together is
                        treated on the page <PageLink slug="data_association"/>.
                    </p>
                    <p>
                        <strong>Example.</strong> A robot at the origin with heading 0 has seen landmark A at bearing 0
                        and landmark B at bearing 0.3 rad, both at 3 m, with{" "}
                        <InlineMath math="\sigma_r = 0.05"/> and <InlineMath math="\sigma_b = 0.03"/>. After one
                        observation each, <InlineMath math="S = 2R"/>. The next detection arrives at bearing 0 and
                        range 3 m. Three particles differ only in their heading:
                    </p>
                </>}
                ko={<>
                    <p>
                        weight에는 고른 landmark의 likelihood를 곱한다. 새 landmark로 판단했으면 <InlineMath math="p_0"/>를 곱한다. id를 알 때와 달리 이
                        상수를 생략하면 안 된다. 같은 관측을 어떤 particle은 새 landmark로, 다른 particle은 아는 landmark로 볼 수 있기 때문이다. 이 규칙은 likelihood를
                        비교하므로 <InlineMath math="S"/>에 따라 달라지는 squared Mahalanobis distance의 gate와 같다. 아는 landmark로 보려면{" "}
                        <InlineMath math="d^2 < -2\ln\bigl(2\pi p_0 \sqrt{\det S}\bigr)"/>이어야 한다. EKF-SLAM에서 쓰는 고정된 gate는{" "}
                        <PageLink slug="ekf_slam">해당 페이지</PageLink>에서 유도했다. 한 스텝의 detection을 모두 함께 검정하는 방법은{" "}
                        <PageLink slug="data_association"/> 페이지에서 다룬다.
                    </p>
                    <p>
                        <strong>예제.</strong> 원점에서 heading이 0인 로봇이 landmark A를 bearing 0에서, landmark B를 bearing 0.3 rad에서
                        보았다. 거리는 둘 다 3 m이고 <InlineMath math="\sigma_r = 0.05"/>, <InlineMath math="\sigma_b = 0.03"/>이다. 한 번씩
                        관측했으므로 <InlineMath math="S = 2R"/>이다. 다음 detection은 bearing 0, range 3 m에서 나왔다. 세 particle은 heading만 다르다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("heading of the particle", "particle의 heading")}</th>
                    <th>{t("likelihood of A", "A의 likelihood")}</th>
                    <th>{t("likelihood of B", "B의 likelihood")}</th>
                    <th>{t("decision with", "판단")} <InlineMath math="p_0 = 0.03"/></th>
                    <th>{t("normalized weight", "정규화한 weight")}</th>
                </tr>
                </thead>
                <tbody>
                <tr><td>0</td><td>53.1</td><td><InlineMath math="7.4\cdot10^{-10}"/></td><td>A</td><td>0.941</td></tr>
                <tr><td>0.2 rad</td><td><InlineMath math="7.9\cdot10^{-4}"/></td><td>3.30</td><td>B</td><td>0.059</td></tr>
                <tr><td>0.6 rad</td><td><InlineMath math="2.0\cdot10^{-42}"/></td><td><InlineMath math="7.4\cdot10^{-10}"/></td><td>{t("new landmark", "새 landmark")}</td><td>0.0005</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        All three associations are kept, each in its own map. The gate corresponds to{" "}
                        <InlineMath math="d^2 < 15.0"/> here. A particle with a wrong association predicts later
                        observations badly, receives small weights and tends to disappear at resampling.
                    </p>
                    <p>
                        The scenario office01_unknown_ids tests this. It has the path and the ten landmarks of
                        office01_landmarks, but observations carry no id, 10 % of the visible landmarks are missed, and
                        one false detection per step is added on average. The heading noise is doubled to{" "}
                        <InlineMath math="\sigma_\theta = 0.07"/>, which is also declared to the filter. With{" "}
                        <InlineMath math="M = 100"/> and <InlineMath math="p_0 = 0.03"/>, over 100 seeds:
                    </p>
                </>}
                ko={<>
                    <p>
                        세 가지 association이 저마다의 지도에 모두 남는다. 이 예에서 gate는 <InlineMath math="d^2 < 15.0"/>에 해당한다. association이 틀린
                        particle은 이후의 관측을 잘 예측하지 못해 weight가 작아지고, resampling에서 사라지기 쉽다.
                    </p>
                    <p>
                        시나리오 office01_unknown_ids로 이를 시험할 수 있다. 경로와 landmark 열 개는 office01_landmarks와 같다. 관측에 id가 없고, 보이는
                        landmark의 10 %를 놓치며, 스텝마다 평균 한 개의 false detection이 더해진다. heading noise는 두 배인{" "}
                        <InlineMath math="\sigma_\theta = 0.07"/>이고 필터에도 같은 값을 주었다. <InlineMath math="M = 100"/>,{" "}
                        <InlineMath math="p_0 = 0.03"/>으로 시드 100개를 실행한 결과는 다음과 같다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("observations", "관측")}</th>
                    <th>{t("mean ATE (m)", "평균 ATE (m)")}</th>
                    <th className="whitespace-nowrap">{t("median", "중앙값")}</th>
                    <th className="whitespace-nowrap">{t("largest", "최댓값")}</th>
                    <th>{t("landmarks in the best map", "weight가 가장 큰 particle의 landmark 수")}</th>
                </tr>
                </thead>
                <tbody>
                <tr><td>{t("ids given", "id가 주어짐")}</td><td className="whitespace-nowrap">0.142 ± 0.008</td><td>0.115</td><td>0.41</td><td>10.0</td></tr>
                <tr><td>{t("no ids, one false detection per step", "id 없음, 스텝당 false detection 한 개")}</td><td className="whitespace-nowrap">0.135 ± 0.008</td><td>0.116</td><td>0.43</td><td>33.9</td></tr>
                <tr><td>{t("no ids, no false detections", "id 없음, false detection 없음")}</td><td className="whitespace-nowrap">0.156 ± 0.019</td><td>0.125</td><td>1.87</td><td>10.6</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    The value after ± is the standard error of the mean. Within this error the trajectories are as
                    accurate without ids as with them, although one of the 100 runs without false detections failed
                    with an ATE of 1.87 m. The map does suffer: each false detection creates a landmark, and this
                    implementation has no step that removes landmarks that are never seen again. Montemerlo &amp; Thrun
                    (2003) treat FastSLAM with unknown data association in detail.
                </p>}
                ko={<p>
                    ± 뒤의 값은 평균의 표준오차다. 이 오차 범위 안에서 trajectory의 정확도는 id가 있을 때와 다르지 않다. 다만 false detection이 없는 100회 가운데
                    한 번은 ATE가 1.87 m로 실패했다. 지도는 나빠진다. false detection마다 landmark가 하나씩 생기는데, 이 구현에는 다시 관측되지 않는 landmark를
                    지우는 단계가 없다. association을 모를 때의 FastSLAM은 Montemerlo &amp; Thrun(2003)이 자세히 다룬다.
                </p>}
            />

            <h2>{t("A Balanced Binary Tree of Landmarks", "Landmark의 balanced binary tree")}</h2>
            <T
                en={<>
                    <p>
                        Resampling copies particles, and a particle contains a map of <InlineMath math="N"/> landmarks.
                        If the maps are arrays, every resampling costs <InlineMath math="O(MN)"/>, even though one
                        observation changes only one landmark per particle. Montemerlo et al. (2002) store the
                        Gaussians as the leaves of a balanced binary tree. Nodes are never modified. An update creates a
                        new leaf and new copies of the inner nodes on the path from the root to it, and these copies
                        point to the unchanged subtrees of the old tree:
                    </p>
                </>}
                ko={<>
                    <p>
                        resampling은 particle을 복사하는데, particle에는 landmark <InlineMath math="N"/>개의 지도가 들어 있다. 지도를 배열로 두면
                        resampling마다 <InlineMath math="O(MN)"/>이 든다. 관측 하나가 particle마다 바꾸는 landmark는 하나뿐인데도 그렇다. Montemerlo et
                        al.(2002)은 Gaussian을 balanced binary tree의 leaf에 저장한다. 한번 만든 노드는 수정하지 않는다. 갱신할 때는 leaf를 새로 만들고, root에서
                        그 leaf까지의 inner node를 복사한다. 복사한 노드는 이전 tree에서 바뀌지 않은 subtree를 그대로 가리킨다.
                    </p>
                </>}
            />
            <CanvasFigure tight modal={<TreeFigure scale={modalScale(TREE.width, TREE.height)}/>}
                          bodyClassName="w-fit"
                          label={t("Updating landmark 2 of 8. Four nodes are new, and the dashed edges lead to subtrees shared with the old tree",
                                   "landmark 8개 중 2번의 갱신. 새 노드는 네 개이고, 점선은 이전 tree와 공유하는 subtree로 이어진다")}>
                <TreeFigure/>
            </CanvasFigure>
            <BlockMath math="\underbrace{1 + \lceil \log_2 N \rceil}_{\text{nodes created by one update}} \quad \text{instead of} \quad \underbrace{2N - 1}_{\text{nodes of the whole tree}}"/>
            <Terms items={[
                ["N", t("number of landmarks, the leaves of the tree", "landmark의 수. tree의 leaf 수와 같다")],
                ["\\lceil \\log_2 N \\rceil", t("depth of the tree: the inner nodes on the path to one leaf", "tree의 depth. leaf 하나까지의 경로에 있는 inner node의 수다")],
            ]}/>
            <T
                en={<p>
                    For <InlineMath math="N = 8"/> these are 4 and 15 nodes, for <InlineMath math="N = 1000"/> they are
                    11 and 1999. Copying a particle now means copying its pose and one pointer to the root, which is{" "}
                    <InlineMath math="O(1)"/>. A step with a constant number of observations costs{" "}
                    <InlineMath math="O(M \log N)"/>. Particles that descend from the same ancestor also share the memory
                    of all landmarks they have not observed since.
                </p>}
                ko={<p>
                    <InlineMath math="N = 8"/>이면 4개와 15개, <InlineMath math="N = 1000"/>이면 11개와 1999개다. 이제 particle을 복사할 때는
                    pose와 root를 가리키는 포인터 하나만 복사하면 되므로 <InlineMath math="O(1)"/>이다. 한 스텝의 관측 수가 상수이면 스텝의 비용은{" "}
                    <InlineMath math="O(M \log N)"/>이다. 조상이 같은 particle들은 그 뒤로 관측하지 않은 landmark의 메모리도 함께 쓴다.
                </p>}
            />

            <h2>{t("Particle Depletion and Inconsistency", "Particle depletion과 inconsistency")}</h2>
            <T
                en={<p>
                    A particle represents a whole trajectory, but only its newest pose is ever sampled. Resampling
                    removes a particle together with its past, and nothing creates new alternatives for that past. If
                    the parents are drawn independently (multinomial resampling), two particles have the same parent
                    with probability
                </p>}
                ko={<p>
                    particle은 trajectory 전체를 나타내지만 새로 sampling하는 것은 가장 최근 pose뿐이다. resampling은 particle을 그 과거와 함께 없애고, 없어진 과거의
                    대안은 다시 만들어지지 않는다. 부모를 독립적으로 뽑는다면(multinomial resampling) 두 particle의 부모가 같을 확률은 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{aligned} P(\text{same parent}) &= \sum_{i=1}^{M} \bigl(w^{[i]}\bigr)^2 = \frac{1}{N_{\text{eff}}} \\[6pt] P(\text{distinct after } s \text{ resamplings}) &= \prod_{j=1}^{s} \Bigl(1 - \frac{1}{N_{\text{eff},j}}\Bigr) \end{aligned}"/>
            <Terms items={[
                ["M,\\ w^{[i]}", <T en={<>number of particles and normalized weight of particle <InlineMath math="i"/></>} ko={<>particle 수와 particle <InlineMath math="i"/>의 정규화된 weight</>}/>],
                ["N_{\\text{eff}}", <T en={<>effective sample size, between 1 and <InlineMath math="M"/>, derived on the page of the <PageLink slug="particle_filter">particle filter</PageLink></>} ko={<>effective sample size. 1과 <InlineMath math="M"/> 사이의 값이며 <PageLink slug="particle_filter">particle filter</PageLink> 페이지에서 유도했다</>}/>],
                ["s", t("new term: number of resamplings since the step in question", "새로 추가된 항. 해당 스텝 이후에 resampling을 한 횟수")],
                ["N_{\\text{eff},j}", <T en={<>effective sample size at resampling <InlineMath math="j"/></>} ko={<><InlineMath math="j"/>번째 resampling에서의 effective sample size</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The product tends to 0 for any fixed <InlineMath math="M"/>. The number of distinct ancestors
                        that the current particles have at a past step can therefore only fall, until one is left. The
                        systematic resampling used here has less variance than independent draws, but the same effect.
                        Measured on loop01_ring (one lap of 59 steps around a block with four landmarks,{" "}
                        <InlineMath math="\sigma_{xy} = 0.05"/>, <InlineMath math="\sigma_\theta = 0.035"/>, averages
                        over 100 seeds):
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="M"/>이 얼마이든 이 곱은 0으로 간다. 따라서 현재 particle들이 과거의 한 스텝에서 갖는 서로 다른 조상의 수는 줄어들기만
                        하고, 결국 하나만 남는다. 여기서 쓰는 systematic resampling은 독립적으로 뽑을 때보다 분산이 작지만 같은 현상이 생긴다. landmark 네 개가
                        있는 블록을 59 스텝에 한 바퀴 도는 loop01_ring에서 측정한 결과는 다음과 같다(<InlineMath math="\sigma_{xy} = 0.05"/>,{" "}
                        <InlineMath math="\sigma_\theta = 0.035"/>, 시드 100개의 평균).
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("steps before the end", "마지막에서 거슬러 간 스텝")}</th>
                    <th>0</th><th>1</th><th>2</th><th>5</th><th>10</th><th>14</th><th>{t("58 (start)", "58 (출발)")}</th>
                </tr>
                </thead>
                <tbody>
                <tr><td className="whitespace-nowrap"><InlineMath math="M = 10"/></td><td>10</td><td>3.0</td><td>1.7</td><td>1.0</td><td>1.0</td><td>1.0</td><td>1.0</td></tr>
                <tr><td className="whitespace-nowrap"><InlineMath math="M = 100"/></td><td>100</td><td>29.6</td><td>13.5</td><td>3.2</td><td>1.8</td><td>1.3</td><td>1.0</td></tr>
                <tr><td className="whitespace-nowrap"><InlineMath math="M = 1000"/></td><td>1000</td><td>295</td><td>140</td><td>28.0</td><td>12.5</td><td>7.3</td><td>1.4</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        With 100 particles about three distinct trajectories remain five steps back. When the robot
                        returns to its start after 59 steps, all particles share one estimate of the first part of the
                        lap. The loop closure can select among the recent poses, but no particle is left that placed the
                        first landmarks differently.
                    </p>
                    <p>
                        This makes the filter <strong>inconsistent</strong>: the error becomes larger than the
                        uncertainty it reports. Once the maps of all particles descend from one ancestor, the spread
                        between them no longer contains the pose error of that time, while the 2×2 covariances keep
                        shrinking with every observation. Bailey, Nieto &amp; Nebot (2006) found in simulation that the
                        estimate degenerates with time, whatever the number of particles and the density of landmarks,
                        and that FastSLAM is optimistic about its uncertainty in the long run. The same can be measured
                        here by driving several laps of loop01_ring and counting how often the true landmark coordinate
                        lies within two standard deviations of the estimate at the end (100 seeds). A consistent Gaussian
                        estimate reaches 95 %.
                    </p>
                </>}
                ko={<>
                    <p>
                        particle이 100개이면 다섯 스텝 전에 서로 다른 trajectory는 세 개쯤 남는다. 로봇이 59 스텝 만에 출발점으로 돌아왔을 때는 모든 particle이 처음 구간에
                        대해 같은 추정을 공유한다. loop closure는 최근 pose 가운데서 고를 수 있을 뿐이다. 처음 본 landmark를 다른 자리에 놓은 particle은 남아 있지
                        않다.
                    </p>
                    <p>
                        그 결과 필터는 <strong>inconsistent</strong>해진다. 실제 오차가 필터가 내는 불확실성보다 커진다는 뜻이다. 모든 particle의 지도가 조상 하나에서 나온
                        뒤에는 지도 사이의 차이에 그 시점의 pose 오차가 더 이상 들어 있지 않다. 반면 2×2 covariance는 관측할 때마다 계속 작아진다. Bailey, Nieto
                        &amp; Nebot(2006)은 시뮬레이션에서 particle 수나 landmark 밀도와 상관없이 추정이 시간에 따라 나빠지고, FastSLAM이 장기적으로 불확실성을
                        낮게 추정한다는 것을 보였다. 여기서는 loop01_ring을 여러 바퀴 돌게 한 다음, landmark의 실제 좌표가 추정값에서 표준편차의 두 배 안에 들어오는 비율을
                        마지막 스텝에서 측정했다(시드 100개). consistent한 Gaussian 추정이면 95 %다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("laps (steps)", "바퀴 수 (스텝)")}</th>
                    <th>EKF-SLAM</th>
                    <th>FastSLAM 1.0, <InlineMath math="M = 100"/></th>
                </tr>
                </thead>
                <tbody>
                <tr><td>1 (59)</td><td>95 %</td><td>14 %</td></tr>
                <tr><td>2 (117)</td><td>92 %</td><td>8 %</td></tr>
                <tr><td>4 (233)</td><td>92 %</td><td>5 %</td></tr>
                <tr><td>8 (465)</td><td>90 %</td><td>4 %</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    The mean ATE of FastSLAM stays between 0.304 and 0.312 m over these laps, so the estimate does not
                    get worse in this scenario. What fails is the uncertainty attached to it. Resampling only when{" "}
                    <InlineMath math="N_{\text{eff}}"/> is small, a better proposal distribution (FastSLAM 2.0) and more
                    particles delay the loss of ancestors. They do not prevent it.
                </p>}
                ko={<p>
                    이 실험에서 FastSLAM의 평균 ATE는 0.304–0.312 m에 머문다. 이 시나리오에서는 추정값 자체가 더 나빠지지 않으며, 틀리는 것은 추정값에 붙은
                    불확실성이다. <InlineMath math="N_{\text{eff}}"/>가 작을 때만 resampling하거나, 더 나은 proposal distribution을 쓰거나(FastSLAM
                    2.0), particle을 늘리면 조상이 줄어드는 것을 늦출 수 있다. 그러나 막지는 못한다.
                </p>}
            />

            <h2>{t("Comparison with EKF-SLAM", "EKF-SLAM과의 비교")}</h2>
            <T
                en={<p>
                    Both filters receive the same observations and odometry with the ids given, and both declare the noise
                    that the simulator uses. Each value is the mean over 100 scenario seeds, with the standard error for
                    the ATE. The filter draws its own random numbers from a seed independent of the simulator, and it
                    resamples when <InlineMath math="N_{\text{eff}} < M/2"/>. The last two columns give the share of
                    coordinates of the final pose and of the landmarks whose error is at most two reported standard
                    deviations.
                </p>}
                ko={<p>
                    두 필터에 같은 관측과 odometry를 주고 id도 알려 주었으며, 필터가 가정하는 노이즈도 시뮬레이터와 같게 두었다. 각 값은 시나리오 시드 100개의 평균이고, ATE에는
                    표준오차를 함께 적었다. FastSLAM의 난수는 시뮬레이터와 독립인 시드에서 뽑고, resampling은{" "}
                    <InlineMath math="N_{\text{eff}} < M/2"/>일 때 한다. 마지막 두 열은 최종 pose와 landmark의 좌표 가운데, 오차가 필터가 낸 표준편차의 두 배
                    이하인 것의 비율이다.
                </p>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("scenario", "시나리오")}</th>
                    <th>{t("filter", "필터")}</th>
                    <th>ATE (m)</th>
                    <th>landmark rmse (m)</th>
                    <th>{t("pose within 2σ", "2σ 안의 pose")}</th>
                    <th>{t("landmarks within 2σ", "2σ 안의 landmark")}</th>
                </tr>
                </thead>
                <tbody>
                <tr><td rowSpan={4}>office01_landmarks</td><td>EKF-SLAM</td><td className="whitespace-nowrap">0.082 ± 0.004</td><td>0.091</td><td>96 %</td><td>95 %</td></tr>
                <tr><td className="whitespace-nowrap"><InlineMath math="M = 10"/></td><td className="whitespace-nowrap">0.176 ± 0.010</td><td>0.196</td><td>32 %</td><td>35 %</td></tr>
                <tr><td className="whitespace-nowrap"><InlineMath math="M = 100"/></td><td className="whitespace-nowrap">0.109 ± 0.005</td><td>0.126</td><td>61 %</td><td>46 %</td></tr>
                <tr><td className="whitespace-nowrap"><InlineMath math="M = 1000"/></td><td className="whitespace-nowrap">0.101 ± 0.006</td><td>0.117</td><td>81 %</td><td>68 %</td></tr>
                <tr><td rowSpan={4}>loop01_ring</td><td>EKF-SLAM</td><td className="whitespace-nowrap">0.219 ± 0.012</td><td>0.128</td><td>96 %</td><td>95 %</td></tr>
                <tr><td className="whitespace-nowrap"><InlineMath math="M = 10"/></td><td className="whitespace-nowrap">0.422 ± 0.021</td><td>0.374</td><td>23 %</td><td>11 %</td></tr>
                <tr><td className="whitespace-nowrap"><InlineMath math="M = 100"/></td><td className="whitespace-nowrap">0.312 ± 0.018</td><td>0.275</td><td>50 %</td><td>14 %</td></tr>
                <tr><td className="whitespace-nowrap"><InlineMath math="M = 1000"/></td><td className="whitespace-nowrap">0.247 ± 0.014</td><td>0.203</td><td>74 %</td><td>32 %</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        EKF-SLAM is more accurate and consistent on both scenarios. They suit it: the maps are small, the
                        ids are known, and the pose uncertainty stays small enough for the linearization. More particles
                        bring FastSLAM closer. The motion noise is wide compared with what the range and bearing
                        measurements allow, so few of the proposed poses fit the observations. On office01_landmarks the
                        mean <InlineMath math="N_{\text{eff}}"/> before resampling is 9.6 of 100 particles, and on
                        loop01_ring it is 17.3.
                    </p>
                    <p>
                        FastSLAM is worthwhile under other conditions. Its cost grows with{" "}
                        <InlineMath math="\log N"/> instead of <InlineMath math="N^2"/>: Montemerlo et al. (2002)
                        simulated maps of up to 50,000 landmarks, which are out of reach for a dense covariance. And it can
                        keep several associations at the same time.
                    </p>
                </>}
                ko={<>
                    <p>
                        두 시나리오 모두에서 EKF-SLAM이 더 정확하고 consistent하다. EKF-SLAM에 유리한 조건이기 때문이다. 지도가 작고 id를 알며, pose의 불확실성이 선형화가
                        유효할 만큼 작다. particle을 늘리면 FastSLAM의 결과가 EKF-SLAM에 가까워진다. range와 bearing을 몇 개만 관측해도 pose의 범위가 좁아지는데
                        motion noise는 그보다 훨씬 넓다. 그래서 motion model에서 뽑은 pose 가운데 관측과 맞는 것이 적다. particle이 100개일 때 resampling 직전{" "}
                        <InlineMath math="N_{\text{eff}}"/>의 평균은 office01_landmarks에서 9.6, loop01_ring에서 17.3이다.
                    </p>
                    <p>
                        FastSLAM이 유리한 조건은 따로 있다. 비용이 <InlineMath math="N^2"/>이 아니라 <InlineMath math="\log N"/>에 따라 늘어난다.
                        Montemerlo et al.(2002)은 dense covariance로는 다룰 수 없는 landmark 50,000개의 지도까지 시뮬레이션했다. 여러 association을
                        동시에 유지할 수 있다는 것도 장점이다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <table>
                <thead>
                <tr>
                    <th>{t("operation", "연산")}</th>
                    <th>{t("arrays", "배열")}</th>
                    <th>balanced tree</th>
                    <th>EKF-SLAM</th>
                </tr>
                </thead>
                <tbody>
                <tr><td>prediction</td><td><InlineMath math="O(M)"/></td><td><InlineMath math="O(M)"/></td><td><InlineMath math="O(N)"/></td></tr>
                <tr><td>{t("observation with a known id", "id를 아는 관측 하나")}</td><td><InlineMath math="O(M)"/></td><td><InlineMath math="O(M \log N)"/></td><td><InlineMath math="O(N^2)"/></td></tr>
                <tr><td>resampling</td><td><InlineMath math="O(MN)"/></td><td><InlineMath math="O(M)"/></td><td>{t("none", "없음")}</td></tr>
                <tr><td>{t("detection without id, all landmarks compared", "id가 없는 관측 하나, 모든 landmark와 비교")}</td><td><InlineMath math="O(MN)"/></td><td><InlineMath math="O(MN)"/></td><td><InlineMath math="O(N^2)"/></td></tr>
                <tr><td>{t("memory, worst case", "메모리(최악의 경우)")}</td><td><InlineMath math="O(MN)"/></td><td><InlineMath math="O(MN)"/></td><td><InlineMath math="O(N^2)"/></td></tr>
                </tbody>
            </table>
            <T
                en={<ul>
                    <li><strong>Exact limits.</strong> With noise-free odometry and{" "}
                        <InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/> all particles follow the true trajectory. The
                        landmark estimates then equal those of EKF-SLAM, which is checked by a test in the repository. With{" "}
                        <InlineMath math="M = 1"/> the weights have no effect, and the pose is dead reckoning with added
                        noise.</li>
                    <li><strong>Convergence.</strong> For a fixed time the weighted particles approach the posterior of the
                        linearized landmark model as <InlineMath math="M \to \infty"/>. A longer loop needs more particles,
                        because fewer distinct ancestors remain at the time the first landmarks were placed.</li>
                    <li><strong>Searching landmarks.</strong> Comparing a detection with every landmark is linear in{" "}
                        <InlineMath math="N"/>. Montemerlo et al. (2002) suggest a k-d tree over the landmark positions to
                        reduce this. The implementation here compares all of them, since its maps are small.</li>
                </ul>}
                ko={<ul>
                    <li><strong>극한에서의 값.</strong> odometry에 노이즈가 없고 <InlineMath math="\sigma_{xy} = \sigma_\theta = 0"/>이면 모든
                        particle이 실제 trajectory를 따른다. 이때 landmark 추정은 EKF-SLAM과 같으며, 저장소의 테스트로 확인한다.{" "}
                        <InlineMath math="M = 1"/>이면 weight가 아무 역할을 하지 않아서 pose는 노이즈를 더한 dead reckoning이 된다.</li>
                    <li><strong>수렴.</strong> 시각을 고정하고 <InlineMath math="M \to \infty"/>로 보내면, weight를 가진 particle의 분포는 선형화한 landmark
                        모델의 posterior에 수렴한다. loop가 길수록 particle이 더 많이 필요하다. 첫 landmark들을 지도에 넣은 시점까지
                        남아 있는 서로 다른 조상이 적어지기 때문이다.</li>
                    <li><strong>Landmark 탐색.</strong> 관측을 모든 landmark와 비교하면 비용이 <InlineMath math="N"/>에 비례한다. Montemerlo et
                        al.(2002)은 landmark 위치의 k-d tree로 이를 줄이자고 제안한다. 이 구현은 지도가 작으므로 모두 비교한다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state is a list of <InlineMath math="M"/> particles, each with a pose, a weight and a pointer to
                    the root of its landmark tree. One step moves all particles, processes the observations with the
                    landmark EKFs while accumulating the log-likelihood of each particle, and resamples if the weights
                    have become too uneven.
                </p>}
                ko={<p>
                    상태는 particle <InlineMath math="M"/>개의 목록이고, particle마다 pose, weight, 자기 landmark tree의 root를 가리키는 포인터를
                    가진다. 스텝마다 모든 particle을 움직이고, landmark별 EKF로 관측을 처리하면서 particle의 log-likelihood를 더한다. weight가 지나치게 한쪽으로
                    쏠리면 resampling한다.
                </p>}
            />
            <Pseudocode code={`state  M particles: pose x[i], weight w[i] = 1/M, map T[i] = tree of (μ, Σ)

step(u, z):
    # 1. prediction
    for each particle i:  x[i] ← x[i] ⊕ (u + ε),  ε ~ N(0, diag(σ_xy², σ_xy², σ_θ²))
    # 2. landmark updates
    for each observation z and particle i:
        n ← id of z
            # without ids: argmax over T[i] of N(z; ẑ_n, S_n), new if it is ≤ p₀
        if n is new:
            T[i] ← append(μ = h⁻¹(x[i], z), Σ = B⁻¹RB⁻ᵀ)
            ℓ[i] += log p₀             # only without ids
        else:
            ẑ ← h(x[i], μ_n);  S ← BΣ_nBᵀ + R;  K ← Σ_nBᵀS⁻¹
            ℓ[i] += log N(z; ẑ, S)     # before the update
            T[i] ← replace leaf n by (μ_n + K(z − ẑ), (I − KB)Σ_n)
    # 3. weights
    w[i] ← w[i] · exp(ℓ[i] − max ℓ), normalized
    # 4. resampling
    if a weight changed and 1/Σw² < threshold · M:
        systematic resampling: copy pose and tree pointer, w[i] ← 1/M
    # 5. output
    pose ← weighted mean
    landmarks ← mean and covariance of the mixture Σ w[i] N(μ[i], Σ[i])`}
            />
            <T
                en={<ol>
                    <li><strong>Prediction.</strong> Each particle receives its own noise sample. This is the only place
                        where new poses are created.</li>
                    <li><strong>Landmark updates.</strong> The likelihood uses <InlineMath math="S"/> and{" "}
                        <InlineMath math="\hat z"/> from before the update. Using the updated landmark would count the
                        observation twice. Without ids, the candidates are the landmarks known before the step, so two
                        detections of one step cannot merge into a landmark created in that step.</li>
                    <li><strong>Weights.</strong> The largest log-likelihood is subtracted before the exponential, since
                        products of densities can underflow for all particles at once.</li>
                    <li><strong>Resampling.</strong> A threshold of 1 resamples in every step whose observations changed a
                        weight, which is the scheme of the original paper. The default is 0.5. A threshold of 0 never
                        resamples, and after some steps one particle holds almost all the weight.</li>
                    <li><strong>Output.</strong> The heading is averaged through its sine and cosine. Without ids the maps have
                        no common numbering, so the map of the particle with the largest weight is reported.</li>
                </ol>}
                ko={<ol>
                    <li><strong>Prediction.</strong> particle마다 노이즈를 따로 뽑는다. 새 pose가 만들어지는 곳은 여기뿐이다.</li>
                    <li><strong>Landmark update.</strong> likelihood는 update 전의 <InlineMath math="S"/>와{" "}
                        <InlineMath math="\hat z"/>로 계산한다. update한 landmark를 쓰면 같은 관측을 두 번 세게 된다. id가 없을 때 비교 대상은 이 스텝
                        전에 알던 landmark다. 그래서 같은 스텝의 두 detection이 그 스텝에 만든 landmark 하나로 합쳐지지 않는다.</li>
                    <li><strong>Weight.</strong> 밀도의 곱은 모든 particle에서 한꺼번에 underflow할 수 있으므로, 가장 큰 log-likelihood를 뺀 다음 지수를
                        취한다.</li>
                    <li><strong>Resampling.</strong> threshold가 1이면 관측으로 weight가 바뀐 모든 스텝에서 resampling하며, 이것이 원 논문의 방식이다.
                        기본값은 0.5다. 0이면 resampling하지 않고, 몇 스텝이 지나면 particle 하나가 weight를 거의 다 갖는다.</li>
                    <li><strong>출력.</strong> heading은 sin과 cos의 평균으로 구한다. id가 없으면 지도마다 landmark의 번호가 다르므로, weight가 가장 큰
                        particle의 지도를 출력한다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The sandbox runs the filter in the browser. Thin blue lines are the trajectories of all particles,
                        traced back through their ancestors, and the small dots are the landmark means of every particle.
                        The slider below the timeline selects one particle and draws its trajectory and its map in pink.
                        In office01_landmarks, step through the first observations and compare a few particles: each has
                        its landmarks in slightly different places, displaced together with its pose.
                    </p>
                    <p>
                        In loop01_ring the thin lines fan out only near the current pose. Further back they have merged
                        into one, which is the depletion described above. In office01_unknown_ids every particle also makes
                        its own associations, and the extra landmarks come from false detections. The noise of that
                        scenario is <InlineMath math="\sigma_\theta = 0.07"/>, twice the value of the other two, and the preset sets{" "}
                        <code>sigma_theta</code> to match. The ATE is 0.0799. With <code>sigma_theta</code> at 0.035 the filter
                        assumes too little noise, and the ATE is 0.1134.
                    </p>
                    <p>
                        A single run says little about a setting. With the seed of loop01_ring, 10 particles
                        give an ATE of 0.2920 and 100 particles one of 0.1886, while the averages over 100 seeds are 0.422
                        and 0.312. With <code>resample_threshold</code> = 0 in office01_landmarks the ATE rises from 0.1080
                        to 0.1974.
                    </p>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 필터를 브라우저에서 실행한다. 가는 파란 선은 조상을 거슬러 올라가 그린 모든 particle의 trajectory이고, 작은 점은 particle마다
                        가진 landmark의 평균이다. 타임라인 아래의 슬라이더로 particle 하나를 고르면 그 trajectory와 지도가 분홍색으로 나타난다. office01_landmarks에서
                        처음 몇 관측을 한 단계씩 넘기며 particle을 비교해 보면, landmark의 위치가 조금씩 다르고 pose가 어긋난 만큼 함께 옮겨져 있다.
                    </p>
                    <p>
                        loop01_ring에서는 가는 선이 현재 pose 근처에서만 갈라진다. 조금만 거슬러 올라가면 선이 하나로 합쳐지며, 이것이 위에서 설명한 particle depletion이다.
                        office01_unknown_ids에서는 particle마다 association도 따로 한다. 남는 landmark는 false detection에서 생긴 것이다. 이 시나리오의
                        노이즈는 <InlineMath math="\sigma_\theta = 0.07"/>로, 다른 두 시나리오의 두 배이고, 프리셋은{" "}
                        <code>sigma_theta</code>를 같은 값으로 맞춘다. 이때 ATE는 0.0799다. <code>sigma_theta</code>를 0.035로 두면 필터가 노이즈를
                        실제보다 작게 가정하게 되고 ATE는 0.1134다.
                    </p>
                    <p>
                        한 번의 실행으로 설정의 좋고 나쁨을 판단하기는 어렵다. loop01_ring의 시드에서는 particle 10개의 ATE가 0.2920이고 100개의 ATE가
                        0.1886이지만, 시드 100개의 평균은 각각 0.422와 0.312다. office01_landmarks에서 <code>resample_threshold</code>를 0으로 두면 ATE가
                        0.1080에서 0.1974로 커진다.
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "office01_landmarks"}, {name: "loop01_ring"}, {name: "office01_unknown_ids", params: {sigma_theta: 0.07}}]}
                run={runFastSlam1}
                params={{
                    seed: 42, n_particles: 100, resample_threshold: 0.5, new_landmark_likelihood: 0.03, x0: 0.875, y0: 4.625,
                    theta_deg: 0, sigma_xy: 0.05, sigma_theta: 0.035, sigma_range: 0.05, sigma_bearing: 0.03,
                }}
                chips={[
                    {key: "n_particles", values: [100, 200, 1, 10]},
                    {key: "resample_threshold", values: [0.5, 1, 0]},
                    {key: "sigma_theta", values: [0.035, 0.07]},
                ]}
                label={t("FastSLAM 1.0: the trajectories and the maps of the individual particles",
                         "FastSLAM 1.0. particle마다 가진 trajectory와 지도")}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    These are the repository's Python and C++ sources. Both draw the same random numbers in the same order and
                    produce identical results, and the sandbox above runs a TypeScript version of the same algorithm. The
                    2×2 products are written out by entries, and the covariance update uses the Joseph form, as in EKF-SLAM.
                </p>}
                ko={<p>
                    저장소의 Python·C++ 소스다. 두 구현은 같은 난수를 같은 순서로 뽑아 같은 결과를 내며, 위 sandbox는 같은 알고리즘을 TypeScript로 옮긴 것이다. 2×2
                    행렬의 곱은 원소별로 풀어 썼고, covariance update에는 EKF-SLAM과 같이 Joseph form을 쓴다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/slam/filter_based/fastslam_1.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/slam/filter_based/fastslam_1.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/slam/filter_based/fastslam_1.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/slam/filter_based/fastslam_1.hpp`,
                            },
                            {
                                name: "cpp/src/filter_based/fastslam_1.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/filter_based/fastslam_1.cpp`,
                            },
                        ],
                    },
                ]}
            />

            <h2>References</h2>
            <ol>
                <li>
                    M. Montemerlo, S. Thrun, D. Koller, B. Wegbreit.{" "}
                    <a href="https://cdn.aaai.org/AAAI/2002/AAAI02-089.pdf" target="_blank" rel="noopener noreferrer">
                        FastSLAM: A Factored Solution to the Simultaneous Localization and Mapping Problem
                    </a>. AAAI, pp. 593–598, 2002.
                </li>
                <li>
                    M. Montemerlo, S. Thrun.{" "}
                    <a href="https://dblp.org/rec/conf/icra/MontemerloT03" target="_blank" rel="noopener noreferrer">
                        Simultaneous Localization and Mapping with Unknown Data Association Using FastSLAM
                    </a>. ICRA, pp. 1985–1991, 2003.
                </li>
                <li>
                    M. Montemerlo, S. Thrun, D. Koller, B. Wegbreit.{" "}
                    <a href="https://ijcai.org/proceedings/2003/164" target="_blank" rel="noopener noreferrer">
                        FastSLAM 2.0: An Improved Particle Filtering Algorithm for Simultaneous Localization and Mapping that Provably Converges
                    </a>. IJCAI, 2003.
                </li>
                <li>
                    T. Bailey, J. Nieto, E. Nebot.{" "}
                    <a href="https://doi.org/10.1109/ROBOT.2006.1641748" target="_blank" rel="noopener noreferrer">
                        Consistency of the FastSLAM Algorithm
                    </a>. ICRA, pp. 424–429, 2006.
                </li>
                <li>
                    K. Murphy.{" "}
                    <a href="https://papers.nips.cc/paper/1716-bayesian-map-learning-in-dynamic-environments" target="_blank" rel="noopener noreferrer">
                        Bayesian Map Learning in Dynamic Environments
                    </a>. NIPS, 1999.
                </li>
                <li>
                    A. Doucet, N. de Freitas, K. Murphy, S. Russell.{" "}
                    <a href="https://arxiv.org/abs/1301.3853" target="_blank" rel="noopener noreferrer">
                        Rao-Blackwellised Particle Filtering for Dynamic Bayesian Networks
                    </a>. UAI, 2000.
                </li>
            </ol>
        </>
    )
}

export default FastSlam1Page
