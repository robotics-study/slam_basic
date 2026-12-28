import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import CanvasFigure from "../../components/CanvasFigure";
import PageLink from "../../components/PageLink";
import {useCanvasColors} from "../../libs/useTheme";

// registration 섹션 소개 — 바퀴 없는 odometry. 정적 피겨: 같은 벽의 두 스캔이 어긋난 채로
// (왼쪽) 만나고, rigid transform을 풀면(오른쪽) 겹친다.

// 작은 벽 조각 point cloud (정적). 왼쪽 패널은 map 점(점선 호)과 scan 점(실선 호)이 어긋나 있고,
// 오른쪽은 정렬 후 — 같은 점이 겹친다.
const MAP_PTS: Array<[number, number]> = [
    [14, 30], [20, 22], [28, 16], [37, 12], [47, 10], [57, 10], [67, 12], [76, 16],
];
const SCAN_PTS: Array<[number, number]> = MAP_PTS.map(([x, y]) => [x + 9, y + 6]);

function cloudLayer(pts: Array<[number, number]>, color: string, alpha: number) {
    return (
        <Shape listening={false} fill={color} opacity={alpha} sceneFunc={(ctx, shape) => {
            for (const [x, y] of pts) {
                ctx.beginPath();
                ctx.arc(x, y, 2.6, 0, Math.PI * 2);
                ctx.fillStrokeShape(shape);
            }
        }}/>
    )
}

const AlignFigure = () => {
    const colors = useCanvasColors();
    // 피겨 안의 캡션도 언어 전환을 따른다.
    const lang = useLang().lang;
    const t = (en: string, ko: string) => (lang === "ko" ? ko : en);
    return (
        <div className="flex flex-wrap items-start justify-center gap-6 my-5">
            <figure className="m-0">
                <Stage width={92} height={54} listening={false}>
                    <Layer>
                        {cloudLayer(MAP_PTS, colors.muted, 0.8)}
                        {cloudLayer(SCAN_PTS, colors.accent, 0.95)}
                    </Layer>
                </Stage>
                <figcaption className="text-xs text-muted text-center mt-1 block">
                    {t("two scans, misaligned", "어긋난 두 스캔")}
                </figcaption>
            </figure>
            <figure className="m-0">
                <Stage width={92} height={54} listening={false}>
                    <Layer>
                        {cloudLayer(MAP_PTS, colors.muted, 0.8)}
                        {cloudLayer(MAP_PTS, colors.accent, 0.95)}
                    </Layer>
                </Stage>
                <figcaption className="text-xs text-muted text-center mt-1 block">
                    {t("after solving the rigid transform", "rigid transform을 푼 뒤")}
                </figcaption>
            </figure>
        </div>
    );
};

// registration 섹션 소개 페이지.
const Registration = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The filtering section relied on odometry, which slips and drifts. Registration measures motion in
                    another way: take two scans of the same walls and solve for the rigid transform between them. No
                    wheel measurement is involved. The LiDAR-inertial algorithms of the filter_based section also depend
                    on matching scans like this.
                </p>}
                ko={<p>
                    filtering 섹션은 odometry에 의존했다. 바퀴는 미끄러지고 오차는 쌓인다. registration은 움직임을
                    다른 방법으로 잰다. 같은 벽을 본 두 스캔을 놓고 둘 사이의 rigid transform을 푼다. 바퀴 측정은 쓰지
                    않는다. filter_based 섹션의 LiDAR-inertial 알고리즘도 이런 scan matching에 기반한다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    Given a reference point cloud <InlineMath math="\mathcal{M}"/> (the map or the previous scan) and a
                    new scan <InlineMath math="\mathcal{S}"/>, find the rigid motion{" "}
                    <InlineMath math="T \in SE(2)"/> that best aligns them. In ICP, "best" means the smallest sum of
                    squared residuals over the correspondences. The result is a relative pose, so applying it to
                    consecutive scans and composing the results gives a trajectory, just as odometry does.
                </p>}
                ko={<p>
                    기준 point cloud <InlineMath math="\mathcal{M}"/>(지도 또는 이전 스캔)과 새 스캔{" "}
                    <InlineMath math="\mathcal{S}"/>이 주어졌을 때, 둘을 가장 잘 맞추는 rigid motion{" "}
                    <InlineMath math="T \in SE(2)"/>를 찾는다. ICP에서는 correspondence 사이의 residual 제곱합이 가장 작은 변환이
                    답이다. 결과가 relative pose이므로, 연속된 스캔에 차례로 적용해 합성하면 odometry처럼 trajectory를 얻는다.
                </p>}
            />

            <BlockMath math="T^{*} = \arg\min_{T = (R, t)} \sum_{i} \rho\bigl(d(R\,q_i + t,\ \mathcal M)\bigr)"/>
            <Terms items={[
                ["T = (R, t)", <T en={<>new term: the rigid motion: a rotation by <InlineMath math="\theta"/> and a translation, three parameters in the plane</>} ko={<>새로 추가된 항. rigid motion. <InlineMath math="\theta"/>만큼의 회전과 translation이며 평면에서는 파라미터가 세 개다</>}/>],
                ["q_i", <T en={<>new term: a point of the new scan <InlineMath math="\mathcal S"/>, in the frame of the new scan</>} ko={<>새로 추가된 항. 새 스캔 <InlineMath math="\mathcal S"/>의 점. 새 스캔의 frame에서 나타낸다</>}/>],
                ["d(\\cdot,\\ \\mathcal M)", t("new term: how far a transformed point is from the reference. ICP uses the distance to the nearest point, NDT the Mahalanobis distance to the distribution of a cell", "새로 추가된 항. 변환한 점이 기준에서 얼마나 떨어져 있는지. ICP는 closest point까지의 거리를, NDT는 셀의 분포까지의 Mahalanobis distance를 쓴다")],
                ["\\rho", t("new term: the loss. The square is optimal for Gaussian noise, and a bounded loss limits the influence of points that have no counterpart", "새로 추가된 항. loss. 제곱은 Gaussian 노이즈에 대해 최적이고, 값에 상한이 있는 loss는 대응하는 점이 없는 점의 영향을 제한한다")],
            ]}/>
            <T
                en={<>
                    <p>
                        This objective has two sources of difficulty. The set of points is unordered, so which point
                        corresponds to which is unknown and depends on <InlineMath math="T"/>. And the two scans do
                        not sample the same points of the wall: the beams hit it at different places, and some
                        surfaces are visible from one pose only. The minimum is therefore not zero even without sensor
                        noise.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 objective가 어려운 이유는 두 가지다. 점들에 순서가 없으므로 어느 점이 어느 점에 대응하는지 모르고, 그 대응은 <InlineMath math="T"/>에
                        따라 달라진다. 또한 두 스캔은 벽의 같은 점을 측정하지 않는다. 빔이 맞는 위치가 다르고, 한쪽 pose에서만 보이는 면도 있다. 그래서 센서 노이즈가 없어도 최솟값은
                        0이 아니다.
                    </p>
                </>}
            />

            <CanvasFigure label={t("Registration = solve for the transform between point clouds", "registration: 두 point cloud 사이의 변환 구하기")} tight>
                <AlignFigure/>
            </CanvasFigure>

            <h2>{t("Limits of Wheel Odometry", "Wheel odometry의 한계")}</h2>
            <T
                en={<p>
                    Wheel odometry is dead reckoning: every slip is integrated into the trajectory and never removed. A
                    scanner measures displacement relative to the walls, so wheel slip does not affect it. Composing
                    scan-to-scan estimates still accumulates error, but the error comes from the registration and not
                    from the wheels. Registration also needs structure in the scene. In a featureless corridor the motion
                    along the corridor cannot be determined, and repeated geometry can lead to a wrong match.
                </p>}
                ko={<p>
                    wheel odometry는 dead reckoning이다. 미끄러짐으로 생긴 오차가 trajectory에 적분되고, 스스로 없어지지
                    않는다. 스캐너는 벽을 기준으로 이동량을 재므로 바퀴의 미끄러짐에 영향을 받지 않는다. 스캔 사이의
                    추정을 이어 붙이면 여기서도 오차는 쌓이지만, 그 원인은 바퀴가 아니라 registration error다. registration에는
                    장면의 구조가 필요하다. feature가 없는 복도에서는 복도 방향의 움직임을 정할 수 없고, 같은 형상이
                    반복되는 곳에서는 엉뚱한 위치에 맞을 수 있다.
                </p>}
            />

            <h2>{t("Composing Relative Poses and Drift", "Relative pose의 합성과 drift")}</h2>
            <T
                en={<>
                    <p>
                        Scan-to-scan registration gives the pose of scan <InlineMath math="t"/> in the frame of scan{" "}
                        <InlineMath math="t-1"/>. The trajectory is obtained by composition, and so is its error.
                    </p>
                </>}
                ko={<>
                    <p>
                        scan-to-scan registration의 결과는 스캔 <InlineMath math="t-1"/>의 frame에서 본 스캔{" "}
                        <InlineMath math="t"/>의 pose다. trajectory는 이를 합성해 얻고, 오차도 함께 합성된다.
                    </p>
                </>}
            />
            <BlockMath math="x_t = x_{t-1} \oplus \Delta_t, \qquad \Sigma_t = J_1\,\Sigma_{t-1}\,J_1^\top + J_2\,\Sigma_\Delta\,J_2^\top"/>
            <Terms items={[
                ["x_t", <T en={<>new term: the pose <InlineMath math="(x, y, \theta)"/> of scan <InlineMath math="t"/> in the world frame</>} ko={<>새로 추가된 항. world frame에서 본 스캔 <InlineMath math="t"/>의 pose <InlineMath math="(x, y, \theta)"/></>}/>],
                ["\\Delta_t", t("new term: the relative pose returned by registration", "새로 추가된 항. registration이 돌려준 relative pose")],
                ["\\oplus", t("new term: pose composition: rotate the relative translation by the heading of the first pose, add it, and add the angles", "새로 추가된 항. pose의 합성. relative translation을 첫 pose의 heading만큼 돌려 더하고, 각도끼리 더한다")],
                ["\\Sigma_t,\\ \\Sigma_\\Delta", t("new term: covariance of the pose and of one registration result, whose errors are taken as independent", "새로 추가된 항. pose의 covariance와 registration 한 번의 covariance. 오차는 서로 독립이라고 본다")],
                ["J_1,\\ J_2", <T en={<>new term: Jacobians of <InlineMath math="\oplus"/> with respect to its first and second argument</>} ko={<>새로 추가된 항. <InlineMath math="\oplus"/>를 첫째, 둘째 인자로 미분한 Jacobian</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        Translation errors add like a random walk, but heading errors do more damage. A heading error
                        at step <InlineMath math="k"/> rotates everything after it, so it is multiplied by the
                        remaining distance. For a straight path of <InlineMath math="n"/> steps of length{" "}
                        <InlineMath math="s"/> with independent heading errors of standard deviation{" "}
                        <InlineMath math="\sigma_\theta"/> per step, the lateral position error has variance
                    </p>
                </>}
                ko={<>
                    <p>
                        translation 오차는 random walk처럼 쌓이지만 heading 오차의 영향은 더 크다. 스텝 <InlineMath math="k"/>에서 생긴
                        heading 오차는 그 뒤의 경로 전체를 돌려 놓으므로 남은 거리만큼 곱해진다. 길이 <InlineMath math="s"/>인 스텝{" "}
                        <InlineMath math="n"/>번을 직진하고 스텝마다 표준편차 <InlineMath math="\sigma_\theta"/>인 독립 heading 오차가
                        생기면, 옆 방향 위치 오차의 분산은 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="\operatorname{Var}[y_n] \approx s^2\sigma_\theta^2 \sum_{k=1}^{n-1} k^2 = s^2\sigma_\theta^2\,\frac{(n-1)\,n\,(2n-1)}{6} \approx \frac{s^2\sigma_\theta^2\,n^3}{3}"/>
            <Terms items={[
                ["y_n", <T en={<>new term: lateral position after <InlineMath math="n"/> steps of a path that should be straight</>} ko={<>새로 추가된 항. 직선이어야 할 경로에서 <InlineMath math="n"/> 스텝 뒤의 옆 방향 위치</>}/>],
                ["s,\\ n", t("step length (m) and number of steps", "스텝 길이(m)와 스텝 수")],
                ["\\sigma_\\theta", t("new term: standard deviation of the heading error of one registration (rad)", "새로 추가된 항. registration 한 번의 heading 오차의 표준편차(rad)")],
                ["k", t("new term: number of steps that remain after the error is made", "새로 추가된 항. 오차가 생긴 뒤에 남은 스텝 수")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> With <InlineMath math="s = 0.25"/> m, 400 steps (100 m) and{" "}
                        <InlineMath math="\sigma_\theta = 0.1°"/> the standard deviation is 2.0 m. Independent
                        translation errors of 5 mm per step contribute only <InlineMath math="0.005\sqrt{400} = 0.1"/>{" "}
                        m. The standard deviation grows as <InlineMath math="n^{3/2}"/>, so doubling the length of the
                        path multiplies it by about 2.8.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> <InlineMath math="s = 0.25"/> m, 400 스텝(100 m),{" "}
                        <InlineMath math="\sigma_\theta = 0.1°"/>이면 표준편차는 2.0 m다. 스텝마다 5 mm인 독립 translation 오차가 기여하는
                        것은 <InlineMath math="0.005\sqrt{400} = 0.1"/> m뿐이다. 표준편차는 <InlineMath math="n^{3/2}"/>에 비례하므로
                        경로가 두 배로 길어지면 약 2.8배가 된다.
                    </p>
                </>}
            />
            <h3>{t("Scan-to-Scan and Scan-to-Map", "Scan-to-scan과 scan-to-map")}</h3>
            <T
                en={<>
                    <p>
                        The number of compositions can be reduced by choosing the reference differently. The
                        algorithms on the pages of this section use the previous scan, which always overlaps well but
                        adds an error at every step. Matching against a <em>keyframe</em> composes only when the
                        keyframe changes. Matching against an accumulated map ties the scan to points seen many steps
                        ago, so the error does not grow while the robot stays in a mapped area. The reference is then
                        built from estimated poses, however, and a wrong scan placed in the map damages later matches.
                        None of these choices removes drift on a long path through new terrain. That requires
                        recognizing an earlier place, which is the subject of the graph_based section.
                    </p>
                </>}
                ko={<>
                    <p>
                        기준을 다르게 잡으면 합성 횟수를 줄일 수 있다. 이 섹션의 알고리즘들은 직전 스캔을 기준으로 쓴다. 겹치는 부분이 늘 많지만 스텝마다 오차가 더해진다.{" "}
                        <em>keyframe</em>에 맞추면 keyframe이 바뀔 때만 합성한다. 누적한 지도에 맞추면 오래전에 본 점과 직접 비교하므로, 이미 지도에 있는 영역에 머무는
                        동안에는 오차가 커지지 않는다. 그 대신 기준이 추정한 pose로 만들어지므로, 잘못 놓은 스캔 하나가 이후의 매칭을 망칠 수 있다. 처음 가는 길이 길게 이어지면 어느
                        방법으로도 drift를 없앨 수 없다. 전에 지나간 장소를 알아보아야 하며, 이는 graph_based 섹션에서 다룬다.
                    </p>
                </>}
            />

            <h2>{t("Correspondence and Alignment", "Correspondence와 Alignment")}</h2>
            <T
                en={<p>
                    ICP alternates two steps until convergence. First, given a pose guess, it pairs each point with its
                    nearest neighbor. Then, with the pairs fixed, it computes the best rigid transform in closed form (in
                    2D, a centroid alignment plus one rotation). The alignment is optimal for the given pairs, but the
                    pairs depend on the current guess, so the process has to be repeated and the initial guess matters.
                    NDT replaces the pairing with a lookup: each point is scored by the distribution of the cell it falls
                    in, and the pose is improved with Newton's method. It is iterative too, and it also needs a
                    reasonable initial guess.
                </p>}
                ko={<p>
                    ICP는 두 단계를 수렴할 때까지 번갈아 수행한다. 먼저 현재 pose 추정값에서 각 점을 closest point와 짝짓는다.
                    그다음 짝을 고정하고 최적의 rigid transform을 closed-form solution으로 구한다(2D에서는 중심 정렬과 회전 하나). 정렬은
                    주어진 짝에 대해 최적이지만, 짝 자체가 현재 추정에 의존한다. 그래서 반복이 필요하고 initial guess가
                    중요하다. NDT는 짝짓기를 셀 조회로 바꾼다. 각 점이 속한 셀의 분포로 score를 계산하고,
                    Newton's method로 pose를 개선한다. NDT 역시 반복법이며 적당한 initial guess가 필요하다.
                </p>}
            />

            <h2>{t("Representing a Scan with Distributions", "스캔을 정규분포로 나타내기")}</h2>
            <T
                en={<ul>
                    <li><strong>ICP</strong> (Besl &amp; McKay 1992): point-to-point correspondence, a closed-form rigid
                        solve, and iteration. Later registration methods are usually compared against it.</li>
                    <li><strong>Point-to-plane and Generalized ICP</strong> (Chen &amp; Medioni 1992; Segal, Haehnel &amp;
                        Thrun 2009): the distance to the local plane replaces the distance to the point, and GICP describes
                        the neighborhood of every point by a covariance (<PageLink slug="gicp"/>). This page treats 3D
                        scans with six unknowns.</li>
                    <li><strong>NDT</strong> (Biber &amp; Strasser 2003): fits a Gaussian to each cell of the reference
                        scan and scores the new scan against those distributions. Within a cell the objective is a smooth
                        function of the pose, so its gradient and Hessian are available in closed form.</li>
                </ul>}
                ko={<ul>
                    <li><strong>ICP</strong>(Besl &amp; McKay 1992): point-to-point correspondence, rigid transform의 closed-form solution, 반복으로
                        이루어진다. 이후의 registration 방법은 대개 ICP와 비교해 평가한다.</li>
                    <li><strong>Point-to-plane ICP와 Generalized ICP</strong>(Chen &amp; Medioni 1992, Segal, Haehnel &amp; Thrun 2009): 점까지의 거리 대신
                        점 둘레의 평면까지의 거리를 쓴다. GICP는 점마다 주변의 모양을 covariance로 나타낸다(<PageLink slug="gicp"/>). 이 페이지에서는 미지수가 여섯 개인 3D 스캔을
                        다룬다.</li>
                    <li><strong>NDT</strong>(Biber &amp; Strasser 2003): 기준 스캔의 셀마다 Gaussian을 맞추고 새 스캔을
                        그 분포들로 score를 계산한다. 셀 안에서 objective function이 pose에 대해 매끄러우므로 gradient와 Hessian을
                        해석적으로 구할 수 있다.</li>
                </ul>}
            />
            <table>
                <thead>
                <tr>
                    <th></th>
                    <th>ICP</th>
                    <th>NDT</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>{t("reference", "기준의 표현")}</td>
                    <td>{t("raw points", "점 그대로")}</td>
                    <td>{t("mean and covariance per cell", "셀마다 평균과 covariance")}</td>
                </tr>
                <tr>
                    <td>{t("association", "대응")}</td>
                    <td>{t("nearest point, recomputed every iteration", "closest point, 반복마다 다시 찾음")}</td>
                    <td>{t("cell that contains the point", "점이 들어 있는 셀")}</td>
                </tr>
                <tr>
                    <td>{t("step", "한 번의 갱신")}</td>
                    <td>{t("closed-form rigid alignment", "rigid alignment의 closed-form solution")}</td>
                    <td>{t("Newton step on the score", "score에 대한 Newton step")}</td>
                </tr>
                <tr>
                    <td>{t("cost per iteration", "반복당 비용")}</td>
                    <td><T en={<><InlineMath math="O(nm)"/>, or <InlineMath math="O(n\log m)"/> with a k-d tree</>} ko={<><InlineMath math="O(nm)"/>, k-d tree를 쓰면 <InlineMath math="O(n\log m)"/></>}/></td>
                    <td><InlineMath math="O(n)"/></td>
                </tr>
                <tr>
                    <td>{t("convergence near the solution", "해 근처의 수렴")}</td>
                    <td>{t("linear for point-to-point", "point-to-point이면 linear")}</td>
                    <td>{t("quadratic while the cells of the points do not change", "점이 속한 셀이 바뀌지 않는 동안 quadratic")}</td>
                </tr>
                <tr>
                    <td>{t("main parameter", "주요 파라미터")}</td>
                    <td>{t("rejection distance", "짝을 버리는 거리")}</td>
                    <td>{t("cell size", "셀 크기")}</td>
                </tr>
                <tr>
                    <td>{t("typical failure", "대표적인 실패")}</td>
                    <td>{t("wrong pairs from a poor initial guess", "initial guess가 나쁠 때의 잘못된 짝")}</td>
                    <td>{t("points outside occupied cells contribute nothing", "분포가 있는 셀 밖의 점은 기여하지 않음")}</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        Here <InlineMath math="n"/> is the number of points of the new scan and <InlineMath math="m"/>{" "}
                        that of the reference. Both methods find a local optimum. A wrong result can have a small
                        residual, so a system that uses registration also checks the overlap, the residual and the
                        conditioning of the problem before accepting a result.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="n"/>은 새 스캔의 점 개수, <InlineMath math="m"/>은 기준의 점 개수다. 두 방법 모두 local optimum을
                        찾는다. 틀린 결과라도 residual은 작을 수 있으므로, registration을 쓰는 시스템은 결과를 받아들이기 전에 겹친 비율, residual, 문제의
                        conditioning을 함께 확인한다.
                    </p>
                </>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    P. J. Besl, N. D. McKay,{" "}
                    <a href="https://doi.org/10.1109/34.121791" target="_blank" rel="noopener noreferrer">
                        <em>A Method for Registration of 3-D Shapes</em>
                    </a>,
                    IEEE Transactions on Pattern Analysis and Machine Intelligence 14(2):239–256, 1992 — ICP.
                </li>
                <li>
                    A. Segal, D. Haehnel, S. Thrun,{" "}
                    <a href="https://doi.org/10.15607/RSS.2009.V.021" target="_blank" rel="noopener noreferrer">
                        <em>Generalized-ICP</em>
                    </a>,
                    Robotics: Science and Systems V, 2009 — GICP.
                </li>
                <li>
                    P. Biber, W. Strasser,{" "}
                    <a href="https://doi.org/10.1109/IROS.2003.1249285" target="_blank" rel="noopener noreferrer">
                        <em>The Normal Distributions Transform: A New Approach to Laser Scan Matching</em>
                    </a>,
                    Proc. IEEE/RSJ Int. Conf. on Intelligent Robots and Systems (IROS), 2743–2748, 2003 — NDT.
                </li>
                <li>
                    F. Lu, E. Milios,{" "}
                    <a href="https://doi.org/10.1023/A:1008854305733" target="_blank" rel="noopener noreferrer">
                        <em>Globally Consistent Range Scan Alignment for Environment Mapping</em>
                    </a>,
                    Autonomous Robots 4(4):333–349, 1997 — registration results as constraints between poses, solved
                    together.
                </li>
            </ol>

        </>
    )
}

export default Registration
