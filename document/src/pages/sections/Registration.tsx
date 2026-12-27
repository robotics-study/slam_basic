import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {InlineMath} from "../../components/math/Tex";
import CanvasFigure from "../../components/CanvasFigure";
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
                    <li><strong>ICP</strong> (Besl &amp; McKay 1992) — point-to-point correspondence, a closed-form rigid
                        solve, and iteration. Later registration methods are usually compared against it.</li>
                    <li><strong>NDT</strong> (Biber &amp; Strasser 2003) — fits a Gaussian to each cell of the reference
                        scan and scores the new scan against those distributions. Within a cell the objective is a smooth
                        function of the pose, so its gradient and Hessian are available in closed form.</li>
                </ul>}
                ko={<ul>
                    <li><strong>ICP</strong>(Besl &amp; McKay 1992) — point-to-point correspondence, rigid transform의 closed-form solution, 반복으로
                        이루어진다. 이후의 registration 방법은 대개 ICP와 비교해 평가한다.</li>
                    <li><strong>NDT</strong>(Biber &amp; Strasser 2003) — 기준 스캔의 셀마다 Gaussian을 맞추고 새 스캔을
                        그 분포들로 score를 계산한다. 셀 안에서 objective function이 pose에 대해 매끄러우므로 gradient와 Hessian을
                        해석적으로 구할 수 있다.</li>
                </ul>}
            />
        </>
    )
}

export default Registration
