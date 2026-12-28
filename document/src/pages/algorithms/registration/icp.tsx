import {T, useTr} from "../../../libs/i18n";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import PageLink from "../../../components/PageLink";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import {SandboxScene} from "../../../components/panels/Sandbox";
import {runIcp} from "../../../libs/algorithms/icp";
import pyImpl from "../../../../../python/slam/registration/icp.py?raw";
import cppImpl from "../../../../../cpp/src/registration/icp.cpp?raw";
import cppHeader from "../../../../../cpp/include/slam/registration/icp.hpp?raw";

const REPO = "https://github.com/robotics-study/slam_basic"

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

            <T
                en={<>
                    <p>
                        <strong>Given</strong> are two finite point sets, the source <InlineMath math="\{q_j\}"/> and
                        the target <InlineMath math="\{p_i\}"/>, each in the robot frame of its own scan.{" "}
                        <strong>Sought</strong> are a rotation <InlineMath math="R"/> and a translation{" "}
                        <InlineMath math="t"/> that carry the source onto the target. The assumptions are that the
                        walls do not move, that most source points have a counterpart in the target, and that the
                        motion is small enough for the nearest target point to be a useful guess of that counterpart.
                        If the counterparts were known, the problem would be an ordinary least-squares fit with a
                        closed-form solution. Since they are not known, ICP alternates between guessing them and
                        solving the fit.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주어지는 것</strong>은 두 유한한 점 집합, source <InlineMath math="\{q_j\}"/>와 target{" "}
                        <InlineMath math="\{p_i\}"/>이며, 각각 자기 스캔의 robot frame에서 나타낸다. <strong>구하는 것</strong>은 source를
                        target에 겹치는 회전 <InlineMath math="R"/>과 translation <InlineMath math="t"/>다. 가정은 세 가지다. 벽은 움직이지
                        않는다. source 점의 대부분은 target에 대응하는 점이 있다. 움직임이 작아서 가장 가까운 target 점을 그 대응점의 추측으로 쓸 만하다. 대응점을 안다면
                        closed-form solution이 있는 보통의 least-squares 문제다. 모르기 때문에 ICP는 대응점을 추측하는 단계와 푸는 단계를 번갈아 수행한다.
                    </p>
                </>}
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
                    <Terms items={[
                        ["q_j,\\ p_j", "new term: a source point and the target point paired with it"],
                        ["\\hat R,\\ \\hat t", "new term: rotation and translation with the smallest sum of squared distances"],
                        ["SO(2)", <>new term: the set of rotation matrices of the plane: orthogonal with determinant <InlineMath math="+1"/></>],
                    ]}/>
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
                    <Terms items={[
                        ["z_j,\\ w_j", <>new term: source and target points relative to the centroids <InlineMath math="\bar q"/>, <InlineMath math="\bar p"/> of the kept pairs</>],
                        ["\\theta", "new term: the rotation angle"],
                        ["\\text{den},\\ \\text{num}", <>new term: sums of inner products and of cross products of the pairs, written <InlineMath math="D"/> and <InlineMath math="N"/> in the proof</>],
                    ]}/>
                    <BlockMath math="\hat\theta = \operatorname{atan2}(\text{num}, \text{den})"/>
                    <Terms items={[
                        ["\\hat\\theta", <>the optimal angle. <InlineMath math="\hat R = R(\hat\theta)"/> and <InlineMath math="\hat t = \bar p - \hat R\,\bar q"/></>],
                    ]}/>
                </>}
                ko={<>
                    <p>
                        짝이 고정되어 있으면 point-to-point 오차를 최소로 하는 회전과 translation을 선형화 없이 구할 수 있다.
                    </p>
                    <BlockMath math="(\hat R, \hat t) = \arg\min_{R \in SO(2),\, t} \sum_j \lVert R q_j + t - p_j \rVert^2"/>
                    <Terms items={[
                        ["q_j,\\ p_j", "새로 추가된 항. source 점과 그 점에 짝지어진 target 점"],
                        ["\\hat R,\\ \\hat t", "새로 추가된 항. 거리의 제곱합이 가장 작은 회전과 translation"],
                        ["SO(2)", <>새로 추가된 항. 평면의 회전행렬 집합. determinant가 <InlineMath math="+1"/>인 직교행렬이다</>],
                    ]}/>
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
                    <Terms items={[
                        ["z_j,\\ w_j", <>새로 추가된 항. 남은 쌍의 중심 <InlineMath math="\bar q"/>, <InlineMath math="\bar p"/>를 뺀 source 점과 target 점</>],
                        ["\\theta", "새로 추가된 항. 회전각"],
                        ["\\text{den},\\ \\text{num}", <>새로 추가된 항. 쌍마다 구한 내적의 합과 외적의 합. 증명에서는 <InlineMath math="D"/>, <InlineMath math="N"/>으로 쓴다</>],
                    ]}/>
                    <BlockMath math="\hat\theta = \operatorname{atan2}(\text{num}, \text{den})"/>
                    <Terms items={[
                        ["\\hat\\theta", <>최적 회전각. <InlineMath math="\hat R = R(\hat\theta)"/>, <InlineMath math="\hat t = \bar p - \hat R\,\bar q"/>이다</>],
                    ]}/>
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

            <h3>{t("An Example with Three Pairs", "쌍 세 개의 예제")}</h3>
            <T
                en={<>
                    <p>
                        Let the source be <InlineMath math="(0,0), (3,0), (0,3)"/>, paired with{" "}
                        <InlineMath math="(1, 2), (3.4, 3.8), (-0.8, 4.4)"/>. The centroids are{" "}
                        <InlineMath math="\bar q = (1, 1)"/> and <InlineMath math="\bar p = (1.2, 3.4)"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        source <InlineMath math="(0,0), (3,0), (0,3)"/>이 차례로{" "}
                        <InlineMath math="(1, 2), (3.4, 3.8), (-0.8, 4.4)"/>와 짝지어졌다고 하자. 중심은{" "}
                        <InlineMath math="\bar q = (1, 1)"/>, <InlineMath math="\bar p = (1.2, 3.4)"/>다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th><InlineMath math="z_j"/></th>
                    <th><InlineMath math="w_j"/></th>
                    <th><InlineMath math="z_xw_x + z_yw_y"/></th>
                    <th><InlineMath math="z_xw_y - z_yw_x"/></th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>(−1, −1)</td>
                    <td>(−0.2, −1.4)</td>
                    <td>1.6</td>
                    <td>1.2</td>
                </tr>
                <tr>
                    <td>(2, −1)</td>
                    <td>(2.2, 0.4)</td>
                    <td>4.0</td>
                    <td>3.0</td>
                </tr>
                <tr>
                    <td>(−1, 2)</td>
                    <td>(−2.0, 1.0)</td>
                    <td>4.0</td>
                    <td>3.0</td>
                </tr>
                <tr>
                    <td>{t("sum", "합")}</td>
                    <td></td>
                    <td>9.6</td>
                    <td>7.2</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The angle is <InlineMath math="\hat\theta = \operatorname{atan2}(7.2, 9.6) = 36.87°"/>, with{" "}
                        <InlineMath math="\cos\hat\theta = 0.8"/> and <InlineMath math="\sin\hat\theta = 0.6"/>. The
                        translation is <InlineMath math="\hat t = (1.2, 3.4) - (0.8 - 0.6,\ 0.6 + 0.8) = (1, 2)"/>.
                        The three residuals are zero, so the pairs were related by an exact rigid motion.
                    </p>
                </>}
                ko={<>
                    <p>
                        회전각은 <InlineMath math="\hat\theta = \operatorname{atan2}(7.2, 9.6) = 36.87°"/>이고{" "}
                        <InlineMath math="\cos\hat\theta = 0.8"/>, <InlineMath math="\sin\hat\theta = 0.6"/>이다.
                        translation은 <InlineMath math="\hat t = (1.2, 3.4) - (0.8 - 0.6,\ 0.6 + 0.8) = (1, 2)"/>다. 세
                        residual이 모두 0이므로 이 쌍들은 정확한 rigid motion으로 이어져 있었다.
                    </p>
                </>}
            />
            <Proof title={t("Theorem (the solution by SVD, including the reflection case)", "정리 (SVD로 구한 해와 reflection 경우)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Let <InlineMath math="H = \sum_j z_jw_j^\top = UDV^\top"/> be a
                            singular value decomposition with <InlineMath math="D = \mathrm{diag}(d_1, d_2)"/>,{" "}
                            <InlineMath math="d_1 \ge d_2 \ge 0"/>. The optimal rotation is{" "}
                            <InlineMath math="\hat R = V\,\mathrm{diag}(1, s)\,U^\top"/> with{" "}
                            <InlineMath math="s = \det(VU^\top) = \pm1"/>.
                        </p>
                        <p>
                            <strong>Proof.</strong> The sum to be maximized is a trace, since{" "}
                            <InlineMath math="\langle Rz_j, w_j\rangle = \operatorname{tr}(Rz_jw_j^\top)"/>:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> <InlineMath math="H = \sum_j z_jw_j^\top = UDV^\top"/>이 singular
                            value decomposition이고 <InlineMath math="D = \mathrm{diag}(d_1, d_2)"/>,{" "}
                            <InlineMath math="d_1 \ge d_2 \ge 0"/>이라고 하자. 최적 회전은{" "}
                            <InlineMath math="\hat R = V\,\mathrm{diag}(1, s)\,U^\top"/>이고,{" "}
                            <InlineMath math="s = \det(VU^\top) = \pm1"/>이다.
                        </p>
                        <p>
                            <strong>증명.</strong>{" "}
                            <InlineMath math="\langle Rz_j, w_j\rangle = \operatorname{tr}(Rz_jw_j^\top)"/>이므로 최대화할 합은
                            trace다.
                        </p>
                    </>}
                />
                <BlockMath math="\begin{gathered} \sum_j \langle Rz_j, w_j\rangle = \operatorname{tr}(RH) = \operatorname{tr}(R\,UDV^\top) = \operatorname{tr}(MD) = m_{11}d_1 + m_{22}d_2, \\[6pt] M = V^\top R\,U \end{gathered}"/>
                <Terms items={[
                    ["H", t("2×2 cross-covariance matrix of the centered pairs", "중심을 뺀 쌍들의 2×2 cross-covariance 행렬")],
                    ["U,\\ D,\\ V", <T en={<>factors of the singular value decomposition of <InlineMath math="H"/></>} ko={<><InlineMath math="H"/>의 singular value decomposition의 인수</>}/>],
                    ["M,\\ m_{ii}", <T en={<>an orthogonal matrix that depends on <InlineMath math="R"/>, and its diagonal entries</>} ko={<><InlineMath math="R"/>에 의존하는 직교행렬과 그 diagonal 원소</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            <InlineMath math="M"/> is orthogonal and <InlineMath math="\det M = \det(V)\det(U) = s"/>,
                            because <InlineMath math="\det R = 1"/>. If <InlineMath math="s = 1"/>, the entries
                            satisfy <InlineMath math="m_{ii} \le 1"/>, so the maximum <InlineMath math="d_1 + d_2"/>{" "}
                            is reached at <InlineMath math="M = I"/>. If <InlineMath math="s = -1"/>,{" "}
                            <InlineMath math="M"/> is a reflection{" "}
                            <InlineMath math="\begin{pmatrix} \cos\alpha & \sin\alpha \\ \sin\alpha & -\cos\alpha \end{pmatrix}"/>,
                            the trace is <InlineMath math="(d_1 - d_2)\cos\alpha"/>, and the maximum is at{" "}
                            <InlineMath math="\alpha = 0"/>, that is <InlineMath math="M = \mathrm{diag}(1, -1)"/>. In
                            both cases <InlineMath math="\hat R = VMU^\top"/>. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            Without the factor <InlineMath math="s"/> the formula <InlineMath math="VU^\top"/> can
                            return a reflection when the points are nearly collinear or very noisy. The formula with
                            atan2 cannot, because it searches only over rotations. In the example above,{" "}
                            <InlineMath math="H = \begin{pmatrix} 6.6 & 1.2 \\ -6 & 3 \end{pmatrix}"/> has the
                            singular values 9 and 3, and their sum 12 equals{" "}
                            <InlineMath math="\sqrt{9.6^2 + 7.2^2}"/>, the maximum found by the other route.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="M"/>은 직교행렬이고, <InlineMath math="\det R = 1"/>이므로{" "}
                            <InlineMath math="\det M = \det(V)\det(U) = s"/>다. <InlineMath math="s = 1"/>이면 원소들이{" "}
                            <InlineMath math="m_{ii} \le 1"/>을 만족하므로 <InlineMath math="M = I"/>에서 최댓값{" "}
                            <InlineMath math="d_1 + d_2"/>를 얻는다. <InlineMath math="s = -1"/>이면 <InlineMath math="M"/>은
                            reflection{" "}
                            <InlineMath math="\begin{pmatrix} \cos\alpha & \sin\alpha \\ \sin\alpha & -\cos\alpha \end{pmatrix}"/>이고
                            trace는 <InlineMath math="(d_1 - d_2)\cos\alpha"/>이므로, 최댓값은{" "}
                            <InlineMath math="\alpha = 0"/>, 즉 <InlineMath math="M = \mathrm{diag}(1, -1)"/>에서 나온다. 두
                            경우 모두 <InlineMath math="\hat R = VMU^\top"/>이다. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <InlineMath math="s"/>를 넣지 않은 식 <InlineMath math="VU^\top"/>은 점들이 거의 일직선이거나 노이즈가 클 때
                            reflection을 돌려줄 수 있다. atan2 식은 회전만 탐색하므로 그런 일이 없다. 위의 예제에서{" "}
                            <InlineMath math="H = \begin{pmatrix} 6.6 & 1.2 \\ -6 & 3 \end{pmatrix}"/>의 singular
                            value는 9와 3이고, 합 12는 다른 방법으로 구한 최댓값 <InlineMath math="\sqrt{9.6^2 + 7.2^2}"/>과 같다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Monotone Convergence and Local Minima", "단조 수렴과 local minimum")}</h2>
            <T
                en={<>
                    <p>
                        Each of the two steps minimizes the same cost over one group of unknowns, the pairing or the
                        transformation. The cost therefore never increases. With rejection, the right cost to look at
                        is the truncated one, in which every point contributes at most{" "}
                        <InlineMath math="d_{\max}^2"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        두 단계는 같은 cost를 짝짓기와 변환이라는 두 미지수에 대해 번갈아 최소화한다. 따라서 cost는 늘지 않는다. 쌍을 버리는 경우에는 점 하나의 기여가{" "}
                        <InlineMath math="d_{\max}^2"/>을 넘지 않도록 자른 cost를 보아야 한다.
                    </p>
                </>}
            />
            <BlockMath math="F(R, t) = \sum_j \min\Bigl(\min_i \lVert Rq_j + t - p_i\rVert^2,\ d_{\max}^2\Bigr)"/>
            <Terms items={[
                ["F", t("new term: truncated cost of a transformation: squared distance to the nearest target point, limited for each source point", "새로 추가된 항. 변환의 truncated cost. closest target 점까지의 거리의 제곱이며 점마다 상한이 있다")],
                ["d_{\\max}", t("new term: rejection distance: pairs farther apart are not used in the solve", "새로 추가된 항. 짝을 버리는 거리. 이보다 먼 쌍은 해를 구할 때 쓰지 않는다")],
                ["q_j,\\ p_i", t("source points and target points", "source 점과 target 점")],
            ]}/>
            <Proof title={t("Theorem (the cost never increases, and the iteration ends)", "정리 (cost는 늘지 않고 반복은 끝난다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Monotonicity.</strong> Let <InlineMath math="(R_k, t_k)"/> be the estimate after
                            iteration <InlineMath math="k"/>. Pairing with this estimate gives a kept set{" "}
                            <InlineMath math="\mathcal K"/> with partners <InlineMath math="p_{i(j)}"/>, and
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>단조성.</strong> <InlineMath math="(R_k, t_k)"/>가 <InlineMath math="k"/>번째 반복 뒤의
                            추정값이라고 하자. 이 추정으로 짝지으면 남은 점의 집합 <InlineMath math="\mathcal K"/>와 짝{" "}
                            <InlineMath math="p_{i(j)}"/>가 정해지고 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="F(R_k, t_k) = \sum_{j\in\mathcal K} \lVert R_kq_j + t_k - p_{i(j)}\rVert^2 + (n - |\mathcal K|)\,d_{\max}^2"/>
                <Terms items={[
                    ["n,\\ m", t("numbers of source and target points", "source 점과 target 점의 개수")],
                    ["\\mathcal K,\\ i(j)", <T en={<>the kept source points and the index of the partner of point <InlineMath math="j"/></>} ko={<>남은 source 점의 집합과 점 <InlineMath math="j"/>의 짝의 번호</>}/>],
                    ["R_k,\\ t_k", <T en={<>the estimate after iteration <InlineMath math="k"/></>} ko={<><InlineMath math="k"/>번째 반복 뒤의 추정값</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            The solve minimizes the first sum with <InlineMath math="\mathcal K"/> and the partners
                            fixed, so replacing <InlineMath math="(R_k, t_k)"/> by{" "}
                            <InlineMath math="(R_{k+1}, t_{k+1})"/> does not increase the right-hand side. Pairing
                            again lowers each term or leaves it: a kept point may find a nearer partner or be charged{" "}
                            <InlineMath math="d_{\max}^2"/> if that is less, and a rejected point may come within the
                            threshold. Hence <InlineMath math="F(R_{k+1}, t_{k+1}) \le F(R_k, t_k)"/>. Since{" "}
                            <InlineMath math="F \ge 0"/>, the costs converge.
                        </p>
                        <p>
                            <strong>Termination.</strong> There are finitely many ways to pair <InlineMath math="n"/>{" "}
                            points with <InlineMath math="m"/> points or to reject them, and each pairing determines
                            its transformation uniquely unless num and den are both zero. If the cost stays equal, the
                            old transformation was already the minimizer for the new pairing, so the transformation no
                            longer changes. As long as the cost strictly decreases, no pairing can occur twice. The
                            iteration therefore reaches a fixed point after finitely many steps.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            해를 구하는 단계는 <InlineMath math="\mathcal K"/>와 짝을 고정하고 첫째 합을 최소로 한다. 그러므로{" "}
                            <InlineMath math="(R_k, t_k)"/>를 <InlineMath math="(R_{k+1}, t_{k+1})"/>로 바꾸어도 우변은 커지지
                            않는다. 다시 짝지으면 각 항은 작아지거나 그대로다. 남아 있던 점은 더 가까운 짝을 찾거나, <InlineMath math="d_{\max}^2"/>이 더
                            작으면 그 값으로 바뀐다. 버려졌던 점은 threshold 안으로 들어올 수 있다. 따라서{" "}
                            <InlineMath math="F(R_{k+1}, t_{k+1}) \le F(R_k, t_k)"/>다. <InlineMath math="F \ge 0"/>이므로
                            cost는 수렴한다.
                        </p>
                        <p>
                            <strong>종료.</strong> 점 <InlineMath math="n"/>개를 점 <InlineMath math="m"/>개와 짝짓거나 버리는 방법은
                            유한하고, num과 den이 모두 0인 경우를 빼면 짝이 정해질 때 변환이 하나로 정해진다. cost가 그대로라면 이전 변환이 이미 새 짝에 대한 최적해였으므로
                            변환은 더 변하지 않는다. cost가 줄어드는 동안에는 같은 짝이 두 번 나올 수 없다. 따라서 유한한 횟수 안에 fixed point에 이른다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        Besl &amp; McKay prove this for the version that uses every point, which corresponds to{" "}
                        <InlineMath math="d_{\max} = \infty"/>. The mean over the kept pairs alone is not monotone,
                        because it changes when pairs enter or leave.
                    </p>
                    <p>
                        The theorem says nothing about <em>which</em> fixed point is reached. Take the target points
                        0, 1, 2, 3 on a line, and a source equal to the target shifted by <InlineMath math="-0.6"/>,
                        so that the correct displacement is 0.6. The cost of a displacement <InlineMath math="\tau"/>{" "}
                        can be computed by hand:
                    </p>
                </>}
                ko={<>
                    <p>
                        Besl &amp; McKay는 모든 점을 쓰는 경우, 즉 <InlineMath math="d_{\max} = \infty"/>일 때 이를 증명했다. 남은 쌍만의 평균은
                        쌍이 들고 날 때 값이 바뀌므로 단조롭지 않다.
                    </p>
                    <p>
                        이 정리는 <em>어느</em> fixed point에 이르는지는 말해 주지 않는다. 직선 위의 target 점이 0, 1, 2, 3이고 source는 target을{" "}
                        <InlineMath math="-0.6"/>만큼 옮긴 것이라고 하자. 올바른 변위는 0.6이다. 변위 <InlineMath math="\tau"/>의 cost는 손으로
                        계산할 수 있다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th><InlineMath math="\tau"/></th>
                    <th>−0.15</th>
                    <th>0</th>
                    <th>0.1</th>
                    <th>0.2</th>
                    <th>0.6</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td><InlineMath math="F(\tau)"/></td>
                    <td>0.75</td>
                    <td>0.84</td>
                    <td>1.00</td>
                    <td>0.64</td>
                    <td>0</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        Between <InlineMath math="-0.15"/> and 0.6 there is a hill. Starting from 0, the points{" "}
                        <InlineMath math="-0.6, 0.4, 1.4, 2.4"/> are paired with <InlineMath math="0, 0, 1, 2"/>. The
                        mean of the differences is <InlineMath math="(0.6 - 0.4 - 0.4 - 0.4)/4 = -0.15"/>, and with
                        this displacement the pairs stay the same. ICP stops at <InlineMath math="-0.15"/>. Starting
                        from 0.15 or more it reaches 0.6. For a shift of 0.4 instead of 0.6, all pairs are correct at
                        once and the start from 0 succeeds. For equally spaced points the limit is half the spacing.
                        Real walls are sampled more finely than the motion, but their corners and ends still supply
                        correct pairs, and the estimate creeps toward the solution. The table shows step 1 of the
                        demo, where the true displacement is 0.25 m:
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="-0.15"/>와 0.6 사이에 언덕이 있다. 0에서 시작하면 점{" "}
                        <InlineMath math="-0.6, 0.4, 1.4, 2.4"/>가 <InlineMath math="0, 0, 1, 2"/>와 짝지어진다. 차이의 평균은{" "}
                        <InlineMath math="(0.6 - 0.4 - 0.4 - 0.4)/4 = -0.15"/>이고, 이만큼 옮겨도 짝이 그대로다. ICP는{" "}
                        <InlineMath math="-0.15"/>에서 멈춘다. 0.15 이상에서 시작하면 0.6에 이른다. 옮긴 거리가 0.6이 아니라 0.4이면 처음부터 모든 짝이
                        맞으므로 0에서 시작해도 성공한다. 간격이 일정한 점들에서는 간격의 절반이 한계다. 실제 벽에서는 점 간격이 움직임보다 작지만 모서리와 벽의 끝이 올바른 짝을 주므로,
                        추정이 해를 향해 조금씩 다가간다. 표는 참 변위가 0.25 m인 demo의 스텝 1이다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("iterations", "반복 횟수")}</th>
                    <th>1</th>
                    <th>2</th>
                    <th>3</th>
                    <th>4</th>
                    <th>5</th>
                    <th>8</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td><InlineMath math="dx"/> (m)</td>
                    <td>0.111</td>
                    <td>0.175</td>
                    <td>0.207</td>
                    <td>0.228</td>
                    <td>0.239</td>
                    <td>0.245</td>
                </tr>
                <tr>
                    <td>{t("mean squared distance (10⁻³ m²)", "거리 제곱의 평균 (10⁻³ m²)")}</td>
                    <td>9.87</td>
                    <td>3.26</td>
                    <td>1.70</td>
                    <td>1.00</td>
                    <td>0.83</td>
                    <td>0.78</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The remaining error is roughly halved in each of the first iterations. This linear convergence
                        is typical of the point-to-point form.
                    </p>
                </>}
                ko={<>
                    <p>
                        처음 몇 번은 반복마다 남은 오차가 대략 절반으로 준다. 이런 linear convergence는 point-to-point 형태에서 전형적이다.
                    </p>
                </>}
            />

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
                        comes out as +0.11 instead of +0.25, and ATE rises from 0.021 to 0.477. If <em>every</em> pair is wrong in this way, iteration does not help. For two points spaced 1.0 apart and displaced by 0.6, ICP converges to +0.1. ICP is a local method and only finds the right answer from a sufficiently close initial guess.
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
                        점 두 개를 0.6만큼 옮기면 ICP는 +0.1로 수렴한다. ICP는 local method여서 initial guess가 충분히 가까울 때만 옳은 답을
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

            <h2>{t("The Point-to-Line Variant and Degenerate Geometry", "Point-to-line 변형과 degenerate geometry")}</h2>
            <T
                en={<>
                    <p>
                        Two scans of a wall do not hit the same points, so the distance between paired points is the
                        wrong quantity to minimize. What should vanish is the distance from a point to the{" "}
                        <em>wall</em>. Chen &amp; Medioni (1992) minimize the distance to the tangent plane of the
                        surface, which in the plane is a line:
                    </p>
                </>}
                ko={<>
                    <p>
                        두 스캔은 벽의 같은 점을 맞히지 않으므로, 짝지은 점 사이의 거리는 최소화할 대상으로 알맞지 않다. 0이 되어야 하는 것은 점에서 <em>벽</em>까지의 거리다.
                        Chen &amp; Medioni(1992)는 표면의 접평면까지의 거리를 최소화했다. 2차원에서는 접평면이 직선이 된다.
                    </p>
                </>}
            />
            <BlockMath math="\min_{R, t} \sum_j \bigl(n_j^\top(Rq_j + t - p_j)\bigr)^2"/>
            <Terms items={[
                ["n_j", <T en={<>new term: unit normal of the wall at the target point <InlineMath math="p_j"/>, estimated from its neighbors</>} ko={<>새로 추가된 항. target 점 <InlineMath math="p_j"/>에서 벽의 단위 법선. 이웃한 점들로 추정한다</>}/>],
                ["R,\\ t", t("the rotation and translation to be found", "구하려는 회전과 translation")],
                ["q_j,\\ p_j", t("a source point and its partner", "source 점과 그 짝")],
            ]}/>
            <T
                en={<>
                    <p>
                        A sliding along the wall costs nothing here, so wrong partners on the same wall do no harm.
                        There is no equally simple closed form, and the usual method linearizes the rotation. Let{" "}
                        <InlineMath math="q' = Rq + t"/> be the point under the current estimate, and let the
                        correction be a small motion <InlineMath math="(\delta_x, \delta_y, \delta_\theta)"/> about
                        the origin. The point then moves by{" "}
                        <InlineMath math="(\delta_x - \delta_\theta q'_y,\ \delta_y + \delta_\theta q'_x)"/>. The
                        residual becomes linear, and the normal equations are 3×3:
                    </p>
                </>}
                ko={<>
                    <p>
                        벽을 따라 미끄러지는 것은 cost를 늘리지 않으므로, 같은 벽 위의 잘못된 짝은 해롭지 않다. 이 문제에는 앞과 같은 간단한 closed form이 없어서 보통 회전을
                        선형화한다. 현재 추정으로 옮긴 점을 <InlineMath math="q' = Rq + t"/>라 하고, 보정은 원점을 기준으로 한 작은 움직임{" "}
                        <InlineMath math="(\delta_x, \delta_y, \delta_\theta)"/>라고 하자. 점은{" "}
                        <InlineMath math="(\delta_x - \delta_\theta q'_y,\ \delta_y + \delta_\theta q'_x)"/>만큼 움직인다.
                        residual이 선형이 되고 normal equation은 3×3이다.
                    </p>
                </>}
            />
            <BlockMath math="r_j + a_j^\top\delta \to 0, \qquad a_j = \begin{bmatrix} n_x \\ n_y \\ q'_x n_y - q'_y n_x \end{bmatrix}, \qquad \Bigl(\sum_j a_ja_j^\top\Bigr)\,\delta = -\sum_j a_jr_j"/>
            <Terms items={[
                ["r_j", <T en={<>new term: current signed distance <InlineMath math="n_j^\top(q'_j - p_j)"/> from the point to the line</>} ko={<>새로 추가된 항. 점에서 직선까지의 현재 부호 있는 거리 <InlineMath math="n_j^\top(q'_j - p_j)"/></>}/>],
                ["a_j", t("new term: derivative of this distance with respect to the correction", "새로 추가된 항. 이 거리를 보정으로 미분한 벡터")],
                ["\\delta", <T en={<>new term: the correction <InlineMath math="(\delta_x, \delta_y, \delta_\theta)"/></>} ko={<>새로 추가된 항. 보정 <InlineMath math="(\delta_x, \delta_y, \delta_\theta)"/></>}/>],
                ["n_x,\\ n_y", <T en={<>components of the normal <InlineMath math="n_j"/></>} ko={<>법선 <InlineMath math="n_j"/>의 성분</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        Censi (2008) solves the point-to-line problem without this linearization, and reports
                        quadratic convergence in a finite number of steps, together with a lower robustness to large
                        initial displacements. The 3D form with six unknowns and distances to planes is derived in{" "}
                        <PageLink slug="gicp"/>.
                    </p>
                    <p>
                        <strong>A corridor.</strong> The matrix <InlineMath math="A = \sum a_ja_j^\top"/> also shows
                        what the scan can determine. Place the robot at the origin between two walls{" "}
                        <InlineMath math="y = \pm1"/>, with points at <InlineMath math="x = -2, 0, 2"/> on each. All
                        normals are <InlineMath math="(0, \pm1)"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        Censi(2008)는 이 선형화 없이 point-to-line 문제를 푸는 방법을 제시했다. 유한한 스텝 안에 quadratic convergence를 보이지만, 초기
                        변위가 크면 덜 견고하다고 보고했다. 미지수가 여섯 개이고 평면까지의 거리를 쓰는 3D 방법은 <PageLink slug="gicp"/>에서 유도한다.
                    </p>
                    <p>
                        <strong>복도.</strong> 행렬 <InlineMath math="A = \sum a_ja_j^\top"/>는 스캔으로 무엇을 정할 수 있는지도 보여 준다.
                        로봇이 원점에 있고 두 벽 <InlineMath math="y = \pm1"/>에 각각 <InlineMath math="x = -2, 0, 2"/>의 점이 있다고 하자.
                        법선은 모두 <InlineMath math="(0, \pm1)"/>이다.
                    </p>
                </>}
            />
            <BlockMath math="A_{\text{corridor}} = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 6 & 0 \\ 0 & 0 & 16 \end{bmatrix}, \qquad A_{\text{with end wall}} = \begin{bmatrix} 2 & 0 & 0 \\ 0 & 6 & 0 \\ 0 & 0 & 16.5 \end{bmatrix}"/>
            <Terms items={[
                ["A_{\\text{corridor}}", <T en={<>new term: normal matrix for the six points on the side walls, in the order <InlineMath math="(\delta_x, \delta_y, \delta_\theta)"/></>} ko={<>새로 추가된 항. 옆벽의 점 여섯 개로 만든 normal matrix. <InlineMath math="(\delta_x, \delta_y, \delta_\theta)"/> 순서다</>}/>],
                ["A_{\\text{with end wall}}", <T en={<>new term: the same after adding two points of an end wall at <InlineMath math="x = 3"/>, <InlineMath math="y = \pm0.5"/>, with normal <InlineMath math="(-1, 0)"/></>} ko={<>새로 추가된 항. 끝벽 <InlineMath math="x = 3"/>의 점 <InlineMath math="y = \pm0.5"/> 두 개(법선 <InlineMath math="(-1, 0)"/>)를 더한 것</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The first matrix has a zero eigenvalue with eigenvector <InlineMath math="(1, 0, 0)"/>: the
                        motion along the corridor cannot be determined, whatever the algorithm. Two points on an end
                        wall are enough to remove the degeneracy. In general the eigenvectors of small eigenvalues are
                        the motions along which the scans can slide (Gelfand et al., 2003). A round room has the same
                        problem with the rotation about its center. If the noise of the distances has variance{" "}
                        <InlineMath math="\sigma^2"/>, then <InlineMath math="\sigma^2A^{-1}"/> approximates the
                        covariance of the result, as long as the pairs are right.
                    </p>
                    <p>
                        Point-to-point ICP hides this problem. In the corridor it returns a definite answer near the
                        initial guess, usually zero motion, since every point finds a partner close by. A small
                        residual is therefore no proof of a correct result. A system should check the smallest
                        eigenvalue of <InlineMath math="A"/>, and take the motion in the weak direction from another
                        source such as odometry or an IMU.
                    </p>
                </>}
                ko={<>
                    <p>
                        첫째 행렬에는 0인 eigenvalue가 있고 eigenvector는 <InlineMath math="(1, 0, 0)"/>이다. 복도 방향의 움직임은 어떤
                        알고리즘으로도 정할 수 없다. 끝벽의 점 두 개만 있으면 이 degeneracy가 없어진다. 일반적으로 작은 eigenvalue의 eigenvector는 두 스캔이 서로
                        미끄러질 수 있는 움직임이다(Gelfand et al., 2003). 둥근 방에서는 중심에 대한 회전에서 같은 문제가 생긴다. 거리 노이즈의 분산이{" "}
                        <InlineMath math="\sigma^2"/>이면, 짝이 맞는 한 <InlineMath math="\sigma^2A^{-1}"/>이 결과의 covariance를
                        근사한다.
                    </p>
                    <p>
                        point-to-point ICP에서는 이 문제가 드러나지 않는다. 복도에서도 모든 점이 가까운 짝을 찾으므로 initial guess 근처의 확정된 값, 대개 움직임
                        0을 돌려준다. 따라서 residual이 작다고 해서 결과가 옳다는 증거는 아니다. 시스템에서는 <InlineMath math="A"/>의 가장 작은
                        eigenvalue를 확인하고, 약한 방향의 움직임은 odometry나 IMU 같은 다른 정보에서 얻어야 한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Cost.</strong> With <InlineMath math="n"/> source and <InlineMath math="m"/>{" "}
                            target points, one iteration costs <InlineMath math="O(nm)"/> for the exhaustive search
                            used here, and <InlineMath math="O(n)"/> for the solve. A k-d tree over the target reduces
                            the search to <InlineMath math="O(n\log m)"/> on average after a construction of{" "}
                            <InlineMath math="O(m \log m)"/>.
                        </li>
                        <li>
                            <strong>Optimality.</strong> The transformation is the global optimum for the given pairs.
                            The pairs and the transformation together are only a local optimum.
                        </li>
                        <li>
                            <strong>Initial guess.</strong> The implementation starts from the identity, which is
                            suitable for steps of 0.25 m. Faster motion needs a prediction from odometry or from the
                            previous motion.
                        </li>
                        <li>
                            <strong>Choosing <InlineMath math="d_{\max}"/>.</strong> It has to exceed the largest
                            displacement expected in one step, or correct pairs are rejected at the start, and it
                            should be well below the distance between separate objects. A common schedule starts with
                            a large value and lowers it as the estimate improves.
                        </li>
                        <li>
                            <strong>Numerical issues.</strong> The rotation is undefined when num and den are both
                            zero, for example with a single pair. Then atan2(0, 0) returns 0 and only the translation
                            is estimated.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>비용.</strong> source 점이 <InlineMath math="n"/>개, target 점이 <InlineMath math="m"/>개일
                            때, 여기서처럼 모든 점을 비교하면 반복 한 번에 <InlineMath math="O(nm)"/>이 들고 해를 구하는 데{" "}
                            <InlineMath math="O(n)"/>이 든다. target으로 k-d tree를 만들면(<InlineMath math="O(m \log m)"/>)
                            탐색이 평균 <InlineMath math="O(n\log m)"/>으로 줄어든다.
                        </li>
                        <li>
                            <strong>최적성.</strong> 변환은 주어진 짝에 대해서는 global optimum이다. 짝과 변환을 함께 보면 local optimum일 뿐이다.
                        </li>
                        <li>
                            <strong>Initial guess.</strong> 이 구현은 identity transform에서 시작하며, 스텝이 0.25 m일 때는 알맞다. 더 빠르게
                            움직이면 odometry나 직전 움직임으로 예측한 값이 필요하다.
                        </li>
                        <li>
                            <strong><InlineMath math="d_{\max}"/> 정하기.</strong> 한 스텝에서 예상되는 최대 변위보다 커야 한다. 작으면 처음에 올바른
                            짝까지 버린다. 서로 다른 물체 사이의 거리보다는 충분히 작아야 한다. 큰 값에서 시작해 추정이 나아질수록 줄이는 방법을 흔히 쓴다.
                        </li>
                        <li>
                            <strong>수치 문제.</strong> 쌍이 하나뿐일 때처럼 num과 den이 모두 0이면 회전이 정해지지 않는다. 이때 atan2(0, 0)은 0을 돌려주고
                            translation만 추정된다.
                        </li>
                    </ul>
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
                <li>
                    S. Umeyama,{" "}
                    <a href="https://doi.org/10.1109/34.88573" target="_blank" rel="noopener noreferrer">
                        <em>Least-Squares Estimation of Transformation Parameters Between Two Point Patterns</em>
                    </a>,
                    IEEE Trans. Pattern Analysis and Machine Intelligence 13(4):376–380, 1991 — the SVD solution with
                    the sign correction that excludes reflections.
                </li>
                <li>
                    Y. Chen, G. Medioni,{" "}
                    <a href="https://doi.org/10.1016/0262-8856(92)90066-C" target="_blank" rel="noopener noreferrer">
                        <em>Object modelling by registration of multiple range images</em>
                    </a>,
                    Image and Vision Computing 10(3):145–155, 1992 — distance to the tangent plane instead of distance
                    between points.
                </li>
                <li>
                    A. Censi,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.2008.4543181" target="_blank" rel="noopener noreferrer">
                        <em>An ICP variant using a point-to-line metric</em>
                    </a>,
                    Proc. IEEE Int. Conf. on Robotics and Automation (ICRA), 19–25, 2008 — the point-to-line metric
                    for planar scans.
                </li>
                <li>
                    N. Gelfand, L. Ikemoto, S. Rusinkiewicz, M. Levoy,{" "}
                    <a href="https://doi.org/10.1109/IM.2003.1240258" target="_blank" rel="noopener noreferrer">
                        <em>Geometrically Stable Sampling for the ICP Algorithm</em>
                    </a>,
                    Proc. International Conference on 3-D Digital Imaging and Modeling (3DIM), 260–267, 2003 —
                    detecting the motions in which two surfaces can slide.
                </li>
            </ol>
        </>
    )
}

export default IcpPage
