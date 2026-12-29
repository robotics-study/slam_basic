import {Segment, SpaceItems} from "../../3d/Space";
import {Box} from "../../../libs/algorithms/fast-lio2";
import {inWorker} from "../../../libs/graphEngines";
import {useTr} from "../../../libs/i18n";
import {Palette, PALETTES} from "../../../libs/trace/timeline";
import {useTheme} from "../../../libs/useTheme";
import {FastLioRow} from "./fastLioProblem";
import InertialPlayer, {Method} from "./InertialPlayer";
import {FAST_LIO, FAST_LIO2} from "./lioParams";

// 같은 sweep을 FAST-LIO2와 FAST-LIO에 넣고 두 결과를 나란히 재생한다. 지도가 덮는 영역의 바닥면도 그린다.

const RAW = inWorker("fast_lio2"), FEATURES = inWorker("fast_lio")

// 영역은 방보다 높으므로 바닥에 놓인 단면만 그린다.
const outline = ([low, high]: Box): Segment[] => {
    const z = 0.02
    return [
        [[low[0], low[1], z], [high[0], low[1], z]], [[high[0], low[1], z], [high[0], high[1], z]],
        [[high[0], high[1], z], [low[0], high[1], z]], [[low[0], high[1], z], [low[0], low[1], z]],
    ]
}

const region = ({tree}: FastLioRow, size: number, palette: Palette): SpaceItems => tree ? {
    region: {kind: "lines", width: 0.08 * size, color: palette.pick, pairs: outline(tree.region)},
} : {}

const FastLio2Demo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const methods: [Method, Method] = [
        {name: "FAST-LIO2", color: palette.est, run: RAW, params: FAST_LIO2},
        {name: "FAST-LIO", color: palette.wrong, run: FEATURES, params: FAST_LIO},
    ]
    return (
        <InertialPlayer
            methods={methods} items={region}
            points={{used: t("points paired with a plane", "평면과 짝지은 점"), unused: t("points without a plane", "짝이 없는 점")}}
            legend={[["━", palette.pick, t("map region", "지도의 영역")]]}
            scene={t("a LiDAR sweep at the estimated pose, the map in the ikd-Tree, and the trajectories of FAST-LIO2 and FAST-LIO", "추정한 pose에 놓은 LiDAR sweep과 ikd-Tree에 있는 지도, FAST-LIO2와 FAST-LIO의 trajectory")}
            note={({tree}) => tree
                ? t(`map ${tree.size} points, height ${tree.height}, ${tree.rebuilt} points in rebuilt subtrees${tree.deleted.length > 0 ? ", region moved" : ""}`,
                    `지도의 점 ${tree.size}개, 높이 ${tree.height}, 다시 만든 subtree의 점 ${tree.rebuilt}개${tree.deleted.length > 0 ? ", 영역 이동" : ""}`)
                : t("a new k-d tree for every sweep", "sweep마다 k-d tree를 새로 만든다")}/>
    )
}

export default FastLio2Demo
