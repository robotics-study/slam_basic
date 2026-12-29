import {useMemo, useState} from "react";
import {inWorker} from "../../../libs/graphEngines";
import {useTr} from "../../../libs/i18n";
import {PALETTES} from "../../../libs/trace/timeline";
import {useTheme} from "../../../libs/useTheme";
import {Choice} from "../foundations/controls";
import InertialPlayer, {Method} from "./InertialPlayer";
import {FAST_LIO} from "./lioParams";

// 같은 sweep을 IMU와 함께 쓰는 필터와 LiDAR만 쓰는 정렬에 넣고 두 결과를 나란히 재생한다.

// worker를 따로 두어 두 계산이 동시에 돈다.
const WITH_IMU = inWorker("fast_lio"), ALONE = inWorker("fast_lio")

const FastLioDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [compensation, setCompensation] = useState<"backward" | "none">("backward")
    const params = useMemo(() => ({
        imu: {...FAST_LIO, compensation, motion: "imu"}, alone: {...FAST_LIO, compensation, motion: "constant_velocity"},
    }), [compensation])
    const methods: [Method, Method] = [
        {name: t("LiDAR and IMU", "LiDAR와 IMU"), color: palette.est, run: WITH_IMU, params: params.imu},
        {name: t("LiDAR alone", "LiDAR만"), color: palette.wrong, run: ALONE, params: params.alone},
    ]
    return (
        <InertialPlayer
            methods={methods} rate
            points={{used: t("features paired with a plane", "평면과 짝지은 feature"), unused: t("features without a plane", "짝이 없는 feature")}}
            scene={t("a LiDAR sweep at the estimated pose, the map, and the trajectories with and without the IMU", "추정한 pose에 놓은 LiDAR sweep과 지도, IMU를 쓴 trajectory와 쓰지 않은 trajectory")}
            controls={<div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>motion compensation</span>
                <Choice chosen={compensation === "backward"} onClick={() => setCompensation("backward")}>{t("on", "켬")}</Choice>
                <Choice chosen={compensation === "none"} onClick={() => setCompensation("none")}>{t("off", "끔")}</Choice>
            </div>}/>
    )
}

export default FastLioDemo
