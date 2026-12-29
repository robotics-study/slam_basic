import {ParamValue} from "../../../libs/trace/types";

// configs/lidar_odometry의 기본값. noise density는 시나리오의 값이라 여기에 없다.

const FILTER: Record<string, ParamValue> = {
    gravity: 9.81, sigma_velocity: 0.05, sigma_gyro_bias: 0.02, sigma_accel_bias: 0.15, sigma_gravity: 0.1, neighbors: 10, neighbor_radius: 2,
    plane_thickness: 0.03, sigma_plane: 0.03, max_residual: 0.5, iterations: 10, tolerance: 1e-4,
}

export const FAST_LIO: Record<string, ParamValue> = {
    ...FILTER, motion: "imu", compensation: "backward", window: 2, curvature: 0.05, voxel: 0.4, sigma_turn: 0.2, sigma_step: 0.2,
}

export const FAST_LIO2: Record<string, ParamValue> = {
    ...FILTER, stride: 3, resolution: 0.5, map_side: 40, relaxation: 1.2, balance: 0.6, deletion: 0.5,
}
