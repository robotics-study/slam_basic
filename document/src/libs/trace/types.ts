// spec/trace_schema.json의 TypeScript 대응 + 언어 공용 상태 타입.
// C++/Python 데모가 방출한 trace와 브라우저 라이브 엔진이 만드는 이벤트가 같은 타입을
// 공유한다 — 패널/플레이어 코드는 하나다. SLAM trace에는 wall-clock 시간이 없다:
// 재생은 seq 순서만으로 진행하고, 유일한 시간 필드는 스텝 번호 t 다.

// 파라미터 값 — configs yaml 의 선언 타입과 동일 (int|float 은 JS 에서 number 로 합쳐진다).
export type ParamValue = number | boolean | string;

export type Point = [number, number];
export type Cell = [number, number];
// pose [x, y, θ] — x,y 미터, θ 라디안 ([-pi, pi) 로 접힌 값).
export type Pose = [number, number, number];
// 3D 점 또는 벡터 [x, y, z] (미터, rotation vector는 라디안).
export type Vec3 = [number, number, number];
// 3×3 회전 행렬, row-major.
export type Rotation = [number, number, number, number, number, number, number, number, number];
// (x, y, z, w)
export type Quaternion = [number, number, number, number];
// yaml이 적는 pose: [x, y, z (m), roll, pitch, yaw (도)].
export type Vec6 = [number, number, number, number, number, number];
// 3D 강체 변환 T_ab: x_a = r x_b + t. 연산은 libs/se3.ts에 있다.
export interface Pose3 {
    r: Rotation;
    t: Vec3;
}
// trace가 싣는 3D pose: [x, y, z, qx, qy, qz, qw].
export type TracePose3 = [number, number, number, number, number, number, number];
// 256비트 binary descriptor — 32비트 단어 8개를 16진수 8자리씩 이어 붙인 문자열. 거리는 libs/points.ts의 hamming으로 잰다.
export type Descriptor = string;
// odometry 명령 [dx, dy, dθ] — robot frame 변위(m)와 회전(rad).
export type Twist = [number, number, number];

export interface LandmarkObs {
    id: number;
    bearing: number;
    range: number;
}

// correspondence를 모르는 landmark 관측 — false detection일 수도 있다. 정답은 detection_ids에 따로 있다.
export interface Detection {
    bearing: number;
    range: number;
}

// 과거 스텝 i와 이 관측을 실은 스텝 사이의 loop closure 제약. d는 노드 i 프레임에서 측정한 relative pose.
export interface LoopClosure {
    i: number;
    d: Twist;
}

// 영상의 feature 하나. id는 front end의 matching이 정한 점이고(없으면 match되지 않았거나 시나리오가 숨긴다) 틀릴 수 있다.
// u_right는 stereo 오른쪽 영상의 열이다. 정답은 feature_ids에 따로 있다.
export interface Feature {
    u: number;
    v: number;
    id?: number;
    u_right?: number;
    descriptor?: Descriptor;
}

// IMU sample 하나 [stamp (s), gx, gy, gz (rad/s), ax, ay, az (m/s²)] — 각속도와 specific force, body 좌표.
export type ImuSample = [number, number, number, number, number, number, number];

// 스텝의 stamp에서 body 속도(world 좌표)와 gyroscope, accelerometer bias의 참값.
export interface ImuTruth {
    v: Vec3;
    bg: Vec3;
    ba: Vec3;
}

// 시나리오의 spline 블록 (spec/data_formats.md). 시간은 초.
export interface SplineConfig {
    tick: number;
    knot: number;
    control: Vec6[];
}

// 시나리오의 imu 블록 (spec/data_formats.md).
export interface ImuConfig {
    per_tick: number;
    sigma_gyro: number;         // rad/s/√Hz
    sigma_accel: number;        // m/s²/√Hz
    sigma_gyro_walk: number;    // rad/s²/√Hz
    sigma_accel_walk: number;   // m/s³/√Hz
    gyro_bias?: Vec3;           // 첫 sample의 bias, 생략 = 0
    accel_bias?: Vec3;          // 생략 = 0
    gravity?: number;           // 생략 = 9.81
}

// 시나리오의 world 블록 (spec/data_formats.md): 평면 normal·p = offset, 축에 나란한 상자, 수직 원기둥의 옆면.
export interface PlaneConfig {
    normal: Vec3;
    offset: number;
}

export interface Box3Config {
    min: Vec3;
    max: Vec3;
}

export interface PoleConfig {
    x: number;
    y: number;
    radius: number;
    z_min: number;
    z_max: number;
}

export interface WorldConfig {
    planes?: PlaneConfig[];
    boxes?: Box3Config[];
    poles?: PoleConfig[];
}

// 시나리오의 lidar 블록 (spec/data_formats.md). 길이는 m.
export interface LidarConfig {
    rings: number;
    columns: number;
    elevation_deg: [number, number];    // 첫 ring과 마지막 ring
    range_min: number;
    range_max: number;
    sigma_range: number;
    resolution: number;                 // 거리를 재는 최소 단위
    mount?: Vec6;                       // body에서 본 LiDAR, 생략 = 0
    every?: number;                     // 한 바퀴를 도는 스텝 수, 생략 = 1
}

// 시나리오의 points 블록 (spec/data_formats.md).
export interface PointsConfig {
    list?: Vec3[];
    walls?: { count: number; z_min: number; z_max: number };
    box?: { count: number; min: Vec3; max: Vec3 };
}

// 시나리오의 camera 블록 (spec/data_formats.md).
export interface CameraConfig {
    width: number;
    height: number;
    fx: number;
    fy: number;
    cx: number;
    cy: number;
    mount?: Vec6;               // body에서 본 카메라, 생략 = 0
    depth_min: number;
    depth_max: number;
    sigma_pixel: number;
    p_detect?: number;          // 생략 = 1
    p_outlier?: number;         // 생략 = 0
    false_rate?: number;        // 생략 = 0
    ids?: "given" | "hidden";   // 생략 = given
    baseline?: number;          // 있으면 stereo
    descriptor_flip?: number;   // 있으면 descriptor를 싣는다
    every?: number;             // frame을 찍는 스텝 간격, 생략 = 1
}

// 시나리오 센서 선언 스냅샷 (run_started가 싣는 그대로).
export interface SensorConfig {
    type: "beam" | "landmarks" | "detections";
    beams?: number;
    fov_deg?: number;
    range_max: number;
    sigma_range: number;
    sigma_bearing?: number;
    p_detect?: number;      // 생략 = 1
    false_rate?: number;    // 생략 = 0
    every?: number;         // 측정하는 스텝 간격, 생략 = 1
}

// 시나리오의 loop_closures 블록 (spec/data_formats.md). pose는 [x, y, θ(도)].
export interface LoopClosureConfig {
    radius: number;
    min_gap: number;
    sigma_xy: number;
    sigma_theta: number;
    p_detect?: number;
    p_false?: number;
    aliases?: Array<{ a: Pose; b: Pose; radius: number; p?: number }>;
}

export type TraceEventType =
    | "run_started"
    | "step_observed"
    | "pose_estimated"
    | "belief_updated"
    | "particles_updated"
    | "particle_maps_updated"
    | "landmarks_updated"
    | "pose3_estimated"
    | "points_updated"
    | "map_updated"
    | "constraint_added"
    | "trajectory_found"
    | "run_finished";

export interface TraceEvent {
    seq: number;
    event: TraceEventType;
    // run_started 전용.
    algorithm?: string;
    scenario?: string;
    params?: Record<string, unknown>;
    seed?: number;
    sensor?: SensorConfig;
    // run_started 선택 (landmarks 시나리오): GT landmark 좌표 — 목록 순서가 id.
    landmarks?: Point[];
    // run_started 선택 (camera 시나리오): 카메라 선언과 3D 점의 참값 — 목록 순서가 점 id.
    camera?: CameraConfig;
    points?: Vec3[];
    // 스텝 번호. step_observed 와 추정 이벤트가 같은 t 로 짝을 이룬다.
    t?: number;
    // step_observed 전용: 그 스텝의 ground-truth pose (시각화와 metric 만 쓴다).
    gt?: Pose;
    // step_observed 선택: 알고리즘이 소비하는 noisy odometry 명령 (t=0 에는 없다).
    odom?: Twist;
    // step_observed 선택 (beam): hit 된 빔 끝점 목록 — robot frame. 재생기가 GT pose로
    // world 에 복원해 레이저 부채꼴을 그린다.
    scan?: Point[];
    // step_observed 선택 (landmarks): id 오름차순 관측.
    obs?: LandmarkObs[];
    // step_observed 선택 (detections): id 없는 관측과 같은 순서의 정답 id (−1 = false detection).
    detections?: Detection[];
    detection_ids?: number[];
    // step_observed 선택 (loop_closures를 선언한 시나리오): 제약과 같은 순서의 정답 (true = 올바른 제약).
    loops?: LoopClosure[];
    loop_inliers?: boolean[];
    // step_observed 선택 (poses3, spline 시나리오): body의 SE(3) pose 참값.
    gt3?: TracePose3;
    // step_observed 선택 (camera 시나리오): T_world_camera의 참값, feature, 같은 순서의 정답 점 id (−1 = 그 점의 상이 아니다).
    camera_gt?: TracePose3;
    features?: Feature[];
    feature_ids?: number[];
    // run_started 선택 (spline, imu, lidar 시나리오): 스텝 사이의 시간(초)과 imu, lidar 블록.
    tick?: number;
    imu_config?: ImuConfig;
    lidar_config?: LidarConfig;
    // step_observed 선택 (spline 시나리오): 스텝의 시각(초).
    stamp?: number;
    // step_observed 선택 (imu 시나리오): 직전 스텝 뒤부터 stamp까지의 sample과 stamp에서의 참값.
    imu?: ImuSample[];
    imu_gt?: ImuTruth;
    // step_observed 선택 (lidar 시나리오): range image. libs/lidar의 Lidar.decode가 점으로 바꾼다.
    cloud?: number[];
    // pose3_estimated 전용: 추정한 T_world_camera. LiDAR만 쓰는 알고리즘은 T_world_body.
    pose3?: TracePose3;
    // points_updated 전용: 3D 점의 현재 추정.
    points3?: Array<{ id: number; x: number; y: number; z: number }>;
    // pose_estimated 전용: 추정 pose + 선택 대각 표준편차 [σx, σy, σθ].
    pose?: Pose;
    cov?: [number, number, number];
    // pose_estimated 선택: x와 y 오차의 상관계수. 오차 타원의 기울기를 정한다.
    rho?: number;
    // belief_updated: [row, col, p] 전체 목록. map_updated: [row, col, l] 스파스 diff.
    cells?: Array<[number, number, number]>;
    // particles_updated 전용: [x, y, θ, w] — resampling 후 particle cloud.
    particles?: Array<[number, number, number, number]>;
    // particles_updated 선택: resampling을 한 스텝에서 particle i의 부모가 직전 particle 집합의 몇 번째였는지.
    ancestors?: number[];
    // particle_maps_updated 전용: particle마다 가진 landmark 지도 [id, x, y].
    maps?: Array<Array<[number, number, number]>>;
    // landmarks_updated 전용: 현재 landmark 추정.
    estimated?: Array<{ id: number; x: number; y: number; sx?: number; sy?: number }>;
    // constraint_added 전용: 제약 edge (노드 i 프레임에서 관측된 relative pose d).
    i?: number;
    j?: number;
    d?: Twist;
    // loop = loop closure(비인접 재관측) — odometry edge에는 생략.
    loop?: boolean;
    // trajectory_found 전용 (batch 계열): 인덱스가 스텝 t 와 일치하는 pose 목록. 반복 최적화는 iterate마다 하나씩 낸다.
    poses?: Pose[];
    // trajectory_found 선택 (robust back end): 이 iterate에서 loop closure마다의 weight.
    loop_weights?: number[];
    // run_finished 전용: 지표 (키 사전순).
    metrics?: Record<string, number>;
}
