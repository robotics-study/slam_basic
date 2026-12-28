"""slam — single-robot SLAM / state estimation algorithms (Python mirror of C++).

Algorithm packages are named after the site's sections — ordered by the SLAM
genealogy: ``foundations`` (theory modules without an estimator), ``filtering``
(recursive Bayes filters over a KNOWN map: histogram filter, grid mapping, particle
filter, MCL), ``registration`` (scan matching without wheel
odometry: ICP, GICP, NDT), ``filter_based`` (the map is part of the state: EKF-SLAM,
FastSLAM 1.0/2.0, GMapping), ``graph_based`` (measurements become constraints:
SPA, GraphSLAM), ``visual_geometry`` (theory modules on camera images: calibration,
epipolar geometry, triangulation), ``place_recognition`` (loop closures from images:
bag of words, FAB-MAP), ``inertial`` (an IMU with a camera: error-state
Kalman filter, preintegration) and ``lidar_odometry`` (sweeps of a 3D LiDAR: motion
distortion, LOAM, FAST-LIO). Every estimator consumes the same contract — noisy
odometry plus one sensor type (beam scans or landmark bearings/ranges) produced by the
core simulator — and emits its estimates as trace events; nothing here plans a path.
"""

__version__ = "0.1.0"
