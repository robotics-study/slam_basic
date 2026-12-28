"""lidar_odometry — motion and map from the sweeps of a spinning LiDAR.

``motion_distortion`` is the theory of the points that a moving sensor measures at different
times; like ``foundations`` it takes numbers and returns numbers. ``loam`` and
``fast_lio`` are estimators. The features of a sweep, its correction, the nearest-neighbor
search, the normal equations of an alignment and the error-state filter are shared and live in
``core``."""
