"""filter_based — the map is estimated together with the pose.

Landmarks joined to the state: EKF-SLAM (Smith, Self & Cheeseman 1987) → Rao-Blackwellised
particle filters with one landmark EKF per particle and landmark (FastSLAM 1.0/2.0,
Montemerlo et al.) → adaptive resampling + per-particle log-odds grids (GMapping, Grisetti
et al.). Association is given for id-matched observations. FastSLAM 1.0 also accepts
detections without ids and associates them per particle."""
