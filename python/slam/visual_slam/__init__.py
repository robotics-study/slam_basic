"""Visual SLAM: the motion of a camera and a map of points from the features of its images.

Two estimators share the map of keyframes and points in `feature_map`. `visual_odometry`
keeps the latest keyframes consistent, and `orb_slam` recognizes places and closes loops.
"""
