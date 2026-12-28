"""visual_geometry — cameras, two views and points: the theory behind visual SLAM.

Like `foundations`, these modules take numbers and return numbers. They depend on
``core`` only, are not estimators and emit no trace. Image points are normalized
coordinates (x, y) = K^-1 (u, v, 1) unless a function says pixels, and camera poses are
T_world_camera with x right, y down, z forward."""
