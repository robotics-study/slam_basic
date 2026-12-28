"""inertial — state estimation with an inertial measurement unit.

The IMU model and what integrating it costs (`imu_model`), an error-state Kalman filter
that corrects the integration with a camera (`error_state_kf`), and the samples between two
states as one factor (`imu_preintegration`). The parts that other sections reuse are in
``core``: strapdown integration, the error-state filter and preintegration."""
