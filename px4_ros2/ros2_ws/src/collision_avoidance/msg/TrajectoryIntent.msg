# Compact single-trajectory refresh on /common/px4_N/trajectory_intent/selected.
# The complete epoch library uses TrajectoryIntentBatch on the parent topic.
uint64 source_timestamp_us
uint64 selection_epoch
uint8 candidate_id
uint8 candidate_set_size
uint8 candidate_set_kind

# Actual dynamic predictor input: [V_cmd, h_cmd, h_dot_cmd, a_lat_cmd].
# h_cmd may be NaN when altitude hold is intentionally unused.
float32[4] candidate_input
uint64 candidate_input_revision

# Published control held at source_timestamp_us, distinct from candidate_input.
# ZOH extrapolation seed, not an acknowledgement of PX4 application.
float32[4] source_execution_input
bool source_execution_input_available

# Formation rejoin metadata sampled with this trajectory-library revision.
float32 nominal_lateral_acceleration_mps2
bool safe_rejoin_requested

# Predictor state order: [p_n, p_e, h, V_ground, course, h_dot, roll].
float32[7] initial_state

# Deterministic PX4 roll-setpoint slew state at source_timestamp_us.
# Separate from the seven uncertain EKF-derived flight states below.
float32 initial_roll_setpoint_rad

# Row-major 7x7 covariance of initial_state.
float32[49] initial_covariance

# [pos_t0, vel_t0, pos_t1.5, pos_t3.0, pos_t4.5, vel_t4.5],
# with three NED components per entry.
float32[18] compressed_mean
