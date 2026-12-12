# A common state snapshot and all seven trajectories, regenerated together.
TrajectoryIntentBatch library
uint8 UNCONFIRMED=0
uint8 STANDBY=1
uint8 AVOIDING=2
uint8 RECOVERING=3
uint8 maneuver_state
uint8 selected_candidate_id
# Recovery can use a continuous command outside the seven discrete candidates.
TrajectoryCandidate[<=1] recovery_trajectory
