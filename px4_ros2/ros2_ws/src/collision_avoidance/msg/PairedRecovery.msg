uint8 vehicle_id
uint8 aircraft_count
uint8 peer_id
uint64 stamp_us
uint64 episode_us
uint64 peer_episode_us
uint64 request_us
uint64 start_us
int8 requester_choice
int8 responder_choice
# Three inputs, each [speed, altitude, climb rate, lateral acceleration].
float32[12] controls
float32[4] emergency_input
