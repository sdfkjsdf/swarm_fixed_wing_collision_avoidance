# Optional companion to ManeuverCoordination. All times use the shared
# evaluation clock in microseconds. Zero denotes absent/withdrawn.
uint8 vehicle_id
uint8 aircraft_count
uint64 sequence
uint64 stamp_us
uint64 activation_us
uint64 request_us
uint64 ready_us
uint64 target_us
uint64[5] participants
bool active
bool safe
bool completed
