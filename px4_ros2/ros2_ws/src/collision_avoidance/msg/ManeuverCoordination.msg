# Per-aircraft view of one distributed five-aircraft selection result.
uint64 selection_timestamp_us
int32 vehicle_id
uint8 aircraft_count
uint64 local_selection_epoch
uint64[5] selection_epochs_by_aircraft
uint16 selected_combination_index
uint16 evaluated_combination_count
uint16 evaluated_valid_combination_count
uint16 evaluated_safe_combination_count
float32 maximum_evaluated_minimum_ad_m
bool selected_combination_safe
bool nominal_setpoint_available
uint64 nominal_setpoint_timestamp_us
float32 nominal_ground_speed_command_mps
float32 nominal_altitude_command_m
float32 nominal_lateral_acceleration_mps2
# Default AMAC stage 1. All affected pairs clear their original activation
# distance at future CPA. This alone does not hand control back to guidance.
# The optional guarded CPA policy reports its own geometry check here.
bool cpa_clear
# During default AMAC avoidance, these describe ownship return and
# reactivation checks. The optional joint policy provides its own votes.
bool post_release_evaluated
bool post_release_safe
float32 post_release_minimum_ad_m
uint64 post_release_evaluation_timestamp_us
bool post_release_peer_confirmed
bool safe_rejoin_active
bool safe_rejoin_objective_applied
float32 selected_nominal_rejoin_cost
uint8[5] selected_candidate_ids
uint32 selected_candidate_valid_mask
uint64[5] selected_candidate_input_revisions
uint64[5] selected_candidate_source_timestamps_us
bool selected_v4_cutover
uint8 ownship_candidate_id
bool ownship_candidate_valid

# Locally evaluated tuple awaiting the distributed cross-check.  The selected
# fields above describe only the last tuple confirmed by every participant.
uint64 proposal_timestamp_us
uint64 proposal_epoch
uint8[5] proposed_candidate_ids
uint32 proposed_candidate_valid_mask
uint64[5] proposed_candidate_input_revisions
uint64[5] proposed_candidate_source_timestamps_us
bool proposed_v4_cutover
bool proposed_component_graph
uint64 proposed_candidate_library_hash
uint64 proposed_graph_hash
uint64 proposed_component_hash
uint64 proposed_component_solution_hash
bool proposal_valid
bool proposal_consensus_confirmed
bool switch_superiority_evaluated
bool switch_clearly_superior
float32 switch_current_cost
float32 switch_proposed_cost
float32 switch_current_minimum_ad_m
float32 switch_proposed_minimum_ad_m

float32 pmr_m
float32 masd_m
float32 communication_delay_margin_m
float32 ad_m
float32 reciprocal_cost_sum
uint64 activation_timestamp_us
# First local AD trigger in this execution episode; zero for peer-only
# participation. Held across heartbeats/selection epochs and retained on end.
uint64 local_activation_request_timestamp_us
# 0 none, 2 coordinated return, 3 guarded CPA, 4 individual nominal return.
uint8 deactivation_reason
bool coordination_qualified
bool new_best_accepted
bool previous_best_retained
bool activation_requested
bool command_execution_requested
bool activation_just_started
bool activation_just_ended
bool formation_evaluated
bool formation_inhibit
bool formation_allow_new_activation
uint32 formation_inhibited_threat_mask

# Minimal V4 coordination state consumed by peers; no V4/Mode-B diagnostics.
bool v4_horizon_local_gate_active
uint8 v4_control_architecture
bool v4_enabled
bool v4_shadow_only
bool v4_shadow_evaluated
uint8 v4_shadow_status
uint8 v4_candidate_status
uint8 v4_candidate_count

# Recovery is a submode of the coordinated override. Its continuous command
# is independent of the discrete candidate ID retained for emergency fallback.
bool recovery_active
uint64 recovery_timestamp_us
float32[4] recovery_input
