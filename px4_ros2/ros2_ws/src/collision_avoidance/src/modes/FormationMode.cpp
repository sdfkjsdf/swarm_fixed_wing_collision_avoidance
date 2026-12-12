#include <collision_avoidance/guidance/RejoinVelocity.hpp>
#include <collision_avoidance/modes/FormationMode.hpp>

#include <collision_avoidance/control/GroundToEasAdapter.hpp>
#include <collision_avoidance/communication/StoppedObservationExport.hpp>

#include <limits>
#include <stdexcept>
#include <chrono>

using namespace px4_msgs::msg;


FormationMode::FormationMode(rclcpp::Node & node, int vehicle_id, int total_agent_num)
: ModeBase(node, Settings{"VTOL Formation"}, "/px4_" + std::to_string(vehicle_id) + "/")
, _node(node)
{
    m_vehicle_id      = vehicle_id;
    m_total_agent_num = total_agent_num;
    if (_node.has_parameter("masd_diagnostics_enabled")
        && _node.get_parameter("masd_diagnostics_enabled").as_bool()) {
        m_budget_records = std::make_unique<collision_avoidance::selection::StoppedBudgetRecords>();
    }

    _fw_setpoint = std::make_shared<px4_ros2::FwLateralLongitudinalSetpointType>(*this);
    _vtol_status = std::make_shared<px4_ros2::VtolStatus>(*this);

    rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
    auto qos = rclcpp::QoS(
        rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

    /* 바람 구독 (airspeed 보상용) — 콜백은 main thread */
    _wind_sub = _node.create_subscription<Wind>(
        "/px4_" + std::to_string(m_vehicle_id) + "/fmu/out/wind", qos,
        [this](const Wind::UniquePtr msg) {
            m_wind_n_mt2rt.store(msg->windspeed_north, std::memory_order_relaxed);
            m_wind_e_mt2rt.store(msg->windspeed_east,  std::memory_order_relaxed);
        });
    _vehicle_air_data_sub = _node.create_subscription<VehicleAirData>(
        "/px4_" + std::to_string(m_vehicle_id) + "/fmu/out/vehicle_air_data", qos,
        [this](const VehicleAirData::UniquePtr msg) {
            if (std::isfinite(msg->rho) && msg->rho > 0.0F) {
                m_air_density_mt = msg->rho;
            }
        });

    /* 공통 좌표계 odometry 구독 (모든 기체) */
    _trans_odom_subs.resize(m_total_agent_num);
    for (int n = 0; n < m_total_agent_num; n++) {
        _trans_odom_subs[n] = _node.create_subscription<VehicleOdometry>(
            "/common/px4_" + std::to_string(n) + "/trans_vehicle_odometry",
            qos,
            [this, n](const VehicleOdometry::UniquePtr msg) {
                if (m_dcpa_odometry_callback_mt) {
                    m_dcpa_odometry_callback_mt({n, msg->timestamp_sample, msg->position,
                        msg->velocity, msg->reset_counter,
                        msg->pose_frame == VehicleOdometry::POSE_FRAME_NED
                            && msg->velocity_frame == VehicleOdometry::VELOCITY_FRAME_NED, msg->q});
                }
                const auto sample = msg->timestamp_sample ? msg->timestamp_sample : msg->timestamp;
                if (!sample || msg->pose_frame != VehicleOdometry::POSE_FRAME_NED
                    || msg->velocity_frame != VehicleOdometry::VELOCITY_FRAME_NED) return;
                const collision_avoidance::estimation::PoseVel measured{
                    Eigen::Map<const Eigen::Vector3f>(msg->position.data()),
                    Eigen::Map<const Eigen::Vector3f>(msg->velocity.data())};
                if (!measured.pos.allFinite() || !measured.vel.allFinite()) return;
                if (!m_clock) return;
                if (n == m_vehicle_id) m_clock->observeSimulationTime(msg->timestamp);
                const auto now = m_clock->sample().reference_us;
                auto & track = m_peer_tracks_mt[n];
                if (!now || (sample > now && sample-now > track.lifetime_us)
                    || sample <= track.odometryTime()) return;
                track.observeOdometry(sample, measured, msg->reset_counter);
                m_agent_updated_mt[n] = true;
                if (n != m_vehicle_id) {
                    queueFormationSnapshot();
                    return;
                }
                if (m_leader_follower && m_leader_follower->orbitEnabled()) {
                    const float floor = collision_avoidance::control::measuredBankMinimumEas(
                        msg->q, m_minimum_level_eas, m_maximum_eas);
                    if (std::isfinite(floor)) m_orbit_measured_bank_min_eas_mt = floor;
                }
                if (!m_first_self_sample_us) m_first_self_sample_us = sample;
                m_state_for_control_mt[n].check_vehicle_id  = n;
                m_state_for_control_mt[n].position_variance = msg->position_variance;
                m_state_for_control_mt[n].velocity_variance = msg->velocity_variance;
                m_latest_self_state_timestamp_us_mt = msg->timestamp;
                /* ── alt_hold P-제어 reference 캡처 ──
                   self 의 첫 유효 odometry 시 한 번만 캡처. onActivate 가 valid=false
                   로 리셋해두므로, 매 활성화마다 새로운 reference 가 잡힘.
                   캡처 NED z (보통 음수, takeoff 후). */
                if (!m_ref_pos_d_valid_mt &&
                    std::isfinite(msg->position[2])) {
                    m_ref_pos_d_mt       = msg->position[2];
                    m_ref_pos_d_valid_mt = true;
                    RCLCPP_INFO(_node.get_logger(),
                        "[Formation] Altitude-hold reference captured: ref_z=%.2f m (NED)",
                        m_ref_pos_d_mt);
                }

                queueFormationSnapshot();
            });



    

    
    }




    /* Flocking 파라미터 yaml 로드 */
    FlockingGuidance::Parameters flocking_params;
    auto declare_or_get = [&](const std::string& name, float default_val) -> float {
        if (!_node.has_parameter(name)) {
            _node.declare_parameter<float>(name, default_val);
        }
        return static_cast<float>(_node.get_parameter(name).as_double());
    };
    /* ── Flocking 알고리즘 파라미터 (flocking_params.yaml) ── */
    flocking_params.lambda           = declare_or_get("flocking_lambda", 1.0f);
    flocking_params.beta             = declare_or_get("flocking_beta", 0.5f);
    flocking_params.k1               = declare_or_get("flocking_k1", 0.5f);
    flocking_params.k2               = declare_or_get("flocking_k2", 1.0f);
    flocking_params.desired_distance = declare_or_get("flocking_desired_distance", 30.0f);
    flocking_params.neighbor_count   = (m_total_agent_num > 0) ? (m_total_agent_num - 1) : 4;
    flocking_params.integration_dt   = declare_or_get("integration_dt", 0.0333f);

    /* ── Airframe spec / safety limit (airframe_spec.yaml) ── */
    flocking_params.airspeed_min               = declare_or_get("airspeed_min", 10.0f);
    flocking_params.airspeed_max               = declare_or_get("airspeed_max", 25.0f);
    flocking_params.height_rate_max_climb      = declare_or_get("height_rate_max_climb", 8.0f);
    flocking_params.height_rate_max_sink       = declare_or_get("height_rate_max_sink",  2.7f);
    flocking_params.max_roll_deg               = declare_or_get("max_roll_deg", 50.0f);

    /* ── alt_hold (수직 가속도) P 게인 (airframe_spec.yaml) ── */
    flocking_params.alt_hold_p_gain            = declare_or_get("alt_hold_p_gain", 0.1f);

    const float gravity_mps2 = declare_or_get("gravity", 9.80665f);

    m_minimum_level_eas = flocking_params.airspeed_min;
    m_maximum_eas = flocking_params.airspeed_max;
    m_gravity = gravity_mps2;

    m_flocking = std::make_unique<FlockingGuidance>(
        flocking_params, gravity_mps2);

    if (!_node.has_parameter("test_guidance_mode")) {
        _node.declare_parameter<std::string>("test_guidance_mode", "formation");
    }
    const auto guidance_mode = _node.get_parameter("test_guidance_mode").as_string();
    m_point_convergence_test_mode = guidance_mode == "point_convergence";
    m_sweep_mode = guidance_mode == "leader_follower_sweep";
    m_project_rejoin = _node.declare_parameter<bool>("project_rejoin", false)
        && (m_sweep_mode || guidance_mode == "formation");
    const bool forward_route = m_sweep_mode || guidance_mode == "leader_follower_departure";
    const bool three_lap = forward_route || guidance_mode == "leader_follower_three_lap";
    if (guidance_mode == "leader_follower" || guidance_mode == "leader_follower_orbit" || three_lap) {
        if (m_total_agent_num > 5) {
            throw std::invalid_argument("leader_follower supports leader 0 and up to four follower slots");
        }
        m_leader_follower = std::make_unique<collision_avoidance::guidance::LeaderFollowerGuidance>(
            declare_or_get("preflight_desired_ground_speed_mps", 15.0F),
            flocking_params.airspeed_min, flocking_params.airspeed_max,
            flocking_params.max_roll_deg, gravity_mps2);
        if (guidance_mode == "leader_follower_orbit" || three_lap) {
            collision_avoidance::guidance::LeaderFollowerGuidance::Orbit orbit;
            orbit.north_m = declare_or_get("orbit_center_north_m", orbit.north_m);
            orbit.east_m = declare_or_get("orbit_center_east_m", orbit.east_m);
            orbit.radius_m = declare_or_get("orbit_radius_m", orbit.radius_m);
            orbit.cruise_before_join_s = declare_or_get("orbit_cruise_before_join_s", orbit.cruise_before_join_s);
            orbit.initial_course_rad = declare_or_get("preflight_desired_course_rad", 0.F);
            orbit.forward_route = forward_route;
            if (m_sweep_mode) {
                // Tangent point after the common cruise. Leader spawn is the
                // anchor of the parallel layout, in the shared PX4 map.
                orbit.slot_step_m = declare_or_get("sweep_slot_step_m", orbit.slot_step_m);
                const float entry = declare_or_get("sweep_entry_distance_m", 1100.F);
                orbit.configureSweep(300.F + entry*std::cos(orbit.initial_course_rad),
                                     300.F + entry*std::sin(orbit.initial_course_rad));
            }
            m_leader_follower->setOrbit(orbit);
            if (three_lap) {
                if (m_total_agent_num != 5) throw std::invalid_argument("three-lap mission requires five aircraft");
                const auto phase_qos = rclcpp::QoS(1).reliable().transient_local();
                if (m_sweep_mode) {
                    for (int id=1; id<=4; ++id) {
                        const auto ready_topic = "/common/px4_"+std::to_string(id)+"/sweep_ready";
                        if (m_vehicle_id == 0)
                            m_sweep_ready_subs[id-1] = _node.create_subscription<std_msgs::msg::UInt8>(
                                ready_topic, phase_qos, [this,id](std_msgs::msg::UInt8::ConstSharedPtr msg) {
                                    m_sweep_ready[id-1] = msg->data == 1;
                                });
                        else if (m_vehicle_id == id)
                            m_sweep_ready_pub = _node.create_publisher<std_msgs::msg::UInt8>(ready_topic,phase_qos);
                    }
                }
                const char * topic = m_sweep_mode ? "/common/px4_0/sweep_mission_phase"
                                    : forward_route ? "/common/px4_0/departure_mission_phase"
                                                   : "/common/px4_0/three_lap_mission_phase";
                if (m_vehicle_id == 0) {
                    m_three_lap_leader_mt.emplace(orbit);
                    m_orbit_phase_pub = _node.create_publisher<std_msgs::msg::UInt8>(topic, phase_qos);
                    publishOrbitPhase(OrbitPhase::Cruise);
                } else {
                    m_orbit_phase_sub = _node.create_subscription<std_msgs::msg::UInt8>(
                        topic, phase_qos, [this](std_msgs::msg::UInt8::ConstSharedPtr msg) {
                            if (msg->data <= static_cast<unsigned>(OrbitPhase::Aligned)) {
                                const auto phase = static_cast<OrbitPhase>(msg->data);
                                const auto previous = m_orbit_phase_mt2rt.exchange(phase);
                                if (phase == OrbitPhase::Hold) m_rejoining_mt2rt.store(false);
                                if (phase == (m_sweep_mode ? OrbitPhase::Aligned : OrbitPhase::Hold) && previous != phase) {
                                    RCLCPP_INFO(_node.get_logger(), "[Formation] formation complete received");
                                }
                            }
                        });
                }
            }
            if (m_sweep_mode) {
                RCLCPP_INFO(_node.get_logger(), "[Formation] sweep N=%.3f E=%.3f R=%.3f approach=%.3f slot_step_m=%.6f",
                            orbit.north_m, orbit.east_m, orbit.radius_m, orbit.approach_radius, orbit.slot_step_m);
            } else if (three_lap) {
                using Mission = collision_avoidance::guidance::ThreeLapMission;
                RCLCPP_INFO(_node.get_logger(), "[Formation] orbit N=%.3f E=%.3f R=%.3f leader_cruise_s=%.3f join_laps=%u",
                            orbit.north_m, orbit.east_m, orbit.radius_m, Mission::initial_cruise_s, Mission::required_laps);
            } else {
                RCLCPP_INFO(_node.get_logger(), "[Formation] orbit N=%.3f E=%.3f R=%.3f cruise_s=%.3f",
                            orbit.north_m, orbit.east_m, orbit.radius_m, orbit.cruise_before_join_s);
            }
        }
        RCLCPP_INFO(_node.get_logger(), "[Formation] %s vehicle=%d leader=0", guidance_mode.c_str(), m_vehicle_id);
    }
    collision_avoidance::guidance::PointConvergenceGuidance::Parameters
        point_params;
    point_params.target_north_m = declare_or_get("point_target_north_m", 300.0F);
    point_params.target_east_m = declare_or_get("point_target_east_m", 300.0F);
    point_params.ground_speed_command_mps = declare_or_get(
        "point_ground_speed_command_mps", 20.0F);
    point_params.course_error_gain_per_s = declare_or_get(
        "point_course_error_gain_per_s", 1.2F);
    point_params.maximum_roll_degrees = flocking_params.max_roll_deg;
    point_params.gravity_mps2 = gravity_mps2;
    m_point_convergence = std::make_unique<
        collision_avoidance::guidance::PointConvergenceGuidance>(point_params);

    /* ── 고도 P-제어 파라미터 (airframe_spec.yaml) ── */
    m_alt_hold_p_gain = declare_or_get("alt_hold_p_gain", 0.5f);
    m_alt_hold_hr_max = declare_or_get("alt_hold_hr_max", 2.7f);

    RCLCPP_INFO(_node.get_logger(),
        "[Formation] Flocking params: lambda=%.2f beta=%.2f k1=%.2f k2=%.4f d=%.2f n=%d dt=%.4f",
        flocking_params.lambda, flocking_params.beta,
        flocking_params.k1, flocking_params.k2,
        flocking_params.desired_distance, flocking_params.neighbor_count,
        flocking_params.integration_dt);
    RCLCPP_INFO(_node.get_logger(),
        "[Formation] Airframe spec: airspeed=[%.9g,%.9g] hr_climb=%.1f hr_sink=%.1f roll_max=%.1f",
        flocking_params.airspeed_min, flocking_params.airspeed_max,
        flocking_params.height_rate_max_climb,
        flocking_params.height_rate_max_sink,
        flocking_params.max_roll_deg);
    RCLCPP_INFO(_node.get_logger(),
        "[Formation] Alt P-control: p_gain=%.2f hr_max=%.1f",
        m_alt_hold_p_gain, m_alt_hold_hr_max);

    /* rt_thread 는 노드 생성 시점부터 항상 돌도록 시작. */
    m_rt_running_mt2rt.store(true);
    m_rt_thread_mt = std::thread(&FormationMode::rt_loop, this);



}

FormationMode::~FormationMode()
{  /*메인 스레드 종료 시 스레드 회수를 위한 소멸자*/
    m_rt_running_mt2rt.store(false);
    if (m_rt_thread_mt.joinable()) { m_rt_thread_mt.join(); }
}

void FormationMode::queueFormationSnapshot()
{
    using collision_avoidance::formation::PeerTrack;
    collectGuidanceOutput();
    if (!m_clock || !m_agent_updated_mt[m_vehicle_id]) return;
    const auto frame = collision_avoidance::selection::controlFrame(m_clock->sample().reference_us);
    if (!frame || frame <= m_last_frame_mt) return;
    // A newer cooperative state can supply a peer whose odometry was delayed.
    // A completely lost peer stops gating the snapshot when its track expires.
    for (int peer = 0; peer < m_total_agent_num; ++peer) {
        // Leader-follower only needs the leader track, evaluated at each ownship update.
        if (m_leader_follower) break;
        if (m_agent_updated_mt[peer] || m_peer_tracks_mt[peer].hasExecutionAfterOdometryAt(frame)) continue;
        auto last = m_peer_tracks_mt[peer].odometryTime();
        if (!last) last = m_first_self_sample_us;
        if (frame <= last || frame - last < PeerTrack::lifetime_us) return;
    }
    collision_avoidance::types::ControlSnapshot snapshot{};
    snapshot.timestamp = frame * 1.e-6;
    snapshot.num_agents = m_total_agent_num;
    snapshot.agents[m_vehicle_id] = m_state_for_control_mt[m_vehicle_id];
    for (int peer = 0; peer < m_total_agent_num; ++peer) {
        const bool checking_slots = m_three_lap_leader_mt &&
            (m_sweep_mode || m_three_lap_leader_mt->phase() == OrbitPhase::Join);
        const bool ownship = peer == m_vehicle_id;
        const bool needed_by_guidance = ownship || !m_leader_follower || peer == 0 || checking_slots
            || m_rejoining_mt2rt.load();
        if (!needed_by_guidance && !m_peer_state_callback_mt) continue;
        collision_avoidance::estimation::PoseVel predicted;
        collision_avoidance::formation::AlignedPeerState aligned;
        std::uint64_t source{};
        if (m_peer_tracks_mt[peer].at(frame, m_peer_predictor, predicted,
                (!ownship && m_peer_state_callback_mt) ? &aligned : nullptr, &source) == PeerTrack::Model::Unavailable) {
            if (ownship) return;
            continue;
        }
        if (aligned.source_us && m_peer_state_callback_mt) {
            aligned.vehicle_id = peer;
            m_peer_state_callback_mt(aligned);
        }
        if (!needed_by_guidance) continue;
        auto & state = snapshot.agents[peer];
        Eigen::Map<Eigen::Vector3f>(state.position.data()) = predicted.pos;
        Eigen::Map<Eigen::Vector3f>(state.velocity.data()) = predicted.vel;
        state.update_state = true;
        state.timestamp = snapshot.timestamp;
        state.source_timestamp = source * 1.e-6;
    }
    if (m_orbit_mission_active_mt && m_three_lap_leader_mt) {
        const auto old_phase = m_three_lap_leader_mt->phase();
        const auto old_laps = m_three_lap_leader_mt->completedLaps();
        bool ready = true;
        if (m_sweep_mode) {
            for (int i=1; i<5; ++i) {
                const auto & peer_state = snapshot.agents[i];
                ready = ready && m_sweep_ready[i-1] && peer_state.update_state
                    && std::abs(snapshot.timestamp-peer_state.sourceTime()) <= .25;
            }
        }
        m_three_lap_leader_mt->update(snapshot,ready);
        if (old_laps != m_three_lap_leader_mt->completedLaps())
            RCLCPP_INFO(_node.get_logger(), "[Formation] mission lap=%u", m_three_lap_leader_mt->completedLaps());
        if (old_phase != m_three_lap_leader_mt->phase()) publishOrbitPhase(m_three_lap_leader_mt->phase());
    }
    if (!m_input_queue_mt2rt.try_push(snapshot)) return;
    m_last_frame_mt = frame;
    m_agent_updated_mt.fill(false);
}

void FormationMode::collectGuidanceOutput()
{
    // PX4 may publish slower than the guidance producer. Apply its latest completed frame.
    const auto pending = m_output_queue_rt2mt.sizeForConsumer();
    for (std::size_t i = 0; i < pending; ++i) {
        const auto output = *m_output_queue_rt2mt.try_pop();
        m_last_output_mt = output.command;
        m_output_sample_us_mt = output.sample_us;
        m_has_last_output_mt = true;
    }
    if (!m_clock) return;
    const bool was_available = m_has_last_output_mt;
    const auto now = m_clock->sample().reference_us;
    if (!now || now < m_output_sample_us_mt
        || now - m_output_sample_us_mt >= collision_avoidance::formation::PeerTrack::lifetime_us)
        m_has_last_output_mt = false;

    if (m_orbit_mission_active_mt && m_nominal_setpoint_callback_mt
        && (pending || (was_available && !m_has_last_output_mt))) {
        collision_avoidance::selection::
            ManeuverSelectionNominalSetpointSnapshot snapshot;
        // A queued or held target belongs to the state used by guidance.
        // New odometry at delivery must not re-date an older command.
        snapshot.timestamp_us = m_output_sample_us_mt;
        snapshot.valid = m_has_last_output_mt
            && !m_last_output_mt.is_fallback
            && snapshot.timestamp_us > 0;
        if (snapshot.valid) {
            snapshot.ground_speed_command_mps = m_last_output_mt.airspeed;
            snapshot.altitude_command_m =
                std::isfinite(m_last_output_mt.height_setpoint)
                ? -static_cast<double>(m_last_output_mt.height_setpoint)
                : std::numeric_limits<double>::quiet_NaN();
            snapshot.lateral_acceleration_px4_mps2 =
                m_last_output_mt.lateral_acceleration;
        }
        m_nominal_setpoint_callback_mt(snapshot);
    }
}

void FormationMode::observePeerIntent(
    int peer, const collision_avoidance::estimation::TrajectoryIntentPacket & packet)
{
    const auto now = m_clock ? m_clock->sample().reference_us : 0;
    if (now && (packet.source_timestamp_us <= now || packet.source_timestamp_us - now
            <= collision_avoidance::formation::PeerTrack::lifetime_us)) {
        m_peer_tracks_mt[peer].observeIntent(packet);
    }
}

void FormationMode::publishOrbitPhase(OrbitPhase phase)
{
    m_orbit_phase_mt2rt.store(phase);
    std_msgs::msg::UInt8 message;
    message.data = static_cast<std::uint8_t>(phase);
    m_orbit_phase_pub->publish(message);
    const char * names[] = {"cruise", "acquire_orbit", "count_laps", "join", "hold", "aligned"};
    RCLCPP_INFO(_node.get_logger(), "[Formation] mission phase=%s", names[message.data]);
}

void FormationMode::onActivate()
{
    RCLCPP_INFO(_node.get_logger(),
        "[Formation] activated (cruise alt=%.1f m, initial course=%.2f rad)",
        m_cruise_altitude_amsl, m_initial_course);

    /* main thread 는 V_desired 를 직접 건드리지 않음. rt_thread 에 재초기화 신호만 보냄. */
    m_rejoining_mt2rt.store(false);
    m_orbit_mission_active_mt = true;
    if (m_sweep_ready_pub) {
        std_msgs::msg::UInt8 ready;
        ready.data = m_orbit_mission_active_mt;
        m_sweep_ready_pub->publish(ready);
    }
    if (m_three_lap_leader_mt) {
        m_three_lap_leader_mt->reset();
        publishOrbitPhase(OrbitPhase::Cruise);
    }
    m_reinit_vdesired_mt2rt.store(true);
    m_orbit_override_published_mt = false;
    m_orbit_measured_bank_min_eas_mt = NAN;

    /* main thread 의 hold-last 상태 초기화 — 새 활성화 사이클에서는 처음부터 다시 */
    m_has_last_output_mt = false;
    m_last_output_mt = collision_avoidance::types::FwSetpoint{};
    m_output_sample_us_mt = 0;
    m_has_maneuver_decision_mt = false;
    if (m_maneuver_activation_gate_callback_mt) {
        m_maneuver_activation_gate_callback_mt(true);
    }

    /* 고도 P-제어 기준점 초기화 — 첫 유효 odometry 수신 시 캡처 */
    m_ref_pos_d_valid_mt = false;
}

void FormationMode::onDeactivate()
{
    m_orbit_mission_active_mt = false;
    if (m_sweep_ready_pub) {
        std_msgs::msg::UInt8 ready;
        ready.data = m_orbit_mission_active_mt;
        m_sweep_ready_pub->publish(ready);
    }
    if (m_three_lap_leader_mt) publishOrbitPhase(OrbitPhase::Cruise);
    recordPublishedSetpoint(0.0F, 0.0F, false);
    RCLCPP_INFO(_node.get_logger(), "[Formation] deactivated");
    if (m_maneuver_activation_gate_callback_mt) {
        m_maneuver_activation_gate_callback_mt(false);
    }
    /* rt_thread 는 소멸자에서 정지. 비활성화 시에는 안 멈춤
       (재활성화 시점에 다시 시작하느라 워밍업 갭 생기는 것 방지) */
}

/* ──────────────────────────────────────────────────────────────
   updateSetpoint — output_queue 에서 pop 하고 PX4 경계의 EAS 변환 후 인가.
   guidance 계산은 rt_thread 가 수행.
   ────────────────────────────────────────────────────────────── */
void FormationMode::updateSetpoint(float /*dt_s*/)
{
    const float wind_n = m_wind_n_mt2rt.load(std::memory_order_relaxed);
    const float wind_e = m_wind_e_mt2rt.load(std::memory_order_relaxed);
    const auto to_eas = [wind_n, wind_e, this](
                            float v_cmd, float course, float height_rate,
                            float lateral_acceleration) {
        const float raw_eas =
            collision_avoidance::control::computeRequiredEquivalentAirspeed(
            v_cmd,
            course,
            height_rate,
            wind_n,
            wind_e,
            0.0F,
            m_air_density_mt);
        return protectedEas(raw_eas, lateral_acceleration);
    };

    /* (0) VTOL 고정익 모드 확인 — FW 가 아니면 TECS 미작동 가능 */
    if (!_vtol_status->isFwMode()) {
        RCLCPP_ERROR_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000,
            "[Formation] VTOL is outside fixed-wing mode (state=%d); TECS may be inactive",
            static_cast<int>(_vtol_status->last().vehicle_vtol_state));
    }

    /* 10초마다 현재 상태 출력 */
    RCLCPP_INFO_THROTTLE(_node.get_logger(), *_node.get_clock(), 10000,
        "[Formation] vehicle=%d | vtol_state=%d(%s) | has_output=%d | fallback=%d | "
        "ground_course=%.2f v_cmd_ground=%.1f alt_sp=%.1f",
        m_vehicle_id,
        static_cast<int>(_vtol_status->last().vehicle_vtol_state),
        _vtol_status->isFwMode() ? "FW" :
            (_vtol_status->isMcMode() ? "MC" :
            (_vtol_status->isTransitioningToFw() ? "TRANS_FW" : "OTHER")),
        m_has_last_output_mt ? 1 : 0,
        m_last_output_mt.is_fallback ? 1 : 0,
        m_last_output_mt.course,
        m_last_output_mt.airspeed,
        m_cruise_altitude_amsl);

    /* (1) rt_thread 가 push 한 최신 setpoint pop */
    collectGuidanceOutput();

    if (avoidanceOverrideRequested()) {
        publishAvoidanceSetpoint();
        return;
    }

    if (m_orbit_override_published_mt) {
        RCLCPP_INFO(_node.get_logger(), "[Formation] orbit command handoff nominal active=%d reason=%u",
                    m_maneuver_decision_mt.activation_requested,
                    static_cast<unsigned>(m_maneuver_decision_mt.deactivation_reason));
        m_orbit_override_published_mt = false;
    }

    if (!m_has_last_output_mt) {
        recordPublishedSetpoint(0.0F, 0.0F, false);
        /* (3) 활성화 직후 rt_thread 가 아직 첫 결과를 push 못함 → cruise fallback */
        const float v_cmd_eas = to_eas(
            m_initial_ground_speed, m_initial_course, 0.0F, 0.0F);
        if (std::isfinite(m_cruise_altitude_amsl)) {
            _fw_setpoint->updateWithAltitude(
                m_cruise_altitude_amsl, m_initial_course, v_cmd_eas);
        } else {
            _fw_setpoint->updateWithHeightRate(
                0.f, m_initial_course, v_cmd_eas);
        }
        return;
    }

    /* (4) m_last_output_mt 값 인가. is_fallback 이면 cruise. */
    if (m_last_output_mt.is_fallback) {
        recordPublishedSetpoint(0.0F, 0.0F, false);
        const float v_cmd_eas = to_eas(
            m_initial_ground_speed, m_initial_course, 0.0F, 0.0F);
        if (std::isfinite(m_cruise_altitude_amsl)) {
            _fw_setpoint->updateWithAltitude(
                m_cruise_altitude_amsl, m_initial_course, v_cmd_eas);
        } else {
            _fw_setpoint->updateWithHeightRate(
                0.f, m_initial_course, v_cmd_eas);
        }
    } else {
        /* 2D flocking → lateral_acceleration + ground-speed command.
           현재 ground course로 EAS feed-forward만 계산하며 ground-speed 추종을
           보장하는 별도 제어기는 아니다.
           course 를 설정하지 않으면(NAN) lateral_acceleration 이 직접 제어 입력이 됨.
           현재 이 경로는 수직 채널을 PX4에 보내지 않으므로 EAS 변환에도
           height_rate=0 을 사용한다. */
        const float horizontal_ground_speed = std::sqrt(std::fmax(
            0.0F,
            m_last_output_mt.airspeed * m_last_output_mt.airspeed
                - m_last_output_mt.height_rate * m_last_output_mt.height_rate));
        const float v_cmd_eas = to_eas(
            horizontal_ground_speed, m_last_output_mt.course, 0.0F,
            m_last_output_mt.lateral_acceleration);
        px4_ros2::FwLateralLongitudinalSetpoint sp;
        sp.withLateralAcceleration(m_last_output_mt.lateral_acceleration)
          .withEquivalentAirspeed(v_cmd_eas);
        if (m_leader_follower && m_leader_follower->orbitEnabled() && std::isfinite(m_cruise_altitude_amsl))
            sp.withAltitude(m_cruise_altitude_amsl);
        collision_avoidance::selection::ManeuverBudgetTrace trace;
        if (m_budget_records) collision_avoidance::selection::stampBudgetTrace(trace);
        _fw_setpoint->update(sp);
        recordPublishedSetpoint(horizontal_ground_speed,
                               m_last_output_mt.lateral_acceleration, true);
        traceSetpoint(trace.wall_ns, trace.steady_ns, false,
                      m_last_output_mt.lateral_acceleration, horizontal_ground_speed, v_cmd_eas);
    }
}

// Executor-thread command delivery shared by decision events and the
// existing periodic setpoint refresh. No guidance recomputation here.
bool FormationMode::avoidanceOverrideRequested() const
{
    return !m_collision_avoidance_shadow_only_mt
        && m_has_maneuver_decision_mt
        && m_maneuver_decision_mt.coordination_qualified
        && m_maneuver_decision_mt.command_execution_requested;
}

void FormationMode::setManeuverSelectionDecision(
    const collision_avoidance::selection::ManeuverSelectionDecision & decision)
{
    const bool previously_requested = avoidanceOverrideRequested();
    const auto previous_input = m_maneuver_decision_mt.ownship_input;
    m_maneuver_decision_mt = decision;
    m_has_maneuver_decision_mt = true;

    // Runs on the same executor as updateSetpoint. An executable new command
    // need not wait for the next periodic setpoint tick. Decision heartbeats
    // still use the existing periodic publisher, not extra immediate writes.
    if (isActive() && avoidanceOverrideRequested()
        && (!previously_requested
            || previous_input.a_lat_cmd != decision.ownship_input.a_lat_cmd
            || previous_input.V_cmd != decision.ownship_input.V_cmd)) {
        publishAvoidanceSetpoint();
    }
}

float FormationMode::protectedEas(float raw_eas, float lateral_acceleration) const
{
    const float command = collision_avoidance::control::applyTurnMinimumEquivalentAirspeed(
        raw_eas, m_minimum_level_eas, lateral_acceleration, m_gravity);
    // During roll-out the aircraft can still be banked after the requested turn relaxes.
    return std::isfinite(command) ? std::fmax(command, m_orbit_measured_bank_min_eas_mt) : command;
}

void FormationMode::publishAvoidanceSetpoint()
{
    float course = m_initial_course;
    if (m_vehicle_id >= 0
        && m_vehicle_id < static_cast<int>(m_state_for_control_mt.size())) {
        const auto & velocity = m_state_for_control_mt[m_vehicle_id].velocity;
        if (std::isfinite(velocity[0]) && std::isfinite(velocity[1])
            && std::hypot(velocity[0], velocity[1]) > 1.0e-3F) {
            course = std::atan2(velocity[1], velocity[0]);
        }
    }
    const float lateral_acceleration =
        static_cast<float>(m_maneuver_decision_mt.ownship_input.a_lat_cmd);
    const float v_cmd_ground =
        static_cast<float>(m_maneuver_decision_mt.ownship_input.V_cmd);
    const float raw_eas =
        collision_avoidance::control::computeRequiredEquivalentAirspeed(
            v_cmd_ground, course, 0.0F,
            m_wind_n_mt2rt.load(std::memory_order_relaxed),
            m_wind_e_mt2rt.load(std::memory_order_relaxed),
            0.0F, m_air_density_mt);
    const float v_cmd_eas = protectedEas(raw_eas, lateral_acceleration);
    px4_ros2::FwLateralLongitudinalSetpoint sp;
    sp.withLateralAcceleration(lateral_acceleration)
      .withEquivalentAirspeed(v_cmd_eas);
    if (m_leader_follower && m_leader_follower->orbitEnabled() && std::isfinite(m_cruise_altitude_amsl))
        sp.withAltitude(m_cruise_altitude_amsl);
    collision_avoidance::selection::ManeuverBudgetTrace trace;
    if (m_budget_records) collision_avoidance::selection::stampBudgetTrace(trace);
    _fw_setpoint->update(sp);
    if (!m_orbit_override_published_mt && ((m_leader_follower && m_leader_follower->orbitEnabled())
            || (!m_leader_follower && !m_point_convergence_test_mode))) {
        RCLCPP_INFO(_node.get_logger(), "[Formation] orbit command handoff avoidance");
        m_orbit_override_published_mt = true;
        const auto phase = m_orbit_phase_mt2rt.load();
        if (m_project_rejoin && (!m_leader_follower || (m_vehicle_id > 0
            && (phase == OrbitPhase::Join || phase == OrbitPhase::Aligned)))) {
            m_rejoining_mt2rt.store(true);
        }
    }
    recordPublishedSetpoint(v_cmd_ground, lateral_acceleration, true, true);
    traceSetpoint(trace.wall_ns, trace.steady_ns, true, lateral_acceleration,
                  v_cmd_ground, v_cmd_eas);
    RCLCPP_WARN_THROTTLE(
        _node.get_logger(), *_node.get_clock(), 1000,
        "[Formation] collision-avoidance override: candidate=%u AD=%.2f "
        "a_lat=%.2f v_ground=%.2f",
        static_cast<unsigned>(m_maneuver_decision_mt.ownship_candidate_id),
        m_maneuver_decision_mt.ad_m, lateral_acceleration, v_cmd_ground);
}

void FormationMode::recordPublishedSetpoint(
    float ground_speed, float lateral_acceleration, bool valid, bool avoidance)
{
    if (!m_published_setpoint_callback_mt
        || m_latest_self_state_timestamp_us_mt == 0) return;
    collision_avoidance::selection::ManeuverSelectionPublishedSetpointSnapshot snapshot;
    // Publication is an event between frames. Preserve its actual common-clock time.
    snapshot.timestamp_us = m_clock->sample().reference_us;
    if (!snapshot.timestamp_us || snapshot.timestamp_us < m_last_published_setpoint_timestamp_us_mt) {
        if (!m_last_published_setpoint_timestamp_us_mt) return;
        // Mark the unknown interval so prediction cannot integrate through it.
        snapshot.timestamp_us = m_last_published_setpoint_timestamp_us_mt;
        m_published_setpoint_callback_mt(snapshot);
        return;
    }
    m_last_published_setpoint_timestamp_us_mt = snapshot.timestamp_us;
    // These lateral paths publish EAS, not an altitude/height-rate command.
    // Retain the predictor's existing ground-speed and level-flight convention.
    snapshot.input = {ground_speed, std::numeric_limits<double>::quiet_NaN(),
                      0.0, lateral_acceleration};
    snapshot.valid = valid;
    snapshot.avoidance = avoidance;
    m_published_setpoint_callback_mt(snapshot);
}

void FormationMode::traceSetpoint(
    std::uint64_t begin_wall_ns, std::uint64_t begin_steady_ns, bool avoidance,
    float lateral_acceleration, float ground_speed, float eas)
{
    if (!m_budget_records) return;
    collision_avoidance::selection::ManeuverBudgetTrace trace;
    collision_avoidance::selection::stampBudgetTrace(trace);
    trace.publish_end_wall_ns = trace.wall_ns;
    trace.wall_ns = begin_wall_ns;
    trace.steady_ns = begin_steady_ns;
    trace.event = 4;
    trace.vehicle_id = m_vehicle_id;
    trace.state_timestamp_us = m_latest_self_state_timestamp_us_mt;
    trace.evaluation_timestamp_us = avoidance ? m_maneuver_decision_mt.recovery_timestamp_us
                                             : m_output_sample_us_mt;
    trace.epoch = m_maneuver_decision_mt.local_selection_epoch;
    trace.candidate_id = m_maneuver_decision_mt.ownship_candidate_id;
    trace.input_revision = m_maneuver_decision_mt.selected_candidate_input_revisions[m_vehicle_id];
    trace.active = avoidance;
    trace.lateral_acceleration_mps2 = lateral_acceleration;
    trace.ground_speed_command_mps = ground_speed;
    trace.equivalent_airspeed_command_mps = eas;
    trace.dropped_trace_count = m_budget_records->dropped;
    m_budget_records->append(trace);
}

void FormationMode::rt_loop()
{
    bool first_push_done = false;
    bool rejoin_reported = false;
    collision_avoidance::guidance::LeaderFollowerGuidance::RejoinStats flock_stats{};

    while (m_rt_running_mt2rt.load()) {
        /* (0) 활성화 직후 재초기화 신호 처리 */
        if (m_reinit_vdesired_mt2rt.exchange(false)) {
            first_push_done = false;
            rejoin_reported = false;
            flock_stats = {};
            if (m_leader_follower) m_leader_follower->reset();
        }

        std::optional<collision_avoidance::types::ControlSnapshot> input_state =
            m_input_queue_mt2rt.try_pop();

        if (!input_state.has_value() || !m_flocking) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }



        const auto & snapshot = input_state.value();
        const int self_idx    = m_vehicle_id;

        if (self_idx < 0 || self_idx >= snapshot.num_agents) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        /* (1) self 상태 추출 */
        collision_avoidance::types::AgentState self;
            self.pos_n = snapshot.agents[self_idx].position[0];
            self.pos_e = snapshot.agents[self_idx].position[1];
            self.pos_d = snapshot.agents[self_idx].position[2];
            self.vel_n = snapshot.agents[self_idx].velocity[0];
            self.vel_e = snapshot.agents[self_idx].velocity[1];
            self.vel_d = snapshot.agents[self_idx].velocity[2];
            self.speed = std::sqrt(  ( self.vel_n *self.vel_n) + (self.vel_e*self.vel_e)+ (self.vel_d*self.vel_d)  );
            self.psi   = std::atan2(self.vel_e, self.vel_n);   
            const float v_horizontal = std::sqrt(self.vel_n * self.vel_n                                                                                                                                             
                                        + self.vel_e * self.vel_e);
            self.gamma = std::atan2(-self.vel_d, v_horizontal);       

        /* (2) others 를 정적 버퍼 m_others_buf_rt 에 채움 — heap 할당 0 */
        int num_others = 0;
        for (int i = 0; i < snapshot.num_agents; i++) {
            if (i == self_idx || !snapshot.agents[i].update_state) continue;
            if (num_others >= static_cast<int>(
                    collision_avoidance::types::kMaxAgents)) break;  /* 안전 가드 */
            collision_avoidance::types::AgentState & s = m_others_buf_rt[num_others];
                s.pos_n = snapshot.agents[i].position[0];   
                s.pos_e = snapshot.agents[i].position[1];
                s.pos_d = snapshot.agents[i].position[2];
                s.vel_n = snapshot.agents[i].velocity[0];                                                                                                                                                                
                s.vel_e = snapshot.agents[i].velocity[1];
                s.vel_d = snapshot.agents[i].velocity[2];                                                                                                                                                                
                s.speed = std::sqrt(s.vel_n * s.vel_n + s.vel_e * s.vel_e + s.vel_d * s.vel_d);                                                                                                                          
                s.psi   = std::atan2(s.vel_e, s.vel_n);     
                const float v_h = std::sqrt(s.vel_n * s.vel_n + s.vel_e * s.vel_e);                                                                                                                                      
                s.gamma = std::atan2(-s.vel_d, v_h);        

            num_others++;
        }

        /* (3) Guidance acceleration, integration and saturation. */
        /* (3b) height_setpoint — formation 시작 시점에 캡처된 reference NED z (m).
                 m_ref_pos_d_mt 가 아직 캡처 전이면 NaN 으로 전달 → FlockingGuidance 가 무시. */
        const float height_setpoint = m_ref_pos_d_valid_mt
                                          ? m_ref_pos_d_mt
                                          : std::nanf("");

        collision_avoidance::types::FwSetpoint out;
        if (m_leader_follower) {
            const bool was_joining = m_leader_follower->joining();
            std::optional<OrbitPhase> mission_phase;
            if (m_orbit_phase_pub || m_orbit_phase_sub) mission_phase = m_orbit_phase_mt2rt.load();
            const auto previous_stage = m_leader_follower->routeStage();
            const auto previous_turns = m_leader_follower->ellipseTurns();
            out = m_leader_follower->compute(snapshot, self_idx, height_setpoint, mission_phase,
                                             m_rejoining_mt2rt.load());
            if (m_project_rejoin && !rejoin_reported && mission_phase == OrbitPhase::Hold) {
                const auto stats = m_leader_follower->rejoinStats();
                RCLCPP_INFO(_node.get_logger(), "[Formation] rejoin evaluated=%u projected=%u infeasible=%u",
                            stats.evaluated, stats.projected, stats.infeasible);
                rejoin_reported = true;
            }
            const auto stage = m_leader_follower->routeStage();
            if (previous_turns < 1. && m_leader_follower->ellipseTurns() >= 1.)
                RCLCPP_INFO(_node.get_logger(), "[Formation] ellipse lap complete");
            if (stage != previous_stage) {
                using Guidance = collision_avoidance::guidance::LeaderFollowerGuidance;
                const char * name = stage == Guidance::RouteStage::Straight ? "straight"
                    : stage == Guidance::RouteStage::SCurve ? "s_curve"
                    : stage == Guidance::RouteStage::Ellipse ? "ellipse" : "large_orbit";
                const auto & r = m_leader_follower->route();
                if (stage == Guidance::RouteStage::Ellipse)
                    RCLCPP_INFO(_node.get_logger(), "[Formation] ellipse major=%.1f minor=%.1f bridge=%.1f",
                                r.major_m, r.minor_m, r.bridge_m);
                RCLCPP_INFO(_node.get_logger(), "[Formation] route=%s origin=%.4f,%.4f course=%.8f straight=%.1f curve=%.1f amplitude=%.1f radius=%.1f",
                    name, r.north, r.east, r.course, r.straight_m, r.curve_m, r.amplitude_m, r.radius_m);
            }
            if (!was_joining && m_leader_follower->joining())
                RCLCPP_INFO(_node.get_logger(), "[Formation] cruise complete, assigned slot pursuit started");
        } else if (m_point_convergence_test_mode) {
            out = m_point_convergence->computeFwSetpoint(self, height_setpoint);
        } else {
            out = m_flocking->computeFwSetpoint(self, m_others_buf_rt, num_others, height_setpoint);
            if (m_rejoining_mt2rt.load()) {
                const auto & p = m_flocking->parameters();
                const auto status = collision_avoidance::guidance::projectFlockingRejoin(
                    snapshot,self_idx,p.desired_distance,p.integration_dt,p.airspeed_min,p.airspeed_max,
                    m_gravity*std::tan(p.max_roll_deg*static_cast<float>(M_PI/180.)),out);
                using collision_avoidance::guidance::Projection;
                ++flock_stats.evaluated;
                if (status == Projection::Projected) ++flock_stats.projected;
                if (status == Projection::Infeasible) ++flock_stats.infeasible;
            }
        }





        /* (4) output_queue 로 push */
        const auto sample_us = static_cast<std::uint64_t>(
            std::llround(snapshot.agents[self_idx].timestamp * 1.e6));
        m_output_queue_rt2mt.try_push({out, sample_us});

        if (!first_push_done) {
            first_push_done = true;
            RCLCPP_INFO(_node.get_logger(),
                "[Formation] First guidance output: ground_course=%.2f "
                "v_cmd_ground=%.2f hr=%.2f fallback=%d",
                out.course, out.airspeed, out.height_rate, out.is_fallback);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (m_project_rejoin && !m_leader_follower) {
        RCLCPP_INFO(_node.get_logger(), "[Formation] rejoin evaluated=%u projected=%u infeasible=%u",
                    flock_stats.evaluated, flock_stats.projected, flock_stats.infeasible);
    }
}

void FormationMode::writeStoppedObservations(std::ostream & out) const
{
    collision_avoidance::communication::writeStoppedBudget(
        out, m_vehicle_id, "setpoint", m_budget_records.get());
}
