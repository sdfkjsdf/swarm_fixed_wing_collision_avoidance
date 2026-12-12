cmake_minimum_required(VERSION 3.8)
project(collision_avoidance)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
    set_property(
        CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
        Debug Release RelWithDebInfo MinSizeRel
    )
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(px4_ros2_cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Threads REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/TrajectoryCone.msg"
    "msg/TrajectoryIntent.msg"
    "msg/TrajectoryCandidate.msg"
    "msg/TrajectoryIntentBatch.msg"
    "msg/TrajectoryIntentRefresh.msg"
    "msg/TrajectoryIntentPlan.msg"
    "msg/ManeuverSelectionDecision.msg"
    "msg/ManeuverCoordination.msg"
    "msg/ReturnCoordination.msg"
    "msg/ReturnPermission.msg"
    "msg/PairedRecovery.msg"
    "msg/ReturnDependency.msg"
    "msg/InteractionGraphDiagnostics.msg"
    "msg/ManeuverBudgetTrace.msg"
)
rosidl_get_typesupport_target(collision_avoidance_typesupport_target
    ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(common_coordinate_transform STATIC
    src/coordinate/CommonNedTransform.cpp
)
add_library(collision_avoidance::common_coordinate_transform ALIAS
    common_coordinate_transform
)
target_include_directories(common_coordinate_transform PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# Existing ground-speed/course/wind conversion shared by PX4-facing modes.
add_library(ground_to_eas_adapter STATIC
    src/control/GroundToEasAdapter.cpp
)
add_library(collision_avoidance::ground_to_eas_adapter ALIAS
    ground_to_eas_adapter
)
target_include_directories(ground_to_eas_adapter PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# ROS-independent V4 scalar safe-control interval core.
add_library(safe_control_set_v4 STATIC
    src/selection/SafeControlSetV4.cpp
)
add_library(collision_avoidance::safe_control_set_v4 ALIAS
    safe_control_set_v4
)
target_include_directories(safe_control_set_v4 PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# ROS-independent Mode-B fixed-direction backup dynamics and rollouts.
add_library(backup_control_model_v4 STATIC
    src/selection/BackupControlModelV4.cpp
)
add_library(collision_avoidance::backup_control_model_v4 ALIAS
    backup_control_model_v4
)
target_include_directories(backup_control_model_v4 PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(backup_control_model_v4 PUBLIC
    safe_control_set_v4
)

# Phase-1 Mode-B path and terminal-turn branch certifier.
add_library(backup_safety_certifier_v4 STATIC
    src/selection/BackupSafetyCertifierV4.cpp
)
add_library(collision_avoidance::backup_safety_certifier_v4 ALIAS
    backup_safety_certifier_v4
)
target_include_directories(backup_safety_certifier_v4 PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(backup_safety_certifier_v4 PUBLIC
    backup_control_model_v4
)

# Phase-2 Mode-B directional sensitivity and scalar OI interpolation.
add_library(backup_control_interpolator_v4 STATIC
    src/selection/BackupControlInterpolatorV4.cpp
)
add_library(collision_avoidance::backup_control_interpolator_v4 ALIAS
    backup_control_interpolator_v4
)
target_include_directories(backup_control_interpolator_v4 PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(backup_control_interpolator_v4 PUBLIC
    backup_safety_certifier_v4
)

# ROS-independent Lockheed baseline formation discrimination and calibration
# support. This target only produces a new-activation inhibit decision; it has
# no dependency on CBF or active-maneuver termination code.
add_library(formation_discrimination STATIC
    src/formation/FormationDiscrimination.cpp
    src/formation/FormationCalibration.cpp
)
add_library(collision_avoidance::formation_discrimination ALIAS
    formation_discrimination
)
target_include_directories(formation_discrimination PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# ROS-independent adapter from V4 intervals to existing predictor inputs.
add_library(safe_control_candidate_adapter STATIC
    src/selection/SafeControlCandidateAdapter.cpp
)
add_library(collision_avoidance::safe_control_candidate_adapter ALIAS
    safe_control_candidate_adapter
)
target_include_directories(safe_control_candidate_adapter PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(safe_control_candidate_adapter PUBLIC
    safe_control_set_v4
    backup_control_interpolator_v4
)

# Pure C++ trajectory predictor. This is the production source of truth used by
# both the onboard runtime and the HILS verification packages.
add_library(trajectory_prediction_core STATIC
    src/estimation/trajectory_prediction/TrajectoryPredict.cpp
    src/estimation/trajectory_prediction/TrajectoryUncertainty.cpp
)
add_library(collision_avoidance::trajectory_prediction_core ALIAS
    trajectory_prediction_core
)
target_include_directories(trajectory_prediction_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# Trajectory reconstruction is kept as a separate target so prediction can be
# tested and deployed without pulling reconstruction code into every consumer.
add_library(trajectory_reconstruction STATIC
    src/estimation/reconstruction/ReconstructTrajectory.cpp
)
add_library(collision_avoidance::trajectory_reconstruction ALIAS
    trajectory_reconstruction
)
target_include_directories(trajectory_reconstruction PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(trajectory_reconstruction PUBLIC
    trajectory_prediction_core
    Eigen3::Eigen
)

# ROS-independent A-to-B trajectory-intent pipeline. Transport wrappers may
# copy/serialize the fixed packet without duplicating prediction algorithms.
add_library(trajectory_intent STATIC
    src/estimation/trajectory_prediction/TrajectoryIntent.cpp
)
add_library(collision_avoidance::trajectory_intent ALIAS
    trajectory_intent
)
target_include_directories(trajectory_intent PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(trajectory_intent PUBLIC
    trajectory_prediction_core
    trajectory_reconstruction
)

# Phase-4 bridge from the existing reconstructed intent to the common-time,
# full-horizon threat trajectory consumed by Mode B.
add_library(backup_threat_intent_adapter_v4 STATIC
    src/selection/BackupThreatIntentAdapterV4.cpp
)
add_library(collision_avoidance::backup_threat_intent_adapter_v4 ALIAS
    backup_threat_intent_adapter_v4
)
target_include_directories(backup_threat_intent_adapter_v4 PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(backup_threat_intent_adapter_v4 PUBLIC
    trajectory_intent
    backup_safety_certifier_v4
)

# Static two-aircraft Current-Best + two-alternate evaluator. It consumes the
# 46-point mean/cone already reconstructed by trajectory_intent and adds no
# second reconstruction or covariance implementation.
add_library(maneuver_combination_evaluator STATIC
    src/selection/ManeuverCombinationEvaluator.cpp
)
add_library(collision_avoidance::maneuver_combination_evaluator ALIAS
    maneuver_combination_evaluator
)
target_include_directories(maneuver_combination_evaluator PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(maneuver_combination_evaluator PUBLIC
    trajectory_intent
)

add_library(pairwise_ad_certification STATIC
    src/selection/PairwiseAdCertification.cpp
)
add_library(collision_avoidance::pairwise_ad_certification ALIAS
    pairwise_ad_certification
)
target_include_directories(pairwise_ad_certification PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(pairwise_ad_certification PUBLIC
    maneuver_combination_evaluator
)

# ROS-independent Lockheed-inspired swarm interaction graph.  This is a
# project adaptation of threat isolation, not a graph algorithm published by
# Lockheed Martin.
add_library(interaction_graph STATIC
    src/selection/InteractionGraph.cpp
)
add_library(collision_avoidance::interaction_graph ALIAS interaction_graph)
target_include_directories(interaction_graph PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(interaction_graph PUBLIC
    pairwise_ad_certification
)

# Per-aircraft five-stage runtime worker. ROS callbacks remain in the onboard
# node. Prediction/control state has one owner; immutable 4 Hz evaluation jobs
# run on a separate SPSC-fed thread without blocking 20 Hz trajectory refresh.
# Remote spline/cone reconstruction owns another worker and complete-set channel.
add_library(maneuver_selection_worker STATIC
    src/selection/ManeuverActivationController.cpp
    src/selection/HeuristicCandidateSelector.cpp
    src/selection/ManeuverSelectionWorker.cpp
    src/selection/ManeuverEvaluationWorker.cpp
    src/selection/RemoteTrajectoryWorker.cpp
    src/selection/ManeuverSelectionWorkerActivation.cpp
    src/selection/ManeuverSelectionWorkerPairedRecovery.cpp
    src/selection/ManeuverSelectionWorkerCoordination.cpp
    src/selection/ManeuverSelectionWorkerInteractionGraph.cpp
    src/selection/ManeuverSelectionWorkerTrajectory.cpp
    src/selection/ManeuverSelectionWorkerV4.cpp
)
add_library(collision_avoidance::maneuver_selection_worker ALIAS
    maneuver_selection_worker
)
target_include_directories(maneuver_selection_worker PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(maneuver_selection_worker PUBLIC
    maneuver_combination_evaluator
    pairwise_ad_certification
    interaction_graph
    safe_control_candidate_adapter
    backup_threat_intent_adapter_v4
    formation_discrimination
    Threads::Threads
)

add_library(trajectory_intent_transport STATIC
    src/communication/TrajectoryIntentTransport.cpp
)
add_library(collision_avoidance::trajectory_intent_transport ALIAS
    trajectory_intent_transport
)
target_include_directories(trajectory_intent_transport PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(trajectory_intent_transport rclcpp)
target_link_libraries(trajectory_intent_transport
    trajectory_intent
    "${collision_avoidance_typesupport_target}"
)

add_library(distributed_maneuver_selection_runtime STATIC
    src/communication/DistributedManeuverSelectionRuntime.cpp
)
add_library(collision_avoidance::distributed_maneuver_selection_runtime ALIAS
    distributed_maneuver_selection_runtime
)
target_include_directories(distributed_maneuver_selection_runtime PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(distributed_maneuver_selection_runtime rclcpp px4_msgs)
target_link_libraries(distributed_maneuver_selection_runtime
    maneuver_selection_worker
    trajectory_intent_transport
    "${collision_avoidance_typesupport_target}"
)

install(TARGETS
    common_coordinate_transform
    ground_to_eas_adapter
    safe_control_set_v4
    backup_control_model_v4
    backup_safety_certifier_v4
    backup_control_interpolator_v4
    formation_discrimination
    backup_threat_intent_adapter_v4
    safe_control_candidate_adapter
    trajectory_prediction_core
    trajectory_reconstruction
    trajectory_intent
    maneuver_combination_evaluator
    pairwise_ad_certification
    interaction_graph
    maneuver_selection_worker
    trajectory_intent_transport
    distributed_maneuver_selection_runtime
    EXPORT collision_avoidance_targets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)
install(EXPORT collision_avoidance_targets
    NAMESPACE collision_avoidance::
    DESTINATION share/${PROJECT_NAME}/cmake
)
install(DIRECTORY include/
    DESTINATION include
)

ament_export_targets(collision_avoidance_targets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(Eigen3)
ament_export_dependencies(rclcpp)
ament_export_dependencies(px4_msgs)
ament_export_dependencies(Threads)
ament_export_dependencies(rosidl_default_runtime)

add_executable(vtol_guidance_node
    src/nodes/vtol_guidance_main.cpp
    src/modes/VtolPreflightMode.cpp
    src/formation/PeerTrack.cpp
    src/modes/FormationMode.cpp
    src/modes/VtolGuidanceExecutor.cpp
    src/guidance/FlockingGuidance.cpp
    src/guidance/LeaderFollowerGuidance.cpp
    src/guidance/PointConvergenceGuidance.cpp
)
target_include_directories(vtol_guidance_node PRIVATE include)
ament_target_dependencies(vtol_guidance_node px4_msgs std_msgs)
target_link_libraries(vtol_guidance_node
    Eigen3::Eigen
    rclcpp::rclcpp
    px4_ros2_cpp::px4_ros2_cpp
    ground_to_eas_adapter
    maneuver_selection_worker
    trajectory_intent_transport
    distributed_maneuver_selection_runtime
)

add_executable(coordinate_transformer_node
    src/nodes/coordinate_transformer_main.cpp
    src/coordinate/TransferSameCoordinate.cpp
)
target_include_directories(coordinate_transformer_node PRIVATE include)
ament_target_dependencies(coordinate_transformer_node rclcpp px4_msgs)
target_link_libraries(coordinate_transformer_node
    common_coordinate_transform
    "${collision_avoidance_typesupport_target}"
)

install(TARGETS
    vtol_guidance_node
    coordinate_transformer_node
    DESTINATION lib/${PROJECT_NAME}
)

# yaml config 도 install 하면 ros2 launch 등에서 참조 가능
install(DIRECTORY config/
    DESTINATION share/${PROJECT_NAME}/config
)
install(PROGRAMS
    tools/plot_formation_range_closure.py
    tools/run_guidance_vehicle.sh
    DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_peer_track test/test_peer_track.cpp src/formation/PeerTrack.cpp)
    target_link_libraries(test_peer_track trajectory_intent)

    ament_add_gtest(test_trajectory_predict
        test/test_trajectory_predict.cpp
    )
    target_link_libraries(test_trajectory_predict
        trajectory_prediction_core
    )
    target_include_directories(test_trajectory_predict PRIVATE include)

    ament_add_gtest(test_trajectory_uncertainty
        test/test_trajectory_uncertainty.cpp
    )
    target_link_libraries(test_trajectory_uncertainty
        trajectory_prediction_core
    )
    target_include_directories(test_trajectory_uncertainty PRIVATE include)

    ament_add_gtest(test_trajectory_intent
        test/test_trajectory_intent.cpp
    )
    target_link_libraries(test_trajectory_intent
        trajectory_intent
    )
    target_include_directories(test_trajectory_intent PRIVATE include)

    ament_add_gtest(test_trajectory_intent_transport
        test/test_trajectory_intent_transport.cpp
    )
    target_link_libraries(test_trajectory_intent_transport
        trajectory_intent_transport
    )
    target_include_directories(test_trajectory_intent_transport PRIVATE include)

    ament_add_gtest(test_maneuver_combination_evaluator
        test/test_maneuver_combination_evaluator.cpp
    )
    target_link_libraries(test_maneuver_combination_evaluator
        maneuver_combination_evaluator
    )
    target_include_directories(test_maneuver_combination_evaluator PRIVATE include)

    ament_add_gtest(test_maneuver_selection_worker
        test/test_maneuver_selection_worker.cpp
    )
    target_link_libraries(test_maneuver_selection_worker
        maneuver_selection_worker
    )
    target_include_directories(test_maneuver_selection_worker PRIVATE include)

    ament_add_gtest(test_remote_trajectory_worker test/test_remote_trajectory_worker.cpp)
    target_link_libraries(test_remote_trajectory_worker maneuver_selection_worker)
    target_include_directories(test_remote_trajectory_worker PRIVATE include)

    ament_add_gtest(test_interaction_graph
        test/test_interaction_graph.cpp
    )
    target_link_libraries(test_interaction_graph
        interaction_graph
    )
    target_include_directories(test_interaction_graph PRIVATE include)

    ament_add_gtest(test_pairwise_ad_certification
        test/test_pairwise_ad_certification.cpp
    )
    target_link_libraries(test_pairwise_ad_certification
        pairwise_ad_certification
    )
    target_include_directories(
        test_pairwise_ad_certification PRIVATE include)

    ament_add_gtest(test_cpa_guard_return test/test_cpa_guard_return.cpp)
    target_link_libraries(test_cpa_guard_return maneuver_selection_worker)
    target_include_directories(test_cpa_guard_return PRIVATE include)

    ament_add_gtest(test_return_permission test/test_return_permission.cpp)
    target_include_directories(test_return_permission PRIVATE include)

    ament_add_gtest(test_dependency_return test/test_dependency_return.cpp)
    target_include_directories(test_dependency_return PRIVATE include)

    ament_add_gtest(test_return_barrier test/test_return_barrier.cpp)
    target_include_directories(test_return_barrier PRIVATE include)

    ament_add_gtest(test_maneuver_activation_controller
        test/test_maneuver_activation_controller.cpp
    )
    target_link_libraries(test_maneuver_activation_controller
        maneuver_selection_worker
    )
    target_include_directories(
        test_maneuver_activation_controller PRIVATE include)

    ament_add_gtest(test_heuristic_candidate_selector
        test/test_heuristic_candidate_selector.cpp
    )
    target_link_libraries(test_heuristic_candidate_selector
        maneuver_selection_worker
    )
    target_include_directories(test_heuristic_candidate_selector PRIVATE include)

    ament_add_gtest(test_leader_follower_guidance
        test/test_leader_follower_guidance.cpp
        src/guidance/LeaderFollowerGuidance.cpp)
    target_include_directories(test_leader_follower_guidance PRIVATE include)

    ament_add_gtest(test_point_convergence_guidance
        test/test_point_convergence_guidance.cpp
        src/guidance/PointConvergenceGuidance.cpp
    )
    target_include_directories(test_point_convergence_guidance PRIVATE include)

    ament_add_gtest(test_distributed_maneuver_selection_runtime
        test/test_distributed_maneuver_selection_runtime.cpp
    )
    ament_target_dependencies(
        test_distributed_maneuver_selection_runtime rclcpp px4_msgs)
    target_link_libraries(test_distributed_maneuver_selection_runtime
        distributed_maneuver_selection_runtime
    )
    target_include_directories(
        test_distributed_maneuver_selection_runtime PRIVATE include)

    ament_add_gtest(test_global_types
        test/test_global_types.cpp
    )
    target_include_directories(test_global_types PRIVATE include)

    ament_add_gtest(test_common_ned_transform
        test/test_common_ned_transform.cpp
    )
    target_link_libraries(test_common_ned_transform
        common_coordinate_transform
    )
    target_include_directories(test_common_ned_transform PRIVATE include)

    ament_add_gtest(test_ground_to_eas_adapter
        test/test_ground_to_eas_adapter.cpp
    )
    target_link_libraries(test_ground_to_eas_adapter
        ground_to_eas_adapter
    )
    target_include_directories(test_ground_to_eas_adapter PRIVATE include)

    ament_add_gtest(test_safe_control_set_v4
        test/test_safe_control_set_v4.cpp
    )
    target_link_libraries(test_safe_control_set_v4
        safe_control_set_v4
    )
    target_include_directories(test_safe_control_set_v4 PRIVATE include)

    ament_add_gtest(test_backup_safety_certifier_v4
        test/test_backup_safety_certifier_v4.cpp
    )
    target_link_libraries(test_backup_safety_certifier_v4
        backup_safety_certifier_v4
    )
    target_include_directories(
        test_backup_safety_certifier_v4 PRIVATE include)

    ament_add_gtest(test_backup_control_interpolator_v4
        test/test_backup_control_interpolator_v4.cpp
    )
    target_link_libraries(test_backup_control_interpolator_v4
        backup_control_interpolator_v4
    )
    target_include_directories(
        test_backup_control_interpolator_v4 PRIVATE include)

    ament_add_gtest(test_formation_discrimination
        test/test_formation_discrimination.cpp
    )
    target_link_libraries(test_formation_discrimination
        formation_discrimination
    )
    target_include_directories(
        test_formation_discrimination PRIVATE include)

    ament_add_gtest(test_backup_threat_intent_adapter_v4
        test/test_backup_threat_intent_adapter_v4.cpp
    )
    target_link_libraries(test_backup_threat_intent_adapter_v4
        backup_threat_intent_adapter_v4
    )
    target_include_directories(
        test_backup_threat_intent_adapter_v4 PRIVATE include)

    ament_add_gtest(test_safe_control_candidate_adapter
        test/test_safe_control_candidate_adapter.cpp
    )
    target_link_libraries(test_safe_control_candidate_adapter
        safe_control_candidate_adapter
    )
    target_include_directories(
        test_safe_control_candidate_adapter PRIVATE include)
endif()

ament_package()
