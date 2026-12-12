#include <collision_avoidance/modes/VtolGuidanceExecutor.hpp>
#include <chrono>


VtolGuidanceExecutor::VtolGuidanceExecutor(VtolPreflightMode & preflight,
                                           FormationMode & formation)
: ModeExecutorBase(
      px4_ros2::ModeExecutorBase::Settings{}.activate(
          px4_ros2::ModeExecutorBase::Settings::Activation::ActivateImmediately),
      preflight)
, _node(preflight.node())
, _preflight(preflight)
, _formation(formation)
{
    /* ActivateImmediately: 등록 직후 자동 활성화 */
}

void VtolGuidanceExecutor::onActivate()
{
    _preflight.setTakeoffComplete(false);
    RCLCPP_INFO(_node.get_logger(), "[Executor] onActivate()");
    runState(State::WaitReadyToArm, px4_ros2::Result::Success);
}

void VtolGuidanceExecutor::onDeactivate(DeactivateReason reason)
{
    _arm_status_timer.reset();
    _preflight.setTakeoffComplete(false);
    RCLCPP_WARN(_node.get_logger(),
        "[Executor] onDeactivate() reason=%d", static_cast<int>(reason));
}

void VtolGuidanceExecutor::waitForArmedAfterTimeout()
{
    // A command ACK may be lost even though PX4 armed. Allow queued status
    // callbacks to run, and continue only on PX4's confirmed armed state.
    using namespace std::chrono_literals;
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    _arm_status_timer = _node.create_wall_timer(100ms, [this, deadline]() {
        if (isInCharge() && isArmed()) {
            _arm_status_timer.reset();
            RCLCPP_INFO(_node.get_logger(), "[Executor] PX4 confirmed armed after ACK timeout");
            runState(State::TakingOff, px4_ros2::Result::Success);
        } else if (std::chrono::steady_clock::now() >= deadline) {
            _arm_status_timer.reset();
            RCLCPP_ERROR(_node.get_logger(), "[Executor] Arm status unconfirmed; stopping takeoff sequence");
        }
    });
}

void VtolGuidanceExecutor::runState(State state, px4_ros2::Result previous_result)
{
    if (previous_result != px4_ros2::Result::Success) {
        RCLCPP_ERROR(_node.get_logger(),
            "Previous step failed before state %d: %s",
            static_cast<int>(state), resultToString(previous_result));
        return;
    }

    switch (state) {

        case State::Reset:
            break;

        case State::WaitReadyToArm:
            RCLCPP_INFO(_node.get_logger(), "[1/7] Waiting for vehicle to be ready to arm");
            waitReadyToArm([this](px4_ros2::Result r) {
                runState(State::Arming, r);
            });
            break;

        case State::Arming:
            RCLCPP_INFO(_node.get_logger(), "[2/7] Sending arm command");
            arm([this](px4_ros2::Result r) {
                if (r == px4_ros2::Result::Timeout) {
                    waitForArmedAfterTimeout();
                } else {
                    runState(State::TakingOff, r);
                }
            });
            break;

        case State::TakingOff:
            RCLCPP_INFO(_node.get_logger(), "[3/7] Starting takeoff");
            takeoff([this](px4_ros2::Result r) {
                runState(State::Preflight, r);
            });
            break;

        case State::Preflight:
            RCLCPP_INFO(_node.get_logger(), "[4/7] Preflight (transition and stabilization)");
            _preflight.setTakeoffComplete(true);
            scheduleMode(_preflight.id(), [this](px4_ros2::Result r) {
                _preflight.setTakeoffComplete(false);
                if (r != px4_ros2::Result::Success) {
                    runState(State::Formation, r);
                    return;
                }
                /* Preflight 가 끝나면 캡처한 cruise altitude 를 Formation 에 인계 */
                _formation.setInitialCruiseState(
                    _preflight.getCruiseAltitudeAmsl(),
                    _preflight.getDesiredCourse(),
                    _preflight.getDesiredGroundSpeed());
                RCLCPP_INFO(_node.get_logger(),
                    "[Executor] Handing control from Preflight to Formation (alt=%.1f m)",
                    _preflight.getCruiseAltitudeAmsl());
                runState(State::Formation, r);
            });
            break;

        case State::Formation:
            RCLCPP_INFO(_node.get_logger(), "[5/7] Starting formation guidance");
            scheduleMode(_formation.id(), [this](px4_ros2::Result r) {
                runState(State::Returning, r);
            });
            break;

        case State::Returning:
            RCLCPP_INFO(_node.get_logger(), "[6/7] RTL");
            rtl([this](px4_ros2::Result r) {
                runState(State::WaitDisarm, r);
            });
            break;

        case State::WaitDisarm:
            RCLCPP_INFO(_node.get_logger(), "[7/7] Waiting for disarm");
            waitUntilDisarmed([this](px4_ros2::Result r) {
                RCLCPP_INFO(_node.get_logger(),
                    "Mission finished (%s)", resultToString(r));
            });
            break;
    }
}
