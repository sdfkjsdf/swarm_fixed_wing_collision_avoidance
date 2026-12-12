#include "ManeuverSelectionWorkerInternal.hpp"

namespace collision_avoidance::selection
{
using namespace paired_recovery;

void ManeuverSelectionWorker::updatePairedRecovery(std::uint64_t now, std::uint32_t needed,
    const NominalIntentSet &nominal, bool eligible, bool ordinary_return, PairedSlot &slot, ManeuverSelectionWorkerOutput &output)
{
    const auto period = m_params.trajectory_refresh_period_us;
    const auto self = m_params.vehicle_id;
    const auto &status = m_activation_controller.status();
    // A delivered reservation survives loss of later packets. A fresh episode
    // can never inherit it. All workers execute on the common 50 ms grid.
    if (m_pair_grant.stamp && (now >= m_pair_grant.start + period
            || m_pair_grant.episode != status.activation_timestamp_us)) m_pair_grant = {};
    if (m_pair_offer.stamp && now >= m_pair_offer.start + period) m_pair_offer = {};
    slot.responder = m_pair_grant.stamp != 0;
    if (m_pair_offer.stamp && now == m_pair_offer.start) output.paired_result="slot_ineligible";
    if (!eligible || !nominal.valid || !now || now > UINT64_MAX - 4*period) return;
    const auto *actual = m_execution_commands[self].at(now, period);
    if (!actual) return;
    const auto &own = nominal.candidates[self][0];
    const auto local = choices(actual->input, own.candidate_input, period,
                              m_params.predictor_params, m_params.gravity_mps2);
    const auto ready = [&](int j) {
        const auto &cache = m_remote_decision_caches[j];
        return cache.valid && cache.decision.coordination_qualified && cache.decision.command_execution_requested
            && nominal.active_peer_intents[j] && CpaGuardReturn::fresh(now,cache.decision.recovery_timestamp_us,2*period);
    };
    const auto path = [&](int id, const Input &input, Intent &out) {
        return oneStep(now,period,nominal.candidates[id][0],input,m_predictor,m_uncertainty,m_sender,m_receiver,out);
    };
    const auto ad = [&](const Intent &a, const Intent &b) {
        CombinationEvaluation pair;
        return m_pair_evaluator.evaluatePair(now,a,b,pair) && std::isfinite(pair.ad_m)
            ? pair.ad_m : -std::numeric_limits<double>::infinity();
    };
    // An independently available handoff takes priority over creating a new reservation.
    if (!ordinary_return && !slot.responder) for (int j=0; j<m_params.total_agent_count; ++j) {
        if (j == self || !ready(j)) continue;
        const auto &r = m_pair_received[j];
        if (!r.stamp || r.grant() || r.stamp > now || now >= r.start
            || r.peer_episode != status.activation_timestamp_us
            || r.episode != m_remote_decision_caches[j].decision.activation_timestamp_us) continue;
        // Competing offers for the same two aircraft have a deterministic owner.
        if (m_pair_offer.stamp && m_pair_offer.episode == status.activation_timestamp_us
            && (m_pair_offer.peer != j || self < j)) continue;
        std::array<Intent,3> mine, theirs;
        bool reconstructed = true;
        for (unsigned k=0; k<3; ++k)
            reconstructed = reconstructed && path(self,local[k],mine[k]) && path(j,r.controls[k],theirs[k]);
        if (!reconstructed) continue;
        const auto best = select([&](int i,int k){return ad(theirs[i],mine[k]);},m_params.release_margin_m);
        if (best.own < 0) continue;
        m_pair_offer = r;
        m_pair_grant = {now,status.activation_timestamp_us,r.episode,r.request,r.start,j,
                        best.own,best.peer,local,status.latched_input};
        output.paired_report = m_pair_grant;
        slot.responder = true;
        break;
    }

    if (!slot.responder && (!m_pair_offer.stamp || m_pair_offer.episode != status.activation_timestamp_us)) {
        m_pair_offer = {};
        if (!needed || (needed & (needed - 1))) return;
        for (int j=0; j<m_params.total_agent_count; ++j) if ((needed & (1U<<j)) && ready(j)) {
            m_pair_offer = {now,status.activation_timestamp_us,m_remote_decision_caches[j].decision.activation_timestamp_us,
                now,now+3*period,j,-1,-1,local,status.latched_input};
            output.paired_report = m_pair_offer;
            break;
        }
    }
    if (!m_pair_offer.stamp || now != m_pair_offer.start) return;
    const int peer = slot.responder ? m_pair_grant.peer : m_pair_offer.peer;
    if (!slot.responder && (ordinary_return || !(needed & (1U << peer)))) {
        output.paired_result="conflict_cleared";
        return;
    }
    if (!ready(peer)) return;
    const auto &grant = slot.responder ? m_pair_grant : m_pair_received[peer];
    output.paired_result="grant_missing";
    if (grant.stamp > now || !matches(m_pair_offer,grant)) return;
    const auto &remote = slot.responder ? m_pair_offer : grant;
    if (remote.episode != m_remote_decision_caches[peer].decision.activation_timestamp_us) return;
    const auto &command = slot.responder ? grant.controls[grant.responder_choice]
                                         : m_pair_offer.controls[grant.requester_choice];
    const auto &peer_command = slot.responder ? m_pair_offer.controls[grant.requester_choice]
                                              : grant.controls[grant.responder_choice];
    // An old proposal cannot step beyond this frame's reachable roll or
    // command progress in the wrong direction after the nominal target changes.
    const auto lat = command.a_lat_cmd;
    const auto &nom = own.candidate_input;
    output.paired_result="command_changed";
    if (!RecoveryGuidance::canReachNominal(actual->input.a_lat_cmd,lat,period,m_params.predictor_params,m_params.gravity_mps2)
        || lat < std::min(actual->input.a_lat_cmd,nom.a_lat_cmd)-1.e-5
        || lat > std::max(actual->input.a_lat_cmd,nom.a_lat_cmd)+1.e-5) return;
    if (!sameInput(command,nom)) {
        auto longitudinal = actual->input;
        longitudinal.a_lat_cmd = lat;
        if (!sameInput(longitudinal,command)) return;
    }
    output.paired_result="path_invalid";
    Intent mine;
    if (!path(self,command,mine) || !path(peer,peer_command,slot.motion)
        || !path(peer,remote.fallback,slot.fallback)) return;
    // The grant can be preempted by the emergency latch. Also cover a latch
    // that persists through the horizon if communications do not recover.
    estimation::TrajectoryIntentPacket packet;
    Intent emergency;
    const auto &origin=nominal.candidates[peer][0].cone.front();
    const auto &peer_decision = m_remote_decision_caches[peer].decision;
    if (!m_sender.buildForCandidateInput(now,peer_decision.ownship_candidate_id,remote.fallback,origin.mean,
            origin.state_covariance,packet,m_selection_epoch) || !m_receiver.receive(packet,emergency)
        || packet.candidate_input_revision != peer_decision.selected_candidate_input_revisions[peer]) return;
    double minimum=std::min({ad(mine,slot.motion),ad(mine,slot.fallback),ad(mine,emergency),
                             ad(mine,*nominal.active_peer_intents[peer])});
    // The requester is free to use nominal control if it never receives the grant.
    if (slot.responder) minimum=std::min(minimum,ad(mine,nominal.candidates[peer][0]));
    for (int j=0; j<m_params.total_agent_count; ++j) if (j!=self && j!=peer) {
        minimum=std::min(minimum,ad(mine,nominal.candidates[j][0]));
        if (nominal.active_peer_intents[j]) minimum=std::min(minimum,ad(mine,*nominal.active_peer_intents[j]));
    }
    output.paired_result="slot_margin";
    if (!(minimum > 0. && minimum >= m_params.release_margin_m)) return;
    slot.own=command;
    slot.peer=peer;
    slot.usable=true;
    output.paired_result="slot_certified";
}
}
