#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>

namespace collision_avoidance::selection
{
// This companion report never authorizes activation. The ordinary decision
// remains authoritative for the maneuver, request token and active state.
struct ReturnReport
{
    std::uint64_t sequence{}, stamp_us{}, activation_us{}, request_us{};
    std::uint64_t ready_us{}, target_us{};
    std::array<std::uint64_t, 5> participants{};
    bool active{}, safe{}, completed{};
};

struct ReturnView
{
    bool valid{}, active{}, positive{};
    std::uint64_t activation_us{}, request_us{};
    bool veto{};
};

struct ReturnResult
{
    ReturnReport report{};
    bool release{};
};

// Worker-thread only. Requires a shared evaluation clock. A prospective vote
// is revocable, including in the target window. An incomplete round expires.
class ReturnBarrier
{
    using Time = std::uint64_t;
    using Group = std::array<Time, 5>;
    std::array<ReturnReport, 5> peers_{};
    Time serial_{}, last_{}, since_{}, episode_{}, revision_{}, target_{}, done_{};
    Group group_{};
    void withdraw() noexcept {
        since_ = target_ = done_ = 0;
        group_.fill(0);
    }

public:
    void reset() noexcept {
        withdraw();
        episode_ = revision_ = last_ = 0;
        peers_.fill({});
    }
    bool needsRecheck(Time now, Time period) const noexcept {
        return target_ && !done_ && last_ >= target_ && now > last_
            && now-target_ < period;
    }
    bool receive(unsigned id, const ReturnReport &v) noexcept {
        if (id >= peers_.size() || !v.stamp_us || v.sequence <= peers_[id].sequence ||
            v.stamp_us < peers_[id].stamp_us || v.ready_us > v.stamp_us ||
            v.activation_us > v.stamp_us || v.request_us > v.stamp_us ||
            (v.request_us && (!v.activation_us || v.request_us < v.activation_us)) ||
            (v.active && !v.activation_us) ||
            (v.completed && (v.active || !v.target_us || v.stamp_us < v.target_us)) ||
            (v.target_us && !v.active && !v.completed) ||
            (v.ready_us && (!v.safe || (!v.active && !v.completed))) ||
            (v.target_us && (!v.safe || !v.ready_us || v.participants[id] != v.ready_us)) ||
            (v.safe && v.active && (!v.ready_us || v.ready_us < v.activation_us))) {
            return false;
        }
        peers_[id] = v;
        return true;
    }

    ReturnResult update(Time now, unsigned id, unsigned n, Time period, Time cadence,
        Time dwell, Time activation, Time request, Time revision, bool active,
        bool local_ok, bool new_risk, const std::array<ReturnView, 5> &views) noexcept
    {
        ReturnResult result;
        auto &v = result.report;
        v.sequence = ++serial_;
        v.stamp_us = now;
        v.active = active;
        v.activation_us = activation;
        v.request_us = request;
        if (n < 2 || n > 5 || id >= n || !period || period > cadence / 2 ||
            cadence > std::numeric_limits<Time>::max()/2 || !now ||
            now > std::numeric_limits<Time>::max()-cadence || now < last_) {
            withdraw();
            return result;
        }
        if (now-last_ > 2*period || activation != episode_ ||
            (active && revision != revision_)) withdraw();
        last_ = now;
        episode_ = activation;
        revision_ = revision;
        if (!local_ok || new_risk || (active && (!activation || !revision))) {
            withdraw();
            return result;
        }
        if (!active) {
            v.safe = true;
            // A released peer may still need to prove its vote to the last
            // member for the rest of this single control interval.
            if (done_ && now >= done_ && now-done_ < period) {
                v.completed = true;
                v.ready_us = group_[id];
                v.target_us = done_;
                v.participants = group_;
            } else withdraw();
            return result;
        }
        if (!since_) since_ = now;
        if (now-since_ < dwell) return result;
        v.ready_us = since_ + dwell;
        v.safe = true;
        Group group{};
        group[id] = v.ready_us;
        bool complete = true;
        for (unsigned j=0; j<n; ++j) {
            if (j==id) continue;
            const auto &p = peers_[j];
            const auto &u = views[j];
            if (!u.valid || !u.positive || u.veto || !p.safe || p.stamp_us > now ||
                now-p.stamp_us > 2*period || p.stamp_us <= activation ||
                u.activation_us != p.activation_us || u.request_us != p.request_us ||
                u.active != p.active) {
                complete = false;
                break;
            }
            if (p.active || (p.completed && target_ && target_ == p.target_us)) {
                group[j] = p.ready_us;
            }
        }
        // A peer may have completed and published a positive vote for this
        // very round ahead of our state timestamp, or the two ROS topics
        // may arrive separately. Keep only the local plan, never authority
        // to release. Retry with a fresh, coherent snapshot inside the same
        // window. A veto, a new round or an expired report cancels it.
        if (!complete && target_ && now >= target_ && now-target_ < period) {
            bool pending = true;
            for (unsigned j=0; j<n; ++j) {
                if (j==id) continue;
                const auto &p = peers_[j];
                const auto &u = views[j];
                if (!u.valid || u.veto || !p.safe || p.stamp_us <= activation ||
                    (p.stamp_us > now ? p.stamp_us-now >= period : now-p.stamp_us > 2*period) ||
                    p.activation_us != u.activation_us || p.request_us != u.request_us ||
                    (group_[j] ? (p.target_us != target_ || p.participants != group_)
                               : (p.active || u.active))) {
                    pending = false;
                    break;
                }
            }
            if (pending) {
                // Echo the already advertised plan. A temporary mismatch
                // between two positive reports is not a withdrawal. This
                // aircraft still cannot release on that observation.
                v.target_us = target_;
                v.participants = group_;
                return result;
            }
        }
        if (!complete || group != group_ ||
            (target_ && now >= target_ && now-target_ >= period)) {
            target_ = 0;
            group_.fill(0);
        }
        if (!complete) return result;
        if (!target_) {
            // Always propose a future boundary. No retroactive approval.
            target_ = now-now%cadence+cadence;
            group_ = group;
        }
        v.target_us = target_;
        v.participants = group_;
        if (now < target_) return result;
        for (unsigned j=0; j<n; ++j) {
            if (j == id || !group_[j]) continue;
            const auto &p = peers_[j];
            if (p.target_us != target_ || p.participants != group_) return result;
        }
        v.active = false;
        v.completed = true;
        done_ = target_;
        result.release = true;
        return result;
    }
};
}  // namespace collision_avoidance::selection
