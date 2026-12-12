#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>

namespace collision_avoidance::selection
{
// A grant reserves the sender's continued override until hold_until_us.
// It neither freezes its control input nor authorizes an emergency maneuver.
struct ReturnPermissionReport
{
    std::uint64_t stamp_us{}, episode_us{}, request_us{};
    std::uint32_t requested_peers{};
    int grantee{-1};
    std::uint64_t granted_request_us{}, hold_until_us{};
};

class ReturnPermission
{
public:
    using Time = std::uint64_t;
    using Episodes = std::array<Time, 5>;

    void receive(unsigned sender, const ReturnPermissionReport &report)
    {
        if (sender >= peers_.size() || report.stamp_us <= peers_[sender].stamp_us
            || report.episode_us > report.stamp_us || report.request_us > report.stamp_us
            || (report.requested_peers && (!report.episode_us || report.request_us < report.episode_us))) {
            return;
        }
        peers_[sender] = report;
    }

    ReturnPermissionReport update(Time now, Time episode, unsigned id, Time period,
                                  std::uint32_t requested_peers, const Episodes &active)
    {
        ReturnPermissionReport out{};
        if (!now || id >= peers_.size() || !period
            || period > (std::numeric_limits<Time>::max() - now) / hold_periods) {
            return out;
        }
        if (!episode || !requested_peers) {
            request_ = 0;
        } else if (!request_ || episode != episode_) {
            request_ = now;
        }
        episode_ = episode;
        out.stamp_us = now;
        out.episode_us = episode;
        out.request_us = request_;
        out.requested_peers = episode ? requested_peers : 0;

        // An already delivered promise holds through packet loss or cancellation.
        if (!holding(now)) grantee_ = -1;
        for (unsigned j = 0; episode && j < peers_.size(); ++j) {
            const auto &peer = peers_[j];
            if (j == id || !active[j] || peer.episode_us != active[j] || !fresh(peer, now, period)
                || !(peer.requested_peers & (1U << id)) || !peer.request_us) {
                continue;
            }
            // Both ends give priority to the lower ID when they have competing requests.
            if (requested_peers && id < j) continue;
            if (grantee_ >= 0 && (grantee_ != static_cast<int>(j)
                || granted_request_ != peer.request_us)) {
                continue;
            }
            grantee_ = static_cast<int>(j);
            granted_request_ = peer.request_us;
            hold_until_ = now + hold_periods * period;
            break;
        }
        if (holding(now)) {
            out.grantee = grantee_;
            out.granted_request_us = granted_request_;
            out.hold_until_us = hold_until_;
        }
        return out;
    }

    bool holding(Time now) const { return grantee_ >= 0 && now <= hold_until_; }

    bool granted(unsigned id, unsigned peer, Time now, Time period, Time own_episode, Time peer_episode,
                 Time minimum_hold_us = 0) const
    {
        if (peer >= peers_.size() || !request_ || episode_ != own_episode || !peer_episode) return false;
        const auto &r = peers_[peer];
        return fresh(r, now, period) && r.episode_us == peer_episode && r.grantee == static_cast<int>(id)
            && r.granted_request_us == request_ && r.stamp_us >= request_
            && r.hold_until_us >= now && r.hold_until_us - now >= std::max(reserve_periods * period, minimum_hold_us)
            && r.hold_until_us - r.stamp_us <= hold_periods * period;
    }

private:
    static constexpr Time hold_periods = 4;
    static constexpr Time reserve_periods = 2;

    static bool fresh(const ReturnPermissionReport &r, Time now, Time period)
    {
        return r.stamp_us && r.stamp_us <= now && now - r.stamp_us <= reserve_periods * period;
    }

    std::array<ReturnPermissionReport, 5> peers_{};
    Time episode_{}, request_{}, granted_request_{}, hold_until_{};
    int grantee_{-1};
};

// Keep the active-command test in both paths. A failed nominal alternative
// may be waived only for this peer and only while its promise is usable.
struct ReturnMargins
{
    double minimum{std::numeric_limits<double>::infinity()};
    std::array<double, 5> conditional;
    std::uint32_t needs{};

    ReturnMargins() { conditional.fill(std::numeric_limits<double>::infinity()); }

    void pair(unsigned peer, double nominal, double operating, bool can_request, double margin)
    {
        minimum = std::min(minimum, operating);
        if (can_request && (nominal <= 0.0 || nominal < margin) && operating > 0.0 && operating >= margin) {
            needs |= 1U << peer;
            conditional[peer] = std::min(conditional[peer], nominal);
        } else {
            minimum = std::min(minimum, nominal);
        }
    }
};
} // namespace collision_avoidance::selection
