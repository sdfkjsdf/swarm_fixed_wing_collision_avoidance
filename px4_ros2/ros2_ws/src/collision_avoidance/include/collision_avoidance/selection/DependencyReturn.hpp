#pragma once

#include <array>
#include <cstdint>
#include <limits>

namespace collision_avoidance::selection
{
// Each bit is a peer, never a global authorization to change modes.
struct DependencyReport
{
    std::uint64_t sequence{}, stamp_us{}, activation_us{}, request_us{}, revision{};
    std::uint64_t nominal_published_us{};
    std::array<std::uint64_t,5> seen_activation_us{}, seen_revision{};
    std::uint32_t allow_peer_first{}, must_wait{}, blocked{}, unconfirmed{}, faults{};
    bool active{}, ready{}, released{};
};

struct DependencyPeer
{
    bool valid{}, active{};
    std::uint64_t activation_us{}, request_us{}, revision{};
};

class DependencyReturn
{
    using Time = std::uint64_t;
    std::array<DependencyReport,5> peers_{};
    Time serial_{}, since_{}, last_{}, episode_{}, revision_{}, ended_{};

public:
    enum Fault : std::uint32_t {
        InvalidExecution=1, Risk=2, InvalidNominal=4, AfterRelease=8,
        InvalidClock=16, InvalidPair=32, InvalidCommand=64
    };

    // NN must be safe even if both change in the same control interval.
    // NA and AN are directional. The other aircraft's inability to leave
    // first must not prevent it from permitting our departure.
    static void pair(DependencyReport &r, unsigned j, bool nn, bool na, bool an) noexcept {
        if (j>=5) { r.faults |= InvalidPair; return; }
        const auto bit = 1U << j;
        if (!nn || (!na && !an)) r.blocked |= bit;
        else if (!na) r.must_wait |= bit;
        if (nn && an) r.allow_peer_first |= bit;
    }
    void reset() noexcept {
        peers_.fill({});
        since_=last_=episode_=revision_=ended_=0;
    }
    bool receive(unsigned j, const DependencyReport &p) noexcept {
        if (j>=peers_.size() || !p.stamp_us || p.sequence<=peers_[j].sequence ||
            p.stamp_us<peers_[j].stamp_us || p.activation_us>p.stamp_us ||
            p.request_us>p.stamp_us || (p.request_us && (!p.activation_us || p.request_us<p.activation_us)) ||
            (p.active && (!p.activation_us || !p.revision || p.nominal_published_us || p.released)) ||
            (p.allow_peer_first && (!p.active || p.faults || (p.allow_peer_first & (1U<<j)))) ||
            p.nominal_published_us>p.stamp_us || (p.released && p.nominal_published_us)) return false;
        peers_[j]=p;
        return true;
    }

    void update(DependencyReport &r, unsigned id, unsigned count, Time period, Time dwell,
                Time published_nominal, const std::array<DependencyPeer,5> &views) noexcept {
        const auto now=r.stamp_us;
        r.sequence=++serial_;
        r.ready=r.released=false;
        r.unconfirmed=0;
        r.nominal_published_us=0;
        if (!now || now<last_ || !period || period>std::numeric_limits<Time>::max()/2 ||
            !dwell || count<2 || count>5 || id>=count) {
            r.faults |= InvalidClock;
            r.allow_peer_first=0;
            since_=0;
            return;
        }
        if (now-last_>2*period || r.activation_us!=episode_ || r.revision!=revision_)
            since_=0;
        last_=now;
        episode_=r.activation_us;
        revision_=r.revision;
        if (!r.active) {
            since_=0;
            r.allow_peer_first=0;
            if (!r.faults && published_nominal>ended_ && published_nominal>r.activation_us &&
                published_nominal<=now && now-published_nominal<=2*period)
                r.nominal_published_us=published_nominal;
            return;
        }
        if (!r.revision || !r.activation_us || r.activation_us>now) r.faults |= InvalidCommand;
        for (unsigned j=0; j<count; ++j) {
            if (j==id) continue;
            const auto bit=1U<<j;
            const auto &u=views[j];
            const auto &p=peers_[j];
            r.seen_activation_us[j]=u.activation_us;
            r.seen_revision[j]=u.revision;
            if (!u.valid || (u.active && (!u.activation_us || !u.revision))) {
                r.faults |= InvalidPair;
                continue;
            }
            // A local proof is not enough. The other side must have checked
            // this exact pair of commands, or published its nominal command.
            if (!p.stamp_us || p.stamp_us<=r.activation_us || p.stamp_us>now ||
                now-p.stamp_us>2*period || p.faults || p.active!=u.active ||
                p.activation_us!=u.activation_us || p.request_us!=u.request_us ||
                (u.active ? (p.revision!=u.revision || !(p.allow_peer_first & (1U<<id)) ||
                    p.seen_activation_us[id]!=r.activation_us || p.seen_revision[id]!=r.revision)
                  : (!p.nominal_published_us || p.nominal_published_us<=u.activation_us ||
                     now-p.nominal_published_us>2*period)))
                r.unconfirmed |= bit;
        }
        if (r.faults) r.allow_peer_first=0;
        if (r.faults || r.blocked || r.must_wait) { since_=0; return; }
        if (!since_) since_=now;
        if (now-since_<dwell) return;
        r.ready=true;
        if (r.unconfirmed) return;
        r.released=true;
        r.active=false;
        r.allow_peer_first=0;
        ended_=now;
        since_=0;
    }
};
} // namespace collision_avoidance::selection
