#include <ec-sim/drive.hpp>

#include <algorithm>
#include <iterator>
#include <utility>

namespace ec::sim {

Drive::Drive(Way way, Seconds length, Time begin)
    : way_(std::move(way)), length_(length), begin_(begin) {
}

Seconds Drive::covered(Time now) const {
    const Time full_speed_until = brake_ ? std::min(now, *brake_) : now;
    Seconds way = std::max(Seconds(full_speed_until - begin_), Seconds(0));
    if (brake_ && now > *brake_ && *brake_ > begin_ && ramp_ > Seconds(0)) {
        const double part = std::min((now - *brake_) / ramp_, 1.0);
        way += (part - part * part / 2) * ramp_;
    }
    return std::min(before_ + way, length_);
}

Joints Drive::joints(Time now) const {
    return way_(covered(now));
}

bool Drive::moving(Time now) const {
    const bool stands = brake_ && (*brake_ <= begin_ || now >= *brake_ + ramp_);
    return now >= begin_ && covered(now) < length_ && !stands;
}

void Drive::brake(Time now, const Braking& how) {
    if (!brake_) {
        brake_ = now > begin_ ? now + how.lag : now;
        ramp_ = how.ramp;
    }
}

void Drive::go_on(Time now) {
    before_ = covered(now);
    begin_ = now;
    brake_.reset();
}

Drive joint_move(const Joints& from, const Joints& to, double share, const Limits& limits,
                 Time begin) {
    // On from + (3u^2 - 2u^3) way, u = t / length, the highest speed is 1.5 way / length and the
    // highest acceleration 6 way / length^2.
    const Joints way = to - from;
    const auto distance = way.array().abs();
    const Seconds length(
        std::max((1.5 * distance / (share * limits.speed.array())).maxCoeff(),
                 (6 * distance / (share * limits.acceleration.array())).sqrt().maxCoeff()));
    return {[=](Seconds after) -> Joints {
                const double u = length > Seconds(0) ? after / length : 1;
                return from + (3 - 2 * u) * u * u * way;
            },
            length, begin};
}

Drive along(std::vector<JointPoint> points, double rate, Time begin) {
    const Seconds length = points.back().time / rate;
    return {[points = std::move(points), rate](Seconds after) -> Joints {
                const Seconds when = after * rate;
                const auto next = std::ranges::upper_bound(points, when, {}, &JointPoint::time);
                if (next == points.end()) {
                    return points.back().joints;
                }
                const JointPoint& last = *std::prev(next);
                return last.joints +
                       (when - last.time) / (next->time - last.time) * (next->joints - last.joints);
            },
            length, begin};
}

}  // namespace ec::sim
