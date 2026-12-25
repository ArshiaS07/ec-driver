#include <ec-protocol/calls.hpp>
#include <ec-protocol/motion.hpp>

namespace ec {
namespace {

std::vector<Command> commands_for(const JointMove& move) {
    return {calls::move_joints(move.to, move.speed)};
}

std::vector<Command> commands_for(const Trajectory& trajectory) {
    const auto points = trajectory.points();
    std::vector<Command> all;
    all.reserve(points.size() + 4);
    all.push_back(calls::start_upload(points.size(), trajectory.start()));
    for (const JointPoint& point : points) {
        all.push_back(calls::add_point(point));
    }
    all.push_back(calls::end_upload());
    all.push_back(calls::check_upload());
    all.push_back(calls::start_trajectory(points.size()));
    return all;
}

}  // namespace

std::vector<Command> commands(const Motion& motion) {
    return std::visit([](const auto& kind) { return commands_for(kind); }, motion);
}

Command stop(const Motion& motion) {
    return std::holds_alternative<Trajectory>(motion) ? calls::stop_trajectory() : calls::stop();
}

}  // namespace ec
