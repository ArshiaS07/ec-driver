#include "running.hpp"

#include <ec-arm/arm_file.hpp>
#include <ec-arm/frames_file.hpp>
#include <ec-protocol/state_decoder.hpp>
#include <pl_record.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <csignal>
#include <format>
#include <fstream>
#include <numbers>
#include <ranges>
#include <string>
#include <vector>

using namespace ec;
using namespace ec::apps;
using Eigen::AngleAxisd, Eigen::Translation3d, Eigen::Vector3d;
using testing::HasSubstr;
using testing::IsEmpty;

namespace {

/// The path goes this far down and comes back.
constexpr double kDown = 20 * kMillimetre;

struct EcPlay : ArmTest {
    EcPlay() { std::ofstream(arm) << to_text(ec66()); }

    /// From above where the arm is, in so many seconds.
    void write_path(double seconds, const Frames& frames = {}) {
        std::ofstream file(path);
        constexpr int kPoints = 100;
        for (int i = 0; i <= kPoints; ++i) {
            const double part = static_cast<double>(i) / kPoints;
            const double down = kDown * (1 - std::cos(2 * std::numbers::pi * part)) / 2;
            const Eigen::Isometry3d pose =
                frames.work.inverse() * Translation3d(0, 0, -down) * start * frames.tool;
            const Vector3d place = pose.translation();
            const Eigen::Quaterniond q(pose.linear());
            file << std::format("{} {} {} {} {} {} {} {}\n", part * seconds, place.x(), place.y(),
                                place.z(), q.x(), q.y(), q.z(), q.w());
        }
    }

    Running play(const Texts& more = {}) {
        Texts all{address, path, "--arm", arm, "--yes"};
        all.append_range(more);
        return Running("ec-play", all, folder);
    }

    /// Of the flange, at the start and at the end of the path.
    const Eigen::Isometry3d start =
        Translation3d(0, 0, 10 * kMillimetre) * forward(ec66().geometry, kHome);
    std::string path = folder / "path.txt", arm = folder / "arm.yaml";
};

TEST_F(EcPlay, FollowsAPathWhileItIsRecorded) {
    write_path(2);
    Running recorder("ec-record", {address, folder / "arm.bsr"}, folder);
    ASSERT_TRUE(recorder.says("kB/s"));

    Running program = play();
    ASSERT_EQ(program.exit_code(), 0) << program.errors();
    recorder.send_signal(SIGINT);
    ASSERT_EQ(recorder.exit_code(), 0) << recorder.errors();

    std::vector<State> states;
    auto recording = pl::record::Reader::open(folder / "arm.bsr");
    ASSERT_TRUE(recording.has_value()) << recording.error();
    for (StateDecoder decoder; const auto chunk = recording->next();) {
        states.append_range(decoder.decode(chunk->bytes));
    }
    // The last stretch in which it moves is the path
    const auto moves = [](const State& state) { return state.activity == Activity::moving; };
    const auto end = std::ranges::find_last_if(states, moves).begin();
    const auto rest = std::ranges::find_last_if(states.begin(), end, std::not_fn(moves)).begin();
    const std::vector<State> on_the_path(rest + 1, end + 1);

    EXPECT_NEAR(
        std::chrono::duration<double>(on_the_path.back().time - on_the_path.front().time).count(),
        2, 0.05);
    const auto height = [](const State& state) { return state.flange.translation().z(); };
    const double above = start.translation().z();
    const auto [lowest, highest] = std::ranges::minmax(on_the_path | std::views::transform(height));
    EXPECT_NEAR(highest, above, 1e-5);
    EXPECT_NEAR(lowest, above - kDown, 1e-5);
    EXPECT_NEAR(height(states.back()), above, 1e-6);
    EXPECT_FALSE(state().servos_on);
}

TEST_F(EcPlay, MovesAToolInTheWorkFrame) {
    const Frames frames{.tool =
                            Translation3d(0.01, 0.02, 0.12) * AngleAxisd(0.5, Vector3d::UnitY()),
                        .work = Translation3d(-0.4, -0.1, 0.03) * AngleAxisd(2, Vector3d::UnitZ())};
    std::ofstream(folder / "frames.yaml") << to_text(frames);
    write_path(1, frames);
    Running program = play({"--frames", folder / "frames.yaml"});
    ASSERT_EQ(program.exit_code(), 0) << program.errors();
    EXPECT_TRUE(state().flange.isApprox(start, 1e-5)) << state().flange.matrix();
}

TEST_F(EcPlay, KnowsHowLongThePathTakesWhenThePendantSlowsItDown) {
    simulator.with([](sim::Controller& it, sim::Time) { it.set_speed(0.5); });
    write_path(1);
    Running program = play();
    ASSERT_EQ(program.exit_code(), 0) << program.errors();
    EXPECT_THAT(program.output(), HasSubstr("on the path, which takes 2.0 s"));
}

TEST_F(EcPlay, WantsTheFileOfThisArm) {
    write_path(2);
    Arm another = ec66();
    another.geometry.a2 += 1 * kMillimetre;
    std::ofstream(arm) << to_text(another);

    Running program = play();
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), HasSubstr("arm.yaml is not of this arm"));
    EXPECT_THAT(changes(), IsEmpty());
}

TEST_F(EcPlay, SendsNothingOfAPathThatIsTooFast) {
    write_path(0.1);
    Running program = play();
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), HasSubstr("the arm cannot follow the path"));
    EXPECT_THAT(changes(), IsEmpty());
}

}  // namespace
