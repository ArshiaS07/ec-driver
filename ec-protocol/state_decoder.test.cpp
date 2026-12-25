#include <ec-protocol/state_decoder.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <ranges>
#include <span>
#include <string>
#include <vector>

using namespace ec;
using namespace std::chrono_literals;
using Eigen::Vector3d;
using testing::ElementsAre;
using testing::IsEmpty;
using testing::SizeIs;
using Bytes = std::vector<std::byte>;

namespace {

Bytes read(const char* path) {
    std::ifstream file(path, std::ios::binary);
    const std::string content(std::istreambuf_iterator<char>(file), {});
    const auto bytes = std::as_bytes(std::span(content));
    return {bytes.begin(), bytes.end()};
}

// Three frames of a real arm: on a quick part of a path, during a pause in one with the flange
// tilted, and with the servos off.
const Bytes kFrames = read(TESTDATA "frames.bin");
const auto kQuick = std::span(kFrames).subspan(0, 1024);
const auto kTilted = std::span(kFrames).subspan(1024, 1024);
const auto kOff = std::span(kFrames).subspan(2048, 1024);

// The controller's times in them.
constexpr auto kQuickTime = 1796683299541ms;
constexpr auto kTiltedTime = 1796682780425ms;
constexpr auto kOffTime = 1796683063357ms;

State decoded(std::span<const std::byte> bytes) {
    const auto states = StateDecoder().decode(bytes);
    EXPECT_THAT(states, SizeIs(1));
    return states.at(0);
}

struct Change {
    std::size_t place;
    std::uint8_t value;
};

/// The last of the three frames with other bytes at some places.
State with(std::initializer_list<Change> changes) {
    Bytes bytes = kOff | std::ranges::to<std::vector>();
    for (const auto& [place, value] : changes) {
        bytes.at(place) = std::byte{value};
    }
    return decoded(bytes);
}

Bytes joined(std::initializer_list<std::span<const std::byte>> parts) {
    return parts | std::views::join | std::ranges::to<std::vector>();
}

std::vector<std::chrono::milliseconds> times(const std::vector<State>& states) {
    return states |
           std::views::transform([](const State& state) { return state.time.time_since_epoch(); }) |
           std::ranges::to<std::vector>();
}

TEST(StateDecoder, ReadsWhatTheArmSent) {
    const State state = decoded(kQuick);

    // As Python's struct module reads the same bytes.
    const Joints joints{168.57902892561984, -113.34116735537191, 105.41058168316832,
                        -79.32908950617283, 93.28703703703704,   -56.194830246913575};
    const Vector3d place(-341.78692539870707, -60.98059476871157, 442.0746482043907);
    const Joints speed{19.886, 6.973, 1.238, 6.559, 11.574, 21.991};
    EXPECT_EQ(state.time.time_since_epoch(), kQuickTime);
    EXPECT_TRUE(state.commanded.isApprox(kDegree * joints, 1e-15));
    EXPECT_TRUE(state.flange.translation().isApprox(1e-3 * place, 1e-15));
    EXPECT_TRUE(state.speed.isApprox(kDegree * speed, 1e-15));
    EXPECT_EQ(state.activity, Activity::moving);
    EXPECT_EQ(state.key, Key::remote);
    EXPECT_TRUE(state.servos_on);
    EXPECT_TRUE(state.synchronised);
}

TEST(StateDecoder, HasTheFlangeWhereTheJointsPutIt) {
    const Geometry arm{0.095431, 0.418604, 0.399137, 0.122387, 0.097806, 0.088343};
    const State state = decoded(kTilted);

    const Eigen::Isometry3d apart = forward(arm, state.commanded).inverse() * state.flange;

    EXPECT_LT(apart.translation().norm(), 1e-5);
    EXPECT_LT(Eigen::AngleAxisd(apart.linear()).angle(), 1e-5);
}

TEST(StateDecoder, TakesTheFlangeAndNotTheTool) {
    // This arm had no tool, so both poses are the same in the recording. Here only the flange's x
    // gets another sign.
    constexpr std::size_t kFlangeX = 366;  // Table 3.1

    EXPECT_DOUBLE_EQ(with({}).flange.translation().x(), -0.4730019747233695);
    EXPECT_DOUBLE_EQ(with({{kFlangeX, 0x40}}).flange.translation().x(), 0.4730019747233695);
}

TEST(StateDecoder, KnowsWhatTheArmIsDoing) {
    constexpr std::size_t kState = 240, kCollision = 365, kEmergencyStop = 462;  // Table 3.1
    EXPECT_EQ(with({{kState, 0}}).activity, Activity::still);
    EXPECT_EQ(with({{kState, 1}}).activity, Activity::paused);
    EXPECT_EQ(with({{kState, 2}}).activity, Activity::emergency_stop);
    EXPECT_EQ(with({{kState, 3}}).activity, Activity::moving);
    EXPECT_EQ(with({{kState, 4}}).activity, Activity::alarm);
    EXPECT_EQ(with({{kState, 4}, {kCollision, 1}}).activity, Activity::collision);
    EXPECT_EQ(with({{kState, 4}, {kEmergencyStop, 1}}).activity, Activity::emergency_stop);
    EXPECT_EQ(with({{kCollision, 1}, {kEmergencyStop, 1}}).activity, Activity::emergency_stop);
}

TEST(StateDecoder, KnowsTheKeyAndTheServos) {
    constexpr std::size_t kServos = 244, kSynchronised = 248, kKey = 284;  // Table 3.1
    EXPECT_EQ(with({{kKey, 0}}).key, Key::teach);
    EXPECT_EQ(with({{kKey, 1}}).key, Key::play);
    EXPECT_EQ(with({{kKey, 2}}).key, Key::remote);
    EXPECT_FALSE(with({}).servos_on);
    EXPECT_TRUE(with({{kServos, 1}}).servos_on);
    EXPECT_TRUE(with({}).synchronised);
    EXPECT_FALSE(with({{kSynchronised, 0}}).synchronised);
}

TEST(StateDecoder, TakesPiecesOfAnySize) {
    for (const std::ptrdiff_t size : {1, 7, 1000, 1023, 1024, 1025, 3072}) {
        StateDecoder decoder;
        std::vector<State> states;
        for (const auto piece : kFrames | std::views::chunk(size)) {
            states.append_range(decoder.decode(piece));
        }
        EXPECT_THAT(times(states), ElementsAre(kQuickTime, kTiltedTime, kOffTime))
            << "in pieces of " << size;
        EXPECT_EQ(decoder.report().bytes, 3072);
        EXPECT_EQ(decoder.report().states, 3);
        EXPECT_EQ(decoder.report().skipped_bytes, 0);
    }
}

TEST(StateDecoder, FindsTheNextFrameAfterACutOne) {
    const auto begin = kTilted.first(500), end = kTilted.last(300);
    StateDecoder decoder;

    // It joins in the middle of a frame. Later the connection breaks, and a new one begins.
    const auto states = decoder.decode(joined({end, kQuick, begin, kOff, kQuick}));

    EXPECT_THAT(times(states), ElementsAre(kQuickTime, kOffTime, kQuickTime));
    EXPECT_EQ(decoder.report().skipped_bytes, 800);
}

TEST(StateDecoder, GivesNothingForAFrameThatIsNotWhole) {
    constexpr std::size_t kSize = 2, kMatchingWord = 1023;  // Table 3.1
    for (const std::size_t place : {kSize, kMatchingWord}) {
        Bytes damaged = kQuick | std::ranges::to<std::vector>();
        damaged.at(place) ^= std::byte{1};
        StateDecoder decoder;

        EXPECT_THAT(times(decoder.decode(joined({damaged, kOff}))), ElementsAre(kOffTime));
        EXPECT_EQ(decoder.report().bytes, 2048);
        EXPECT_EQ(decoder.report().states, 1);
        EXPECT_EQ(decoder.report().skipped_bytes, 1024);
    }
    EXPECT_THAT(StateDecoder().decode(kQuick.first(1023)), IsEmpty());
}

TEST(ToFrame, IsTheOtherWayRound) {
    for (const auto& frame : {kQuick, kTilted, kOff}) {
        const State state = decoded(frame);
        const State again = decoded(to_frame(state));

        EXPECT_EQ(again.time, state.time);
        EXPECT_TRUE(again.commanded.isApprox(state.commanded, 1e-15));
        EXPECT_TRUE(again.flange.isApprox(state.flange, 1e-14));
        EXPECT_TRUE(again.speed.isApprox(state.speed, 1e-15));
        EXPECT_EQ(again.activity, state.activity);
        EXPECT_EQ(again.key, state.key);
        EXPECT_EQ(again.servos_on, state.servos_on);
        EXPECT_EQ(again.synchronised, state.synchronised);
    }
}

TEST(ToFrame, KnowsEveryActivityAndEveryKey) {
    using enum Activity;
    State state = decoded(kOff);
    for (const Activity activity : {still, paused, emergency_stop, moving, alarm, collision}) {
        state.activity = activity;
        EXPECT_EQ(decoded(to_frame(state)).activity, activity);
    }
    for (const Key key : {Key::teach, Key::play, Key::remote}) {
        state.key = key;
        EXPECT_EQ(decoded(to_frame(state)).key, key);
    }
}

TEST(ToFrame, HasTheBytesOfTheRealOnes) {
    // Of the fields that State has. On its way to SI units and back a number may change its last
    // digit, so the last byte of a double does not count.
    const auto frame = to_frame(decoded(kQuick));
    for (const auto place :
         {13UZ, 21UZ, 29UZ, 37UZ, 45UZ, 53UZ, 366UZ, 374UZ, 382UZ, 390UZ, 398UZ, 406UZ}) {
        EXPECT_TRUE(
            std::ranges::equal(std::span(frame).subspan(place, 7), kQuick.subspan(place, 7)))
            << "at " << place;
    }
    for (const auto place : {0UZ, 4UZ, 8UZ, 237UZ, 241UZ, 245UZ, 281UZ, 1020UZ}) {
        EXPECT_TRUE(
            std::ranges::equal(std::span(frame).subspan(place, 4), kQuick.subspan(place, 4)))
            << "at " << place;
    }
}

TEST(ToFrame, HasTheFlangeInAllFourPoses) {
    const auto frame = to_frame(decoded(kQuick));
    const auto pose = [&](std::size_t place) { return std::span(frame).subspan(place, 48); };
    for (const auto place : {77UZ, 125UZ, 414UZ}) {
        EXPECT_TRUE(std::ranges::equal(pose(place), pose(366))) << "at " << place;
    }
}

TEST(ToFrame, CallsACollisionAndTheEmergencyStopAnAlarmToo) {
    State state = decoded(kOff);
    for (const Activity activity :
         {Activity::alarm, Activity::collision, Activity::emergency_stop}) {
        state.activity = activity;
        EXPECT_EQ(to_frame(state).at(237 + 3), std::byte{4});  // the last byte of robotState
    }
}

}  // namespace
