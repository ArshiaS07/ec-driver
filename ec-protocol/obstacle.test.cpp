#include <ec-protocol/calls.hpp>
#include <ec-protocol/obstacle.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <optional>
#include <set>
#include <string_view>

using namespace ec;
using testing::ElementsAre;
using testing::IsEmpty;

namespace {

State ready() {
    return {.time = {},
            .commanded = Joints::Zero(),
            .flange = Eigen::Isometry3d::Identity(),
            .speed = Joints::Zero(),
            .activity = Activity::still,
            .key = Key::remote,
            .servos_on = true,
            .synchronised = true};
}

TEST(Obstacles, AreNoneWhenTheArmCanMove) {
    EXPECT_THAT(obstacles(ready()), IsEmpty());
}

TEST(Obstacles, FollowFromWhatTheArmIsDoing) {
    const auto while_it_is = [](Activity activity) {
        State state = ready();
        state.activity = activity;
        return obstacles(state);
    };
    EXPECT_THAT(while_it_is(Activity::emergency_stop), ElementsAre(Obstacle::emergency_stop));
    EXPECT_THAT(while_it_is(Activity::moving), ElementsAre(Obstacle::other_motion));
    EXPECT_THAT(while_it_is(Activity::paused), ElementsAre(Obstacle::other_motion));
    EXPECT_THAT(while_it_is(Activity::collision), ElementsAre(Obstacle::collision));
    EXPECT_THAT(while_it_is(Activity::alarm), ElementsAre(Obstacle::alarm));
}

TEST(Obstacles, AreTheKeyUnlessItIsAtRemote) {
    for (const Key key : {Key::teach, Key::play}) {
        State state = ready();
        state.key = key;
        EXPECT_THAT(obstacles(state), ElementsAre(Obstacle::key));
    }
}

TEST(Obstacles, AreNamedInTheOrderInWhichTheyHaveToGo) {  // an alarm switches the servos off
    State state = ready();
    state.key = Key::teach;
    state.activity = Activity::alarm;
    state.synchronised = false;
    state.servos_on = false;
    EXPECT_THAT(obstacles(state), ElementsAre(Obstacle::key, Obstacle::alarm,
                                              Obstacle::not_synchronised, Obstacle::servos_off));
}

TEST(Remedy, IsACommandUnlessItTakesAPerson) {
    EXPECT_EQ(remedy(Obstacle::emergency_stop), std::nullopt);
    EXPECT_EQ(remedy(Obstacle::key), std::nullopt);
    EXPECT_EQ(remedy(Obstacle::other_motion), std::nullopt);
    EXPECT_EQ(remedy(Obstacle::collision), calls::clear_collision());
    EXPECT_EQ(remedy(Obstacle::alarm), calls::clear_alarm());
    EXPECT_EQ(remedy(Obstacle::not_synchronised), calls::synchronise());
    EXPECT_EQ(remedy(Obstacle::servos_off), calls::switch_servos(true));
}

TEST(Describe, HasOtherWordsForEach) {
    using enum Obstacle;
    std::set<std::string_view> all;
    for (const Obstacle obstacle :
         {emergency_stop, key, other_motion, collision, alarm, not_synchronised, servos_off}) {
        all.insert(describe(obstacle));
    }
    EXPECT_EQ(all.size(), 7);
    EXPECT_EQ(describe(key), "the key is not at remote");
}

}  // namespace
