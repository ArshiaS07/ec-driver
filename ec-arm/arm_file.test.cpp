#include <ec-arm/arm_file.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <ostream>
#include <string>

using namespace ec;
using testing::HasSubstr;

namespace {

void expect_same(const Arm& a, const Arm& b) {
    const auto lengths = [](const Geometry& it) {
        return Joints{it.d1, it.a2, it.a3, it.d4, it.d5, it.d6};
    };
    EXPECT_TRUE(lengths(a.geometry).isApprox(lengths(b.geometry), 1e-6));
    EXPECT_TRUE(a.limits.lowest.isApprox(b.limits.lowest, 1e-6));
    EXPECT_TRUE(a.limits.highest.isApprox(b.limits.highest, 1e-6));
    EXPECT_TRUE(a.limits.speed.isApprox(b.limits.speed, 1e-6));
    EXPECT_TRUE(a.limits.acceleration.isApprox(b.limits.acceleration, 1e-6));
}

TEST(AnArmFile, IsReadAsItWasWritten) {
    Arm arm = ec66();
    for (int i = 0; i < 6; ++i) {  // every number is another one
        arm.limits.lowest[i] -= 0.1 * i;
        arm.limits.highest[i] += 0.01 * i;
        arm.limits.speed[i] += 0.001 * i;
        arm.limits.acceleration[i] += 0.2 * i;
    }
    expect_same(parse_arm(to_text(arm)).value(), arm);
}

TEST(AnArmFile, ShowsTheAnglesInDegreesToo) {
    EXPECT_THAT(to_text(ec66()), HasSubstr("  joint3:\n"
                                           "    min_position: -2.792527  # -160.0\n"
                                           "    max_position: 2.792527  # 160.0\n"
                                           "    max_velocity: 3.316126  # 190.0\n"));
}

TEST(AnArmFile, MayBeWrittenByHand) {
    const auto arm = parse_arm(R"(
version: 1
format: "ec-driver arm"
joint_limits:
  joint6: {min_position: -1, max_position: 1, max_velocity: 6, max_acceleration: 60}
  joint1: {min_position: -6, max_position: 6, max_velocity: 1, max_acceleration: 10}
  joint2: {min_position: -5, max_position: 5, max_velocity: 2, max_acceleration: 20}
  joint3: {min_position: -4, max_position: 4, max_velocity: 3, max_acceleration: 30}
  joint4: {min_position: -3, max_position: 3, max_velocity: 4, max_acceleration: 40}
  joint5: {min_position: -2, max_position: 2, max_velocity: 5, max_acceleration: 50}
kinematics: {d1: 0.1, a2: 0.4, a3: 0.39, d4: 0.12, d5: 0.098, d6: 0.089}  # m
)");
    ASSERT_TRUE(arm.has_value()) << arm.error();
    expect_same(*arm, {.geometry = {0.1, 0.4, 0.39, 0.12, 0.098, 0.089},
                       .limits = {.lowest = Joints{-6, -5, -4, -3, -2, -1},
                                  .highest = Joints{6, 5, 4, 3, 2, 1},
                                  .speed = Joints{1, 2, 3, 4, 5, 6},
                                  .acceleration = Joints{10, 20, 30, 40, 50, 60}}});
}

struct Mistake {
    std::string name, old, now, words;

    friend std::ostream& operator<<(std::ostream& out, const Mistake& it) { return out << it.name; }
};

class AMistake : public testing::TestWithParam<Mistake> {};

TEST_P(AMistake, IsFound) {
    const auto& [name, old, now, words] = GetParam();
    std::string text = to_text(ec66());
    ASSERT_THAT(text, HasSubstr(old));
    text.replace(text.find(old), old.size(), now);

    const auto arm = parse_arm(text);

    ASSERT_FALSE(arm.has_value());
    EXPECT_THAT(arm.error(), HasSubstr(words));
}

INSTANTIATE_TEST_SUITE_P(
    All, AMistake,
    testing::Values(
        Mistake{"Name", "max_velocity", "max_velocty", "15:18: unknown_key"},
        Mistake{"MissingLength", "  d6: 0.089000\n", "", "missing_key"},
        Mistake{"MissingLimit", "    max_velocity: 2.617994  # 150.0\n", "", "missing_key"},
        Mistake{"Word", "0.089000", "short", "parse_number_failure"},
        Mistake{"Comma", "0.089000", "0,089", "syntax_error"},
        Mistake{"Nothing", "0.089000", "", "every length has to be above 0"},
        Mistake{"NoNumber", "0.089000", ".nan", "every length has to be above 0"},
        Mistake{"Endless", "0.089000", ".inf", "every length has to be above 0"},
        Mistake{"Sign", "min_position: -6", "min_position: 6", "min_position has to be below"},
        Mistake{"NoSpeed", "max_velocity: 2.6", "max_velocity: -2.6", "has to be above 0"},
        Mistake{"NoAcceleration", "max_acceleration: 5.2", "max_acceleration: -5.2", "above 0"},
        Mistake{"Version", "version: 1", "version: 2", "this is no ec-driver arm, version 1"},
        Mistake{"Format", "ec-driver arm", "ec-driver path", "this is no ec-driver arm"}),
    [](const auto& mistake) { return mistake.param.name; });

TEST(NoArmFile, IsNoArm) {
    for (const auto* text : {"", "0 1 2 3 4 5 6 7\n", "hello", "{}"}) {
        EXPECT_FALSE(parse_arm(text).has_value()) << text;
    }
}

}  // namespace
