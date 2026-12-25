#include <ec-arm/frames_file.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <numbers>
#include <ostream>
#include <string>

using namespace ec;
using Eigen::AngleAxisd, Eigen::Translation3d, Eigen::Vector3d;
using testing::HasSubstr;

namespace {

const Frames kFrames{
    .tool = Translation3d(0.0407, -0.0038, 0.284) * AngleAxisd(0.3, Vector3d(1, 2, 3).normalized()),
    .work =
        Translation3d(-0.473, -0.072, 0.31) * AngleAxisd(-2.1, Vector3d(-3, 1, 2).normalized())};

TEST(AFramesFile, IsReadAsItWasWritten) {
    const auto frames = parse_frames(to_text(kFrames));
    ASSERT_TRUE(frames.has_value()) << frames.error();
    EXPECT_TRUE(frames->tool.isApprox(kFrames.tool, 1e-8));
    EXPECT_TRUE(frames->work.isApprox(kFrames.work, 1e-8));
}

TEST(AFramesFile, MayBeWrittenByHand) {
    const auto frames = parse_frames(R"(
version: 1
format: "ec-driver frames"
work:
  orientation: {w: 0.7071, x: 0, y: 0, z: 0.7071}  # a quarter turn to the left
  position: {x: -0.47, y: -0.07, z: 0.03}
tool:
  position:
    x: 0
    y: 0.01
    z: 0.284
  orientation: {x: 1, y: 0, z: 0, w: 0}
)");
    ASSERT_TRUE(frames.has_value()) << frames.error();
    EXPECT_TRUE(frames->tool.isApprox(Translation3d(0, 0.01, 0.284) *
                                      AngleAxisd(std::numbers::pi, Vector3d::UnitX())));
    EXPECT_TRUE(frames->work.isApprox(Translation3d(-0.47, -0.07, 0.03) *
                                      AngleAxisd(std::numbers::pi / 2, Vector3d::UnitZ())));
}

struct Mistake {
    std::string name, old, now, words;

    friend std::ostream& operator<<(std::ostream& out, const Mistake& it) { return out << it.name; }
};

class AMistakeInFrames : public testing::TestWithParam<Mistake> {};

TEST_P(AMistakeInFrames, IsFound) {
    const auto& [name, old, now, words] = GetParam();
    std::string text = to_text(Frames{});
    ASSERT_THAT(text, HasSubstr(old));
    text.replace(text.find(old), old.size(), now);

    const auto frames = parse_frames(text);

    ASSERT_FALSE(frames.has_value());
    EXPECT_THAT(frames.error(), HasSubstr(words));
}

INSTANTIATE_TEST_SUITE_P(
    All, AMistakeInFrames,
    testing::Values(
        Mistake{"Name", "position", "place", "unknown_key"},
        Mistake{"MissingNumber", ", z: 0.000000}", "}", "missing_key"},
        Mistake{"Word", "z: 0.000000}", "z: up}", "parse_number_failure"},
        Mistake{"NoNumber", "z: 0.000000}", "z: .nan}", "every position has to be a number"},
        Mistake{"NoNumberInTheWork",
                "work:  # seen from the base of the arm\n"
                "  position: {x: 0.000000",
                "work:\n"
                "  position: {x: .inf",
                "every position has to be a number"},
        Mistake{"Turn", "w: 1.000000000", "w: 0.998", "tool: the orientation is not a unit"},
        Mistake{"NoTurn", "w: 1.000000000", "w: .nan", "tool: the orientation is not a unit"},
        Mistake{"TurnOfTheWork",
                "work:  # seen from the base of the arm\n"
                "  position: {x: 0.000000, y: 0.000000, z: 0.000000}  # m\n"
                "  orientation: {x: 0",
                "work:\n"
                "  position: {x: 0, y: 0, z: 0}\n"
                "  orientation: {x: 1",
                "work: the orientation is not a unit"},
        Mistake{"Version", "version: 1", "version: 2", "this is no ec-driver frames, version 1"},
        Mistake{"Format", "ec-driver frames", "ec-driver arm", "this is no ec-driver frames"}),
    [](const auto& mistake) { return mistake.param.name; });

}  // namespace
