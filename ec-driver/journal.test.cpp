#include <ec-driver/journal.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <format>
#include <fstream>
#include <random>
#include <string>
#include <vector>

using namespace ec;
using namespace std::chrono_literals;
using testing::ElementsAre;
using testing::HasSubstr;
using testing::MatchesRegex;
using Clock = std::chrono::steady_clock;

namespace {

struct TheJournal : testing::Test {
    TheJournal() { std::filesystem::create_directory(folder); }
    ~TheJournal() override { std::filesystem::remove_all(folder); }

    std::vector<std::string> lines() const {
        std::ifstream stream(file);
        std::vector<std::string> all;
        for (std::string line; std::getline(stream, line);) {
            all.push_back(line);
        }
        return all;
    }

    std::filesystem::path folder = std::filesystem::temp_directory_path() /
                                   std::format("ec-journal-{:08x}", std::random_device{}());
    std::filesystem::path file = folder / "calls.jsonl";
};

TEST_F(TheJournal, HasALineForEveryCall) {
    const auto write = journal(file).value();
    const Clock::time_point t(5s);
    write({{"set_servo_status", R"({"status":1})"}, t, t + 51ms, "true"});
    write({{"getSoftVersion"}, t + 1s, t + 1s + 700us, R"("V3.15.3")"});
    write({{"stop"}, t, t, std::unexpected(Error{Error::Kind::timeout, R"(stop: no "answer")"})});
    write({{"what", "[1"}, t, t, "no JSON"});

    EXPECT_THAT(
        lines(),
        ElementsAre(
            MatchesRegex(
                R"(\{"format":"ec-driver calls","version":1,"started":"20..-..-..T..:..:..\....Z","started_ns":.+\})"),
            R"({"sent_ns":5000000000,"answered_ns":5051000000,"method":"set_servo_status","params":{"status":1},"result":true})",
            R"({"sent_ns":6000000000,"answered_ns":6000700000,"method":"getSoftVersion","result":"V3.15.3"})",
            R"({"sent_ns":5000000000,"answered_ns":5000000000,"method":"stop","error":"stop: no \"answer\""})",
            R"({"sent_ns":5000000000,"answered_ns":5000000000,"method":"what","params":"[1","result":"no JSON"})"));
}

TEST_F(TheJournal, SaysWhenItWasStartedOnTheClockOfItsTimes) {
    const auto before = Clock::now().time_since_epoch();
    ASSERT_TRUE(journal(file).has_value());
    const auto after = Clock::now().time_since_epoch();

    const std::string head = lines().at(0);
    const std::string_view name = R"("started_ns":)";
    const std::chrono::nanoseconds started(std::stoll(head.substr(head.find(name) + name.size())));
    EXPECT_GE(started, before);
    EXPECT_LE(started, after);
}

TEST_F(TheJournal, NeverReplacesAFile) {
    std::ofstream(file) << "of yesterday\n";
    const auto again = journal(file);
    ASSERT_FALSE(again.has_value());
    EXPECT_THAT(again.error(), HasSubstr("calls.jsonl is there already"));
    EXPECT_THAT(lines(), ElementsAre("of yesterday"));

    EXPECT_FALSE(journal(folder / "nowhere" / "calls.jsonl").has_value());
}

}  // namespace
