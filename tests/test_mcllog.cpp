// The MCL log: the format team 1239E's logs have (so their visualizer and the
// vexsim simulator read FBLib's), how its files are numbered, and what
// MclTracking puts in each update.

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "fakepros.hpp"
#include "vexsim_log.hpp"
#include "framework/fbtest.hpp"
#include "support/test_robot.hpp"

using namespace FBLIB;
using fbtest::RobotOptions;
using fbtest::TestRobot;
using namespace fbtest;  // sensor slots

namespace {

/// An empty folder of the test's own
std::filesystem::path scratch(const std::string& name) {
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / ("fblib_" + name);
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    return folder;
}

/// A log's lines, each as its numbers
std::vector<std::vector<double>> numbers(const std::filesystem::path& path) {
    std::vector<std::vector<double>> lines;
    std::ifstream in(path);
    std::string line;
    while (std::getline(in, line)) {
        std::vector<double> values;
        std::stringstream fields(line);
        std::string field;
        while (std::getline(fields, field, ',')) values.push_back(std::stod(field));  // ("nan" reads)
        lines.push_back(values);
    }
    return lines;
}

struct Block {
    std::vector<std::vector<double>> sensors, particles;
    double time{0.0};
    std::vector<double> estimate, stats;
};

/// A log's updates, told apart as vexsim tells them: by how many numbers a line has
std::vector<Block> blocks(const std::filesystem::path& path) {
    std::vector<Block> out;
    Block block;
    for (const auto& line : numbers(path)) {
        if (!block.estimate.empty()) {  // after the estimate: the stats end the update
            block.stats = line;
            out.push_back(block);
            block = Block{};
        } else if (line.size() == 8) {
            block.sensors.push_back(line);
        } else if (line.size() == 2) {
            block.particles.push_back(line);
        } else if (line.size() == 1) {
            block.time = line[0];
        } else {
            block.estimate = line;
        }
    }
    return out;
}

}  // namespace

TEST(MclLog_WritesAnUpdateAs1239EsLogsHaveIt) {
    MclLogUpdate u;
    u.sensorCount = 2;
    u.sensors[0] = {1234.0f, 10.5f, -20.25f, 1.5707964f, 63.0f, 80.0f, 0.0f, 0.0f};
    u.sensors[1] = {9999.0f, 11.0f, -21.0f, -0.5f, 0.0f, -1.0f, 0.0f, 2.0f};
    u.particleCount = 1;
    u.particles[0][0] = 9.75f;
    u.particles[0][1] = -19.5f;
    u.time = 1.5f;
    u.x = 10.0f;
    u.y = -20.0f;
    u.theta = 0.25f;
    for (int k = 0; k < MclLogUpdate::STATS; k++) u.stats[k] = static_cast<float>(k) + 0.5f;
    u.stats[MclLogUpdate::ESS] = std::nanf("");  // after a collapse

    const std::filesystem::path path = scratch("format") / "one.1239e";
    std::FILE* file = std::fopen(path.string().c_str(), "w");
    REQUIRE(file != nullptr);
    MclLog::write(file, u);
    std::fclose(file);

    std::ifstream in(path);
    std::string first;
    std::getline(in, first);
    CHECK(first == "1234,10.5,-20.25,1.5707964,63,80,0,0");
    const auto lines = numbers(path);
    REQUIRE(lines.size() == 6u);
    const std::size_t counts[] = {8, 8, 2, 1, 3, 24};  // sensors, a particle, the time, the estimate, the stats
    for (std::size_t i = 0; i < 6; i++) CHECK_EQ(lines[i].size(), counts[i]);
    CHECK_EQ(lines[1][0], 9999.0);
    CHECK_EQ(lines[1][7], 2.0);
    CHECK_EQ(lines[3][0], 1.5);
    CHECK_EQ(lines[4][2], 0.25);
    CHECK_EQ(lines[5][MclLogUpdate::STD_X], 0.5);
    CHECK(std::isnan(lines[5][MclLogUpdate::ESS]));
    CHECK_EQ(lines[5][MclLogUpdate::COMPUTE_MS], 23.5);
}

TEST(MclLog_NumbersItsFilesAs1239EsCodeDoes) {
    const std::filesystem::path folder = scratch("numbering");
    CHECK(MclLog::nextPath(folder.string()) == (folder / "mcl_log1.1239e").string());
    CHECK(MclLog::nextPath(folder.string()) == (folder / "mcl_log2.1239e").string());
    std::ifstream counter(folder / "DATA.1239e");
    int count = 0;
    counter >> count;
    CHECK_EQ(count, 2);
    // No card: nothing to write the count to
    CHECK(MclLog::nextPath((folder / "no_card").string()).empty());
}

// A project that has vexsim's logger (here its stand-in, fakepros/vexsim_log.hpp)
// has it told how long each update of the tracking task takes
TEST(Mcl_TellsVexsimsLoggerWhatAnUpdateTakes) {
    auto told = [] {
        std::lock_guard<std::mutex> lock(vexsim_log::test::mutex);
        return vexsim_log::test::updatesUs.size();
    };
    TestRobot r(withDistanceSensors());
    MclTracking& mcl = r.chassis.mcl();
    const std::size_t before = told();
    mcl.startTracking();
    pros::delay(1000);
    mcl.stopTracking();
    CHECK_GT(mcl.stats().updates, 20u);
    CHECK_EQ(told() - before, static_cast<std::size_t>(mcl.stats().updates));
}

// The robot sits near the south-east corner, then drives 12" north. Every
// update is in the log, with the travel, the field's groups and the marker
// as they stood.
TEST(Mcl_LogsEveryUpdate) {
    RobotOptions options = withDistanceSensors();
    options.start = {55.0f, -45.0f, HALF_PI};
    TestRobot r(options);
    MclTracking& mcl = r.chassis.mcl();
    r.chassis.setPose({55.0f, -45.0f, HALF_PI});

    const std::filesystem::path folder = scratch("updates");
    CHECK(!mcl.startLog((folder / "no_card" / "log.1239e").string()));
    CHECK(!mcl.isLogging());
    MclTracking::LogOptions log;
    log.particles = 4;
    log.absentGroup = 3;  // (one group stands for both masks here)
    log.absentCount = 1;
    log.presentGroup = 3;
    log.presentCount = 1;
    const std::filesystem::path path = folder / "mcl_log1.1239e";
    REQUIRE(mcl.startLog(path.string(), log));
    CHECK(mcl.isLogging());
    CHECK(mcl.logPath() == path.string());

    mcl.startTracking();
    pros::delay(500);
    mcl.setFieldGroup(3, false);
    mcl.setLogMarker(7);
    r.chassis.moveDistance(12.0f, 3000);
    pros::delay(300);
    mcl.stopTracking();
    const float drove = r.trueDistanceTo(55.0f, -45.0f);
    const MclTracking::Stats stats = mcl.stats();
    const Pose estimate = mcl.getRawEstimate();
    mcl.stopLog();
    CHECK(!mcl.isLogging());

    const std::vector<Block> log_ = blocks(path);
    REQUIRE(!log_.empty());
    CHECK_EQ(log_.size(), static_cast<std::size_t>(stats.updates));  // none lost, none twice
    const Block& first = log_.front();
    const Block& last = log_.back();
    double travelled = 0.0, previous = -1.0;
    int resampled = 0;
    for (const Block& b : log_) {
        CHECK_EQ(b.sensors.size(), 5u);
        CHECK_EQ(b.particles.size(), 4u);
        CHECK_EQ(b.estimate.size(), 3u);
        REQUIRE(b.stats.size() == static_cast<std::size_t>(MclLogUpdate::STATS));
        CHECK_GT(b.time, previous);
        previous = b.time;
        travelled += b.stats[MclLogUpdate::D_VERT];
        resampled += static_cast<int>(b.stats[MclLogUpdate::RESAMPLED]);
        for (const auto& sensor : b.sensors) {
            CHECK(sensor[7] >= 0.0 && sensor[7] <= 5.0);
            // on the robot: within its mount's reach of the estimate before this update
            CHECK_LT(std::hypot(sensor[1] - b.estimate[0], sensor[2] - b.estimate[1]), 12.0);
        }
    }
    // the motion the filter applied adds up to how far the robot really went
    CHECK_GT(drove, 10.0f);
    CHECK_NEAR(travelled, drove, 0.3);
    CHECK_NEAR(last.estimate[0], estimate.x, 1e-3);
    CHECK_NEAR(last.estimate[1], estimate.y, 1e-3);
    CHECK_NEAR(last.estimate[1] - first.estimate[1], drove, 1.0);
    // seconds since the log began, an update every 25 ms (driving) to 35 ms (stopped)
    const double period = (last.time - first.time) / static_cast<double>(log_.size() - 1);
    CHECK_GT(period, 0.024);
    CHECK_LT(period, 0.036);
    CHECK_LT(first.time, 0.05);
    CHECK_EQ(static_cast<std::uint32_t>(resampled), stats.resamples);

    // what the stats say of the filter and the field
    int used = 0;
    for (const auto& sensor : last.sensors) used += sensor[7] == 0.0 ? 1 : 0;
    CHECK_EQ(used, stats.sensorsUsed);
    CHECK_EQ(first.stats[MclLogUpdate::PINS_OFF], 0.0);       // group 3 was there...
    CHECK_EQ(first.stats[MclLogUpdate::BASES_SCORED], 1.0);
    CHECK_EQ(last.stats[MclLogUpdate::PINS_OFF], 1.0);        // ...and then wasn't
    CHECK_EQ(last.stats[MclLogUpdate::BASES_SCORED], 0.0);
    CHECK_EQ(first.stats[MclLogUpdate::MARKER], 0.0);
    CHECK_EQ(last.stats[MclLogUpdate::MARKER], 7.0);
    CHECK_GT(last.stats[MclLogUpdate::ESS], 1.0);
    CHECK_GT(last.stats[MclLogUpdate::VALID_PARTICLES], 100.0);
    CHECK_GT(last.stats[MclLogUpdate::SET_POSE_COUNT], 0.0);
    CHECK_NEAR(last.stats[MclLogUpdate::CHASSIS_THETA], 0.0, 1.0);  // VEX degrees: facing +Y
    CHECK_NEAR(last.stats[MclLogUpdate::VERTICAL_DEG], travelled * 360.0 / (PI * 2.75), 1.0);
    // each sensor's beam: this update's heading and its mount's angle
    CHECK_NEAR(std::remainder(last.sensors[LEFT][3] - last.estimate[2], TWO_PI), HALF_PI, 0.02);
}
