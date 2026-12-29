#pragma once

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "pros/rtos.hpp"

namespace FBLIB {

// ============================================================================
// MclLog — MclTracking's updates, written to a file as they happen
// ============================================================================
//
// The format is the one team 1239E's MCL code writes to the SD card, so the
// tools that read their logs read these: their log visualizer, and the vexsim
// simulator (it plays a log beside a simulated run, replays its path, and
// `vexsim mcl-stats` scores the sensors and the filter from it). A block of
// lines per update, numbers separated by commas:
//
//   a line per distance sensor   reading (mm; 9999: nothing), the sensor's x, y
//                                (in) and its beam's angle (rad from +x) on the
//                                field, confidence, object size, object
//                                velocity (m/s), status
//   a line per logged particle   x, y
//   the time                     seconds since the log began
//   the estimate                 x, y, theta (rad, counter-clockwise from +x)
//   the stats                    24 numbers: MclLogUpdate::Stat names them
//
// Status: 0 used, 1 disabled, 2 out of range (also a near cut: the robot's
// own lift or claw), 3 low confidence, 4 its beam crosses a disabling
// obstacle, 5 the wall-angle gate.
//
// The estimate is of where the robot was as the update began, about
// COMPUTE_MS before the time; the chassis's pose in the stats is of the time.
//
// Each sensor's line has the sensor where the estimate *before* this update
// puts it, at this update's heading, as 1239E's logs have it. (The filter
// itself compares the reading from where the robot was when it was taken,
// MclTracking::Config::sensorLagMs.)
//
// Writing to an SD card can take milliseconds, so the MCL task only queues an
// update; a task of the log's own writes them, every 100 ms.
// ============================================================================

struct MclLogUpdate {
    static constexpr int MAX_SENSORS = 8;
    static constexpr int MAX_PARTICLES = 64;
    static constexpr int STATS = 24;

    /// The stats line, in order (1239E's)
    enum Stat {
        STD_X, STD_Y,                        // the particles' spread (in)
        CHASSIS_X, CHASSIS_Y, CHASSIS_THETA, // odometry after this update's sync (in; VEX degrees)
        SPEED_X, SPEED_Y, SPEED_THETA,       // this step's (in/s on the field's axes, deg/s)
        D_VERT, D_HORIZ, D_THETA,            // the motion the filter applied (in forward, in to
                                             //   the right, rad)
        VERTICAL_DEG, HORIZONTAL_DEG,        // the travel so far, as degrees of a tracking wheel
        IMU_THETA,                           // the heading (rad from +x)
        ESS,                                 // effective particles (NaN after a collapse)
        RESAMPLED, COLLAPSED,                // 0 or 1
        VALID_PARTICLES,                     // those that passed the bound and odometry gates
        SYNC,                                // the share of the gap odometry was pulled
        PINS_OFF, BASES_SCORED,              // bit masks of field groups (MclTracking::LogOptions)
        SET_POSE_COUNT, MARKER,              // setPose() calls; setLogMarker()
        COMPUTE_MS,                          // this update's time so far
    };

    struct Sensor {
        float mm, x, y, angle, confidence, size, velocity, status;
    };
    static_assert(sizeof(Sensor) == 8 * sizeof(float), "a sensor line is its eight numbers");

    int sensorCount{0};
    Sensor sensors[MAX_SENSORS];
    int particleCount{0};
    float particles[MAX_PARTICLES][2];
    float time{0.0f};
    float x{0.0f}, y{0.0f}, theta{0.0f};
    float stats[STATS]{};
};

class MclLog {
public:
    MclLog() = default;
    ~MclLog();
    MclLog(const MclLog&) = delete;
    MclLog& operator=(const MclLog&) = delete;

    /// Open `path` for writing ("/usd/..." is the SD card) and start the task
    /// that writes to it. False if it can't be opened: no card, most likely.
    bool open(const std::string& path);

    /// Write what is queued and close the file
    void close();

    bool isOpen() const { return mOpen.load(); }
    const std::string& path() const { return mPath; }

    /// Queue an update (no file access). Past MAX_QUEUED waiting, updates are
    /// dropped rather than held in memory: dropped() counts them.
    void add(const MclLogUpdate& update);
    std::uint32_t dropped() const { return mDropped.load(); }

    /// Seconds since open(), for an update's time
    float elapsedSeconds() const;

    /// The next log's name on the SD card, numbered as 1239E's code numbers
    /// them: "<folder>/mcl_log<N>.1239e", with N kept in "<folder>/DATA.1239e"
    /// (read, incremented and written back). Empty if the count can't be
    /// written: there is no card.
    static std::string nextPath(const std::string& folder = "/usd");

    /// One update as the file has it
    static void write(std::FILE* file, const MclLogUpdate& update);

    static constexpr int MAX_QUEUED = 128;
    static constexpr std::uint32_t WRITE_PERIOD_MS = 100;

private:
    void run();
    void drain();

    std::string mPath;
    std::FILE* mFile{nullptr};
    std::atomic<bool> mOpen{false};
    std::atomic<bool> mRunning{false};
    std::atomic<bool> mTaskDone{true};
    std::atomic<std::uint32_t> mDropped{0};
    std::uint32_t mOpenedMs{0};
    pros::Task* mTask{nullptr};
    mutable pros::Mutex mMutex;  // guards mQueue
    std::vector<MclLogUpdate> mQueue;
};

}  // namespace FBLIB
