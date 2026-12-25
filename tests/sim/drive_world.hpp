#pragma once

// Simulated tank drive for the host tests.
//
// Each side's wheel speed follows its motors' voltage with a first-order lag
// (time constant `timeConstant`) after `staticVolts` are lost to friction, so
// a P controller near its target stalls short of it, and a robot commanded to
// stop keeps rolling for about speed x timeConstant. The motors and IMU report
// every 10 ms like the real ones, and motor encoders count in whole ticks.
//
// The world installs itself as the kernel's physics step: it only moves while
// virtual time advances, i.e. while every task is blocked.
//
// Optional: the field's walls, which stop the robot (`DriveSpec::walls`), and
// V5 distance sensors that read the walls, the field elements and any other
// objects (setField, setObjects).

#include <cstdint>
#include <mutex>
#include <random>
#include <vector>

#include "FBLib/Tracking/MCL_Tracking.hpp"
#include "FBLib/Util/Util.hpp"

namespace sim {

/// A V5 distance sensor on the robot. It reports the distance to the nearest
/// surface in mm with Gaussian noise, confidence 63 beyond 200 mm and 10
/// nearer (the sensor only rates far readings), and a new reading every
/// DriveSpec::distancePeriodMs, describing where the robot was
/// DriveSpec::distanceLatencyMs before that. As team 1239E measured on theirs,
/// a beam meeting a wall far off square reads short (none to 40°, 3.3" by
/// 55°, 13.7" from 65°; beyond 55° with confidence 15), and each sensor has
/// its own bias (scale, offset).
///
/// Timing: a reading is 21 ms old on average when read, 17 ms behind a wheel
/// read made at the same moment (1239E measured 20-25 ms on theirs). But the
/// simulated motors are read as soon as they refresh, so odometry here is a
/// few ms fresher than on a robot, and the readings trail the odometry MCL
/// compares them with by 16-18 ms, close to the 15-20 ms estimated for a
/// robot running FBLib. A longer latency would match the wheels and overshoot
/// odometry.
///
/// Simpler than the real sensor, so the tests show that MCL behaves like
/// 1239E's filter but can't rank its constants:
///   - beyond 2000 mm it reports 9999 (confidence 0); a real one returns
///     readings out to about 2600 mm, unreliable ones, which
///     MclTracking::Config::maxReadingMm drops
///   - it never misreads: a reading is off the map only where a test puts an
///     object in the beam, while a real one is often several inches off
///   - its confidence doesn't fall with distance
///   - every sensor refreshes at the same moment
struct DistanceSensorSpec {
    int port{0};
    double x{0.0};      // inches ahead of the tracking centre
    double y{0.0};      // inches left of it
    double theta{0.0};  // where it points: radians CCW from straight ahead
    bool high{false};   // mounted high: sees the field map's high elements, not its low ones
    double scale{1.0};  // it reads true distance x scale + offset
    double offset{0.0}; // inches
};

struct DriveSpec {
    std::vector<int> leftPorts{1, 2, 3};
    std::vector<int> rightPorts{-4, -5, -6};
    int imuPort{10};
    double trackWidth{12.0};          // inches, wheel to wheel
    double wheelDiameter{3.25};       // inches
    double wheelRpm{450.0};           // wheel speed at 12 V, no load
    double cartridgeRpm{600.0};       // the motors' cartridge (blue)
    double timeConstant{0.10};        // seconds for the speed to cover 63% of a change
    double staticVolts{1.0};          // volts that only overcome friction
    double scrubVolts{0.0};           // and in a turn, volts a side against its wheels' sideways scrub
    // Stopping. A motor told to brake() applies its brake mode: COAST slows
    // like 0 V (timeConstant), BRAKE and HOLD much faster. A voltage command
    // ignores the brake mode (PROS documents this for move_voltage), so 0 V
    // coasts unless zeroVoltsBrakes says otherwise.
    double brakeTimeConstant{0.05};   // vexsim: 8 in/s rolls 0.42" in BRAKE, 0.76" in COAST
    double holdTimeConstant{0.003};   //   and 0.02" in HOLD
    bool zeroVoltsBrakes{false};
    // Drive motors (ports as in leftPorts/rightPorts) that are 5.5 W: a fixed
    // 200 rpm, geared to the same wheel speed as the others
    std::vector<int> smallMotorPorts;
    std::uint32_t sensorPeriodMs{10}; // motors and IMU report this often
    bool quantizeEncoders{true};      // whole encoder ticks (300 per rev on blue)
    double imuScale{1.0};             // the IMU reports imuScale x the real rotation
    // Tracking wheels on V5 rotation sensors; port 0 = not fitted.
    // Offsets follow FBLib: vertical +right of centre, horizontal +ahead.
    int vertPort{0};
    double vertOffset{0.0};
    double vertDiameter{2.0};
    int horizPort{0};
    double horizOffset{0.0};
    double horizDiameter{2.0};
    // Field walls, inside faces at +-fieldHalf. The distance sensors always
    // see them; with `walls` they also stop the robot: its footprint (a
    // rectangle 2 halfLength long and 2 halfWidth wide around the tracking
    // centre) stays inside, and its wheels stall against a wall.
    bool walls{false};
    double fieldHalf{70.2};
    double halfLength{7.5};
    double halfWidth{7.5};
    std::vector<DistanceSensorSpec> distanceSensors;
    std::uint32_t distancePeriodMs{36};   // 1239E: a new reading every 36 ms
    double distanceLatencyMs{4.0};        // see "Timing" at DistanceSensorSpec
    bool steepWallsReadShort{true};
    double distanceNoise{0.01};  // sigma as a fraction of the distance (3 mm at least)
    std::uint32_t seed{1};       // for the reading noise
};

/// A round object the distance sensors see (inches)
struct Disc {
    double x, y, r;
    int group{-1};  // a field element's group (setFieldGroup); -1: always there
};

class DriveWorld {
public:
    /// `start` is the robot's true field pose (standard-math radians).
    DriveWorld(const DriveSpec& spec, const FBLIB::Pose& start);
    ~DriveWorld();
    DriveWorld(const DriveWorld&) = delete;
    DriveWorld& operator=(const DriveWorld&) = delete;

    /// True pose, theta wrapped to [-pi, pi]
    FBLIB::Pose pose() const;
    /// True speeds: inches/second along the heading, and rad/s counter-clockwise
    double speed() const;
    double turnRate() const;
    /// The last voltages the physics saw, logical (+ drives forward)
    double leftVolts() const;
    double rightVolts() const;
    /// Move the robot without turning its wheels (a push, or wheel slip)
    void shove(double dx, double dy, double dTheta = 0.0);

    /// What the distance sensors see inside the walls. The MCL field map is
    /// the best description of the real field there is: high sensors see its
    /// high and universal elements, low sensors its low and universal ones.
    void setField(const FBLIB::MclTracking::FieldMap& map);
    /// Put a group of the field map's elements on the field or take it off,
    /// as MclTracking::setFieldGroup() says the real field changed. All are
    /// on it at first.
    void setFieldGroup(int group, bool present);
    /// Other objects every sensor sees, e.g. a robot in the way
    void setObjects(const std::vector<Disc>& objects);

    const DriveSpec& spec() const { return mSpec; }
    double freeSpeed() const;  // in/s at 12 V

private:
    struct Segment {
        double x1, y1, x2, y2;
        int group{-1};
    };
    bool present(int group) const;

    void step(double dt);
    void keepInsideWalls(double dt);
    /// Distance (inches) along a ray to the nearest surface a sensor at that
    /// height sees: a wall, a field element or an object. `wallCos` gets the
    /// cosine of the angle off square if that is a wall, else 1.
    double castRay(double x, double y, double c, double s, bool high, double* wallCos = nullptr) const;
    /// Where the robot was `ago` seconds ago (interpolated)
    void poseAgo(double ago, double& x, double& y, double& theta) const;
    /// New readings for every distance sensor (caller holds mMutex)
    void readDistanceSensors();

    DriveSpec mSpec;
    mutable std::mutex mMutex;
    double mX, mY, mTheta;           // pose; theta continuous
    double mThetaTotal{0.0};         // rotation since construction (IMU)
    double mVL{0.0}, mVR{0.0};       // wheel surface speeds, in/s
    double mSL{0.0}, mSR{0.0};       // wheel travel, in
    double mSVert{0.0}, mSHoriz{0.0};
    double mVoltsL{0.0}, mVoltsR{0.0};
    double mSinceSampleMs{0.0};
    double mSinceDistanceMs{0.0};
    std::vector<Segment> mHighSegments, mLowSegments, mSegments;  // high only, low only, every height
    std::vector<Disc> mHighDiscs, mLowDiscs, mDiscs;
    std::uint64_t mAbsentGroups{0};  // field groups taken off the field
    std::vector<Disc> mObjects;
    struct PastPose {
        double t, x, y, theta;
    };
    double mTime{0.0};                 // seconds since construction
    std::vector<PastPose> mHistory;    // the last 0.25 s, oldest first
    std::mt19937 mRng;
    std::normal_distribution<double> mNoise{0.0, 1.0};
};

}  // namespace sim
