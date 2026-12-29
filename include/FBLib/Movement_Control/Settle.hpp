#pragma once

#include "FBLib/Movement_Control/Motion.hpp"
#include "FBLib/Util/Util.hpp"

namespace FBLIB {

// ============================================================================
// PoseSettle — coming to rest on a pose
// ============================================================================
//
// The end of a motion that curves (RAMSETE, pure pursuit, an arc, a
// boomerang): close to its target the robot drives what is left along its
// heading and turns to the final one. If, once it has come to rest, the target
// is off to the side by more than the tolerance (it slid in a bend, was
// shoved, or a localization fix moved the pose), driving along its heading
// can't get there. Then it turns in place to face the target (or to back onto
// it, once past it), drives there, and turns to the final heading again.
//
// It only aims at rest, and only drives once that turn has come to rest:
// turning on the spot while still rolling swings the robot round the point
// instead of onto it, and driving off mid-turn takes the turn's damping away.
//
// It does so only with the time for it before the motion's timeout, and when
// that runs short it goes back to its final heading first: a robot that is cut
// off on its way there faces somewhere else, which is worse than a miss.
//
// It turns on the spot with TURN_SPEED at most. On omni wheels a turn at full
// power slides the robot off the point it has just reached, by an inch and a
// half on 1239E's six-bar, and it would have to start over, for as long as the
// motion may take. And it aims TRIES times at most: a robot that still isn't
// there is held or shoved, and the motion ends Stopped or Stalled, with the
// miss it has.
//
// Rolling while it turns, it keeps to the motion's bend limit: it turns first
// and drives then. A motion that hands over with a long turn still to make
// says `there` (start()): then the robot drives to the point first and turns
// there, at rest. Turning on the way, it slid off by inches.
//
// It turns about a point that may not be its tracking centre (TurningPoint,
// Motion.hpp). So what it lines up with the target, and drives there, is that
// point: to where the turn to the final heading then leaves the tracking
// centre on the target. And it holds itself where it is as it turns to its
// target: a robot whose weight is ahead of that point is thrown forwards.
//
// The last inch and the last degrees: there a P output is smaller than the
// drive's static friction, and the robot would sit outside its tolerance
// until the motion ended Stopped. So while it is at rest there (as
// ExitConditions measures it, which a creep of a few degrees a second is
// too), the output on that axis grows by `push` a second, whatever the gains
// are, until the robot moves; inside the tolerance, or across the target, it
// starts over. It gives up at half of maxSpeed (a robot that doesn't move
// then is held).
// ============================================================================

class PoseSettle {
public:
    struct Options {
        float maxSpeed{127.0f};         // motor units
        float targetTolerance{1.0f};    // inches
        float headingTolerance{2.0f};   // degrees
        float push{100.0f};             // motor units per second (see above); 0 = never
        float maxLateralAccel{0.0f};    // in/s² sideways as it rolls and turns; 0 = no limit
    };

    static constexpr float TURN_SPEED = 70.0f;  // motor units
    static constexpr int TRIES = 4;

    /// Settle on `end`: its position, facing its theta. `there`: drive to it
    /// first, whichever way that is, and turn there.
    void start(const Pose& end, const Options& options, bool there = false);

    /// One control tick, with the errors, the proximity and the wheel travel
    /// still to go filled in
    MotionOutput update(const Pose& pose, float dt, const MotionContext& ctx);

    /// It is on its way to a target beside it, or has been: until the turn
    /// back is over the robot faces another way than it arrived
    bool corrected() const { return mTried > 0; }

private:
    enum class Phase {
        Aim,    // turning in place to face the target
        Drive,  // driving to it, holding the heading it was aimed with
        Turn    // driving what's left along the heading, turning to the final one
    };

    /// The push on one axis (see above)
    struct Push {
        float output{0.0f};  // motor units, >= 0: added toward the target
        float waited{0.0f};  // seconds the robot has been at rest, out of tolerance
        float sign{0.0f};    // which side of the target the error is on
    };
    float push(Push& state, float error, float tolerance, bool atRest, float dt);
    void aim(float along, const MotionContext& ctx);
    void turnBack(const MotionContext& ctx);

    Pose mEnd;
    Options mOptions;
    Phase mPhase{Phase::Turn};
    int mTried{0};
    bool mArriving{false};         // Drive: on its way there first (start())
    bool mBackwards{false};        // Aim/Drive: backing onto the target
    float mAiming{0.0f};           // Aim: for so long (seconds)
    float mHeading{0.0f};          // Drive: the heading it was aimed with
    float mAhead{0.0f};            // where it turns about, as it was when progress last started over
    bool mRestartProgress{false};  // a phase began: tell Chassis (MotionOutput)
    Push mDrivePush;               // the pushes along the heading
    Push mTurnPush;                //   and about it
    SpeedHold mHold;               // to turn under a low maxSpeed
};

}  // namespace FBLIB
