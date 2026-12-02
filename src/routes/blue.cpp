#include "../movement.hpp"
#include "../helper_functions.hpp"
#include "auto_params.hpp"
#include "vex.h"

void blueAuto() {
    PIDDataSet TestPara={1.5,0.1,0.15};
    double side = 1;
    double h1 = side * AutoTurnAngle;
    double h2 = side * (AutoTurnAngle - AutoTurn2Angle);
    double h3 = side * (AutoTurnAngle - AutoTurn2Angle + AutoTurn3Angle);
    double liftStart = Lift.position(degrees);
    Clamp.set(false);
    wait(AutoCloseWaitMs, msec);
    MoveEncoderPID(TestPara, AutoFwd1Speed, AutoFwd1Dist, AutoFwd1Acc, 0, true);
    RunRoller2(AutoLiftPower);
    wait(AutoLiftMs, msec);
    Lift.stop(hold);
    double liftTop = Lift.position(degrees);
    MoveEncoderPID(TestPara, -AutoBackSpeed, AutoBackDist, AutoBackAcc, 0, true);
    Lift.setTimeout((int)(AutoDrop1Timeout * 1000), msec);
    Lift.spinToPosition(liftTop - (liftTop - liftStart) * AutoDrop1Ratio, degrees, AutoDrop1Speed, velocityUnits::pct);
    Lift.stop(hold);
    MoveEncoderPID(TestPara, AutoFwd2Speed, AutoFwd2Dist, AutoFwd2Acc, 0, true);
    wait(AutoLift2DelayMs, msec);
    RunRoller2(AutoLift2Power);
    wait(AutoLift2Ms, msec);
    Lift.stop(hold);
    TurnMaxTimePID(TestPara, h1, AutoTurnTime, true);
    MoveEncoderPID(TestPara, AutoFwd3Speed, AutoFwd3Dist, AutoFwd3Acc, h1, true, AutoFwd3StallStop);
    double fwd3Done = fabs(ChassisUpdate().Avg);
    Lift.setTimeout((int)(AutoFinalDropTimeout * 1000), msec);
    Lift.spinToPosition(liftStart, degrees, AutoFinalDropSpeed, velocityUnits::pct);
    Lift.stop(hold);
    Clamp.set(true);
    wait(AutoOpenWaitMs, msec);
    MoveEncoderPID(TestPara, -AutoBack2Speed, AutoBack2MatchFwd3 ? fmax(0, fwd3Done + AutoBack2Extra) : AutoBack2Dist, AutoBack2Acc, h1, true);
    TurnMaxTimePID(TestPara, h2, AutoTurn2Time, true);
    Clamp.set(true);
    MoveEncoderPID(TestPara, AutoFwd4Speed, AutoFwd4Dist, AutoFwd4Acc, h2, true, AutoFwd4StallStop);
    double fwd4Done = fabs(ChassisUpdate().Avg);
    Clamp.set(false);
    wait(AutoGrabWaitMs, msec);
    RunRoller2(AutoLift3Power);
    wait(AutoLift3Ms, msec);
    Lift.stop(hold);
    MoveEncoderPID(TestPara, -AutoBack3Speed, fmax(0, fwd4Done + AutoBack3Extra), AutoBack3Acc, h2, true);
    TurnMaxTimePID(TestPara, h3, AutoTurn3Time, true);
    MoveEncoderPID(TestPara, AutoFwd5Speed, AutoFwd5Dist, AutoFwd5Acc, h3, true, AutoFwd5StallStop);
    Lift.setTimeout((int)(AutoPlaceDropTimeout * 1000), msec);
    Lift.spinToPosition(liftStart, degrees, AutoPlaceDropSpeed, velocityUnits::pct);
    Lift.stop(hold);
    Clamp.set(true);
}
