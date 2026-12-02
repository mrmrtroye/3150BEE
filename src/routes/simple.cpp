#include "../movement.hpp"
#include "../helper_functions.hpp"
#include "vex.h"

void simpleAuto() {
    PIDDataSet TestPara={1.5,0.1,0.15};
    Clamp.set(false);
    wait(200, msec);
    MoveEncoderPID(TestPara, 50, 3, 0.3, 0, true);
    RunRoller2(60);
    wait(500, msec);
    Lift.stop(hold);
    MoveEncoderPID(TestPara, -50, 6, 0.3, 0, true);
    RunRoller2(-60);
    wait(800, msec);
    RunRoller2(0);
    TurnMaxTimePID(TestPara, 90, 1, true);
}
