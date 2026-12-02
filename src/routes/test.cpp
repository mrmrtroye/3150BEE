#include "../movement.hpp"
#include "../helper_functions.hpp"
#include "vex.h"
//PID Straight and turn arguments:
// MoveEncoderPID(TestPara, motor speed, encoder travel distance (inches), time to full speed(sec), relative heading(to starting position), braking?)
// TurnMaxTimePID(TestPara, Desired Heading -180 to 180, time out to calculate turn, Braking?)
// MoveTimePID(TestPara, motor speed, time traveled (sec), time to full speed, heading, false);

void test() {
    /*
    // declare initial conditions
    //PIDDataSet TestPara={4,0.1,0.2};
    PIDDataSet TestPara={1.5,0.1,0.15};
    Clamp.set(false);
    wait(200,msec);
    MoveEncoderPID(TestPara, 50, 8, 1,0,true);
    TurnMaxTimePID(TestPara, 90, 1,true);
    MoveEncoderPID(TestPara, 25, 12, 2,90,true);
    RunRoller2(60);
    wait(1000,msec);
    RunRoller2(0);
    Clamp.set(true);
    wait(200,msec);
    RunRoller2(-60);
    wait(1500,msec);
    RunRoller2(0);
    MoveEncoderPID(TestPara, -25, 12, 1,90,true);
    TurnMaxTimePID(TestPara, 90, 1,true);
    MoveEncoderPID(TestPara, 100, 16, 2,180,true);
    Clamp.set(false);
    */
    


    // MoveEncoderPID(TestPara, 30, 10, 0.4,0,true);
    // Clamp.set(false);
    // wait(200,msec);
    // MoveEncoderPID(TestPara, 100, 0.2, 0.4,0, true);
    // Tilt.set(false);
    // MoveEncoderPID(TestPara, 100, 5, 0.4, 0, true);
    // TurnMaxTimePID(TestPara, -100, 0.9, true);
    // RunRoller(-100);
    // //wait(1000,msec);
    // MoveEncoderPID(TestPara, -100, 24, 0.5, -100, true);
    // TurnMaxTimePID(TestPara, 40, 0.9, true);
    // Pistake.set(true);
    // MoveEncoderPID(TestPara, -100, 60, 0.4, 40, true);
    // Pistake.set(false);
    /*MoveEncoderPID(TestPara, 100 , 65 ,0.4,0,true);
    TurnMaxTimePID(TestPara, 90, 0.4, true);
    MoveEncoderPID(TestPara, 100 , 50 ,0.4,90,true);
    wait(1000,msec);
    MoveEncoderPID(TestPara, -100 , 90 ,0.4,90,true);
        MoveEncoderPID(TestPara, -100 , 90 ,0.4,0,true);*/

    // // moves forward
    // MoveEncoderPID(TestPara, -100 , 24 ,0.2,0,true);
    // // turns to 90 degrees, 0.4s for calculations, brake when heading reached
    // TurnMaxTimePID(TestPara, 90, 0.4, true);
    // // Move backwards at 80 power, 10 inches, 0.2s to max speed, 
    // MoveEncoderPID(TestPara, 80 , 10 ,0.2,90,true);
    // // Turn to 60 degrees, 0.4s for calculations, braking
    // TurnMaxTimePID(TestPara, 0, 0.4, true);
    // // Move foward at 50 power, for 10 inches, 0.2 to accelerate to max speed, absolute heading, braking
    // MoveEncoderPID(TestPara, -50 , 10 ,0.2,60,true);

    //MoveEncoderPID(TestPara, 100 , 560 ,0.2,0,true);
}
void test2(){  
    /*
     PIDDataSet TestPara={1.5,0.1,0.15};
     PIDDataSet Tuning={2.4,0.0,0.21};
     // speed
    TurnMaxTimePID(Tuning, 90, 3.0,true);
    TurnMaxTimePID(Tuning, 180, 3.0,true);
    TurnMaxTimePID(Tuning, -90, 3.0,true);
    TurnMaxTimePID(Tuning, 90, 3.0,true);
    */
}

// MoveTimePID(TestPara, motor speed, time traveled (sec), time to full speed, heading, false);

void toggle(){  //driver statiomn side auto
    PIDDataSet TestPara={1.5,0.1,0.15};
    Clamp.set(false);
    RunRoller(100);//lift up
    //MoveEncoderPID(TestPara, 50, 5, 0.6, 0, true);
    wait(500,msec);
    RunRoller(0); 
    MoveTimePID(TestPara, 80, 0.2,0.2, 0, true);//drive back to do toggle

    RunRoller(-100); //lift down
    wait(500,msec);
    RunRoller(0);

    MoveEncoderPID(TestPara, 80, 12, 0.6, 0, true);//drive forward to do toggle
    // wait(1500,msec); 
    // RunRoller(0);
    // wait(500,msec);
    // RunRoller(-10);
    //MoveEncoderPID(TestPara, 100, 8.5, 0.6, 0, true);
    TurnMaxTimePID(TestPara, 90, 1, true);
    RunRoller(20);//lift up slightly
    MoveEncoderPID(TestPara, 50, 20, 0.6, 90, true);//drive into goal
    wait(300,msec);
    RunRoller(0);
    RunRoller(-40);//lower to goal
    wait(500,msec);
    RunRoller(0);
    wait(300,msec);
    MoveEncoderPID(TestPara, -50, 1, 0.6, 90, true);//align with goal
    Clamp.set(true);//score 1st preload (1st pin)
    wait(300,msec);
    MoveEncoderPID(TestPara, -50, 2, 0.3, 90, true);
    TurnMaxTimePID(TestPara, 0, 1, true);
    MoveEncoderPID(TestPara, 100, 24, 0.6, 0, true);
    TurnMaxTimePID(TestPara, 90, 1, true);
    MoveEncoderPID(TestPara, 50, 2, 0.3, 90, true);
    Clamp.set(false);
    wait(300,msec);
    MoveEncoderPID(TestPara, -50, 2, 0.3, 90, true);
    TurnMaxTimePID(TestPara, 180, 1, true);
    MoveEncoderPID(TestPara, 100, 24, 0.6, 180, true);
    TurnMaxTimePID(TestPara, 90, 1, true);
    RunRoller(20);
    wait(500,msec);
    RunRoller(0);
    MoveEncoderPID(TestPara, 50, 3, 0.3, 90, true);
    Clamp.set(true);





    /*
    RunRoller(0);
    wait(300,msec);
    RunRoller(40);
    wait(300,msec);
    RunRoller(0); 
    MoveEncoderPID(TestPara, -50, 12, 0.6, 0, true);
    RunRoller(-90); 
    wait(300,msec);
    RunRoller(0);
    MoveEncoderPID(TestPara, 100, 12, 0.6, 0, true);
    TurnMaxTimePID(TestPara, 90, 1, true);
    MoveEncoderPID(TestPara, 100, 13, 0.6, 0, true);
    */
    


    
   
    /*
    wait(500,msec);
    MoveEncoderPID(TestPara, 100, 9.25, 0.6, 0, true);
    TurnMaxTimePID(TestPara, 90, 1,true);
    Clamp.set(true);
    RunRoller2(30);
    wait(300,msec);
    RunRoller2(0);
    //MoveTimePID(TestPara, -100, 0.3, 0.3, 90, true);
    MoveEncoderPID(TestPara, 50, 4.7, 0.3,90,true);
    wait(500,msec);
    Clamp.set(false);
    wait(200,msec);
    MoveEncoderPID(TestPara, -50, 4.25, 0.3,90,true);
    */

}

void test4(){  
    PIDDataSet TestPara={1.5,0.1,0.15};
    RunRoller2(-80);
    wait(1000,msec);
    RunRoller2(0);
    MoveTimePID(TestPara, -100, 0.3, 0.3, 0, true);
    MoveTimePID(TestPara, 100, 0.4, 0.3, 0, true);
    MoveTimePID(TestPara, -100, 0.3, 0.3, 0, true);

}