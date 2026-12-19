#pragma once
struct FastAccelStepper {
 int here=0,goal=0,speed=0;
 void advance(int ms){
   const int delta=std::max(1,ms*speed/1000);
   here+=std::clamp(goal-here,-delta,delta);
 }
 int moveTo(int p){goal=p;return 0;}
 int getCurrentPosition(){return here;}
 bool isRunning(){return goal!=here;}
 void setCurrentPosition(int n){here=goal=n;}
 void forceStopAndNewPosition(int n){setCurrentPosition(n);}
 void setDirectionPin(int,bool,int){} void stopMove(){goal=here;}
 int setSpeedInHz(int hz){speed=hz;return 0;} int setAcceleration(int){return 0;}
};
struct FastAccelStepperEngine{
 FastAccelStepper a[2]; void init(){} FastAccelStepper* stepperConnectToPin(int p){return &a[p==12];}
};
