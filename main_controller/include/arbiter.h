#pragma once
enum Owner { IDLE, TIMELAPSE_PATROL, AUTO_SPRAY, MANUAL, CALIBRATION, ESTOP };
Owner owner = IDLE;
const char *const ownerName[] = {"IDLE","TIMELAPSE_PATROL","AUTO_SPRAY","MANUAL","CALIBRATION","ESTOP"};
