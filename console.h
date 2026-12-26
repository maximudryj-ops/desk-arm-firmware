#pragma once
// Typed commands, for setup and calibration. In Home Assistant they go in the
// "Command" box; in the simulator, in the command line. Answers go to the log
// and start with OK or ERR. 'help' lists them all.
#include "robot.h"

namespace deskarm {

void runCommand(Robot &robot, const char *line);

}  // namespace deskarm
