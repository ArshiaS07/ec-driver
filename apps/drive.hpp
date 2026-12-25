// The part of ec-move and ec-play in which the arm moves.
#pragma once

#include <ec-driver/robot.hpp>
#include <ec-protocol/motion.hpp>

#include <vector>

namespace ec::apps {

/// Asks the person, unless `yes` says it already, and lets the arm do the motions one after the
/// other. The servos go on before the first one, and off after the last one or when something goes
/// wrong. Ctrl-C stops the arm. The screen shows what happens. An exception says why the arm did not
/// come to the end.
void drive(Robot& robot, const std::vector<Motion>& motions, bool yes);

}  // namespace ec::apps
