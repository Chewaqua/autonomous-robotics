#ifndef ROBOTICS_MODEL_INSPECTION_HPP
#define ROBOTICS_MODEL_INSPECTION_HPP

#include <mujoco/mujoco.h>
#include <iosfwd>


int checkedHingeId(const mjModel& model, const char* name);
void writeModelInventory(std::ostream& out, const mjModel& model,
                         const mjData& data, const char* hingeName);
#endif
