[module1_physics_experiments.md](https://github.com/user-attachments/files/34605957/module1_physics_experiments.md)
# Module 1 — Pendulum Physics Experiments

## Overview

For Module 1, I created a pendulum model in MuJoCo and used a C++ simulation to investigate how gravity, damping, total mass, and mass distribution affect its motion. The pendulum consists of a capsule rod and a sphere belonging to the same rigid body, connected to the world by a hinge joint.

## Experimental Procedure

I initialized the pendulum at an angle of **0.5 radians** with an initial angular velocity of **0 radians per second**. Each simulation ran for **5 seconds** with a timestep of **0.002 seconds**, resulting in **2,500 simulation steps** per run.

During each simulation, I recorded simulation time, joint angle, and angular velocity in CSV files. I opened the data in LibreOffice Calc and created graphs to compare the pendulum's motion. For each experiment, I changed the parameter being tested while keeping the other relevant model settings the same.

For the repeatability experiment, I reset the simulation using `mj_resetData()`, restored the initial joint angle and velocity, and ran the simulation again. This allowed me to compare the resulting trajectories under identical initial conditions.

## Gravity Experiment

**Hypothesis:** Increasing gravity would make the pendulum oscillate faster.

**Parameter Changed:** Gravitational acceleration along the Z-axis.

**Values Tested:** 4.905, 9.81, and 19.62 m/s² (acting in the negative Z direction).

**Observation:** Increasing gravity caused the pendulum to complete oscillations more quickly, while decreasing gravity resulted in slower oscillations.

**Conclusion:** Stronger gravity increased the restoring torque and made the pendulum oscillate faster in the tested configurations.

## Damping Experiment

**Hypothesis:** Increasing damping would make the pendulum oscillate slower.

**Parameter Changed:** Joint damping coefficient.

**Values Tested:** 0, 0.05, and 0.5.

**Observation:** As the damping coefficient increased, the amplitude of the pendulum's oscillations decreased more quickly. With higher damping, the pendulum gradually settled near its equilibrium position.

**Conclusion:** Increasing the damping coefficient causes the pendulum to lose energy and reduces the amplitude of its oscillations over time. With enough damping, the pendulum eventually settles near its equilibrium position.

## Total-Mass Experiment

**Hypothesis:** Increasing the total mass would make the pendulum oscillate slower.

**Parameter Changed:** Total mass of the pendulum.

**Values Tested:** 0.5 kg and 1.0 kg.

**Observation:** The pendulum's oscillations stayed relatively the same when the total mass changed proportionally.

**Conclusion:** Increasing the total mass proportionally, while keeping the mass distribution and other relevant conditions the same, did not noticeably change the pendulum's oscillation frequency.

## Mass-Distribution Experiment

**Hypothesis:** Moving the mass upward, closer to the hinge, would cause the pendulum to oscillate slower.

**Parameter Changed:** Z coordinate of the sphere, in meters.

**Values Tested:** −0.3 m and −0.9 m.

**Observation:** When the sphere was located closer to the hinge, the pendulum completed more oscillations within the same amount of time compared with when the sphere was farther away.

**Conclusion:** Moving the sphere closer to the hinge caused the pendulum to oscillate faster in this experiment. This shows that changing the mass distribution affects the pendulum's rotational inertia and oscillation frequency.

## Experimental Evidence

I took screenshots of the graphs created in LibreOffice Calc to document the results of the experiments. The graphs show the joint angle and angular velocity over each five-second simulation.

- **Gravity:** The graphs showed faster oscillations at higher gravitational acceleration.
- **Damping:** The graphs showed that higher damping caused the oscillation amplitude to decrease more quickly.
- **Total mass:** The graphs showed approximately unchanged oscillation frequency when total mass increased proportionally.
- **Mass distribution:** The comparison showed more oscillations when the sphere was closer to the hinge (`z = −0.3 m`) than when it was farther away (`z = −0.9 m`).
- **Repeatability:** Running the simulation again after resetting the initial conditions produced matching trajectories.

The CSV files contain the time, angle, and angular-velocity data used to produce the graphs. The screenshots were collected separately; they are not embedded in this Markdown file.

## D7 — Free Response vs. Closed-Loop Control

The pendulum I built is a **free-response experiment** rather than a closed-loop control system because there is no controller taking in feedback and adjusting the pendulum's motion. Currently, the pendulum moves based on its initial conditions and the physical forces acting on it, such as gravity. No feedback controller actively applies corrective motor torque.

For example, if the pendulum swings past a desired angle, there is no controller attempting to prevent or correct that overshoot. To make it a closed-loop system, we would need to add an actuator at the hinge and use measurements such as joint angle and angular velocity as feedback. A controller could compare the current state with a desired state and apply corrective torque. If the pendulum were approaching the desired angle too quickly, the controller could apply **braking torque** to reduce overshooting.

## Summary

These experiments showed that gravity, damping, and mass distribution affect a pendulum's motion in different ways. Increasing gravity made the pendulum oscillate faster, increasing damping reduced the amplitude over time, and moving the sphere closer to the hinge increased the observed oscillation frequency. Proportionally increasing the total mass did not noticeably change the frequency in the tested setup. The simulation also demonstrated repeatable free-response behavior when restarted from the same conditions.
