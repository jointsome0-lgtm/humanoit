# Balance (Feet → Test motion)

This is an isolated experiment with a free base, not a pose generator for saved clips. It reads the current fitted skeleton. It does not need a motion, an anatomy pack or any downloaded motion data.

- Try **Walk**, **Run**, or **Heel raise**, with **Carried mass** at 10 kg. Changing an initial condition restarts just the trial. The payload is attached relative to the hips; a positive forward offset puts it in front of the body.
- In **Side** view the green marks show support; the gold point is cargo and the white dot is the centre of mass. The strip below shows the last three seconds of total vertical support. The dashed line is the weight of the body and load, not a target during impact or flight.
- Pause and press **Push +X** to give a single lateral impulse. **1 tick** advances 1/120 s. Try **Cut signals** for the right calf or both legs. The cut stops new excitation, not stored tendon tension. Falling is possible. **Restart** resets the trial. Close it to return to the unmodified editor.

## What is being solved?

1. The plant has a six-coordinate base and eight hinge coordinates per side. It integrates generalized momentum under gravity, passive joint resistance, an optional external impulse, 40 tensile actuators and six unilateral contact pads per foot. It never advances the pelvis by writing a desired transform.
2. The controller estimates support and swing from the current state. A small least-squares system requests effort; bounded recruitment and activation dynamics turn that request into muscle tension. Contact in the plant, not the predicted wrench, supplies support. The displayed value integrates both 240 Hz substeps. No readout filter adds a force after touchdown.
3. The rig adapter converts solved link orientations to local joint rotations, then skins the fitted mesh. Detail in the mesh is not a second collision solver.

At the start of a run, the controller estimates the knee moment needed for the planned support pulse. It uses the initial bend and the nominal extensor capacity of the limiting leg, not a body-mass cutoff. When needed it spreads the same target impulse over up to 235.2 ms instead of 224 ms. This leaves room for swing without making a heavier body stronger. A carried load also shifts the height goal by the difference between the combined and unladen centres of mass.

The run height target uses the initial unladen centre of mass relative to the hips, not a fixed ratio of trunk to leg length. Heel raise transfers weight towards the ball before lifting and leaves room on the fitted forefoot for balance corrections. These are controller targets, not constraints on the body.

During the last 55 mm of approach, a rapidly descending heel on a nearly extended leg recruits hip and knee flexors together. This lets the knee bend without pulling the foot as far back. The response fades as support takes over. Actual contact timing still comes from the pads, and the runner can still fall.

The synthetic tests reproduce a trajectory by replaying only the excitation vectors in a fresh plant, with the same initial conditions and impulse. Run `node --test tests/dynamics/muscle-drive.test.mjs` without local assets.

## Limits

Segment fractions and radii use the anthropometric conventions of D. A. Winter, *Biomechanics and Motor Control of Human Movement*, fourth edition, table 4.1. The remaining dimensions, paths and gains are approximations. The whole trunk moves as one segment, arms are reduced, each forefoot has one hinge, and ground is flat. No full mesh collisions, individual physiological calibration, clinical predictions or guarantee of stable gait. Short impact peaks and slip are possible. This preview does not bake, save or alter the authored animation.
