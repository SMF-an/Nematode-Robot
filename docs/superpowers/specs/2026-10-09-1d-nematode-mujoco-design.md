# 1D Nematode MuJoCo prototype design

## Goal

Create a first interactive MuJoCo model for the project's single-axis nematode-inspired robot, using the supplied 1D STL assets and the referenced build guide. The first model is for visual and qualitative dynamics exploration; it is not a calibrated hardware replica.

## Structure

- Model ten modules with independently actuated yaw joints, with the first and last modules using half-length end frames, following the guide's ten aligned servos and shorter head and tail frames.
- Load the supplied 1D STL parts as display geometry, scale millimetres to metres, and rotate CAD +Y-up into MuJoCo +Z-up.
- Use one simplified box per module for ground contact and inertia. Keep visual meshes out of collision detection.
- Add two passive rollers to each actuated module (20 total) to approximate the paired bearing wheels described by the guide.
- Drive the joints with a configurable sinusoidal traveling wave in a Python viewer loop.

## Tunable assumptions

The initial link pitch (75 mm), link mass (150 g), roller dimensions, contact friction, servo limits and gait are estimates. The source guide reports MG996R servos and explains the importance of directional ground interaction, but does not provide the assembled dimensions or physical parameters needed for calibration.

## Acceptance

The model generator should emit a standalone MJCF file referencing the existing STL directory. The runner should load that MJCF, open the official MuJoCo passive viewer, and update ten position-servo targets over time. Physical travel distance and speed are out of scope until measured mass, geometry, motor and surface parameters are available.
