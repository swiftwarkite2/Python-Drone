# Planar VTOL Drone Control (PD) in Python

Simulation of a two-rotor planar VTOL drone that tracks altitude and lateral position targets, written for my feedback control course (EE 404, University of Portland).

## What it does
- **Altitude control:** a PD loop sets total rotor thrust around the equilibrium (hover) force. Gains come from pole placement with a 2 s rise time and a damping ratio of 0.707.
- **Lateral control (successive loop closure):**
  - **Inner loop:** PD control of the roll angle θ (0.2 s rise time, damping ratio 0.707) produces a torque.
  - **Outer loop:** PD control of lateral position z produces the roll-angle command for the inner loop. It is 10× slower than the inner loop, so the two loops don't interfere.
- **Rotor mixing:** total force and torque are converted into left and right rotor forces, with saturation limits on each.
- **Simulation:** the drone tracks a square-wave altitude target and a sine-wave lateral target. A live animation and plots show position, angle, force and torque.

## Model parameters
Center body mass 1.0 kg; two 0.25 kg rotors 0.3 m from center; body inertia 0.0042 kg·m²; drag 0.1 kg/s; maximum rotor force 10 N.

## Files
| File | Purpose |
|---|---|
| `VTOLParam.py` | Physical parameters, saturation limits, mixing matrix |
| `VTOLDynamics.py` | Drone equations of motion |
| `ctrlPD_IO.py` | Altitude, inner-loop and outer-loop PD controllers |
| `hw08_planar_vtolSim_good.py` | Main simulation, **run this file** |
| `signalGenerator.py`, `dataPlotter.py`, `VTOLAnimation.py` | Reference signals, plots and animation |

## How to run
```
pip install numpy matplotlib
python hw08_planar_vtolSim_good.py
```

## Credits
Based on the course template from *Introduction to Feedback Control using Design Studies* by Beard, McLain, Peterson and Killpack, and the BYU controlbook repository (https://github.com/byu-controlbook/controlbook_public). I entered the model parameters and designed the controller gains, the successive-loop structure and the reference signals.
