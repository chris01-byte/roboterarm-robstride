# homemy_gripper

Sensorless grip-force feedback and grasp check for the 85 mm two-finger gripper
([`hardware/gripper/85mm-xl330`](../../hardware/gripper/85mm-xl330/README.md)): DYNAMIXEL
XL330-M077-T, Tr8x2 lead screw, no extra sensors. Contract:
[`contracts/hardware/gripper-force-feedback.md`](../../contracts/hardware/gripper-force-feedback.md).

Owner: HomeMy manipulation integration (gripper).
Real-hardware impact: moves the gripper fingers and can squeeze up to about 30 N per finger.
Default path: simulation (`sim`) and motorless unit tests.

## What it does

The servo runs in current-based position mode: goal position "closed", goal current =
grip-force limit. When the fingers stop, the driver decides:

| Servo stopped | Current | State |
| --- | --- | --- |
| before the pads meet | at the limit | `grasped`: opening from the encoder, force estimated from the current |
| with the pads touching | any | `empty` |
| before the pads meet | well below the limit | `error` (jammed) |
| closing further while holding | any | `lost` |

After grasping the goal current drops to a hold current (150 mA). The self-locking screw
keeps the grip, so the servo stays cool. The reported force is the value at the moment of
grasping. Hardware errors and temperature at or above 65 C switch the torque off.

The XL330 reports its supply-side current. The default force model treats the stalled
motor accordingly (torque grows with the square root of the reported current). This is an
assumption until a calibration with a kitchen scale replaces it with measured points.

## Layout

| Module | Purpose |
| --- | --- |
| `kinematics.py` | linkage model, encoder pulses to opening (values from `greifer_modell.py`) |
| `force_model.py` | current to force per finger, calibration table |
| `gripper.py` | referencing, grasp check, monitoring (`GripStatus` mirrors `control_msgs/GripperCommand`) |
| `backend.py` | narrow servo adapter; `DynamixelBackend` for Protocol 2.0 |
| `sim.py` | simulated servo, linkage, objects and end stop |
| `calibrate.py` | calibration with a scale between the pads |
| `cli.py` | German command line (`python -m homemy_gripper ...`) |

## Use

Motorless:

```sh
cd src/homemy_gripper
python -m pytest -q test
python -m homemy_gripper sim --kraft 10 --objekt 40
```

Real gripper (needs `pip install dynamixel-sdk`, U2D2 or OpenRB-150, 5 V with at least 2 A,
and a person at the gripper; every motion command asks for `ja`). Follow the stages in the
contract:

```sh
python -m homemy_gripper status --port /dev/ttyUSB0                   # G1, no motion
python -m homemy_gripper richtung --port /dev/ttyUSB0                 # G2, prints --richtung
python -m homemy_gripper referenz --port /dev/ttyUSB0 --richtung 1    # G3
python -m homemy_gripper kalibrieren --port /dev/ttyUSB0 --richtung 1 # G4, kitchen scale
python -m homemy_gripper greifen --port /dev/ttyUSB0 --richtung 1 --kraft 10   # G5
```

The calibration is stored in `~/.config/homemy/greifer_kalibrierung.json` (local, not in
the repository) and used automatically when present.

## Limits

- The servo's multi-turn position resets at power-up: reference after every power cycle.
- A wrong `--richtung` cannot be detected by software (pads and end stop are both hard
  ends of the same stroke). The command line therefore asks after referencing whether the
  gripper stands wide open.
- External loads that change after grasping are not seen (self-locking screw), by design.
- No ROS node yet; `GripStatus` already maps onto `control_msgs/action/GripperCommand`.
- The package license field says "All rights reserved" because the repository has no
  license file yet.
