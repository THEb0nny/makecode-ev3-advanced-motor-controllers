# syncMovement

Runs synchronized chassis movement with target powers for the left and right motors.

## Description

Drives the motors at `vLeft` and `vRight` while maintaining their speed ratio via the synchronization PID controller (`pidChassisSync`) until the target rotation or duration `value` is reached. Direction is controlled by the signs of `vLeft` and `vRight`; passing `value <= 0` stops the chassis.

## Signature

```sig
chassis.syncMovement(50, 50, 500, MoveUnit.Degrees, MotionBraking.Hold)
```

## Parameters

* **vLeft** (`number`): left motor power (`-100..100`).
* **vRight** (`number`): right motor power (`-100..100`).
* **value** (`number`): distance or duration value (`> 0`).
* **unit** (`MoveUnit`): measurement unit (`Rotations`, `Degrees`, `Seconds`, `MilliSeconds`).
* **braking** (`MotionBraking`): completion mode (`Hold`, `Coast`, `Continue`).

## Example

```blocks
chassis.syncMovement(50, 50, 360, MoveUnit.Degrees, MotionBraking.Hold)
```

## See also

[syncSteeringMovement](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/sync-steering-movement),
[syncLinearRampMovement](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/sync-linear-ramp-movement)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
