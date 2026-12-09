# syncSteeringMovement

Runs synchronized chassis movement using a steering ratio and speed.

## Description

Computes left and right motor powers from `turnRatio` and `speed`, then executes synchronized movement via `syncMovement`.

## Signature

```sig
chassis.syncSteeringMovement(0, 50, 500, MoveUnit.Degrees, MotionBraking.Hold)
```

## Parameters

* **turnRatio** (`number`): steering direction from `-200` to `200` (`> 0` turns right, `< 0` turns left, `0` drives straight).
* **speed** (`number`): driving speed (power) from `-100` to `100` percent.
* **value** (`number`): distance or duration value (`> 0`).
* **unit** (`MoveUnit`): measurement unit (`Rotations`, `Degrees`, `Seconds`, `MilliSeconds`).
* **braking** (`MotionBraking`): completion mode (`Hold`, `Coast`, `Continue`).

## Example

```blocks
chassis.syncSteeringMovement(0, 60, 2, MoveUnit.Rotations, MotionBraking.Hold)
```

## See also

[syncMovement](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/sync-movement),
[steeringCommand](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/steering-command)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
