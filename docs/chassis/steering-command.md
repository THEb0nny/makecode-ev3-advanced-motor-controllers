# steeringCommand

Applies a non-blocking steering command to the chassis motors.

## Description

Converts a steering ratio `turnRatio` (`-200..200`) and speed `speed` (`-100..100`) into left and right motor powers and runs the motors in power-control mode (`setPower`).

## Signature

```sig
chassis.steeringCommand(0, 50)
```

## Parameters

* **turnRatio** (`number`): steering direction from `-200` to `200` (`> 0` turns right, `< 0` turns left, `0` drives straight).
* **speed** (`number`): driving power from `-100` to `100` percent.

## Example

```blocks
chassis.steeringCommand(25, 50)
```

## See also

[syncSteeringMovement](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/sync-steering-movement),
[stop](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/stop)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
