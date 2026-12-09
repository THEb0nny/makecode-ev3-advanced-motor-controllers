# setMotors

Assigns the left and right motors of the chassis and configures their inversion.

## Description

Binds the left and right motor instances to the chassis, applies motor direction inversion, and automatically sets `motors.motorMaxRPM` (`250` if both motors are Medium motors, `170` otherwise). The left and right motors cannot reference the same port.

## Signature

```sig
chassis.setMotors(motors.largeB, motors.largeC, false, false)
```

## Parameters

* **newLeftMotors** (`motors.Motor`): left motor of the chassis (e.g., `motors.largeB`).
* **newRightMotors** (`motors.Motor`): right motor of the chassis (e.g., `motors.largeC`).
* **setLeftMotReverse** (`boolean`): reverse left motor direction.
* **setRightMotReverse** (`boolean`): reverse right motor direction.

## Example

```blocks
chassis.setMotors(motors.largeB, motors.largeC, false, false)
```

## See also

[setSyncRegulatorGains](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/set-sync-regulator-gains),
[setWheelDiametr](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/set-wheel-diametr)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
