# setSyncRegulatorGains

Sets the PID controller gains for chassis motor synchronization.

## Description

Configures the proportional (`Kp`), integral (`Ki`), derivative (`Kd`) gains and an optional derivative filter coefficient (`Kf`) for motor synchronization. Negative values are converted to their absolute value.

## Signature

```sig
chassis.setSyncRegulatorGains(0.03, 0, 0.5, 0)
```

## Parameters

* **Kp** (`number`): proportional gain.
* **Ki** (`number`): integral gain.
* **Kd** (`number`): derivative gain.
* **Kf** (`number`, optional): derivative filter coefficient.

## Example

```blocks
chassis.setSyncRegulatorGains(0.03, 0, 0.5, 0)
```

## See also

[syncMovement](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/sync-movement),
[syncLinearRampMovement](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/sync-linear-ramp-movement)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
