# setBrakeSettleTime

Sets the default settle time after stopping the chassis in milliseconds.

## Description

Configures the default pause executed after `chassis.stop` so the robot comes to a complete rest before the next maneuver. Negative values are converted to their absolute value.

## Signature

```sig
chassis.setBrakeSettleTime(50)
```

## Parameters

* **settleTime** (`number`): settle time in ms (default `50`).

## Example

```blocks
chassis.setBrakeSettleTime(100)
```

## See also

[stop](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/stop)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
