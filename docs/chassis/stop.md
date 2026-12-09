# stop

Stops both chassis motors with the specified braking mode and settle delay.

## Description

Applies the braking mode (if `setBrake` is provided), stops the left and right motors simultaneously, and pauses for `settleTime` milliseconds (or the default from `setBrakeSettleTime`).

## Signature

```sig
chassis.stop(Braking.Hold, 100)
```

## Parameters

* **setBrake** (`Braking`, optional): braking mode:
  * `Braking.Hold` — active brake with position hold;
  * `Braking.Coast` — coast to a stop.
* **settleTime** (`number`, optional): settle time after stopping in ms.

## Example

```blocks
chassis.stop(Braking.Hold, 50)
```

## See also

[setBrakeSettleTime](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/set-brake-settle-time)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
