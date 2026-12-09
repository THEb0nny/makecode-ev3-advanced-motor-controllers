# syncLinearRampMovement

Runs straight-line synchronized chassis movement with smooth parabolic acceleration and deceleration.

## Description

Drives straight for `totalValue` encoder ticks with parabolic acceleration (`vStart` → `vMax` over `accelValue`), cruise, and parabolic deceleration (`vMax` → `vFinish` over `decelValue`), keeping the chassis aligned via the synchronization PID controller. Positive `totalValue` drives forward; negative drives backward. Stops with `Braking.Hold` upon completion.

## Signature

```sig
chassis.syncLinearRampMovement(20, 50, 10, 300, 50, 100)
```

## Parameters

* **vStart** (`number`): starting motor power in percent (absolute value is used).
* **vMax** (`number`): maximum motor power in percent (absolute value is used).
* **vFinish** (`number`): finishing motor power in percent (absolute value is used).
* **totalValue** (`number`): total distance in encoder ticks (sign sets direction).
* **accelValue** (`number`): acceleration distance in encoder ticks (absolute value is used).
* **decelValue** (`number`): deceleration distance in encoder ticks (absolute value is used).

## Example

```blocks
chassis.syncLinearRampMovement(20, 70, 15, 720, 150, 200)
```

## See also

[syncMovement](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/sync-movement),
[accTwoEncLinearMotionConfig](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/advmotctrls/acc-two-enc-linear-motion-config)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
