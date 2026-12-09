# accTwoEncLinearMotionConfig

Configures a linear parabolic acceleration and deceleration profile for a two-motor chassis.

## Description

Sets starting, maximum, and finishing powers along with acceleration, deceleration, and total travel distances for straight-line chassis motion. Used together with `accTwoEncLinearMotionCompute`.

## Signature

```sig
advmotctrls.accTwoEncLinearMotionConfig(20, 50, 20, 500, 150, 150, false)
```

## Parameters

* **startPwr** (`number`): starting speed (power) in percent.
* **maxPwr** (`number`): maximum speed (power) in percent.
* **endPwr** (`number`): finishing speed (power) during deceleration in percent.
* **totalValue** (`number`): total travel distance (in encoder ticks).
* **accelValue** (`number`): acceleration distance (in encoder ticks).
* **decelValue** (`number`): deceleration distance (in encoder ticks).
* **isNeg** (`boolean`): `true` for reverse motion, `false` for forward.

## Example

```blocks
advmotctrls.accTwoEncLinearMotionConfig(20, 60, 15, 600, 150, 200, false)
```

## See also

[accTwoEncLinearMotionCompute](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/advmotctrls/acc-two-enc-linear-motion-compute),
[syncLinearRampMovement](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/sync-linear-ramp-movement)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
