# accOneEncConfig

Configures a parabolic acceleration and deceleration profile for a single motor.

## Description

Sets the starting/ending power, maximum power, acceleration distance, deceleration distance, and total distance for subsequent step-by-step computation with `accOneEncCompute`.

## Signature

```sig
advmotctrls.accOneEncConfig(20, 50, 500, 150, 150, false)
```

## Parameters

* **minPwr** (`number`): starting/finishing motor power in percent.
* **maxPwr** (`number`): maximum motor power in percent.
* **totalValue** (`number`): total rotation distance (in encoder ticks).
* **accelValue** (`number`): acceleration phase distance (in encoder ticks).
* **decelValue** (`number`): deceleration phase distance (in encoder ticks).
* **isNeg** (`boolean`): `true` for reverse rotation, `false` for forward.

## Example

```blocks
advmotctrls.accOneEncConfig(20, 60, 500, 150, 150, false)
```

## See also

[accOneEncCompute](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/advmotctrls/acc-one-enc-compute)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
