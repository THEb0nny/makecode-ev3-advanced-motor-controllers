# accTwoEncComplexMotionConfig

Configures parabolic acceleration and deceleration profiles for two motors with different maximum speeds.

## Description

Scales profile parameters proportionally to the ratio between the left and right motors' maximum speeds. Suitable for arc driving and turns (including single-wheel pivot turns when one motor's max speed is `0`).

## Signature

```sig
advmotctrls.accTwoEncComplexMotionConfig(20, 50, 75, 20, 500, 100, 150, false, false)
```

## Parameters

* **startingPwr** (`number`): base starting speed (power) in percent.
* **maxPwrLeft** (`number`): left motor maximum speed in percent.
* **maxPwrRight** (`number`): right motor maximum speed in percent.
* **finishingPwr** (`number`): base finishing speed during deceleration in percent.
* **totalValue** (`number`): base total distance (in encoder ticks).
* **accelValue** (`number`): base acceleration distance (in encoder ticks).
* **decelValue** (`number`): base deceleration distance (in encoder ticks).
* **isNegLeft** (`boolean`): reverse direction for the left motor.
* **isNegRight** (`boolean`): reverse direction for the right motor.

## Example

```blocks
advmotctrls.accTwoEncComplexMotionConfig(20, 50, 75, 20, 500, 100, 150, false, false)
```

## See also

[accTwoEncComplexMotionCompute](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/advmotctrls/acc-two-enc-complex-motion-compute)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
