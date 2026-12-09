# accTwoEncLinearMotionCompute

Computes the current power for straight-line two-motor motion with acceleration and deceleration.

## Description

Calculates the chassis power from the average absolute encoder reading `(Math.abs(eLeft) + Math.abs(eRight)) / 2` using the profile configured via `accTwoEncLinearMotionConfig`.

## Signature

```sig
advmotctrls.accTwoEncLinearMotionCompute(0, 0)
```

## Parameters

* **eLeft** (`number`): current left motor encoder value.
* **eRight** (`number`): current right motor encoder value.

## Returns

* `AccelMotor` — an object containing `pwr` and `isDone`.

## Example

```blocks
advmotctrls.accTwoEncLinearMotionConfig(20, 60, 15, 600, 150, 200, false)
let out = advmotctrls.accTwoEncLinearMotionCompute(100, 100)
```

## See also

[accTwoEncLinearMotionConfig](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/advmotctrls/acc-two-enc-linear-motion-config),
[syncLinearRampMovement](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/sync-linear-ramp-movement)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
