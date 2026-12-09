# accTwoEncComplexMotionCompute

Computes powers for two motors with different maximum speeds.

## Description

Independently computes the current left and right motor powers from their encoder values using the configuration set by `accTwoEncComplexMotionConfig`.

## Signature

```sig
advmotctrls.accTwoEncComplexMotionCompute(0, 0)
```

## Parameters

* **eLeft** (`number`): current left motor encoder value.
* **eRight** (`number`): current right motor encoder value.

## Returns

* `AccelMotors` — an object containing `pwrLeft`, `pwrRight`, `isDoneLeft`, and `isDoneRight`.

## Example

```blocks
advmotctrls.accTwoEncComplexMotionConfig(20, 50, 75, 20, 500, 100, 150, false, false)
let out = advmotctrls.accTwoEncComplexMotionCompute(50, 75)
```

## See also

[accTwoEncComplexMotionConfig](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/advmotctrls/acc-two-enc-complex-motion-config)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
