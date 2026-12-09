# accOneEncCompute

Computes the current power for a single motor using the configured acceleration/deceleration profile.

## Description

Calculates the motor power at the current encoder value `enc` based on the parameters configured via `accOneEncConfig`.

## Signature

```sig
advmotctrls.accOneEncCompute(0)
```

## Parameters

* **enc** (`number`): current motor encoder value.

## Returns

* `AccelMotor` — an object containing `pwr` (computed power) and `isDone` (`true` once `totalValue` is reached).

## Example

```blocks
advmotctrls.accOneEncConfig(20, 60, 500, 150, 150, false)
let out = advmotctrls.accOneEncCompute(100)
```

## See also

[accOneEncConfig](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/advmotctrls/acc-one-enc-config)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
