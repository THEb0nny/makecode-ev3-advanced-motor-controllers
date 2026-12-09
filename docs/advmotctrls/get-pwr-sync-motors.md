# getPwrSyncMotors

Computes adjusted left and right motor powers from the controller output.

## Description

Adjusts the target motor powers `vLeft` and `vRight` by the PID controller output `u` while preserving each motor's rotation direction.

## Signature

```sig
advmotctrls.getPwrSyncMotors(0, 50, 50)
```

## Parameters

* **u** (`number`): controller output value.
* **vLeft** (`number`): target left motor speed (power).
* **vRight** (`number`): target right motor speed (power).

## Returns

* `MotorsPower` — an object containing `pwrLeft` and `pwrRight`.

## Example

```blocks
let powers = advmotctrls.getPwrSyncMotors(5, 50, 50)
```

## See also

[getErrorSyncMotors](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/advmotctrls/get-error-sync-motors),
[syncMovement](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/sync-movement)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
