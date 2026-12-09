# getErrorSyncMotors

Computes the synchronization error between two chassis motors from their encoder readings and target speeds.

## Description

Calculates the mismatch between the left and right motors using the target speed ratio (`vRight * eLeft - vLeft * eRight`). The resulting error is passed into a PID controller to keep the chassis aligned.

## Signature

```sig
advmotctrls.getErrorSyncMotors(0, 0, 50, 50)
```

## Parameters

* **eLeft** (`number`): current left motor encoder value (in degrees/ticks).
* **eRight** (`number`): current right motor encoder value (in degrees/ticks).
* **vLeft** (`number`): target left motor speed (power).
* **vRight** (`number`): target right motor speed (power).

## Returns

* `number` — synchronization error value for the controller.

## Example

Compute the synchronization error:

```blocks
let error = advmotctrls.getErrorSyncMotors(0, 0, 50, 50)
```

## See also

[getPwrSyncMotors](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/advmotctrls/get-pwr-sync-motors),
[syncMovement](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/sync-movement)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
