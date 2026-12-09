# Advanced Motor Controllers Extension for BrickCode (MakeCode) EV3

Extension (`adv-motor-controllers`) for LEGO MINDSTORMS EV3 in BrickCode (Microsoft MakeCode), implementing motor synchronization and parabolic acceleration/deceleration profiles based on the algorithm part of the [OFDL Advanced Motor Controller Block](https://github.com/ofdl-robotics-tw/EV3-CLEV3R-Modules/blob/main/Mods/AdvMtCtrls.bpm) (v1.1).

## Implemented Features

### 1. Low-Level Controllers (`advmotctrls` in `adv_mot_ctrls.ts`)
- **Speed-ratio motor synchronization**:
  - `getErrorSyncMotors(eLeft, eRight, vLeft, vRight)` — computes encoder synchronization error `vRight * eLeft - vLeft * eRight`.
  - `getPwrSyncMotors(u, vLeft, vRight)` — applies PID controller output `u` to adjust left and right motor powers while preserving direction.
- **Single-motor parabolic ramp**:
  - `accOneEncConfig(...)` / `accOneEncCompute(enc)` — configures and computes a parabolic acceleration/deceleration power profile for one motor.
- **Two-motor linear parabolic ramp**:
  - `accTwoEncLinearMotionConfig(...)` / `accTwoEncLinearMotionCompute(eLeft, eRight)` — configures and computes a parabolic ramp profile (`startPwr` → `maxPwr` → `endPwr`) using the average encoder distance of both motors.
- **Two-motor complex/asymmetric parabolic ramp**:
  - `accTwoEncComplexMotionConfig(...)` / `accTwoEncComplexMotionCompute(eLeft, eRight)` — scales and computes independent parabolic profiles for two motors with different target max speeds (`maxPwrLeft`, `maxPwrRight`), including zero-speed handling for single-wheel pivot turns.

### 2. Differential Drive Chassis (`chassis` in `chassis.ts`)
- **Configuration**:
  - `setMotors(newLeftMotors, newRightMotors, setLeftMotReverse, setRightMotReverse)` — binds left/right motors, sets inversion, and updates `motors.motorMaxRPM` (`250` for two Medium motors, `170` otherwise).
  - `setSpeedRegulated(regulated)` — toggles firmware-level speed regulation.
  - `setBrakeSettleTime(settleTime)` — sets post-stop settle delay in ms.
  - `setSyncRegulatorGains(Kp, Ki, Kd, Kf?)` — sets PID + derivative filter gains for `pidChassisSync` (`automation.PIDController`).
  - `setWheelDiametr(diametr)` / `getWheelDiametr()` — sets/gets wheel diameter in mm.
  - `setBaseLength(length)` / `getBaseLength()` — sets/gets wheelbase width in mm.
- **Direct Control & Braking**:
  - `setBrake(hold)` / `stop(setBrake?, settleTime?)` — applies `Braking.Hold` or `Braking.Coast` and stops both motors.
  - `setSpeed(speedLeft, speedRight)` / `setPower(speedLeft, speedRight)` — runs motors with or without firmware speed regulation.
  - `getSpeedsAtSteering(turnRatio, speed)` / `steeringCommand(turnRatio, speed)` — converts steering ratio (`-200..200`) and speed (`-100..100`) into motor powers.
- **Synchronized Movement**:
  - `syncMovement(vLeft, vRight, value, unit, braking)` — PID-synchronized movement by `MoveUnit` (`Rotations`, `Degrees`, `Seconds`, `MilliSeconds`) with `MotionBraking` (`Hold`, `Coast`, `Continue`).
  - `syncSteeringMovement(turnRatio, speed, value, unit, braking)` — synchronized movement using steering ratio.
  - `executeRampMovement(...)` — low-level PID-synchronized execution loop with linear parabolic ramp.
  - `syncLinearRampMovement(vStart, vMax, vFinish, totalValue, accelValue, decelValue)` — straight-line synchronized movement with parabolic acceleration and deceleration in encoder ticks.

### 3. Constants & Enums (`motors.ts`, `enums.ts`)
- `motors.cpr` (`360`) and `motors.motorMaxRPM`.
- `MeasurementUnit` (`Centimeters`, `Millimeters`), `WheelPivot` (`LeftWheel`, `RightWheel`), `Braking` (`Hold`, `Coast`), `MotionBraking` (`Hold`, `Coast`, `Continue`).

## Use as an Extension

* Open [https://makecode.mindstorms.com/](https://makecode.mindstorms.com/)
* Click **New Project**
* Click **Extensions** under the gearwheel menu
* Search for **https://github.com/THEb0nny/makecode-ev3-advanced-motor-controllers** and import

## Edit This Project

* Open [https://makecode.mindstorms.com/](https://makecode.mindstorms.com/)
* Click **Import**, then **Import URL**
* Paste **https://github.com/THEb0nny/makecode-ev3-advanced-motor-controllers** and click **Import**

#### Metadata (used for search, rendering)

* for PXT/ev3
<script src="https://makecode.com/gh-pages-embed.js"></script><script>makeCodeRender("{{ site.makecode.home_url }}", "{{ site.github.owner_name }}/{{ site.github.repository_name }}");</script>
