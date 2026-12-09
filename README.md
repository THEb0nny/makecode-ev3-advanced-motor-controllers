# Advanced Motor Controllers for BrickCode (MakeCode) EV3

Extension (`adv-motor-controllers`) for LEGO MINDSTORMS EV3 in BrickCode (Microsoft MakeCode), implementing motor synchronization and parabolic acceleration/deceleration profiles based on the algorithm part of the [OFDL Advanced Motor Controller Block](https://github.com/ofdl-robotics-tw/EV3-CLEV3R-Modules/blob/main/Mods/AdvMtCtrls.bpm) (v1.1).

[Русская версия ниже](#русская-версия)

---

## English

### Implemented Features

#### 1. Low-Level Controllers (`advmotctrls` in `adv_mot_ctrls.ts`)
- **Speed-ratio motor synchronization**:
  - `getErrorSyncMotors(eLeft, eRight, vLeft, vRight)` — computes encoder synchronization error `vRight * eLeft - vLeft * eRight`.
  - `getPwrSyncMotors(u, vLeft, vRight)` — applies PID controller output `u` to adjust left and right motor powers while preserving direction.
- **Single-motor parabolic ramp**:
  - `accOneEncConfig(...)` / `accOneEncCompute(enc)` — configures and computes a parabolic acceleration/deceleration power profile for one motor.
- **Two-motor linear parabolic ramp**:
  - `accTwoEncLinearMotionConfig(...)` / `accTwoEncLinearMotionCompute(eLeft, eRight)` — configures and computes a parabolic ramp profile (`startPwr` → `maxPwr` → `endPwr`) using the average encoder distance of both motors.
- **Two-motor complex/asymmetric parabolic ramp**:
  - `accTwoEncComplexMotionConfig(...)` / `accTwoEncComplexMotionCompute(eLeft, eRight)` — scales and computes independent parabolic profiles for two motors with different target max speeds (`maxPwrLeft`, `maxPwrRight`), including zero-speed handling for single-wheel pivot turns.

#### 2. Differential Drive Chassis (`chassis` in `chassis.ts`)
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

#### 3. Constants & Enums (`motors.ts`, `enums.ts`)
- `motors.cpr` (`360`) and `motors.motorMaxRPM`.
- `MeasurementUnit` (`Centimeters`, `Millimeters`), `WheelPivot` (`LeftWheel`, `RightWheel`), `Braking` (`Hold`, `Coast`), `MotionBraking` (`Hold`, `Coast`, `Continue`).

### Use as an Extension

* Open [https://makecode.mindstorms.com/](https://makecode.mindstorms.com/)
* Click **New Project**
* Click **Extensions** under the gearwheel menu
* Search for **https://github.com/THEb0nny/makecode-ev3-advanced-motor-controllers** and import

### Edit This Project

* Open [https://makecode.mindstorms.com/](https://makecode.mindstorms.com/)
* Click **Import**, then **Import URL**
* Paste **https://github.com/THEb0nny/makecode-ev3-advanced-motor-controllers** and click **Import**

---

## Русская версия

Расширение (`adv-motor-controllers`) для LEGO MINDSTORMS EV3 в BrickCode (Microsoft MakeCode), реализующее синхронизацию моторов и параболические профили ускорения/замедления на основе алгоритмической части модуля [OFDL Advanced Motor Controller Block](https://github.com/ofdl-robotics-tw/EV3-CLEV3R-Modules/blob/main/Mods/AdvMtCtrls.bpm) (версия 1.1).

### Что реализовано

#### 1. Низкоуровневые контроллеры (`advmotctrls` в `adv_mot_ctrls.ts`)
- **Синхронизация моторов по соотношению скоростей**:
  - `getErrorSyncMotors(eLeft, eRight, vLeft, vRight)` — вычисляет ошибку синхронизации по энкодерам: `vRight * eLeft - vLeft * eRight`.
  - `getPwrSyncMotors(u, vLeft, vRight)` — рассчитывает скорректированные мощности левого и правого моторов с учётом воздействия регулятора `u` и направления вращения.
- **Параболическое ускорение/замедление одного мотора**:
  - `accOneEncConfig(...)` / `accOneEncCompute(enc)` — настройка и расчёт параболического профиля мощности для одного мотора.
- **Линейное параболическое ускорение/замедление двух моторов**:
  - `accTwoEncLinearMotionConfig(...)` / `accTwoEncLinearMotionCompute(eLeft, eRight)` — настройка и расчёт профиля (`startPwr` → `maxPwr` → `endPwr`) по среднему значению энкодеров двух моторов.
- **Асимметричное параболическое ускорение/замедление двух моторов**:
  - `accTwoEncComplexMotionConfig(...)` / `accTwoEncComplexMotionCompute(eLeft, eRight)` — масштабирование и независимый расчёт профилей для двух моторов с разными максимальными скоростями (`maxPwrLeft`, `maxPwrRight`), включая корректное обнуление остановленного мотора при поворотах на одном колесе.

#### 2. Шасси с дифференциальным приводом (`chassis` в `chassis.ts`)
- **Настройка и параметры**:
  - `setMotors(newLeftMotors, newRightMotors, setLeftMotReverse, setRightMotReverse)` — задаёт левый и правый моторы, их реверс и автоматически выставляет `motors.motorMaxRPM` (`250` для двух средних моторов, `170` в остальных случаях).
  - `setSpeedRegulated(regulated)` — включает или отключает встроенное регулирование скорости на уровне прошивки.
  - `setBrakeSettleTime(settleTime)` — задаёт время стабилизации после остановки (в мс).
  - `setSyncRegulatorGains(Kp, Ki, Kd, Kf?)` — устанавливает коэффициенты ПИД-регулятора и фильтра дифференциальной составляющей для `pidChassisSync` (`automation.PIDController`).
  - `setWheelDiametr(diametr)` / `getWheelDiametr()` — установка и получение диаметра колёс в мм.
  - `setBaseLength(length)` / `getBaseLength()` — установка и получение размера колеи шасси в мм.
- **Прямое управление и торможение**:
  - `setBrake(hold)` / `stop(setBrake?, settleTime?)` — установка режима торможения (`Braking.Hold` / `Braking.Coast`) и остановка обоих моторов.
  - `setSpeed(speedLeft, speedRight)` / `setPower(speedLeft, speedRight)` — подача скорости (с регулированием прошивки) или мощности (без него).
  - `getSpeedsAtSteering(turnRatio, speed)` / `steeringCommand(turnRatio, speed)` — пересчёт рулевого параметра (`-200..200`) и скорости (`-100..100`) в мощности моторов.
- **Синхронизированное движение**:
  - `syncMovement(vLeft, vRight, value, unit, braking)` — синхронизированное движение с ПИД-регулятором по `MoveUnit` (`Rotations`, `Degrees`, `Seconds`, `MilliSeconds`) и выбором торможения `MotionBraking` (`Hold`, `Coast`, `Continue`).
  - `syncSteeringMovement(turnRatio, speed, value, unit, braking)` — синхронизированное движение по рулевому параметру.
  - `executeRampMovement(...)` — низкоуровневый цикл синхронизированного движения с линейным параболическим профилем.
  - `syncLinearRampMovement(vStart, vMax, vFinish, totalValue, accelValue, decelValue)` — прямолинейное синхронизированное движение с плавным разгоном и замедлением в тиках энкодера.

#### 3. Константы и перечисления (`motors.ts`, `enums.ts`)
- `motors.cpr` (`360`) и `motors.motorMaxRPM`.
- `MeasurementUnit` (`Centimeters`, `Millimeters`), `WheelPivot` (`LeftWheel`, `RightWheel`), `Braking` (`Hold`, `Coast`), `MotionBraking` (`Hold`, `Coast`, `Continue`).

### Использовать это расширение

* Откройте [https://makecode.mindstorms.com/](https://makecode.mindstorms.com/)
* Нажмите **Новый проект**
* Нажмите **Расширения** в меню-шестерёнке
* Найдите **https://github.com/THEb0nny/makecode-ev3-advanced-motor-controllers** и импортируйте

### Править этот проект

* Откройте [https://makecode.mindstorms.com/](https://makecode.mindstorms.com/)
* Нажмите **Импорт**, затем **Импорт URL**
* Вставьте **https://github.com/THEb0nny/makecode-ev3-advanced-motor-controllers** и нажмите **Импорт**

#### Метаданные (используются для поиска, рендеринга) / Metadata

* for PXT/ev3
<script src="https://makecode.com/gh-pages-embed.js"></script><script>makeCodeRender("{{ site.makecode.home_url }}", "{{ site.github.owner_name }}/{{ site.github.repository_name }}");</script>
