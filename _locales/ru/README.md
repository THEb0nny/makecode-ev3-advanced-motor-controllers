# Advanced Motor Controllers для BrickCode (MakeCode) EV3

Расширение (`adv-motor-controllers`) для LEGO MINDSTORMS EV3 в BrickCode (Microsoft MakeCode), реализующее синхронизацию моторов и параболические профили ускорения/замедления на основе алгоритмической части модуля [OFDL Advanced Motor Controller Block](https://github.com/ofdl-robotics-tw/EV3-CLEV3R-Modules/blob/main/Mods/AdvMtCtrls.bpm) (версия 1.1).

## Что реализовано

### 1. Низкоуровневые контроллеры (`advmotctrls` в `adv_mot_ctrls.ts`)
- **Синхронизация моторов по соотношению скоростей**:
  - `getErrorSyncMotors(eLeft, eRight, vLeft, vRight)` — вычисляет ошибку синхронизации по энкодерам: `vRight * eLeft - vLeft * eRight`.
  - `getPwrSyncMotors(u, vLeft, vRight)` — рассчитывает скорректированные мощности левого и правого моторов с учётом воздействия регулятора `u` и направления вращения.
- **Параболическое ускорение/замедление одного мотора**:
  - `accOneEncConfig(...)` / `accOneEncCompute(enc)` — настройка и расчёт параболического профиля мощности для одного мотора.
- **Линейное параболическое ускорение/замедление двух моторов**:
  - `accTwoEncLinearMotionConfig(...)` / `accTwoEncLinearMotionCompute(eLeft, eRight)` — настройка и расчёт профиля (`startPwr` → `maxPwr` → `endPwr`) по среднему значению энкодеров двух моторов.
- **Асимметричное параболическое ускорение/замедление двух моторов**:
  - `accTwoEncComplexMotionConfig(...)` / `accTwoEncComplexMotionCompute(eLeft, eRight)` — масштабирование и независимый расчёт профилей для двух моторов с разными максимальными скоростями (`maxPwrLeft`, `maxPwrRight`), включая корректное обнуление остановленного мотора при поворотах на одном колесе.

### 2. Шасси с дифференциальным приводом (`chassis` в `chassis.ts`)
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

### 3. Константы и перечисления (`motors.ts`, `enums.ts`)
- `motors.cpr` (`360`) и `motors.motorMaxRPM`.
- `MeasurementUnit` (`Centimeters`, `Millimeters`), `WheelPivot` (`LeftWheel`, `RightWheel`), `Braking` (`Hold`, `Coast`), `MotionBraking` (`Hold`, `Coast`, `Continue`).

## Использовать это расширение

* Откройте [https://brickcode.org/](https://brickcode.org/)
* Нажмите **Новый проект**
* Нажмите **Расширения** в меню-шестерёнке
* Найдите **https://github.com/THEb0nny/makecode-ev3-advanced-motor-controllers** и импортируйте

## Править этот проект

* Откройте [https://brickcode.org/](https://brickcode.org/)
* Нажмите **Импорт**, затем **Импорт URL**
* Вставьте **https://github.com/THEb0nny/makecode-ev3-advanced-motor-controllers** и нажмите **Импорт**

#### Метаданные (используются для поиска, рендеринга)

* for PXT/ev3
<script src="https://makecode.com/gh-pages-embed.js"></script><script>makeCodeRender("{{ site.makecode.home_url }}", "{{ site.github.owner_name }}/{{ site.github.repository_name }}");</script>
