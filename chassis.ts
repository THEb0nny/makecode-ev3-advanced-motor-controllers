/**
 * A differential drive chassis robot.
 * Шасси робота с дифференциальным приводом.
 */
//% block="Chassis"
//% block.loc.ru="Шасси"
//% color="#02909D" weight="88" icon="\uf1b9"
namespace chassis {

    // export let motorsPair: motors.SynchedMotorPair; // Моторная пара
    export let leftMotor: motors.Motor; // Левый двигатель в шасси
    export let rightMotor: motors.Motor; // Правый двигатель в шасси

    let wheelDiametr: number = 0; // Радиус колеса в мм
    let baseLength: number = 0; // Расстояние между колесами в мм

    let syncKp: number = 0.03; // Пропорциональный коэффициент синхронизации
    let syncKi: number = 0; // Интегральный коэффициент синхронизации
    let syncKd: number = 0.5; // Дифференциальный коэффициент синхронизации
    let syncKf: number = 0; // Фильтр дифференциального регулятора синхронизации

    let brakeSettleTime = 50; // Время для стабилизации после тормоза шасси в мсек

    export const pidChassisSync = new automation.PIDController(); // PID для синхронизации двигателей шасси

    // Функция установки свойства удержания сразу для двух двигателей шасси
    export function setBrake(hold: Braking) {
        // motorsPair.setBrake(hold == Braking.Hold);
        leftMotor.setBrake(hold == Braking.Hold);
        rightMotor.setBrake(hold == Braking.Hold);
    }

    /*
    // Только для двух двигателей одновременно в моторной паре
    function splitDoubleOutput(out: Output): Output[] {
        if (out == Output.BC) return [Output.B, Output.C];
        else if (out == Output.AB) return [Output.A, Output.B];
        else if (out == Output.CD) return [Output.C, Output.D];
        else if (out == Output.AD) return [Output.A, Output.D];
        return [];
    }
    
    // Получить выход (Output) двигателей из входной строки
    function strNameToOutput(outStr: string): Output {
        if (outStr == "B+C") return Output.BC;
        else if (outStr == "A+B") return Output.AB;
        else if (outStr == "C+D") return Output.CD;
        else if (outStr == "A+D") return Output.AD;
        return Output.ALL;
    }
    */
    
    /*
     * Устанавливает двигатели, используемые шасси. При необходимости вы можете сразу же установить реверс моторам.
     * @param newMotorsPair пара двигателей, eg: motors.largeBC
     * @param setLeftMotReverse свойство реверса левого двигателя, eg: false
     * @param setRightMotReverse свойство реверса правого двигателя, eg: false
     */
    /*
    \\% blockId="ChassisSet"
    \\% block="set motors to chassis $newMotorsPair||at reverse $setLeftMotReverse $setRightMotReverse"
    \\% block.loc.ru="установить моторы шасси $newMotorsPair||с реверсом $setLeftMotReverse $setRightMotReverse"
    \\% newMotorsPair.fieldEditor="motors"
    \\% newMotorsPair.fieldOptions.decompileLiterals="1"
    \\% setLeftMotReverse.shadow="toggleOnOff"
    \\% setRightMotReverse.shadow="toggleOnOff"
    \\% inlineInputMode="inline"
    \\% expandableArgumentMode="toggle"
    \\% weight="99"
    \\% subcategory="Свойства"
    \\% group="Установить"
    \\% blockHidden="true"
    function setChassis(newMotorsPair: motors.SynchedMotorPair, setLeftMotReverse: boolean, setRightMotReverse: boolean) {
        return;
        motorsPair = newMotorsPair;
        const motorsName = motorsPair.toString();
        const motorsType = motorsName.split(" ")[0];
        const motorsPort = motorsName.split(" ")[1];
        const motorsPortArr = motorsName.split(" ")[1].split("+");
        const allUsedSingleMotors = motors.Motor.getAllInstances(); // Get all motors instances
        // allUsedSingleMotors.forEach((motor) => {
        //     console.log(`motor: ${motor}`);
        // });
        if (allUsedSingleMotors.length >= 1) { // Ищем из существующих моторов
            leftMotor = allUsedSingleMotors.filter((motor) => motor.toString().split(" ")[1] == motorsPortArr[0])[0]; // Set left motor instance
            rightMotor = allUsedSingleMotors.filter((motor) => motor.toString().split(" ")[1] == motorsPortArr[1])[0]; // Set right motor instance
            // console.log(`leftMotor1: ${leftMotor}, rightMotor1: ${rightMotor}`);
        }
        if (!leftMotor || !rightMotor) { // Если моторы не были найдены, тогда уже создать свои классы
            const motorsOut = motors.splitDoubleOutput(strNameToOutput(motorsPort));
            // console.log(`motorsName: ${motorsName}, motorsName: ${motorsPort[0]}, motorsOut: ${motorsOut[0]}, ${motorsOut[1]}`);
            // motorsOut.forEach((port) => {
            //     console.log(`motorsOut: ${port}`);
            // });
            const isLargeMotor = (motorsType == "large" ? true : false);
            if (!leftMotor) {
                leftMotor = new motors.Motor(motorsOut[0], isLargeMotor);
                //console.log(`new leftMotor2: ${leftMotor}`);
            }
            if (!rightMotor) {
                rightMotor = new motors.Motor(motorsOut[1], isLargeMotor);
                //console.log(`new rightMotor2: ${rightMotor}`);
            }
        }
        leftMotor.setRegulated(false); // Отключить регулирование скорости прошивки левого мотора
        rightMotor.setRegulated(false); // Отключить регулирование скорости прошивки правого мотора
        //console.log(`reverse ${setLeftMotReverse}, ${setRightMotReverse}`);
        if (setLeftMotReverse != undefined) {
            leftMotor.setInverted(setLeftMotReverse);
            //console.log(`reverse leftMotor: ${setLeftMotReverse}`);
        }
        if (setRightMotReverse != undefined) {
            rightMotor.setInverted(setRightMotReverse);
            //console.log(`reverse rightMotor: ${setRightMotReverse}`);
        }
        if (motorsType == "large") motorMaxRPM = 170;
        else if (motorsType == "medium") motorMaxRPM = 250;
    }
    */

    /**
     * Set the motors used by the chassis. You can also configure motor inversion here.
     * @param newLeftMotors left motor of the chassis, eg: motors.largeB
     * @param newRightMotors right motor of the chassis, eg: motors.largeC
     * @param setLeftMotReverse reverse left motor direction, eg: false
     * @param setRightMotReverse reverse right motor direction, eg: false
     */
    //% blockId="ChassisSetMotors"
    //% block="set motors to chassis $newLeftMotors $newRightMotors|at reverse $setLeftMotReverse $setRightMotReverse"
    //% block.loc.ru="установить моторы шасси $newLeftMotors $newRightMotors|с реверсом $setLeftMotReverse $setRightMotReverse"
    //% newLeftMotors.fieldEditor="motors"
    //% newLeftMotors.fieldOptions.decompileLiterals="1"
    //% newRightMotors.fieldEditor="motors"
    //% newRightMotors.fieldOptions.decompileLiterals="1"
    //% setLeftMotReverse.shadow="toggleOnOff"
    //% setRightMotReverse.shadow="toggleOnOff"
    //% inlineInputMode="inline"
    //% expandableArgumentMode="disabled"
    //% weight="98"
    //% group="Setup"
    export function setMotors(newLeftMotors: motors.Motor, newRightMotors: motors.Motor, setLeftMotReverse: boolean, setRightMotReverse: boolean) {
        if (newLeftMotors == newRightMotors) {
            console.log("Error: the same motor is specified for the left and right motors!");
            control.assert(false, 99);
        }
        leftMotor = newLeftMotors, rightMotor = newRightMotors; // Установите левый и правый экземпляр двигателя
        leftMotor.setInverted(setLeftMotReverse); // Установите свойство реверса левого двигателя
        rightMotor.setInverted(setRightMotReverse); // Установите правильное свойство реверса двигателя
        // setSpeedRegulated(false); // Отключить регулирование скорости прошивки моторов
        const motorLeftType = leftMotor.toString().split(" ")[0][0];
        const motorRightType = rightMotor.toString().split(" ")[0][0];
        if (motorLeftType === "M" && motorRightType === "M") motors.motorMaxRPM = 250;
        else motors.motorMaxRPM = 170;
    }

    /**
     * Enable or disable firmware-level speed regulation for chassis motors. Disabled by default.
     * When disabled, motors are controlled by raw power.
     * @param regulated speed regulation state, eg: false
     */
    //% blockId="ChassisSetSpeedRegulated"
    //% block="set speed regulated motors to chassis $regulated"
    //% block.loc.ru="установить регулирование скоростей моторов шасси $regulated"
    //% regulated.shadow="toggleOnOff"
    //% inlineInputMode="inline"
    //% weight="97"
    //% group="Setup"
    //% blockHidden="true"
    export function setSpeedRegulated(regulated: boolean) {
        leftMotor.setRegulated(regulated);
        rightMotor.setRegulated(regulated);
    }

    /**
     * Set the settle time after braking the chassis in ms.
     * Too small a value may cause issues with chassis regulation functions (e.g. incomplete turns).
     * Negative values are converted to their absolute value.
     * @param settleTime chassis settle time in ms, eg: 50
     */
    //% blockId="ChassisSetBrakeSettleTime"
    //% block="set settle time after brake $settleTime ms"
    //% block.loc.ru="установить время стабилизации после остановки $settleTime мсек"
    //% inlineInputMode="inline"
    //% weight="96"
    //% group="Setup"
    export function setBrakeSettleTime(settleTime: number) {
        if (settleTime < 0) console.log("Warning: settleTime is negative. Using absolute value.");
        brakeSettleTime = Math.abs(settleTime);
    }

    /**
     * Set the chassis synchronization PID controller gains.
     * Kp, Ki, Kd, Kf must be positive (negative values are converted to their absolute value).
     * @param Kp proportional gain, eg: 0.03
     * @param Ki integral gain, eg: 0
     * @param Kd derivative gain, eg: 0.5
     * @param Kf derivative filter coefficient, eg: 0
     */
    //% blockId="ChassisSetSyncRegulatorGains"
    //% block="set chassis sync pid gains Kp = $Kp Ki = $Ki Kd = $Kd||Kf = $Kf"
    //% block.loc.ru="установить коэффициенты синхронизации шасси Kp = $Kp Ki = $Ki Kd = $Kd||Kf = $Kf"
    //% inlineInputMode="inline"
    //% expandableArgumentMode="toggle"
    //% weight="95"
    //% group="Setup"
    export function setSyncRegulatorGains(Kp: number, Ki: number, Kd: number, Kf?: number) {
        if (Kp < 0) console.log("Warning: Kp is negative. Using absolute value.");
        if (Ki < 0) console.log("Warning: Ki is negative. Using absolute value.");
        if (Kd < 0) console.log("Warning: Kd is negative. Using absolute value.");
        if (Kf !== undefined && Kf < 0) console.log("Warning: Kf is negative. Using absolute value.");
        syncKp = Math.abs(Kp);
        syncKi = Math.abs(Ki);
        syncKd = Math.abs(Kd);
        if (Kf !== undefined) syncKf = Math.abs(Kf);
    }

    // Получить коэффицент Kp синхронизации моторов
    export function getSyncRegulatorKp(): number {
        return syncKp;
    }

    // Получить коэффицент Ki синхронизации моторов
    export function getSyncRegulatorKi(): number {
        return syncKi;
    }

    // Получить коэффицент Kd синхронизации моторов
    export function getSyncRegulatorKd(): number {
        return syncKd;
    }

    // Получить коэффицент Kf фильтра дифференциального регулятора синхронизации моторов
    export function getSyncRegulatorKf(): number {
        return syncKf;
    }

    /**
     * Set the wheel diameter in mm.
     * Negative values are converted to their absolute value.
     * @param diametr wheel diameter in mm, eg: 56
     */
    //% blockId="ChassisSetWheelDiametr"
    //% block="set wheel diameter = $diametr mm"
    //% block.loc.ru="установить диаметр колёс шасси = $diametr мм"
    //% weight="95" blockGap="8"
    //% group="Wheels"
    export function setWheelDiametr(diametr: number) {
        if (diametr < 0) console.log("Warning: diametr is negative, using absolute value.");
        wheelDiametr = Math.abs(diametr);
    }

    /**
     * Get the wheel diameter in mm.
     */
    //% blockId="ChassisGetWheelDiametr"
    //% block="get wheel diameter in mm"
    //% block.loc.ru="диаметр колёс шасси в мм"
    //% weight="94"
    //% group="Wheels"
    export function getWheelDiametr(): number {
        return wheelDiametr;
    }

    /**
     * Set the wheelbase length (track width) in mm.
     * Negative values are converted to their absolute value.
     * @param length distance between wheel centers in mm, eg: 130
     */
    //% blockId="ChassisSetBaseLength"
    //% block="set base length = $length mm"
    //% block.loc.ru="установить размер колеи шасси = $length мм"
    //% weight="93" blockGap="8"
    //% group="Wheelbase"
    export function setBaseLength(length: number) {
        if (length < 0) console.log("Warning: length is negative. Using absolute value.");
        baseLength = Math.abs(length);
    }

    /**
     * Get the wheelbase length (track width) in mm.
     */
    //% blockId="ChassisGetBaseLength"
    //% block="get base length in mm"
    //% block.loc.ru="размер колеи шасси в мм"
    //% weight="92"
    //% group="Wheelbase"
    export function getBaseLength() {
        return baseLength;
    }

    /**
     * Stop the chassis motors.
     * Negative settleTime values are converted to their absolute value.
     * @param setBrake braking mode (if omitted, keeps the previous setting), eg: Braking.Hold
     * @param settleTime settle time after stopping in ms, eg: 100
     */
    //% blockId="ChassisStop"
    //% block="chassis stop||hold $setBrake|settle time $settleTime"
    //% block.loc.ru="остановить шасси||удержание $setBrake|время стабилизации $settleTime"
    //% inlineInputMode="inline"
    //% expandableArgumentMode="toggle"
    //% weight="99"
    //% group="Move"
    export function stop(setBrake?: Braking, settleTime?: number) {
        if (!leftMotor || !rightMotor) return;
        if (settleTime == undefined) settleTime = brakeSettleTime; // Возьмём значение по умолчанию
        else if (settleTime < 0) {
            console.log("Warning: settleTime is negative, using absolute value.");
            settleTime = Math.abs(settleTime)
        }

        if (setBrake !== undefined) chassis.setBrake(setBrake);
        leftMotor.setBrakeSettleTime(0); rightMotor.setBrakeSettleTime(0); // Установить двигателям по отдельности задержку для стабилизации при остановке на 0, т.к. нам не нужно, чтобы один мотор отстаналвивался и ждал, а потом это же делал второй
        leftMotor.stop(); rightMotor.stop(); // Команда остановки моторам
        // leftMotor.setBrakeSettleTime(10); rightMotor.setBrakeSettleTime(10); // Установить обратно моторам по отдельности ожидание для стабилизации
        pause(settleTime); // Пауза для стабилизации шассии
    }

    // Получить скорости моторов при входном значении рулевого параметра и скорости
    export function getSpeedsAtSteering(turnRatio: number, speed: number): { speedLeft: number, speedRight: number } {
        speed = Math.clamp(-100, 100, speed >> 0); // Ограничиваем скорость от -100 до 100 и отсекаем дробную часть
        turnRatio = Math.floor(turnRatio);
        turnRatio = Math.clamp(-200, 200, turnRatio >> 0);
        let speedLeft = 0, speedRight = 0;
        if (turnRatio > 0) { // Вправо
            if (turnRatio <= 100) {
                speedLeft = speed;
                speedRight = (100 - turnRatio) * speed / 100;
            } else if (turnRatio > 100) { // Более 100
                speedLeft = speed;
                speedRight = -(turnRatio - 100) * (speed / 100); // speedRight = Math.max(-speed, -(turnRatio - 100) * (speed / 100));
            }
        } else if (turnRatio < 0) { // Влево
            if (turnRatio >= -100) { // До -100 включительно
                speedLeft = (100 + turnRatio) * speed / 100;
                speedRight = speed;
            } else if (turnRatio < -100) { // Более -100
                speedLeft = (turnRatio + 100) * (speed / 100); // speedLeft = Math.max(-speed, (turnRatio + 100) * (speed / 100));
                speedRight = speed;
            }
        } else { // Если turnRatio = 0
            speedLeft = speed;
            speedRight = speed;
        }
        return { speedLeft, speedRight };
    }

    // Команда установки моторам скоростей
    export function setSpeed(speedLeft: number, speedRight: number) {
        setSpeedRegulated(true);
        leftMotor.run(speedLeft);
        rightMotor.run(speedRight);
    }

    // Команда установки моторам мощностей
    export function setPower(speedLeft: number, speedRight: number) {
        setSpeedRegulated(false);
        leftMotor.run(speedLeft);
        rightMotor.run(speedRight);
    }

    /**
     * Steer the chassis motors at a given turn ratio and speed.
     * @param turnRatio steering ratio (> 0 turns right, < 0 turns left), eg: 0
     * @param speed driving speed (power), eg: 50
     */
    //% blockId="ChassisSteeringCommand"
    //% block="steering command in direction $turnRatio at $speed\\%"
    //% block.loc.ru="рулевое управление по направлению $turnRatio на $speed\\%"
    //% inlineInputMode="inline"
    //% turnRatio.shadow="motorTurnRatioPicker"
    //% speed.shadow="motorSpeedPicker"
    //% weight="98"
    //% group="Move"
    export function steeringCommand(turnRatio: number, speed: number) {
        const { speedLeft, speedRight } = getSpeedsAtSteering(turnRatio, speed);
        setPower(speedLeft, speedRight);
    }
    
    /**
     * Synchronized chassis movement with individual speeds for each motor.
     * @param vLeft left motor speed (power), eg: 50
     * @param vRight right motor speed (power), eg: 50
     * @param value rotation or duration value, eg: 500
     * @param unit measurement unit, eg: MoveUnit.Degrees
     * @param braking braking mode, eg: MotionBraking.Hold
     */
    //% blockId="ChassisSyncMovement"
    //% block="sync chassis movement at $vLeft\\% $vRight\\% for value = $value $unit braking $braking"
    //% block.loc.ru="синхронизированное управление шасси с $vLeft\\% $vRight\\% на $value $unit торможение $braking"
    //% inlineInputMode="inline"
    //% vLeft.shadow="motorSpeedPicker"
    //% vRight.shadow="motorSpeedPicker"
    //% weight="98" blockGap="8"
    //% subcategory="Movement"
    //% group="Synchronized movement"
    export function syncMovement(vLeft: number, vRight: number, value: number, unit: MoveUnit, braking: MotionBraking) {
        if (!leftMotor || !rightMotor) return;
        if (vLeft == 0 && vRight == 0 ||
            ((unit == MoveUnit.Rotations || unit == MoveUnit.Degrees) && value <= 0) ||
            ((unit == MoveUnit.Seconds || unit == MoveUnit.MilliSeconds) && value <= 0)) {
            stop(Braking.Hold);
            return;
        }
        
        vLeft = Math.clamp(-100, 100, vLeft >> 0); // Ограничиваем скорость левого мотора от -100 до 100 и отсекаем дробную часть
        vRight = Math.clamp(-100, 100, vRight >> 0); // Ограничиваем скорость правого мотора от -100 до 100 и отсекаем дробную часть

        const emlPrev = leftMotor.angle(); // Перед запуском считываем значение с энкодеров левого и правого двигателя
        const emrPrev = rightMotor.angle();

        let targetAngle = 0;
        let targetTimeUs = 0;

        switch (unit) {
            case MoveUnit.Rotations:
                targetAngle = value * 360; // В обороты
                break;
            case MoveUnit.Degrees:
                targetAngle = value;
                break;
            case MoveUnit.Seconds:
                targetTimeUs = value * 1000000;
                break;
            case MoveUnit.MilliSeconds:
                targetTimeUs = value * 1000;
                break;
            default: return;
        }

        const emlTarget = vLeft != 0 ? targetAngle : 0;
        const emrTarget = vRight != 0 ? targetAngle : 0;

        pidChassisSync.setGains(syncKp, syncKi, syncKd); // Установка коэффициентов регулятора синхронизации
        pidChassisSync.setDerivativeFilter(syncKf); // Установить фильтр дифференциального регулятора
        pidChassisSync.setControlSaturation(-100, 100); // Ограничение регулятора
        pidChassisSync.setPoint(0); // Установить нулевую уставку регулятору
        pidChassisSync.reset(); // Сброс ПИД-регулятора

        let prevTime = control.micros(); // Переменная для хранения предыдущего времени для цикла регулятора
        const startTime = prevTime; // Фиксируем время до начала цикла регулирования, если время было указано в секундах, тогда перевести в мсек
        while (true) { // Цикл синхронизации движения
            const currTime = control.micros();
            const dt = (currTime - prevTime) / 1000;
            prevTime = currTime;
            if (targetTimeUs > 0 && (currTime - startTime) >= targetTimeUs) break;
            const eml = leftMotor.angle() - emlPrev; // Получить текущее значение энкодера левого и правого двигателя
            const emr = rightMotor.angle() - emrPrev;
            if (targetAngle > 0 && Math.abs(eml) >= Math.abs(emlTarget) && Math.abs(emr) >= Math.abs(emrTarget)) break;
            const errorRaw = advmotctrls.getErrorSyncMotors(eml, emr, vLeft, vRight); // Найдите ошибку в управлении двигателей
            const error = Math.clamp(-1000, 1000, errorRaw);
            const u = pidChassisSync.compute(dt == 0 ? 1 : dt, -error); // Получить управляющее воздействие от регулятора
            const powers = advmotctrls.getPwrSyncMotors(u, vLeft, vRight); // Узнайте мощность двигателей для регулирования, передав управляющее воздействие
            setPower(powers.pwrLeft, powers.pwrRight); // Установить скорости/мощности моторам
            control.pauseUntilTimeUs(currTime, 1000); // Подождите, пока цикл управления не достигнет установленного количества времени
        }
        if (braking == MotionBraking.Hold) stop(Braking.Hold); // Торможение и удержание
        else if (braking == MotionBraking.Coast) stop(Braking.Coast); // Торможение с освобождением (без удержания)
        else if (braking == MotionBraking.Continue) setPower(vLeft, vRight); // Двигаться дальше
    }

    /**
     * Synchronized chassis movement with steering ratio and speed.
     * @param turnRatio steering ratio (> 0 turns right, < 0 turns left), eg: 0
     * @param speed driving speed (power), eg: 50
     * @param value rotation or duration value, eg: 500
     * @param unit measurement unit, eg: MoveUnit.Degrees
     * @param braking braking mode, eg: MotionBraking.Hold
     */
    //% blockId="ChassisSyncSteeringMovement"
    //% block="sync chassis movement in direction $turnRatio at $speed\\% for value = $value $unit braking $braking"
    //% block.loc.ru="синхронизированное управление шасси по направлению $turnRatio с $speed\\% при $value $unit торможение $braking"
    //% inlineInputMode="inline"
    //% turnRatio.shadow="motorTurnRatioPicker"
    //% speed.shadow="motorSpeedPicker"
    //% weight="98" blockGap="8"
    //% subcategory="Movement"
    //% group="Synchronized movement"
    export function syncSteeringMovement(turnRatio: number, speed: number, value: number, unit: MoveUnit, braking: MotionBraking) {
        const { speedLeft, speedRight } = getSpeedsAtSteering(turnRatio, speed);
        syncMovement(speedLeft, speedRight, value, unit, braking);
    }

    // Функция-обёртка выполнения синхронизированного движения с фазами
    export function executeRampMovement(minStartPwr: number, maxPwr: number, minEndPwr: number, totalDist: number, accelDist: number, decelDist: number, dirSign: number) {
        const emlPrev = leftMotor.angle(); // Перед запуском мы считываем значение с энкодера левого и правого двигателя
        const emrPrev = rightMotor.angle();

        dirSign = Math.sign(dirSign); // Защита от того, что пользователь введёт -2 или 2 и т.д.

        // Защиту входных данных следует провести в функции, которая запускает executeRampMovement
        advmotctrls.accTwoEncLinearMotionConfig(minStartPwr, maxPwr, minEndPwr, totalDist, accelDist, decelDist, dirSign < 0);

        pidChassisSync.setGains(syncKp, syncKi, syncKd); // Установка коэффициентов регулятора синхронизации
        pidChassisSync.setDerivativeFilter(syncKf); // Установить фильтр дифференциального регулятора
        pidChassisSync.setControlSaturation(-100, 100); // Ограничение регулятора
        pidChassisSync.setPoint(0); // Установить нулевую уставку регулятору
        pidChassisSync.reset(); // Сброс ПИД-регулятора

        let prevTime = control.micros();
        while (true) {
            const currTime = control.micros();
            const dt = (currTime - prevTime) / 1000;
            prevTime = currTime;
            const eml = leftMotor.angle() - emlPrev;
            const emr = rightMotor.angle() - emrPrev;
            const out = advmotctrls.accTwoEncLinearMotionCompute(eml, emr);
            if (out.isDone) break;
            const errorRaw = advmotctrls.getErrorSyncMotors(eml, emr, out.pwr, out.pwr);
            const error = Math.clamp(-1000, 1000, errorRaw);
            const u = pidChassisSync.compute(dt == 0 ? 1 : dt, -error);
            const powers = advmotctrls.getPwrSyncMotors(u, out.pwr, out.pwr);
            setPower(powers.pwrLeft, powers.pwrRight);
            control.pauseUntilTimeUs(currTime, 1000);
        }
    }

    /**
     * Synchronized linear movement with smooth acceleration and deceleration.
     * Distances are specified in encoder ticks.
     * Positive totalValue drives forward; negative totalValue drives backward.
     * accelValue, decelValue, and speeds must be positive (negative values are converted to their absolute value).
     * @param vStart starting motor speed (power), eg: 20
     * @param vMax maximum motor speed (power), eg: 50
     * @param vFinish finishing motor speed (power), eg: 10
     * @param totalValue total distance in encoder ticks, eg: 300
     * @param accelValue acceleration distance in encoder ticks, eg: 50
     * @param decelValue deceleration distance in encoder ticks, eg: 100
     */
    //% blockId="ChassisSyncLinearRampMovement"
    //% block="sync chassis linear ramp movement at start $vStart\\% max $vMax\\% finish $vFinish\\% for distance $totalValue acceleration $accelValue deceleration $decelValue"
    //% block.loc.ru="синхронизированное линейное движение шасси с ускорением на старте $vStart\\% макс $vMax\\% финише $vFinish\\% на расстояние $totalValue ускорения $accelValue замедления $decelValue"
    //% inlineInputMode="inline"
    //% vStart.shadow="motorSpeedPicker"
    //% vMax.shadow="motorSpeedPicker"
    //% vFinish.shadow="motorSpeedPicker"
    //% weight="99"
    //% subcategory="Movement"
    //% group="Synchronized ramp movement"
    export function syncLinearRampMovement(vStart: number, vMax: number, vFinish: number, totalValue: number, accelValue: number, decelValue: number) {
        if (!leftMotor || !rightMotor) return;
        if (vMax == 0 || totalValue == 0) {
            stop(Braking.Hold);
            return;
        }
        if (vStart < 0) console.log(`Warning: vStart is negative (${vStart}). Using absolute value.`); // Предупреждения о модулях скоростей
        if (vMax < 0) console.log(`Warning: vMax is negative (${vMax}). Using absolute value.`);
        if (vFinish < 0) console.log(`Warning: vFinish is negative (${vFinish}). Using absolute value.`);
        if (accelValue < 0) console.log(`Warning: accelValue is negative (${accelValue}). Using absolute value.`); // Предупреждения о модулях расстояний
        if (decelValue < 0) console.log(`Warning: decelValue is negative (${decelValue}). Using absolute value.`);

        // Берём модули скоростей
        let absStartV = Math.abs(vStart);
        let absMaxV = Math.abs(vMax);
        let absFinishV = Math.abs(vFinish);

        if (absStartV > absMaxV) { // Замена и предупреждение если vStart > vMax
            [absStartV, absMaxV] = [absMaxV, absStartV];
            console.log(`Warning: vStart > vMax. Swapped: startSpeed=${absStartV}, absMaxV=${absMaxV}`);
        }
        if (absFinishV > absMaxV) { // Замена и предупреждение если vFinish > vMax
            [absFinishV, absMaxV] = [absMaxV, absFinishV];
            console.log(`Warning: vFinish > vMax. Swapped: absFinishV=${absFinishV}, absStartV=${absStartV}`);
        }

        const dirSign = Math.sign(totalValue); // Направление по знаку totalValue

        executeRampMovement(absStartV, absMaxV, absFinishV, totalValue, accelValue, decelValue, dirSign); // Выполнение синхронизированного движения с фазами
        stop(Braking.Hold); // Остановить с удержанием
    }

    /**
     * Заставляет робота с дифференциальным приводом двигаться с заданной скоростью (см/с) и частотой вращения (град/с).
     * @param speed скорость (мощность) центральной точки между двигателями, eg: 10
     * @param rotationSpeed вращение робота вокруг центральной точки, eg: 30
     * @param distance расстояние до места проезда, eg: 150
     * @param unit размерность единицы перемещения, eg: MeasurementUnit.Millimeters
     */
    //% blockId="ChassisDrive"
    //% block="drive at $speed cm/s turning $rotationSpeed deg/s for $distance $unit"
    //% block.loc.ru="движение $speed см/с поворотом $rotationSpeed град/с на дистанцию $distance $unit"
    //% inlineInputMode="inline"
    //% weight="99" blockGap="8"
    //% rotationSpeed.min="-3200" rotationSpeed.max="3200"
    //% group="Move"
    //% blockHidden="true"
    /*
    export function drive(speed: number, rotationSpeed: number, distance: number = 0, unit: MeasurementUnit = MeasurementUnit.Millimeters) {
        if (!leftMotor && !rightMotor) return;
        if (speed == 0 || wheelDiametr == 0 || baseLength == 0) {
            stop(Braking.Hold);
            return;
        }

        // Speed is expressed in %
        const D = wheelDiametr * 10; // cm
        const R = D / 2; // cm
        const L = baseLength * 10; // cm

        const maxw = motorMaxRPM / 60 * 2 * Math.PI; // rad/s
        const maxv = maxw * R; // cm/s
        const v = speed; // speed is cm/s
        const w = rotationSpeed / 360 * 2 * Math.PI; // rad/s

        const vr = (2 * v + w * L) / (2 * R); // rad/s
        const vl = (2 * v - w * L) / (2 * R); // rad/seconds

        const sr = vr / maxw * 100; // %
        const sl = vl / maxw * 100; // %

        if (distance != 0 && unit == MeasurementUnit.Millimeters) distance / 10; // mm to cm
        const seconds = distance / speed; // cm / (cm/s) = s

        // motorsPair.tank(sr, sl, seconds, MoveUnit.Seconds);
    }
    */

}