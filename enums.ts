// https://www.reddit.com/r/AskPhysics/comments/1b8825c/what_does_coasting_mean_in_physics/?tl=ru

const enum MeasurementUnit {
    //% block="cm"
    //% block.loc.ru="см"
    Centimeters,
    //% block="mm"
    //% block.loc.ru="мм"
    Millimeters
}

// Перечисление о типах относительных поворотов
const enum WheelPivot {
    //% block="left"
    //% block.loc.ru="левого колеса"
    LeftWheel,
    //% block="right"
    //% block.loc.ru="правого колеса"
    RightWheel
}

// Перечислении о типах торможения моторам
const enum Braking {
    //% block="brake at hold"
    //% block.loc.ru="тормоз с удержанием"
    Hold,
    //% block="coast"
    //% block.loc.ru="торможение накатом"
    Coast
}

// Перечислении о вариантах торможения при движении
const enum MotionBraking {
    //% block="brake at hold"
    //% block.loc.ru="тормоз с удержанием"
    Hold,
    //% block="coast"
    //% block.loc.ru="торможение накатом"
    Coast,
    //% block="continue"
    //% block.loc.ru="не останавливаться"
    Continue
}
