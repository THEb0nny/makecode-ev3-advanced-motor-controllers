// https://www.reddit.com/r/AskPhysics/comments/1b8825c/what_does_coasting_mean_in_physics/?tl=ru

const enum MeasurementUnit {
    //% block="cm"
    Centimeters,
    //% block="mm"
    Millimeters
}

// Перечисление о типах относительных поворотов
const enum WheelPivot {
    //% block="left"
    LeftWheel,
    //% block="right"
    RightWheel
}

// Перечислении о типах торможения моторам
const enum Braking {
    //% block="brake at hold"
    Hold,
    //% block="coast"
    Coast
}

// Перечислении о вариантах торможения при движении
const enum MotionBraking {
    //% block="brake at hold"
    Hold,
    //% block="coast"
    Coast,
    //% block="continue"
    Continue
}
