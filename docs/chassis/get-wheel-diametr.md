# getWheelDiametr

Returns the configured chassis wheel diameter in millimeters.

## Description

Returns the wheel diameter previously set via `setWheelDiametr`.

## Signature

```sig
chassis.getWheelDiametr()
```

## Returns

* `number` — wheel diameter in mm.

## Example

```blocks
chassis.setWheelDiametr(56)
let d = chassis.getWheelDiametr()
```

## See also

[setWheelDiametr](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/set-wheel-diametr)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
