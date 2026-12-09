# getBaseLength

Returns the configured chassis wheelbase width in millimeters.

## Description

Returns the distance between wheel centers previously set via `setBaseLength`.

## Signature

```sig
chassis.getBaseLength()
```

## Returns

* `number` — wheelbase width in mm.

## Example

```blocks
chassis.setBaseLength(130)
let base = chassis.getBaseLength()
```

## See also

[setBaseLength](github:theb0nny/makecode-ev3-advanced-motor-controllers/docs/chassis/set-base-length)

```package
adv-motor-controllers=github:theb0nny/makecode-ev3-advanced-motor-controllers
```
