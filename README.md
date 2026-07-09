# four_drive_yabo_sensor

MSPM0G3507 CCS Theia project copied from the current car project and adapted
for the Yabo 8-channel grayscale sensor.

## Build Result

Command-line build passed with TI Arm Clang. Output:

```text
Debug/four_drive_yabo_sensor.out
```

## Yabo Grayscale Wiring

The Yabo module is read as a digital multiplexed sensor:

| Yabo sensor | MSPM0G3507 |
| --- | --- |
| AD0 | PA24 |
| AD1 | PA26 |
| AD2 | PA27 |
| OUT | PA25 |
| VCC | 3.3 V |
| GND | MSP GND |

This reuses the old tracking connector pins, but PA25 is now GPIO input instead
of ADC input.

## Tracking Polarity

The code assumes the selected Yabo channel outputs `1` when it sees the black
line:

```c
#define TRACKING_LINE_ACTIVE_LEVEL  1U
```

If the real module reads opposite on the track, change it to:

```c
#define TRACKING_LINE_ACTIVE_LEVEL  0U
```

## Main Behavior

The rest of the car project is copied from the current MSP project:

- TB6612 motor control
- Encoder display
- MS901M/IMU901 yaw parsing
- OLED display
- Inertial navigation and line-loss 45-degree turn logic

The tracking module now returns normalized sensor values:

```text
100 = selected channel sees line
0   = selected channel does not see line
```

## Import Into CCS Theia

Import this folder as an existing CCS project:

```text
C:\Users\Lenovo\workspace_ccstheia\four_drive_yabo_sensor
```

Build target output:

```text
C:\Users\Lenovo\workspace_ccstheia\four_drive_yabo_sensor\Debug\four_drive_yabo_sensor.out
```
