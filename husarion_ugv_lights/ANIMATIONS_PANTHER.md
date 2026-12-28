# Panther LED animations

Default animations of the Panther bumper lights. The previews show the front of the robot on the left and the rear on the right. The preview of UVP_DRIVE_WINDOW runs the first 50 s of a 60 s window ten times faster.

|  ID   | NAME | PRIORITY | ANIMATION |
| :---: | --- | :------: | --- |
| 0 | E_STOP | 3 | ![E_STOP](.docs/panther/e_stop.webp) |
| 1 | READY | 3 | ![READY](.docs/panther/ready.webp) |
| 2 | ERROR | 0 | ![ERROR](.docs/panther/error.webp) |
| 3 | NO_ERROR | 0 | ![NO_ERROR](.docs/panther/off.webp) |
| 4 | MANUAL_ACTION | 3 | ![MANUAL_ACTION](.docs/panther/manual_action.webp) |
| 5 | LOW_BATTERY | 2 | ![LOW_BATTERY](.docs/panther/low_battery.webp) |
| 6 | CRITICAL_BATTERY | 2 | ![CRITICAL_BATTERY](.docs/panther/critical_battery.webp) |
| 7 | CHARGING_BATTERY | 2 | ![CHARGING_BATTERY](.docs/panther/charging_battery.webp) |
| 8 | BATTERY_CHARGED | 2 | ![BATTERY_CHARGED](.docs/panther/battery_charged.webp) |
| 9 | CHARGER_INSERTED | 1 | ![CHARGER_INSERTED](.docs/panther/charger_inserted.webp) |
| 10 | BATTERY_NOMINAL | 2 | ![BATTERY_NOMINAL](.docs/panther/off.webp) |
| 11 | AUTONOMOUS_READY | 3 | ![AUTONOMOUS_READY](.docs/panther/autonomous_ready.webp) |
| 12 | AUTONOMOUS_ACTION | 3 | ![AUTONOMOUS_ACTION](.docs/panther/autonomous_action.webp) |
| 13 | GOAL_ACHIEVED | 1 | ![GOAL_ACHIEVED](.docs/panther/goal_achieved.webp) |
| 14 | BLINKER_LEFT | 1 | ![BLINKER_LEFT](.docs/panther/blinker_left.webp) |
| 15 | BLINKER_RIGHT | 1 | ![BLINKER_RIGHT](.docs/panther/blinker_right.webp) |
| 16 | GOAL_FAILED | 1 | ![GOAL_FAILED](.docs/panther/goal_failed.webp) |
| 17 | FLOOD_LIGHT | 3 | ![FLOOD_LIGHT](.docs/panther/flood_light.webp) |
| 18 | UVP_DRIVE_WINDOW | 2 | ![UVP_DRIVE_WINDOW](.docs/panther/uvp_drive_window.webp) |

Animations of different priorities blend, a lower priority number is on top. Some examples:

| STATE | ANIMATION |
| --- | --- |
| E_STOP + CHARGING_BATTERY at 25% | ![Panther e_stop_charging_25](.docs/panther/e_stop_charging_25.webp) |
| E_STOP + CHARGING_BATTERY at 50% | ![Panther e_stop_charging_50](.docs/panther/e_stop_charging_50.webp) |
| E_STOP + CHARGING_BATTERY at 75% | ![Panther e_stop_charging_75](.docs/panther/e_stop_charging_75.webp) |
| READY + CHARGING_BATTERY at 50% | ![Panther ready_charging_50](.docs/panther/ready_charging_50.webp) |

How the layers work and how to change or add an animation: [CONFIGURATION.md](./CONFIGURATION.md).
