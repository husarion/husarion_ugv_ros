# Structure

A brief introduction to the code structure of the Husarion UGV system.

```mermaid
classDiagram
  direction TB
  SystemInterface <|-- UGVSystem
  UGVSystem <|-- PantherSystem
  UGVSystem <|-- LynxSystem
  UGVSystem *-- RobotDriverInterface
  UGVSystem *-- GPIOControllerInterface
  UGVSystem *-- EStopInterface
  UGVSystem *-- SystemROSInterface
  UGVSystem *-- RoboteqErrorFilter
  UGVSystem *-- UvpEStopGuard
  UGVSystem *-- ChargerConnectEdge
  RobotDriverInterface <|-- RoboteqRobotDriver
  RoboteqRobotDriver <|-- PantherRobotDriver
  RoboteqRobotDriver <|-- LynxRobotDriver
  RoboteqRobotDriver *-- CANopenManager
  RoboteqRobotDriver *-- "1 or 2" RoboteqDriver
  RoboteqDriver *-- "2" RoboteqMotorDriver
  GPIOControllerInterface <|-- GPIOController
  GPIOController *-- GPIODriver
  GPIOController *-- Watchdog
  EStopInterface <|-- EStop
```

`PantherRobotDriver` has two `RoboteqDriver`s (front and rear), `LynxRobotDriver` one. `SensorInterface` is implemented separately by `PhidgetImuSensor`.

## DriverInterface

Interface to manage robot driver.
Implementations:

* `RoboteqDriver`: Low-level CANopen driver implementing LoopDriver from [Lely](https://opensource.lely.com/canopen/).
It takes care of translating CANopen indexes into meaningful data.
Provided methods can be used for sending commands and reading all the useful parameters from the Roboteq drivers (they abstract low level SDO and PDO communication).
Timestamp of all received PDO data is also saved, which can be later used for detecting timeout errors. Also, manages `MotorDrivers`.

## MotorDriverInterface

Abstract interface for managing each motor connected to the driver.
Implementations:

* `RoboteqMotorDriver`: Responsible for reading state and sending command velocities with usage of `RoboteqDriver` interfaces.

## CANopenManager

Takes care of CANopen communication - creates and initializes master controller. For handling CANopen communication separate thread is created with configurable RT priority.

## RobotDriver

Interface to control robot drivers.
Implementations:

* `RoboteqRobotDriver`: This class abstracts the usage of Roboteq controllers. It uses canopen_controller for communication with Roboteq controllers, implements the activation procedure for controllers (resets script and sends initial 0 command), and provides methods to get data feedback and send commands. Data is converted between raw Roboteq formats and SI units using `roboteq_data_converters`.
It has two concrete implementations:
  * `LynxRobotDriver`: Contains one Roboteq controller.
  * `PantherRobotDriver`: Contains two Roboteq controllers.

## RoboteqDataConverters

Provides a few classes for converting data in raw Roboteq formats read from Roboteq drivers into appropriate units or message formats. It can be divided into two types, command and data feedback. The command provides one utility function that converts a command in rad/s into a Roboteq command and returns it:

* `RoboteqVelocityCommandConverter`

Data feedback converters also store data (it is passed using Set methods, and later converted data can be read using Get data).

* `MotorState` - converts position, velocity and torque feedback
* `FaultFlag`, `ScriptFlag`, `RuntimeError` - converts flag error data into messages
* `RoboteqDriverState` - temperature, voltage, and current

Feedback converters are combined in the `DriverData` class to provide the full state of one controller. It consists of

* 2 `MotorState` (left and right)
* `FaultFlag`, `ScriptFlag`
* 2 `RuntimeError` (for left and right motors)
* `RoboteqDriverState`

## RoboteqErrorFilter

A class that keeps track of different types of errors. In some rare cases, Roboteq controllers can miss for example the SDO response, or PDO can be received a bit later, which results in a timeout.
As they usually are rare and singular occurrences, it is better to filter some of these errors and escalate only when a certain number of errors happen.

## SdoDeadlineMissCounter and CmdWriteStatus

* `SdoDeadlineMissCounter`: counts SDO writes whose confirmation missed its deadline, for the [CANopen resync watchdog](./README.md#canopen-resync-watchdog).
* `CmdWriteStatus`: the result of the newest velocity command write per channel, so a failed write is reported until a later one succeeds.

## GPIODriver

The GPIODriver is a low-level class responsible for direct interaction with the GPIO (General Purpose Input/Output) pins on the Raspberry Pi.
It comprises a wrapper implementation for the GPIOD library, enabling real-time manipulation of GPIO pins on the Raspberry Pi. Offering convenient interfaces for setting pin values, altering their direction, monitoring events, and conducting other GPIO operations, this library facilitates effective GPIO pin management on the Husarion UGV. It simplifies integration within robotic applications.

## GPIOController

The GPIOController provides wrappers for the GPIO driver, handling reading and writing pins of the RPi GPIO. It includes the following utilities:

* `GPIOControllerInterface`: Interface for all wrappers that handle GPIO control tasks.
* `GPIOController`: Class with specific logic for Lynx and Panther robot.
* `Watchdog`: Entity responsible for spinning the software Watchdog. It periodically sets the high and low states of specific GPIO Watchdog pin. Used only with `GPIOController`.

## EStop

Implementation of emergency stop handling.

* `EStopInterface`: Interface of the emergency stop, a seam for mocking it in the tests.
* `EStop`: Class with specific logic for the Husarion UGV.
* `EStopDiagnostics`: What latched the e-stop (`EStopLatchSource`) and the last refused reset, shared with the "E-stop" diagnostic task.

## UvpEStopGuard

The e-stop guard of the battery undervoltage protection. It latches the e-stop at a UVP trip and at the end of each drive window that a release of the e-stop opens. It never releases the e-stop.

## ChargerConnectEdge

Tells when a wired charger was plugged in, from the `CHRG_SENSE` line: the GPIO monitor stores each value with the time it changed, and the control loop reports a plug-in once the line has been active for the debounce period after it had been inactive for as long. `UGVSystem` then latches the e-stop. It never releases it.

## EStopResetFlags

`CheckEStopResetFlags` decides whether an e-stop reset may go on, from the files the host writes to `e_stop_reset_flags_dir`. `UGVSystem` calls it before anything else in a reset.

## SystemROSInterface

A class that takes care of additional ROS interface of Husarion UGV system, such as publishing the driver, IO and e-stop state and providing the `hardware/*` services.

## UGVSystem

The main class that implements SystemInterface from ros2_control (for details refer to the [ros2_control documentation](https://control.ros.org/master/index.html)).
Handles transitions (initialization, activation, shutdown, error, etc.), provides interfaces for feedback (position, velocity, effort) and commands (velocity).
In the main loop controller should call `read` and `write` functions to communicate with motor drivers, see [Control cycle](./README.md#control-cycle).
`PantherSystem` and `LynxSystem` add only what differs between the robots: the motor controllers' CAN IDs, the robot driver they create and the mapping of the wheels to the motor controller channels.

`SystemDiagnosticsState` keeps what the diagnostic tasks report between two reports, including the `TorqueRequest`: a torque change this driver asked the motor controllers for, until their fault flags confirm it.
