# husarion_ugv_utils

Package containing commonly used functions, classes, and configurations for the Husarion UGV system. Check here before writing a helper of your own.

## C++ headers

All in [`include/husarion_ugv_utils`](./include/husarion_ugv_utils), header-only.

- `moving_average.hpp`: `MovingAverage<T>`, a moving average over a fixed window, used to smooth battery and temperature readings.
- `yaml_utils.hpp`: `GetYAMLKeyValue<T>()`, reads a key from a YAML node, optionally with a default; it throws when the key is missing without a default or cannot be converted.
- `configure_rt.hpp`: `ConfigureRT()`, gives the calling thread a SCHED_FIFO priority and optionally pins it to one CPU.
- `diagnostics.hpp`: `AddKeyValueIfTrue()`, adds the true entries of a map to a diagnostic status.
- `ros_utils.hpp`: `VerifyTimestampGap()`, `MergeHeaders()` and `AddNamespaceToFrameID()` for message headers and frame IDs.
- `common_utilities.hpp`: small helpers, such as `SetPrecision()`, `CountPercentage()`, `PrefixMapKeys()`, `OpenFile()` and `MeetsVersionRequirement()`.
- `networking_utils.hpp`: `IsPortAvailable()`.
- `test/ros_test_utils.hpp`, `test/test_utils.hpp`: helpers for the unit tests of the other packages, such as `SpinSome()`, `WaitForMsg()`, `WaitForFuture()`, `PublishAndSpin()` and `IsMessageThrown()`.

## Python modules

- `config_file.resolve()`: picks a configuration file, the override in the `common_dir_path` directory if it (and the files it refers to) exists, else the packaged default. Launch files call it through `$(eval ...)`.
- `version_check`: compares the OS version with the minimum the driver needs, used by the bringup launch.
- `logging.limit_log_level_to_info()`: builds a `<logger>:=<level>` launch argument that turns DEBUG into INFO for that logger.
- `integration_test_utils.get_node_info()`: parses `ros2 node info` for integration tests.

## Scripts

Run with `ros2 run husarion_ugv_utils <script>`, mostly from launch files.

- `render_template`: writes a copy of a template with placeholders replaced and prints the copy's path.
- `flatten_ros_params`: prints the path of a parameter file the `controller_manager` spawner can read, rewriting a nested one if needed.
- `welcome_msg`, `warning_msg`, `error_msg`: print the start banner and colored messages in the launch output.
