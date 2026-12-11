# Battery undervoltage protection (UVP) state, published by the battery driver when the protection
# is enabled. The battery driver owns the thresholds and the reaction settings, the hardware system
# and the managers act on what this message carries.

uint8 STATE_UNKNOWN = 0      # no valid voltage read yet
uint8 STATE_OK = 1
uint8 STATE_CHARGE_ASAP = 2  # low battery warning: charge as soon as possible, latched until charging
uint8 STATE_UVP = 3          # undervoltage protection tripped, latched

uint8 MODE_STOP = 0          # e-stop at the trip, DRIVE_WINDOWS drive windows, then shutdown
uint8 MODE_SHUTDOWN = 1      # shutdown once the robot has not charged for 10 s since the trip

# Fixed limits, not configurable: they bound how long a robot drives and waits on an empty battery.
float32 STOP_TIMEOUT_MIN = 5.0  # T, minutes without charging before the shutdown in MODE_STOP
float32 DRIVE_WINDOW_S = 300.0  # Drive time after an e-stop reset while UVP is latched (s)
uint8 DRIVE_WINDOWS = 1         # Drive windows per trip in MODE_STOP; the shutdown follows the last

std_msgs/Header header
uint8 state                       # Robot state, the most severe of the batteries
uint8[] battery_states            # State per battery (one entry, two on a dual battery Panther)
bool reactions_enabled            # False when the reactions are off, see reactions_disabled_reason
string reactions_disabled_reason
uint8 mode
bool aux_off_at_trip              # Turn the AUX power off at the trip
float32 shutdown_hosts_timeout_s  # Upper bound of the per-host wait of the UVP shutdown (s)
float32 uvp_threshold             # V
float32 charge_asap_threshold     # V
string threshold_source           # "eeprom" or "default"
uint32 trip_id                    # Increments on each UVP trip of the robot
float32[] trip_voltage            # Raw voltage per battery at its UVP trip (V), NaN if none
float32[] trip_current            # Discharge current per battery at its UVP trip (A), NaN if none
builtin_interfaces/Time trip_stamp
float64 seconds_since_trip        # On CLOCK_BOOTTIME, survives driver and manager restarts
float64 seconds_without_charging  # While UVP is latched, since the trip or the end of the last
                                  # charge after it, on CLOCK_BOOTTIME. NaN otherwise
bool charging                     # Charging, debounced
bool charger_connected            # Charging in the last read, not debounced
bool blind                        # No valid voltage read for longer than the battery timeout
