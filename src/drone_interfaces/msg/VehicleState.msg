std_msgs/Header header

uint8 LANDED_UNKNOWN=0
uint8 LANDED_ON_GROUND=1
uint8 LANDED_IN_AIR=2
uint8 LANDED_TAKING_OFF=3
uint8 LANDED_LANDING=4

uint8 landed_state
bool connected
bool armed
bool offboard
bool failsafe
bool position_valid
bool velocity_valid
bool gps_valid
string flight_mode
string system_status
builtin_interfaces/Time last_heartbeat
