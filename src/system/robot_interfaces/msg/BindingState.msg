# One status stream per shared PLC bridge or isolated simulator.
uint8 IDLE=0
uint8 WAIT_BUSY=1
uint8 BUSY=2
uint8 SUCCEEDED=3
uint8 FAULT=4
uint8 UNCONFIRMED=5
uint8 OPERATOR_CONFIRMED=6
uint8 phase
string mode
uint64 session_id
uint64 request_id
# In trigger_only mode only trigger is sampled. Other PLC fields are unavailable.
bool trigger_only
bool needs_initial_check
bool feedback_valid
bool trigger
bool busy
bool done
bool plc_fault
bool chassis_stopped
bool arm_at_point
bool permit
bool ready
string detail
