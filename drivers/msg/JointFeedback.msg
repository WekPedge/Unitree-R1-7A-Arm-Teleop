# Host system publish timestamp and per-axis host RX timestamps (zero if unknown).
builtin_interfaces/Time stamp
builtin_interfaces/Time[8] received_at
float64[8] q
float64[8] dq
float64[8] tau_est
uint8[8] mode
bool[8] timeout
bool[8] fresh
uint32[8] error_code
string state
string fault_reason
