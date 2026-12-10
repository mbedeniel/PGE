# State of the orchestrator, on /orchestrator/state at each change and every second. Reliable,
# transient local, depth 10: subscribe with the same depth, so that no state is missed (DONE is
# followed by IDLE within a millisecond); a new subscriber receives the last states at once.

string IDLE=IDLE
string VERIFYING=VERIFYING
string CALLING_SHUTTLE=CALLING_SHUTTLE
string LOADING=LOADING
string CIRCULATING=CIRCULATING
string UNLOADING=UNLOADING
string DONE=DONE
string ERROR=ERROR

builtin_interfaces/Time stamp
string state          # one of the constants above
string function       # function called in this state, with its arguments: pick_place(YR1, MR1)
int32 shuttle         # parameters of the cycle; shuttle is the NAV_n in use once it is called
string source
string station
string destination
string error_code     # in ERROR: NOT_READY, SHUTTLE_CALL_FAILED, LOADING_FAILED,
                      # TRANSPORT_FAILED, UNLOADING_FAILED, TIMEOUT_<STATE> or ABORTED
string error_state    # state where the error happened; both empty outside ERROR
string message        # last information for the operator
