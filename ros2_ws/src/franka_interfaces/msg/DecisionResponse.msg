# DecisionResponse carries the operator choice back from the FSM to the OPC UA bridge.
# The worker validates both identifiers and the selected code before accepting it.

# request_id must match the active complex-task command that generated the request.
uint64 request_id

# decision_id must match the specific pending decision checkpoint.
uint64 decision_id

# Selected option code. It must be present in the corresponding
# DecisionRequest.option_codes array. The worker writes this value to the
# configured OPC UA decision_code variable (for example: 1 or 2).
int32 decision_code