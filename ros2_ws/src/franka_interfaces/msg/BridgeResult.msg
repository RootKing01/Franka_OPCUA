# Final or cancellation result of a BridgeCommand.
# Request, timing, and status fields are intended to let the FSM or other
# clients correlate, monitor, and diagnose command execution.

# Execution statuses returned in status.
uint8 STATUS_UNKNOWN=0       # Status was not initialized or is not recognized.
uint8 STATUS_ACCEPTED=1      # Command was accepted, but its execution may continue asynchronously.
uint8 STATUS_COMPLETED=2     # Command or task completed successfully.
uint8 STATUS_REJECTED=3      # Command was rejected before execution.
uint8 STATUS_FAILED=4        # Execution started or was attempted, but failed.
uint8 STATUS_CANCELLED=5     # Command/task was cancelled, usually by STOP or shutdown.
uint8 STATUS_TIMEOUT=6       # Execution exceeded an allowed timeout.
uint8 STATUS_NOT_READY=7     # The worker or robot was not ready to execute the command.
uint8 STATUS_DISCONNECTED=8  # The worker could not maintain the required robot connection.
uint8 STATUS_NOT_NEEDED=9    # The requested action was unnecessary, such as an extra STOP.

# Matches BridgeCommand.request_id so the sender can correlate the result.
uint64 request_id

# Final status. One of the STATUS_* values above.
uint8 status

# Human-readable explanation of the result or failure.
string message

# Task identifiers populated by COMMAND_SHOW_TASKS; empty for other commands.
string[] task_ids

# Time spent in the worker queue, in microseconds.
uint64 queue_wait_us

# Time spent executing the command itself, in microseconds.
uint64 execution_us

# End-to-end processing time from command receipt/creation to completion, in microseconds.
uint64 processing_us

# End-to-end response time from command receipt to result publication,
# in microseconds. Unlike processing_us, it includes the worker poll/publishing
# interval and, for rejected commands, is set equal to processing_us.
uint64 response_us