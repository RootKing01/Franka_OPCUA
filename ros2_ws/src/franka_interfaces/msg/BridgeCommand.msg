# Command identifier sent to a bridge worker for a specific robot.
# request_id correlates this command with BridgeResult and any DecisionRequest
# or DecisionResponse generated while the command is executing.

# Command types accepted by the bridge.
uint8 COMMAND_UNKNOWN=0                    # No valid command requested.
uint8 COMMAND_SHOW_TASKS=1                 # Return available task identifiers.
uint8 COMMAND_EXECUTE_TASK=2               # Execute a named task synchronously.
uint8 COMMAND_STOP=3                       # Stop the current robot motion/task.
uint8 COMMAND_OPEN_BRAKES=4               # Open the robot brakes.
uint8 COMMAND_CLOSE_BRAKES=5              # Close the robot brakes.
uint8 COMMAND_ACTIVATE_FCI=6              # Activate FCI control.
uint8 COMMAND_DEACTIVATE_FCI=7            # Deactivate FCI control.
uint8 COMMAND_SWITCH_TO_EXEC=8            # Switch the robot task control mode to Execution.
uint8 COMMAND_SHOW_ADDRESS_SPACE_NODES=9  # Explore and log the OPC UA address-space tree.
uint8 COMMAND_MOVE_TO_NAMED_POSE=10       # Move to a named or explicitly saved pose.
uint8 COMMAND_SAVE_CURRENT_POSE=11        # Save the robot's current Cartesian pose.
uint8 COMMAND_SAVE_EXPLICIT_POSE=12       # Save the pose supplied in the pose field.
uint8 COMMAND_EXECUTE_COMPLEX_TASK=13     # Start a complex task and monitor it asynchronously.
uint8 COMMAND_RELEASE_CHECKPOINT=14

# Correlation identifier chosen by the sender of the command.
uint64 request_id

# One of the COMMAND_* values above.
uint8 command

# Optional task identifier used by task-related commands.
string task_name

# Optional command parameter. Its meaning depends on command:
# - EXECUTE_TASK / EXECUTE_COMPLEX_TASK: named task identifier;
# - MOVE_TO_NAMED_POSE: pose identifier;
# - SAVE_CURRENT_POSE / SAVE_EXPLICIT_POSE: pose identifier to create;
# - other commands: normally unused.
string parameter

# Optional list of poses used for named-pose motion planning.
string[] single_operation_pose

# Optional Cartesian pose used by SAVE_EXPLICIT_POSE.
geometry_msgs/Pose pose

uint64 target_task_request_id
string checkpoint_id