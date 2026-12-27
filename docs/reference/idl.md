---
hide_table_of_contents: true
---

# ROS IDL 参考（自动生成）

> 由 `rbnx docs` 自动生成，请勿手改。

本页收录从 IDL 包含根（`rbnx docs --include`，默认 `capabilities/lib/`）收集的全部 ROS IDL（`.msg` / `.srv`）原文，按 ROS 包分组（共 426 个文件）。[能力约定参考](contracts.md) 的载荷列链到这里对应的锚点。

<details className="idl-package-index">
<summary>展开 ROS package 索引</summary>

[action_msgs](#action_msgs) · [actionlib_msgs](#actionlib_msgs) · [arm](#arm) · [asr](#asr) · [audio](#audio) · [builtin_interfaces](#builtin_interfaces) · [camera](#camera) · [chassis](#chassis) · [chronos](#chronos) · [clock_msgs](#clock_msgs) · [composition_interfaces](#composition_interfaces) · [diagnostic_msgs](#diagnostic_msgs) · [drone](#drone) · [executor](#executor) · [geometry_msgs](#geometry_msgs) · [gnss](#gnss) · [gripper](#gripper) · [hand](#hand) · [health](#health) · [imu](#imu) · [keystone](#keystone) · [liaison](#liaison) · [lidar](#lidar) · [lifecycle](#lifecycle) · [lifecycle_msgs](#lifecycle_msgs) · [map](#map) · [memgraph](#memgraph) · [memory](#memory) · [module_health](#module_health) · [nav_msgs](#nav_msgs) · [navigation](#navigation) · [outdoor_execution](#outdoor_execution) · [outdoor_map](#outdoor_map) · [outdoor_semantics](#outdoor_semantics) · [perception](#perception) · [pilot](#pilot) · [quadruped](#quadruped) · [rcl_interfaces](#rcl_interfaces) · [rosgraph_msgs](#rosgraph_msgs) · [semantic_map](#semantic_map) · [sensor_msgs](#sensor_msgs) · [sentinel](#sentinel) · [shape_msgs](#shape_msgs) · [soma](#soma) · [speech](#speech) · [statistics_msgs](#statistics_msgs) · [std_msgs](#std_msgs) · [std_srvs](#std_srvs) · [stereo_msgs](#stereo_msgs) · [test_msgs](#test_msgs) · [trajectory_msgs](#trajectory_msgs) · [tts](#tts) · [unique_identifier_msgs](#unique_identifier_msgs) · [verifier](#verifier) · [visualization_msgs](#visualization_msgs) · [vitals](#vitals) · [voiceprint](#voiceprint)

</details>

## action_msgs

### CancelGoal `srv` {/* #rcl-interfaces-action-msgs-srv-cancelgoal-srv */}

`rcl_interfaces/action_msgs/srv/CancelGoal.srv`

```rosidl
# Cancel one or more goals with the following policy:
#
# - If the goal ID is zero and timestamp is zero, cancel all goals.
# - If the goal ID is zero and timestamp is not zero, cancel all goals accepted
#   at or before the timestamp.
# - If the goal ID is not zero and timestamp is zero, cancel the goal with the
#   given ID regardless of the time it was accepted.
# - If the goal ID is not zero and timestamp is not zero, cancel the goal with
#   the given ID and all goals accepted at or before the timestamp.

# Goal info describing the goals to cancel, see above.
GoalInfo goal_info
---
##
## Return codes.
##

# Indicates the request was accepted without any errors.
#
# One or more goals have transitioned to the CANCELING state. The
# goals_canceling list is not empty.
int8 ERROR_NONE=0

# Indicates the request was rejected.
#
# No goals have transitioned to the CANCELING state. The goals_canceling list is
# empty.
int8 ERROR_REJECTED=1

# Indicates the requested goal ID does not exist.
#
# No goals have transitioned to the CANCELING state. The goals_canceling list is
# empty.
int8 ERROR_UNKNOWN_GOAL_ID=2

# Indicates the goal is not cancelable because it is already in a terminal state.
#
# No goals have transitioned to the CANCELING state. The goals_canceling list is
# empty.
int8 ERROR_GOAL_TERMINATED=3

# Return code, see above definitions.
int8 return_code

# Goals that accepted the cancel request.
GoalInfo[] goals_canceling
```

### GoalInfo `msg` {/* #rcl-interfaces-action-msgs-msg-goalinfo-msg */}

`rcl_interfaces/action_msgs/msg/GoalInfo.msg`

```rosidl
# Goal ID
unique_identifier_msgs/UUID goal_id

# Time when the goal was accepted
builtin_interfaces/Time stamp
```

### GoalStatus `msg` {/* #rcl-interfaces-action-msgs-msg-goalstatus-msg */}

`rcl_interfaces/action_msgs/msg/GoalStatus.msg`

```rosidl
# An action goal can be in one of these states after it is accepted by an action
# server.
#
# For more information, see http://design.ros2.org/articles/actions.html

# Indicates status has not been properly set.
int8 STATUS_UNKNOWN   = 0

# The goal has been accepted and is awaiting execution.
int8 STATUS_ACCEPTED  = 1

# The goal is currently being executed by the action server.
int8 STATUS_EXECUTING = 2

# The client has requested that the goal be canceled and the action server has
# accepted the cancel request.
int8 STATUS_CANCELING = 3

# The goal was achieved successfully by the action server.
int8 STATUS_SUCCEEDED = 4

# The goal was canceled after an external request from an action client.
int8 STATUS_CANCELED  = 5

# The goal was terminated by the action server without an external request.
int8 STATUS_ABORTED   = 6

# Goal info (contains ID and timestamp).
GoalInfo goal_info

# Action goal state-machine status.
int8 status
```

### GoalStatusArray `msg` {/* #rcl-interfaces-action-msgs-msg-goalstatusarray-msg */}

`rcl_interfaces/action_msgs/msg/GoalStatusArray.msg`

```rosidl
# An array of goal statuses.
GoalStatus[] status_list
```

## actionlib_msgs

### GoalID `msg` {/* #common-interfaces-actionlib-msgs-msg-goalid-msg */}

`common_interfaces/actionlib_msgs/msg/GoalID.msg`

```rosidl

# The stamp should store the time at which this goal was requested.
# It is used by an action server when it tries to preempt all
# goals that were requested before a certain time
builtin_interfaces/Time stamp

# The id provides a way to associate feedback and
# result message with specific goal requests. The id
# specified must be unique.
string id
```

### GoalStatus `msg` {/* #common-interfaces-actionlib-msgs-msg-goalstatus-msg */}

`common_interfaces/actionlib_msgs/msg/GoalStatus.msg`

```rosidl
GoalID goal_id
uint8 status
uint8 PENDING         = 0   # The goal has yet to be processed by the action server.
uint8 ACTIVE          = 1   # The goal is currently being processed by the action server.
uint8 PREEMPTED       = 2   # The goal received a cancel request after it started executing
                            #   and has since completed its execution (Terminal State).
uint8 SUCCEEDED       = 3   # The goal was achieved successfully by the action server
                            #   (Terminal State).
uint8 ABORTED         = 4   # The goal was aborted during execution by the action server due
                            #    to some failure (Terminal State).
uint8 REJECTED        = 5   # The goal was rejected by the action server without being processed,
                            #    because the goal was unattainable or invalid (Terminal State).
uint8 PREEMPTING      = 6   # The goal received a cancel request after it started executing
                            #    and has not yet completed execution.
uint8 RECALLING       = 7   # The goal received a cancel request before it started executing, but
                            #    the action server has not yet confirmed that the goal is canceled.
uint8 RECALLED        = 8   # The goal received a cancel request before it started executing
                            #    and was successfully cancelled (Terminal State).
uint8 LOST            = 9   # An action client can determine that a goal is LOST. This should not
                            #    be sent over the wire by an action server.

# Allow for the user to associate a string with GoalStatus for debugging.
string text
```

### GoalStatusArray `msg` {/* #common-interfaces-actionlib-msgs-msg-goalstatusarray-msg */}

`common_interfaces/actionlib_msgs/msg/GoalStatusArray.msg`

```rosidl
# Stores the statuses for goals that are currently being tracked
# by an action server
std_msgs/Header header
GoalStatus[] status_list
```

## arm

### ArmState `msg` {/* #arm-msg-armstate-msg */}

`arm/msg/ArmState.msg`

```rosidl
# Acquisition time is Unix seconds, not time of delivery. Use instance_id
# to reject observations from a previous provider process.
# control_source: EXTERNAL or UNKNOWN. Only EXTERNAL permits external commands.
# drive_state: ENABLED, DISABLED, NOT_APPLICABLE or UNKNOWN.
# motion_state: IDLE, EXECUTING or UNKNOWN. fault_state: CLEAR, PRESENT or UNKNOWN.
# Unrecognized values are unknown, never evidence of readiness.
# When pose_valid, position_m (xyz) and the unit quaternion describe
# controlled_frame_id in frame_id. Otherwise ignore both pose arrays.
# Positions and optional velocities follow joint_names in radians and rad/s.
string instance_id
float64 sampled_at_unix_s
string control_source
string drive_state
string motion_state
string fault_state
string[] faults
string frame_id
string controlled_frame_id
bool pose_valid
float64[] position_m
float64[] quaternion_xyzw
string[] joint_names
float64[] positions_rad
float64[] velocities_rad_s
```

### CancelMotion `srv` {/* #arm-srv-cancelmotion-srv */}

`arm/srv/CancelMotion.srv`

```rosidl
# Select exactly one run_id or request_id in this operation family.
# IDs must not be reused across provider restarts. Reject stale or
# unknown IDs without affecting the currently active run.
# Do not stop an unrelated run. Cancellation is idempotent; accepted alone
# does not confirm standstill. Query status to obtain the final outcome.
string run_id
string request_id
---
bool ok
string message
bool accepted
bool stopped
string state
```

### Enable `srv` {/* #arm-srv-enable-srv */}

`arm/srv/Enable.srv`

```rosidl
# Set the requested drive state without toggling, clearing faults or moving.
# ok reports request handling; confirmed requires measured agreement.
bool enabled
---
bool ok
string message
bool confirmed
```

### ExecuteTrajectory `srv` {/* #arm-srv-executetrajectory-srv */}

`arm/srv/ExecuteTrajectory.srv`

```rosidl
# Preserve the named joint order and timing of the supplied trajectory.
# Require a nonempty path with finite values, complete positions and strictly
# increasing nonnegative times. Reject unsupported interpolation or optional
# fields. Apply speed scaling only once; use 1 for an already scaled path.
# Follow the submission, retry and completion rules in MotionStatus.
string request_id
float64 deadline_unix_s
string expected_instance_id
string expected_configuration_revision
trajectory_msgs/JointTrajectory trajectory
float64 speed_scale
---
bool ok
string message
bool accepted
string run_id
string state
string outcome
```

### GetArmInfo `srv` {/* #arm-srv-getarminfo-srv */}

`arm/srv/GetArmInfo.srv`

```rosidl
# Change instance_id on restart and configuration_revision when the frame,
# joint set, limits or motion configuration changes.
# Joint names must be unique within this arm.
# Limits follow joint_names; an empty pair of arrays means unavailable.
# Advertise only supported operations by leaf name (e.g. move_joints).
# Each motion operation includes its matching status and cancel endpoints.
# enable_policy: REQUIRED or NOT_APPLICABLE. Never infer enable from IDLE.
---
bool ok
string message
string instance_id
string configuration_revision
string base_frame_id
string controlled_frame_id
string[] joint_names
float64[] lower_limits_rad
float64[] upper_limits_rad
string[] operations
string[] path_types
string enable_policy
```

### GetArmState `srv` {/* #arm-srv-getarmstate-srv */}

`arm/srv/GetArmState.srv`

```rosidl
# Read a single acquisition with the same semantics as the state stream.
---
bool ok
string message
arm/ArmState state
```

### MotionStatus `srv` {/* #arm-srv-motionstatus-srv */}

`arm/srv/MotionStatus.srv`

```rosidl
# MoveJoints, MovePose and ExecuteTrajectory share these submission rules:
# Require a nonempty request_id and finite speed_scale in (0, 1].
# Before dispatch, require a finite Unix deadline in the next 300 seconds
# and check any nonempty instance and configuration revision preconditions.
# Reject a mismatch. Identical retries return the retained run; reject
# changed parameters for a retained ID. Never dispatch an expired retry.
# Acceptance does not establish arrival.
#
# Set exactly one of run_id or request_id. Lookup is read-only.
# Clients generate unique request IDs. Providers issue unique run IDs.
# Neither ID may be recycled across instances or operation families.
# Retain active runs. Keep results until the later of the dispatch
# deadline and 60 seconds after completion.
# After that, expired records may return known=false. Reject new work
# when capacity is full rather than evicting unexpired requests.
# known=false or INDETERMINATE is not permission to replay a command.
# state reports execution progress (PENDING, RUNNING) or a terminal result
# (SUCCEEDED, FAILED, CANCELED, TIMEOUT). outcome independently reports
# PENDING_RESULT, CONFIRMED or INDETERMINATE. Only confirmed success
# establishes completion. Retained terminal results must not change.
string run_id
string request_id
---
bool ok
string message
bool known
string run_id
string request_id
string state
string outcome
```

### MoveJoints `srv` {/* #arm-srv-movejoints-srv */}

`arm/srv/MoveJoints.srv`

```rosidl
# Specify every controlled joint exactly once, in any order. Match finite
# positions in radians by name. Reject unknown joints and positions outside
# joint limits before dispatch.
# Follow the submission, retry and completion rules in MotionStatus.
string request_id
float64 deadline_unix_s
string expected_instance_id
string expected_configuration_revision
string[] joint_names
float64[] positions_rad
float64 speed_scale
---
bool ok
string message
bool accepted
string run_id
string state
string outcome
```

### MovePose `srv` {/* #arm-srv-movepose-srv */}

`arm/srv/MovePose.srv`

```rosidl
# The target is the pose of controlled_frame_id expressed in frame_id.
# Require finite x, y, z coordinates in metres and a unit xyzw quaternion. Reject
# unsupported frames and path types; never substitute CONTROLLER_PTP
# for CARTESIAN_LINEAR. A pose target does not fix a joint configuration.
# Follow the submission, retry and completion rules in MotionStatus.
string request_id
float64 deadline_unix_s
string expected_instance_id
string expected_configuration_revision
string frame_id
string controlled_frame_id
float64[] position_m
float64[] quaternion_xyzw
string path_type
float64 speed_scale
---
bool ok
string message
bool accepted
string run_id
string state
string outcome
```

### SolveIK `srv` {/* #arm-srv-solveik-srv */}

`arm/srv/SolveIK.srv`

```rosidl
# Solve for the controlled frame reported by GetArmInfo. Supply finite x, y, z
# in metres and a unit quaternion in frame_id. A solution does not certify
# path feasibility or collision clearance. Never dispatch motion.
string frame_id
float64[] position_m
float64[] quaternion_xyzw
---
bool ok
string message
string[] joint_names
float64[] positions_rad
```

### Stop `srv` {/* #arm-srv-stop-srv */}

`arm/srv/Stop.srv`

```rosidl
# Stop the arm, including queued motion. Acceptance alone is not a stop.
# stopped requires both stationary_confirmed and queue_cleared.
# Report false for any unconfirmed condition. This is not an emergency stop.
---
bool ok
string message
bool accepted
bool stopped
bool stationary_confirmed
bool queue_cleared
```

## asr

### AsrAudioChunk `msg` {/* #asr-msg-asraudiochunk-msg */}

`asr/msg/AsrAudioChunk.msg`

```rosidl
# Audio chunk sent by client during streaming ASR recognition.
audio/msg/AudioChunk chunk
```

### Recognize `srv` {/* #asr-srv-recognize-srv */}

`asr/srv/Recognize.srv`

```rosidl
# ASR one-shot recognition
# Contract: robonix/service/speech/asr
# Caller sends raw audio bytes; service returns a transcript string.
uint8[] audio_data
string encoding       # e.g. "pcm_s16le", "opus", "mp3"
uint32 sample_rate_hz # e.g. 16000
string language       # BCP-47, e.g. "zh-CN", "en-US", "" = auto-detect
---
string text           # recognised transcript (empty if silent / error)
float32 confidence    # 0.0 – 1.0; 0.0 if unavailable
string error          # non-empty on failure
```

### RecognizeStream `srv` {/* #asr-srv-recognizestream-srv */}

`asr/srv/RecognizeStream.srv`

```rosidl
# ASR streaming recognition (bidirectional stream).
# Client streams AsrAudioChunk; server streams RecognizeStreamEvent.
# Request/Response sections are the per-message stream element types.
asr/AsrAudioChunk chunk
---
asr/RecognizeStreamEvent event
```

### RecognizeStreamEvent `msg` {/* #asr-msg-recognizestreamevent-msg */}

`asr/msg/RecognizeStreamEvent.msg`

```rosidl
# Event streamed back by the ASR service during streaming recognition.

uint8 PARTIAL = 0
uint8 FINAL   = 1
uint8 ERROR   = 2
uint8 event_type

string text             # recognised text so far (partial or final)
float32 confidence      # 0.0 – 1.0
string language         # detected language (BCP-47)
bool is_final           # true when this is the final recognition result
string error            # non-empty on error
```

## audio

### AudioChunk `msg` {/* #audio-msg-audiochunk-msg */}

`audio/msg/AudioChunk.msg`

```rosidl
# A chunk of raw or encoded audio data.
# Used as the stream element for mic topic_out, speaker topic_in,
# ASR streaming, and TTS streaming.

uint64 timestamp_ns       # nanoseconds since epoch (replaces std_msgs/Header for portability)
uint8[] data              # raw or encoded audio bytes
uint32 sequence           # monotonically increasing within a session
float32 duration_s        # duration of this chunk in seconds (0 if unknown)
```

### AudioConfig `msg` {/* #audio-msg-audioconfig-msg */}

`audio/msg/AudioConfig.msg`

```rosidl
# Audio configuration descriptor for speech services.
# Shared across ASR, TTS, mic, and speaker primitives.

string encoding           # e.g. "pcm_s16le", "pcm_f32le", "opus", "mp3"
uint32 sample_rate_hz     # e.g. 16000, 22050, 44100
uint32 channels           # 1 = mono, 2 = stereo
uint32 bits_per_sample    # e.g. 16 for pcm_s16le
```

### AudioDevice `msg` {/* #audio-msg-audiodevice-msg */}

`audio/msg/AudioDevice.msg`

```rosidl
# One OS-level audio device that a multi-device audio cap's driver can
# route to internally. NOT a robonix cap — robonix caps stay 1:1 with
# packages. This message describes the driver's internal routing table:
# `robonix.primitive.audio.alsa` (one cap) drives many ALSA "hw:X,Y"
# devices, this is one row of that table.
#
# Each impl owns its own id space — sounddevice uses integer indices,
# ALSA uses "hw:0,0", PulseAudio uses sink names, etc. The id string
# round-trips back via SelectAudioDevice; only the impl needs to know
# what it means.

string id                 # impl-specific stable identifier
string name               # human-readable name (shown in pickers)
string kind               # "input" | "output" | "duplex"
bool is_default           # true if this is the OS-level default for its kind
uint32 channels           # max channels at the impl's preferred rate
string note               # free-form hint: "bluetooth" / "usb" / "airpods"
                          # — pickers can warn or auto-skip on these
```

### GetAudioBridgeInfo `srv` {/* #audio-srv-getaudiobridgeinfo-srv */}

`audio/srv/GetAudioBridgeInfo.srv`

```rosidl
# robonix/primitive/audio/bridge_info -- return the reverse-audio listener
# that a robonix-client should connect to. Only the client-bridge provider
# exposes this optional contract; fixed local audio drivers do not need it.
---
bool reverse
string endpoint          # ws://<robot-reachable-host>:<port>/client, or empty
bool connected           # whether a client currently has an active session
string detail
```

### ListAudioDevices `srv` {/* #audio-srv-listaudiodevices-srv */}

`audio/srv/ListAudioDevices.srv`

```rosidl
# robonix/primitive/audio/list_devices — enumerate every input + output
# device the audio impl can drive. Implementations that wrap a single
# fixed device (e.g. an embedded board with one mic and one speaker)
# may return UNIMPLEMENTED; consumers must treat that as "the primitive
# id is the device".
---
audio/msg/AudioDevice[] devices
string current_input_id     # id currently in use for input streams,
                            # "" if the OS default is in effect
string current_output_id    # id currently in use for output streams,
                            # "" if the OS default is in effect
```

### SelectAudioDevice `srv` {/* #audio-srv-selectaudiodevice-srv */}

`audio/srv/SelectAudioDevice.srv`

```rosidl
# robonix/primitive/audio/select_device — pin a specific device for
# subsequent mic / speaker streams from this cap. The impl is free to
# reopen its sounddevice / ALSA / WS handle synchronously or lazily
# (next stream call). Empty `id` resets to the OS default.
#
# Errors:
#   ok=false + error="unknown id"           — id not in ListAudioDevices
#   ok=false + error="device busy"          — currently streaming, can't switch
#   ok=false + error="kind mismatch"        — id is input but kind=output etc.

string kind     # "input" | "output"
string id       # AudioDevice.id from ListAudioDevices, or "" for default
---
bool ok
string error
```

## builtin_interfaces

### Duration `msg` {/* #builtin-interfaces-msg-duration-msg */}

`builtin_interfaces/msg/Duration.msg`

```rosidl
# This message defines a duration (seconds + nanoseconds).
int32 sec
uint32 nanosec
```

### Duration `msg` {/* #rcl-interfaces-builtin-interfaces-msg-duration-msg */}

`rcl_interfaces/builtin_interfaces/msg/Duration.msg`

```rosidl
# Duration defines a period between two time points.
# Messages of this datatype are of ROS Time following this design:
# https://design.ros2.org/articles/clock_and_time.html

# The seconds component, valid over all int32 values.
int32 sec

# The nanoseconds component, valid in the range [0, 1e9), to be added to the seconds component.
# e.g.
# The duration -1.7 seconds is represented as {sec: -2, nanosec: 3e8}
# The duration 1.7 seconds is represented as {sec: 1, nanosec: 7e8}
uint32 nanosec
```

### Time `msg` {/* #builtin-interfaces-msg-time-msg */}

`builtin_interfaces/msg/Time.msg`

```rosidl
# This message communicates ROS Time defined in the ROS Time message spec.
int32 sec
uint32 nanosec
```

### Time `msg` {/* #rcl-interfaces-builtin-interfaces-msg-time-msg */}

`rcl_interfaces/builtin_interfaces/msg/Time.msg`

```rosidl
# This message communicates ROS Time defined here:
# https://design.ros2.org/articles/clock_and_time.html

# The seconds component, valid over all int32 values.
int32 sec

# The nanoseconds component, valid in the range [0, 1e9), to be added to the seconds component.
# e.g.
# The time -1.7 seconds is represented as {sec: -2, nanosec: 3e8}
# The time 1.7 seconds is represented as {sec: 1, nanosec: 7e8}
uint32 nanosec
```

## camera

### Capture `srv` {/* #camera-srv-capture-srv */}

`camera/srv/Capture.srv`

```rosidl
# Capture a rectified color image with optional registered depth.
# Return ok=false if any requested modality is unavailable. For RGB only,
# leave images.depth empty and set depth_valid=false.
bool require_depth
---
bool ok
string message
# The sensor and sample IDs identify the acquisition. Change the revision
# when the image mode, calibration or rectification changes.
string sensor_id
string sample_id
string calibration_revision
# Both images use the color optical frame and the same Unix acquisition
# stamp. Include clock uncertainty and any depth skew in the time bound.
# Use rgb8, bgr8 or mono8 for color. Registered depth contains axial
# distances in 32FC1 metres (nonfinite or nonpositive means invalid).
camera/RGBD images
bool depth_valid
sensor_msgs/CameraInfo camera_info # Same header and dimensions as color.
float64 timestamp_uncertainty_s
float64 age_s # Sample age in seconds when the provider returned it.
```

### GetCameraImage `srv` {/* #camera-srv-getcameraimage-srv */}

`camera/srv/GetCameraImage.srv`

```rosidl
# robonix/primitive/camera/snapshot or depth_snapshot — on-demand single frame (RGB or depth encoding).
---
sensor_msgs/Image image
```

### RGBD `msg` {/* #camera-msg-rgbd-msg */}

`camera/msg/RGBD.msg`

```rosidl
# Synchronized RGB-D image pair
# rgb and depth share the same timestamp for alignment
sensor_msgs/Image rgb
sensor_msgs/Image depth
```

## chassis

### ExecuteMoveCommand `srv` {/* #chassis-srv-executemovecommand-srv */}

`chassis/srv/ExecuteMoveCommand.srv`

```rosidl
MoveCommand command
---
std_msgs/String status
```

### MoveCommand `msg` {/* #chassis-msg-movecommand-msg */}

`chassis/msg/MoveCommand.msg`

```rosidl
# Payload for robonix/primitive/chassis/move. Three modes — driver picks
# whichever is non-zero, in priority order:
#
#   1. forward_m  != 0 → drive straight by that signed distance (m).
#                        Driver picks a sensible linear speed and computes
#                        how long to run cmd_vel. positive = forward.
#   2. rotate_deg != 0 → in-place yaw rotation by that signed angle (deg).
#                        Driver picks angular speed; positive = CCW.
#   3. velocity mode  → use linear_*/angular_* fields directly (cmd_vel-
#                        style twist). `duration_sec > 0` overrides the
#                        deployment-owned driver default;
#                        `duration_sec == 0` keeps that default.
#
# Modes are exclusive: forward_m takes priority over rotate_deg over the
# velocity fields. Distance / angle modes are the recommended shortcuts
# for an LLM driving the robot — "rotate 360°" or "move forward 1 m" map
# directly without the agent having to guess a velocity-time product.
float64 linear_x
float64 linear_y
float64 linear_z
float64 angular_x
float64 angular_y
float64 angular_z
float64 duration_sec
float64 forward_m
float64 rotate_deg
```

### SetGait `srv` {/* #chassis-srv-setgait-srv */}

`chassis/srv/SetGait.srv`

```rosidl
# SPDX-License-Identifier: MulanPSL-2.0
string value
---
bool confirmed
string detail
```

### SetMode `srv` {/* #chassis-srv-setmode-srv */}

`chassis/srv/SetMode.srv`

```rosidl
# SPDX-License-Identifier: MulanPSL-2.0
string value
---
bool confirmed
string detail
```

### Stop `srv` {/* #chassis-srv-stop-srv */}

`chassis/srv/Stop.srv`

```rosidl
# Legacy unregistered stop IDL. No contract TOML references this file.
---
bool success
string message
```

## chronos

### AffineDomainQuality `msg` {/* #chronos-msg-affinedomainquality-msg */}

`chronos/msg/AffineDomainQuality.msg`

```rosidl
# Synchronization states mirror Chronos DomainState.
uint8 STATE_INITIALIZING=0
uint8 STATE_TRACKING=1
uint8 STATE_HOLDOVER=2
uint8 STATE_RESET=3
uint8 STATE_UNSYNCED=4
uint8 STATE_FAULT=5

string domain_id
uint64 generation
uint64 reference_generation
uint64 model_version
uint8 state
uint64 accepted_observations
uint64 rejected_observations
# When a has_* field is false, consumers ignore and encoders clear its payload.
bool has_last_observation_age
uint64 last_observation_age_ns
bool has_uncertainty
uint64 uncertainty_ns
string reason
```

### ClockModelParameters `msg` {/* #chronos-msg-clockmodelparameters-msg */}

`chronos/msg/ClockModelParameters.msg`

```rosidl
# Synchronization states mirror Chronos DomainState.
uint8 STATE_INITIALIZING=0
uint8 STATE_TRACKING=1
uint8 STATE_HOLDOVER=2
uint8 STATE_RESET=3
uint8 STATE_UNSYNCED=4
uint8 STATE_FAULT=5

# Identity belongs to these coefficients and may predate current domain status.
uint64 generation
uint64 reference_generation
uint64 model_version
uint8 state
int64 device_anchor_ns
int64 reference_anchor_ns
# Round (normalized_device_ns - device_anchor_ns) * rate_adjust_ppb / 1e9
# to the nearest integer, with ties away from zero.
int64 rate_adjust_ppb
int64 residual_offset_ns
uint64 uncertainty_ns
int64 valid_from_device_ns
int64 valid_until_device_ns
uint64 sample_count
uint64 last_observation_steady_ns
# When has_wrap_period=false, consumers ignore wrap_period_ns; encoders set it to zero.
bool has_wrap_period
uint64 wrap_period_ns
int64 latest_raw_device_ns
int64 wrap_offset_ns
```

### ClockModelSnapshot `msg` {/* #chronos-msg-clockmodelsnapshot-msg */}

`chronos/msg/ClockModelSnapshot.msg`

```rosidl
# Synchronization states mirror Chronos DomainState.
uint8 STATE_INITIALIZING=0
uint8 STATE_TRACKING=1
uint8 STATE_HOLDOVER=2
uint8 STATE_RESET=3
uint8 STATE_UNSYNCED=4
uint8 STATE_FAULT=5

# These fields describe current domain status.
string domain_id
uint64 generation
uint64 reference_generation
uint64 model_version
uint8 state
string reason

# model identity is carried separately because retained coefficients may be older.
# When has_model=false, consumers ignore model and encoders clear its payload.
bool has_model
chronos/msg/ClockModelParameters model
```

### ClockModelsSnapshot `msg` {/* #chronos-msg-clockmodelssnapshot-msg */}

`chronos/msg/ClockModelsSnapshot.msg`

```rosidl
# Complete affine-domain model view for late-joining consumers.
uint64 published_steady_ns
uint64 reference_generation
chronos/msg/ClockModelSnapshot[] domains
```

### ClockQualitySnapshot `msg` {/* #chronos-msg-clockqualitysnapshot-msg */}

`chronos/msg/ClockQualitySnapshot.msg`

```rosidl
# report_available=false is valid before the first successful reference sample;
# consumers must ignore the reference, observed_steady_ns, and domain arrays.
# Encoders set those ignored payloads to their default or empty values.
bool report_available
uint64 observed_steady_ns
chronos/msg/ReferenceQuality reference
chronos/msg/RefreshHealth refresh_health
chronos/msg/DirectDomainQuality[] direct_domains
chronos/msg/AffineDomainQuality[] affine_domains
```

### DirectDomainQuality `msg` {/* #chronos-msg-directdomainquality-msg */}

`chronos/msg/DirectDomainQuality.msg`

```rosidl
# Timestamp scale values mirror Chronos TimestampScaleKind.
uint8 TIME_SCALE_LINUX_SYSTEM=0
uint8 TIME_SCALE_ROS_TIME=1
uint8 TIME_SCALE_DEVICE_UPTIME=2

string domain_id
uint8 time_scale
uint64 reference_generation
bool reference_available
bool reference_verified
uint64 uncertainty_ns
string reason
```

### GetWallTime `srv` {/* #chronos-srv-getwalltime-srv */}

`chronos/srv/GetWallTime.srv`

```rosidl
---
# Current wall time in RFC 3339 with the Chronos process's local UTC offset.
string datetime
```

### ObserveDeviceTimestamp `srv` {/* #chronos-srv-observedevicetimestamp-srv */}

`chronos/srv/ObserveDeviceTimestamp.srv`

```rosidl
# Raw device time only; Chronos captures the reference at its own ingress.
string domain_id
string session_id
uint64 device_generation
# Increase within a session and device generation. An identity change resets
# the model and returns accepted=false. Submit the next fresh observation.
uint64 sequence_id
int64 device_timestamp_ns
---
# True only after the core accepts the observation, not merely queue admission.
bool accepted
string reason
```

### ReferenceQuality `msg` {/* #chronos-msg-referencequality-msg */}

`chronos/msg/ReferenceQuality.msg`

```rosidl
# Reference-clock evidence from one coherent Chronos sample.
int64 timestamp_ns
uint64 generation
bool generation_changed
uint64 uncertainty_ns
bool available
bool verified
string reason
```

### RefreshFailure `msg` {/* #chronos-msg-refreshfailure-msg */}

`chronos/msg/RefreshFailure.msg`

```rosidl
# One continuing Chronos quality-refresh failure.
# When a has_* field is false, consumers ignore and encoders clear its payload.
string message
uint64 consecutive_failures
bool has_first_observed_steady
uint64 first_observed_steady_ns
bool has_last_observed_steady
uint64 last_observed_steady_ns
```

### RefreshHealth `msg` {/* #chronos-msg-refreshhealth-msg */}

`chronos/msg/RefreshHealth.msg`

```rosidl
# Refresh health is separate from clock evidence so initial failure is reportable.
# When a has_* field is false, consumers ignore and encoders clear its payload.
bool has_last_successful_refresh_steady
uint64 last_successful_refresh_steady_ns
bool has_failure
chronos/msg/RefreshFailure failure
```

## clock_msgs

### ClockStatus `msg` {/* #clock-msgs-msg-clockstatus-msg */}

`clock_msgs/msg/ClockStatus.msg`

```rosidl
uint32 STATE_UNSPECIFIED=0
uint32 STATE_LOCKED=1
uint32 STATE_HOLDOVER=2
uint32 STATE_UNSYNCED=3
uint32 STATE_FAULT=4

string domain_id
uint64 generation
uint64 sequence_id
uint32 state
string grandmaster_id
uint32 observed_domain_number
int64 master_offset_ns
uint64 mean_path_delay_ns
uint64 uncertainty_ns
uint64 sample_age_ns
string source
string reason
```

### ClockStatusError `msg` {/* #clock-msgs-msg-clockstatuserror-msg */}

`clock_msgs/msg/ClockStatusError.msg`

```rosidl
uint32 NONE=0
uint32 UNKNOWN_DOMAIN=1
uint32 STATUS_UNAVAILABLE=2
uint32 INVALID_STATUS=3
uint32 INCOMPATIBLE_TIME_SCALE=4
uint32 INTERNAL=5

uint32 code
string message
```

### GetClockStatus `srv` {/* #clock-msgs-srv-getclockstatus-srv */}

`clock_msgs/srv/GetClockStatus.srv`

```rosidl
uint32 schema_version
string domain_id
---
bool ok
ClockStatusError error
ClockStatus status
```

### WatchClockStatus `srv` {/* #clock-msgs-srv-watchclockstatus-srv */}

`clock_msgs/srv/WatchClockStatus.srv`

```rosidl
uint32 schema_version
string domain_id
---
ClockStatus status
```

## composition_interfaces

### ListNodes `srv` {/* #rcl-interfaces-composition-interfaces-srv-listnodes-srv */}

`rcl_interfaces/composition_interfaces/srv/ListNodes.srv`

```rosidl
---
# List of full node names including namespace.
string[] full_node_names
# corresponding unique ids (must have same length as full_node_names).
uint64[] unique_ids
```

### LoadNode `srv` {/* #rcl-interfaces-composition-interfaces-srv-loadnode-srv */}

`rcl_interfaces/composition_interfaces/srv/LoadNode.srv`

```rosidl
# The ROS package in which the composable node can be found.
string package_name

# A plugin within the ROS package "package_name".
string plugin_name

# The assigned name of the composable node. Leave empty to use the node's
# default name.
string node_name

# The assigned namespace of the composable node. Leave empty to use the node's
# default namespace.
string node_namespace

# The assigned log level of the composable node. Enum values are found in
# message rcl_interfaces/Log.
uint8 log_level

# Remapping rules for this composable node.
#
# For more info about static_remapping rules and their syntax, see
# https://design.ros2.org/articles/static_remapping.html
# TODO(sloretz) rcl_interfaces message for remap rules?
string[] remap_rules

# The Parameters of this composable node to set.
rcl_interfaces/Parameter[] parameters

# key/value arguments that are specific to a type of container process.
rcl_interfaces/Parameter[] extra_arguments
---
# True if the node was successfully loaded.
bool success

# Human readable error message if success is false, else empty string.
string error_message

# Name of the loaded composable node (including namespace).
string full_node_name

# A unique identifier for the loaded node.
uint64 unique_id
```

### UnloadNode `srv` {/* #rcl-interfaces-composition-interfaces-srv-unloadnode-srv */}

`rcl_interfaces/composition_interfaces/srv/UnloadNode.srv`

```rosidl
# Container specific unique id of a loaded node.
uint64 unique_id
---
# True if the node existed and was unloaded.
bool success

# Human readable error message if success is false, else empty string.
string error_message
```

## diagnostic_msgs

### AddDiagnostics `srv` {/* #common-interfaces-diagnostic-msgs-srv-adddiagnostics-srv */}

`common_interfaces/diagnostic_msgs/srv/AddDiagnostics.srv`

```rosidl
# This service is used as part of the process for loading analyzers at runtime,
# and should be used by a loader script or program, not as a standalone service.
# Information about dynamic addition of analyzers can be found at
# http://wiki.ros.org/diagnostics/Tutorials/Adding%20Analyzers%20at%20Runtime

# The load_namespace parameter defines the namespace where parameters for the
# initialization of analyzers in the diagnostic aggregator have been loaded. The
# value should be a global name (i.e. /my/name/space), not a relative
# (my/name/space) or private (~my/name/space) name. Analyzers will not be added
# if a non-global name is used. The call will also fail if the namespace
# contains parameters that follow a namespace structure that does not conform to
# that expected by the analyzer definitions. See
# http://wiki.ros.org/diagnostics/Tutorials/Configuring%20Diagnostic%20Aggregators
# and http://wiki.ros.org/diagnostics/Tutorials/Using%20the%20GenericAnalyzer
# for examples of the structure of yaml files which are expected to have been
# loaded into the namespace.
string load_namespace
---

# True if diagnostic aggregator was updated with new diagnostics, False
# otherwise. A false return value means that either there is a bond in the
# aggregator which already used the requested namespace, or the initialization
# of analyzers failed.
bool success

# Message with additional information about the success or failure
string message
```

### DiagnosticArray `msg` {/* #common-interfaces-diagnostic-msgs-msg-diagnosticarray-msg */}

`common_interfaces/diagnostic_msgs/msg/DiagnosticArray.msg`

```rosidl
# This message is used to send diagnostic information about the state of the robot.
std_msgs/Header header # for timestamp
DiagnosticStatus[] status # an array of components being reported on
```

### DiagnosticStatus `msg` {/* #common-interfaces-diagnostic-msgs-msg-diagnosticstatus-msg */}

`common_interfaces/diagnostic_msgs/msg/DiagnosticStatus.msg`

```rosidl
# This message holds the status of an individual component of the robot.

# Possible levels of operations.
byte OK=0
byte WARN=1
byte ERROR=2
byte STALE=3

# Level of operation enumerated above.
byte level
# A description of the test/component reporting.
string name
# A description of the status.
string message
# A hardware unique string.
string hardware_id
# An array of values associated with the status.
KeyValue[] values

```

### KeyValue `msg` {/* #common-interfaces-diagnostic-msgs-msg-keyvalue-msg */}

`common_interfaces/diagnostic_msgs/msg/KeyValue.msg`

```rosidl
# What to label this value when viewing.
string key
# A value to track over time.
string value
```

### SelfTest `srv` {/* #common-interfaces-diagnostic-msgs-srv-selftest-srv */}

`common_interfaces/diagnostic_msgs/srv/SelfTest.srv`

```rosidl
---
string id
byte passed
DiagnosticStatus[] status
```

## drone

### Hover `srv` {/* #drone-srv-hover-srv */}

`drone/srv/Hover.srv`

```rosidl
---
std_msgs/String status
```

### Land `srv` {/* #drone-srv-land-srv */}

`drone/srv/Land.srv`

```rosidl
---
std_msgs/String status
```

### Rth `srv` {/* #drone-srv-rth-srv */}

`drone/srv/Rth.srv`

```rosidl
---
std_msgs/String status
```

### State `srv` {/* #drone-srv-state-srv */}

`drone/srv/State.srv`

```rosidl
---
float32 altitude     # altitude relative to the takeoff point, in metres
string  flight_mode  # current flight mode reported by the provider
bool    in_air       # whether the drone is currently airborne
```

### Takeoff `srv` {/* #drone-srv-takeoff-srv */}

`drone/srv/Takeoff.srv`

```rosidl
float32 altitude  # target altitude relative to the takeoff point, in metres; a value <= 0 uses the provider default
---
std_msgs/String status
```

## executor

### CancelAll `srv` {/* #executor-srv-cancelall-srv */}

`executor/srv/CancelAll.srv`

```rosidl
string session_token
---
bool success
```

### CapabilitySpec `msg` {/* #executor-msg-capabilityspec-msg */}

`executor/msg/CapabilitySpec.msg`

```rosidl
# LLM-facing capability description. Pilot builds one of these per
# (provider_id, contract_id) pair it wants to expose to the model.
string provider_id
string contract_id
string description
string input_schema_json
```

### ControlPlan `srv` {/* #executor-srv-controlplan-srv */}

`executor/srv/ControlPlan.srv`

```rosidl
string action
string plan_id
uint64 wait_ms
string session_token
---
bool success
bool completed
string message
string error
```

### Execute `srv` {/* #executor-srv-execute-srv */}

`executor/srv/Execute.srv`

```rosidl
pilot/Plan plan
---
executor/RtdlEvent event
```

### ExecuteStream `srv` {/* #executor-srv-executestream-srv */}

`executor/srv/ExecuteStream.srv`

```rosidl
executor/ExecuteStreamInput input
---
executor/RtdlEvent event
```

### ExecuteStreamInput `msg` {/* #executor-msg-executestreaminput-msg */}

`executor/msg/ExecuteStreamInput.msg`

```rosidl
# One plan per stream. START occurs exactly once and must be first.
uint32 message_kind
uint32 START=0
uint32 NODE=1
uint32 CLOSE=2
uint32 END=3

# START fields.
string plan_id
string session_id
uint32 round

# NODE indices start at zero and increase by one. Only node zero has no parent.
# Parents must already exist and be open sequence/parallel nodes.
uint32 node_index
bool has_parent
uint32 parent_index
# children must be empty: Executor reconstructs them in arrival order.
# do carries a complete CapabilityCall and never receives CLOSE.
pilot/RtdlNode node

# CLOSE uses node_index, exactly once per operator, innermost first.
# END requires a root and all operators closed. Invalid input terminates with
# invalid_argument; capability failures remain ordinary RtdlEvent messages.

# START only. Executor consumes the Keystone credential before admitting the plan.
string auth_session_token
```

### ListActivePlans `srv` {/* #executor-srv-listactiveplans-srv */}

`executor/srv/ListActivePlans.srv`

```rosidl
---
bool success
string plans_json
string error
```

### RtdlEvent `msg` {/* #executor-msg-rtdlevent-msg */}

`executor/msg/RtdlEvent.msg`

```rosidl
uint32 event_kind
uint32 PLAN_STARTED=0
uint32 NODE_STATE=1
uint32 PLAN_COMPLETE=2
RtdlPlanStarted plan_started
pilot/RtdlNodeState node_state
RtdlPlanComplete plan_complete
```

### RtdlPlanComplete `msg` {/* #executor-msg-rtdlplancomplete-msg */}

`executor/msg/RtdlPlanComplete.msg`

```rosidl
# Correlates with Plan.plan_id.
string plan_id
bool any_failed
```

### RtdlPlanStarted `msg` {/* #executor-msg-rtdlplanstarted-msg */}

`executor/msg/RtdlPlanStarted.msg`

```rosidl
string plan_id
```

## geometry_msgs

### Accel `msg` {/* #common-interfaces-geometry-msgs-msg-accel-msg */}

`common_interfaces/geometry_msgs/msg/Accel.msg`

```rosidl
# This expresses acceleration in free space broken into its linear and angular parts.
Vector3  linear
Vector3  angular
```

### AccelStamped `msg` {/* #common-interfaces-geometry-msgs-msg-accelstamped-msg */}

`common_interfaces/geometry_msgs/msg/AccelStamped.msg`

```rosidl
# An accel with reference coordinate frame and timestamp
std_msgs/Header header
Accel accel
```

### AccelWithCovariance `msg` {/* #common-interfaces-geometry-msgs-msg-accelwithcovariance-msg */}

`common_interfaces/geometry_msgs/msg/AccelWithCovariance.msg`

```rosidl
# This expresses acceleration in free space with uncertainty.

Accel accel

# Row-major representation of the 6x6 covariance matrix
# The orientation parameters use a fixed-axis representation.
# In order, the parameters are:
# (x, y, z, rotation about X axis, rotation about Y axis, rotation about Z axis)
float64[36] covariance
```

### AccelWithCovarianceStamped `msg` {/* #common-interfaces-geometry-msgs-msg-accelwithcovariancestamped-msg */}

`common_interfaces/geometry_msgs/msg/AccelWithCovarianceStamped.msg`

```rosidl
# This represents an estimated accel with reference coordinate frame and timestamp.
std_msgs/Header header
AccelWithCovariance accel
```

### Inertia `msg` {/* #common-interfaces-geometry-msgs-msg-inertia-msg */}

`common_interfaces/geometry_msgs/msg/Inertia.msg`

```rosidl
# Mass [kg]
float64 m

# Center of mass [m]
geometry_msgs/Vector3 com

# Inertia Tensor [kg-m^2]
#     | ixx ixy ixz |
# I = | ixy iyy iyz |
#     | ixz iyz izz |
float64 ixx
float64 ixy
float64 ixz
float64 iyy
float64 iyz
float64 izz
```

### InertiaStamped `msg` {/* #common-interfaces-geometry-msgs-msg-inertiastamped-msg */}

`common_interfaces/geometry_msgs/msg/InertiaStamped.msg`

```rosidl
# An Inertia with a time stamp and reference frame.

std_msgs/Header header
Inertia inertia
```

### Point `msg` {/* #common-interfaces-geometry-msgs-msg-point-msg */}

`common_interfaces/geometry_msgs/msg/Point.msg`

```rosidl
# This contains the position of a point in free space
float64 x
float64 y
float64 z
```

### Point32 `msg` {/* #common-interfaces-geometry-msgs-msg-point32-msg */}

`common_interfaces/geometry_msgs/msg/Point32.msg`

```rosidl
# This contains the position of a point in free space(with 32 bits of precision).
# It is recommended to use Point wherever possible instead of Point32.
#
# This recommendation is to promote interoperability.
#
# This message is designed to take up less space when sending
# lots of points at once, as in the case of a PointCloud.

float32 x
float32 y
float32 z
```

### PointStamped `msg` {/* #common-interfaces-geometry-msgs-msg-pointstamped-msg */}

`common_interfaces/geometry_msgs/msg/PointStamped.msg`

```rosidl
# This represents a Point with reference coordinate frame and timestamp

std_msgs/Header header
Point point
```

### Polygon `msg` {/* #common-interfaces-geometry-msgs-msg-polygon-msg */}

`common_interfaces/geometry_msgs/msg/Polygon.msg`

```rosidl
# A specification of a polygon where the first and last points are assumed to be connected

Point32[] points
```

### PolygonInstance `msg` {/* #common-interfaces-geometry-msgs-msg-polygoninstance-msg */}

`common_interfaces/geometry_msgs/msg/PolygonInstance.msg`

```rosidl
# A specification of a polygon where the first and last points are assumed to be connected
# It includes a unique identification field for disambiguating multiple instances

geometry_msgs/Polygon polygon
int64 id
```

### PolygonInstanceStamped `msg` {/* #common-interfaces-geometry-msgs-msg-polygoninstancestamped-msg */}

`common_interfaces/geometry_msgs/msg/PolygonInstanceStamped.msg`

```rosidl
# This represents a Polygon with reference coordinate frame and timestamp
# It includes a unique identification field for disambiguating multiple instances

std_msgs/Header header
geometry_msgs/PolygonInstance polygon
```

### PolygonStamped `msg` {/* #common-interfaces-geometry-msgs-msg-polygonstamped-msg */}

`common_interfaces/geometry_msgs/msg/PolygonStamped.msg`

```rosidl
# This represents a Polygon with reference coordinate frame and timestamp

std_msgs/Header header
Polygon polygon
```

### Pose `msg` {/* #common-interfaces-geometry-msgs-msg-pose-msg */}

`common_interfaces/geometry_msgs/msg/Pose.msg`

```rosidl
# A representation of pose in free space, composed of position and orientation.

Point position
Quaternion orientation
```

### Pose2D `msg` {/* #common-interfaces-geometry-msgs-msg-pose2d-msg */}

`common_interfaces/geometry_msgs/msg/Pose2D.msg`

```rosidl
# Deprecated as of Foxy and will potentially be removed in any following release.
# Please use the full 3D pose.

# In general our recommendation is to use a full 3D representation of everything and for 2D specific applications make the appropriate projections into the plane for their calculations but optimally will preserve the 3D information during processing.

# If we have parallel copies of 2D datatypes every UI and other pipeline will end up needing to have dual interfaces to plot everything. And you will end up with not being able to use 3D tools for 2D use cases even if they're completely valid, as you'd have to reimplement it with different inputs and outputs. It's not particularly hard to plot the 2D pose or compute the yaw error for the Pose message and there are already tools and libraries that can do this for you.# This expresses a position and orientation on a 2D manifold.

float64 x
float64 y
float64 theta
```

### PoseArray `msg` {/* #common-interfaces-geometry-msgs-msg-posearray-msg */}

`common_interfaces/geometry_msgs/msg/PoseArray.msg`

```rosidl
# An array of poses with a header for global reference.

std_msgs/Header header

Pose[] poses
```

### PoseStamped `msg` {/* #common-interfaces-geometry-msgs-msg-posestamped-msg */}

`common_interfaces/geometry_msgs/msg/PoseStamped.msg`

```rosidl
# A Pose with reference coordinate frame and timestamp

std_msgs/Header header
Pose pose
```

### PoseWithCovariance `msg` {/* #common-interfaces-geometry-msgs-msg-posewithcovariance-msg */}

`common_interfaces/geometry_msgs/msg/PoseWithCovariance.msg`

```rosidl
# This represents a pose in free space with uncertainty.

Pose pose

# Row-major representation of the 6x6 covariance matrix
# The orientation parameters use a fixed-axis representation.
# In order, the parameters are:
# (x, y, z, rotation about X axis, rotation about Y axis, rotation about Z axis)
float64[36] covariance
```

### PoseWithCovarianceStamped `msg` {/* #common-interfaces-geometry-msgs-msg-posewithcovariancestamped-msg */}

`common_interfaces/geometry_msgs/msg/PoseWithCovarianceStamped.msg`

```rosidl
# This expresses an estimated pose with a reference coordinate frame and timestamp

std_msgs/Header header
PoseWithCovariance pose
```

### Quaternion `msg` {/* #common-interfaces-geometry-msgs-msg-quaternion-msg */}

`common_interfaces/geometry_msgs/msg/Quaternion.msg`

```rosidl
# This represents an orientation in free space in quaternion form.

float64 x 0
float64 y 0
float64 z 0
float64 w 1
```

### QuaternionStamped `msg` {/* #common-interfaces-geometry-msgs-msg-quaternionstamped-msg */}

`common_interfaces/geometry_msgs/msg/QuaternionStamped.msg`

```rosidl
# This represents an orientation with reference coordinate frame and timestamp.

std_msgs/Header header
Quaternion quaternion
```

### Transform `msg` {/* #common-interfaces-geometry-msgs-msg-transform-msg */}

`common_interfaces/geometry_msgs/msg/Transform.msg`

```rosidl
# This represents the transform between two coordinate frames in free space.

Vector3 translation
Quaternion rotation
```

### TransformStamped `msg` {/* #common-interfaces-geometry-msgs-msg-transformstamped-msg */}

`common_interfaces/geometry_msgs/msg/TransformStamped.msg`

```rosidl
# This expresses a transform from coordinate frame header.frame_id
# to the coordinate frame child_frame_id at the time of header.stamp
#
# This message is mostly used by the
# <a href="https://index.ros.org/p/tf2/">tf2</a> package.
# See its documentation for more information.
#
# The child_frame_id is necessary in addition to the frame_id
# in the Header to communicate the full reference for the transform
# in a self contained message.

# The frame id in the header is used as the reference frame of this transform.
std_msgs/Header header

# The frame id of the child frame to which this transform points.
string child_frame_id

# Translation and rotation in 3-dimensions of child_frame_id from header.frame_id.
Transform transform
```

### Twist `msg` {/* #common-interfaces-geometry-msgs-msg-twist-msg */}

`common_interfaces/geometry_msgs/msg/Twist.msg`

```rosidl
# This expresses velocity in free space broken into its linear and angular parts.

Vector3  linear
Vector3  angular
```

### TwistStamped `msg` {/* #common-interfaces-geometry-msgs-msg-twiststamped-msg */}

`common_interfaces/geometry_msgs/msg/TwistStamped.msg`

```rosidl
# A twist with reference coordinate frame and timestamp

std_msgs/Header header
Twist twist
```

### TwistWithCovariance `msg` {/* #common-interfaces-geometry-msgs-msg-twistwithcovariance-msg */}

`common_interfaces/geometry_msgs/msg/TwistWithCovariance.msg`

```rosidl
# This expresses velocity in free space with uncertainty.

Twist twist

# Row-major representation of the 6x6 covariance matrix
# The orientation parameters use a fixed-axis representation.
# In order, the parameters are:
# (x, y, z, rotation about X axis, rotation about Y axis, rotation about Z axis)
float64[36] covariance
```

### TwistWithCovarianceStamped `msg` {/* #common-interfaces-geometry-msgs-msg-twistwithcovariancestamped-msg */}

`common_interfaces/geometry_msgs/msg/TwistWithCovarianceStamped.msg`

```rosidl
# This represents an estimated twist with reference coordinate frame and timestamp.

std_msgs/Header header
TwistWithCovariance twist
```

### Vector3 `msg` {/* #common-interfaces-geometry-msgs-msg-vector3-msg */}

`common_interfaces/geometry_msgs/msg/Vector3.msg`

```rosidl
# This represents a vector in free space.

# This is semantically different than a point.
# A vector is always anchored at the origin.
# When a transform is applied to a vector, only the rotational component is applied.

float64 x
float64 y
float64 z
```

### Vector3Stamped `msg` {/* #common-interfaces-geometry-msgs-msg-vector3stamped-msg */}

`common_interfaces/geometry_msgs/msg/Vector3Stamped.msg`

```rosidl
# This represents a Vector3 with reference coordinate frame and timestamp

# Note that this follows vector semantics with it always anchored at the origin,
# so the rotational elements of a transform are the only parts applied when transforming.

std_msgs/Header header
Vector3 vector
```

### VelocityStamped `msg` {/* #common-interfaces-geometry-msgs-msg-velocitystamped-msg */}

`common_interfaces/geometry_msgs/msg/VelocityStamped.msg`

```rosidl
# This expresses the timestamped velocity vector of a frame 'body_frame_id' in the reference frame 'reference_frame_id' expressed from arbitrary observation frame 'header.frame_id'.
# - If the 'body_frame_id' and 'header.frame_id' are identical, the velocity is observed and defined in the local coordinates system of the body
#   which is the usual use-case in mobile robotics and is also known as a body twist.

std_msgs/Header header
string body_frame_id
string reference_frame_id
Twist velocity
```

### Wrench `msg` {/* #common-interfaces-geometry-msgs-msg-wrench-msg */}

`common_interfaces/geometry_msgs/msg/Wrench.msg`

```rosidl
# This represents force in free space, separated into its linear and angular parts.

Vector3  force
Vector3  torque
```

### WrenchStamped `msg` {/* #common-interfaces-geometry-msgs-msg-wrenchstamped-msg */}

`common_interfaces/geometry_msgs/msg/WrenchStamped.msg`

```rosidl
# A wrench with reference coordinate frame and timestamp

std_msgs/Header header
Wrench wrench
```

## gnss

### GnssStatus `msg` {/* #gnss-msg-gnssstatus-msg */}

`gnss/msg/GnssStatus.msg`

```rosidl
# Status of one GNSS receiver for the latest navigation solution it reported.
#
# Providers publish this at least once per second, including while no position
# solution exists, so consumers can tell a receiver that is alive but unfixed
# from one that is disconnected or silent. The fix and velocity topic contracts
# carry the measurements themselves; this message carries solution quality,
# input ages, and the state of the receiver link and correction stream.
#
# Missing values are explicit: floating-point fields use NaN, integer and enum
# fields use their *_UNKNOWN constant, and text fields are empty. A freshly
# zero-initialized message is not a meaningful status; providers fill every
# field on each publish.

# Publish time on the provider clock; frame_id is the antenna frame used by
# the fix stream.
std_msgs/Header header

# Solution state of the latest sample. This is the authoritative solution
# quality field; consumers must use it and not re-derive quality elsewhere.
uint8 STATE_NO_DATA = 0
uint8 STATE_STALE = 1
uint8 STATE_NO_FIX = 2
uint8 STATE_SINGLE = 3
uint8 STATE_DGPS = 4
uint8 STATE_PPS = 5
uint8 STATE_RTK_FIXED = 6
uint8 STATE_RTK_FLOAT = 7
uint8 STATE_DEAD_RECKONING = 8
uint8 STATE_MANUAL = 9
uint8 STATE_SIMULATION = 10
uint8 STATE_UNKNOWN_QUALITY = 11
uint8 state

# GGA field 6 quality of the latest solution: 0 no fix, 1 single, 2 DGPS,
# 3 PPS, 4 RTK fixed, 5 RTK float, 6 dead reckoning; other values are
# receiver-specific. QUALITY_UNKNOWN when the receiver has not reported one.
# Debugging aid only; consumers must use `state`.
int8 QUALITY_UNKNOWN = -1
int8 receiver_quality

# Age in seconds on the provider clock: fix_age_s is the age of the latest
# position sample (valid or not), measurement_age_s the age of the latest
# receiver measurement. NaN before the first such sample.
float64 fix_age_s
float64 measurement_age_s

# Satellites used and HDOP from the latest GGA. SATELLITES_UNKNOWN and NaN
# when the receiver does not report them. HDOP must not be used to derive
# position covariance.
uint16 SATELLITES_UNKNOWN = 65535
uint16 satellites
float32 hdop

# Age of the receiver's differential corrections (GGA field 13) in seconds;
# NaN when not reported or when the receiver is not differential.
float32 differential_age_s

# Receiver UTC of the latest GGA exactly as reported (hhmmss.ss); empty when
# absent.
string utc_time

# Stamp of the NavSatFix sample this status corresponds to; fix_stamp_valid is
# false until the provider has published one.
builtin_interfaces/Time fix_stamp
bool fix_stamp_valid

# Source of the position covariance in the corresponding NavSatFix sample:
# whether the receiver reported it or the provider derived it. Consumers that
# require receiver-reported accuracy check for COVARIANCE_SOURCE_RECEIVER.
uint8 COVARIANCE_SOURCE_UNKNOWN = 0
uint8 COVARIANCE_SOURCE_RECEIVER = 1
uint8 COVARIANCE_SOURCE_DERIVED = 2
uint8 position_covariance_source

# Link to the receiver, transport-neutral. LINK_UP means the provider can
# exchange data with the receiver; link_error carries the provider diagnostic
# text when it is not up. Protocol-specific details and counters (serial
# errors, malformed NMEA sentences) are provider diagnostics, not part of
# this contract.
uint8 LINK_UNKNOWN = 0
uint8 LINK_UP = 1
uint8 LINK_DOWN = 2
uint8 link_state
string link_error

# Differential correction stream feeding the receiver, however it is
# delivered (NTRIP, radio, vendor service). correction_age_s is the age of the
# latest correction data received by the provider (NaN when none has
# arrived); corrections_fresh is the provider's judgement that corrections
# are current. Provider-specific phases and failures (connecting,
# authentication, retry) map to CORRECTION_DOWN.
uint8 CORRECTION_UNKNOWN = 0
uint8 CORRECTION_DISABLED = 1
uint8 CORRECTION_DOWN = 2
uint8 CORRECTION_UP = 3
uint8 correction_state
float32 correction_age_s
bool corrections_fresh

# Age of the latest velocity sample on the provider clock; NaN when no sample
# has been published. The velocity contract carries the sample with its
# stamp and frame.
float64 velocity_age_s

# Stamp of the published TwistStamped sample. The stamp is usable while that
# velocity is current and valid. A valid stamp can refer to a different
# receiver epoch than fix_stamp, for example during asynchronous updates.
builtin_interfaces/Time velocity_stamp
bool velocity_stamp_valid
bool velocity_matches_fix

# Receiver-reported horizontal speed accuracy in m/s for velocity_stamp.
# NaN if unavailable or if velocity_stamp_valid is false.
float64 speed_accuracy_mps

# Receiver measurement time in milliseconds for fix_stamp. Providers may use
# an arbitrary origin and unwrap receiver clock rollovers. Repeated receiver
# measurements keep the same value. Do not substitute ROS receipt time.
uint64 solution_epoch_ms
bool solution_epoch_valid
```

## gripper

### GetGripperInfo `srv` {/* #gripper-srv-getgripperinfo-srv */}

`gripper/srv/GetGripperInfo.srv`

```rosidl
# Metadata is static until restart. Discover supported operations through Atlas.
# Shared relative-setting rules for move, grip and open:
# Values must be finite in [0,1]. Zero selects that operation's configured
# default, never a setting left by an earlier command.
# Nonzero values require the corresponding configurable flag to be true.
# Reject invalid or unsupported values with ok=false before dispatch; never
# clamp, ignore them or substitute defaults. Flags are false for absent operations.
# Nonzero values map to the provider's configured usable range, possibly
# nonlinearly; equal values do not imply equal outputs across devices.
# Grip width flags describe requests with or without an expected object width.
# At least one is true when grip is declared; both are false when it is absent.
# Width bounds apply to the current fingertips and configuration, not nominal
# mechanical limits. A valid range is finite with 0 <= min <= max; zero width
# need not be reachable. Restart after changing fingertips or configuration.
# A valid max_opening_width_m is also the target of open, when supported.
# Unknown width bounds do not prevent providing open.
# Force bounds are the achievable normal grip force per gripping face, N: a
# hardware capability, not the configured relative_effort or a measurement.
# Leave force bounds invalid when this force convention or conversion is unknown.
---
bool ok                  # Query succeeded; metadata valid, not motion readiness.
string message           # Reason when ok = false; metadata then has no meaning.
bool grip_effort_configurable # Grip accepts non-default relative_effort.
bool move_speed_configurable
bool grip_speed_configurable
bool open_speed_configurable
bool opening_width_range_valid # False: range unknown; ignore both bounds.
float64 min_opening_width_m     # Minimum permitted clear width between gripping faces, m.
float64 max_opening_width_m     # Maximum permitted clear width between gripping faces, m.
bool gripping_force_range_valid # False: range unknown; ignore both bounds.
float64 min_gripping_force_n    # Minimum achievable grip force per gripping face, N.
float64 max_gripping_force_n    # Maximum achievable grip force per gripping face, N.
# Grip accepts requests with expected_object_width_valid=true.
bool grip_with_expected_object_width_supported
# Grip accepts requests with expected_object_width_valid=false.
bool grip_without_expected_object_width_supported
```

### GetGripperState `srv` {/* #gripper-srv-getgripperstate-srv */}

`gripper/srv/GetGripperState.srv`

```rosidl
# Use the same measurement, validity flags and acquisition stamp as
# gripper/state. An unknown or slipping grip is not an empty gripper.
---
bool ok
string message
gripper/GripperState state
string[] faults
```

### GraspState `msg` {/* #gripper-msg-graspstate-msg */}

`gripper/msg/GraspState.msg`

```rosidl
# Current device-reported contact state, not the result of a specific command.
# Command success, position arrival or a stall alone does not establish contact.
uint8 UNKNOWN=0          # No trustworthy contact observation.
uint8 NOT_HOLDING=1      # Device confirms no established grip.
uint8 HOLDING=2          # Contact established; no achieved-force guarantee.
uint8 SLIPPING=3         # Established contact is slipping according to the device.
```

### Grip `srv` {/* #gripper-srv-grip-srv */}

`gripper/srv/Grip.srv`

```rosidl
# Attempt to establish a grip, optionally for an expected object width.
# The expected width is a size criterion, not a jaw-position target.
# The provider applies its configured tolerances to the achieved opening.
# A width match alone does not prove contact or task success; observe state.
# Without an expected width, close adaptively; do not invent one.
# Reject unsupported request forms and nonfinite, negative or known-unsupported
# expected widths with ok=false before dispatch; never clamp.
# Shared relative-setting rules: gripper/srv/GetGripperInfo.srv.
float64 relative_effort # 0 = configured default; (0,1] = device-relative setting.
                        # Not measured force, newtons, or a safety force limit.
float64 relative_speed  # 0 = configured default; (0,1] = relative speed setting.
# True: expected_object_width_m is supplied as a grip-size criterion.
# False: no expected width; ignore expected_object_width_m.
bool expected_object_width_valid
float64 expected_object_width_m # Expected object width between gripping faces, m.
---
bool ok                 # Accepted and dispatched, not proof of contact.
string message          # Human-readable reason on rejection or dispatch failure.
```

### GripperState `msg` {/* #gripper-msg-gripperstate-msg */}

`gripper/msg/GripperState.msg`

```rosidl
# One acquisition round, not an atomic hardware snapshot.
# Publish at acquisition rate; only newly acquired readings are valid.
# Cached, failed or unsupported readings use opening_width_valid=false,
# grasp_state=UNKNOWN or motion_state=UNKNOWN for the affected observation.
bool opening_width_valid  # False: ignore opening_width_m.
float64 opening_width_m   # Measured clear width between current gripping faces, m.
                          # Finite and nonnegative when valid.
uint8 grasp_state         # GraspState constants; UNKNOWN invalidates the reading.
# Acquisition-round start in Unix epoch time; (sec=0, nanosec=0) means unknown.
# Convert device or simulation clocks to this base; never use publication time.
builtin_interfaces/Time stamp
uint8 motion_state        # MotionState constants; UNKNOWN invalidates the reading.
```

### MotionState `msg` {/* #gripper-msg-motionstate-msg */}

`gripper/msg/MotionState.msg`

```rosidl
# Current device-reported jaw motion, independent of contact and command results.
# Unchanged width or a successful dispatch alone does not prove stopped motion.
# STOPPED does not imply arrival, successful gripping or a safety-rated stop.
uint8 UNKNOWN=0          # No trustworthy current motion observation.
uint8 MOVING=1           # The device reports ongoing opening/closing motion.
uint8 STOPPED=2          # The device reports no ongoing opening/closing motion.
```

### Move `srv` {/* #gripper-srv-move-srv */}

`gripper/srv/Move.srv`

```rosidl
# Position at an absolute opening width, not an adaptive grip. Only providers with
# verified position control declare this capability. Observe state for arrival.
# Reject nonfinite, negative or known-unreachable widths; do not silently clamp.
# The primitive converts width to device coordinates; mapping need not be linear.
# Shared relative-setting rules: gripper/srv/GetGripperInfo.srv.
float64 opening_width_m # Target clear width between current gripping faces, m.
float64 relative_speed  # 0 = configured default; (0,1] = relative speed setting.
---
bool ok                 # Accepted and dispatched, not necessarily reached.
string message          # Human-readable reason on rejection or dispatch failure.
```

### Open `srv` {/* #gripper-srv-open-srv */}

`gripper/srv/Open.srv`

```rosidl
# Drive to info.max_opening_width_m when info.opening_width_range_valid=true;
# otherwise use the provider's configured, unreported open endpoint.
# Arrival can be inferred from state only with a known target and valid width
# feedback. This is not a stop, torque-off, sensor-zeroing or calibration command.
# Shared relative-setting rules: gripper/srv/GetGripperInfo.srv.
float64 relative_speed # 0 = configured default; (0,1] = relative speed setting.
---
bool ok                # Accepted and dispatched, not proof that the jaws opened.
string message         # Human-readable reason on rejection or dispatch failure.
```

### Stop `srv` {/* #gripper-srv-stop-srv */}

`gripper/srv/Stop.srv`

```rosidl
# Halt jaw motion without opening or disabling the gripper.
# No holding-force or safety-rated emergency-stop guarantee.
# Must remain dispatchable while move, grip or open is active.
---
bool ok        # Accepted and dispatched, not proof that motion has stopped.
string message # Human-readable reason on rejection or dispatch failure.
```

## hand

### ContactForce `msg` {/* #hand-msg-contactforce-msg */}

`hand/msg/ContactForce.msg`

```rosidl
# One independently measured contact site, not a command or motor limit.
string name      # Nonempty site identifier, stable within the device configuration.
float64 force_n  # Finite, nonnegative normal contact force in newtons.
```

### FingerState `msg` {/* #hand-msg-fingerstate-msg */}

`hand/msg/FingerState.msg`

```rosidl
# Current per-finger positions, published on the state_finger stream. The
# finger-level counterpart to JointState; driver reports whatever
# (finger, type) pairs it maps.
FingerValue[] fingers  # value = current normalized position [0,1]
```

### FingerValue `msg` {/* #hand-msg-fingervalue-msg */}

`hand/msg/FingerValue.msg`

```rosidl
# One finger motion addressed by (finger, type), with a normalized value.
# Reused across move_finger (target), state_finger (current) and
# set_finger_*_limits (limit). The driver maps this to the hand's underlying
# axes, so it stays hardware-independent.
string  finger       # thumb|index|middle|ring|pinky
string  type         # bend | sway | oppose | other; endpoints defined by JointInfo
float64 value        # normalized [0,1]
```

### GetHandInfo `srv` {/* #hand-srv-gethandinfo-srv */}

`hand/srv/GetHandInfo.srv`

```rosidl
# Query hand metadata: the full control-axis layout. Call before driving axes:
# move_finger works off (finger, type); the joint-level interface (move_joint,
# set_joint_*_limits) addresses axes by the `name` returned here.
---
bool ok               # false = metadata unavailable (driver/hardware not ready)
string message        # non-empty on failure: human-readable reason
JointInfo[] joints    # every control axis; empty when ok=false -- do not read unless ok=true
```

### GetHandState `srv` {/* #hand-srv-gethandstate-srv */}

`hand/srv/GetHandState.srv`

```rosidl
# One acquisition round, using the same normalized axes as hand/state_joint.
# Return ok=false if positions, motion, fault status or acquisition time
# are unavailable. Do not report command targets or cached data as new.
---
bool ok
string message
hand/JointState state       # Each hand/info axis exactly once, by name.
float64 sampled_at_unix_s   # Start of acquisition in Unix seconds.
bool moving                # Any axis moving; false does not establish contact.
string[] faults            # Active device faults; empty when none are reported.
# Optional measurements. False requires an empty array and means unavailable,
# not zero force. Never substitute raw device units, current or torque limits.
bool contact_forces_valid
hand/ContactForce[] contacts  # Unique site names. Valid + empty: no contacts.
```

### JointInfo `msg` {/* #hand-msg-jointinfo-msg */}

`hand/msg/JointInfo.msg`

```rosidl
# One control axis (degree of freedom) of the hand, self-describing.
# Returned by info. A physical finger may expose several axes (e.g. bend at
# two links); address each by `name`, ordered palm->tip by joint_index.
# `finger`+`type` group them for the finger-level interface but are NOT unique
# on their own.
# finger role, mapped from the thumb outward (drop the outermost when fewer):
#   3-finger -> thumb,index,middle   4-finger -> +ring   5-finger -> +pinky
#   DOF beyond 5 human fingers: leave finger="", keep the real type, by name
string  finger       # thumb|index|middle|ring|pinky; "" if not finger-mapped
# type + normalized value [0,1] endpoints (intrinsic axes, observer-independent):
#   bend   : 0 = extended (straight)    1 = flexed (curled)
#   sway   : 0 = toward pinky (ulnar)   1 = toward thumb (radial)
#   oppose : 0 = neutral                1 = full opposition   (thumb only)
#   other  : 0 and 1 defined by `description`
string  type         # bend | sway | oppose | other
uint8   joint_index  # position along the finger chain, palm(0) -> tip; 0 if single
string  name         # unique addressing key; opaque -- never parse it for meaning
string  description  # human/LLM readable; MUST state 0/1 for type=other, and what/where the DOF is for finger=""
```

### JointState `msg` {/* #hand-msg-jointstate-msg */}

`hand/msg/JointState.msg`

```rosidl
# Current per-axis positions, published on the state_joint stream. Each entry
# carries its axis `name`, so the stream is self-describing -- the axis-level
# counterpart to FingerState.
JointValue[] joints   # value = current normalized position [0,1]
```

### JointValue `msg` {/* #hand-msg-jointvalue-msg */}

`hand/msg/JointValue.msg`

```rosidl
# One control axis addressed by name, with a normalized value. Reused across
# move_joint (target), state_joint (current), set_joint_*_limits (limit) --
# the value's meaning is fixed by whichever interface carries it.
string  name         # matches a JointInfo.name from info; opaque -- never parse it
float64 value        # normalized [0,1]
```

### MoveFinger `srv` {/* #hand-srv-movefinger-srv */}

`hand/srv/MoveFinger.srv`

```rosidl
# Finger-level position command: address a finger's motion by (finger, type),
# e.g. index bend or thumb oppose. Hardware-independent -- the driver maps
# each (finger, type) to the hand's underlying axes. Only listed pairs move;
# unlisted hold. See contract for accept semantics.
FingerValue[] targets  # value = target normalized position [0,1]
---
bool ok                # true = accepted & dispatched (not necessarily reached)
string message         # non-empty on rejection: human-readable reason
```

### MoveJoint `srv` {/* #hand-srv-movejoint-srv */}

`hand/srv/MoveJoint.srv`

```rosidl
# Axis-level position command: address individual control axes by name (from
# info's JointInfo.name). The precise / full-spectrum path; for hardware-
# independent control prefer move_finger. Only listed axes move; unlisted hold.
# See contract for accept semantics.
JointValue[] targets   # value = target normalized position [0,1]
---
bool ok                # true = accepted & dispatched (not necessarily reached)
string message         # non-empty on rejection: human-readable reason
```

### SetFingerSpeedLimits `srv` {/* #hand-srv-setfingerspeedlimits-srv */}

`hand/srv/SetFingerSpeedLimits.srv`

```rosidl
# Set per-finger speed limit by (finger, type) (normalized [0,1]). Motor
# parameter, typically configured by skill/service in task context. The driver
# maps each (finger, type) to its underlying axes. Only listed pairs updated.
FingerValue[] limits   # value = speed limit [0,1]
---
bool ok                # true = limits accepted & applied; false = rejected, reason in message
string message
```

### SetFingerTorqueLimits `srv` {/* #hand-srv-setfingertorquelimits-srv */}

`hand/srv/SetFingerTorqueLimits.srv`

```rosidl
# Set per-finger torque limit by (finger, type) (normalized [0,1]). Motor
# parameter, typically configured by skill/service in task context. The driver
# maps each (finger, type) to its underlying axes. Only listed pairs updated.
FingerValue[] limits   # value = torque limit [0,1]
---
bool ok                # true = limits accepted & applied; false = rejected, reason in message
string message
```

### SetJointSpeedLimits `srv` {/* #hand-srv-setjointspeedlimits-srv */}

`hand/srv/SetJointSpeedLimits.srv`

```rosidl
# Set per-axis speed limit by name (normalized [0,1]). Motor parameter,
# typically configured by skill/service in task context. Only listed axes
# are updated.
JointValue[] limits    # value = speed limit [0,1]
---
bool ok                # true = limits accepted & applied; false = rejected, reason in message
string message
```

### SetJointTorqueLimits `srv` {/* #hand-srv-setjointtorquelimits-srv */}

`hand/srv/SetJointTorqueLimits.srv`

```rosidl
# Set per-axis torque limit by name (normalized [0,1]). Motor parameter,
# typically configured by skill/service in task context. Only listed axes
# are updated.
JointValue[] limits    # value = torque limit [0,1]
---
bool ok                # true = limits accepted & applied; false = rejected, reason in message
string message
```

## health

### GetHealthState `srv` {/* #health-srv-gethealthstate-srv */}

`health/srv/GetHealthState.srv`

```rosidl
---
HealthState state
```

### HealthState `msg` {/* #health-msg-healthstate-msg */}

`health/msg/HealthState.msg`

```rosidl
float32 voltage              # system voltage in V, -1 unknown
bool charging                # whether charging
int64 remaining_s            # estimated remaining seconds, -1 unknown
SensorReading[] readings     # all raw sensor readings
```

### SensorReading `msg` {/* #health-msg-sensorreading-msg */}

`health/msg/SensorReading.msg`

```rosidl
string name                  # sensor name, e.g. "cpu", "gpu", "nvme"
float32 temp_c               # temperature in °C, -1 if unavailable
float32 voltage              # voltage in V, -1 if unavailable
float32 current_a            # current in A, -1 if unavailable
float32 battery_percent      # battery percentage 0-100, -1 if no battery
```

### StreamHealthState `srv` {/* #health-srv-streamhealthstate-srv */}

`health/srv/StreamHealthState.srv`

```rosidl
---
HealthState state            # server_stream: push 1 frame per cycle
```

## imu

### CompassHeading `msg` {/* #imu-msg-compassheading-msg */}

`imu/msg/CompassHeading.msg`

```rosidl
# SPDX-License-Identifier: MulanPSL-2.0

# One heading sample produced by a compass-equipped IMU. The stamp is the
# sample time in the provider's clock. frame_id identifies the IMU body frame;
# use the mounting transform to obtain a vehicle heading.
std_msgs/Header header

# The heading reference is independent of the mounting frame. For a
# north-referenced sample, zero is the named north direction and positive
# angles are counterclockwise viewed from above (west is +pi/2).
# A device reference uses its own zero, with the same positive direction.
uint8 REFERENCE_UNKNOWN = 0
uint8 REFERENCE_DEVICE = 1
uint8 REFERENCE_MAGNETIC_NORTH = 2
uint8 REFERENCE_TRUE_NORTH = 3
uint8 reference

# Angle in radians in [-pi, pi). NaN means unavailable; no frozen samples
# are published as fresh data.
float64 heading_rad

# Heading variance, in rad^2; NaN when unavailable.
float64 variance_rad2
```

## keystone

### AdminCreateUser `srv` {/* #keystone-srv-admincreateuser-srv */}

`keystone/srv/AdminCreateUser.srv`

```rosidl
string session_token
string username
string display_name
string email
string password
string[] roles
bool enabled
bool password_change_required
---
keystone/User user
```

### AdminDeleteUser `srv` {/* #keystone-srv-admindeleteuser-srv */}

`keystone/srv/AdminDeleteUser.srv`

```rosidl
string session_token
string target_user_id
---
```

### AdminResetVoiceprint `srv` {/* #keystone-srv-adminresetvoiceprint-srv */}

`keystone/srv/AdminResetVoiceprint.srv`

```rosidl
string session_token
string target_user_id
---
keystone/User user
```

### AdminUpdateUser `srv` {/* #keystone-srv-adminupdateuser-srv */}

`keystone/srv/AdminUpdateUser.srv`

```rosidl
string session_token
string target_user_id
bool enabled
string[] roles
bool voice_guard_enabled
---
keystone/User user
```

### ChangePassword `srv` {/* #keystone-srv-changepassword-srv */}

`keystone/srv/ChangePassword.srv`

```rosidl
string session_token
string current_password
string new_password
---
```

### GetProfile `srv` {/* #keystone-srv-getprofile-srv */}

`keystone/srv/GetProfile.srv`

```rosidl
string session_token
---
keystone/User user
```

### GetSystemConfig `srv` {/* #keystone-srv-getsystemconfig-srv */}

`keystone/srv/GetSystemConfig.srv`

```rosidl
string session_token
---
bool signup_enabled
```

### GetVoiceprintPreview `srv` {/* #keystone-srv-getvoiceprintpreview-srv */}

`keystone/srv/GetVoiceprintPreview.srv`

```rosidl
string session_token
---
bool available
uint8[] audio_data
uint32 sample_rate_hz
uint64 updated_at_ms
```

### ListUsers `srv` {/* #keystone-srv-listusers-srv */}

`keystone/srv/ListUsers.srv`

```rosidl
string session_token
---
keystone/User[] users
```

### Login `srv` {/* #keystone-srv-login-srv */}

`keystone/srv/Login.srv`

```rosidl
string username
string password
---
string session_token
uint64 expires_at_ms
keystone/User user
```

### Logout `srv` {/* #keystone-srv-logout-srv */}

`keystone/srv/Logout.srv`

```rosidl
string session_token
---
```

### Register `srv` {/* #keystone-srv-register-srv */}

`keystone/srv/Register.srv`

```rosidl
string username
string display_name
string email
string password
---
string session_token
uint64 expires_at_ms
keystone/User user
```

### ReplaceVoiceprint `srv` {/* #keystone-srv-replacevoiceprint-srv */}

`keystone/srv/ReplaceVoiceprint.srv`

```rosidl
string session_token
uint8[] audio_data
uint32 sample_rate_hz
string voiceprint_provider_id
---
keystone/User user
```

### UnbindVoiceprint `srv` {/* #keystone-srv-unbindvoiceprint-srv */}

`keystone/srv/UnbindVoiceprint.srv`

```rosidl
string session_token
---
keystone/User user
```

### UpdateProfile `srv` {/* #keystone-srv-updateprofile-srv */}

`keystone/srv/UpdateProfile.srv`

```rosidl
string session_token
string display_name
string email
---
keystone/User user
```

### UpdateSystemConfig `srv` {/* #keystone-srv-updatesystemconfig-srv */}

`keystone/srv/UpdateSystemConfig.srv`

```rosidl
string session_token
bool signup_enabled
---
bool signup_enabled
```

### User `msg` {/* #keystone-msg-user-msg */}

`keystone/msg/User.msg`

```rosidl
string user_id
string username
string display_name
string email
bool enabled
string[] roles
bool voice_guard_enabled
bool voiceprint_enrolled
bool password_change_required
uint64 created_at_ms
uint64 updated_at_ms
```

### VerifyVoice `srv` {/* #keystone-srv-verifyvoice-srv */}

`keystone/srv/VerifyVoice.srv`

```rosidl
string session_token
string external_subject_id
float32 confidence
---
keystone/User user
bool verified
```

## liaison

### FinishVoiceCapture `srv` {/* #liaison-srv-finishvoicecapture-srv */}

`liaison/srv/FinishVoiceCapture.srv`

```rosidl
# End microphone capture for an in-flight voice session and submit what has
# already been recognized, instead of discarding the turn.
#
# `robonix/system/liaison/voice` normally ends a turn on the ASR backend's
# own end-of-utterance detection. Under continuous background noise that
# detection may never fire, leaving the user stuck until the record-seconds
# ceiling expires. This contract is the manual equivalent of that automatic
# endpoint: capture stops, the ASR request stream is flushed so the backend
# emits its final transcript, and the turn proceeds down the normal
# submission path.
#
# This is NOT an abort. To discard a turn or stop a running task, drop the
# StartVoiceSession stream instead.

# Session to finish, exactly as returned in the VoiceEvent stream.
string session_id
# Opaque Keystone login session when Keystone is configured.
string session_token
---
# False when no capture is currently running under this session id -- for
# example the utterance already ended on its own between the user pressing
# the button and this call arriving. Callers should treat that as benign.
bool ok
# Echo of the session the call applied to.
string session_id
# Human-readable outcome, for logs and operator-facing UI.
string detail
```

### GetHandsfreeStatus `srv` {/* #liaison-srv-gethandsfreestatus-srv */}

`liaison/srv/GetHandsfreeStatus.srv`

```rosidl
# Read the current robot-local wake-word interaction state.
string session_token  # Keystone session of the account reading its status
---
bool enabled
string state
string keyword
string mic_provider_id
string speaker_provider_id
uint64 last_wake_ms
string last_transcript
string last_error
```

### Interrupt `srv` {/* #liaison-srv-interrupt-srv */}

`liaison/srv/Interrupt.srv`

```rosidl
string session_id
string reason
---
bool ok
string session_id
```

### SetHandsfree `srv` {/* #liaison-srv-sethandsfree-srv */}

`liaison/srv/SetHandsfree.srv`

```rosidl
# Enable or disable robot-local wake-word interaction.
bool enabled
string mic_provider_id
string speaker_provider_id
string session_token           # Keystone login session that owns hands-free turns
---
bool ok
bool enabled
string state
string detail
```

### StartVoiceSession `srv` {/* #liaison-srv-startvoicesession-srv */}

`liaison/srv/StartVoiceSession.srv`

```rosidl
# Voice push-to-talk turn orchestrated entirely inside Liaison.
# Contract: robonix/system/liaison/voice
string  session_id              # empty → server allocates UUID
string  client_user_id          # hint (e.g. local OS user)
uint32  record_seconds          # 0 → server default (5s)
string  language                # BCP-47, "" = auto
bool    tts_enabled             # play synthesized response
string  mic_node_id             # "" = auto-discover via Atlas
string  asr_node_id             # ""
string  voiceprint_node_id      # ""
string  tts_node_id             # ""
string  speaker_node_id         # ""
string  context_json            # extra fields merged into Task.context_json
string  session_token           # opaque Keystone login session validated before internal forwarding
---
liaison/VoiceEvent event        # streamed
```

### SubmitTask `srv` {/* #liaison-srv-submittask-srv */}

`liaison/srv/SubmitTask.srv`

```rosidl
pilot/Task task
---
pilot/PilotEvent event
```

### VoiceEvent `msg` {/* #liaison-msg-voiceevent-msg */}

`liaison/msg/VoiceEvent.msg`

```rosidl
# Streamed by SrvLiaison.StartVoiceSession.
# event_kind values are stable; clients should ignore unknown kinds.
uint32 SESSION_STARTED   = 0
uint32 RECORDING_STARTED = 1
uint32 RECORDING_DONE    = 2
uint32 ASR_PARTIAL       = 3
uint32 ASR_FINAL         = 4
uint32 USER_IDENTIFIED   = 5
uint32 PILOT             = 6   # `pilot` field carries the wrapped PilotEvent
uint32 TTS_STARTED       = 7
uint32 TTS_DONE          = 8
uint32 SESSION_DONE      = 9
uint32 ERROR             = 10

uint32           event_kind
string           session_id
string           text
string           user_id
float32          confidence
pilot/PilotEvent pilot
string           error
string           status_message
uint64           timestamp_ms
```

### WatchHandsfreeEvents `srv` {/* #liaison-srv-watchhandsfreeevents-srv */}

`liaison/srv/WatchHandsfreeEvents.srv`

```rosidl
# Subscribe to voice events emitted by Liaison's current robot-local
# hands-free loop. This is observational; it does not own microphone input.
string session_token  # Keystone session of the account observing its voice turns
---
liaison/VoiceEvent event
```

## lidar

### GetLaserScan `srv` {/* #lidar-srv-getlaserscan-srv */}

`lidar/srv/GetLaserScan.srv`

```rosidl
# robonix/primitive/lidar/snapshot — on-demand single LaserScan.
---
sensor_msgs/LaserScan scan
```

## lifecycle

### Driver `srv` {/* #lifecycle-srv-driver-srv */}

`lifecycle/srv/Driver.srv`

```rosidl
uint8 CMD_INIT       = 0
uint8 CMD_ACTIVATE   = 1
uint8 CMD_DEACTIVATE = 2
uint8 CMD_SHUTDOWN   = 3

uint8  command
string config_json
---
bool   ok
string state
string error
```

## lifecycle_msgs

### ChangeState `srv` {/* #rcl-interfaces-lifecycle-msgs-srv-changestate-srv */}

`rcl_interfaces/lifecycle_msgs/srv/ChangeState.srv`

```rosidl
# The requested transition.
#
# This change state service will fail if the transition is not possible.
Transition transition
---

# Indicates whether the service was able to initiate the state transition
bool success
```

### GetAvailableStates `srv` {/* #rcl-interfaces-lifecycle-msgs-srv-getavailablestates-srv */}

`rcl_interfaces/lifecycle_msgs/srv/GetAvailableStates.srv`

```rosidl
---
# Array of possible states that can be transitioned to.
State[] available_states
```

### GetAvailableTransitions `srv` {/* #rcl-interfaces-lifecycle-msgs-srv-getavailabletransitions-srv */}

`rcl_interfaces/lifecycle_msgs/srv/GetAvailableTransitions.srv`

```rosidl
---
# An array of the possible start_state-goal_state transitions
TransitionDescription[] available_transitions
```

### GetState `srv` {/* #rcl-interfaces-lifecycle-msgs-srv-getstate-srv */}

`rcl_interfaces/lifecycle_msgs/srv/GetState.srv`

```rosidl
---
# The current state-machine state of the node.
State current_state
```

### State `msg` {/* #rcl-interfaces-lifecycle-msgs-msg-state-msg */}

`rcl_interfaces/lifecycle_msgs/msg/State.msg`

```rosidl
# Primary state definitions as depicted in:
# http://design.ros2.org/articles/node_lifecycle.html

# These are the primary states. State changes can only be requested when the
# node is in one of these states.

# Indicates state has not yet been set.
uint8 PRIMARY_STATE_UNKNOWN = 0

# This is the life cycle state the node is in immediately after being
# instantiated.
uint8 PRIMARY_STATE_UNCONFIGURED = 1

# This state represents a node that is not currently performing any processing.
uint8 PRIMARY_STATE_INACTIVE = 2

# This is the main state of the node's life cycle. While in this state, the node
# performs any processing, responds to service requests, reads and processes
# data, produces output, etc.
uint8 PRIMARY_STATE_ACTIVE = 3

# The finalized state is the state in which the node ends immediately before
# being destroyed.
uint8 PRIMARY_STATE_FINALIZED = 4

# Temporary intermediate states. When a transition is requested, the node
# changes its state into one of these states.

# In this transition state the node's onConfigure callback will be called to
# allow the node to load its configuration and conduct any required setup.
uint8 TRANSITION_STATE_CONFIGURING = 10

# In this transition state the node's callback onCleanup will be called to clear
# all state and return the node to a functionally equivalent state as when
# first created.
uint8 TRANSITION_STATE_CLEANINGUP = 11

# In this transition state the callback onShutdown will be executed to do any
# cleanup necessary before destruction.
uint8 TRANSITION_STATE_SHUTTINGDOWN = 12

# In this transition state the callback onActivate will be executed to do any
# final preparations to start executing.
uint8 TRANSITION_STATE_ACTIVATING = 13

# In this transition state the callback onDeactivate will be executed to do any
# cleanup to start executing, and reverse the onActivate changes.
uint8 TRANSITION_STATE_DEACTIVATING = 14

# This transition state is where any error may be cleaned up.
uint8 TRANSITION_STATE_ERRORPROCESSING = 15

# The state id value from the above definitions.
uint8 id

# A text label of the state.
string label
```

### Transition `msg` {/* #rcl-interfaces-lifecycle-msgs-msg-transition-msg */}

`rcl_interfaces/lifecycle_msgs/msg/Transition.msg`

```rosidl
# Default values for transitions as described in:
# http://design.ros2.org/articles/node_lifecycle.html

# Reserved [0-9], publicly available transitions.
# When a node is in one of these primary states, these transitions can be
# invoked.

# This transition will instantiate the node, but will not run any code beyond
# the constructor.
uint8 TRANSITION_CREATE = 0

# The node's onConfigure callback will be called to allow the node to load its
# configuration and conduct any required setup.
uint8 TRANSITION_CONFIGURE = 1

# The node's callback onCleanup will be called in this transition to allow the
# node to load its configuration and conduct any required setup.
uint8 TRANSITION_CLEANUP = 2

# The node's callback onActivate will be executed to do any final preparations
# to start executing.
uint8 TRANSITION_ACTIVATE = 3

# The node's callback onDeactivate will be executed to do any cleanup to start
# executing, and reverse the onActivate changes.
uint8 TRANSITION_DEACTIVATE = 4

# This signals shutdown during an unconfigured state, the node's callback
# onShutdown will be executed to do any cleanup necessary before destruction.
uint8 TRANSITION_UNCONFIGURED_SHUTDOWN  = 5

# This signals shutdown during an inactive state, the node's callback onShutdown
# will be executed to do any cleanup necessary before destruction.
uint8 TRANSITION_INACTIVE_SHUTDOWN = 6

# This signals shutdown during an active state, the node's callback onShutdown
# will be executed to do any cleanup necessary before destruction.
uint8 TRANSITION_ACTIVE_SHUTDOWN = 7

# This transition will simply cause the deallocation of the node.
uint8 TRANSITION_DESTROY = 8

# Reserved [10-69], private transitions
# These transitions are not publicly available and cannot be invoked by a user.
# The following transitions are implicitly invoked based on the callback
# feedback of the intermediate transition states.
uint8 TRANSITION_ON_CONFIGURE_SUCCESS = 10
uint8 TRANSITION_ON_CONFIGURE_FAILURE = 11
uint8 TRANSITION_ON_CONFIGURE_ERROR = 12

uint8 TRANSITION_ON_CLEANUP_SUCCESS = 20
uint8 TRANSITION_ON_CLEANUP_FAILURE = 21
uint8 TRANSITION_ON_CLEANUP_ERROR = 22

uint8 TRANSITION_ON_ACTIVATE_SUCCESS = 30
uint8 TRANSITION_ON_ACTIVATE_FAILURE = 31
uint8 TRANSITION_ON_ACTIVATE_ERROR = 32

uint8 TRANSITION_ON_DEACTIVATE_SUCCESS = 40
uint8 TRANSITION_ON_DEACTIVATE_FAILURE = 41
uint8 TRANSITION_ON_DEACTIVATE_ERROR = 42

uint8 TRANSITION_ON_SHUTDOWN_SUCCESS = 50
uint8 TRANSITION_ON_SHUTDOWN_FAILURE = 51
uint8 TRANSITION_ON_SHUTDOWN_ERROR = 52

uint8 TRANSITION_ON_ERROR_SUCCESS = 60
uint8 TRANSITION_ON_ERROR_FAILURE = 61
uint8 TRANSITION_ON_ERROR_ERROR = 62

# Reserved [90-99]. Transition callback success values.
# These return values ought to be set as a return value for each callback.
# Depending on which return value, the transition will be executed correctly or
# fallback/error callbacks will be triggered.

# The transition callback successfully performed its required functionality.
uint8 TRANSITION_CALLBACK_SUCCESS = 97

# The transition callback failed to perform its required functionality.
uint8 TRANSITION_CALLBACK_FAILURE = 98

# The transition callback encountered an error that requires special cleanup, if
# possible.
uint8 TRANSITION_CALLBACK_ERROR = 99

##
## Fields
##

# The transition id from above definitions.
uint8 id

# A text label of the transition.
string label
```

### TransitionDescription `msg` {/* #rcl-interfaces-lifecycle-msgs-msg-transitiondescription-msg */}

`rcl_interfaces/lifecycle_msgs/msg/TransitionDescription.msg`

```rosidl
# The transition id and label of this description.
Transition transition

# The current state from which this transition transitions.
State start_state

# The desired target state of this transition.
State goal_state
```

### TransitionEvent `msg` {/* #rcl-interfaces-lifecycle-msgs-msg-transitionevent-msg */}

`rcl_interfaces/lifecycle_msgs/msg/TransitionEvent.msg`

```rosidl
# The time point at which this event occurred.
uint64 timestamp

# The id and label of this transition event.
Transition transition

# The starting state from which this event transitioned.
State start_state

# The end state of this transition event.
State goal_state
```

## map

### DeleteMap `srv` {/* #map-srv-deletemap-srv */}

`map/srv/DeleteMap.srv`

```rosidl
# robonix/service/map/delete_map — permanently delete a saved map by id (RPC).
# Removes {MAPPING_MAPS_DIR}/<map_id>/ (rtabmap.db + preview artifacts) from
# disk. Does NOT affect the live running map unless <map_id> is the one
# currently loaded. Irreversible — back up first if unsure.
string map_id      # id of the saved map to delete
---
bool ok
string map_id      # sanitized id acted on
string detail
```

### GetMode `srv` {/* #map-srv-getmode-srv */}

`map/srv/GetMode.srv`

```rosidl
# robonix/service/map/get_mode — read the SLAM mode currently in effect (RPC).
# Complements switch_mode (which sets it): lets a UI / LLM reflect the REAL
# runtime mode instead of guessing from the startup config's map_mode.
---
bool ok
string mode        # "mapping" (build/extend) | "localization" (read-only)
string detail
```

### GetPose `srv` {/* #map-srv-getpose-srv */}

`map/srv/GetPose.srv`

```rosidl
# robonix/service/map/get_pose — read the robot's current pose in the MAP frame (RPC).
# Returns x/y (metres) + theta (yaw, radians) in the SLAM map frame, taken from
# the live pose the mapping service publishes. Read-only; complements
# pose_estimate (which SEEDS a pose for relocalization). Use it to record a
# named waypoint, report the robot's position, or branch on location.
---
bool ok
float64 x
float64 y
float64 theta       # yaw, radians
string frame_id     # map frame id (usually "map")
string detail
```

### ListMaps `srv` {/* #map-srv-listmaps-srv */}

`map/srv/ListMaps.srv`

```rosidl
# robonix/service/map/list_maps — list saved maps available for load/delete.
# maps_json is a UTF-8 JSON array so the contract can remain flat while map
# library metadata evolves. Current entries include map_id, has_spatial_artifact,
# spatial_ok, artifact_size, has_preview, updated, and meta. Provider artifacts
# are opaque; callers must load/delete them by map_id rather than by path.
---
bool ok
string detail
string maps_json
```

### LoadMap `srv` {/* #map-srv-loadmap-srv */}

`map/srv/LoadMap.srv`

```rosidl
# robonix/service/map/load_map — switch SLAM onto a previously-saved map (RPC).
# Loads <map_id>'s opaque spatial artifact and, in localization mode, freezes
# map growth so the robot relocalizes against the saved map and the map frame
# becomes stable across runs (scene keys its objects to that frame). With
# has_initial_pose set, the pose guess below is seeded before relocalizing so
# convergence is fast and unambiguous in repetitive spaces.
string map_id      # which saved map to load (must already exist on disk)
string mode        # "localization" (default) | "mapping" (resume building it)
bool has_initial_pose   # true → use x/y/theta below as the starting guess
float64 x          # initial pose guess, map frame, meters
float64 y          # initial pose guess, map frame, meters
float64 theta      # initial yaw, map frame, radians
---
bool ok
string detail      # human-readable status / error
```

### MapLifecycle `msg` {/* #map-msg-maplifecycle-msg */}

`map/msg/MapLifecycle.msg`

```rosidl
# Map identity + lifecycle broadcast from the mapping service.
#
# Published latched (transient_local) so late-joining consumers (e.g. the
# scene service) learn the current map identity at startup, and re-published
# on every lifecycle transition (init / load / reset / mode switch; save
# does not change the live identity — its re-key semantics are a later,
# separate design).
#
# The (map_id, generation) pair is the map-frame identity key: consumers
# holding map-frame coordinates must treat a change in EITHER field as
# "previous coordinates are no longer anchored" — reset_map keeps map_id
# but moves the map origin, which only generation makes visible.
string map_id      # named-map id currently bound; empty when ephemeral (no map_id configured)
string mode        # "mapping" or "localization"
uint64 generation  # monotonic; +1 when the map origin may have changed: mapping-mode
                   # session start/load and reset_map. NEVER bumped by a localization
                   # load (stable frame is the point) or by a mode switch.
```

### PoseEstimate `srv` {/* #map-srv-poseestimate-srv */}

`map/srv/PoseEstimate.srv`

```rosidl
# robonix/service/map/pose_estimate — seed rtabmap with a known pose (RPC).
# Publishes an initial pose estimate so rtabmap's localization re-converges:
# global relocalization, kidnapped-robot recovery, or "I know I'm roughly
# here, go figure out exactly where". The pose is in the map frame, same as
# load_map; rtabmap then refines it to the true map pose via scan/ICP matching.
float64 x          # pose guess, map frame, meters
float64 y          # pose guess, map frame, meters
float64 theta      # yaw guess, map frame, radians
float64 cov_xy     # optional 1-sigma position uncertainty, meters; 0 → default
float64 cov_theta  # optional 1-sigma yaw uncertainty, radians; 0 → default
---
bool ok
string detail      # human-readable status / error
```

### ResetMap `srv` {/* #map-srv-resetmap-srv */}

`map/srv/ResetMap.srv`

```rosidl
# robonix/service/map/reset_map — clear the LIVE SLAM map and start rebuilding
# from the robot's current pose (RPC). Calls rtabmap's reset; the map-frame
# origin moves to the current pose. Does NOT delete any saved map on disk
# (use delete_map for that) — only wipes the in-memory/working map.
---
bool ok
string detail
```

### SaveMap `srv` {/* #map-srv-savemap-srv */}

`map/srv/SaveMap.srv`

```rosidl
# robonix/service/map/save_map — snapshot the current SLAM map to disk (RPC).
# Persists the provider's current spatial map under a stable map_id. Backends
# may use RTAB-Map, occupancy-grid files, or another representation internally;
# callers must treat the artifact as opaque and address it only by map_id.
# Reuse the same map_id with scene's semantic map so spatial and semantic state
# stays aligned.
string map_id      # stable id; sanitized to a filesystem-safe directory name
string note        # optional human note recorded in meta.yaml (may be empty)
---
bool ok
string map_id          # sanitized id actually written
string detail          # human-readable status / error
```

### SwitchMode `srv` {/* #map-srv-switchmode-srv */}

`map/srv/SwitchMode.srv`

```rosidl
# robonix/service/map/switch_mode — flip the running SLAM between building and
# localizing on the CURRENT map, without loading a different one (RPC).
# The config's map_mode is only the startup pre-selection; this switches it at
# runtime: build a map, switch to localization to test/use it, switch back to
# mapping to extend it — all without re-deploying.
string mode        # "mapping" (build/extend) | "localization" (relocalize, read-only)
---
bool ok
string detail
```

## memgraph

### Compact `srv` {/* #memgraph-srv-compact-srv */}

`memgraph/srv/Compact.srv`

```rosidl
# robonix/service/memory/promote — promote ShortTerm → LongTerm memory (unary RPC).
# Phase1 JSON encoding over std_msgs/String; Phase2: structured IDL.
#
# Request: Empty trigger (std_msgs/Empty)
#   No parameters needed — compact scans all ShortTerm nodes and promotes overflow
#   (oldest first) to LongTerm when count exceeds the internal threshold (default 50).
#
# Response JSON: {
#   "summary":          "Compacted 7 short-term nodes → long-term (50 remaining, 65 total).",
#   "nodes_compacted":  7
# }
std_msgs/Empty trigger
---
std_msgs/String response_json
```

### Remember `srv` {/* #memgraph-srv-remember-srv */}

`memgraph/srv/Remember.srv`

```rosidl
# robonix/service/memory/remember — persist a structured memory node into the CKG (unary RPC).
# Phase1 JSON encoding over std_msgs/String.
#
# Request: JSON-serialized RememberRequest
#   {session_id, plan_id, log_record: {ts, level, tag, msg}, spatial?, parent_node_id?, kv?}
std_msgs/String request_json
---
# Response: JSON-serialized RememberResponse {node_id, message}
std_msgs/String response_json
```

### Search `srv` {/* #memgraph-srv-search-srv */}

`memgraph/srv/Search.srv`

```rosidl
# robonix/service/memory/hybrid_search — 3-stage hybrid search over CKG memory (unary RPC).
# Phase1 JSON encoding over std_msgs/String; Phase2: structured IDL.
#
# Request JSON: {
#   "query":             "<semantic query text>",
#   "tags":              {                            // optional — TagFilter (AND semantics)
#     "scene_type":      "kitchen",                   // optional
#     "objects":         ["cup"],                     // optional
#     "action_type":     "grasp",                     // optional
#     "success":         true,                        // optional
#     "task_type":       "fetch",                     // optional
#     "difficulty_max":  "medium"                     // optional
#   },
#   "top_k":             5,                           // default 5
#   "alpha":             0.3,                         // optional — BM25 weight
#   "time_range":        {"start_ts": 0, "end_ts": 0},// optional — ns timestamps
#   "require_executable": false                       // default false (Phase2)
# }
#
# Response JSON: {
#   "nodes": [
#     {"node_id": 42, "summary": "...", "tags": {...}, "spatial_data": {...},
#      "weight": 0.5, "timestamp": ..., "raw_log": {...}, "causal_chain": [...], "embedding": [...]}
#   ]
# }
std_msgs/String request_json
---
std_msgs/String response_json
```

## memory

### Compact `srv` {/* #memory-srv-compact-srv */}

`memory/srv/Compact.srv`

```rosidl
# robonix/service/memory/compact — summarize / compact long-term memory (unary RPC).
# Used by memsearch (LLM summarization). The memgraph backend uses
# robonix/service/memory/promote with structured JSON-over-String.
std_msgs/Empty trigger
---
std_msgs/String summary
```

### Remember `srv` {/* #memory-srv-remember-srv */}

`memory/srv/Remember.srv`

```rosidl
# robonix/service/memory/remember — persist a structured memory node (unary RPC).
# Phase1 JSON encoding over std_msgs/String.

# Request: JSON-serialized RememberRequest
#   {session_id, plan_id, log_record: {ts, level, tag, msg}, spatial?, parent_node_id?, kv?}
std_msgs/String request_json
---
# Response: JSON-serialized RememberResponse {node_id, message}
std_msgs/String response_json
```

### Save `srv` {/* #memory-srv-save-srv */}

`memory/srv/Save.srv`

```rosidl
# robonix/service/memory/save — persist a fact or preference (unary RPC).
# DEPRECATED in favour of `remember` (ScribeMem structured memory).
# Kept for backward-compat with memsearch-based deployments.
std_msgs/String content
---
std_msgs/String confirmation
```

### Search `srv` {/* #memory-srv-search-srv */}

`memory/srv/Search.srv`

```rosidl
# robonix/service/memory/search — semantic search over long-term memory (unary RPC).
# Used by memsearch (milvus-lite). The memgraph backend uses
# robonix/service/memory/hybrid_search with structured JSON-over-String.
std_msgs/String query
---
std_msgs/String results
```

## module_health

### GetModuleHealth `srv` {/* #module-health-srv-getmodulehealth-srv */}

`module_health/srv/GetModuleHealth.srv`

```rosidl
---
ModuleHealthReport report
```

### GetModuleHealthSnapshot `srv` {/* #module-health-srv-getmodulehealthsnapshot-srv */}

`module_health/srv/GetModuleHealthSnapshot.srv`

```rosidl
---
ModuleHealthSnapshot snapshot
```

### ModuleHealth `msg` {/* #module-health-msg-modulehealth-msg */}

`module_health/msg/ModuleHealth.msg`

```rosidl
string module_key
string module_id
string provider_id

uint8 health
string state
string reason_code
string detail
string source

uint64 received_ts_ns
uint32 ttl_ms
```

### ModuleHealthEvent `msg` {/* #module-health-msg-modulehealthevent-msg */}

`module_health/msg/ModuleHealthEvent.msg`

```rosidl
uint64 ts_ns
uint64 seq

string module_key
uint8 previous_health
uint8 current_health
string reason_code
string detail
string source
```

### ModuleHealthReport `msg` {/* #module-health-msg-modulehealthreport-msg */}

`module_health/msg/ModuleHealthReport.msg`

```rosidl
uint32 schema_version
ModuleHealth module
```

### ModuleHealthSnapshot `msg` {/* #module-health-msg-modulehealthsnapshot-msg */}

`module_health/msg/ModuleHealthSnapshot.msg`

```rosidl
uint32 schema_version
uint64 ts_ns
uint64 seq
ModuleHealth[] modules
```

## nav_msgs

### GetMap `srv` {/* #common-interfaces-nav-msgs-srv-getmap-srv */}

`common_interfaces/nav_msgs/srv/GetMap.srv`

```rosidl
# Get the map as a nav_msgs/OccupancyGrid
---
# The current map hosted by this map service.
OccupancyGrid map
```

### GetPlan `srv` {/* #common-interfaces-nav-msgs-srv-getplan-srv */}

`common_interfaces/nav_msgs/srv/GetPlan.srv`

```rosidl
# Get a plan from the current position to the goal Pose

# The start pose for the plan
geometry_msgs/PoseStamped start

# The final pose of the goal position
geometry_msgs/PoseStamped goal

# If the goal is obstructed, how many meters the planner can
# relax the constraint in x and y before failing.
float32 tolerance
---
# Array of poses from start to goal if one was successfully found.
Path plan
```

### Goals `msg` {/* #common-interfaces-nav-msgs-msg-goals-msg */}

`common_interfaces/nav_msgs/msg/Goals.msg`

```rosidl
# An array of navigation goals


# This header will store the time at which the poses were computed (not to be confused with the stamps of the poses themselves)
# In the case that individual poses do not have their frame_id set or their timetamp set they will use the default value here.
std_msgs/Header header

# An array of goals to for navigation to achieve.
# The goals should be executed in the order of the array.
# The header and stamp are intended to be used for computing the position of the goals.
# They may vary to support cases of goals that are moving with respect to the robot.
geometry_msgs/PoseStamped[] goals
```

### GridCells `msg` {/* #common-interfaces-nav-msgs-msg-gridcells-msg */}

`common_interfaces/nav_msgs/msg/GridCells.msg`

```rosidl
# An array of cells in a 2D grid

std_msgs/Header header

# Width of each cell
float32 cell_width

# Height of each cell
float32 cell_height

# Each cell is represented by the Point at the center of the cell
geometry_msgs/Point[] cells
```

### LoadMap `srv` {/* #common-interfaces-nav-msgs-srv-loadmap-srv */}

`common_interfaces/nav_msgs/srv/LoadMap.srv`

```rosidl
# URL of map resource
# Can be an absolute path to a file: file:///path/to/maps/floor1.yaml
# Or, relative to a ROS package: package://my_ros_package/maps/floor2.yaml
string map_url
---
# Result code defintions
uint8 RESULT_SUCCESS=0
uint8 RESULT_MAP_DOES_NOT_EXIST=1
uint8 RESULT_INVALID_MAP_DATA=2
uint8 RESULT_INVALID_MAP_METADATA=3
uint8 RESULT_UNDEFINED_FAILURE=255

# Returned map is only valid if result equals RESULT_SUCCESS
nav_msgs/OccupancyGrid map
uint8 result
```

### MapMetaData `msg` {/* #common-interfaces-nav-msgs-msg-mapmetadata-msg */}

`common_interfaces/nav_msgs/msg/MapMetaData.msg`

```rosidl
# This hold basic information about the characteristics of the OccupancyGrid

# The time at which the map was loaded
builtin_interfaces/Time map_load_time

# The map resolution [m/cell]
float32 resolution

# Map width [cells]
uint32 width

# Map height [cells]
uint32 height

# The origin of the map [m, m, rad].  This is the real-world pose of the
# bottom left corner of cell (0,0) in the map.
geometry_msgs/Pose origin
```

### OccupancyGrid `msg` {/* #common-interfaces-nav-msgs-msg-occupancygrid-msg */}

`common_interfaces/nav_msgs/msg/OccupancyGrid.msg`

```rosidl
# This represents a 2-D grid map
std_msgs/Header header

# MetaData for the map
MapMetaData info

# The map data, in row-major order, starting with (0,0).
# Cell (1, 0) will be listed second, representing the next cell in the x direction.
# Cell (0, 1) will be at the index equal to info.width, followed by (1, 1).
# The values inside are application dependent, but frequently,
# 0 represents unoccupied, 1 represents definitely occupied, and
# -1 represents unknown.
int8[] data
```

### Odometry `msg` {/* #common-interfaces-nav-msgs-msg-odometry-msg */}

`common_interfaces/nav_msgs/msg/Odometry.msg`

```rosidl
# This represents an estimate of a position and velocity in free space.
# The pose in this message should be specified in the coordinate frame given by header.frame_id
# The twist in this message should be specified in the coordinate frame given by the child_frame_id

# Includes the frame id of the pose parent.
std_msgs/Header header

# Frame id the pose points to. The twist is in this coordinate frame.
string child_frame_id

# Estimated pose that is typically relative to a fixed world frame.
geometry_msgs/PoseWithCovariance pose

# Estimated linear and angular velocity relative to child_frame_id.
geometry_msgs/TwistWithCovariance twist
```

### Path `msg` {/* #common-interfaces-nav-msgs-msg-path-msg */}

`common_interfaces/nav_msgs/msg/Path.msg`

```rosidl
# An array of poses that represents a Path for a robot to follow.

# Indicates the frame_id of the path.
std_msgs/Header header

# Array of poses to follow.
geometry_msgs/PoseStamped[] poses
```

### SetMap `srv` {/* #common-interfaces-nav-msgs-srv-setmap-srv */}

`common_interfaces/nav_msgs/srv/SetMap.srv`

```rosidl
# Set a new map together with an initial pose

# Requested 2D map to be set.
nav_msgs/OccupancyGrid map

# Estimated initial pose when setting new map.
geometry_msgs/PoseWithCovarianceStamped initial_pose
---

# True if the map was successfully set, false otherwise.
bool success
```

## navigation

### AdjustNavigationSpeed `srv` {/* #navigation-srv-adjustnavigationspeed-srv */}

`navigation/srv/AdjustNavigationSpeed.srv`

```rosidl
# robonix/service/navigation/adjust_speed — change the speed limit of an
# active navigation run without replacing its goal.
#
# direction:
#   "faster" — increase by the provider's configured percentage step
#   "slower" — decrease by the configured percentage step
#   "normal" — restore the configured default percentage
#
# Empty run_id targets the most recent active navigation run. By default the
# adjustment belongs to that run and is restored when the run terminates.
# persist=true applies the adjustment to the provider session instead; run_id
# is then ignored.
string direction
string run_id
bool persist
---
bool accepted
bool changed
# Percentage of the deployment-configured linear-speed ceiling.
float64 effective_percentage
# Planar linear-speed ceiling in metres per second (m/s).
float64 effective_linear_speed_mps
# "goal" for an automatically restored override, or "session" if persistent.
string scope
string run_id
string detail
```

### CancelNavigation `srv` {/* #navigation-srv-cancelnavigation-srv */}

`navigation/srv/CancelNavigation.srv`

```rosidl
# robonix/service/navigation/navigate/cancel — request cancellation of a
# navigation goal (RPC). Empty `run_id` cancels the current active
# goal.
string run_id
---
bool accepted
string detail
```

### GetNavigationSpeedLimit `srv` {/* #navigation-srv-getnavigationspeedlimit-srv */}

`navigation/srv/GetNavigationSpeedLimit.srv`

```rosidl
# robonix/service/navigation/get_speed_limit — read the configured and current
# navigation speed limits without changing them.
---
bool available
# Deployment hard ceiling for planar linear speed, in metres per second (m/s).
float64 max_linear_speed_mps
# All percentage fields use percent in the range (0, 100].
float64 default_percentage
float64 min_percentage
# Additive change in percentage points, not a multiplicative ratio.
float64 step_percentage
float64 effective_percentage
# Current planar linear-speed ceiling in metres per second (m/s).
float64 effective_linear_speed_mps
# "goal" or "session".
string scope
string run_id
string detail
```

### GetNavigationStatus `srv` {/* #navigation-srv-getnavigationstatus-srv */}

`navigation/srv/GetNavigationStatus.srv`

```rosidl
# robonix/service/navigation/navigate/status — query status of a navigation goal (RPC)
string run_id
---
bool known
string state
string detail
```

### Navigate `srv` {/* #navigation-srv-navigate-srv */}

`navigation/srv/Navigate.srv`

```rosidl
# robonix/service/navigation/navigate — goal-based navigation (RPC).
# Returns an optional provider-allocated `run_id` so callers can address the
# goal in the async sub-contracts `navigate/status` and `navigate/cancel`.
# Empty run_id means those sub-contracts should target the most recent
# navigation call.
geometry_msgs/PoseStamped goal
---
bool accepted
string run_id
string detail
```

### NavigationStatus `msg` {/* #navigation-msg-navigationstatus-msg */}

`navigation/msg/NavigationStatus.msg`

```rosidl
# Navigation goal status
# status values: success, failed, navigating, timeout, cancelled
string goal_id
string status
```

### SetNavigationSpeedLimit `srv` {/* #navigation-srv-setnavigationspeedlimit-srv */}

`navigation/srv/SetNavigationSpeedLimit.srv`

```rosidl
# robonix/service/navigation/set_speed_limit — set an explicit percentage of
# the deployment-configured maximum navigation speed.
#
# Empty run_id targets the most recent active navigation run. By default the
# limit belongs to that run and is restored when the run terminates.
# persist=true applies the limit to the provider session instead; run_id is
# then ignored.
float64 percentage
string run_id
bool persist
---
bool accepted
bool changed
# Percentage of the deployment-configured linear-speed ceiling.
float64 effective_percentage
# Planar linear-speed ceiling in metres per second (m/s).
float64 effective_linear_speed_mps
# "goal" for an automatically restored override, or "session" if persistent.
string scope
string run_id
string detail
```

## outdoor_execution

### AdjustOutdoorSpeed `srv` {/* #outdoor-execution-srv-adjustoutdoorspeed-srv */}

`outdoor_execution/srv/AdjustOutdoorSpeed.srv`

```rosidl
# robonix/service/navigation_outdoor/adjust_speed — adjust the session speed
# limit for one terrain ("flat" or "stairs") by one step or reset to default.
# Target terrain: "flat" or "stairs".
string terrain
# Adjustment direction: "faster", "slower", or "normal".
string direction
---
bool ok
string detail
float64 flat_speed_mps
float64 stairs_speed_mps
float64 max_linear_speed_mps
float64 min_linear_speed_mps
float64 step_mps
```

### CalibrateHeading `srv` {/* #outdoor-execution-srv-calibrateheading-srv */}

`outdoor_execution/srv/CalibrateHeading.srv`

```rosidl
# SPDX-License-Identifier: MulanPSL-2.0
string request_json
---
bool ok
string detail
string result_json
```

### Cancel `srv` {/* #outdoor-execution-srv-cancel-srv */}

`outdoor_execution/srv/Cancel.srv`

```rosidl
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 OutdoorNav contributors

# Empty run_id cancels the current execution only.
string run_id
---
bool accepted
string detail
```

### FollowReference `srv` {/* #outdoor-execution-srv-followreference-srv */}

`outdoor_execution/srv/FollowReference.srv`

```rosidl
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 OutdoorNav contributors

# The JSON request includes frame_id, reference_path, goal, and request_id.
# arrival_tolerance_m and localization_grade are optional.
# If supplied, map_id, version, and origin_wgs84 must appear together.
# intervals require map identity and use cumulative distance on reference_path.
string request_json
---
bool accepted
string run_id
string detail
```

### FollowReferenceStatus `srv` {/* #outdoor-execution-srv-followreferencestatus-srv */}

`outdoor_execution/srv/FollowReferenceStatus.srv`

```rosidl
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 OutdoorNav contributors
string run_id
---
bool known
string state
string detail
string status_json
```

### GetOutdoorSpeedLimit `srv` {/* #outdoor-execution-srv-getoutdoorspeedlimit-srv */}

`outdoor_execution/srv/GetOutdoorSpeedLimit.srv`

```rosidl
# robonix/service/navigation_outdoor/get_speed_limit — read the configured and
# current outdoor navigation speed limits without changing them.
---
bool ok
string detail
# Current session speed limit on flat ground, in metres per second (m/s).
float64 flat_speed_mps
# Current session speed limit on stairs, in metres per second (m/s).
float64 stairs_speed_mps
# Deployment hard ceiling shared across terrains, in metres per second (m/s).
float64 max_linear_speed_mps
# Lower bound for session speed limits, in metres per second (m/s).
float64 min_linear_speed_mps
# Step increment used by adjust_speed, in metres per second (m/s).
float64 step_mps
```

### SetOutdoorSpeedLimit `srv` {/* #outdoor-execution-srv-setoutdoorspeedlimit-srv */}

`outdoor_execution/srv/SetOutdoorSpeedLimit.srv`

```rosidl
# robonix/service/navigation_outdoor/set_speed_limit — set an explicit session
# speed limit for one terrain ("flat" or "stairs").
# Target terrain: "flat" or "stairs".
string terrain
# Requested linear speed limit in metres per second (m/s).
float64 speed_mps
---
bool ok
string detail
float64 flat_speed_mps
float64 stairs_speed_mps
float64 max_linear_speed_mps
float64 min_linear_speed_mps
float64 step_mps
```

### Snapshot `srv` {/* #outdoor-execution-srv-snapshot-srv */}

`outdoor_execution/srv/Snapshot.srv`

```rosidl
# SPDX-License-Identifier: MulanPSL-2.0
string layer
---
bool ok
string detail
string result_json
```

### Status `srv` {/* #outdoor-execution-srv-status-srv */}

`outdoor_execution/srv/Status.srv`

```rosidl
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 OutdoorNav contributors

# Empty run_id returns service readiness and its current execution.
string run_id
---
bool known
string state
string status_json
```

### Stop `srv` {/* #outdoor-execution-srv-stop-srv */}

`outdoor_execution/srv/Stop.srv`

```rosidl
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 OutdoorNav contributors

---
bool stopped
string detail
```

## outdoor_map

### ApplyMerge `srv` {/* #outdoor-map-srv-applymerge-srv */}

`outdoor_map/srv/ApplyMerge.srv`

```rosidl
string request_json
---
bool ok
string detail
string result_json
```

### Capture `srv` {/* #outdoor-map-srv-capture-srv */}

`outdoor_map/srv/Capture.srv`

```rosidl
string request_json
---
bool ok
string detail
string result_json
```

### GetMap `srv` {/* #outdoor-map-srv-getmap-srv */}

`outdoor_map/srv/GetMap.srv`

```rosidl
string request_json
---
bool ok
string detail
string result_json
```

### PlanRoute `srv` {/* #outdoor-map-srv-planroute-srv */}

`outdoor_map/srv/PlanRoute.srv`

```rosidl
string request_json
---
bool ok
string detail
string result_json
```

### PreviewMerge `srv` {/* #outdoor-map-srv-previewmerge-srv */}

`outdoor_map/srv/PreviewMerge.srv`

```rosidl
string request_json
---
bool ok
string detail
string result_json
```

### Status `srv` {/* #outdoor-map-srv-status-srv */}

`outdoor_map/srv/Status.srv`

```rosidl
string request_json
---
bool ok
string detail
string result_json
```

## outdoor_semantics

### ListOutdoorTargets `srv` {/* #outdoor-semantics-srv-listoutdoortargets-srv */}

`outdoor_semantics/srv/ListOutdoorTargets.srv`

```rosidl
# SPDX-License-Identifier: MulanPSL-2.0
---
bool ok
string detail
string map_id
string map_version
bool robot_pose_known
float64 robot_x
float64 robot_y
OutdoorTarget[] targets
```

### OutdoorTarget `msg` {/* #outdoor-semantics-msg-outdoortarget-msg */}

`outdoor_semantics/msg/OutdoorTarget.msg`

```rosidl
# SPDX-License-Identifier: MulanPSL-2.0
# Target ID is scoped to the active map and version.
string target_id
string name
# One of poi, region, or road.
string kind
bool enabled
# Representative coordinates in metres east and north for spatial reasoning.
bool position_known
float64 x
float64 y
```

### ResolveOutdoorTarget `srv` {/* #outdoor-semantics-srv-resolveoutdoortarget-srv */}

`outdoor_semantics/srv/ResolveOutdoorTarget.srv`

```rosidl
# SPDX-License-Identifier: MulanPSL-2.0
string map_id
string map_version
string target_id
---
bool ok
string detail
# Pass this object unchanged as request_json to navigation_outdoor/follow_reference.
string execution_json
```

## perception

### PerceptionDetect `srv` {/* #perception-srv-perceptiondetect-srv */}

`perception/srv/PerceptionDetect.srv`

```rosidl
# Legacy unregistered detection IDL. No contract TOML references this file.
sensor_msgs/Image image
---
std_msgs/String results
```

## pilot

### AbortSession `srv` {/* #pilot-srv-abortsession-srv */}

`pilot/srv/AbortSession.srv`

```rosidl
string session_id
---
bool ok
```

### BatchResult `msg` {/* #pilot-msg-batchresult-msg */}

`pilot/msg/BatchResult.msg`

```rosidl
# Correlates with Plan.plan_id for this execution round.
string plan_id
string session_id

uint32 round
# Every node that reached a terminal state in this round (leaf and non-leaf),
# as a full RtdlNodeState record — not just the leaf capability-call results.
RtdlNodeState[] results
bool any_failed
```

### CapabilityCall `msg` {/* #pilot-msg-capabilitycall-msg */}

`pilot/msg/CapabilityCall.msg`

```rosidl
# One node in a Plan: invoke `contract_id` on `provider_id` with `args_json`.
# executor looks `provider_id` up in atlas at dispatch time, gets the endpoint,
# and routes via the cap's declared transport (currently MCP only for
# LLM-callable contracts).
string call_id
string provider_id
string contract_id
string args_json
```

### CapabilityCallResult `msg` {/* #pilot-msg-capabilitycallresult-msg */}

`pilot/msg/CapabilityCallResult.msg`

```rosidl
string call_id
string provider_id
string contract_id
bool success
string output
string error
```

### ListSessions `srv` {/* #pilot-srv-listsessions-srv */}

`pilot/srv/ListSessions.srv`

```rosidl
# Empty request.
---
SessionInfo[] sessions
```

### PilotEvent `msg` {/* #pilot-msg-pilotevent-msg */}

`pilot/msg/PilotEvent.msg`

```rosidl
# event_kind: 0=text_chunk 1=plan 2=batch_result 3=status 4=final_text
#             5=node_state 6=task_state
uint32 event_kind
string session_id
string text_chunk
Plan plan
BatchResult batch_result
SessionStatusEvent status
string final_text
RtdlNodeState node_state
TaskStateEvent task_state
```

### Plan `msg` {/* #pilot-msg-plan-msg */}

`pilot/msg/Plan.msg`

```rosidl
# Plan: structural payload pilot hands to executor for execution.
# Encodes an RTDL execution tree as arena nodes. Empty plans are represented
# as one sequence root node with no children.
string plan_id
string session_id
uint32 round
RtdlNode[] nodes
uint32 root_index
# Internal-only credential copied from Task. Pilot clears it from every Plan
# event sent to clients; Executor consumes it once to obtain canonical identity
# from Keystone and clears it before running the tree.
string auth_session_token
```

### RtdlNode `msg` {/* #pilot-msg-rtdlnode-msg */}

`pilot/msg/RtdlNode.msg`

```rosidl
# RTDL execution tree node encoded as an arena entry in Plan.nodes.
# node_kind: 0=sequence, 1=parallel, 2=do, 3=if, 4=repeat, 5=while
uint32 node_kind

# Child indices: sequence/parallel list; if then followed by optional else;
# repeat/while have exactly one body. Empty for do nodes.
uint32[] children

# Capability call payload for do nodes. Operators leave this empty.
CapabilityCall call

# Stable identifier for this RTDL node, generated by Pilot from the RTDL plan.
string op_id

# Human-readable intent for this RTDL node.
string description

# JSON-encoded condition expression for if and while.
# Empty for other node kinds.
string condition_json

# Result variable name for 'do'. Empty means no binding.
string bind

# Number of body executions for repeat.
uint32 repeat_count

# Maximum number of body executions for while.
uint32 max_iterations
```

### RtdlNodeState `msg` {/* #pilot-msg-rtdlnodestate-msg */}

`pilot/msg/RtdlNodeState.msg`

```rosidl
string plan_id
uint32 node_index
uint32 node_kind
uint32 state
uint32 PENDING=0
uint32 RUNNING=1
uint32 SUCCEEDED=2
uint32 FAILED=3
uint32 CANCELED=4
uint32 TIMEOUT=5
uint32 PAUSED=6
# Capability execution finished, but result verification is still pending.
uint32 VERIFYING=7
# RTDL non-leaf node result, like sequence or parallel.
string operator_detail
# RTDL leaf node result.
CapabilityCallResult leaf_result
# Stable identifier copied from Plan.nodes[node_index].
string op_id
# Human-readable intent copied from Plan.nodes[node_index].
string description
```

### SessionInfo `msg` {/* #pilot-msg-sessioninfo-msg */}

`pilot/msg/SessionInfo.msg`

```rosidl
string session_id
uint32 state
uint64 created_at_ms
uint32 turn_count
```

### SessionStatusEvent `msg` {/* #pilot-msg-sessionstatusevent-msg */}

`pilot/msg/SessionStatusEvent.msg`

```rosidl
# SessionState: ACTIVE=0 COMPLETED=1 FAILED=2 WAITING_INPUT=3
string session_id
uint32 state
string message
```

### SubmitTask `srv` {/* #pilot-srv-submittask-srv */}

`pilot/srv/SubmitTask.srv`

```rosidl
pilot/Task task
---
pilot/PilotEvent event
```

### Task `msg` {/* #pilot-msg-task-msg */}

`pilot/msg/Task.msg`

```rosidl
# TaskSource: TEXT=0 AUDIO=1 API=2
#
# TODO(post-liaison-port): drop `source` + `audio_data` — modality
# normalisation belongs in liaison (mic → ASR → text → pilot). pilot
# should never see PCM bytes. Keeping them here only because liaison's
# `dev` branch still writes raw audio into Task; remove once liaison
# moves off this path.
#
# TODO(post-liaison-port): add `string user_id` — who issued the task
# (free-form: user@host, uuid, …). `session_id` only identifies the
# conversation thread, not the user. Multi-user-on-one-robot has no
# discriminator today.
#
# TODO(post-liaison-port): replace `context_json` with typed control
# bools. Current consumers parse JSON for two flags only:
#   {"session_end": true}  → trigger compact_memory, no VLM turn
#   {"abort_turn":  true}  → cancel any in-flight turn for session_id
# Lift those into `bool session_end` + `bool abort_turn` fields; keep
# context_json as the genuine-extras escape hatch (image refs, location,
# …). Liaison currently writes to context_json directly, so deferred
# until liaison ports.
string task_id
string session_id
uint32 source
string text
uint8[] audio_data
string context_json
uint64 timestamp_ms
# Opaque Keystone credential installed by Liaison or supplied by a direct
# caller. Pilot validates it when Keystone is required and forwards it to
# Executor for revalidation before capability dispatch.
string auth_session_token
```

### TaskStateEvent `msg` {/* #pilot-msg-taskstateevent-msg */}

`pilot/msg/TaskStateEvent.msg`

```rosidl
# The pilot's tasks, forwarded to the chat for live display.
# goal, success_criterion and status describe the task of the latest user
# message, as before task lists; status is "in_progress" | "done" | "failed" |
# "superseded" (empty until there is a task). Fields are positional: add new
# ones at the end only.
string goal
string success_criterion
string status
# The id of that task.
string task_id
# Every task of the session, oldest first.
TaskSummary[] tasks
```

### TaskSummary `msg` {/* #pilot-msg-tasksummary-msg */}

`pilot/msg/TaskSummary.msg`

```rosidl
# One task of a Pilot session, as TaskStateEvent lists them.
# status: "in_progress" | "done" | "failed" | "superseded".
string task_id
string goal
string success_criterion
string status
string status_reason
# Ids of the user messages filed under this task, in order.
string[] message_ids
# Plan ids of the RTDL trees dispatched for this task, in order.
string[] plan_ids
```

## quadruped

### SetPosture `srv` {/* #quadruped-srv-setposture-srv */}

`quadruped/srv/SetPosture.srv`

```rosidl
# Set a quadruped to a named body posture, such as stand, sit, or crouch.
string posture_name
---
bool success
string message
```

## rcl_interfaces

### DescribeParameters `srv` {/* #rcl-interfaces-rcl-interfaces-srv-describeparameters-srv */}

`rcl_interfaces/rcl_interfaces/srv/DescribeParameters.srv`

```rosidl
# A list of parameters of which to get the descriptor.
string[] names

---
# A list of the descriptors of all parameters requested in the same order
# as they were requested. This list has the same length as the list of
# parameters requested.
ParameterDescriptor[] descriptors
```

### FloatingPointRange `msg` {/* #rcl-interfaces-rcl-interfaces-msg-floatingpointrange-msg */}

`rcl_interfaces/rcl_interfaces/msg/FloatingPointRange.msg`

```rosidl
# Represents bounds and a step value for a floating point typed parameter.

# Start value for valid values, inclusive.
float64 from_value

# End value for valid values, inclusive.
float64 to_value

# Size of valid steps between the from and to bound.
#
# Step is considered to be a magnitude, therefore negative values are treated
# the same as positive values, and a step value of zero implies a continuous
# range of values.
#
# Ideally, the step would be less than or equal to the distance between the
# bounds, as well as an even multiple of the distance between the bounds, but
# neither are required.
#
# If the absolute value of the step is larger than or equal to the distance
# between the two bounds, then the bounds will be the only valid values. e.g. if
# the range is defined as {from_value: 1.0, to_value: 2.0, step: 5.0} then the
# valid values will be 1.0 and 2.0.
#
# If the step is less than the distance between the bounds, but the distance is
# not a multiple of the step, then the "to" bound will always be a valid value,
# e.g. if the range is defined as {from_value: 2.0, to_value: 5.0, step: 2.0}
# then the valid values will be 2.0, 4.0, and 5.0.
float64 step
```

### GetParameterTypes `srv` {/* #rcl-interfaces-rcl-interfaces-srv-getparametertypes-srv */}

`rcl_interfaces/rcl_interfaces/srv/GetParameterTypes.srv`

```rosidl
# A list of parameter names.
# TODO(wjwwood): link to parameter naming rules.
string[] names

---
# List of types which is the same length and order as the provided names.
#
# The type enum is defined in ParameterType.msg. ParameterType.PARAMETER_NOT_SET
# indicates that the parameter is not currently set.
uint8[] types
```

### GetParameters `srv` {/* #rcl-interfaces-rcl-interfaces-srv-getparameters-srv */}

`rcl_interfaces/rcl_interfaces/srv/GetParameters.srv`

```rosidl
# TODO(wjwwood): Decide on the rules for grouping, nodes, and parameter "names"
# in general, then link to that.
#
# For more information about parameters and naming rules, see:
# https://design.ros2.org/articles/ros_parameters.html
# https://github.com/ros2/design/pull/241

# A list of parameter names to get.
string[] names

---
# List of values which is the same length and order as the provided names. If a
# parameter was not yet set, the value will have PARAMETER_NOT_SET as the
# type.
ParameterValue[] values
```

### IntegerRange `msg` {/* #rcl-interfaces-rcl-interfaces-msg-integerrange-msg */}

`rcl_interfaces/rcl_interfaces/msg/IntegerRange.msg`

```rosidl
# Represents bounds and a step value for an integer typed parameter.

# Start value for valid values, inclusive.
int64 from_value

# End value for valid values, inclusive.
int64 to_value

# Size of valid steps between the from and to bound.
#
# A step value of zero implies a continuous range of values. Ideally, the step
# would be less than or equal to the distance between the bounds, as well as an
# even multiple of the distance between the bounds, but neither are required.
#
# If the absolute value of the step is larger than or equal to the distance
# between the two bounds, then the bounds will be the only valid values. e.g. if
# the range is defined as {from_value: 1, to_value: 2, step: 5} then the valid
# values will be 1 and 2.
#
# If the step is less than the distance between the bounds, but the distance is
# not a multiple of the step, then the "to" bound will always be a valid value,
# e.g. if the range is defined as {from_value: 2, to_value: 5, step: 2} then
# the valid values will be 2, 4, and 5.
uint64 step
```

### ListParameters `srv` {/* #rcl-interfaces-rcl-interfaces-srv-listparameters-srv */}

`rcl_interfaces/rcl_interfaces/srv/ListParameters.srv`

```rosidl
# Recursively get parameters with unlimited depth.
uint64 DEPTH_RECURSIVE=0

# The list of parameter prefixes to query.
string[] prefixes

# Relative depth from given prefixes to return.
#
# Use DEPTH_RECURSIVE to get the recursive parameters and prefixes for each prefix.
uint64 depth

---
# The list of parameter names and their prefixes.
ListParametersResult result
```

### ListParametersResult `msg` {/* #rcl-interfaces-rcl-interfaces-msg-listparametersresult-msg */}

`rcl_interfaces/rcl_interfaces/msg/ListParametersResult.msg`

```rosidl
# The resulting parameters under the given prefixes.
string[] names

# The resulting prefixes under the given prefixes.
# TODO(wjwwood): link to prefix definition and rules.
string[] prefixes
```

### Log `msg` {/* #rcl-interfaces-rcl-interfaces-msg-log-msg */}

`rcl_interfaces/rcl_interfaces/msg/Log.msg`

```rosidl
##
## Severity level constants
##
## These logging levels follow the Python Standard
## https://docs.python.org/3/library/logging.html#logging-levels
## And are implemented in rcutils as well
## https://github.com/ros2/rcutils/blob/35f29850064e0c33a4063cbc947ebbfeada11dba/include/rcutils/logging.h#L164-L172
## This leaves space for other standard logging levels to be inserted in the middle in the future,
## as well as custom user defined levels.
## Since there are several other logging enumeration standard for different implementations,
## other logging implementations may need to provide level mappings to match their internal implementations.
##

# Debug is for pedantic information, which is useful when debugging issues.
byte DEBUG=10

# Info is the standard informational level and is used to report expected
# information.
byte INFO=20

# Warning is for information that may potentially cause issues or possibly unexpected
# behavior.
byte WARN=30

# Error is for information that this node cannot resolve.
byte ERROR=40

# Information about a impending node shutdown.
byte FATAL=50

##
## Fields
##

# Timestamp when this message was generated by the node.
builtin_interfaces/Time stamp

# Corresponding log level, see above definitions.
uint8 level

# The name representing the logger this message came from.
string name

# The full log message.
string msg

# The file the message came from.
string file

# The function the message came from.
string function

# The line in the file the message came from.
uint32 line
```

### Parameter `msg` {/* #rcl-interfaces-rcl-interfaces-msg-parameter-msg */}

`rcl_interfaces/rcl_interfaces/msg/Parameter.msg`

```rosidl
# This is the message to communicate a parameter. It is an open struct with an enum in
# the descriptor to select which value is active.

# The full name of the parameter.
string name

# The parameter's value which can be one of several types, see
# `ParameterValue.msg` and `ParameterType.msg`.
ParameterValue value
```

### ParameterDescriptor `msg` {/* #rcl-interfaces-rcl-interfaces-msg-parameterdescriptor-msg */}

`rcl_interfaces/rcl_interfaces/msg/ParameterDescriptor.msg`

```rosidl
# This is the message to communicate a parameter's descriptor.

# The name of the parameter.
string name

# Enum values are defined in the `ParameterType.msg` message.
uint8 type

# Description of the parameter, visible from introspection tools.
string description

# Parameter constraints

# Plain English description of additional constraints which cannot be expressed
# with the available constraints, e.g. "only prime numbers".
#
# By convention, this should only be used to clarify constraints which cannot
# be completely expressed with the parameter constraints below.
string additional_constraints

# If 'true' then the value cannot change after it has been initialized.
bool read_only false

# If true, the parameter is allowed to change type.
bool dynamic_typing false

# If any of the following sequences are not empty, then the constraint inside of
# them apply to this parameter.
#
# FloatingPointRange and IntegerRange are mutually exclusive.

# FloatingPointRange consists of a from_value, a to_value, and a step.
FloatingPointRange[<=1] floating_point_range

# IntegerRange consists of a from_value, a to_value, and a step.
IntegerRange[<=1] integer_range
```

### ParameterEvent `msg` {/* #rcl-interfaces-rcl-interfaces-msg-parameterevent-msg */}

`rcl_interfaces/rcl_interfaces/msg/ParameterEvent.msg`

```rosidl
# This message contains a parameter event.
# Because the parameter event was an atomic update, a specific parameter name
# can only be in one of the three sets.

# The time stamp when this parameter event occurred.
builtin_interfaces/Time stamp

# Fully qualified ROS path to node.
string node

# New parameters that have been set for this node.
Parameter[] new_parameters

# Parameters that have been changed during this event.
Parameter[] changed_parameters

# Parameters that have been deleted during this event.
Parameter[] deleted_parameters
```

### ParameterEventDescriptors `msg` {/* #rcl-interfaces-rcl-interfaces-msg-parametereventdescriptors-msg */}

`rcl_interfaces/rcl_interfaces/msg/ParameterEventDescriptors.msg`

```rosidl
# This message contains descriptors of a parameter event.
# It was an atomic update.
# A specific parameter name can only be in one of the three sets.

ParameterDescriptor[] new_parameters
ParameterDescriptor[] changed_parameters
ParameterDescriptor[] deleted_parameters
```

### ParameterType `msg` {/* #rcl-interfaces-rcl-interfaces-msg-parametertype-msg */}

`rcl_interfaces/rcl_interfaces/msg/ParameterType.msg`

```rosidl
# These types correspond to the value that is set in the ParameterValue message.

# Default value, which implies this is not a valid parameter.
uint8 PARAMETER_NOT_SET=0

uint8 PARAMETER_BOOL=1
uint8 PARAMETER_INTEGER=2
uint8 PARAMETER_DOUBLE=3
uint8 PARAMETER_STRING=4
uint8 PARAMETER_BYTE_ARRAY=5
uint8 PARAMETER_BOOL_ARRAY=6
uint8 PARAMETER_INTEGER_ARRAY=7
uint8 PARAMETER_DOUBLE_ARRAY=8
uint8 PARAMETER_STRING_ARRAY=9
```

### ParameterValue `msg` {/* #rcl-interfaces-rcl-interfaces-msg-parametervalue-msg */}

`rcl_interfaces/rcl_interfaces/msg/ParameterValue.msg`

```rosidl
# Used to determine which of the next *_value fields are set.
# ParameterType.PARAMETER_NOT_SET indicates that the parameter was not set
# (if gotten) or is uninitialized.
# Values are enumerated in `ParameterType.msg`.

# The type of this parameter, which corresponds to the appropriate field below.
uint8 type

# "Variant" style storage of the parameter value. Only the value corresponding
# the type field will have valid information.

# Boolean value, can be either true or false.
bool bool_value

# Integer value ranging from -9,223,372,036,854,775,808 to
# 9,223,372,036,854,775,807.
int64 integer_value

# A double precision floating point value following IEEE 754.
float64 double_value

# A textual value with no practical length limit.
string string_value

# An array of bytes, used for non-textual information.
byte[] byte_array_value

# An array of boolean values.
bool[] bool_array_value

# An array of 64-bit integer values.
int64[] integer_array_value

# An array of 64-bit floating point values.
float64[] double_array_value

# An array of string values.
string[] string_array_value
```

### SetParameters `srv` {/* #rcl-interfaces-rcl-interfaces-srv-setparameters-srv */}

`rcl_interfaces/rcl_interfaces/srv/SetParameters.srv`

```rosidl
# A list of parameters to set.
Parameter[] parameters

---
# Indicates whether setting each parameter succeeded or not and why.
SetParametersResult[] results
```

### SetParametersAtomically `srv` {/* #rcl-interfaces-rcl-interfaces-srv-setparametersatomically-srv */}

`rcl_interfaces/rcl_interfaces/srv/SetParametersAtomically.srv`

```rosidl
# A list of parameters to set atomically.
#
# This call will either set all values, or none of the values.
Parameter[] parameters

---
# Indicates whether setting all of the parameters succeeded or not and why.
SetParametersResult result
```

### SetParametersResult `msg` {/* #rcl-interfaces-rcl-interfaces-msg-setparametersresult-msg */}

`rcl_interfaces/rcl_interfaces/msg/SetParametersResult.msg`

```rosidl
# A true value of the same index indicates that the parameter was set
# successfully. A false value indicates the change was rejected.
bool successful

# Reason why the setting was either successful or a failure. This should only be
# used for logging and user interfaces.
string reason
```

## rosgraph_msgs

### Clock `msg` {/* #rcl-interfaces-rosgraph-msgs-msg-clock-msg */}

`rcl_interfaces/rosgraph_msgs/msg/Clock.msg`

```rosidl
# This message communicates the current time.
#
# For more information, see https://design.ros2.org/articles/clock_and_time.html.
builtin_interfaces/Time clock
```

## semantic_map

### DeleteObject `srv` {/* #semantic-map-srv-deleteobject-srv */}

`semantic_map/srv/DeleteObject.srv`

```rosidl
# Delete one derived Scene object by stable id.
# The robot self-object and user-authored annotations are not accepted.

# Stable Scene object id, exactly as returned by ListObjects. Not a label.
string object_id
# Map epoch the caller last observed, from the ListObjects response. Scene
# rejects the call if the live binding has moved since — the operator would
# otherwise be deleting from a map they are no longer looking at. Re-read
# ListObjects and retry. This is a staleness check, not an authorization one.
string expected_map_id
# Generation from the same ListObjects response; -1 when the active mapping
# provider exposes no generation. Must match exactly, including -1.
int64 expected_generation
# false: delete from the live runtime only, so a reload restores the object.
# true: also delete the row from the saved map's semantic snapshot, making it
# permanent. Requires the map to have been saved; fails otherwise.
bool persist_to_snapshot
# Optional free-text record of why this correction was made, stored with the
# object's provenance. Operator corrections outrank perception and are exempt
# from expiry, so an unexplained one is hard to review later. Empty is allowed.
# Leading and trailing whitespace is stripped and the stored text is capped at
# 512 characters; anything beyond that is dropped rather than rejected.
string note
---
# Echo of the id that was deleted.
string deleted_id
# Epoch the delete actually applied under; equals the expected_* inputs.
string map_id
int64 generation
# Whether the snapshot row was removed. Only ever true when the request asked
# for it; a runtime-only delete reports false rather than failing.
bool persisted
```

### Find `srv` {/* #semantic-map-srv-find-srv */}

`semantic_map/srv/Find.srv`

```rosidl
# robonix/system/scene/find — the objects matching every given constraint,
# nearest the robot first. An empty constraint matches everything.

# A class or caption word, e.g. "chair".
string label
# A region name.
string region
# Optional: the object must stand in this scene-graph relation to the object
# `anchor`, e.g. relation "near", anchor "scene.object.0007" (the sofa).
# One of near, on_top_of, under, inside, contains, reachable_by.
string relation
# Object id the relation is measured against.
string anchor
---
Object[] objects
# Why nothing matched, when nothing did.
string detail
```

### FlushObjects `srv` {/* #semantic-map-srv-flushobjects-srv */}

`semantic_map/srv/FlushObjects.srv`

```rosidl
# Delete every derived Scene object in the current map epoch.
# The robot self-object and user-authored annotations are preserved.
# Rooms, POIs, and the occupancy map are annotations and are untouched.

# Map epoch the caller last observed, from the ListObjects response. Scene
# rejects the call if the live binding has moved since — without this a flush
# queued against one map could land on another. Re-read ListObjects and retry.
# This is a staleness check, not an authorization one.
string expected_map_id
# Generation from the same ListObjects response; -1 when the active mapping
# provider exposes no generation. Must match exactly, including -1.
int64 expected_generation
# false: clear the live runtime only, so a reload restores the objects.
# true: also clear the saved map's semantic snapshot, making it permanent.
# Requires the map to have been saved; fails otherwise.
bool persist_to_snapshot
# Optional free-text record of why this correction was made, stored with the
# object's provenance. Operator corrections outrank perception and are exempt
# from expiry, so an unexplained one is hard to review later. Empty is allowed.
# Leading and trailing whitespace is stripped and the stored text is capped at
# 512 characters; anything beyond that is dropped rather than rejected.
string note
---
# How many derived objects were removed. Zero is a success, not an error.
uint64 deleted_count
# Epoch the flush actually applied under; equals the expected_* inputs.
string map_id
int64 generation
# Whether the snapshot rows were cleared. Only ever true when the request
# asked for it; a runtime-only flush reports false rather than failing.
bool persisted
```

### GetObjectContext `srv` {/* #semantic-map-srv-getobjectcontext-srv */}

`semantic_map/srv/GetObjectContext.srv`

```rosidl
# robonix/system/scene/get_object_context — return one object's node
# info, its direct relations, and nearby objects sorted by distance.
string object_id
---
SceneGraphNode object
SceneGraphEdge[] relations
Object[] nearby_objects
```

### GetRobotContext `srv` {/* #semantic-map-srv-getrobotcontext-srv */}

`semantic_map/srv/GetRobotContext.srv`

```rosidl
# Return the current spatial context used by Pilot before planning.
---
bool pose_known
string map_id
float64 x
float64 y
float64 z
float64 yaw
string region_id
string region_name
string[] containing_area_ids
string[] containing_area_names
Object[] nearby_objects
float64 observed_at_unix
float64 snapshot_at_unix
bool stale
string reason
```

### GetSceneGraph `srv` {/* #semantic-map-srv-getscenegraph-srv */}

`semantic_map/srv/GetSceneGraph.srv`

```rosidl
# robonix/system/scene/get_scene_graph — return the current scene graph
# snapshot with all stable nodes and their inferred relations.
---
SceneGraphNode[] nodes
SceneGraphEdge[] edges
SceneAnnotation[] annotations
float64 updated_at
```

### GoalNear `srv` {/* #semantic-map-srv-goalnear-srv */}

`semantic_map/srv/GoalNear.srv`

```rosidl
# robonix/system/scene/goal_near — find a navigation-safe approach pose
# near a registered physical scene object. Room annotations are rejected;
# use robonix/system/scene/goal_region for regions. Map-frame (x, y, yaw); pass to
# robonix/service/navigation/navigate after.
#
# `reachable=false` when the occupancy grid has no free cell within
# the (service-side-default) search radius of the object — caller
# should pick a different target. `reason` is a short human-readable
# string for both branches.

string object_id
---
bool reachable
float64 x
float64 y
float64 yaw
string reason
```

### GoalRegion `srv` {/* #semantic-map-srv-goalregion-srv */}

`semantic_map/srv/GoalRegion.srv`

```rosidl
# robonix/system/scene/goal_region - find a navigation-safe pose inside
# a user-defined region annotation. The returned map-frame pose is always
# inside the region polygon; pass it to navigation/navigate.

string region_id
---
bool reachable
float64 x
float64 y
float64 yaw
string reason
```

### GoalRoom `srv` {/* #semantic-map-srv-goalroom-srv */}

`semantic_map/srv/GoalRoom.srv`

```rosidl
# DEPRECATED: use robonix/system/scene/goal_region (GoalRegion.srv). Kept so
# callers written against the old name keep working; same behaviour.
#
# robonix/system/scene/goal_room - find a navigation-safe pose inside
# a user-defined room annotation. The returned map-frame pose is always
# inside the room polygon; pass it to navigation/navigate.

string room_id
---
bool reachable
float64 x
float64 y
float64 yaw
string reason
```

### ListObjects `srv` {/* #semantic-map-srv-listobjects-srv */}

`semantic_map/srv/ListObjects.srv`

```rosidl
# robonix/system/scene/list_objects — return every object the scene
# registry currently believes exists. Room entries remain for v1
# compatibility; new callers should use ListRegions for full room geometry.
---
# Every object Scene currently believes exists, robot self-object included.
Object[] objects
# Wall-clock time this snapshot was taken, seconds since the Unix epoch.
float64 stamp_unix
# Map epoch this snapshot belongs to. Pass it back verbatim as expected_map_id
# on any correction call so Scene can reject an edit aimed at a stale map.
string map_id
# Generation counter of the same epoch, advanced whenever the map binding
# changes. Pass it back verbatim as expected_generation.
# -1 means the active mapping provider does not expose a generation.
int64 generation
# Whether `generation` is a real counter. When false the epoch check degrades
# to comparing map_id alone, so two edits racing inside one map are no longer
# ordered against each other. Callers that care about that race must read this
# rather than infer it from generation == -1.
bool generation_supported
```

### ListRegions `srv` {/* #semantic-map-srv-listregions-srv */}

`semantic_map/srv/ListRegions.srv`

```rosidl
# robonix/system/scene/list_regions — return user-authored room regions.
# Physical objects are deliberately excluded; use list_objects for them.
---
Region[] regions
string map_id
float64 stamp_unix
```

### ListRelations `srv` {/* #semantic-map-srv-listrelations-srv */}

`semantic_map/srv/ListRelations.srv`

```rosidl
# robonix/system/scene/list_relations — list scene graph edges,
# optionally filtered by relation type. Pass empty string for all.
string relation
---
SceneGraphEdge[] edges
```

### Object `msg` {/* #semantic-map-msg-object-msg */}

`semantic_map/msg/Object.msg`

```rosidl
# One tracked thing in the world. Flat primitives only — no nested types,
# no enums. Position is `frame_id` xyz + yaw (radians, CCW around +z).
# The robot itself appears here with its current map-frame pose;
# yaw is meaningful for it. For passive objects yaw is the best-effort
# orientation the registry has (0.0 if unknown). The registry only
# emits objects it currently believes exist (no missing flag).

string id
string label
float64 x
float64 y
float64 z
float64 yaw
# Full extents of the gravity-aligned box along its own axes, metres.
# Zero on entries the registry holds no box for, such as annotations.
# UpdateObjectGeometry requires these, so they have to be readable here:
# an operator nudging one object must be able to resend its current size
# instead of guessing it.
float64 size_x
float64 size_y
float64 size_z
# World frame that x/y/z/yaw and the extents are expressed in.
# UpdateObjectGeometry rejects a frame that differs from the object's own,
# so the caller has to be able to read it here. Empty means the producer did
# not record a frame, not that the coordinates are frameless: scene-graph
# derived entries carry map-frame coordinates but no frame string, so an
# edit built from one of those is rejected rather than applied blind.
string frame_id
# Observations fused into this object so far. It advances on every
# perception update, so a caller that read an object and then edits it can
# tell whether perception moved underneath it. Zero for entries the
# registry did not derive from perception. int32 rather than an unsigned
# type to match SceneGraphNode.observation_count, which is the same
# quantity under the same name and is already published.
int32 observation_count
float64 last_seen_unix
```

### Region `msg` {/* #semantic-map-msg-region-msg */}

`semantic_map/msg/Region.msg`

```rosidl
# User-authored region anchored to the active SLAM map.
# `id` is the stable Scene identifier accepted directly by goal_region.

string id
string kind
string name
float64[] points_xy
float64 theta
bool stale
string stale_reason
float64 updated_at_unix
```

### SceneAnnotation `msg` {/* #semantic-map-msg-sceneannotation-msg */}

`semantic_map/msg/SceneAnnotation.msg`

```rosidl
# User-authored semantic annotation anchored to the SLAM map.
# Rooms and POIs are maintained by scene, persisted per map_id, and
# returned with the scene graph so clients/agents can reason about
# human-provided regions as first-class scene context.

string annotation_id
string kind
string name
float64[] points_xy
float64 theta
bool stale
string stale_reason
float64 updated_at_unix
```

### SceneGraphEdge `msg` {/* #semantic-map-msg-scenegraphedge-msg */}

`semantic_map/msg/SceneGraphEdge.msg`

```rosidl
# Directed relation between two scene graph nodes.
# relation is one of: near, on_top_of, under, inside, contains,
# attached_to, part_of, same_object.

string source_id
string target_id
string relation
float64 confidence
string reason
```

### SceneGraphNode `msg` {/* #semantic-map-msg-scenegraphnode-msg */}

`semantic_map/msg/SceneGraphNode.msg`

```rosidl
# One node in the scene graph. Corresponds to a stable object in the
# scene registry, enriched with a caption and observation metadata.

string object_id
string label
string caption
float64 x
float64 y
float64 z
float64 confidence
int32 observation_count
float64 last_seen_unix
```

### UpdateObjectGeometry `srv` {/* #semantic-map-srv-updateobjectgeometry-srv */}

`semantic_map/srv/UpdateObjectGeometry.srv`

```rosidl
# Replace one derived Scene object's pose and yaw-only bounding box.
# Coordinates and dimensions use SI units: metres and radians.
# The frame must match the object's existing authoritative world frame.
# Manual geometry is provenance-marked and is not navigation-grade.

# Stable Scene object id, exactly as returned by ListObjects. Not a label.
string object_id
# Object centre in `frame_id`, metres.
float64 x
float64 y
float64 z
# Rotation about the world Z axis, radians. The box is yaw-only: roll and
# pitch are not representable, because Scene's boxes are gravity-aligned.
float64 yaw
# Full extents of the box along its own axes, metres. Must be positive.
float64 size_x
float64 size_y
float64 size_z
# World frame the coordinates are expressed in. Must equal the object's
# current frame; Scene rejects a mismatch rather than silently reinterpreting
# the numbers in another frame.
string frame_id
# Map epoch the caller last observed, from the ListObjects response. Scene
# rejects the call if the live binding has moved since. Re-read ListObjects
# and retry. This is a staleness check, not an authorization one.
string expected_map_id
# Generation from the same ListObjects response; -1 when the active mapping
# provider exposes no generation. Must match exactly, including -1.
int64 expected_generation
# false: apply to the live runtime only, so a reload loses the correction.
# true: also write it to the saved map's semantic snapshot, making it
# permanent. Requires the map to have been saved; fails otherwise.
bool persist_to_snapshot
# Optional free-text record of why this correction was made, stored with the
# object's provenance. Operator corrections outrank perception and are exempt
# from expiry, so an unexplained one is hard to review later. Empty is allowed.
# Leading and trailing whitespace is stripped and the stored text is capped at
# 512 characters; anything beyond that is dropped rather than rejected.
string note
---
# The object as it now stands, with the geometry and provenance applied.
Object object
# Epoch the update actually applied under; equals the expected_* inputs.
string map_id
int64 generation
# Whether the snapshot row was written. Only ever true when the request asked
# for it; a runtime-only edit reports false rather than failing.
bool persisted
```

### UpdateObjectLabel `srv` {/* #semantic-map-srv-updateobjectlabel-srv */}

`semantic_map/srv/UpdateObjectLabel.srv`

```rosidl
# Update the operator-owned semantic label of one derived Scene object.
# An operator label is sticky: it overrides the model's own label and survives
# further observations, so the perception pipeline stops renaming the object.

# Stable Scene object id, exactly as returned by ListObjects. Not a label.
string object_id
# The new label to display. Ignored when clear_override=true.
string label
# Restore the model-owned label state saved before the first operator edit,
# handing the object back to label voting. Use this to undo a wrong
# correction rather than typing the model's old label back in by hand.
bool clear_override
# Map epoch the caller last observed, from the ListObjects response. Scene
# rejects the call if the live binding has moved since. Re-read ListObjects
# and retry. This is a staleness check, not an authorization one.
string expected_map_id
# Generation from the same ListObjects response; -1 when the active mapping
# provider exposes no generation. Must match exactly, including -1.
int64 expected_generation
# false: apply to the live runtime only, so a reload loses the correction.
# true: also write it to the saved map's semantic snapshot, making it
# permanent. Requires the map to have been saved; fails otherwise.
bool persist_to_snapshot
# Optional free-text record of why this correction was made, stored with the
# object's provenance. Operator corrections outrank perception and are exempt
# from expiry, so an unexplained one is hard to review later. Empty is allowed.
# Leading and trailing whitespace is stripped and the stored text is capped at
# 512 characters; anything beyond that is dropped rather than rejected.
string note
---
# The object as it now stands, with the label and provenance applied.
Object object
# Epoch the update actually applied under; equals the expected_* inputs.
string map_id
int64 generation
# Whether the snapshot row was written. Only ever true when the request asked
# for it; a runtime-only edit reports false rather than failing.
bool persisted
```

## sensor_msgs

### BatteryState `msg` {/* #common-interfaces-sensor-msgs-msg-batterystate-msg */}

`common_interfaces/sensor_msgs/msg/BatteryState.msg`

```rosidl

# Constants are chosen to match the enums in the linux kernel
# defined in include/linux/power_supply.h as of version 3.7
# The one difference is for style reasons the constants are
# all uppercase not mixed case.

# Power supply status constants
uint8 POWER_SUPPLY_STATUS_UNKNOWN = 0
uint8 POWER_SUPPLY_STATUS_CHARGING = 1
uint8 POWER_SUPPLY_STATUS_DISCHARGING = 2
uint8 POWER_SUPPLY_STATUS_NOT_CHARGING = 3
uint8 POWER_SUPPLY_STATUS_FULL = 4

# Power supply health constants
uint8 POWER_SUPPLY_HEALTH_UNKNOWN = 0
uint8 POWER_SUPPLY_HEALTH_GOOD = 1
uint8 POWER_SUPPLY_HEALTH_OVERHEAT = 2
uint8 POWER_SUPPLY_HEALTH_DEAD = 3
uint8 POWER_SUPPLY_HEALTH_OVERVOLTAGE = 4
uint8 POWER_SUPPLY_HEALTH_UNSPEC_FAILURE = 5
uint8 POWER_SUPPLY_HEALTH_COLD = 6
uint8 POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE = 7
uint8 POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE = 8

# Power supply technology (chemistry) constants
uint8 POWER_SUPPLY_TECHNOLOGY_UNKNOWN = 0
uint8 POWER_SUPPLY_TECHNOLOGY_NIMH = 1
uint8 POWER_SUPPLY_TECHNOLOGY_LION = 2
uint8 POWER_SUPPLY_TECHNOLOGY_LIPO = 3
uint8 POWER_SUPPLY_TECHNOLOGY_LIFE = 4
uint8 POWER_SUPPLY_TECHNOLOGY_NICD = 5
uint8 POWER_SUPPLY_TECHNOLOGY_LIMN = 6

std_msgs/Header  header
float32 voltage          # Voltage in Volts (Mandatory)
float32 temperature      # Temperature in Degrees Celsius (If unmeasured NaN)
float32 current          # Negative when discharging (A)  (If unmeasured NaN)
float32 charge           # Current charge in Ah  (If unmeasured NaN)
float32 capacity         # Capacity in Ah (last full capacity)  (If unmeasured NaN)
float32 design_capacity  # Capacity in Ah (design capacity)  (If unmeasured NaN)
float32 percentage       # Charge percentage on 0 to 1 range  (If unmeasured NaN)
uint8   power_supply_status     # The charging status as reported. Values defined above
uint8   power_supply_health     # The battery health metric. Values defined above
uint8   power_supply_technology # The battery chemistry. Values defined above
bool    present          # True if the battery is present

float32[] cell_voltage   # An array of individual cell voltages for each cell in the pack
                         # If individual voltages unknown but number of cells known set each to NaN
float32[] cell_temperature # An array of individual cell temperatures for each cell in the pack
                           # If individual temperatures unknown but number of cells known set each to NaN
string location          # The location into which the battery is inserted. (slot number or plug)
string serial_number     # The best approximation of the battery serial number
```

### CameraInfo `msg` {/* #common-interfaces-sensor-msgs-msg-camerainfo-msg */}

`common_interfaces/sensor_msgs/msg/CameraInfo.msg`

```rosidl
# This message defines meta information for a camera. It should be in a
# camera namespace on topic "camera_info" and accompanied by up to five
# image topics named:
#
#   image_raw - raw data from the camera driver, possibly Bayer encoded
#   image            - monochrome, distorted
#   image_color      - color, distorted
#   image_rect       - monochrome, rectified
#   image_rect_color - color, rectified
#
# The image_pipeline contains packages (image_proc, stereo_image_proc)
# for producing the four processed image topics from image_raw and
# camera_info. The meaning of the camera parameters are described in
# detail at http://www.ros.org/wiki/image_pipeline/CameraInfo.
#
# The image_geometry package provides a user-friendly interface to
# common operations using this meta information. If you want to, e.g.,
# project a 3d point into image coordinates, we strongly recommend
# using image_geometry.
#
# If the camera is uncalibrated, the matrices D, K, R, P should be left
# zeroed out. In particular, clients may assume that K[0] == 0.0
# indicates an uncalibrated camera.

#######################################################################
#                     Image acquisition info                          #
#######################################################################

# Time of image acquisition, camera coordinate frame ID
std_msgs/Header header # Header timestamp should be acquisition time of image
                             # Header frame_id should be optical frame of camera
                             # origin of frame should be optical center of camera
                             # +x should point to the right in the image
                             # +y should point down in the image
                             # +z should point into the plane of the image


#######################################################################
#                      Calibration Parameters                         #
#######################################################################
# These are fixed during camera calibration. Their values will be the #
# same in all messages until the camera is recalibrated. Note that    #
# self-calibrating systems may "recalibrate" frequently.              #
#                                                                     #
# The internal parameters can be used to warp a raw (distorted) image #
# to:                                                                 #
#   1. An undistorted image (requires D and K)                        #
#   2. A rectified image (requires D, K, R)                           #
# The projection matrix P projects 3D points into the rectified image.#
#######################################################################

# The image dimensions with which the camera was calibrated.
# Normally this will be the full camera resolution in pixels.
uint32 height
uint32 width

# The distortion model used. Supported models are listed in
# sensor_msgs/distortion_models.hpp. For most cameras, "plumb_bob" - a
# simple model of radial and tangential distortion - is sufficent.
string distortion_model

# The distortion parameters, size depending on the distortion model.
# For "plumb_bob", the 5 parameters are: (k1, k2, t1, t2, k3).
float64[] d

# Intrinsic camera matrix for the raw (distorted) images.
#     [fx  0 cx]
# K = [ 0 fy cy]
#     [ 0  0  1]
# Projects 3D points in the camera coordinate frame to 2D pixel
# coordinates using the focal lengths (fx, fy) and principal point
# (cx, cy).
float64[9]  k # 3x3 row-major matrix

# Rectification matrix (stereo cameras only)
# A rotation matrix aligning the camera coordinate system to the ideal
# stereo image plane so that epipolar lines in both stereo images are
# parallel.
float64[9]  r # 3x3 row-major matrix

# Projection/camera matrix
#     [fx'  0  cx' Tx]
# P = [ 0  fy' cy' Ty]
#     [ 0   0   1   0]
# By convention, this matrix specifies the intrinsic (camera) matrix
#  of the processed (rectified) image. That is, the left 3x3 portion
#  is the normal camera intrinsic matrix for the rectified image.
# It projects 3D points in the camera coordinate frame to 2D pixel
#  coordinates using the focal lengths (fx', fy') and principal point
#  (cx', cy') - these may differ from the values in K.
# For monocular cameras, Tx = Ty = 0. Normally, monocular cameras will
#  also have R = the identity and P[1:3,1:3] = K.
# For a stereo pair, the fourth column [Tx Ty 0]' is related to the
#  position of the optical center of the second camera in the first
#  camera's frame. We assume Tz = 0 so both cameras are in the same
#  stereo image plane. The first camera always has Tx = Ty = 0. For
#  the right (second) camera of a horizontal stereo pair, Ty = 0 and
#  Tx = -fx' * B, where B is the baseline between the cameras.
# Given a 3D point [X Y Z]', the projection (x, y) of the point onto
#  the rectified image is given by:
#  [u v w]' = P * [X Y Z 1]'
#         x = u / w
#         y = v / w
#  This holds for both images of a stereo pair.
float64[12] p # 3x4 row-major matrix


#######################################################################
#                      Operational Parameters                         #
#######################################################################
# These define the image region actually captured by the camera       #
# driver. Although they affect the geometry of the output image, they #
# may be changed freely without recalibrating the camera.             #
#######################################################################

# Binning refers here to any camera setting which combines rectangular
#  neighborhoods of pixels into larger "super-pixels." It reduces the
#  resolution of the output image to
#  (width / binning_x) x (height / binning_y).
# The default values binning_x = binning_y = 0 is considered the same
#  as binning_x = binning_y = 1 (no subsampling).
uint32 binning_x
uint32 binning_y

# Region of interest (subwindow of full camera resolution), given in
#  full resolution (unbinned) image coordinates. A particular ROI
#  always denotes the same window of pixels on the camera sensor,
#  regardless of binning settings.
# The default setting of roi (all values 0) is considered the same as
#  full resolution (roi.width = width, roi.height = height).
RegionOfInterest roi
```

### ChannelFloat32 `msg` {/* #common-interfaces-sensor-msgs-msg-channelfloat32-msg */}

`common_interfaces/sensor_msgs/msg/ChannelFloat32.msg`

```rosidl
# This message is used by the PointCloud message to hold optional data
# associated with each point in the cloud. The length of the values
# array should be the same as the length of the points array in the
# PointCloud, and each value should be associated with the corresponding
# point.
#
# Channel names in existing practice include:
#   "u", "v" - row and column (respectively) in the left stereo image.
#              This is opposite to usual conventions but remains for
#              historical reasons. The newer PointCloud2 message has no
#              such problem.
#   "rgb" - For point clouds produced by color stereo cameras. uint8
#           (R,G,B) values packed into the least significant 24 bits,
#           in order.
#   "intensity" - laser or pixel intensity.
#   "distance"

# The channel name should give semantics of the channel (e.g.
# "intensity" instead of "value").
string name

# The values array should be 1-1 with the elements of the associated
# PointCloud.
float32[] values
```

### CompressedImage `msg` {/* #common-interfaces-sensor-msgs-msg-compressedimage-msg */}

`common_interfaces/sensor_msgs/msg/CompressedImage.msg`

```rosidl
# This message contains a compressed image.

std_msgs/Header header # Header timestamp should be acquisition time of image
                             # Header frame_id should be optical frame of camera
                             # origin of frame should be optical center of cameara
                             # +x should point to the right in the image
                             # +y should point down in the image
                             # +z should point into to plane of the image

string format                # Specifies the format of the data
                             #   Acceptable values:
                             #     jpeg, png, tiff

uint8[] data                 # Compressed image buffer
```

### FluidPressure `msg` {/* #common-interfaces-sensor-msgs-msg-fluidpressure-msg */}

`common_interfaces/sensor_msgs/msg/FluidPressure.msg`

```rosidl
# Single pressure reading.  This message is appropriate for measuring the
# pressure inside of a fluid (air, water, etc).  This also includes
# atmospheric or barometric pressure.
#
# This message is not appropriate for force/pressure contact sensors.

std_msgs/Header header # timestamp of the measurement
                             # frame_id is the location of the pressure sensor

float64 fluid_pressure       # Absolute pressure reading in Pascals.

float64 variance             # 0 is interpreted as variance unknown
```

### Illuminance `msg` {/* #common-interfaces-sensor-msgs-msg-illuminance-msg */}

`common_interfaces/sensor_msgs/msg/Illuminance.msg`

```rosidl
# Single photometric illuminance measurement.  Light should be assumed to be
# measured along the sensor's x-axis (the area of detection is the y-z plane).
# The illuminance should have a 0 or positive value and be received with
# the sensor's +X axis pointing toward the light source.
#
# Photometric illuminance is the measure of the human eye's sensitivity of the
# intensity of light encountering or passing through a surface.
#
# All other Photometric and Radiometric measurements should not use this message.
# This message cannot represent:
#  - Luminous intensity (candela/light source output)
#  - Luminance (nits/light output per area)
#  - Irradiance (watt/area), etc.

std_msgs/Header header # timestamp is the time the illuminance was measured
                             # frame_id is the location and direction of the reading

float64 illuminance          # Measurement of the Photometric Illuminance in Lux.

float64 variance             # 0 is interpreted as variance unknown
```

### Image `msg` {/* #common-interfaces-sensor-msgs-msg-image-msg */}

`common_interfaces/sensor_msgs/msg/Image.msg`

```rosidl
# This message contains an uncompressed image
# (0, 0) is at top-left corner of image

std_msgs/Header header # Header timestamp should be acquisition time of image
                             # Header frame_id should be optical frame of camera
                             # origin of frame should be optical center of cameara
                             # +x should point to the right in the image
                             # +y should point down in the image
                             # +z should point into to plane of the image
                             # If the frame_id here and the frame_id of the CameraInfo
                             # message associated with the image conflict
                             # the behavior is undefined

uint32 height                # image height, that is, number of rows
uint32 width                 # image width, that is, number of columns

# The legal values for encoding are in file src/image_encodings.cpp
# If you want to standardize a new string format, join
# ros-users@lists.ros.org and send an email proposing a new encoding.

string encoding       # Encoding of pixels -- channel meaning, ordering, size
                      # taken from the list of strings in include/sensor_msgs/image_encodings.hpp

uint8 is_bigendian    # is this data bigendian?
uint32 step           # Full row length in bytes
uint8[] data          # actual matrix data, size is (step * rows)
```

### Imu `msg` {/* #common-interfaces-sensor-msgs-msg-imu-msg */}

`common_interfaces/sensor_msgs/msg/Imu.msg`

```rosidl
# This is a message to hold data from an IMU (Inertial Measurement Unit)
#
# Accelerations should be in m/s^2 (not in g's), and rotational velocity should be in rad/sec
#
# If the covariance of the measurement is known, it should be filled in (if all you know is the
# variance of each measurement, e.g. from the datasheet, just put those along the diagonal)
# A covariance matrix of all zeros will be interpreted as "covariance unknown", and to use the
# data a covariance will have to be assumed or gotten from some other source
#
# If you have no estimate for one of the data elements (e.g. your IMU doesn't produce an
# orientation estimate), please set element 0 of the associated covariance matrix to -1
# If you are interpreting this message, please check for a value of -1 in the first element of each
# covariance matrix, and disregard the associated estimate.

std_msgs/Header header

geometry_msgs/Quaternion orientation
float64[9] orientation_covariance # Row major about x, y, z axes

geometry_msgs/Vector3 angular_velocity
float64[9] angular_velocity_covariance # Row major about x, y, z axes

geometry_msgs/Vector3 linear_acceleration
float64[9] linear_acceleration_covariance # Row major x, y z
```

### JointState `msg` {/* #common-interfaces-sensor-msgs-msg-jointstate-msg */}

`common_interfaces/sensor_msgs/msg/JointState.msg`

```rosidl
# This is a message that holds data to describe the state of a set of torque controlled joints.
#
# The state of each joint (revolute or prismatic) is defined by:
#  * the position of the joint (rad or m),
#  * the velocity of the joint (rad/s or m/s) and
#  * the effort that is applied in the joint (Nm or N).
#
# Each joint is uniquely identified by its name
# The header specifies the time at which the joint states were recorded. All the joint states
# in one message have to be recorded at the same time.
#
# This message consists of a multiple arrays, one for each part of the joint state.
# The goal is to make each of the fields optional. When e.g. your joints have no
# effort associated with them, you can leave the effort array empty.
#
# All arrays in this message should have the same size, or be empty.
# This is the only way to uniquely associate the joint name with the correct
# states.

std_msgs/Header header

string[] name
float64[] position
float64[] velocity
float64[] effort
```

### Joy `msg` {/* #common-interfaces-sensor-msgs-msg-joy-msg */}

`common_interfaces/sensor_msgs/msg/Joy.msg`

```rosidl
# Reports the state of a joystick's axes and buttons.

# The timestamp is the time at which data is received from the joystick.
std_msgs/Header header

# The axes measurements from a joystick.
float32[] axes

# The buttons measurements from a joystick.
int32[] buttons
```

### JoyFeedback `msg` {/* #common-interfaces-sensor-msgs-msg-joyfeedback-msg */}

`common_interfaces/sensor_msgs/msg/JoyFeedback.msg`

```rosidl
# Declare of the type of feedback
uint8 TYPE_LED    = 0
uint8 TYPE_RUMBLE = 1
uint8 TYPE_BUZZER = 2

uint8 type

# This will hold an id number for each type of each feedback.
# Example, the first led would be id=0, the second would be id=1
uint8 id

# Intensity of the feedback, from 0.0 to 1.0, inclusive.  If device is
# actually binary, driver should treat 0<=x<0.5 as off, 0.5<=x<=1 as on.
float32 intensity
```

### JoyFeedbackArray `msg` {/* #common-interfaces-sensor-msgs-msg-joyfeedbackarray-msg */}

`common_interfaces/sensor_msgs/msg/JoyFeedbackArray.msg`

```rosidl
# This message publishes values for multiple feedback at once.
JoyFeedback[] array
```

### LaserEcho `msg` {/* #common-interfaces-sensor-msgs-msg-laserecho-msg */}

`common_interfaces/sensor_msgs/msg/LaserEcho.msg`

```rosidl
# This message is a submessage of MultiEchoLaserScan and is not intended
# to be used separately.

float32[] echoes  # Multiple values of ranges or intensities.
                  # Each array represents data from the same angle increment.
```

### LaserScan `msg` {/* #common-interfaces-sensor-msgs-msg-laserscan-msg */}

`common_interfaces/sensor_msgs/msg/LaserScan.msg`

```rosidl
# Single scan from a planar laser range-finder
#
# If you have another ranging device with different behavior (e.g. a sonar
# array), please find or create a different message, since applications
# will make fairly laser-specific assumptions about this data

std_msgs/Header header # timestamp in the header is the acquisition time of
                             # the first ray in the scan.
                             #
                             # in frame frame_id, angles are measured around
                             # the positive Z axis (counterclockwise, if Z is up)
                             # with zero angle being forward along the x axis

float32 angle_min            # start angle of the scan [rad]
float32 angle_max            # end angle of the scan [rad]
float32 angle_increment      # angular distance between measurements [rad]

float32 time_increment       # time between measurements [seconds] - if your scanner
                             # is moving, this will be used in interpolating position
                             # of 3d points
float32 scan_time            # time between scans [seconds]

float32 range_min            # minimum range value [m]
float32 range_max            # maximum range value [m]

float32[] ranges             # range data [m]
                             # (Note: values < range_min or > range_max should be discarded)
float32[] intensities        # intensity data [device-specific units].  If your
                             # device does not provide intensities, please leave
                             # the array empty.
```

### MagneticField `msg` {/* #common-interfaces-sensor-msgs-msg-magneticfield-msg */}

`common_interfaces/sensor_msgs/msg/MagneticField.msg`

```rosidl
# Measurement of the Magnetic Field vector at a specific location.
#
# If the covariance of the measurement is known, it should be filled in.
# If all you know is the variance of each measurement, e.g. from the datasheet,
# just put those along the diagonal.
# A covariance matrix of all zeros will be interpreted as "covariance unknown",
# and to use the data a covariance will have to be assumed or gotten from some
# other source.

std_msgs/Header header               # timestamp is the time the
                                           # field was measured
                                           # frame_id is the location and orientation
                                           # of the field measurement

geometry_msgs/Vector3 magnetic_field # x, y, and z components of the
                                           # field vector in Tesla
                                           # If your sensor does not output 3 axes,
                                           # put NaNs in the components not reported.

float64[9] magnetic_field_covariance       # Row major about x, y, z axes
                                           # 0 is interpreted as variance unknown
```

### MultiDOFJointState `msg` {/* #common-interfaces-sensor-msgs-msg-multidofjointstate-msg */}

`common_interfaces/sensor_msgs/msg/MultiDOFJointState.msg`

```rosidl
# Representation of state for joints with multiple degrees of freedom,
# following the structure of JointState which can only represent a single degree of freedom.
#
# It is assumed that a joint in a system corresponds to a transform that gets applied
# along the kinematic chain. For example, a planar joint (as in URDF) is 3DOF (x, y, yaw)
# and those 3DOF can be expressed as a transformation matrix, and that transformation
# matrix can be converted back to (x, y, yaw)
#
# Each joint is uniquely identified by its name
# The header specifies the time at which the joint states were recorded. All the joint states
# in one message have to be recorded at the same time.
#
# This message consists of a multiple arrays, one for each part of the joint state.
# The goal is to make each of the fields optional. When e.g. your joints have no
# wrench associated with them, you can leave the wrench array empty.
#
# All arrays in this message should have the same size, or be empty.
# This is the only way to uniquely associate the joint name with the correct
# states.

std_msgs/Header header

string[] joint_names
geometry_msgs/Transform[] transforms
geometry_msgs/Twist[] twist
geometry_msgs/Wrench[] wrench
```

### MultiEchoLaserScan `msg` {/* #common-interfaces-sensor-msgs-msg-multiecholaserscan-msg */}

`common_interfaces/sensor_msgs/msg/MultiEchoLaserScan.msg`

```rosidl
# Single scan from a multi-echo planar laser range-finder
#
# If you have another ranging device with different behavior (e.g. a sonar
# array), please find or create a different message, since applications
# will make fairly laser-specific assumptions about this data

std_msgs/Header header # timestamp in the header is the acquisition time of
                             # the first ray in the scan.
                             #
                             # in frame frame_id, angles are measured around
                             # the positive Z axis (counterclockwise, if Z is up)
                             # with zero angle being forward along the x axis

float32 angle_min            # start angle of the scan [rad]
float32 angle_max            # end angle of the scan [rad]
float32 angle_increment      # angular distance between measurements [rad]

float32 time_increment       # time between measurements [seconds] - if your scanner
                             # is moving, this will be used in interpolating position
                             # of 3d points
float32 scan_time            # time between scans [seconds]

float32 range_min            # minimum range value [m]
float32 range_max            # maximum range value [m]

LaserEcho[] ranges           # range data [m]
                             # (Note: NaNs, values < range_min or > range_max should be discarded)
                             # +Inf measurements are out of range
                             # -Inf measurements are too close to determine exact distance.
LaserEcho[] intensities      # intensity data [device-specific units].  If your
                             # device does not provide intensities, please leave
                             # the array empty.
```

### NavSatFix `msg` {/* #common-interfaces-sensor-msgs-msg-navsatfix-msg */}

`common_interfaces/sensor_msgs/msg/NavSatFix.msg`

```rosidl
# Navigation Satellite fix for any Global Navigation Satellite System
#
# Specified using the WGS 84 reference ellipsoid

# header.stamp specifies the ROS time for this measurement (the
#        corresponding satellite time may be reported using the
#        sensor_msgs/TimeReference message).
#
# header.frame_id is the frame of reference reported by the satellite
#        receiver, usually the location of the antenna.  This is a
#        Euclidean frame relative to the vehicle, not a reference
#        ellipsoid.
std_msgs/Header header

# Satellite fix status information.
NavSatStatus status

# Latitude [degrees]. Positive is north of equator; negative is south.
float64 latitude

# Longitude [degrees]. Positive is east of prime meridian; negative is west.
float64 longitude

# Altitude [m]. Positive is above the WGS 84 ellipsoid
# (quiet NaN if no altitude is available).
float64 altitude

# Position covariance [m^2] defined relative to a tangential plane
# through the reported position. The components are East, North, and
# Up (ENU), in row-major order.
#
# Beware: this coordinate system exhibits singularities at the poles.
float64[9] position_covariance

# If the covariance of the fix is known, fill it in completely. If the
# GPS receiver provides the variance of each measurement, put them
# along the diagonal. If only Dilution of Precision is available,
# estimate an approximate covariance from that.

uint8 COVARIANCE_TYPE_UNKNOWN = 0
uint8 COVARIANCE_TYPE_APPROXIMATED = 1
uint8 COVARIANCE_TYPE_DIAGONAL_KNOWN = 2
uint8 COVARIANCE_TYPE_KNOWN = 3

uint8 position_covariance_type
```

### NavSatStatus `msg` {/* #common-interfaces-sensor-msgs-msg-navsatstatus-msg */}

`common_interfaces/sensor_msgs/msg/NavSatStatus.msg`

```rosidl
# Navigation Satellite fix status for any Global Navigation Satellite System.
#
# Whether to output an augmented fix is determined by both the fix
# type and the last time differential corrections were received.  A
# fix is valid when status >= STATUS_FIX.

int8 STATUS_NO_FIX =  -1        # unable to fix position
int8 STATUS_FIX =      0        # unaugmented fix
int8 STATUS_SBAS_FIX = 1        # with satellite-based augmentation
int8 STATUS_GBAS_FIX = 2        # with ground-based augmentation

int8 status

# Bits defining which Global Navigation Satellite System signals were
# used by the receiver.

uint16 SERVICE_GPS =     1
uint16 SERVICE_GLONASS = 2
uint16 SERVICE_COMPASS = 4      # includes BeiDou.
uint16 SERVICE_GALILEO = 8

uint16 service
```

### PointCloud `msg` {/* #common-interfaces-sensor-msgs-msg-pointcloud-msg */}

`common_interfaces/sensor_msgs/msg/PointCloud.msg`

```rosidl
## THIS MESSAGE IS DEPRECATED AS OF FOXY
## Please use sensor_msgs/PointCloud2

# This message holds a collection of 3d points, plus optional additional
# information about each point.

# Time of sensor data acquisition, coordinate frame ID.
std_msgs/Header header

# Array of 3d points. Each Point32 should be interpreted as a 3d point
# in the frame given in the header.
geometry_msgs/Point32[] points

# Each channel should have the same number of elements as points array,
# and the data in each channel should correspond 1:1 with each point.
# Channel names in common practice are listed in ChannelFloat32.msg.
ChannelFloat32[] channels
```

### PointCloud2 `msg` {/* #common-interfaces-sensor-msgs-msg-pointcloud2-msg */}

`common_interfaces/sensor_msgs/msg/PointCloud2.msg`

```rosidl
# This message holds a collection of N-dimensional points, which may
# contain additional information such as normals, intensity, etc. The
# point data is stored as a binary blob, its layout described by the
# contents of the "fields" array.
#
# The point cloud data may be organized 2d (image-like) or 1d (unordered).
# Point clouds organized as 2d images may be produced by camera depth sensors
# such as stereo or time-of-flight.

# Time of sensor data acquisition, and the coordinate frame ID (for 3d points).
std_msgs/Header header

# 2D structure of the point cloud. If the cloud is unordered, height is
# 1 and width is the length of the point cloud.
uint32 height
uint32 width

# Describes the channels and their layout in the binary data blob.
PointField[] fields

bool    is_bigendian # Is this data bigendian?
uint32  point_step   # Length of a point in bytes
uint32  row_step     # Length of a row in bytes
uint8[] data         # Actual point data, size is (row_step*height)

bool is_dense        # True if there are no invalid points
```

### PointField `msg` {/* #common-interfaces-sensor-msgs-msg-pointfield-msg */}

`common_interfaces/sensor_msgs/msg/PointField.msg`

```rosidl
# This message holds the description of one point entry in the
# PointCloud2 message format.
uint8 INT8    = 1
uint8 UINT8   = 2
uint8 INT16   = 3
uint8 UINT16  = 4
uint8 INT32   = 5
uint8 UINT32  = 6
uint8 FLOAT32 = 7
uint8 FLOAT64 = 8

# Common PointField names are x, y, z, intensity, rgb, rgba
string name      # Name of field
uint32 offset    # Offset from start of point struct
uint8  datatype  # Datatype enumeration, see above
uint32 count     # How many elements in the field
```

### Range `msg` {/* #common-interfaces-sensor-msgs-msg-range-msg */}

`common_interfaces/sensor_msgs/msg/Range.msg`

```rosidl
# Single range reading from an active ranger that emits energy and reports
# one range reading that is valid along an arc at the distance measured.
# This message is  not appropriate for laser scanners. See the LaserScan
# message if you are working with a laser scanner.
#
# This message also can represent a fixed-distance (binary) ranger.  This
# sensor will have min_range===max_range===distance of detection.
# These sensors follow REP 117 and will output -Inf if the object is detected
# and +Inf if the object is outside of the detection range.

std_msgs/Header header # timestamp in the header is the time the ranger
                             # returned the distance reading

# Radiation type enums
# If you want a value added to this list, send an email to the ros-users list
uint8 ULTRASOUND=0
uint8 INFRARED=1

uint8 radiation_type    # the type of radiation used by the sensor
                        # (sound, IR, etc) [enum]

float32 field_of_view   # the size of the arc that the distance reading is
                        # valid for [rad]
                        # the object causing the range reading may have
                        # been anywhere within -field_of_view/2 and
                        # field_of_view/2 at the measured range.
                        # 0 angle corresponds to the x-axis of the sensor.

float32 min_range       # minimum range value [m]
float32 max_range       # maximum range value [m]
                        # Fixed distance rangers require min_range==max_range

float32 range           # range data [m]
                        # (Note: values < range_min or > range_max should be discarded)
                        # Fixed distance rangers only output -Inf or +Inf.
                        # -Inf represents a detection within fixed distance.
                        # (Detection too close to the sensor to quantify)
                        # +Inf represents no detection within the fixed distance.
                        # (Object out of range)
```

### RegionOfInterest `msg` {/* #common-interfaces-sensor-msgs-msg-regionofinterest-msg */}

`common_interfaces/sensor_msgs/msg/RegionOfInterest.msg`

```rosidl
# This message is used to specify a region of interest within an image.
#
# When used to specify the ROI setting of the camera when the image was
# taken, the height and width fields should either match the height and
# width fields for the associated image; or height = width = 0
# indicates that the full resolution image was captured.

uint32 x_offset  # Leftmost pixel of the ROI
                 # (0 if the ROI includes the left edge of the image)
uint32 y_offset  # Topmost pixel of the ROI
                 # (0 if the ROI includes the top edge of the image)
uint32 height    # Height of ROI
uint32 width     # Width of ROI

# True if a distinct rectified ROI should be calculated from the "raw"
# ROI in this message. Typically this should be False if the full image
# is captured (ROI not used), and True if a subwindow is captured (ROI
# used).
bool do_rectify
```

### RelativeHumidity `msg` {/* #common-interfaces-sensor-msgs-msg-relativehumidity-msg */}

`common_interfaces/sensor_msgs/msg/RelativeHumidity.msg`

```rosidl
# Single reading from a relative humidity sensor.
# Defines the ratio of partial pressure of water vapor to the saturated vapor
# pressure at a temperature.

std_msgs/Header header # timestamp of the measurement
                             # frame_id is the location of the humidity sensor

float64 relative_humidity    # Expression of the relative humidity
                             # from 0.0 to 1.0.
                             # 0.0 is no partial pressure of water vapor
                             # 1.0 represents partial pressure of saturation

float64 variance             # 0 is interpreted as variance unknown
```

### SetCameraInfo `srv` {/* #common-interfaces-sensor-msgs-srv-setcamerainfo-srv */}

`common_interfaces/sensor_msgs/srv/SetCameraInfo.srv`

```rosidl
# This service requests that a camera stores the given CameraInfo as that
# camera's calibration information.
#
# The width and height in the camera_info field should match what the
# camera is currently outputting on its camera_info topic, and the camera
# will assume that the region of the imager that is being referred to is
# the region that the camera is currently capturing.

sensor_msgs/CameraInfo camera_info # The camera_info to store
---
bool success                             # True if the call succeeded
string status_message                    # Used to give details about success
```

### Temperature `msg` {/* #common-interfaces-sensor-msgs-msg-temperature-msg */}

`common_interfaces/sensor_msgs/msg/Temperature.msg`

```rosidl
# Single temperature reading.

std_msgs/Header header # timestamp is the time the temperature was measured
                             # frame_id is the location of the temperature reading

float64 temperature          # Measurement of the Temperature in Degrees Celsius.

float64 variance             # 0 is interpreted as variance unknown.
```

### TimeReference `msg` {/* #common-interfaces-sensor-msgs-msg-timereference-msg */}

`common_interfaces/sensor_msgs/msg/TimeReference.msg`

```rosidl
# Measurement from an external time source not actively synchronized with the system clock.

std_msgs/Header header      # stamp is system time for which measurement was valid
                                  # frame_id is not used

builtin_interfaces/Time time_ref  # corresponding time from this external source
string source                     # (optional) name of time source
```

## sentinel

### CheckCall `srv` {/* #sentinel-srv-checkcall-srv */}

`sentinel/srv/CheckCall.srv`

```rosidl
sentinel/CheckCallInput input
---
sentinel/CheckCallDecision decision
```

### CheckCallDecision `msg` {/* #sentinel-msg-checkcalldecision-msg */}

`sentinel/msg/CheckCallDecision.msg`

```rosidl
# Echo execution_id and the timing constant from CheckCallInput.
string execution_id
uint32 timing
uint32 effect
uint32 UNSPECIFIED=0
uint32 ALLOW=1
uint32 DENY=2
uint32 STOP=3

# BEFORE requires ALLOW or DENY. Only ALLOW can request further events.
# while_check requires after_check and a positive maximum gap between decisions.
bool while_check
bool after_check
uint32 max_silence_ms

# WHILE sends ALLOW or STOP. AFTER acknowledges completion with UNSPECIFIED.
# Optional check_id correlates one decision with Sentinel's audit records.
string check_id
string[] rule_ids
string[] messages
```

### CheckCallInput `msg` {/* #sentinel-msg-checkcallinput-msg */}

`sentinel/msg/CheckCallInput.msg`

```rosidl
# Each invocation gets a fresh ID. AFTER may reuse it on a new stream.
string execution_id
uint32 timing
uint32 UNSPECIFIED=0
uint32 BEFORE=1
uint32 WHILE=2
uint32 AFTER=3

# The initial stream starts with BEFORE. Executor evaluates arguments and verifies identity.
string plan_id
pilot/CapabilityCall call
bool identity_known
string user_id
string[] roles

# WHILE starts monitoring once, immediately before dispatch. Unix nanoseconds.
int64 started_at_ns

# AFTER carries the local terminal RtdlNodeState before result verification.
uint32 state
pilot/CapabilityCallResult result
# Required on AFTER only. Release an exclusion only for NOT_DISPATCHED or
# TERMINATION_CONFIRMED. A later confirmation repeats AFTER with the same execution_id.
uint32 dispatch_state  # DispatchState constants. UNSPECIFIED outside AFTER.
```

### DispatchState `msg` {/* #sentinel-msg-dispatchstate-msg */}

`sentinel/msg/DispatchState.msg`

```rosidl
# A local RTDL failure can leave a provider running.
uint32 UNSPECIFIED=0
uint32 NOT_DISPATCHED=1
uint32 TERMINATION_UNCONFIRMED=2
uint32 TERMINATION_CONFIRMED=3
```

### ListRules `srv` {/* #sentinel-srv-listrules-srv */}

`sentinel/srv/ListRules.srv`

```rosidl
string session_token
---
string rules_json
```

### ReplaceRules `srv` {/* #sentinel-srv-replacerules-srv */}

`sentinel/srv/ReplaceRules.srv`

```rosidl
string session_token
string rules_json
---
string rules_json
```

## shape_msgs

### Mesh `msg` {/* #common-interfaces-shape-msgs-msg-mesh-msg */}

`common_interfaces/shape_msgs/msg/Mesh.msg`

```rosidl
# Definition of a mesh.

# List of triangles; the index values refer to positions in vertices[].
MeshTriangle[] triangles

# The actual vertices that make up the mesh.
geometry_msgs/Point[] vertices
```

### MeshTriangle `msg` {/* #common-interfaces-shape-msgs-msg-meshtriangle-msg */}

`common_interfaces/shape_msgs/msg/MeshTriangle.msg`

```rosidl
# Definition of a triangle's vertices.

uint32[3] vertex_indices
```

### Plane `msg` {/* #common-interfaces-shape-msgs-msg-plane-msg */}

`common_interfaces/shape_msgs/msg/Plane.msg`

```rosidl
# Representation of a plane, using the plane equation ax + by + cz + d = 0.
#
# a := coef[0]
# b := coef[1]
# c := coef[2]
# d := coef[3]
float64[4] coef
```

### SolidPrimitive `msg` {/* #common-interfaces-shape-msgs-msg-solidprimitive-msg */}

`common_interfaces/shape_msgs/msg/SolidPrimitive.msg`

```rosidl
# Defines box, sphere, cylinder, cone and prism.
# All shapes are defined to have their bounding boxes centered around 0,0,0.

uint8 BOX=1
uint8 SPHERE=2
uint8 CYLINDER=3
uint8 CONE=4
uint8 PRISM=5

# The type of the shape
uint8 type

# The dimensions of the shape
float64[<=3] dimensions  # At no point will dimensions have a length > 3.

# The meaning of the shape dimensions: each constant defines the index in the 'dimensions' array.

# For type BOX, the X, Y, and Z dimensions are the length of the corresponding sides of the box.
uint8 BOX_X=0
uint8 BOX_Y=1
uint8 BOX_Z=2

# For the SPHERE type, only one component is used, and it gives the radius of the sphere.
uint8 SPHERE_RADIUS=0

# For the CYLINDER and CONE types, the center line is oriented along the Z axis.
# Therefore the CYLINDER_HEIGHT (CONE_HEIGHT) component of dimensions gives the
# height of the cylinder (cone).
# The CYLINDER_RADIUS (CONE_RADIUS) component of dimensions gives the radius of
# the base of the cylinder (cone).
# Cone and cylinder primitives are defined to be circular. The tip of the cone
# is pointing up, along +Z axis.

uint8 CYLINDER_HEIGHT=0
uint8 CYLINDER_RADIUS=1

uint8 CONE_HEIGHT=0
uint8 CONE_RADIUS=1

# For the type PRISM, the center line is oriented along Z axis.
# The PRISM_HEIGHT component of dimensions gives the
# height of the prism.
# The polygon defines the Z axis centered base of the prism.
# The prism is constructed by extruding the base in +Z and -Z
# directions by half of the PRISM_HEIGHT
# Only x and y fields of the points are used in the polygon.
# Points of the polygon are ordered counter-clockwise.

uint8 PRISM_HEIGHT=0
geometry_msgs/Polygon polygon
```

## soma

### ActuatorState `msg` {/* #soma-msg-actuatorstate-msg */}

`soma/msg/ActuatorState.msg`

```rosidl
string component_id
string joint_name

Scalar position
Scalar velocity
Scalar effort
Scalar current
Scalar voltage
Scalar motor_temp
Scalar driver_temp

bool torque_enabled
bool brake_engaged
bool communication_ok

uint32 vendor_mode
uint32 vendor_error_code
uint32 status_flags
```

### ComponentStatus `msg` {/* #soma-msg-componentstatus-msg */}

`soma/msg/ComponentStatus.msg`

```rosidl
uint8 HEALTH_OK=0
uint8 HEALTH_WARN=1
uint8 HEALTH_ERROR=2
uint8 HEALTH_STALE=3
uint8 HEALTH_UNKNOWN=4

uint8 KIND_UNKNOWN=0
uint8 KIND_BODY=1
uint8 KIND_ARM=2
uint8 KIND_LEG=3
uint8 KIND_JOINT=4
uint8 KIND_WHEEL=5
uint8 KIND_GRIPPER=6
uint8 KIND_BATTERY=7
uint8 KIND_COMPUTER=8
uint8 KIND_SENSOR=9
uint8 KIND_CONTROLLER=10
uint8 KIND_END_EFFECTOR=11

uint8 OP_UNKNOWN=0
uint8 OP_OFFLINE=1
uint8 OP_POWERED_OFF=2
uint8 OP_IDLE=3
uint8 OP_ACTIVE=4
uint8 OP_DEGRADED=5
uint8 OP_PROTECTIVE_STOP=6
uint8 OP_ESTOP=7
uint8 OP_FAULT=8

string id
string parent_id
uint8 kind
string name
string frame_id
string model
string serial
uint8 health
uint8 operational_state
bool present
bool online
string detail
```

### FaultState `msg` {/* #soma-msg-faultstate-msg */}

`soma/msg/FaultState.msg`

```rosidl
uint8 INFO=0
uint8 WARN=1
uint8 ERROR=2
uint8 CRITICAL=3

string component_id
string fault_id
uint8 severity
bool active
bool clearable
int64 onset_ts_ns

uint32 vendor_code
string vendor_code_text
string message
string[] attributes
string vendor_raw_json
```

### GetDescription `srv` {/* #soma-srv-getdescription-srv */}

`soma/srv/GetDescription.srv`

```rosidl
# Get the robot's URDF + high-level metadata. Consumers parse the
# URDF with their preferred lib (urdf_parser_py / KDL / Pinocchio).
# soma loads the URDF once at startup and serves the same string;
# don't hammer this — it doesn't change at runtime.
---
string urdf_xml          # full URDF contents (utf-8)
string model_name        # deployment-defined robot model identifier
float64 mass_kg          # sum of all link masses; -1 if unknown
string base_frame        # deployment-defined kinematic root frame
```

### GetFootprint `srv` {/* #soma-srv-getfootprint-srv */}

`soma/srv/GetFootprint.srv`

```rosidl
# Get the robot's 2D footprint polygon in the base frame. Used by
# nav2_wrapper for costmap inflation, by simple_nav for the inscribed
# radius, by collision-monitor services for anti-bump checks. Closed
# polygon — first point is NOT repeated as last; consumers close it
# themselves.
#
# The deployment declares the collision polygon in `soma.yaml`. Soma
# validates it at startup and derives the inscribed/circumscribed radii
# from the same points, so every consumer observes one authoritative
# navigation envelope.
---
geometry_msgs/Point[] points    # boundary-ordered vertices in `base_frame`, z=0
string base_frame               # kinematic frame in which `points` are expressed
float64 inscribed_radius_m      # largest disc fitting inside the polygon
float64 circumscribed_radius_m  # smallest disc enclosing the polygon
```

### GetHealth `srv` {/* #soma-srv-gethealth-srv */}

`soma/srv/GetHealth.srv`

```rosidl
---
SomaHealthSnapshot snapshot
```

### GetUrdf `srv` {/* #soma-srv-geturdf-srv */}

`soma/srv/GetUrdf.srv`

```rosidl
# Return the URDF text referenced by one loaded robot's Soma YAML.
string robot_id  # empty = default robot
bool include_assets
---
string robot_id
string urdf_xml
UrdfAsset[] assets
```

### GetYaml `srv` {/* #soma-srv-getyaml-srv */}

`soma/srv/GetYaml.srv`

```rosidl
# Return the raw Soma YAML text for one loaded robot.
string robot_id  # empty = default robot
---
string robot_id
string yaml_text
```

### Metric `msg` {/* #soma-msg-metric-msg */}

`soma/msg/Metric.msg`

```rosidl
string component_id
string name
Scalar value
string source_key
```

### PowerSourceState `msg` {/* #soma-msg-powersourcestate-msg */}

`soma/msg/PowerSourceState.msg`

```rosidl
string component_id

Scalar soc_percent
Scalar soh_percent
Scalar voltage
Scalar current
Scalar temperature
Scalar remaining_s

uint32 cycle_count
Scalar[] cell_voltages
uint32 vendor_status_code
```

### SafetyEndpointState `msg` {/* #soma-msg-safetyendpointstate-msg */}

`soma/msg/SafetyEndpointState.msg`

```rosidl
uint8 TYPE_UNKNOWN=0
uint8 TYPE_HARDWARE=1
uint8 TYPE_SOFTWARE=2
uint8 TYPE_REMOTE=3
uint8 TYPE_PAYLOAD=4

uint8 RELEASED=0
uint8 ACTIVE=1

string name
uint8 type
uint8 state
string detail
```

### SafetyState `msg` {/* #soma-msg-safetystate-msg */}

`soma/msg/SafetyState.msg`

```rosidl
uint8 UNKNOWN=0
uint8 NORMAL=1
uint8 REDUCED=2
uint8 PROTECTIVE_STOP=3
uint8 ESTOP=4
uint8 FAULT=5

bool motion_allowed
bool motor_power_allowed
uint8 aggregate_state
string detail
```

### Scalar `msg` {/* #soma-msg-scalar-msg */}

`soma/msg/Scalar.msg`

```rosidl
uint8 VALID=0
uint8 STALE=1
uint8 UNAVAILABLE=2
uint8 INVALID=3

float64 value
string unit
uint8 quality
```

### SomaHealthSnapshot `msg` {/* #soma-msg-somahealthsnapshot-msg */}

`soma/msg/SomaHealthSnapshot.msg`

```rosidl
uint32 schema_version
string body_id
uint64 seq
int64 source_ts_ns
int64 soma_ts_ns
uint32 ttl_ms

ComponentStatus[] components
ActuatorState[] actuators
PowerSourceState[] power_sources
SafetyState safety
SafetyEndpointState[] safety_endpoints
FaultState[] faults
Metric[] metrics
```

### StreamHealth `srv` {/* #soma-srv-streamhealth-srv */}

`soma/srv/StreamHealth.srv`

```rosidl
---
SomaHealthSnapshot snapshot
```

### UrdfAsset `msg` {/* #soma-msg-urdfasset-msg */}

`soma/msg/UrdfAsset.msg`

```rosidl
# SPDX-License-Identifier: MulanPSL-2.0

# One file referenced by a relative URI in the returned URDF.
string path
uint8[] data
```

## speech

### DetectWakeWord `srv` {/* #speech-srv-detectwakeword-srv */}

`speech/srv/DetectWakeWord.srv`

```rosidl
# Stream microphone PCM to the speech service until a configured wake phrase is detected.
audio/msg/AudioChunk chunk
---
bool detected
string keyword
float32 confidence
string error
```

### DialogEvent `msg` {/* #speech-msg-dialogevent-msg */}

`speech/msg/DialogEvent.msg`

```rosidl
# Event emitted by the speech dialog service during a voice interaction session.
# Streamed back to the caller (e.g. Liaison) over the dialog RPC stream.

uint64 timestamp_ns       # nanoseconds since epoch
string session_id

uint8 VAD_EVENT       = 0
uint8 PARTIAL_TRANSCRIPT = 1
uint8 FINAL_TRANSCRIPT   = 2
uint8 BOT_RESPONSE_TEXT  = 3
uint8 BOT_AUDIO_CHUNK    = 4
uint8 STATE_CHANGE       = 5
uint8 ERROR              = 6
uint8 event_type

# VAD event data
speech/msg/VadEvent vad_event

# Transcript data (for PARTIAL_TRANSCRIPT and FINAL_TRANSCRIPT)
string text
float32 confidence
string language           # detected or specified language

# Bot response text (for BOT_RESPONSE_TEXT)
string response_text

# Audio data (for BOT_AUDIO_CHUNK)
audio/msg/AudioChunk audio_chunk

# State change (for STATE_CHANGE)
speech/msg/DialogState dialog_state

# Error info (for ERROR)
string error
```

### DialogRequest `msg` {/* #speech-msg-dialogrequest-msg */}

`speech/msg/DialogRequest.msg`

```rosidl
# Dialog request sent by client to start a voice dialog session.
string language           # BCP-47, e.g. "zh-CN", "" = auto-detect
string voice_id           # preferred voice, "" = default
bool   enable_vad         # enable voice activity detection
float32 vad_silence_threshold_s  # seconds of silence before ending speech (default 0.8)
float32 vad_energy_threshold     # energy threshold for VAD (0.0 = auto)
audio/msg/AudioConfig audio_config  # desired audio format
```

### DialogState `msg` {/* #speech-msg-dialogstate-msg */}

`speech/msg/DialogState.msg`

```rosidl
# State of a voice dialog session.
# Used to track the lifecycle of a voice interaction.

string session_id
uint8 IDLE       = 0
uint8 LISTENING  = 1    # mic is active, waiting for speech
uint8 PROCESSING = 2    # ASR/NLP processing in progress
uint8 SPEAKING   = 3    # TTS is playing audio to speaker
uint8 ERROR      = 4
uint8 state
string language           # current BCP-47 language code
string error              # non-empty if state == ERROR
```

### GetDialogStatus `srv` {/* #speech-srv-getdialogstatus-srv */}

`speech/srv/GetDialogStatus.srv`

```rosidl
# Query current dialog session status.
string session_id
---
speech/msg/DialogState state
string error
```

### ListSpeakers `srv` {/* #speech-srv-listspeakers-srv */}

`speech/srv/ListSpeakers.srv`

```rosidl
# robonix/service/speech/list_speakers — enumerate every audio/speaker
# primitive registered in atlas, so a caller can choose a `target` for
# speak. `namespace_prefix` optionally filters by provider namespace.
# `speakers_json` is a JSON array of {provider_id, namespace, description}.
string namespace_prefix
---
string speakers_json
```

### SendAudio `srv` {/* #speech-srv-sendaudio-srv */}

`speech/srv/SendAudio.srv`

```rosidl
# Inject audio into an active dialog session (for non-streaming input).
string session_id
uint8[] audio_data
string encoding
uint32 sample_rate_hz
---
bool accepted
string error
```

### SendText `srv` {/* #speech-srv-sendtext-srv */}

`speech/srv/SendText.srv`

```rosidl
# Send a text-based message into the dialog (bypass ASR).
string session_id
string text
string language
---
bool accepted
string error
```

### SetLanguage `srv` {/* #speech-srv-setlanguage-srv */}

`speech/srv/SetLanguage.srv`

```rosidl
# Change language mid-session.
string session_id
string language           # BCP-47 code
---
bool success
string error
```

### Speak `srv` {/* #speech-srv-speak-srv */}

`speech/srv/Speak.srv`

```rosidl
# robonix/service/speech/speak — synthesize `text` to speech and play it
# out loud on the audio/speaker primitive identified by `target`
# (its provider_id, from list_speakers). Empty target = first available
# speaker. Lets an agent make the robot announce things aloud.
string target
string text
---
bool ok
string detail
```

### StartDialog `srv` {/* #speech-srv-startdialog-srv */}

`speech/srv/StartDialog.srv`

```rosidl
# Start a voice dialog session.
# Returns initial dialog state; events are streamed via the Dialog contract.
string language
bool   enable_vad
audio/msg/AudioConfig audio_config
---
speech/msg/DialogEvent event
```

### StopDialog `srv` {/* #speech-srv-stopdialog-srv */}

`speech/srv/StopDialog.srv`

```rosidl
# Stop an active voice dialog session.
string session_id
---
bool success
string error
```

### VadEvent `msg` {/* #speech-msg-vadevent-msg */}

`speech/msg/VadEvent.msg`

```rosidl
# Voice Activity Detection event.
# Emitted by the dialog manager or ASR service to signal speech state changes.

uint64 timestamp_ns       # nanoseconds since epoch
uint8 SPEECH_BEGIN = 0
uint8 SPEECH_END   = 1
uint8 SILENCE      = 2
uint8 event_type
float32 confidence       # 0.0 – 1.0 confidence of the VAD decision
float32 energy_level     # audio energy level (optional, 0.0 if unavailable)
```

## statistics_msgs

### MetricsMessage `msg` {/* #rcl-interfaces-statistics-msgs-msg-metricsmessage-msg */}

`rcl_interfaces/statistics_msgs/msg/MetricsMessage.msg`

```rosidl
#############################################
# A generic metrics message providing statistics for measurements from different sources. For example,
# measure a system's CPU % for a given window yields the following data points over a window of time:
#
#   - average cpu %
#   - std deviation
#   - min
#   - max
#   - sample count
#
# These are all represented as different 'StatisticDataPoint's.
#############################################

# Name metric measurement source, e.g., node, topic, or process name
string measurement_source_name

# Name of the metric being measured, e.g. cpu_percentage, free_memory_mb, message_age, etc.
string metrics_source

# Unit of measure of the metric, e.g. percent, mb, seconds, etc.
string unit

# Measurement window start time
builtin_interfaces/Time window_start

# Measurement window end time
builtin_interfaces/Time window_stop

# A list of statistics data point, defined in StatisticDataPoint.msg
StatisticDataPoint[] statistics
```

### StatisticDataPoint `msg` {/* #rcl-interfaces-statistics-msgs-msg-statisticdatapoint-msg */}

`rcl_interfaces/statistics_msgs/msg/StatisticDataPoint.msg`

```rosidl
#############################################
# This holds the structure of a single data point of a StatisticDataType.
#
# This message is used in MetricsStatisticsMessage, defined in MetricsStatisticsMessage.msg.
#
# Examples of the value of data point are
# - average size of messages received
# - standard deviation of the period of messages published
# - maximum age of messages published
#
# A value of nan represents no data is available.
# One example is that standard deviation is only available when there are two or more data points but there is only one,
# and in this case the value would be nan.
# +inf and -inf are not allowed.
#
#############################################

# The statistic type of this data point, defined in StatisticDataType.msg
# Default value should be StatisticDataType.STATISTICS_DATA_TYPE_UNINITIALIZED (0).
uint8 data_type

# The value of the data point
float64 data
```

### StatisticDataType `msg` {/* #rcl-interfaces-statistics-msgs-msg-statisticdatatype-msg */}

`rcl_interfaces/statistics_msgs/msg/StatisticDataType.msg`

```rosidl
#############################################
# This file contains the commonly used constants for the statistics data type.
#
# The value 0 is reserved for unitialized statistic message data type.
# Range of values: [0, 255].
# Unallowed values: any value that is not specified in this file.
#
#############################################

# Constant for uninitialized
uint8 STATISTICS_DATA_TYPE_UNINITIALIZED = 0

# Allowed values
uint8 STATISTICS_DATA_TYPE_AVERAGE = 1
uint8 STATISTICS_DATA_TYPE_MINIMUM = 2
uint8 STATISTICS_DATA_TYPE_MAXIMUM = 3
uint8 STATISTICS_DATA_TYPE_STDDEV = 4
uint8 STATISTICS_DATA_TYPE_SAMPLE_COUNT = 5
```

## std_msgs

### Bool `msg` {/* #common-interfaces-std-msgs-msg-bool-msg */}

`common_interfaces/std_msgs/msg/Bool.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

bool data
```

### Byte `msg` {/* #common-interfaces-std-msgs-msg-byte-msg */}

`common_interfaces/std_msgs/msg/Byte.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

byte data
```

### ByteMultiArray `msg` {/* #common-interfaces-std-msgs-msg-bytemultiarray-msg */}

`common_interfaces/std_msgs/msg/ByteMultiArray.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# Please look at the MultiArrayLayout message definition for
# documentation on all multiarrays.

MultiArrayLayout  layout        # specification of data layout
byte[]            data          # array of data
```

### Char `msg` {/* #common-interfaces-std-msgs-msg-char-msg */}

`common_interfaces/std_msgs/msg/Char.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

char data
```

### ColorRGBA `msg` {/* #common-interfaces-std-msgs-msg-colorrgba-msg */}

`common_interfaces/std_msgs/msg/ColorRGBA.msg`

```rosidl
float32 r
float32 g
float32 b
float32 a
```

### Empty `msg` {/* #common-interfaces-std-msgs-msg-empty-msg */}

`common_interfaces/std_msgs/msg/Empty.msg`

```rosidl

```

### Float32 `msg` {/* #common-interfaces-std-msgs-msg-float32-msg */}

`common_interfaces/std_msgs/msg/Float32.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

float32 data
```

### Float32MultiArray `msg` {/* #common-interfaces-std-msgs-msg-float32multiarray-msg */}

`common_interfaces/std_msgs/msg/Float32MultiArray.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# Please look at the MultiArrayLayout message definition for
# documentation on all multiarrays.

MultiArrayLayout  layout        # specification of data layout
float32[]         data          # array of data
```

### Float64 `msg` {/* #common-interfaces-std-msgs-msg-float64-msg */}

`common_interfaces/std_msgs/msg/Float64.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

float64 data
```

### Float64MultiArray `msg` {/* #common-interfaces-std-msgs-msg-float64multiarray-msg */}

`common_interfaces/std_msgs/msg/Float64MultiArray.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# Please look at the MultiArrayLayout message definition for
# documentation on all multiarrays.

MultiArrayLayout  layout        # specification of data layout
float64[]         data          # array of data
```

### Header `msg` {/* #common-interfaces-std-msgs-msg-header-msg */}

`common_interfaces/std_msgs/msg/Header.msg`

```rosidl
# Standard metadata for higher-level stamped data types.
# This is generally used to communicate timestamped data
# in a particular coordinate frame.

# Two-integer timestamp that is expressed as seconds and nanoseconds.
builtin_interfaces/Time stamp

# Transform frame with which this data is associated.
string frame_id
```

### Int16 `msg` {/* #common-interfaces-std-msgs-msg-int16-msg */}

`common_interfaces/std_msgs/msg/Int16.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

int16 data
```

### Int16MultiArray `msg` {/* #common-interfaces-std-msgs-msg-int16multiarray-msg */}

`common_interfaces/std_msgs/msg/Int16MultiArray.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# Please look at the MultiArrayLayout message definition for
# documentation on all multiarrays.

MultiArrayLayout  layout        # specification of data layout
int16[]           data          # array of data
```

### Int32 `msg` {/* #common-interfaces-std-msgs-msg-int32-msg */}

`common_interfaces/std_msgs/msg/Int32.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

int32 data
```

### Int32MultiArray `msg` {/* #common-interfaces-std-msgs-msg-int32multiarray-msg */}

`common_interfaces/std_msgs/msg/Int32MultiArray.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# Please look at the MultiArrayLayout message definition for
# documentation on all multiarrays.

MultiArrayLayout  layout        # specification of data layout
int32[]           data          # array of data
```

### Int64 `msg` {/* #common-interfaces-std-msgs-msg-int64-msg */}

`common_interfaces/std_msgs/msg/Int64.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

int64 data
```

### Int64MultiArray `msg` {/* #common-interfaces-std-msgs-msg-int64multiarray-msg */}

`common_interfaces/std_msgs/msg/Int64MultiArray.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# Please look at the MultiArrayLayout message definition for
# documentation on all multiarrays.

MultiArrayLayout  layout        # specification of data layout
int64[]           data          # array of data
```

### Int8 `msg` {/* #common-interfaces-std-msgs-msg-int8-msg */}

`common_interfaces/std_msgs/msg/Int8.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

int8 data
```

### Int8MultiArray `msg` {/* #common-interfaces-std-msgs-msg-int8multiarray-msg */}

`common_interfaces/std_msgs/msg/Int8MultiArray.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# Please look at the MultiArrayLayout message definition for
# documentation on all multiarrays.

MultiArrayLayout  layout        # specification of data layout
int8[]            data          # array of data
```

### MultiArrayDimension `msg` {/* #common-interfaces-std-msgs-msg-multiarraydimension-msg */}

`common_interfaces/std_msgs/msg/MultiArrayDimension.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

string label   # label of given dimension
uint32 size    # size of given dimension (in type units)
uint32 stride  # stride of given dimension
```

### MultiArrayLayout `msg` {/* #common-interfaces-std-msgs-msg-multiarraylayout-msg */}

`common_interfaces/std_msgs/msg/MultiArrayLayout.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# The multiarray declares a generic multi-dimensional array of a
# particular data type.  Dimensions are ordered from outer most
# to inner most.
#
# Accessors should ALWAYS be written in terms of dimension stride
# and specified outer-most dimension first.
#
# multiarray(i,j,k) = data[data_offset + dim_stride[1]*i + dim_stride[2]*j + k]
#
# A standard, 3-channel 640x480 image with interleaved color channels
# would be specified as:
#
# dim[0].label  = "height"
# dim[0].size   = 480
# dim[0].stride = 3*640*480 = 921600  (note dim[0] stride is just size of image)
# dim[1].label  = "width"
# dim[1].size   = 640
# dim[1].stride = 3*640 = 1920
# dim[2].label  = "channel"
# dim[2].size   = 3
# dim[2].stride = 3
#
# multiarray(i,j,k) refers to the ith row, jth column, and kth channel.

MultiArrayDimension[] dim # Array of dimension properties
uint32 data_offset        # padding bytes at front of data
```

### String `msg` {/* #common-interfaces-std-msgs-msg-string-msg */}

`common_interfaces/std_msgs/msg/String.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

string data
```

### UInt16 `msg` {/* #common-interfaces-std-msgs-msg-uint16-msg */}

`common_interfaces/std_msgs/msg/UInt16.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

uint16 data
```

### UInt16MultiArray `msg` {/* #common-interfaces-std-msgs-msg-uint16multiarray-msg */}

`common_interfaces/std_msgs/msg/UInt16MultiArray.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# Please look at the MultiArrayLayout message definition for
# documentation on all multiarrays.

MultiArrayLayout  layout        # specification of data layout
uint16[]            data        # array of data
```

### UInt32 `msg` {/* #common-interfaces-std-msgs-msg-uint32-msg */}

`common_interfaces/std_msgs/msg/UInt32.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

uint32 data
```

### UInt32MultiArray `msg` {/* #common-interfaces-std-msgs-msg-uint32multiarray-msg */}

`common_interfaces/std_msgs/msg/UInt32MultiArray.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# Please look at the MultiArrayLayout message definition for
# documentation on all multiarrays.

MultiArrayLayout  layout        # specification of data layout
uint32[]          data          # array of data
```

### UInt64 `msg` {/* #common-interfaces-std-msgs-msg-uint64-msg */}

`common_interfaces/std_msgs/msg/UInt64.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

uint64 data
```

### UInt64MultiArray `msg` {/* #common-interfaces-std-msgs-msg-uint64multiarray-msg */}

`common_interfaces/std_msgs/msg/UInt64MultiArray.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# Please look at the MultiArrayLayout message definition for
# documentation on all multiarrays.

MultiArrayLayout  layout        # specification of data layout
uint64[]          data          # array of data
```

### UInt8 `msg` {/* #common-interfaces-std-msgs-msg-uint8-msg */}

`common_interfaces/std_msgs/msg/UInt8.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

uint8 data
```

### UInt8MultiArray `msg` {/* #common-interfaces-std-msgs-msg-uint8multiarray-msg */}

`common_interfaces/std_msgs/msg/UInt8MultiArray.msg`

```rosidl
# This was originally provided as an example message.
# It is deprecated as of Foxy
# It is recommended to create your own semantically meaningful message.
# However if you would like to continue using this please use the equivalent in example_msgs.

# Please look at the MultiArrayLayout message definition for
# documentation on all multiarrays.

MultiArrayLayout  layout        # specification of data layout
uint8[]           data          # array of data
```

## std_srvs

### Empty `srv` {/* #common-interfaces-std-srvs-srv-empty-srv */}

`common_interfaces/std_srvs/srv/Empty.srv`

```rosidl
---
```

### SetBool `srv` {/* #common-interfaces-std-srvs-srv-setbool-srv */}

`common_interfaces/std_srvs/srv/SetBool.srv`

```rosidl
bool data # e.g. for hardware enabling / disabling
---
bool success   # indicate successful run of triggered service
string message # informational, e.g. for error messages
```

### Trigger `srv` {/* #common-interfaces-std-srvs-srv-trigger-srv */}

`common_interfaces/std_srvs/srv/Trigger.srv`

```rosidl
---
bool success   # indicate successful run of triggered service
string message # informational, e.g. for error messages
```

## stereo_msgs

### DisparityImage `msg` {/* #common-interfaces-stereo-msgs-msg-disparityimage-msg */}

`common_interfaces/stereo_msgs/msg/DisparityImage.msg`

```rosidl
# Separate header for compatibility with current TimeSynchronizer.
# Likely to be removed in a later release, use image.header instead.
std_msgs/Header header

# Floating point disparity image. The disparities are pre-adjusted for any
# x-offset between the principal points of the two cameras (in the case
# that they are verged). That is: d = x_l - x_r - (cx_l - cx_r)
sensor_msgs/Image image

# Stereo geometry. For disparity d, the depth from the camera is Z = fT/d.
float32 f # Focal length, pixels
float32 t # Baseline, world units

# Subwindow of (potentially) valid disparity values.
sensor_msgs/RegionOfInterest valid_window

# The range of disparities searched.
# In the disparity image, any disparity less than min_disparity is invalid.
# The disparity search range defines the horopter, or 3D volume that the
# stereo algorithm can "see". Points with Z outside of:
#     Z_min = fT / max_disparity
#     Z_max = fT / min_disparity
# could not be found.
float32 min_disparity
float32 max_disparity

# Smallest allowed disparity increment. The smallest achievable depth range
# resolution is delta_Z = (Z^2/fT)*delta_d.
float32 delta_d
```

## test_msgs

### Builtins `msg` {/* #rcl-interfaces-test-msgs-msg-builtins-msg */}

`rcl_interfaces/test_msgs/msg/Builtins.msg`

```rosidl
builtin_interfaces/Duration duration_value
builtin_interfaces/Time time_value
```

## trajectory_msgs

### JointTrajectory `msg` {/* #common-interfaces-trajectory-msgs-msg-jointtrajectory-msg */}

`common_interfaces/trajectory_msgs/msg/JointTrajectory.msg`

```rosidl
# The header is used to specify the coordinate frame and the reference time for
# the trajectory durations
std_msgs/Header header

# The names of the active joints in each trajectory point. These names are
# ordered and must correspond to the values in each trajectory point.
string[] joint_names

# Array of trajectory points, which describe the positions, velocities,
# accelerations and/or efforts of the joints at each time point.
JointTrajectoryPoint[] points
```

### JointTrajectoryPoint `msg` {/* #common-interfaces-trajectory-msgs-msg-jointtrajectorypoint-msg */}

`common_interfaces/trajectory_msgs/msg/JointTrajectoryPoint.msg`

```rosidl
# Each trajectory point specifies either positions[, velocities[, accelerations]]
# or positions[, effort] for the trajectory to be executed.
# All specified values are in the same order as the joint names in JointTrajectory.msg.

# Single DOF joint positions for each joint relative to their "0" position.
# The units depend on the specific joint type: radians for revolute or
# continuous joints, and meters for prismatic joints.
float64[] positions

# The rate of change in position of each joint. Units are joint type dependent.
# Radians/second for revolute or continuous joints, and meters/second for
# prismatic joints.
float64[] velocities

# Rate of change in velocity of each joint. Units are joint type dependent.
# Radians/second^2 for revolute or continuous joints, and meters/second^2 for
# prismatic joints.
float64[] accelerations

# The torque or the force to be applied at each joint. For revolute/continuous
# joints effort denotes a torque in newton-meters. For prismatic joints, effort
# denotes a force in newtons.
float64[] effort

# Desired time from the trajectory start to arrive at this trajectory point.
builtin_interfaces/Duration time_from_start
```

### MultiDOFJointTrajectory `msg` {/* #common-interfaces-trajectory-msgs-msg-multidofjointtrajectory-msg */}

`common_interfaces/trajectory_msgs/msg/MultiDOFJointTrajectory.msg`

```rosidl
# The header is used to specify the coordinate frame and the reference time for the trajectory durations
std_msgs/Header header

# A representation of a multi-dof joint trajectory (each point is a transformation)
# Each point along the trajectory will include an array of positions/velocities/accelerations
# that has the same length as the array of joint names, and has the same order of joints as
# the joint names array.

string[] joint_names
MultiDOFJointTrajectoryPoint[] points
```

### MultiDOFJointTrajectoryPoint `msg` {/* #common-interfaces-trajectory-msgs-msg-multidofjointtrajectorypoint-msg */}

`common_interfaces/trajectory_msgs/msg/MultiDOFJointTrajectoryPoint.msg`

```rosidl
# Each multi-dof joint can specify a transform (up to 6 DOF).
geometry_msgs/Transform[] transforms

# There can be a velocity specified for the origin of the joint.
geometry_msgs/Twist[] velocities

# There can be an acceleration specified for the origin of the joint.
geometry_msgs/Twist[] accelerations

# Desired time from the trajectory start to arrive at this trajectory point.
builtin_interfaces/Duration time_from_start
```

## tts

### Synthesize `srv` {/* #tts-srv-synthesize-srv */}

`tts/srv/Synthesize.srv`

```rosidl
# TTS one-shot synthesis
# Contract: robonix/service/speech/tts
string text           # text to synthesize
string language       # BCP-47, e.g. "zh-CN", "" = default
string voice          # voice ID, "" = default
float32 speed         # 1.0 = normal; < 1.0 = slower; > 1.0 = faster
---
uint8[] audio_data    # synthesized audio (format specified in encoding)
string encoding       # e.g. "pcm_s16le", "mp3"
uint32 sample_rate_hz
string error          # non-empty on failure
```

### SynthesizeAudioChunk `msg` {/* #tts-msg-synthesizeaudiochunk-msg */}

`tts/msg/SynthesizeAudioChunk.msg`

```rosidl
# Audio chunk streamed back by TTS during streaming synthesis.
audio/msg/AudioChunk chunk
string encoding           # e.g. "pcm_s16le", "mp3"
uint32 sample_rate_hz
bool is_final             # true when this is the last chunk
```

### SynthesizeStream `srv` {/* #tts-srv-synthesizestream-srv */}

`tts/srv/SynthesizeStream.srv`

```rosidl
# TTS streaming synthesis (server stream).
# Client sends text request; server streams back SynthesizeAudioChunk.
# Stream element type is referenced in the contract TOML.
string text
string language
string voice
float32 speed
audio/AudioConfig audio_config
---
tts/SynthesizeAudioChunk chunk
```

## unique_identifier_msgs

### UUID `msg` {/* #unique-identifier-msgs-msg-uuid-msg */}

`unique_identifier_msgs/msg/UUID.msg`

```rosidl
# A universally unique identifier (UUID).
#
#  http://en.wikipedia.org/wiki/Universally_unique_identifier
#  http://tools.ietf.org/html/rfc4122.html

uint8[16] uuid
```

## verifier

### Verify `srv` {/* #verifier-srv-verify-srv */}

`verifier/srv/Verify.srv`

```rosidl
# Verify one completed capability call. The verifier-specific payload is JSON
# so verifier implementations can evolve without changing this common RPC.
string call_id
string args_json
---
bool passed
string detail
```

## visualization_msgs

### GetInteractiveMarkers `srv` {/* #common-interfaces-visualization-msgs-srv-getinteractivemarkers-srv */}

`common_interfaces/visualization_msgs/srv/GetInteractiveMarkers.srv`

```rosidl
---
# Sequence number.
# Set to the sequence number of the latest update message
# at the time the server received the request.
# Clients use this to detect if any updates were missed.
uint64 sequence_number

# All interactive markers provided by the server.
InteractiveMarker[] markers
```

### ImageMarker `msg` {/* #common-interfaces-visualization-msgs-msg-imagemarker-msg */}

`common_interfaces/visualization_msgs/msg/ImageMarker.msg`

```rosidl
int32 CIRCLE=0
int32 LINE_STRIP=1
int32 LINE_LIST=2
int32 POLYGON=3
int32 POINTS=4

int32 ADD=0
int32 REMOVE=1

std_msgs/Header header
# Namespace which is used with the id to form a unique id.
string ns
# Unique id within the namespace.
int32 id
# One of the above types, e.g. CIRCLE, LINE_STRIP, etc.
int32 type
# Either ADD or REMOVE.
int32 action
# Two-dimensional coordinate position, in pixel-coordinates.
geometry_msgs/Point position
# The scale of the object, e.g. the diameter for a CIRCLE.
float32 scale
# The outline color of the marker.
std_msgs/ColorRGBA outline_color
# Whether or not to fill in the shape with color.
uint8 filled
# Fill color; in the range: [0.0-1.0]
std_msgs/ColorRGBA fill_color
# How long the object should last before being automatically deleted.
# 0 indicates forever.
builtin_interfaces/Duration lifetime

# Coordinates in 2D in pixel coords. Used for LINE_STRIP, LINE_LIST, POINTS, etc.
geometry_msgs/Point[] points
# The color for each line, point, etc. in the points field.
std_msgs/ColorRGBA[] outline_colors
```

### InteractiveMarker `msg` {/* #common-interfaces-visualization-msgs-msg-interactivemarker-msg */}

`common_interfaces/visualization_msgs/msg/InteractiveMarker.msg`

```rosidl
# Time/frame info.
# If header.time is set to 0, the marker will be retransformed into
# its frame on each timestep. You will receive the pose feedback
# in the same frame.
# Otherwise, you might receive feedback in a different frame.
# For rviz, this will be the current 'fixed frame' set by the user.
std_msgs/Header header

# Initial pose. Also, defines the pivot point for rotations.
geometry_msgs/Pose pose

# Identifying string. Must be globally unique in
# the topic that this message is sent through.
string name

# Short description (< 40 characters).
string description

# Scale to be used for default controls (default=1).
float32 scale

# All menu and submenu entries associated with this marker.
MenuEntry[] menu_entries

# List of controls displayed for this marker.
InteractiveMarkerControl[] controls
```

### InteractiveMarkerControl `msg` {/* #common-interfaces-visualization-msgs-msg-interactivemarkercontrol-msg */}

`common_interfaces/visualization_msgs/msg/InteractiveMarkerControl.msg`

```rosidl
# Represents a control that is to be displayed together with an interactive marker

# Identifying string for this control.
# You need to assign a unique value to this to receive feedback from the GUI
# on what actions the user performs on this control (e.g. a button click).
string name


# Defines the local coordinate frame (relative to the pose of the parent
# interactive marker) in which is being rotated and translated.
# Default: Identity
geometry_msgs/Quaternion orientation


# Orientation mode: controls how orientation changes.
# INHERIT: Follow orientation of interactive marker
# FIXED: Keep orientation fixed at initial state
# VIEW_FACING: Align y-z plane with screen (x: forward, y:left, z:up).
uint8 INHERIT = 0
uint8 FIXED = 1
uint8 VIEW_FACING = 2

uint8 orientation_mode

# Interaction mode for this control
#
# NONE: This control is only meant for visualization; no context menu.
# MENU: Like NONE, but right-click menu is active.
# BUTTON: Element can be left-clicked.
# MOVE_AXIS: Translate along local x-axis.
# MOVE_PLANE: Translate in local y-z plane.
# ROTATE_AXIS: Rotate around local x-axis.
# MOVE_ROTATE: Combines MOVE_PLANE and ROTATE_AXIS.
uint8 NONE = 0
uint8 MENU = 1
uint8 BUTTON = 2
uint8 MOVE_AXIS = 3
uint8 MOVE_PLANE = 4
uint8 ROTATE_AXIS = 5
uint8 MOVE_ROTATE = 6
# "3D" interaction modes work with the mouse+SHIFT+CTRL or with 3D cursors.
# MOVE_3D: Translate freely in 3D space.
# ROTATE_3D: Rotate freely in 3D space about the origin of parent frame.
# MOVE_ROTATE_3D: Full 6-DOF freedom of translation and rotation about the cursor origin.
uint8 MOVE_3D = 7
uint8 ROTATE_3D = 8
uint8 MOVE_ROTATE_3D = 9

uint8 interaction_mode


# If true, the contained markers will also be visible
# when the gui is not in interactive mode.
bool always_visible


# Markers to be displayed as custom visual representation.
# Leave this empty to use the default control handles.
#
# Note:
# - The markers can be defined in an arbitrary coordinate frame,
#   but will be transformed into the local frame of the interactive marker.
# - If the header of a marker is empty, its pose will be interpreted as
#   relative to the pose of the parent interactive marker.
Marker[] markers


# In VIEW_FACING mode, set this to true if you don't want the markers
# to be aligned with the camera view point. The markers will show up
# as in INHERIT mode.
bool independent_marker_orientation


# Short description (< 40 characters) of what this control does,
# e.g. "Move the robot".
# Default: A generic description based on the interaction mode
string description
```

### InteractiveMarkerFeedback `msg` {/* #common-interfaces-visualization-msgs-msg-interactivemarkerfeedback-msg */}

`common_interfaces/visualization_msgs/msg/InteractiveMarkerFeedback.msg`

```rosidl
# Time/frame info.
std_msgs/Header header

# Identifying string. Must be unique in the topic namespace.
string client_id

# Feedback message sent back from the GUI, e.g.
# when the status of an interactive marker was modified by the user.

# Specifies which interactive marker and control this message refers to
string marker_name
string control_name

# Type of the event
# KEEP_ALIVE: sent while dragging to keep up control of the marker
# MENU_SELECT: a menu entry has been selected
# BUTTON_CLICK: a button control has been clicked
# POSE_UPDATE: the pose has been changed using one of the controls
uint8 KEEP_ALIVE = 0
uint8 POSE_UPDATE = 1
uint8 MENU_SELECT = 2
uint8 BUTTON_CLICK = 3

uint8 MOUSE_DOWN = 4
uint8 MOUSE_UP = 5

uint8 event_type

# Current pose of the marker
# Note: Has to be valid for all feedback types.
geometry_msgs/Pose pose

# Contains the ID of the selected menu entry
# Only valid for MENU_SELECT events.
uint32 menu_entry_id

# If event_type is BUTTON_CLICK, MOUSE_DOWN, or MOUSE_UP, mouse_point
# may contain the 3 dimensional position of the event on the
# control.  If it does, mouse_point_valid will be true.  mouse_point
# will be relative to the frame listed in the header.
geometry_msgs/Point mouse_point
bool mouse_point_valid
```

### InteractiveMarkerInit `msg` {/* #common-interfaces-visualization-msgs-msg-interactivemarkerinit-msg */}

`common_interfaces/visualization_msgs/msg/InteractiveMarkerInit.msg`

```rosidl
# Identifying string. Must be unique in the topic namespace
# that this server works on.
string server_id

# Sequence number.
# The client will use this to detect if it has missed a subsequent
# update.  Every update message will have the same sequence number as
# an init message.  Clients will likely want to unsubscribe from the
# init topic after a successful initialization to avoid receiving
# duplicate data.
uint64 seq_num

# All markers.
InteractiveMarker[] markers
```

### InteractiveMarkerPose `msg` {/* #common-interfaces-visualization-msgs-msg-interactivemarkerpose-msg */}

`common_interfaces/visualization_msgs/msg/InteractiveMarkerPose.msg`

```rosidl

# Time/frame info.
std_msgs/Header header

# Initial pose. Also, defines the pivot point for rotations.
geometry_msgs/Pose pose

# Identifying string. Must be globally unique in
# the topic that this message is sent through.
string name
```

### InteractiveMarkerUpdate `msg` {/* #common-interfaces-visualization-msgs-msg-interactivemarkerupdate-msg */}

`common_interfaces/visualization_msgs/msg/InteractiveMarkerUpdate.msg`

```rosidl

# Identifying string. Must be unique in the topic namespace
# that this server works on.
string server_id

# Sequence number.
# The client will use this to detect if it has missed an update.
uint64 seq_num

# Type holds the purpose of this message.  It must be one of UPDATE or KEEP_ALIVE.
# UPDATE: Incremental update to previous state.
#         The sequence number must be 1 higher than for
#         the previous update.
# KEEP_ALIVE: Indicates the that the server is still living.
#             The sequence number does not increase.
#             No payload data should be filled out (markers, poses, or erases).
uint8 KEEP_ALIVE = 0
uint8 UPDATE = 1

uint8 type

# Note: No guarantees on the order of processing.
#       Contents must be kept consistent by sender.

# Markers to be added or updated
InteractiveMarker[] markers

# Poses of markers that should be moved
InteractiveMarkerPose[] poses

# Names of markers to be erased
string[] erases
```

### Marker `msg` {/* #common-interfaces-visualization-msgs-msg-marker-msg */}

`common_interfaces/visualization_msgs/msg/Marker.msg`

```rosidl
# See:
#  - http://www.ros.org/wiki/rviz/DisplayTypes/Marker
#  - http://www.ros.org/wiki/rviz/Tutorials/Markers%3A%20Basic%20Shapes
#
# for more information on using this message with rviz.

int32 ARROW=0
int32 CUBE=1
int32 SPHERE=2
int32 CYLINDER=3
int32 LINE_STRIP=4
int32 LINE_LIST=5
int32 CUBE_LIST=6
int32 SPHERE_LIST=7
int32 POINTS=8
int32 TEXT_VIEW_FACING=9
int32 MESH_RESOURCE=10
int32 TRIANGLE_LIST=11

int32 ADD=0
int32 MODIFY=0
int32 DELETE=2
int32 DELETEALL=3

# Header for timestamp and frame id.
std_msgs/Header header
# Namespace in which to place the object.
# Used in conjunction with id to create a unique name for the object.
string ns
# Object ID used in conjunction with the namespace for manipulating and deleting the object later.
int32 id
# Type of object.
int32 type
# Action to take; one of:
#  - 0 add/modify an object
#  - 1 (deprecated)
#  - 2 deletes an object (with the given ns and id)
#  - 3 deletes all objects (or those with the given ns if any)
int32 action
# Pose of the object with respect the frame_id specified in the header.
geometry_msgs/Pose pose
# Scale of the object; 1,1,1 means default (usually 1 meter square).
geometry_msgs/Vector3 scale
# Color of the object; in the range: [0.0-1.0]
std_msgs/ColorRGBA color
# How long the object should last before being automatically deleted.
# 0 indicates forever.
builtin_interfaces/Duration lifetime
# If this marker should be frame-locked, i.e. retransformed into its frame every timestep.
bool frame_locked

# Only used if the type specified has some use for them (eg. POINTS, LINE_STRIP, etc.)
geometry_msgs/Point[] points
# Only used if the type specified has some use for them (eg. POINTS, LINE_STRIP, etc.)
# The number of colors provided must either be 0 or equal to the number of points provided.
# NOTE: alpha is not yet used
std_msgs/ColorRGBA[] colors

# Texture resource is a special URI that can either reference a texture file in
# a format acceptable to (resource retriever)[https://index.ros.org/p/resource_retriever/]
# or an embedded texture via a string matching the format:
#   "embedded://texture_name"
string texture_resource
# An image to be loaded into the rendering engine as the texture for this marker.
# This will be used iff texture_resource is set to embedded.
sensor_msgs/CompressedImage texture
# Location of each vertex within the texture; in the range: [0.0-1.0]
UVCoordinate[] uv_coordinates

# Only used for text markers
string text

# Only used for MESH_RESOURCE markers.
# Similar to texture_resource, mesh_resource uses resource retriever to load a mesh.
# Optionally, a mesh file can be sent in-message via the mesh_file field. If doing so,
# use the following format for mesh_resource:
#   "embedded://mesh_name"
string mesh_resource
MeshFile mesh_file
bool mesh_use_embedded_materials
```

### MarkerArray `msg` {/* #common-interfaces-visualization-msgs-msg-markerarray-msg */}

`common_interfaces/visualization_msgs/msg/MarkerArray.msg`

```rosidl
Marker[] markers
```

### MenuEntry `msg` {/* #common-interfaces-visualization-msgs-msg-menuentry-msg */}

`common_interfaces/visualization_msgs/msg/MenuEntry.msg`

```rosidl
# MenuEntry message.
#
# Each InteractiveMarker message has an array of MenuEntry messages.
# A collection of MenuEntries together describe a
# menu/submenu/subsubmenu/etc tree, though they are stored in a flat
# array.  The tree structure is represented by giving each menu entry
# an ID number and a "parent_id" field.  Top-level entries are the
# ones with parent_id = 0.  Menu entries are ordered within their
# level the same way they are ordered in the containing array.  Parent
# entries must appear before their children.
#
# Example:
# - id = 3
#   parent_id = 0
#   title = "fun"
# - id = 2
#   parent_id = 0
#   title = "robot"
# - id = 4
#   parent_id = 2
#   title = "pr2"
# - id = 5
#   parent_id = 2
#   title = "turtle"
#
# Gives a menu tree like this:
#  - fun
#  - robot
#    - pr2
#    - turtle

# ID is a number for each menu entry.  Must be unique within the
# control, and should never be 0.
uint32 id

# ID of the parent of this menu entry, if it is a submenu.  If this
# menu entry is a top-level entry, set parent_id to 0.
uint32 parent_id

# menu / entry title
string title

# Arguments to command indicated by command_type (below)
string command

# Command_type stores the type of response desired when this menu
# entry is clicked.
# FEEDBACK: send an InteractiveMarkerFeedback message with menu_entry_id set to this entry's id.
# ROSRUN: execute "rosrun" with arguments given in the command field (above).
# ROSLAUNCH: execute "roslaunch" with arguments given in the command field (above).
uint8 FEEDBACK=0
uint8 ROSRUN=1
uint8 ROSLAUNCH=2
uint8 command_type
```

### MeshFile `msg` {/* #common-interfaces-visualization-msgs-msg-meshfile-msg */}

`common_interfaces/visualization_msgs/msg/MeshFile.msg`

```rosidl
# Used to send raw mesh files.

# The filename is used for both debug purposes and to provide a file extension
# for whatever parser is used.
string filename

# This stores the raw text of the mesh file.
uint8[] data
```

### UVCoordinate `msg` {/* #common-interfaces-visualization-msgs-msg-uvcoordinate-msg */}

`common_interfaces/visualization_msgs/msg/UVCoordinate.msg`

```rosidl
# Location of the pixel as a ratio of the width of a 2D texture.
# Values should be in range: [0.0-1.0].
float32 u
float32 v
```

## vitals

### BodyComponent `msg` {/* #vitals-msg-bodycomponent-msg */}

`vitals/msg/BodyComponent.msg`

```rosidl
string name                  # "joint_1" / "motor_drive" / "display"
string kind                  # "joint" | "motor" | "actuator" | "sensor" | "other"
float32 temperature          # °C, -1 if unavailable
uint32 error_code            # 0 = OK, model-defined bitmask otherwise
bool enabled                 # torque / driver enable status
string id                    # stable component path, e.g. "body/arm_right/joint_1"
string parent_id             # parent component path, empty for root
string model                 # component model, e.g. "piper_motor" / "jetson_agx_orin"
```

### BodyHealth `msg` {/* #vitals-msg-bodyhealth-msg */}

`vitals/msg/BodyHealth.msg`

```rosidl
uint32 NORMAL=0
uint32 FAULT=1
uint32 ESTOP=2

string body_type             # root child id/name, e.g. "computer_jetson" | "arm_right"
string model                 # "jetson_agx_orin" | "piper" | "mock_bms" | ...
uint32 state                 # NORMAL / FAULT / ESTOP
string message               # human-readable status summary (can be empty)
BodyComponent[] components   # component-tree entries below this root child
```

### ComponentHealth `msg` {/* #vitals-msg-componenthealth-msg */}

`vitals/msg/ComponentHealth.msg`

```rosidl
uint8 OK=0
uint8 WARN=1
uint8 ERROR=2
string name                  # component name, e.g. "cpu", "gpu", "battery"
uint8 health                 # OK / WARN / ERROR
string detail                # human-readable detail, e.g. "CPU temp 85C exceeds 80C threshold"
float32 value                # current value (temp:°C, voltage:V, current:A), -1 if absent
float32 threshold            # threshold that was crossed, -1 if absent
```

### GetVitals `srv` {/* #vitals-srv-getvitals-srv */}

`vitals/srv/GetVitals.srv`

```rosidl
---
VitalsSnapshot snapshot
```

### PowerState `msg` {/* #vitals-msg-powerstate-msg */}

`vitals/msg/PowerState.msg`

```rosidl
float32 battery_percent      # battery percentage 0-100, -1 if no battery
float32 voltage              # battery/system voltage (V), -1 if unknown
bool charging                # charging status
int64 remaining_s            # estimated remaining seconds, -1 if unknown
```

### StreamVitals `srv` {/* #vitals-srv-streamvitals-srv */}

`vitals/srv/StreamVitals.srv`

```rosidl
---
VitalsSnapshot snapshot      # server_stream: one frame per push
```

### VitalsSnapshot `msg` {/* #vitals-msg-vitalssnapshot-msg */}

`vitals/msg/VitalsSnapshot.msg`

```rosidl
uint64 ts_ns                 # chronos canonical timestamp (CLOCK_MONOTONIC ns)
PowerState power
ComponentHealth[] components
BodyHealth[] bodies          # zero or more body health entries
```

## voiceprint

### DeleteEnrolled `srv` {/* #voiceprint-srv-deleteenrolled-srv */}

`voiceprint/srv/DeleteEnrolled.srv`

```rosidl
# Voiceprint deletion (admin RPC).
# Caller sends a user_id; service forgets the embedding + persists
# the change to enrolled.json. Subsequent Identify(...) calls will no
# longer match this speaker. Used by `rbnx chat`'s Settings → Users
# modal when the operator presses `d` on the cursor row.
# Contract: robonix/service/voiceprint/delete
string  user_id          # which user to forget; no-op + success=true if absent
---
bool    success          # true if the row was removed OR was already absent
string  error            # non-empty on failure (I/O, etc.)
```

### Enroll `srv` {/* #voiceprint-srv-enroll-srv */}

`voiceprint/srv/Enroll.srv`

```rosidl
# Voiceprint enrollment (admin RPC).
# Caller sends raw audio + the user_id/user_name to bind. Service
# extracts the speaker embedding and persists it. Subsequent calls
# to Identify(...) with the same speaker should now match this user_id.
# Contract: robonix/service/voiceprint/enroll
string  user_id          # stable id (caller-chosen, must be unique)
string  user_name        # human-friendly label (free-form)
uint8[] audio_data       # raw PCM bytes, length >= 1 second is recommended
string  encoding         # "pcm_s16le" | "wav"; empty -> pcm_s16le
uint32  sample_rate_hz   # sample rate of audio_data; 0 -> 16000
bool    replace_existing # permit replacing this user_id after duplicate checks
---
bool    success
string  error            # non-empty on failure
```

### Identify `srv` {/* #voiceprint-srv-identify-srv */}

`voiceprint/srv/Identify.srv`

```rosidl
# Voiceprint identification (one-shot)
# Contract: robonix/service/voiceprint/identify
uint8[] audio_data
string  encoding         # e.g. "pcm_s16le"
uint32  sample_rate_hz   # e.g. 16000
---
string  user_id          # enrolled id, or "unknown"
string  user_name        # human-friendly label, "" if unknown
float32 confidence       # 0.0 – 1.0
bool    is_known         # true when matched against an enrolled voiceprint
string  error            # non-empty on failure
```

### ListEnrolled `srv` {/* #voiceprint-srv-listenrolled-srv */}

`voiceprint/srv/ListEnrolled.srv`

```rosidl
# List every currently enrolled voiceprint user (admin RPC).
# Returns a JSON-encoded array so the catalog shape can evolve without
# changing the IDL — same pattern as robonix/service/speech/list_speakers.
# Contract: robonix/service/voiceprint/list
---
string  users_json       # JSON array: [{"user_id":"...","user_name":"..."}, ...]
uint32  count            # convenience: number of users in users_json
string  error            # non-empty on failure
```

## 已移除接口的 URL 兼容锚点

> 下列锚点只用于保持旧版文档 URL 可跳转，不表示接口仍存在或可在新部署中使用。

<span id="soma-srv-getsensorextrinsics-srv"></span>
- `soma/srv/GetSensorExtrinsics.srv` 已从当前固定修订的 IDL 目录移除。
