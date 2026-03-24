# 1. Workspace overview
- Workspace root path: /home/prajjwal/blimp_ws/src
- Packages found from source tree:
  - blimp_interfaces
  - camera
  - controls
  - manual_control
  - sensors
  - sensors_cpp
- Non-package but operationally relevant folder:
  - launch (contains multiple launch entry points)

## Relevant package map (code-inspected)

| Package | Purpose observed in code | Important source directories | Important executables/nodes observed |
|---|---|---|---|
| blimp_interfaces | Custom ROS messages/services used by all control/sensor nodes | blimp_interfaces/msg, blimp_interfaces/srv | Message/service definitions only (no nodes) |
| manual_control | Converts joystick input to ESC command message stream | manual_control/manual_control | joy_to_esc (FixAxesNode in manual_control/manual_control/joy_to_esc_input.py), manual_bridge (broken field usage; see §11) |
| sensors_cpp | Main autonomous perception/control pipeline in C++ (camera detect, PI control, dynamic model, force-to-ESC) | sensors_cpp/src | old_cam (CamNode), pi_controller (BalloonPI), dynamic_model (DynamicModel), F_to_Esc (BalloonEscInput), ES_control (ExtremumSeekingEscInput) |
| controls | Actuator output node and mode selection; net servo logic; alternate control nodes | controls/controls | esc_driver (EscControl), mode_switch (BalloonPI class), net_servo (NetServo), plus alternate nodes bomber_cntrl/baro_cntrl/mux/random_walk/rudolph_mode_switch |
| sensors | Hardware sensor publishers (barometer/imu/lidar/sonar) used by control pipeline | sensors/sensors | read_altitude (BarometerNode), read_bno085 (ImuNode), read_lidar (LidarNode), read_sonar (SonarNode), read_bno055 |
| camera | Standalone camera test utility, not integrated into autonomy topic graph | camera/camera | start_camera (camera_test.py) |

## Packages directly involved in the autonomous blimp control loop
Primary autonomous loop in launch/updated_launch.py and launch/cpp_auto_launch.py is built from:
- sensors_cpp
- sensors
- controls
- manual_control (manual branch that shares actuator endpoint)
- blimp_interfaces
- external joy package node game_controller_node (source not in workspace)

# 2. Launch architecture
## Main launch files and what they do
- Primary modern launch candidate: launch/updated_launch.py
  - Launches full mixed manual + autonomous stack.
- Near-duplicate launch: launch/cpp_auto_launch.py
  - Same architecture with slightly different gains/MAC and node name old_cam_node instead of cam_node.
- Older/alternate launch files:
  - launch/autonomous_launch.py: contains syntax errors (missing commas in a Node declaration) and references executables not built in current sensors_cpp CMake.
  - launch/test_launch.py, launch/drone_manual_launch.py, launch/bomber_launch.py, launch/Rudolph_Launch.py: alternate/legacy workflows.

## Exact node set launched by launch/updated_launch.py

| Node name | Package | Executable | Source file (determinable) | Namespace | Parameters | Remappings |
|---|---|---|---|---|---|---|
| joy_con | joy | game_controller_node | External package, source unclear from code | default | none in file | none |
| joy_to_esc | manual_control | joy_to_esc | manual_control/manual_control/joy_to_esc_input.py | default | Klm=1.0, Krm=1.0 | none |
| cam_node | sensors_cpp | old_cam | sensors_cpp/src/old_cam.cpp | default | none declared in node | none |
| balloon_detect_PI | sensors_cpp | pi_controller | sensors_cpp/src/Balloon_pi.cpp | default | iheight, kpx, kix, kpyu, kpyd, kiy, kpb | none |
| force_to_esc | sensors_cpp | F_to_Esc | sensors_cpp/src/force_to_ESC_input.cpp | default | none in launch (node has x_goal,y_goal defaults) | none |
| inv_kine | sensors_cpp | dynamic_model | sensors_cpp/src/inv_kine.cpp | default | buoyancy, rho_air | none |
| esc_motor_driver | controls | esc_driver | controls/controls/esc_driver.py | default | MAC | none |
| net_servo | controls | net_servo | controls/controls/net_servo.py | default | none | none |
| read_altitude | sensors | read_altitude | sensors/sensors/barometer.py | default | sea_level_pressure=1017.0 | none |
| read_imu | sensors | read_bno085 | sensors/sensors/BNO085.py | default | none | none |
| mode_switcher | controls | mode_switch | controls/controls/mode_switcher.py | default | none | none |

## Launch-time dependency and startup flow (observed)
1. joy_con publishes Joy on joy topic.
2. joy_to_esc consumes joy and publishes ESC_Manual_input.
3. old_cam consumes joy and net_flag, publishes cam_data and cam_flag.
4. balloon_detect_PI consumes cam_data and barometer_data, publishes balloon_input at 50 ms timer.
5. inv_kine consumes balloon_input + imu_data + barometer_data, publishes forces.
6. force_to_esc consumes forces + cam_data, publishes ESC_balloon_input at 300 ms timer.
7. mode_switcher consumes joy + ESC_Manual_input + ESC_balloon_input and forwards selected stream to ESC_input.
8. esc_motor_driver consumes ESC_input and writes GPIO PWM via pigpio.
9. net_servo consumes joy/lidar_data/sonar_data/cam_data/cam_flag and publishes net_flag + servo PWM.
10. read_altitude and read_imu feed sensor topics into autonomy.

## Nodes active in manual vs autonomous modes
- Always running in both modes (from this launch): joy_con, joy_to_esc, cam_node, balloon_detect_PI, inv_kine, force_to_esc, mode_switcher, esc_motor_driver, net_servo, read_altitude, read_imu.
- Mode switcher only selects which ESC command stream is forwarded; both manual and autonomous command producers still run.

# 3. Message and interface definitions
## Custom messages in blimp_interfaces/msg

| Message | Fields (type) | File path | Where used (observed) |
|---|---|---|---|
| EscInput | esc_pins (int8[]), pwm_l (float64), pwm_r (float64), pwm_d (float64) | blimp_interfaces/msg/EscInput.msg | Published by joy_to_esc, force_to_esc, mode_switcher, baro_control, etc.; consumed by mode_switcher, esc_driver |
| CameraCoord | position (int64[]) | blimp_interfaces/msg/CameraCoord.msg | Published by old_cam; consumed by Balloon_pi, force_to_ESC_input, net_servo, Bomber_Cntrl, Extremum_Seeking |
| CartCoord | x,y,z,theta,phi,psy (all float64) | blimp_interfaces/msg/CartCoord.msg | balloon_input and forces topics between Balloon_pi -> inv_kine -> force_to_ESC_input |
| BaroData | height (float64) | blimp_interfaces/msg/BaroData.msg | Published by barometer.py; consumed by Balloon_pi and inv_kine |
| ImuData | imu_lin_accel (float32[]), imu_gyro (float32[]), imu_euler (float32[]) | blimp_interfaces/msg/ImuData.msg | Published by BNO085/BNO055 nodes; consumed by inv_kine |
| LidarData | distance (float64) | blimp_interfaces/msg/LidarData.msg | Published by Lidar.py and Sonar.py; consumed by net_servo |
| Bool | flag (bool) | blimp_interfaces/msg/Bool.msg | net_flag and cam_flag messages between net_servo and old_cam |
| UtcTime | time (float64) | blimp_interfaces/msg/UtcTime.msg | No direct use found in inspected control pipeline |

## Custom services in blimp_interfaces/srv
- Detection.srv
  - request: empty
  - response: empty
  - File: blimp_interfaces/srv/Detection.srv
  - Usage: unclear from code
- GetCamera.srv
  - request: camera_mode (int64[])
  - response: x_pix (int64[]), y_pix (int64[])
  - File: blimp_interfaces/srv/GetCamera.srv
  - Usage: unclear from code

## Required topic-message mapping requested

| Topic | Message type | Producers (observed) | Consumers (observed) |
|---|---|---|---|
| /ESC_Manual_input | blimp_interfaces/msg/EscInput | manual_control/manual_control/joy_to_esc_input.py | controls/controls/mode_switcher.py (and manual_bridge.py legacy) |
| /ESC_balloon_input | blimp_interfaces/msg/EscInput | sensors_cpp/src/force_to_ESC_input.cpp | controls/controls/mode_switcher.py |
| /ESC_input | blimp_interfaces/msg/EscInput | controls/controls/mode_switcher.py (or legacy manual_bridge/bomber_mux) | controls/controls/esc_driver.py, sensors/sensors/record_data.py |
| /balloon_input | blimp_interfaces/msg/CartCoord | sensors_cpp/src/Balloon_pi.cpp | sensors_cpp/src/inv_kine.cpp |
| /forces | blimp_interfaces/msg/CartCoord | sensors_cpp/src/inv_kine.cpp | sensors_cpp/src/force_to_ESC_input.cpp |
| /cam_data | blimp_interfaces/msg/CameraCoord | sensors_cpp/src/old_cam.cpp | Balloon_pi.cpp, force_to_ESC_input.cpp, net_servo.py, Bomber_Cntrl.py, Extremum_Seeking.cpp |
| /cam_flag | blimp_interfaces/msg/Bool | sensors_cpp/src/old_cam.cpp | controls/controls/net_servo.py |
| /barometer_data | blimp_interfaces/msg/BaroData | sensors/sensors/barometer.py | Balloon_pi.cpp, inv_kine.cpp, baro_control.py |
| /lidar_data | blimp_interfaces/msg/LidarData | sensors/sensors/Lidar.py | controls/controls/net_servo.py |
| /sonar_data | blimp_interfaces/msg/LidarData | sensors/sensors/Sonar.py | controls/controls/net_servo.py |
| /imu_data | blimp_interfaces/msg/ImuData | sensors/sensors/BNO085.py or BNO055.py | sensors_cpp/src/inv_kine.cpp |
| /net_flag | blimp_interfaces/msg/Bool | controls/controls/net_servo.py | sensors_cpp/src/old_cam.cpp |

# 4. Node-by-node deep inspection
## Node: balloon_detect_PI

### Purpose
- PI/P controller that converts image-space balloon/goal coordinates and barometer height into desired acceleration-like command fields in CartCoord, published on balloon_input.

### Source
- Package: sensors_cpp
- Source file path: sensors_cpp/src/Balloon_pi.cpp
- Class/function entry point: class BalloonPI, main() creates BalloonPI

### Subscriptions
- cam_data (CameraCoord)
  - Callback: callback_camera_data
  - Stores/updates: coord_[0], coord_[1]; resets start timer; sets height_goal = current height.
- barometer_data (BaroData)
  - Callback: callback_baro
  - Stores/updates: height.

### Publications
- balloon_input (CartCoord)
  - Populated in callback_pi_control_balloon timer callback.
  - Trigger: fixed timer every 50 ms.
  - Mapping: x=0, y=0, z=UD_input, theta=0, phi=0, psy=LR_input.

### Parameters
- iheight (double, default 0.0): initial height_goal at startup.
- kpx (double, default 0.0): proportional gain for horizontal image error to psy command.
- kix (double, default 0.0): integral gain for x_error to psy command.
- kpyu (double, default 0.0): gain used for y_error < 0 branch (vertical control).
- kpyd (double, default 0.0): gain used for y_error >= 0 branch.
- kiy (double, default 0.0): y integral gain in both y branches.
- x_goal (int, default 640): target pixel x.
- y_goal (double, default 360): target pixel y.
- kpb (double, default 0.0): barometer fallback gain for UD_input.

### Internal state
- coord_ vector, coord_old (coord_old declared but not used in logic).
- x_int_error_, y_int_error_ integrator states.
- start/finish timer, dt for camera timeout logic.
- height and height_goal.
- x_error, y_error, LR_input, UD_input.

### Core logic
1. Timer callback computes dt since last camera callback.
2. If dt > 5 seconds:
   - Uses fallback path.
   - x_error = x_goal - coord_x, y_error = abs(height_goal) - abs(height).
   - x integrator still accumulates.
   - LR_input is set to (x_goal - 50) * kpx (uses constant term, not x_error).
   - UD_input = y_error * kpb.
3. Else (camera active):
   - x_error = x_goal - coord_x.
   - y_error = coord_y - y_goal.
   - Integrates both errors.
   - LR_input = x_error*kpx + x_int_error*kix.
   - UD_input uses kpyu if y_error<0 else kpyd; plus y_int_error*kiy.
4. Publishes CartCoord with only z and psy nonzero.

### Tuning-relevant variables
- kpx, kix, kpyu, kpyd, kiy, kpb, x_goal, y_goal, iheight.
- Camera-timeout threshold hardcoded at 5 s.
- Timer period hardcoded at 50 ms.
- Integrator has no reset or clamp, so windup is possible.

### Failure or ambiguity points
- LR_input fallback branch uses (x_goal - 50)*kpx instead of x_error; likely unintended bias.
- x_error and y_error declared as int; y_error receives double expressions in fallback.
- No anti-windup or integrator reset when switching branches.
- Meaning of coord_ when no camera data arrives remains last value (stale).

## Node: cam_node

### Purpose
- Computer vision node that publishes cam_data position and cam_flag; supports two detection modes (balloon-like color contour vs goal-like line rectangle).

### Source
- Package: sensors_cpp
- Source file path: sensors_cpp/src/old_cam.cpp
- Class/function entry point: class CamNode, main() creates CamNode

### Subscriptions
- joy (sensor_msgs/Joy)
  - Callback: callback_read_joy
  - Stores x_button from buttons[3] (X button).
- net_flag (blimp_interfaces/Bool)
  - Callback: callback_read_net
  - Stores net_flag and logs it.

### Publications
- cam_data (CameraCoord)
  - Published in both detection branches in callback_read_image.
  - Trigger: 200 ms timer.
- cam_flag (Bool)
  - Published with goal_flag in both detection branches.
  - Trigger: 200 ms timer when data branch publishes.

### Parameters
- No ROS parameters declared.
- Hardcoded camera and CV constants:
  - frame size 1280x720.
  - balloon HSV bounds: lower_bound_2=(115,40,30), upper_bound_2=(150,255,255).
  - goal HSV bounds: (28,80,120) to (36,255,255).
  - minimum_radius=5, maximum_radius=300.
  - HoughLinesP: rho=1, theta=pi/180, threshold=75, min_line_length=50, max_line_gap=30.

### Internal state
- cam_mode bool (toggle using joy X button).
- goal_flag bool and net_flag bool.
- detected_coords vector, center_x/center_y.
- x_button latch variable.
- OpenCV capture object cap_.
- low_threshold and high_threshold fields declared but not explicitly initialized before Canny call.

### Core logic
1. Every 200 ms, optional mode toggle if x_button==1 (with sleep(1)).
2. Capture frame(s), convert to HSV, generate masks.
3. If cam_mode true and net_flag false:
   - Contour-based detection on mask_2.
   - Select largest contour.
   - Compute center/radius, filter by radius bounds.
   - Publish averaged center as CameraCoord.
   - Publish cam_flag=false.
4. Else:
   - Goal detection via Canny on mask_goal and HoughLinesP.
   - Compute extrema of line midpoints and center point.
   - Publish center, publish cam_flag=true.

### Tuning-relevant variables
- HSV bounds, minimum/maximum radius.
- Hough line parameters.
- Timer period 200 ms.
- Camera resolution.

### Failure or ambiguity points
- low_threshold/high_threshold for Canny are uninitialized members in shown code.
- cam_mode and findGoal variables overlap conceptually; findGoal toggled by counter but not used to choose branch.
- Uses sleep(1) in callback, which blocks node processing.

## Node: joy_con

### Purpose
- External joystick driver node that publishes Joy messages.

### Source
- Package: joy (external dependency)
- Source file path: unclear from code in this workspace.
- Entry point in launch: executable game_controller_node.

### Subscriptions
- None observed in workspace for this node (source unavailable).

### Publications
- joy topic (inferred from subscribers in local nodes).

### Parameters
- In cpp_auto_launch.py, autorepeat_rate is commented out.
- In autonomous_launch.py one variant sets autorepeat_rate=10.0.

### Internal state
- unclear from code

### Core logic
- unclear from code (source not present)

### Tuning-relevant variables
- possible joy package parameters (not inspected in this workspace)

### Failure or ambiguity points
- Full behavior (publish rate/button mapping/deadzone) unclear from code in this workspace.

## Node: joy_to_esc

### Purpose
- Converts joystick axes/triggers into manual PWM commands on ESC_Manual_input.

### Source
- Package: manual_control
- Source file path: manual_control/manual_control/joy_to_esc_input.py
- Class/function entry point: class FixAxesNode, main()

### Subscriptions
- joy (sensor_msgs/Joy)
  - Callback: callback_manual_esc_input
  - Reads axes and computes PWM values.

### Publications
- ESC_Manual_input (EscInput)
  - Published every incoming Joy callback.
  - Message fields set: esc_pins=[13,6,26], pwm_l, pwm_r, pwm_d.

### Parameters
- Klm (default 1.0): left motor gain multiplier.
- Krm (default 1.0): right motor gain multiplier.

### Internal state
- ESC_pin1/2/3 constants.
- Klm/Krm parameters.
- joy_time exists but unused.

### Core logic
- Uses linear transforms from joystick values to PWM-like values:
  - RTrim = -450*axes[5]
  - LTrim = 450 + ((0-450)/2)*(axes[3]+1)
  - F = 1950 + ((1050-1950)/(-2))*(axes[1]-1)
  - LM = F*Klm + LTrim - RTrim
  - RM = F*Krm + RTrim - LTrim
  - DM = 1950 + ((1050-1950)/(-2))*(axes[2]-1)
- Publishes resulting values directly; no explicit saturation in this node.

### Tuning-relevant variables
- Klm, Krm.
- Hardcoded scale constants 1050, 1950, 450.
- Axis indices: 1 (forward), 2 (vertical), 3/5 (triggers for yaw trim).

### Failure or ambiguity points
- Assumes specific joystick axis mapping.
- No local clamp; relies on esc_driver clamp later.

## Node: mode_switcher

### Purpose
- Selects between manual and autonomous ESC command streams and republishes selected stream to ESC_input.

### Source
- Package: controls
- Source file path: controls/controls/mode_switcher.py
- Class/function entry point: class BalloonPI (name reused), main()

### Subscriptions
- ESC_Manual_input (EscInput)
  - Callback: callback_manual
  - Caches manual_pins/manual_L/manual_R/manual_D.
- ESC_balloon_input (EscInput)
  - Callback: callback_camera
  - Caches camera_pins/camera_L/camera_R/camera_D.
- joy (sensor_msgs/Joy)
  - Callback: callback_switch_mode
  - Toggles Manual_mode on button[0]==1 and publishes selected message.

### Publications
- ESC_input (EscInput)
  - Published only inside callback_switch_mode (triggered by Joy messages).
  - If Manual_mode true -> forwards cached manual values.
  - Else -> forwards cached camera/autonomous values.

### Parameters
- No ROS parameters declared.

### Internal state
- Manual_mode boolean initialized True.
- Cached latest manual and camera command fields.

### Core logic
- Toggle logic is edge-unaware level check:
  - If msg.buttons[0] == 1: Manual_mode = not Manual_mode; sleep(2).
- Then forwards one cached command frame based on mode.

### Tuning-relevant variables
- None as ROS params.
- Behavior controlled by hardcoded button index 0 and sleep(2).

### Failure or ambiguity points
- No edge detection/debounce beyond blocking sleep(2).
- Since publishing occurs on Joy callbacks, ESC_input refresh rate equals Joy message rate.
- Stale cached command may persist when selected source stops publishing.

## Node: inv_kine

### Purpose
- Dynamic model that converts desired acceleration-like command from balloon_input into generalized force/moment vector forces using mass, damping, Coriolis, and restoring terms.

### Source
- Package: sensors_cpp
- Source file path: sensors_cpp/src/inv_kine.cpp
- Class/function entry point: class DynamicModel, main()

### Subscriptions
- imu_data (ImuData)
  - Callback: callback_imu
  - Reads imu_lin_accel/imu_euler/imu_gyro; rotates by fixed matrix R_imu.
- barometer_data (BaroData)
  - Callback: callback_baro
  - Updates height and estimates vertical velocity vz via moving average over window 5.
- balloon_input (CartCoord)
  - Callback: callback_dynamic_model
  - Reads accel command fields, computes tau, publishes forces.

### Publications
- forces (CartCoord)
  - Published in callback_dynamic_model, event-driven by balloon_input.
  - Assignments: x=tau(0), y=tau(1), z=tau(2), theta=tau(3), phi=tau(4), psy=tau(5).

### Parameters
- rho_air (default 1.225).
- buoyancy (default 0.460386*9.81 in node; launch can override).

### Internal state
- Physical constants m, zg.
- Matrices M, D, C, g, rotation R_imu.
- Velocity states vx, vy fixed 0; vz from barometer derivative/moving average.
- gyro/euler/lin_accel vectors.

### Core logic
- Constructs dynamic equation:
  - tau = M*accel + C*vel + g + D*vel
- accel vector is directly [x,y,z,theta,phi,psy] from balloon_input.
- vel uses vx=0, vy=0, vz estimated; rotational velocities from gyro.
- Publishes tau as forces topic.

### Tuning-relevant variables
- buoyancy parameter, rho_air.
- Mass model constants inside M_matrix call.
- D diagonal values fixed: (0.022, 0.1745, 0.21, 0.02, 0.04, 0.04).
- AVG_WINDOW=5 for vz smoothing.

### Failure or ambiguity points
- vx and vy hardcoded to 0 (no estimator), reducing model fidelity.
- IMU euler units mismatch risk (BNO085 outputs degrees in code, but formulas use trigonometric functions as if radians).

## Node: force_to_esc

### Purpose
- Converts generalized force/moment vector on forces into PWM commands on ESC_balloon_input using pseudo-inverse allocation and motor thrust linearization.

### Source
- Package: sensors_cpp
- Source file path: sensors_cpp/src/force_to_ESC_input.cpp
- Class/function entry point: class BalloonEscInput, main()

### Subscriptions
- forces (CartCoord)
  - Callback: callback_force_to_esc
  - Stores tau and recomputes Q, Qp, K_inv based on camera error sign.
- cam_data (CameraCoord)
  - Callback: callback_cam_data
  - Updates coord_ for x_error/y_error sign logic.

### Publications
- ESC_balloon_input (EscInput)
  - Published in timer callback every 300 ms.
  - Uses F = K_inv*Qp*tau - K_inv*B.
  - Mapping: pwm_l=F(1), pwm_r=F(0), pwm_d=F(2), esc_pins={13,6,26}.

### Parameters
- x_goal (int, default 640).
- y_goal (double, default 360).

### Internal state
- tau vector, Q matrix, pseudo-inverse Qp, thrust slopes K and offsets B.
- Geometry constants ly/lz set for 400g case.
- Gains/signs for each motor branch selected by x_error and y_error sign.

### Core logic
1. On force message, copy tau fields.
2. Compute x_error and y_error from latest camera coord.
3. Choose motor force direction and thrust fit coefficients:
   - If y_error>0, Fz3=1, k3=0.001112, b3=-1.748142; else Fz3=-1 with opposite slope/intercept set.
   - x_error sign selects Fx1/Fx2 signs and paired k1/k2,b1/b2.
4. Build Q, compute Qp=(Q^T Q)^-1 Q^T and K_inv.
5. Timer publishes PWM from F equation above.

### Tuning-relevant variables
- k1,k2,k3 and b1,b2,b3 branch values.
- Geometry ly1/ly2/lz1/lz2/lz3.
- Timer period 300 ms.
- x_goal/y_goal.

### Failure or ambiguity points
- If Q^T Q is singular, inverse call can fail (no check).
- Uses camera error sign to switch thrust model; may cause discontinuity around zero crossing.
- No PWM clamp here; clamp deferred to esc_driver.

## Node: esc_motor_driver

### Purpose
- Hardware actuator endpoint: applies ESC_input PWM to GPIO pins through pigpio; includes Bluetooth safety gate.

### Source
- Package: controls
- Source file path: controls/controls/esc_driver.py
- Class/function entry point: class EscControl, main()

### Subscriptions
- ESC_input (EscInput)
  - Callback: callback_control_the_esc
  - Applies limit() and writes pigpio servo pulsewidth.

### Publications
- None.

### Parameters
- MAC (string, default 28:EA:0B:F5:F7:9D).
  - Used to verify Bluetooth connection via hcitool con before applying PWM.

### Internal state
- pigpio handle self.pi.
- pwm_L, pwm_R, pwm_D cached values.

### Core logic
1. On ESC_input, read pins and pwm values.
2. Clamp each PWM with limit(): [1050,1950].
3. Query Bluetooth connections via subprocess hcitool con.
4. If MAC not present: set all three pins to pulsewidth 0 (stop).
5. Else: write pwm values to provided pins.

### Tuning-relevant variables
- Clamp limits 1050 and 1950.
- MAC safety parameter.

### Failure or ambiguity points
- Depends on hcitool availability and Bluetooth connection format.
- Hard stop to 0 pulse may behave differently per ESC firmware.

## Node: net_servo

### Purpose
- Controls net servo open/close from joystick and sensor triggers; publishes net_flag status for camera node behavior.

### Source
- Package: controls
- Source file path: controls/controls/net_servo.py
- Class/function entry point: class NetServo, main()

### Subscriptions
- joy (Joy)
  - callback_net: toggles net on button[1] with sleep(1).
- lidar_data (LidarData)
  - callback_net_lidar: closes net if rapid distance drop condition met.
- sonar_data (LidarData)
  - callback_net_sonar: opens net when distance<10 and goal_flag true.
- cam_data (CameraCoord)
  - callback_net_camera: logs if changing coordinates.
- cam_flag (Bool)
  - callback_cam_flag: updates goal_flag.

### Publications
- net_flag (Bool)
  - Published in actuate_net each time net state changes.
  - flag equals self.net.

### Parameters
- No ROS parameters declared.

### Internal state
- net boolean (False=open, True=closed).
- dist_lidar_old, dist_sonar, goal_flag.
- pin_net=17.

### Core logic
- Manual: button[1] toggles net and actuates.
- Lidar trigger: if (dist_lidar_old - dist_lidar) > 10 and dist_lidar<30 and dist_lidar!=0 -> net=True.
- Sonar trigger: if dist_sonar<10 and goal_flag true -> net=False, then goal_flag reset false.
- actuate_net writes servo pulse:
  - open => 1150
  - closed => 1950

### Tuning-relevant variables
- Lidar threshold drop 10, distance threshold 30.
- Sonar threshold 10.
- Servo pulses 1150/1950.

### Failure or ambiguity points
- Multiple subscriptions assigned to self.subscriber repeatedly; callbacks still created, but handles overwritten.
- Blocking sleep in callback may delay processing.

## Node: read_altitude

### Purpose
- Publishes relative altitude from BMP3XX barometer.

### Source
- Package: sensors
- Source file path: sensors/sensors/barometer.py
- Class/function entry point: class BarometerNode, main()

### Subscriptions
- None.

### Publications
- barometer_data (BaroData)
  - Timer-driven every 0.1 s.
  - height = sensor.altitude - height_init (initial sample baseline).
  - On exception, height=10.0 fallback.

### Parameters
- sea_level_pressure (default 999.3233801073472; launch overrides to ~1017).
  - Applied to sensor.sea_level_pressure calibration.

### Internal state
- height_init baseline, c first-sample counter.

### Core logic
1. Start I2C and BMP3XX.
2. On first callback, latch height_init.
3. Publish relative height each 0.1 s.
4. If sensor read fails, publish 10.0.

### Tuning-relevant variables
- sea_level_pressure parameter.
- Publish period 0.1 s.

### Failure or ambiguity points
- Exception handler catches all errors and injects fixed 10.0, which strongly affects altitude loop.

## Additional autonomous-pipeline-relevant nodes found

### Node: read_imu (read_bno085)
- Source: sensors/sensors/BNO085.py
- Publishes imu_data every 0.01 s.
- Converts quaternion to Euler in degrees and subtracts startup offset.
- Potential unit mismatch with inv_kine trigonometric use.

### Node: read_lidar
- Source: sensors/sensors/Lidar.py
- Publishes lidar_data every 0.1 s from serial frame parser.

### Node: read_sonar
- Source: sensors/sensors/Sonar.py
- Publishes sonar_data every 0.5 s using HC-SR04 style GPIO timing.

# 5. End-to-end topic flow
## Manual path: joystick to ESCs
1. Source: joy_con publishes joy.
2. manual_control/joy_to_esc consumes joy and publishes ESC_Manual_input.
3. controls/mode_switcher caches ESC_Manual_input and, when in manual mode, forwards it to ESC_input on each Joy callback.
4. controls/esc_driver consumes ESC_input, clamps PWM, checks Bluetooth MAC, then writes GPIO PWM.
- Trigger type: event-driven by Joy callbacks (through mode_switcher output).

## Autonomous path: camera/balloon detection to motor output
1. sensors_cpp/old_cam publishes cam_data (and cam_flag) every 200 ms.
2. sensors_cpp/Balloon_pi consumes cam_data + barometer_data and publishes balloon_input every 50 ms.
3. sensors_cpp/inv_kine consumes balloon_input + imu_data + barometer_data and publishes forces on balloon_input callback.
4. sensors_cpp/force_to_ESC_input consumes forces + cam_data, computes allocation, and publishes ESC_balloon_input every 300 ms.
5. controls/mode_switcher forwards ESC_balloon_input to ESC_input when Manual_mode is False.
6. controls/esc_driver actuates motors.
- Trigger type: mixed timer-driven and event-driven.

## Net catching path
1. net_servo consumes joy (manual net toggle), lidar_data, sonar_data, cam_flag, cam_data.
2. net_servo publishes net_flag and actuates servo on GPIO pin 17.
3. old_cam consumes net_flag; balloon detection branch runs only when cam_mode true and net_flag false.
- Trigger type: event-driven callbacks from sensor and joy topics.

## Altitude/sensor feedback path
- read_altitude -> barometer_data -> Balloon_pi and inv_kine.
- read_imu -> imu_data -> inv_kine.
- read_lidar/read_sonar -> net_servo only (not in propulsion control law in updated_launch.py).
- Balloon_pi has barometer fallback when camera stale >5 s.

# 6. Exact meaning of control variables
Context: the same CartCoord fields are reused at different stages with different semantics.

| Variable | In balloon_input (from Balloon_pi) | In forces (from inv_kine) | Frame/unit/sign notes |
|---|---|---|---|
| x | set to 0 in current Balloon_pi | generalized force tau_x | In updated path, x command unused upstream; force stage is Newton-like by model intent |
| y | set to 0 in current Balloon_pi | generalized force tau_y | Same as x |
| z | UD_input from PI/barometer logic (camera y or altitude error response) | generalized force tau_z | In Balloon_pi treated as desired vertical acceleration/control effort; after inv_kine becomes force component |
| theta | set to 0 in current Balloon_pi | generalized moment tau_theta | Likely roll moment channel by comment in CartCoord.msg |
| phi | set to 0 in current Balloon_pi | generalized moment tau_phi | Likely pitch moment channel by comment |
| psy | LR_input from PI x-error control (yaw correction intent) | generalized moment tau_psy | Spelling psy used in message; corresponds to yaw/psi intent |

Detailed interpretation from code:
- Balloon_pi:
  - psy is computed from image x_error and PI gains (kpx/kix), so here psy acts as yaw control demand.
  - z is computed from image y_error or barometer error, so here z acts as vertical control demand.
- inv_kine:
  - Interprets incoming CartCoord as acceleration-like vector accel and applies rigid-body model to compute tau.
  - Therefore same field names change meaning from control-demand to generalized force/moment.
- force_to_ESC_input:
  - Treats forces topic CartCoord as generalized force/moment demand to allocate to motor PWM.

Frame/sign/unit notes:
- Coordinate frame names are not formally defined in code comments; interpretation is based on variable names and matrix usage.
- IMU Euler values in BNO085.py are in degrees; inv_kine trigonometric functions imply radians expected. This unit consistency is unclear from code and likely problematic.
- Sign conventions are branch-dependent in force_to_ESC_input (k coefficients and Fx/Fz signs swap with error sign).

Explicit statement on name reuse:
- Yes, same fields x,y,z,theta,phi,psy mean different physical quantities in different nodes/messages:
  - Balloon_pi output: control/acceleration-like command.
  - inv_kine output forces topic: force/moment result.

# 7. Manual vs autonomous switching
- Node implementing switch: controls/controls/mode_switcher.py.
- Toggle button: Joy buttons[0] (A button by common Xbox mapping).
- Toggle behavior:
  - Level-trigger check: if buttons[0]==1 then toggle.
  - Not true edge detection; blocking sleep(2) is used as crude debounce.
- Debounce/latch:
  - sleep(2) after toggle, no explicit last-button-state variable.
- Output reset/preservation on switch:
  - Outputs are not reset; mode_switcher forwards last cached message of selected source.
- Stale command behavior:
  - Possible stale persistence if selected source stops updating because cached values are reused.
- Does mode_switcher stop non-selected pipeline?
  - No. Both manual and autonomous pipelines continue running and publishing/caching.
- Publication cadence:
  - ESC_input is published in Joy callback only, so actuator updates are tied to Joy stream arrival.

Supporting snippet (from controls/controls/mode_switcher.py):
- if msg.buttons[0] == 1: self.Manual_mode = not self.Manual_mode
- then publish either cached manual_* or cached camera_* values.

# 8. Control law and tuning map
## Where each stage lives
- Balloon error computation:
  - sensors_cpp/src/Balloon_pi.cpp
  - x_error = x_goal - cam_x
  - y_error = cam_y - y_goal (camera mode) or altitude error in fallback.
- PI/P control computation:
  - sensors_cpp/src/Balloon_pi.cpp
  - LR_input and UD_input formulas.
- Conversion of desired control action to forces:
  - sensors_cpp/src/inv_kine.cpp
  - tau = M*accel + C*vel + g + D*vel.
- Conversion of forces to PWM:
  - sensors_cpp/src/force_to_ESC_input.cpp
  - F = K_inv*Qp*tau - K_inv*B.
- Final PWM clamp and actuator write:
  - controls/controls/esc_driver.py

## Aggressiveness-related parameters and constants
- Yaw-related:
  - kpx, kix in Balloon_pi (psy command gain).
- Vertical-related:
  - kpyu, kpyd, kiy in Balloon_pi camera mode.
  - kpb in Balloon_pi fallback mode.
  - sea_level_pressure indirectly affects measured altitude.
- Dynamic model sensitivity:
  - buoyancy, rho_air in inv_kine.
  - hardcoded mass and damping constants in inv_kine.
- Allocation sensitivity:
  - k1/k2/k3 and b1/b2/b3 branch constants in force_to_ESC_input.
  - motor geometry ly/lz constants in force_to_ESC_input.

## Parameters likely to tune first for balloon approach stability (mapping only)
- First-layer response terms in Balloon_pi:
  - kpx, kpyu, kpyd (proportional behavior in image tracking)
- Then integral terms:
  - kix, kiy
- Fallback behavior:
  - kpb and iheight
- Allocation and actuator mapping terms if dynamics mismatch observed:
  - k1/k2/k3 and b1/b2/b3 in force_to_ESC_input

## Overshoot/oscillation/sluggishness/saturation linkage
- Overshoot/oscillation risks:
  - High kpx/kpyu/kpyd or nonzero integral gains without anti-windup in Balloon_pi.
- Sluggishness:
  - Low gains, long timer intervals (300 ms in force_to_ESC_input), conservative clamps.
- Saturation:
  - esc_driver clamp at [1050,1950].
  - Force allocation may demand beyond bounds; clamp occurs downstream.

## Integrators and anti-windup
- Integrators present:
  - x_int_error_, y_int_error_ in Balloon_pi.
- Anti-windup:
  - None observed (no clamp/reset on integrators).

## Clamps/saturations and neutral offsets
- esc_driver limits PWM to 1050..1950.
- Manual neutral around 1500 emerges from formulas in joy_to_esc.
- Net servo uses 1150/1950 pulses for open/close.
- force_to_ESC_input includes affine thrust offsets B and inverse slope K_inv.

# 9. PWM and actuator mapping
## Neutral and limits
- Neutral (common operational center in control code): around 1500.
- Limits enforced at actuator node:
  - min 1050
  - max 1950
  - File: controls/controls/esc_driver.py

## Left/right/down motor mapping in current autonomy stack
- joy_to_esc publishes esc_pins=[13,6,26] and sets pwm_l, pwm_r, pwm_d.
- force_to_ESC_input publishes esc_pins={13,6,26} and maps:
  - pwm_l <- F(1)
  - pwm_r <- F(0)
  - pwm_d <- F(2)
- esc_driver writes:
  - pins[0] <- pwm_L
  - pins[1] <- pwm_R
  - pins[2] <- pwm_D

## Allocation matrix usage
- Yes, a mixing/allocation matrix is used in force_to_ESC_input:
  - Q matrix built from thruster force directions and moment arms.
  - Pseudo-inverse Qp=(Q^T Q)^-1 Q^T.
  - PWM solved via F = K_inv*Qp*tau - K_inv*B.

## Sign conventions
- force_to_ESC_input flips Fx/Fz direction and linear thrust model coefficients based on x_error and y_error sign.
- This creates branch-dependent sign conventions around goal crossing.

## Calibration constants
- Thrust linear model constants:
  - positive-thrust-like branch: k=0.001112, b=-1.748142
  - opposite branch: k=-0.000554, b=0.788902
- Geometry constants (400g branch in code):
  - ly1=-0.461, ly2=0.461, ly3=0
  - lz1=-0.175, lz2=-0.175, lz3=0.178

## ESC arming/motor direction assumptions
- No explicit arming sequence in esc_driver callback; separate launch utility scripts exist (launch/arming.py, launch/program_esc.py).
- PWM sign and direction assumptions are embedded in allocation branch constants and motor orientation constants, not separately documented.

# 10. Runtime checklist for debugging
Use these commands while the system is running from this workspace.

## Graph and launch sanity
```bash
ros2 node list
ros2 topic list -t
ros2 doctor --report
```

## Verify key publishers are alive
```bash
ros2 topic hz /joy
ros2 topic hz /cam_data
ros2 topic hz /barometer_data
ros2 topic hz /imu_data
ros2 topic hz /balloon_input
ros2 topic hz /forces
ros2 topic hz /ESC_balloon_input
ros2 topic hz /ESC_Manual_input
ros2 topic hz /ESC_input
```

## Inspect manual/autonomous command streams
```bash
ros2 topic echo /ESC_Manual_input
ros2 topic echo /ESC_balloon_input
ros2 topic echo /ESC_input
```

## Verify mode switching behavior
```bash
ros2 topic echo /joy
ros2 topic echo /ESC_input
```
- Press button index 0 and confirm ESC_input switches source.
- Check whether ESC_input updates only when Joy messages arrive (expected from mode_switcher implementation).

## Verify camera and flags
```bash
ros2 topic echo /cam_data
ros2 topic echo /cam_flag
ros2 topic echo /net_flag
```

## Verify force chain continuity
```bash
ros2 topic echo /balloon_input
ros2 topic echo /forces
ros2 topic echo /ESC_balloon_input
```

## Verify sensor feedback chain
```bash
ros2 topic echo /barometer_data
ros2 topic echo /imu_data
ros2 topic echo /lidar_data
ros2 topic echo /sonar_data
```

## Detect stale commands
```bash
ros2 topic hz /ESC_input
ros2 topic delay /ESC_input
```
- If /ESC_input rate drops with stable /ESC_balloon_input and /ESC_Manual_input rates, inspect mode_switcher Joy-triggered publish dependency.

## Validate neutral behavior
```bash
ros2 topic echo /ESC_Manual_input
ros2 topic echo /ESC_input
```
- With sticks centered and no trigger, expect approximately neutral PWM near 1500 before esc_driver clamp.

# 11. Known unknowns
- joy_con internals (game_controller_node behavior, deadzones, repeat rates) are unclear from code because package joy source is outside this workspace.
- Final physical frame definitions and sign conventions for x/y/z/theta/phi/psy are partially inferred; full coordinate frame spec is unclear from code.
- inv_kine unit consistency for Euler angles is unclear from code (BNO085 publisher appears degree-based while dynamics use trig directly).
- old_cam Canny thresholds low_threshold/high_threshold are declared but not clearly initialized in inspected code.
- Some launch files reference executables that appear missing or outdated:
  - autonomous_launch.py references balloon_detect_cpp and controls.balloon_detect_control pathways inconsistent with current CMake/setup wiring.
- manual_control/manual_control/manual_bridge.py writes msg2.esc_pwm field that does not exist in EscInput.msg.
- controls/setup.py references controls.balloon_pi:main, but controls/controls/balloon_pi.py was not found in inspected tree.
- manual_control/setup.py references manual_control.manual_esc_control:main, source file not found in inspected tree.
- Runtime motor polarity/ESC calibration/arming details likely depend on hardware procedures in launch utility scripts and bench calibration, not fully encoded in main node logic.

# 12. Executive summary for debugging
- Actual autonomous pipeline in modern launch files:
  - old_cam publishes cam_data/cam_flag.
  - Balloon_pi turns camera/barometer error into balloon_input (z and psy channels).
  - inv_kine converts that command to generalized forces on forces.
  - force_to_ESC_input allocates forces to PWM and publishes ESC_balloon_input.
  - mode_switcher selects manual vs autonomous command and outputs ESC_input.
  - esc_driver clamps and writes GPIO PWM with Bluetooth safety gate.
- Actual manual pipeline:
  - joy_con -> joy_to_esc -> ESC_Manual_input -> mode_switcher -> ESC_input -> esc_driver.
- Most important tuning parameters/files:
  - Balloon_pi gains and goals in sensors_cpp/src/Balloon_pi.cpp and launch/updated_launch.py.
  - Dynamic model buoyancy/rho in sensors_cpp/src/inv_kine.cpp with launch overrides.
  - Allocation constants and geometry in sensors_cpp/src/force_to_ESC_input.cpp.
  - Hardware clamp/safety in controls/controls/esc_driver.py.
- Most likely adjustment points for successful balloon catching:
  - Balloon_pi gains (kpx/kpyu/kpyd/kix/kiy/kpb) and fallback behavior.
  - force_to_ESC_input branch sign/coefficient transitions near error zero crossing.
  - mode_switcher publish semantics (Joy-triggered forwarding and stale cache behavior).
  - old_cam color/line thresholds and detection mode switching behavior.
  - Sensor unit consistency (especially IMU angle units entering inv_kine).

## File inventory used for this report
- launch/updated_launch.py
- launch/cpp_auto_launch.py
- launch/autonomous_launch.py
- launch/bomber_launch.py
- launch/test_launch.py
- launch/drone_manual_launch.py
- launch/Rudolph_Launch.py
- controls/setup.py
- controls/package.xml
- controls/controls/mode_switcher.py
- controls/controls/esc_driver.py
- controls/controls/net_servo.py
- controls/controls/baro_control.py
- controls/controls/bomber_mux.py
- controls/controls/Bomber_Cntrl.py
- controls/controls/random_walk.py
- controls/controls/rudolph_mode_switcher.py
- manual_control/setup.py
- manual_control/package.xml
- manual_control/manual_control/joy_to_esc_input.py
- manual_control/manual_control/manual_bridge.py
- sensors/setup.py
- sensors/package.xml
- sensors/sensors/barometer.py
- sensors/sensors/BNO085.py
- sensors/sensors/BNO055.py
- sensors/sensors/Lidar.py
- sensors/sensors/Sonar.py
- sensors_cpp/CMakeLists.txt
- sensors_cpp/package.xml
- sensors_cpp/src/Balloon_pi.cpp
- sensors_cpp/src/inv_kine.cpp
- sensors_cpp/src/force_to_ESC_input.cpp
- sensors_cpp/src/old_cam.cpp
- sensors_cpp/src/Extremum_Seeking.cpp
- blimp_interfaces/msg/EscInput.msg
- blimp_interfaces/msg/CameraCoord.msg
- blimp_interfaces/msg/CartCoord.msg
- blimp_interfaces/msg/BaroData.msg
- blimp_interfaces/msg/LidarData.msg
- blimp_interfaces/msg/ImuData.msg
- blimp_interfaces/msg/Bool.msg
- blimp_interfaces/msg/UtcTime.msg
- blimp_interfaces/srv/Detection.srv
- blimp_interfaces/srv/GetCamera.srv
- blimp_interfaces/package.xml
- camera/setup.py
- camera/package.xml
- camera/camera/camera_test.py
- README.md
