# Physical experiment setup

This directory documents the indoor Ackermann vehicle platform prepared for BRS experiments. The laboratory supplied the equipment and parameter settings below. Physical trials, measured tracking records, and the demonstration video will be added after acquisition. No simulation record is presented as a physical measurement.

The platform is a small Ackermann mobile robot, not a geometrically scaled replica of the mining truck. Its dimensions and limits are separate from the 100-task simulation benchmark. `supplied_settings.json` preserves the supplied values and distinguishes reference-trajectory limits, feedback command limits, and parameters still to be completed. It is documentation, not an executable planner configuration.

## Platform and geometry

| Item | Setting |
|---|---|
| Indoor floor and frame | Level grey rubber-like surface; x = 0–2.5 m, y = 0–4.5 m |
| Body length / width / height | 0.211 / 0.191 / 0.065 m |
| Wheelbase | 0.143 m |
| Front / rear overhang | 0.036 / 0.032 m |
| Rear axle to front / rear of body | 0.179 / 0.032 m |
| Tire diameter / width | 0.06345 / 0.0195 m |
| Obstacle footprint | 0.17 × 0.17 m square |
| Obstacle tracking | Four markers per box: one central, three asymmetric; box-centered frame aligned with its edges |
| Vehicle hardware | Drive motor, front steering servo, encoders, OLED, rechargeable lithium battery |

## Planning and tracking limits

| Quantity | Planned reference | Feedback command limit |
|---|---:|---:|
| Forward speed | 0.25 m/s | 0.26 m/s |
| Reverse speed magnitude | 0.20 m/s | 0.21 m/s |
| Acceleration magnitude | 0.10 m/s² | 0.15 m/s² for speed increase |
| Braking magnitude | 0.10 m/s² | 0.25 m/s² |
| Front steering angle magnitude | 0.3491 rad | 0.60 rad |
| Front steering rate magnitude | 0.30 rad/s | 0.45 rad/s |

The reference minimum rear-axle turning radius is approximately 0.393 m. The steering-rate limit is a derivative of front steering angle with respect to time, not vehicle yaw rate. Feedback commands have separate saturation values. Every tested planner must use the same reference limits and the same tracking controller; the reported measured responses determine actual tracking and limit compliance.

## Computing and communication

The planning/control host has an AMD Ryzen 9 8945HX processor (16 physical cores, 32 threads), 32 GB RAM, and an NVIDIA RTX 5060 Laptop GPU. The reported host is 64-bit Windows 11 with Ubuntu 20.04.6 LTS deployed; the deployment mode remains to be recorded. Software includes ROS Noetic, C++, GCC 9.4.0, CMake 3.16.3, and RViz. The supplied lab environment also lists CasADi 3.8.1+ and Ipopt 3.14.20; use of these packages by an actual trial will be recorded separately.

Ten NOKOV infrared cameras connect through a PoE switch to a localization computer running XINGYING. Vehicle and obstacle poses are transmitted by VRPN on port 3883, with a 100 Hz client update setting. The host uses a USB-TTL interface and CC2530 ZigBee radio; the vehicle receives UART commands. The supplied serial settings are `/dev/ttyUSB0` and 57600 bit/s.

The onboard controller is an Arduino Uno R3 with an ATmega328P (8-bit AVR, 16 MHz, 32 KB Flash, 2 KB SRAM, 1 KB EEPROM). It handles command parsing, encoder acquisition, motor feedback, steering-servo output, and status display at 100 Hz.

## Tracking controller

A common 10 Hz timer drives lateral pure pursuit and longitudinal reference-speed feedforward with longitudinal-position-error proportional-integral feedback. The pure-pursuit settings are a 0.10–0.15 m base lookahead, a speed coefficient of 0.8 s, and a scale of 1.2, yielding an effective 0.12–0.18 m range. The terminal virtual lookahead extension is at most 0.12 m. The exact deployed clamp/scale formula will accompany the controller code.

Longitudinal gains are feedforward 1.0, proportional 2.5, and integral 0.15. The position-error integral is limited to ±0.15 m·s. The minimum effective-motion-speed parameter is 0.03 m/s. Command saturations appear in the table above.

## Protection settings

| Condition | Setting |
|---|---:|
| Vehicle / obstacle pose timeout | 0.25 / 0.50 s |
| Adjacent pose position jump | 0.50 m |
| Lateral / heading tracking-error limit | 0.25 m / 1.05 rad |
| Maximum projection distance to current segment | 0.30 m |
| Host command-monitor period / timeout | 0.05 / 0.30 s |
| Tracking startup timeout | 3 s |
| Progress-stagnation window / minimum progress | 4 s / 0.01 m |
| Maximum tracking duration | 2 × reference duration + 15 s |

The host command monitor sends zero speed and zero steering upon stale/non-finite commands or an emergency-stop signal. This is a host-side function; the supplied material does not establish an independent onboard wireless-loss stop.

## Planned comparison and evidence

The primary paired comparison is BRS versus `CC-A*`: both use continuous-curvature geometry and common trajectory timing. Identical scenes, start/goal poses, reference limits, tracking control, planning deadlines, and trial counts are required. A supplementary `HA*` demonstration can show stationary steering at curvature changes. Its stops and steering times must be executed under the same constraints; differences between different complete paths are not attributed solely to curvature continuity. `HA*+LIOM` can be added if an optimization-based physical reference is desired.

Record every attempted trial, including unsuccessful runs. Retain the trajectory before execution, scene geometry, complete parameter snapshot, planner source revision, seed where relevant, and planning time. The CSV files are header-only acquisition templates, not measured data. Reference and observed poses must refer to the rear-axle center in the same frame and use synchronized timestamps. Project tracking errors onto the active gear segment; do not jump across overlapping parts of a path. Heading errors are wrapped to [−π, π].

Summaries should report completion counts, measured execution duration, additional internal stops, RMS/maximum lateral and heading errors, and terminal position/heading errors. Start/end rest states are excluded from additional-stop counts; a combined shift/steering stop is one event. Define measured stop thresholds before collection. Steering command and measured steering angle are separate signals. If no steering-angle sensor is present, plot commands with that label and leave measured-angle fields unavailable.

A compact manuscript figure can combine the actual testbed photograph, reference/measured trajectories, and speed/steering responses. Dimensions and obstacle boundaries belong on the scene panel. Detailed parameters and complete trial logs remain in this directory; the video link will be recorded here when available.

## Values to finalize for execution

Complete the null entries in `supplied_settings.json`: physical collision buffers, final reverse-straight distance, checking/timing resolution, rear-axle frame calibration, lateral-acceleration bound, stationary steering and shift protocol, measured arrival tolerances, physical planner settings, repetitions, and video URL. In particular, do not copy the large truck's 0.5 m buffers or 12.54 m terminal segment onto this platform.
