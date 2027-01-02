# To do

## Check the smoother wheel starts on the car

Starts were reworked in simulation on 2027-01-01: smaller steps up, and the power a floor
needs is remembered (`LEARNING.md`, section 16, example 10). Code:
`pi/daro_ros2_ws/src/daro_actuation/daro_actuation/wheel_speed_control.py`,
settings: `pi/daro_ros2_ws/src/daro_bringup/config/twist_to_drv.yaml`.

- [ ] **Stand:** forward 0.1 and 0.3 m/s, and a turn each way. Before the change, the
      highest speed was 122-210% of the request at 0.1 m/s and about 125% at 0.3 m/s.
- [ ] **Carpet:** start, stop, start again. The second start should be quicker, with no lurch.
- [ ] **If it still jumps:** the power guess is high at low speed. About 7% power holds
      2.5 rad/s and 24% holds 6.9 rad/s, but the settings give 12% and 25%. Try
      `ff_static: 0.02`, `ff_per_rad_s: 0.033`.
- [ ] **Later:** have the ESP32 report wheel speed more than 10 times a second. The
      controller would notice movement sooner, and every start would improve.
