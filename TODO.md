# To do

## Fine-tune slow wheel starts

The car drives fine as it is. This makes slow moves smoother. Code:
`pi/daro_ros2_ws/src/daro_actuation/daro_actuation/wheel_speed_control.py`,
settings: `pi/daro_ros2_ws/src/daro_bringup/config/twist_to_drv.yaml`.

Stand test on 2026-12-31, wheels off the ground. Highest speed as a share of the
request, left / right wheel:

| Move | Steady push (first version) | Short pushes (current) |
|---|---|---|
| Forward 0.1 m/s | 186% / 251%, right stalled | **210%** / 122% |
| Forward 0.3 m/s | 108% / 113% | 125% / 126% |
| Back 0.3 m/s | 113% / 111% | 132% / 130% |
| Turn left 1 rad/s | 203% / 199% | 138% / 126% |
| Turn right 1 rad/s | 201% / 172% | 131% / 123% |

- [ ] **Left wheel jumps at 0.1 m/s, then nearly stops.** It had just begun to turn
      when the second starting push arrived. Idea: in the starting block, only begin
      another push if the measured speed is still below about 0.1 rad/s.
- [ ] **Slow moves run 10-30% fast for 1-2 s.** The power guess is too high at low
      speed: about 7% power holds 2.5 rad/s and 24% holds 6.9 rad/s, but the settings
      give 12% and 25%. Try `ff_static: 0.02`, `ff_per_rad_s: 0.033`, `kp: 0.045`,
      `ki: 0.08`, and don't build up `_integral` while the target is still ramping up.

Tried together against simulated motors only: a little less overshoot and mostly faster
settling. Very stiff wheels still stalled about as often as now. Not tried on the car.
The simulated motor did not reproduce the left wheel's second-push jump, so check that
one on the stand.

Tune on the floor before spending long on this: the wheels will need more power there,
and overshoot should be smaller.
