# Provenance

Written for `ecolo-av` on 2026-12-01 (Ben Woodhead). New Rust, no code copied. Its rules
follow stock `teleop_twist_joy` (Clearpath Robotics, BSD-3-Clause), read in
`vendor/ros2-src/ecosystem/teleop_twist_joy/src/teleop_twist_joy.cpp` (2.6.5, Jazzy), so
it is a drop-in under the same node name and yaml:

| Rule | From teleop_twist_joy |
|---|---|
| a command for each Joy message while the deadman is held | `joyCallback` |
| one zero on release, also before the first press (`sent_disable_msg` starts false) | `joyCallback` |
| a missing axis or a `-1` axis reads 0 | `getVal` |
| `inverted_reverse` | `fillCmdVelMsg`: the turn rate's sign flipped backing up; here the angle's, to the same wheels |
| the parameter names and defaults | the constructor |

## Where it differs

| Ours | Stock |
|---|---|
| the steering stick is the wheels' angle, and a car command beside each twist | a turn rate |
| `require_enable_button: false`, a negative `enable_button` and `publish_stamped_twist: false` are refused | allowed |
| turbo drives only with the deadman held too | turbo alone drives |
| an axis past ±1 is cut to ±1; NaN is 0 | passed through |
| `scale_angular.*`, `axis_linear.y/z`, `axis_angular.pitch/roll` not read | read |

Credited in `docs/acknowledgements.md` (teleop_twist_joy's row).
