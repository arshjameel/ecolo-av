# Car day: the dated records

Moved from [Car day](../car-day.md) on 18 Nov (TODO 172: shorter pages), word for word, so
that page stays the steps.

### `pixi run car-day-check` on Ben's Mac, 24 Oct

After step 4, before steps 1, 5 and 6: so the repo, the build and the kit are its 3
missing, and Cyclone a reminder. (The repo line's advice is today's wording.) No secrets: the Keychain is only asked whether each
entry exists (on a laptop without them, the vault holds them).

```text
Car day: is /Users/ben/Code/ecolo-av ready? (car-day.md)

  MISSING  repo         main at 54304074 has commits GitHub hasn't
                        -> pixi run test, then move them to a branch and open a pull request (CONTRIBUTING.md)
  MISSING  build        ros/ changed since the last build (24 Oct 15:06)
                        -> pixi run build
  MISSING  car kit      made 2026-10-20 13:54; its code is 37a7b549, main is 54304074
                        -> pixi run car-kit
  REMIND   USB stick    no stick with car-kit/ plugged in
                        -> cp -R car-kit /Volumes/<stick>/
  OK       model        models/rf-detr-nano.pth (366 MB): the detector (RF-DETR Nano): the Orin builds its engine from it
  OK       model        models/yolo11n.pt (6 MB): the YOLO fallback (detector:=yolo)
  OK       model        models/rf-detr-nano.onnx (108 MB): the Orin's engine needs only TensorRT from it (trtexec)
  OK       MediaMTX     vendor/mediamtx (to test a stream on the laptop)
  OK       ESP32 tools  Xtensa Rust, espflash (vendor/esp, vendor/cargo-tools)
  OK       ESP32 Rust   v2 and v1 built 24 Oct 2026 15:47, in car-day/esp32/
  OK       ESP32 QEMU   esp qemu-check passed 24 Oct 2026 15:47: brakes when the heartbeat stops
  OK       ESP32 C++    the 2025-26 C++ builds (the way back), 24 Oct 2026 15:47
  REMIND   ESP32 C++    secrets.h has the placeholders: a C++ built again can't join the WiFi; the backup (session 6) restores it all
                        -> firmware/legacy/aav_umod_esp32/src/secrets.h: the WiFi from the team, typed in, never committed
  OK       layouts      driving (20 topics), map (3 topics), sensors-health (6 topics); checked live at the car (session 8)
  OK       Lichtblick   /Applications/Lichtblick.app
  OK       docs PDF     docs/html/aav-docs.pdf, built 24 Oct 15:48
  REMIND   Cyclone      Cyclone DDS uses one network card: name the car's (the dongle) in ~/.config/aav/cyclonedds-car.xml
                        -> car-day.md, session 0
  OK       logins       7 of 7 in the Keychain: aav-cam2, aav-cortex, aav-jetson, aav-desktop, aav-localization, aav-cam1, aav-qnxpi
  OK       SSH key      ~/.ssh/id_ed25519.pub
  OK       disk         275 GB free for bags
  REMIND   sheet        print measure-the-car.md (2 copies) and a pen
                        -> session 2
  REMIND   kit bag      stands, the RC transmitter, the e-stop, tape, plumb line, 4 scales, blocks, multimeter, dongle, cable
                        -> car-day.md, "What to bring"
  REMIND   questions    the hardware lead is coming? H1-H8 need them
                        -> session 3

14 OK, 3 missing, 6 to tick by hand.
```

## Where this stood (14 Nov)

Moved from car-day.md on 3 Dec.

!!! note "Where this stands (checked 14 Nov)"
    This runbook has **not been run end to end**, and no step here carries a signature.
    What the records say was done on the car:

    | When | What | Record |
    |---|---|---|
    | 16, 21 Oct | read-only audits | [16 Oct](audit-2026-10-16-car.md), [21 Oct](audit-2026-10-21-car.md) |
    | 6 Nov | drove the 2025-26 stack as is; nothing flashed ([Car evening](car-evening.md)) | [6 Nov](audit-2026-11-06-car.md) |
    | 9 Nov | a car day was planned ([Rolling out](rollout.md)) | **none in the repo** |
    | by 11 Nov | our kit on the localization Pi; its first install broke on `aav_hud` (PR #28) | [14 Nov review](audit-2026-11-14-review.md), section 5 |
    | 13 Nov | the car drove "with only the localization update installed"; the full suite isn't on it | `history/messages-2026-11-13.md` |

    So A2's backups, A7b, A8 (the Rust ESP32) and Day B are still to do, by the records.
    **Which page when:** this one for a whole day at the car, in order;
    [Rolling out](rollout.md) for the short version and for a newer version later;
    [Car setup](../car-setup.md) for one computer; [Car install](../car-install.md) for what the
    kit is and how to undo it.


**The ESP32 and the Motor Pi, on one page:** [Flash the ESP32, upgrade the Motor Pi](../esp32-motor-pi-runbook.md) (Senura's runbook, 17 Nov).


## The Rust nodes and their Python twins (as on 22 Nov)

Moved from car-day.md on 3 Dec.

Since 16 Nov (Ben) four nodes run in **Rust** on the car by default; since 17 Nov six. Since
20 and 22 Nov most have no Python twin left (below: "none"); only the ESP32's bridge, `rc_driver` and `camera_stream` stay one switch away. Check this each time you start `car.launch.py`.

| Node | Rust package (default) | Fall back to Python |
|---|---|---|
| ego + look_ahead | `aav_ego_rs` | none: the Python removed 22 Nov (`save/python-fallbacks-1`) |
| behaviour (with `behaviour:=true`) | `aav_behaviour_rs` | none: the Python removed 20 Nov (`save/python-behaviour`) |
| sensor watchdog | `aav_watchdog_rs` | none: the Python removed 20 Nov (`save/python-safety-nodes`) |
| localization_health | `aav_localization_health_rs` | none: the Python removed 20 Nov (`save/python-localization-health`) |
| lidar_scan (the flat scan) | `aav_lidar_rs` | none: the Python removed 22 Nov (`save/python-fallbacks-1`) |
| things (with `things:=true`) | `aav_things_rs` | none: the Python removed 20 Nov (`save/python-things`) |
| sensor mux + output mux (the ESP32's heartbeat; the Motor Pi alone too) | `aav_io_mux_rs` | none: the Python removed 22 Nov (`save/python-fallbacks-1`) |
| legacy_uart_bridge (the ESP32's UART, on the Motor Pi) | `aav_legacy_rs` | `legacy_impl:=python` |
| rc_driver (beside the bridge) | `aav_rc_rs` | `rc_impl:=python` |
| lane_finder (with the `lane` part; since 18 Nov) | `aav_lane_finder_rs` | none: the Python removed 22 Nov (`save/python-fallbacks-1`) |
| joy_alive (the joystick's check, wherever teleop runs) | `aav_joy_alive_rs` | none: the Python removed 20 Nov (`save/python-safety-nodes`) |
| stop_sign_watcher (the stop_signs part, next to the mux) | `aav_stop_sign_rs` | none: the Python removed 22 Nov (`save/python-fallbacks-1`) |
| camera_stream (the camera_stream part, only with `detector: none` in `orin.yaml`: RF-DETR runs in the Python one; since 18 Nov) | `aav_camera_stream_rs` | `camera_stream_impl:=python` |
