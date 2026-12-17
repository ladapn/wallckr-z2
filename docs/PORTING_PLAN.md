# Porting plan: wallckr v1 → wallckr-z2

How the v1 firmware (https://github.com/ladapn/wallckr) gets ported to
`firmware/main`, as a sequence of PRs. `CLAUDE.md` has the background
(interfaces, scheduling decision, constants); this file is the order of work
and the decisions made along the way. Tick a step off when its PR merges.

## Layout

```
firmware/lib/     v1's target-independent folders, same names: Battery, Control,
                  Communication, IOStream, Motion, Robot, Sensing, Telemetry;
                  CMakeLists.txt builds them as a library apps and tests link
firmware/main/    the vehicle app: prj.conf, CMakeLists.txt, VERSION,
                  src/ with the Zephyr adapters and main.cpp
firmware/tests/   lib/: one Ztest suite per v1 test suite; main/: main's Zephyr
                  adapters on native_sim's emulated drivers; a fake
                  IRobotIOStream in common/
```

- Adapters keep v1's naming with `Zephyr` in place of `Arduino`
  (`ZephyrMotorController`, `ZephyrUltrasonicSensor`, ...).
- `lib/Communication/BLEJoystickDecoder.h` and its tests were copied in step 1
  and later removed (#53): wallckr-z2 talks to ovladacka and the Dabble app
  instead.
- `MotionCommandPacket` (packet ID 90 in `lib/Telemetry/RobotPackets.h`) was
  copied in step 1 and later removed: v1 never sent it, and ovladacka doesn't
  decode it.
- `lib/Control/TimeManager.h` and its test are not copied: the control thread
  replaces it (see "Scheduling" in `CLAUDE.md`).

## Steps

- [x] **1. `feat(lib): import v1's target-independent library`**
  - Commits:
    - verbatim copy of v1's portable folders;
    - reformat only;
    - `CMakeLists.txt`, building them as a library;
    - firmware version from Zephyr's `VERSION` file (see below);
    - the v1 suites rewritten against Ztest: battery, command decoder,
      robot packets, auto-steering, filter, regulator, robot;
    - a `west twister -p native_sim -T firmware/tests` CI job.
  - Library and tests land together: until `firmware/main` exists, the tests
    are the only thing that compiles `lib/` in CI.
- [x] **2. `feat(main): add the vehicle firmware skeleton`**
  - `prj.conf` (C++23, minimal libcpp, ETL, BT/NUS, GPIO, PWM, ADC), a `main.cpp`
    that only boots and logs, `VERSION`, and linking `lib/`.
  - CI: `main` joins the build matrix, and clang-tidy is extended to
    `firmware/lib`. This is the first board build that compiles `lib/`. Small
    behavior-neutral fixes clang-tidy asks for are accepted.
- [x] **3. `feat(main): add the motor and servo adapters`**
  - Motor (DRV8874): EN is PWM at 25 kHz with duty = |speed| / 255, PH sets the
    direction. Out-of-range speeds return `false`. `stop()` sets the duty to 0
    and leaves PH alone, as in v1. nFAULT is ignored, as v1 had nothing like it.
  - Servo: 0–180° maps to 544–2400 µs, as in bring-up and v1's Arduino `Servo`.
- [x] **4. `feat(main): add the ultrasonic distance adapter`**
  - Echo edges timestamped from the GPIO interrupt, as in bring-up, but the
    wait stops at ~12 ms (200 cm × 57 µs/cm). A timeout or missing echo
    reports 200 cm, as v1 did with NewPing's 0.
  - A falling edge arriving after the timeout must be ignored, so it can't
    complete the next ping.
  - The filtered reading uses `ExpFilter<int, 4>` inside the adapter, as v1's
    `ArduinoUltraSoundSensor` does.
  - As in NewPing, a ping also waits up to 5.8 ms for the echo to start. So
    three out-of-range sensors take ~36 ms of the 100 ms tick, and the
    theoretical worst case (every echo starting late, then running out of
    range) is ~52 ms.
- [x] **5. `feat(main): add the battery and current adapters`**
  - Battery: mV at the ADC pin (`adc_raw_to_millivolts_dt`), keeping v1's
    meaning so `Battery` works unchanged. `get_battery_voltage_adc()` now
    returns 12-bit raw values; only test stubs call it.
  - Current: pin mV × 20 / 33 (÷ 1.65 in integer maths).
- [x] **6. `feat(main): add the status LED adapter`**
  - Same logic as v1: STATE1/STATE2 show following/avoiding, ERR toggles on
    every battery warning (v1's 0.5 Hz blink). Polarity comes from the
    devicetree flags.
- [x] **7. `refactor(lib): use etl::array and etl::span for packets`**
  - Packet buffers become `etl::array`, and `serialize()` takes a
    fixed-size `etl::span<uint8_t, SERIALIZED_SIZE>`, so the compiler checks
    buffer sizes. That removes `RobotPrinter`'s `NOLINT`, its zero-size
    guard, and the null/size checks in each `serialize()`.
  - `IRobotIOStream::write(uint8_t*, size_t)` becomes
    `write(etl::span<const uint8_t>)`. This step comes before the NUS adapter
    so that adapter is written once, against the new interface.
  - `lib/` now depends on ETL (header-only and target-independent):
    `firmware/lib/CMakeLists.txt` links it and sets `ETL_NO_STL` publicly.
  - Behavior-neutral: the wire format and the unit tests' expected bytes
    stay the same.
- [x] **8. `feat(main): add the NUS command and telemetry stream`**
  - The NUS receive callback copies bytes into a mutex-guarded ring buffer
    and posts COMMAND; `available()`/`read()` drain it from the control thread.
  - `write()` queues packets in an MTU-sized buffer and `flush()` sends it as
    one notification; data is dropped while nobody is subscribed. With the
    247-byte ATT MTU `prj.conf` allows, a tick's telemetry (up to 46 bytes)
    leaves as one notification instead of three or four. ovladacka parses a
    byte stream, so packets may span notifications.
  - Since #35: `flush()` moves the data to a backlog that the system
    workqueue sends, so the control thread never waits for an ATT buffer
    (from any other thread the host waits without a timeout). A send that
    finds the pool full retries shortly; when the backlog is full, new
    telemetry is dropped.
  - Advertises as `wallckr`, the name v1 set with `AT NAME`.
- [x] **9. `feat(main): wire the robot and control thread`**
  - Builds the objects the way v1's `loop()` does, as locals of `main()`.
  - The main thread is the control thread, so no separate thread is created;
    its stack grows to 4 KB for the objects and the driver calls below them.
  - It waits on TICK (a 100 ms `k_timer`) or COMMAND. Every wake
    drains the command stream first. On TICK it runs
    `perform_automatic_action()`, plus `perform_status_check()` on ticks
    0, 10, 20, ..., so the first check runs at boot as in v1. Every wake ends
    with `apply_motion_command()` and the NUS stream's `flush()`.
  - Constants (see below).
  - If any adapter fails to initialize, `main()` logs which one and sleeps
    forever, so the robot doesn't run. It doesn't return, because callbacks
    already registered point at its objects.
  - First hardware check of the whole port: wall following and avoiding,
    ovladacka control (once step 10 is done), low-battery cutoff from a bench
    supply.
- [x] **10. ovladacka: connect over NUS** (in
  [ladapn/ovladacka](https://github.com/ladapn/ovladacka))
  - ovladacka writes commands to and subscribes to the same characteristic,
    HM-10 style. NUS splits them: commands go to RX (`6E400002-...`),
    telemetry comes as notifications on TX (`6E400003-...`).
  - `connection.json` takes either `char_uuid` (HM-10, v1) or `rx_char_uuid`
    and `tx_char_uuid` (NUS, wallckr-z2), so v1 can still be driven.
  - The robot is found by scanning for its name (`wallckr`, the same on v1
    and wallckr-z2); a configured address is optional and used when given.
    The firmware has no settings storage, so if the BlueNRG-2 has no public
    address, Zephyr picks a new random static address on every boot.
  - Without it, ovladacka can't control wallckr-z2, so step 9's ovladacka
    check waits for it.

Steps 3–6 and 8 add one adapter each, as separate PRs for easier review.
None of them can be checked on hardware until step 9 wires them in.

## Decisions

- **Battery thresholds** are in mV at the ADC pin, and the divider changed from
  ÷16 to ÷5:
  - cutoff: 900 mV/cell × 8 cells / 5 = 1440 mV;
  - hysteresis: 160 mV, which keeps v1's 800 mV at the pack (v1's 50 mV × 16).
- **Steering:** P regulator, gain 5, setpoint 25 cm, dead band 2 cm, limits
  +45/−30; servo and speed constants in `MotionConstants.h` unchanged until
  they're checked on hardware.
- **Firmware version:** v1 sent the git short hash (`GIT_REV`, from
  `git_rev_macro.py`) as `StatusPacket::version_ID`. wallckr-z2 uses Zephyr's
  application `VERSION` file instead: the library's `CMakeLists.txt` passes the build's
  `APPVERSION` (`0xMMmmppTT`: major, minor, patch, tweak) to `lib/` as a
  compile definition, so `lib/` still includes no Zephyr headers. Builds
  without a `VERSION` file (the tests) get 0. ovladacka shows this field, so
  it needs to read it as a version rather than a hash.
- **Command draining:** `OvladackaParser` handles at most 10 characters per
  call. That was harmless when v1 called it on every loop pass; with an
  event-driven thread, leftover bytes would wait for the next tick. So the
  thread calls `check_external_command()` until the stream is empty.
- **Dabble gamepad** (not a v1 feature): the Dabble phone app's Gamepad
  screen drives the robot as well as ovladacka. The app connects over NUS
  like ovladacka, so both parsers read the same stream
  (`ExternalCommandDecoder` gives every byte to each). Buttons map to
  ovladacka's commands: d-pad up/down = speed ±, left/right = steer, △ =
  center steering, ○ = automatic on/off, ✕ and □ = stop. A press is a
  command; holding a button doesn't repeat it. In the joystick and
  accelerometer modes the buttons still count, but the stick and the tilt
  are ignored. `DabbleParser` answers the app's
  board-ID request as Dabble's ESP32 library does for a board it doesn't
  know. Telemetry still goes out in ovladacka's format.
  - Not done: resetting the parsers when a new connection starts. Bytes
    left over from a cut connection, or lost to an RX overflow, can carry a
    parser's state into the next one: after a stick byte `0x3a` (`:`),
    ovladacka loses its next command; in the middle of a Gamepad frame,
    the next board-ID request can be read as the rest of that frame, giving
    a stray d-pad press and no reply. Both need a frame cut short, which a
    single GATT write normally isn't, so this isn't worth a reset path
    from the Bluetooth callbacks to the control thread.
- **Kept from v1 as is:**
  - after a battery cutoff, `Motion` and `Sensing` stay disabled until reset,
    even if the voltage recovers;
  - telemetry is sent from the first tick; with no connection it's dropped.

## After the port

These are the next steps once the port is done, not part of it:

- closed-loop speed control using the encoder (see `docs/MOTOR_CONTROL_PLAN.md`);
- motor driver fault handling (DRV8874 nFAULT on PB9: overcurrent,
  overtemperature, undervoltage): log it, show it on the ERR LED and/or report
  it in telemetry;
- button behavior (mode switching, calibration, debug);
- the spare J5 sensor;
- BLE pairing and encryption;
- a modern C++ sweep of `firmware/lib` and the adapters, done in one pass
  rather than one finding at a time:
  - survey: clang-tidy with a wide check set (`modernize`, `readability`,
    `cppcoreguidelines`, `misc`, `performance`, `bugprone`), including the
    header-only files, plus a manual pass for what it doesn't flag: plain
    `const` constants in headers such as `MotionConstants.h` (namespace,
    `constexpr`), `unsigned long` where a fixed-width type fits, trailing
    `{ };` after function bodies;
  - decide per category whether to adopt it or skip it as a policy choice
    (e.g. reference data members holding dependencies are the design);
  - one category per PR, adding each adopted check to `.clang-tidy` so CI
    keeps it fixed.
