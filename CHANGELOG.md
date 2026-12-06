# Changelog
* The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/)
* This project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html)
* Only publicly released versions (and work in progress) will be tracked
* Meaningful documentation starts with release v1.3.2

## [Unreleased]

## [1.4.0] 2026-12-06
### Added
- Expanded BLE GATT configuration service (`2079cd72-...`) with `BT_GATT_CUD` user descriptions:
  - `DEVID` (`READ | WRITE | WRITE_WITHOUT_RESP`) with ATT error validation
  - `Role` (`0=None`, `1=Front`, `2=Rear`)
  - Separate `Alarm Low` and `Alarm High` (`uint16` LE hPa, `0xFFFF` = disabled)
  - Per-sensor `Pressure Offset` (`int16` LE hPa, `-500..+500`) persisted in NVS
  - Configurable `ANT+ TX Power` (`0..4`, default `4` = `+4 dBm`) persisted in NVS
  - Read-only UTF-8 `Diagnostics` (raw & compensated pressure, temperature, smoothed voltage, FXTH87 flags, FW version, uptime)
- Hardware watchdog (`60 s` timeout, paused in sleep and SWD debug)
- Universal SV + TL `2249` FXTH87 support: automatic `INT` (`P0.22`) polarity detection (active-LOW / active-HIGH) and `INT`-based inactivity sleep/wakeup when `WAKE` (`P0.25`) is unused
- Dedicated workqueue for bit-bang SPI reception (`spim_work_q`)
- 8-sample moving average filter on battery voltage (`voltage_mv`)
- Local pure-C host unit tests (`tests/unit`)

### Changed
- Replaced 1 Hz `wake_pin` polling with GPIOTE PORT edge interrupt (`sense-edge-mask`) + 500 ms debounce
- Disconnected SPI pins (`CLK`, `MISO`, `/INT`) prior to `sys_poweroff()` to prevent leakage
- Disabled unused `CONFIG_BT_SMP`, `CONFIG_LOG_BACKEND_BLE`, and production `SEGGER RTT` logging (moved to optional `debug.conf` overlay)
- Default ANT+ TX power increased to `+4 dBm`
- Spaced ANT+ Common Pages 80/81/82 to 1 rotating page every 65 messages
- Enabled `CONFIG_RESET_ON_FATAL_ERROR=y`

### Fixed
- Rejected all-`0x00` and all-`0xFF` FXTH87 SPI frames and out-of-range temperature/voltage/pressure readings
- Replaced float/unaligned SPI pressure decoding with rounded big-endian integer math and `int32_t` ambient compensation
- Fixed `SENSOR_FLAG_UNDERVOLTAGE` macro and integrated it into ANT+ Page 82 battery status
- Blocked `poweroff()` while BLE advertising/connection or MCUmgr DFU is active, and cleanly closed ANT/BLE before `sys_poweroff()`
- Deferred NVS writes out of ANT+ Page 16 callback via `k_work`, persisted Page 16 reset, evaluated low/high alarms independently, and immediately refreshed Page 1 on config updates
- Fixed Page 70 / `message_counter` overshoot, Page 16 enum bitfield portability, Page 81 SW version encoding (`MAJOR*10+MINOR` / `PATCHLEVEL`), and concurrent access to `tpms` and `retained`
- Defensive fixes in `spi.c`, `settings.c`, `bluetooth.c`, `common.c`, `main.c`, and `ant_tpms.c`
- Pinned `retained` state to a reserved 64-byte window at the top of SRAM (`0x2000FFC0..0x2000FFFF`) so MCUboot never overwrites boot/uptime counters across resets

## [1.3.3] 2026-05-16
### Added
- Data page 1
  - Sensor role (front/rear)
  - Sensor-side high/low pressure alarm; if thresholds configured
- Data page 16; full page for bi-directional configuration exchange
  - Alarm thresholds and role are stored persistently
  - Ambient pressure offset is stored in RAM only to limit flash wear
- Common page 70 (request data pages) support [issue #8]
- Changes to page 1 and addition of data pages 16 and 70 support add Karoo support [issue #6]

### Changed
- Software version reporting on common page 82
- OTA firmware update resets boot counter to 0
- Bluetooth enabled first boot after OTA DFU
- Removed leading "SKS" from Bluetooth device name; now "AIRSPY Community" only

### Fixed
- OTA DFU image validation/confirmation; going forward, for future updates on top of this (and future) firmware version
- Uninitialized memory in data page 1 [issue #7]

## [1.2.3] 2026-05-16
### Changed
- Pressure calibration curve fitting

### Fixed
- NUS (Nordic UART Service) logging backend; was accidentally disabled in last release


## [1.1.0] 2025-02-22
### Added
- Storage Partition
- BLE Service to persistently change ANT device ID

### Changed
- Changed flash partition layout
- Versioning scheme bumped to major 1, to make versions distinguishable on ANT displays: ANT common page 82 does not have enough resolution for patch versions

### Removed
- Compatibility for OTA DFU from older versions than this one due to flash layout differences


## [0.1.39] 2025-02-18 [YANKED]

## [0.1.32] 2025-02-11 [YANKED]
