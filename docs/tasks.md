# Lightweight Kanban

## How to use

1) Write new tasks as S.M.A.R.T-ish goals + changes/artifacts.
2) Classify them either into [Next](#next) (highest priority) or [Backlog](#backlog) (unordered, lower priority).
3) Move tasks to [In Progress](#in-progress) when I start working on them.
4) Move tasks to [Done](#done) when I finish them.
5) When [Next](#next) is empty, move some tasks from [Backlog](#backlog) to [Next](#next), prioritizing them.

Other rules:

- In progress: 1-2 tasks max, avoid multistasking.
- Next: 2-3 tasks max, keep it focused.
- Backlog and Done: unlimited.
- Task duration: break down big tasks into smaller ones, 1-2 days max each.
- History: create PRs and separate branches for non-trivial tasks, self-review them and merge directly to main.
- Main: working code. No development branch to keep it simple.

---------------

## Tasks

### In Progress

### Next

### Backlog

- Assemble second prototype electronics and verify correct operation.
- Assemble second prototype case.
- Refine protocol for stationary capturing: multiple captures on each pose, longer durations, randomized, order of poses and temperature conditions, separate data for validation, etc. Goal: estimate Kalman filter parameters better.
- Refine protocol for exercise capturing: long stationary periods at the beginning, well-separated reps, mandatory video recording, separate data for validation. Goal: prepare data for evaluating repetition detection algorithms.
- Capture new stationary and simple rotations data with the second prototype.
- Capture new exercise data with the second prototype.
- Fine-tune Kalman filter parameters and evaluate their performance on the new captured data. Address pending TODOs.
- Implement a repetition detection algorithm on a jupyter notebook and evaluate it on real captures, comparing it against video references.
- Fine tune BLE transmission parameters, pipe sizes, and task priorities/ISR behaviors, and other relevant system parameters to optimize for throughput after completing basic signal processing pipeline on device. Consider low passing + decimation in case the radio can't keep up.
- Define BLE packet format explicitly to support multiple types. Write some form of encoder on the device and a decoder on the ble python client.
- Perform spectral analysis to diagnose aliasing. Provide a recommendation of minimum sampling frequency.
- Read EPS-IDF docs (<https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/ble/index.html#security>) and add basic security to BLE class.
- Create hardware-in-the-loop tests sending commands to the device through serial and verifying readings transmitted through BLE.
- Avoid dynamic memory allocation to better address memory usage on the device.
- Generate linker map file to address ways to reduce code size on the device.
- Try out ways to reduce power comsumption on the device: microcontroller sleep, turning off IMU sensor, reducing processor frequency, configure unused IO lines, etc.
- Address whether I could store samples on unused flash memory on the device.
- Review if error macros work with variable arguments.

### Done

- Rework Logger for less overhead and usefulness: remove atomic sequence number from `Logger` and allow multiple loggers and tags. PR: <https://github.com/FedericoPacheco/gym-imu/pull/1>
- Implement singleton pattern on `MPU6050Sensor`, matching `BLE`'s pattern. Protect both against races. PR: <https://github.com/FedericoPacheco/gym-imu/pull/2>
- Document overall system architecture with C4 and PlantUML: context, containers, components. PR: <https://github.com/FedericoPacheco/gym-imu/pull/3>
- Create basic README for the project: summary, architecture, physical device, next steps, etc. PR: <https://github.com/FedericoPacheco/gym-imu/pull/3>
- Rework Logger for more flexibility: create a `Logger` interface and inherit from the current class renaming it to `UARTLogger`/`SerialLogger`. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Create test seams for C-interfaces: FreeRTOS, ESP-IDF, NimBLE. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Create test seams for C++ interfaces: I2C, MPU. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Create NotificationRunner interface, FreeRTOSNotificationRunner and DeterministicNotificationRunner implementations to simplify testing with multiple FreeRTOS tasks, notifications and ISRs. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Create LoopRunner interface, FreeRTOSLoopRunner and DeterministicLoopRunner implementations to simplify testing with multiple FreeRTOS tasks that run freely. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Replace all device libraries imports with ports and runners. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Create host unit tests for MPU's initialization logic. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Create host unit tests MPU's readTask logic. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Create host unit tests for BLE's initialization logic. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Create host unit tests for BLE's transmitTask logic. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Rename RETURN_..._ON_ERROR macros to RETURN_..._ON_ESP_ERROR. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Document testing strategy on README.md. PR: <https://github.com/FedericoPacheco/gym-imu/pull/4>
- Solder components into perfboard.
- Write BOM (bill of materials) for the device.
- Figure out how to make a case for the device by 3D printing.
- Design case for device.
- Figure out how to work around not finding heat-set inserts locally, and buy needed materials.
- Figure out where to get a strap.
- Figure out where to 3d print the case and get it printed.
- Attempt to correct first iteration case design mistakes with the drill, sandpaper and glue.
- Assemble first iteration of the prototype with case and strap.
- Buy additional tooling for second iteration: manual drill, tweezer set, screwdrivers, calipers, heat-set inserts + soldering iron tip to install them.  
- Update tools and BOM.
- Update prototype photos with case and strap.
- Write down first iteration learnings and improvements for second iteration.
- Write (relatively minimal) physical assembly instructions.
- Create python script to receive exercise execution data through BLE, display basic real-time graphs, and save it to a file for later analysis.
- Perform six-position test (statiationary measurements + statistical analysis + offline corrections computation) to later correct bias, scale and axis misalignment on the device.
- Implement first step of the transformer filter: correct bias, scale and axis misalignment.
- Get raw, real world data from gym exercises: pull ups, dips, 90° push ups.
- Perform simple analysis of sampling jitter on recorded data. Provide a recomendation to fix samples timestamps (e.g. estimation, sequence numbers, etc.) and fix already recorded data if possible. Result: dirac-delta-like distribution (almost constant processing time), with a small amount of samples possibly lost. Simplest solution is to use sequence numbers and detect losses with non-consecutive samples, then later at most interpolate lost samples if needed.
- Fix `MPU6050Sensor` timestamps. Currently, each sample stores dequeue time instead of the acquisition time (wrong, and worse on batch reads).
- Familiarize myself with scipy's signal processing capabilities.
- Evaluate on a jupyter notebook low-pass filters candidates on real captures.
- Implement on a jupyter notebook simple sensor fusion for the orientation via a complementary filter and evaluate it on real captures.
- Implement on a jupyter notebook a simple gravity removal strategy with Euler angles and rotation matrices and evaluate it on real captures.
- Compare a small set of integration methods/ODE solving methods for velocity estimation, trading off accuracy and computational cost/time.
- Analyze velocity estimation for stationary, simple rotations and real exercise captures. Compare drift-control strategies (e.g. detrending, zero velocity update on stationary periods) against raw integration.
- Validate the complete signal processing pipeline. Document errors and limitations. Use external video references.
- On the existing calibration notebook, implement online gyro bias corrections and compare against the offline calibration results.
- Reduce residual acceleration on stationary captures after calibration by improving the affine transformation matrix and optionally adding online bias correction after gravity removal.  
- Implement simple and fast noise-reduction/low-pass filter on acceleration to improve velocity estimation.
- Evaluate and implement additional low/moderate effort interventions to improve velocity estimation.
- Evaluate and implement refinements for orientation estimation.
- Update README.md with new information about the signal processing pipeline.
- Create utility to make assertions on complete time series, using output .csv files from the offline analysis notebooks.
- Update calibration implementation on the device and test for performance.
- Implement noise reduction on the device and test for performance.
- Implement complementary filter on the device and test for performance.
- Implement gravity removal strategy on the device and test for performance.
- Attempt to improve complementary filter (Euler kinematical equations, handling gimbal lock, better orientation branch choosing, etc).
- Choose new orientation filter (Mahony, Madgwick, etc.) to overcome complementary filter limitations and write ADR with rationale.
- Implement Mahony filter on jupyter notebook and review gravity removal results.
- Implement writing to csv file with quaternion orientation.
- Improve stationary detection with stationary window and robust statistics.
- Evaluate and document repetition detection strategies.  
- Review velocity jupyter notebook documentation and zero velocity updates for possible improvements.
- Update readme's signal processing section and merge branch.
- Make decision about buying a new IMU sensor (e.g. BMI270, ICM-42688-P, ISM330DHCX, BMI323, BNO085, ICM-20948).
- Make decision about buying a new microcontroller (e.g. ESP32 s3).
- Organize docs/misc folder. Separate books, slides, papers into different folders. Update references (jupyter notebooks, ADRs).
- Organize online-sources.md file.
- Add titles to all links referenced in jupyter notebooks.
- Identify saved captures as coming from the mpu6050 sensor, either in the filename or via a subfolder. Update references and capture notebooks.
- Remove unnecessary code from the signal subfolder (e.g. IMUSampleTimeSeriesPlotter python class).
- Update IMUSampleReceiver python class to use new numpy format and delegate writing to the IMUSampleWriter class.
- Fork I2C and MPU libraries, apply changes there and upload them to github.
- Install dependencies on laptop, improve setup documentation and create convenience scripts aiming for easy reproducibility.
- Investigate why some transmitted BLE packets are lost periodically.
- Make the SignalProcessor class a singleton as the BLE or MPU6050Sensor classes.
- Fix broken signal processing tests on the device.
- Add license to project.
- Review class docs and consider moving them to separate markdown files (documentation as code). Decision: it's better to leave them near the code, otherwise
they are more prone to become outdated/stale.
- Remove unnecessary "includes" on the firmware to attempt to reduce compiled code size.
- Review C++ compiler warnings and fix them if necessary. Result: probably analyzer false positives.
- Evaluate whether to remove or not the remaining freeRTOS direct calls, replacing them with my own abstractions. Result: only present in the logger and main. Probably unnecessary.
- Investigate ESP-IDF DSP library. Result: use it for linear algebra at least. Since it's a little bit barebones and cumbersome to work with, at most write a small wrapper class for convenience that forwards calls and possibly adds some custom code (e.g. cross product, which isn't available). Gains: between x2 and x5 roughly, using handwritten assembly with SIMD or vector instruction sets that beat compiler-generated ANSI C code, even with optimization flags enabled. Sources:
  - <https://components.espressif.com/components/espressif/esp-dsp/versions/1.8.2/readme>
  - <https://docs.espressif.com/projects/esp-dsp/en/latest/esp32/esp-dsp-library.html>
  - <https://docs.espressif.com/projects/esp-dsp/en/latest/esp32/esp-dsp-benchmarks.html>
  - <https://docs.espressif.com/projects/esp-dsp/en/latest/esp32/esp-dsp-examples.html>
  - <https://docs.espressif.com/projects/esp-dsp/en/latest/esp32/esp-dsp-apis.html>
- Implement Quaternion class on the device.
- Review double precision usage on the device. Change to float explicitly everywhere.
- Implement Mahony filter on the device.
- Implement gravity removal with quaternions on the device.
- Implement velocity estimation (trapezoidal integration, ZUPTs when stationary, velocity hold when zero acceleration) on the device.
- Allow interchangable BLE transmission of raw and processed samples.
- Organize device's signal processing classes in subdirectories.
- Organize test files in subdirectories.
- Extract logic from SignalProcessor header to separate .cpp file.
- Add visual indicative of the device status (initializing, recording, etc.) using the LED mounted on the device.
- Make the device transmit remaining samples after stopping correctly instead of discarding them. Allow for multiple recording rounds safely.
- Extract control logic from `src/main.cpp` to separate class.
- Update readme stating the current state of signal processing on the firmware and merge branch.
- Setup relevant configuration and test ESP32-S3 in isolation (log output through serial, without anything else connected).
- Address how to wire ICM-42688-P sensor over SPI to ESP32-S3 and create new schematic.
- Research how to use and wire logic analyzer between ESP32-S3 and the ICM-42688-P sensor, assemble everything on breadboard and attempt to use it either with a WHOAMI (or similar) register read or UART log read.
- Read ICM-42688-P datasheet and review existing driver code referenced in ADR-11.
- Perform tests to verify that the received sensor works and corresponds with the behavior documented in the datasheet. Result: it doesn't. I received an BMI323 instead of an ICM42688P. Purchased two another sensors from another vendor on Mercado Libre Internacional.
- Implement a Kalman filter variant (classic, extended, unscented, etc.) on a jupyter notebook to compute orientation. Derive and document throughoutly all necessary equations and steps. Compare it against the Mahony Filter and a reference Kalman filter implementation.
- Implement ICM42605 driver with the following features: complete initialization and sensor configuration, synchronous reading from registers, asyncronous reading from FIFO + ISR + FreeRTOS task, self-test, extended IMUSample with temperature and timestamp. Use the MPU6050 class as a reference.
