# LPS Technical Assignment – Laser Head Logic

## 1. Build the library (without tests)

### Prerequisites

- CMake 3.16 or newer (3.20 or newer recommended for the supplied test script).
- A C++17-compatible compiler and build tools. On Windows, Visual Studio or Visual Studio Build Tools with the **Desktop development with C++** workload and Windows SDK is recommended.
- `cmake` and `ctest` available on `PATH`.

Clone the repository and enter its root directory:

```powershell
git clone https://github.com/askar199/LPS-Tech-assignment-.git
cd LPS-Tech-assignment-
```

On Windows, run:

```powershell
.\build.bat
```

This builds the `LaserHeadLib` static library in Release mode with tests disabled. With the Visual Studio generator, the output is:

```text
build/library/src/Release/LaserHeadLib.lib
```

Alternatively, use CMake directly (also suitable for Linux with an appropriate compiler):

```sh
cmake -S . -B build/library -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/library --config Release
```

The exact output location depends on the generator. A typical Linux single-configuration build produces `build/library/src/libLaserHeadLib.a`.

## 2. Integrate the library into your application

### C++ interface

Include the public header and keep one `LaserHeadLogic` instance alive across successive calls so that sensor history is preserved.

```cpp
#include "LaserHeadLogic.h"
#include <iostream>

int main()
{
    LaserHeadLogic logic;

    const Result result = logic.step(
        true,                 // Emergency-stop condition OK
        {10.4, 10.4, 10.4},   // Front, middle, rear currents (mA)
        {0, 0, 0});          // Measurement ages (ms)

    std::cout << std::boolalpha
              << result.emission_permitted << '\n'
              << result.reason << '\n';
}
```

For this input, the expected result is `true` and `OK`: all three currents correspond to 80 mm, all measurements are fresh, and the emergency-stop condition is satisfied.

The public API is:

```cpp
Result step(bool estop_ok,
            const std::array<double, 3>& sensor_ma,
            const std::array<int, 3>& sensor_age_ms);
```

`Result` contains `bool emission_permitted` and `std::string reason`. The caller supplies synchronized measurements and their ages; the library does not acquire measurements or control physical outputs.

### Link with CMake

If this repository is placed in a subdirectory named `LPS-Tech-assignment-` of your application project, add the following to the application's `CMakeLists.txt` (assuming `main.cpp` contains your application):

```cmake
cmake_minimum_required(VERSION 3.16)
project(MyApplication LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(BUILD_TESTING OFF CACHE BOOL "Build tests")
add_subdirectory(LPS-Tech-assignment-)

add_executable(MyApplication main.cpp)
target_link_libraries(MyApplication PRIVATE LaserHeadLib)
```

The library target exposes its `include/` directory publicly, so no additional include path is needed in this example. For a prebuilt library instead, configure your compiler to search the repository's `include/` directory (retain both headers) and link against the generated static library. Use a compatible compiler, architecture and runtime configuration.

## 3. Build and run the unit tests

On Windows, from the repository root:

```powershell
.\run_tests.bat
```

This invokes `build.bat --with-tests`, builds the library and test executable in Release mode under `build/tests`, and runs all 12 registered CTest cases. A nonzero exit code indicates a build or test failure.

To build the tests without executing them:

```powershell
.\build.bat --with-tests
```

Alternatively, use CMake directly:

```sh
cmake -S . -B build/tests -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/tests --config Release
ctest --test-dir build/tests -C Release --output-on-failure
```

Run an individual test or enable verbose output:

```sh
ctest --test-dir build/tests -C Release -R '^NoisySensor$' -V
```

No external unit testing framework is required. Each test is registered separately in CTest, and the custom `expect()` function checks both the emission permission and diagnostic reason, including in Release builds.

### Test coverage

| Test | Purpose |
| --- | --- |
| `ValidDistance` | Repeated valid stationary measurements do not inhibit permission. |
| `Boundaries` | Accepts the inclusive 70 mm and 90 mm working-distance limits. |
| `InvalidDistance` | Rejects selected out-of-range distances and verifies recovery. |
| `EStop` | Checks emergency-stop inhibition, priority and recovery. |
| `Timeout` | Checks the 200 ms boundary, excessive and negative ages, and recovery. |
| `InvalidCurrent` | Rejects currents outside 4–20 mA and distinguishes electrical validity from distance validity. |
| `Priority` | Checks selected simultaneous fault combinations. |
| `StuckSensor` | Simulates a constant reading on each sensor while the other two move. |
| `NoisySensor` | Checks excessive noise and acceptable fluctuations on each sensor. |
| `SmoothChange` | Checks smooth movement with constant offsets between sensors. |
| `Recovery` | Checks recovery after confirmed stuck and noisy faults. |
| `HistoryReset` | Checks that a timeout interrupts the observation history and a new window is required for a previously unconfirmed stuck fault. |

## 4. Implementation overview

The library separates emission-permission logic (`LaserHeadLogic`) from sensor processing and diagnostics (`SensorMeas`). The sensor processing code converts the 4–20 mA signals into distances, checks measurement freshness and working distance, and maintains a sliding history for fault detection.

### Configuration

| Parameter | Value |
| --- | --- |
| Sensor measurement range | 40–140 mm |
| Valid current | 4–20 mA, inclusive |
| Working distance | 70–90 mm, inclusive, for all three sensors |
| Valid measurement age | 0–200 ms, inclusive |
| Assumed sampling interval | 10 ms |
| History size | 15 samples per sensor |
| Stuck range threshold | 0.2 mm |
| Movement threshold for both other sensors | Greater than 2.0 mm |
| Noise threshold | RMS residual greater than 2.0 mm |
| Noise confirmations | 3 consecutive full sliding windows |

### Stuck and noisy sensor detection

Stuck detection compares the maximum-minus-minimum distance over each sensor's history. A sensor is marked stuck when its range is at most 0.2 mm and both other sensors have moved by more than 2.0 mm. A confirmed stuck flag clears when that sensor's range exceeds 0.2 mm.

Noise detection fits a least-squares straight line to each sensor's history and calculates the RMS residual from that line. This distinguishes smooth movement from excessive fluctuations. Three consecutive windows above the noise threshold confirm the fault; an acceptable full window clears the noisy flag. With 15 samples, the sustained-noise test expects detection on sample 17. Tests use alternating ±4 mm noise and acceptable ±0.5 mm fluctuations. The simulated ramp spans 4.9 mm independently of the configured detection window size.

Timeouts and invalid currents reset the accumulated sample count and noise confirmation counters, while confirmed stuck and noisy flags are preserved until fresh history supports recovery. The emergency-stop path returns before sensor processing. The implementation and tests currently define the history size separately; keep these values synchronized when modifying the window.

### Diagnostic priority

| Priority | Reason |
| --- | --- |
| 1 | `ESTOP` |
| 2 | `TIMEOUT` |
| 3 | `INVALID_CURRENT` |
| 4 | `STUCK_SENSOR` |
| 5 | `NOISY_SENSOR` |
| 6 | `INVALID_DISTANCE` |
| 7 | `OK` |

All listed faults inhibit emission permission; priority determines the reported reason when faults coexist. An unexpected status returns `UNKNOWN_ERROR` with permission denied.

## 5. Repository structure

```text
.
├── CMakeLists.txt
├── build.bat
├── run_tests.bat
├── include/
│   ├── LaserHeadLogic.h
│   └── SensorMeas.h
├── src/
│   ├── CMakeLists.txt
│   ├── LaserHeadLogic.cpp
│   └── SensorMeas.cpp
├── test/
│   ├── CMakeLists.txt
│   └── LaserHeadLogicTest.cpp
└── README.md
```

## 6. Scope and limitations

This is a software-only technical assignment. The library evaluates emission permission, not a physical laser restart command. Unit tests use simulated inputs and do not establish end-to-end shutdown latency, hardware interlock effectiveness, or functional safety compliance. The caller must provide reliable timestamps, synchronized finite sensor samples and the expected sampling cadence. The current implementation does not explicitly reject NaN current values; non-finite input handling requires additional validation before real-world use. Hardware integration and independent safety verification are outside the scope of this library.

If a build directory was copied from another machine or generated with a different compiler, remove that generated directory and configure again. CMake caches machine-specific paths. Do not distribute generated build directories as source code.