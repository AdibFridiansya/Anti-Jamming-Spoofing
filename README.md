# Anti-Jamming-Spoofing (Core C++ Firmware)

Core C++ navigation firmware and mathematical models (`.cpp` / `.h`) for UAV **INS/GNSS Anti-Jamming & Spoofing** using loosely coupled Extended Kalman Filter (ESKF).

## Companion Repositories
- **3D/2D Simulation Studio:** [AdibFridiansya/Anti-Jam-Spoof-Studio](https://github.com/AdibFridiansya/Anti-Jam-Spoof-Studio)
- **Jupyter Notebooks & Analysis:** [AdibFridiansya/Anti-Jam-Spoof-Notebooks](https://github.com/AdibFridiansya/Anti-Jam-Spoof-Notebooks)

## Repository Structure
- `core/` — Core C++ estimation and mechanization (`ExtendedKF`, `INSMechanization`, `IMUPreProcessing`, `Sens.h`)
- `model/` — Satellite and environment models (`GNSSConstellation`, etc.)
- `sim/` — C++ simulation entry points and test harnesses
- `Hw/` — Hardware abstraction / sensor interface code
- `CMakeLists.txt` — CMake build configuration
