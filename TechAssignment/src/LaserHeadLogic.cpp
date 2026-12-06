#include "LaserHeadLogic.h"

LaserHeadLogic::LaserHeadLogic()
{
}

Result LaserHeadLogic::step(bool estop_ok, const std::array<double, 3> &sensor_ma, const std::array<int, 3> &sensor_age_ms)
{

    // Reasons are checked in descending order of priority:
    //
    // 1. ESTOP            - Highest-priority safety condition.
    // 2. TIMEOUT          - Sensor data is no longer up to date.
    // 3. INVALID_CURRENT  - Sensor reading is electrically invalid.
    // 4. STUCK_SENSOR     - Sensor may not reflect actual distance changes.
    // 5. NOISY_SENSOR     - Sensor measurements are unreliable.
    // 6. INVALID_DISTANCE - Working distance is outside the safe range.
    // 7. OK               - All conditions are satisfied.
    //
    // Sensor failures take priority over invalid working distance
    // because faulty measurements cannot reliably establish the
    // actual working distance. All failure conditions inhibit emission;
    // priority only determines which reason is reported.

    if (!estop_ok)
        return {false, "ESTOP"}; // ESTOP highest priority

    SensorMeas::Status sensorstatus =
        m_SensorMeas.process(sensor_ma, sensor_age_ms);

    // All other priorities subsequently 
    switch (sensorstatus)
    {
    case SensorMeas::Status::Timeout:
        return {false, "TIMEOUT"};

    case SensorMeas::Status::InvalidCurrent:
        return {false, "INVALID_CURRENT"};

    case SensorMeas::Status::Stuck:
        return {false, "STUCK_SENSOR"};

    case SensorMeas::Status::Noisy:
        return {false, "NOISY_SENSOR"};

    case SensorMeas::Status::InvalidDistance:
        return {false, "INVALID_DISTANCE"};

    case SensorMeas::Status::OK:
        return {true, "OK"};

    default:
        return {false, "UNKNOWN_ERROR"};
    }

    return {false, "UNKNOWN_ERROR"};
}
