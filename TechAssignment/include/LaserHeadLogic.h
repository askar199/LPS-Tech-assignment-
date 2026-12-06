#pragma once

#include "SensorMeas.h"
#include <string>


struct Result
{
    bool emission_permitted;
    std::string reason;
};

class LaserHeadLogic
{
public:
    LaserHeadLogic();
    Result step(bool estop_ok,
                const std::array<double, 3> &sensor_ma,
                const std::array<int, 3> &sensor_age_ms);

private:
    SensorMeas m_SensorMeas{};
};