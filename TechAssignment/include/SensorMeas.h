#pragma once
#include <array>
#include <cstddef>

class SensorMeas {
public:
    enum class Status { OK, Timeout, InvalidCurrent, Stuck, Noisy, InvalidDistance };
    Status process(const std::array<double, 3>& sensor_ma,
                   const std::array<int, 3>& sensor_age_ms);

private:
    static constexpr std::size_t HistorySize = 15;
    static constexpr int TimeoutMs = 200;
    static constexpr double StuckLimitMm = 0.2, MovementLimitMm = 2.0;
    static constexpr double NoiseLimitMm = 2.0;
    static constexpr int NoiseConfirmations = 3;

    std::array<std::array<double, HistorySize>, 3> m_History{};
    std::size_t m_SampleCount = 0;
    std::array<bool, 3> m_Stuck{}, m_Noisy{};
    std::array<int, 3> m_NoisyWindows{};

    static bool isTimeout(const std::array<int, 3>& sensor_age_ms);
    static bool isInvalidCurrent(const std::array<double, 3>& sensor_ma);
    static bool isValidDistance(const std::array<double, 3>& distances);
    static double convertToMm(double current);
    void addSample(const std::array<double, 3>& distances);
    bool detectStuck();
    bool detectNoise();
};
