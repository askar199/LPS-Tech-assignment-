#include "SensorMeas.h"
#include <algorithm>
#include <cmath>

bool SensorMeas::isTimeout(const std::array<int, 3>& sensor_age_ms) {
    for (int age : sensor_age_ms) {
        if (age < 0 || age > TimeoutMs)
            return true;
    }
    return false;
}

bool SensorMeas::isInvalidCurrent(const std::array<double, 3>& sensor_ma) {
    for (double current : sensor_ma) {
        if ( current < 4.0 || current > 20.0)
            return true;
    }
    return false;
}

bool SensorMeas::isValidDistance(const std::array<double, 3>& distances) {
    for (double distance : distances) {
        if ( distance < 70.0 || distance > 90.0)
            return false;
    }
    return true;
}

double SensorMeas::convertToMm(double current) {
    return 40.0 + (current - 4.0) * 100.0 / 16.0;
}

void SensorMeas::addSample(const std::array<double, 3>& distances) {
    if (m_SampleCount == HistorySize) {
        for (std::size_t i = 0; i < 3; i++) {
            for (std::size_t j = 0; j < HistorySize - 1; j++)
                m_History[i][j] = m_History[i][j + 1];
        }
        m_SampleCount--;
    }
    for (std::size_t i = 0; i < 3; i++)
        m_History[i][m_SampleCount] = distances[i];
    m_SampleCount++;
}

bool SensorMeas::detectStuck() {
    if (m_SampleCount == HistorySize) {
        std::array<double, 3> ranges{};
        for (std::size_t i = 0; i < 3; i++) {
            auto [lo, hi] = std::minmax_element(m_History[i].begin(), m_History[i].end());
            ranges[i] = *hi - *lo;
        }
        for (std::size_t i = 0; i < 3; i++) {
            if (ranges[i] > StuckLimitMm)
                m_Stuck[i] = false;
            else if (ranges[(i + 1) % 3] > MovementLimitMm &&
                     ranges[(i + 2) % 3] > MovementLimitMm)
                m_Stuck[i] = true;
        }
    }
    for (bool stuck : m_Stuck) {
        if (stuck) return true;
    }
    return false;
}

bool SensorMeas::detectNoise() {
    if (m_SampleCount == HistorySize) {
        const double n = HistorySize;
        for (std::size_t i = 0; i < 3; i++) {
            double sumX = 0, sumY = 0, sumXX = 0, sumXY = 0;
            // Fit a straight line to the last 50 equally spaced samples.
            for (std::size_t j = 0; j < HistorySize; j++) {
                const double x = static_cast<double>(j);
                const double y = m_History[i][j];
                sumX += x;
                sumY += y;
                sumXX += x * x;
                sumXY += x * y;
            }
            const double a = (n * sumXY - sumX * sumY) / (n * sumXX - sumX * sumX);
            const double b = (sumY - a * sumX) / n;
            double squaredResiduals = 0;
            for (std::size_t j = 0; j < HistorySize; j++) {
                const double residual = m_History[i][j] - (a * j + b);
                squaredResiduals += residual * residual;
            }
            const double rms = std::sqrt(squaredResiduals / n);
            if (rms > NoiseLimitMm) {
                if (m_NoisyWindows[i] < NoiseConfirmations)
                    m_NoisyWindows[i]++;
                if (m_NoisyWindows[i] == NoiseConfirmations)
                    m_Noisy[i] = true;
            } else {
                m_NoisyWindows[i] = 0;
                m_Noisy[i] = false;
            }
        }
    }
    for (bool noisy : m_Noisy) {
        if (noisy) return true;
    }
    return false;
}

SensorMeas::Status SensorMeas::process(
    const std::array<double, 3>& sensor_ma,
    const std::array<int, 3>& sensor_age_ms) {
    const bool timeout = isTimeout(sensor_age_ms);
    const bool invalidCurrent = isInvalidCurrent(sensor_ma);

    if (timeout || invalidCurrent) {
        m_SampleCount = 0;
        m_NoisyWindows.fill(0);
        // Preserve confirmed faults until fresh history shows recovery.
        if (timeout) return Status::Timeout;
        return Status::InvalidCurrent;
    }

    std::array<double, 3> distances{};
    for (std::size_t i = 0; i < 3; i++)
        distances[i] = convertToMm(sensor_ma[i]);

    // Assumes a fresh synchronized sample set every 10 ms.
    addSample(distances);
    const bool stuck = detectStuck();
    const bool noisy = detectNoise();

    if (stuck) return Status::Stuck;
    if (noisy) return Status::Noisy;
    if (!isValidDistance(distances)) return Status::InvalidDistance;
    return Status::OK;
}
