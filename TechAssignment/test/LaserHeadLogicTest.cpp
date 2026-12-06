#include "LaserHeadLogic.h"

#include <array>
#include <iostream>
#include <string>
#include <stdexcept>

constexpr int windowSize = 15;
constexpr int noisyDetectionSamples = windowSize + 2;
constexpr double totalVariation = 4.9;

static_assert(windowSize > 1, "Window size must be greater than 1");

// Unlike assert(), this check also runs in Release builds.
void expect(const Result& result, bool permitted, const std::string& reason)
{
    if (result.emission_permitted != permitted || result.reason != reason)
        throw std::runtime_error(
            "Expected " + reason + ", got " + result.reason +
            " (emission_permitted=" +
            std::to_string(result.emission_permitted) + ")");
}

// Convert a distance in mm to the corresponding 4-20 mA sensor signal.
// The sensor measurement range is 40-140 mm.
double toCurrent(double mm)
{
    return 4.0 + (mm - 40.0) * 16.0 / 100.0;
}

// Generate a linear distance change with a fixed total variation.
// This ensures that changing the observation window size does not
// affect the total movement simulated during the detection window.
double rampDistance(int i, int samples = windowSize,
                    double start = 76.0,
                    double variation = totalVariation)
{
    return start + variation * i / (samples - 1);
}

// Allow tests to specify distances directly in mm instead of mA.
// The safety condition is satisfied and all measurements are fresh.
Result stepMm(LaserHeadLogic& logic,
              double front, double middle, double rear)
{
    return logic.step(
        true,
        {toCurrent(front), toCurrent(middle), toCurrent(rear)},
        {0, 0, 0});
}

void testValidDistance()
{
    LaserHeadLogic logic;

    for (int i = 0; i < 60; i++)
        expect(stepMm(logic, 80, 80, 80), true, "OK");
}

void testBoundaries()
{
    LaserHeadLogic logic;

    expect(stepMm(logic, 70, 90, 80), true, "OK");
    expect(stepMm(logic, 90, 70, 80), true, "OK");
}

void testInvalidDistance()
{
    LaserHeadLogic logic;

    expect(stepMm(logic, 69, 80, 80), false, "INVALID_DISTANCE");
    expect(stepMm(logic, 80, 91, 80), false, "INVALID_DISTANCE");
    expect(stepMm(logic, 80, 80, 69), false, "INVALID_DISTANCE");
    expect(stepMm(logic, 80, 80, 91), false, "INVALID_DISTANCE");
    expect(stepMm(logic, 80, 80, 80), true, "OK");
}

void testEStop()
{
    LaserHeadLogic logic;

    expect(logic.step(false, {10.4, 10.4, 10.4}, {0, 0, 0}),
           false, "ESTOP");

    expect(logic.step(false, {0, 10.4, 10.4}, {0, 201, 0}),
           false, "ESTOP");

    expect(stepMm(logic, 80, 80, 80), true, "OK");
}

void testTimeout()
{
    LaserHeadLogic logic;

    // A measurement age of exactly 200 ms is still acceptable.
    expect(logic.step(true, {10.4, 10.4, 10.4}, {200, 0, 0}),
           true, "OK");

    expect(logic.step(true, {10.4, 10.4, 10.4}, {0, 201, 0}),
           false, "TIMEOUT");

    // Negative measurement ages are invalid and must also be rejected.
    expect(logic.step(true, {10.4, 10.4, 10.4}, {0, 0, -1}),
           false, "TIMEOUT");

    // Verify that emission permission is restored when all sensor
    // measurements become fresh and valid again.
    expect(stepMm(logic, 80, 80, 80), true, "OK");
}

void testInvalidCurrent()
{
    LaserHeadLogic logic;

    expect(logic.step(true, {3.9, 10.4, 10.4}, {0, 0, 0}),
           false, "INVALID_CURRENT");

    expect(logic.step(true, {10.4, 20.1, 10.4}, {0, 0, 0}),
           false, "INVALID_CURRENT");

    // The electrical signals are valid, but the corresponding
    // distances are outside the permitted working range.
    expect(logic.step(true, {4, 10.4, 20}, {0, 0, 0}),
           false, "INVALID_DISTANCE");
}

// Verify deterministic fault reporting when multiple fault
// conditions are present simultaneously. All blocking faults
// prohibit emission regardless of their diagnostic priority.
void testPriority()
{
    LaserHeadLogic logic;

    // TIMEOUT has priority over INVALID_CURRENT because outdated
    // measurements cannot be considered reliable.
    expect(logic.step(true, {0, 10.4, 10.4}, {0, 0, 201}),
           false, "TIMEOUT");

    // INVALID_CURRENT has priority over INVALID_DISTANCE because
    // the electrical signal must be valid before evaluating distance.
    expect(logic.step(true, {0, 20, 10.4}, {0, 0, 0}),
           false, "INVALID_CURRENT");

    // Simulate a stuck middle sensor while the front and rear
    // sensors gradually change. No fault should be reported
    // before the complete observation window is available.
    for (int i = 0; i < windowSize - 1; i++)
    {
        double distance = rampDistance(i);

        expect(stepMm(logic, distance, 80, distance),
               true, "OK");
    }

    // Complete the observation window and trigger stuck detection.
    double distance = rampDistance(windowSize - 1);

    expect(stepMm(logic, distance, 80, distance),
           false, "STUCK_SENSOR");

    // Introduce an invalid working distance while the middle sensor
    // remains stuck. The sensor fault should take priority because
    // measurement reliability must be established before evaluating
    // the working distance.
    expect(stepMm(logic, 91, 80, distance),
           false, "STUCK_SENSOR");
}

// Verify that a sensor reporting a constant distance is detected
// as stuck when the other two sensors indicate sufficient movement.
void testStuckSensor()
{
    // Test each sensor independently using a fresh controller instance.
    for (int sensor = 0; sensor < 3; sensor++)
    {
        LaserHeadLogic logic;

        for (int i = 0; i < windowSize; i++)
        {
            std::array<double, 3> ma{};

            // All sensors initially follow the same linear distance
            // change, covering a total variation of 4.9 mm.
            ma.fill(toCurrent(rampDistance(i)));

            // Override the selected sensor with a constant reading
            // to simulate a sensor that does not respond to movement.
            ma[sensor] = toCurrent(80);

            // Detection is expected only when the complete observation
            // window is available. Verify that there is neither
            // premature detection nor a missed fault.
            bool permitted = i < windowSize - 1;

            expect(logic.step(true, ma, {0, 0, 0}),
                   permitted,
                   permitted ? "OK" : "STUCK_SENSOR");
        }

        // All sensors now report the same distance. However, the
        // previously identified stuck sensor has not changed its
        // reading, so the fault should not disappear immediately.
        expect(stepMm(logic, 80, 80, 80),
               false, "STUCK_SENSOR");
    }
}

// Verify that excessive sensor noise is detected while acceptable
// measurement fluctuations do not cause unnecessary stops.
void testNoisySensor()
{
    // Test each sensor independently.
    for (int sensor = 0; sensor < 3; sensor++)
    {
        // Noise above the threshold.
        {
            LaserHeadLogic logic;

            for (int i = 0; i < noisyDetectionSamples; i++)
            {
                // Alternate between -4 mm and +4 mm around 80 mm.
                // This produces an 8 mm difference between consecutive
                // measurements, simulating excessive sensor noise.
                double noise = (i % 2 == 0) ? -4.0 : 4.0;

                // Healthy sensors follow a smooth distance change
                // with a fixed total variation.
                double trend = rampDistance(i, noisyDetectionSamples);

                std::array<double, 3> ma{};

                ma.fill(toCurrent(trend));
                ma[sensor] = toCurrent(80 + noise);

                // All distances remain within the valid working range,
                // isolating noisy sensor detection from invalid
                // distance detection.
                //
                // Verify that the fault is detected at the expected
                // sample count and not before.
                bool permitted = i < noisyDetectionSamples - 1;

                expect(logic.step(true, ma, {0, 0, 0}),
                       permitted,
                       permitted ? "OK" : "NOISY_SENSOR");
            }
        }

        // Noise below the threshold.
        {
            LaserHeadLogic logic;

            // Run for at least 100 samples and at least twice the
            // expected detection sample count to check for false
            // positives across multiple observation windows.
            constexpr int samples =
                2 * noisyDetectionSamples > 100
                ? 2 * noisyDetectionSamples : 100;

            for (int i = 0; i < samples; i++)
            {
                // Superimpose small measurement fluctuations
                // of +/-0.5 mm onto a smooth distance change.
                // Unlike the previous scenario, the selected sensor
                // still follows the underlying physical movement.
                double noise = (i % 2 == 0) ? -0.5 : 0.5;
                double trend = rampDistance(i, samples);

                std::array<double, 3> ma{};

                ma.fill(toCurrent(trend));
                ma[sensor] = toCurrent(trend + noise);

                // Acceptable sensor noise must not prohibit emission,
                // even when it persists across multiple windows.
                expect(logic.step(true, ma, {0, 0, 0}),
                       true, "OK");
            }
        }
    }
}

// Verify that normal movement does not trigger stuck or noisy
// sensor detection. Constant offsets between the sensors simulate
// different distances measured at their respective positions.
void testSmoothChange()
{
    LaserHeadLogic logic;

    for (int i = 0; i < 100; i++)
    {
        double distance = 75.0 + 0.1 * i;

        expect(stepMm(logic, distance, distance + 1, distance - 1),
               true, "OK");
    }
}

// Verify that emission permission can be restored after the
// conditions responsible for a sensor fault are no longer present.
void testRecovery()
{
    // Recovery from a stuck sensor.
    {
        LaserHeadLogic logic;

        // Keep the middle sensor constant while the other two
        // sensors gradually change. Explicitly verify that the
        // stuck sensor fault is detected before testing recovery.
        for (int i = 0; i < windowSize; i++)
        {
            double distance = rampDistance(i);
            bool permitted = i < windowSize - 1;

            expect(stepMm(logic, distance, 80, distance),
                   permitted,
                   permitted ? "OK" : "STUCK_SENSOR");
        }

        // The middle sensor remains stuck despite further movement
        // of the other sensors. Emission must remain prohibited.
        expect(stepMm(logic, 81, 80, 81),
               false, "STUCK_SENSOR");

        // The middle sensor changes its reading from 80 to 81 mm,
        // indicating that the stuck condition is no longer present.
        // Verify that emission permission is restored.
        expect(stepMm(logic, 81.1, 81, 81.1),
               true, "OK");
    }

    // Recovery from a noisy sensor.
    {
        LaserHeadLogic logic;

        // Generate excessive noise on the middle sensor while
        // maintaining smooth movement on the other two sensors.
        // Verify that the noisy sensor fault is actually triggered.
        for (int i = 0; i < noisyDetectionSamples; i++)
        {
            double noise = (i % 2 == 0) ? -4.0 : 4.0;
            double trend = rampDistance(i, noisyDetectionSamples);

            bool permitted = i < noisyDetectionSamples - 1;

            expect(stepMm(logic, trend, 80 + noise, trend),
                   permitted,
                   permitted ? "OK" : "NOISY_SENSOR");
        }

        // Provide stable measurements to replace the noisy samples
        // in the measurement history. Intermediate recovery results
        // are not checked because this test verifies recovery by
        // the end of the observation period.
        for (int i = 0; i < windowSize; i++)
            stepMm(logic, 80, 80, 80);

        // Verify that the fault has cleared after sufficient
        // stable measurements have been received.
        expect(stepMm(logic, 80, 80, 80),
               true, "OK");
    }
}

// Verify that a communication interruption clears the measurement
// history. Measurements collected before and after a timeout
// should not be combined into the same detection window.
void testHistoryReset()
{
    LaserHeadLogic logic;

    // Simulate a stuck middle sensor and fill the observation
    // window with one fewer sample than required for detection.
    for (int i = 0; i < windowSize - 1; i++)
    {
        double distance = rampDistance(i);

        expect(stepMm(logic, distance, 80, distance),
               true, "OK");
    }

    // Interrupt the measurement sequence with a timeout.
    // The previously accumulated history should be discarded.
    expect(logic.step(true, {10.4, 10.4, 10.4}, {201, 0, 0}),
           false, "TIMEOUT");

    // Restore communication and repeat the stuck sensor scenario.
    // If the previous history was retained, the fault could be
    // detected prematurely.
    //
    // Verify that a complete new observation window is required
    // and that stuck sensor detection remains functional after
    // the history has been cleared.
    for (int i = 0; i < windowSize; i++)
    {
        double distance = rampDistance(i);
        bool permitted = i < windowSize - 1;

        expect(stepMm(logic, distance, 80, distance),
               permitted,
               permitted ? "OK" : "STUCK_SENSOR");
    }
}

// Each test is executed independently by CTest. The test name
// is supplied as a command-line argument, and a non-zero exit
// code indicates a failed or unknown test.
int main(int argc, char* argv[])
{
    if (argc != 2)
        return 1;

    const std::string test = argv[1];

    try
    {
        if (test == "ValidDistance") testValidDistance();
        else if (test == "Boundaries") testBoundaries();
        else if (test == "InvalidDistance") testInvalidDistance();
        else if (test == "EStop") testEStop();
        else if (test == "Timeout") testTimeout();
        else if (test == "InvalidCurrent") testInvalidCurrent();
        else if (test == "Priority") testPriority();
        else if (test == "StuckSensor") testStuckSensor();
        else if (test == "NoisySensor") testNoisySensor();
        else if (test == "SmoothChange") testSmoothChange();
        else if (test == "Recovery") testRecovery();
        else if (test == "HistoryReset") testHistoryReset();
        else return 1;
    }
    catch (const std::exception& error)
    {
        std::cerr << test << ": " << error.what() << '\n';
        return 1;
    }

    return 0;
}