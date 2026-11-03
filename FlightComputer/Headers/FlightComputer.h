#ifndef FLIGHTCOMPUTER_H
#define FLIGHTCOMPUTER_H

#include "FlightComputerTypes.h"

namespace FlightComputer
{
    class FlightComputer
    {
    public:
        FlightComputer();

        // Also resets the internal state (call at the start of every episode).
        void Initialize(const FlightComputerConfig& newConfig);

        ControlOutput Update(const FlightComputerInput& input, const FlightCommand& command, Float32 deltaTime);

        const FlightComputerStatus& GetStatus() const;

        FlightComputerConfig MakeDefaultConfig();

    private:

        void ResetState();
        static FlightComputerStatus MakeInitialStatus();
        static bool IsConfigValid(const FlightComputerConfig& candidate);
        static bool IsInputValid(const FlightComputerInput& input, const FlightCommand& command);
        static bool IsFinite(Float32 value);

        Float32 UpdatePitchAxis(const FlightComputerInput& input, const FlightCommand& command, Float32 deltaTime);
        Float32 UpdateRollAxis(const FlightComputerInput& input, const FlightCommand& command, Float32 deltaTime);
        Float32 UpdateYawAxis(const FlightComputerInput& input, const FlightCommand& command,
            Float32 aileron, Float32 deltaTime);

        static Float32 Clamp(Float32 value, Float32 low, Float32 high);
        static Float32 Min(Float32 left, Float32 right);
        static Float32 Max(Float32 left, Float32 right);

        FlightComputerConfig config;
        FlightComputerStatus status;
        Float32 pitchIntegrator;
        bool initialized;

        Float32 rateLimitedLoadFactor;

        Float32 previousLoadFactor;
        Float32 loadFactorRate;
        Float32 previousAngleOfAttack;
        Float32 angleOfAttackRate;
        bool hasPreviousSample;

        Float32 yawRateLowPass;
        Float32 rollIntegrator;

        ControlOutput lastOutput;
    };
}

#endif // FLIGHTCOMPUTER_H