#ifndef FLIGHTCOMPUTERTYPES_H
#define FLIGHTCOMPUTERTYPES_H

#include "jsfTypes.h"
#include "Vector3.h"
#include "Quaternion.h"

namespace FlightComputer
{
    struct FlightComputerInput
    {
        // Position in the NED navigation frame, m
        Vector3 position;
        // Velocity in the NED navigation frame, m/s
        Vector3 velocity;
        // Rotation from body frame (FRD) to NED navigation frame
        Quaternion attitude;
        // Angular velocity in the body frame (FRD): p, q, r in rad/s
        Vector3 angularVelocity;
        // Specific force in the body frame (FRD), m/s^2.
        // Accelerometer reading: non-gravitational acceleration. Level flight: z = -g.
        Vector3 specificForce;

        // Altitude above the reference level, m
        Float32 altitude;
        // True airspeed, m/s
        Float32 airspeed;
        // Angle of attack, rad
        Float32 angleOfAttack;
        // Sideslip angle, rad
        Float32 sideslip;
        // Dynamic pressure, Pa
        Float32 dynamicPressure;
    };

    // Pilot (AI) inputs.
    struct FlightCommand
    {
        // [-1, +1]: +1 = full pull (max load factor), 0 = 1 g, -1 = full push (min load factor)
        Float32 pitchCommand;
        // [-1, +1]: +1 = max roll rate to the right
        Float32 rollCommand;
        // [-1, +1]: +1 = full right rudder
        Float32 yawCommand;
        // [0, 1]
        Float32 throttle;
        // [0, 1]
        Float32 speedbrake;
    };

    struct ControlOutput
    {
        // Normalized control surface commands in range [-1, +1]
        //   aileron:  +1 = roll right (right wing down)
        //   elevator: +1 = pitch up
        //   rudder:   +1 = yaw right (nose right)
        Float32 aileron;
        Float32 elevator;
        Float32 rudder;

        // Normalized throttle command in range [0, 1]
        Float32 throttle;

        // Normalized speed brake command in range [0, 1]
        Float32 speedbrake;
    };

    // Diagnostic outputs (useful as AI observations and for logging).
    struct FlightComputerStatus
    {
        Float32 loadFactor;
        Float32 commandedLoadFactor;
        Float32 commandedRollRate;
        bool loadFactorLimitActive;
        bool inputValid;
    };

    struct FlightComputerConfig
    {
        // Envelope
        Float32 maxLoadFactor;          // g, structural limit load
        Float32 minLoadFactor;          // g, negative limit load
        Float32 maxRollRate;            // rad/s
        Float32 usableLiftCoefficient;  // CL used for the aerodynamic load-factor limit

        // Airframe data
        Float32 massKg;
        Float32 wingAreaM2;

        // Pitch axis (gains valid at referenceDynamicPressure, scaled by q_ref / q)
        Float32 referenceDynamicPressure;   // Pa
        Float32 minScheduleDynamicPressure; // Pa, lower bound for gain scheduling
        Float32 pitchFeedforwardPerG;       // elevator per g
        Float32 pitchKp;                    // elevator per g of error
        Float32 pitchKi;                    // elevator per (g * s) of error
        Float32 pitchKq;                    // elevator per rad/s of pitch rate

        // Roll axis
        Float32 referenceAirspeed;          // m/s
        Float32 minScheduleAirspeed;        // m/s
        Float32 rollRateEffectiveness;      // rad/s per (m/s) per unit aileron
        Float32 rollKp;                     // aileron per rad/s of error

        // Angle-of-attack protection (rad). Must match the Lift component:
        // zero-lift angle = -ZeroAlphaLiftCoefficient / CLalpha = -0.2 / 4.84
        Float32 maxAngleOfAttack;
        Float32 minAngleOfAttack;
        Float32 zeroLiftAngleOfAttack;

        // Integrator authority, elevator units
        Float32 pitchIntegratorLimit;

        // Maximum rate of change of the commanded load factor, g/s (stick prefilter)
        Float32 loadFactorRateLimit;

        // Prediction used by the envelope protection
        Float32 loadFactorLeadTime;       // s
        Float32 angleOfAttackLeadTime;    // s
        Float32 rateFilterTimeConstant;   // s, low-pass filter on the measured rates

        // Yaw axis: turn coordination and yaw damper (added to the AI's rudder command)
        Float32 aileronRudderInterconnect;  // rudder per unit aileron
        Float32 sideslipToRudderGain;       // rudder per rad of sideslip
        Float32 yawDamperGain;              // rudder per rad/s of yaw rate, at referenceAirspeed
        Float32 yawDamperWashoutTime;       // s

        Float32 maxSideslipCommand;   // rad, sideslip at full pedal
        Float32 rudderPerSideslip;    // rudder per rad of sideslip (feedforward)

        Float32 rollKi;                // aileron per rad of integrated roll-rate error, at referenceAirspeed
        Float32 rollIntegratorLimit;   // aileron units
    };    
}

#endif // FLIGHTCOMPUTERTYPES_H