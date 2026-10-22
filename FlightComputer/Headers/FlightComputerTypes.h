#ifndef FLIGHTCOMPUTERTYPES_H
#define FLIGHTCOMPUTERTYPES_H

#include "JSFTypes.h"
#include "Vector3.h"
#include "Quaternion.h"

namespace FlightComputer
{

    struct FlightComputerInput
    {
        //Position in the NED navigation frame
        Vector3 position;
        //Velocity in the NED navigation frame
        Vector3 velocity;

        // Rotation from body frame to NED navigation frame
        Quaternion attitude;
        // Angular velocity in the body frame
        Vector3 angularVelocity;
        // Linear acceleration in the body frame
        Vector3 linearAcceleration;

        // Altitude above the reference level, in meters
        Float32 altitude;

        // Airspeed, in meters per second
        Float32 airspeed;
    };

    struct FlightCommand
    {
        // Desired attitude and airspeed.
        // Angles are  in radians.

        Float32 desiredRoll;
        Float32 desiredPitch;
        Float32 desiredHeading;
        Float32 desiredAirspeed;
    };

    struct ControlOutput
    {
        //Normalized control surface command in range [-1, +1]
        
        Float32 aileron;
        Float32 elevator;
        Float32 rudder;

        //Normalized throttle command in range [0, 1]
        Float32 throttle;

        // Normalized speed brake command in range [0, 1]
        Float32 speedbrake;
    };

    struct FlightComputerConfig
    {

    };

}

#endif // FLIGHTCOMPUTERTYPES_H