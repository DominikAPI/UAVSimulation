#ifndef FLIGHTCOMPUTER_H
#define FLIGHTCOMPUTER_H

#include "FlightComputerTypes.h"

namespace FlightComputer {
    class FlightComputer
    {
    public:
        FlightComputer();


        void Initialize();

        ControlOutput Update(
            const FlightComputerInput& input,
            const FlightCommand& command,
            Float32 deltaTime);

    private:
        bool initialized;
    };
}

#endif // FLIGHTCOMPUTER_H