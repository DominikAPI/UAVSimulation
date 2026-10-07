#include "FlightComputer.h"

namespace FlightComputer {
	FlightComputer::FlightComputer() : initialized(false)
	{}

	void FlightComputer::Initialize()
	{
		initialized = true;
	}

	ControlOutput FlightComputer::Update(const FlightComputerInput& input, const FlightCommand& command, Float32 deltaTime)
	{
		ControlOutput output;

		output.aileron = 0.2F;
		output.elevator = -0.1F;
		output.rudder = 0.05F;
		
		if (input.airspeed < command.desiredAirspeed) 
		{
			output.throttle = 1.0F;
		}
		else 
		{
			output.throttle = 0.0F;
		}		

		return output;
	}

}
