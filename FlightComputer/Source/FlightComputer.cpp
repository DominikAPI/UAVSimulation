#include "FlightComputer.h"

namespace FlightComputer {
	FlightComputer::FlightComputer::FlightComputer() : initialized(false)
	{}

	void FlightComputer::Initialize()
	{
		initialized = true;
	}

	ControlOutput FlightComputer::Update(const FlightComputerInput& input, const FlightCommand& command, Float32 deltaTime)
	{
		ControlOutput output;

		output.aileron = 0.0F;
		output.elevator = 0.0F;
		output.rudder = 0.0F;
		output.throttle = 1.0F;

		return output;
	}

}
