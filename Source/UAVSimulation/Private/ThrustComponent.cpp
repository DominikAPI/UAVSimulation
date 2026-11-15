// ThrustComponent.cpp
#include "ThrustComponent.h"

UThrustComponent::UThrustComponent()
{
	PrimaryComponentTick.bCanEverTick = false;
}

void UThrustComponent::ComputeForce(float Throttle, const FCustomRigidBodyState& Body, const FAeroState& Aero, float DeltaTime)
{
	LastForceWorldN = FVector::ZeroVector;
	LastTorqueWorldNm = FVector::ZeroVector;

	if (!Aero.bValid)
	{
		return;
	}

	// First-order engine lag.
	const float Target = FMath::Clamp(Throttle, 0.0f, 1.0f);
	if (SpoolTimeConstantS > KINDA_SMALL_NUMBER && DeltaTime > 0.0f)
	{
		CurrentThrottle += (Target - CurrentThrottle) * (1.0f - FMath::Exp(-DeltaTime / SpoolTimeConstantS));
	}
	else
	{
		CurrentThrottle = Target;
	}

	// Thrust lapses with air density.
	const double DensityRatio = Aero.AirDensity / FAeroState::SeaLevelDensity;
	CurrentThrustN = MaxThrustN * CurrentThrottle * FMath::Pow(DensityRatio, static_cast<double>(DensityExponent));

	LastForceWorldN = Body.Forward() * CurrentThrustN;

	// Torque from an offset thrust line: r (m) x F (N) = N*m.
	const FVector LeverArmM = Body.ToWorld(EngineOffsetLocal) / 100.0;
	LastTorqueWorldNm = FVector::CrossProduct(LeverArmM, LastForceWorldN);
}

void UThrustComponent::ResetState(float InitialThrottle)
{
	// Start already spooled to the initial throttle; otherwise the first seconds
	// of every episode would be spent spooling up from the previous engine state.
	CurrentThrottle = FMath::Clamp(InitialThrottle, 0.0f, 1.0f);
	CurrentThrustN = 0.0f;
	LastTorqueWorldNm = FVector::ZeroVector;
	LastForceWorldN = FVector::ZeroVector;
}