// ThrustComponent.cpp
#include "ThrustComponent.h"

#include "AeroState.h"


UThrustComponent::UThrustComponent()
{
	PrimaryComponentTick.bCanEverTick = false;
}

void UThrustComponent::ApplyForce(float Throttle, UPrimitiveComponent* Body, const FAeroState& Aero, float DeltaTime)
{
	if (!IsValid(Body) || !Body->IsSimulatingPhysics() || !Aero.bValid)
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
	CurrentThrustN = MaxThrustN * CurrentThrottle * FMath::Pow(DensityRatio, (double)DensityExponent);

	// N -> Unreal force units (kg*cm/s^2).
	const FVector ForceUU = Body->GetForwardVector() * CurrentThrustN * 100.0;

	if (EngineOffsetLocal.IsNearlyZero())
	{
		Body->AddForce(ForceUU);
	}
	else
	{
		Body->AddForceAtLocation(ForceUU, Body->GetComponentTransform().TransformPosition(EngineOffsetLocal));
	}
}