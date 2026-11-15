// DragComponent.cpp
#include "DragComponent.h"


UDragComponent::UDragComponent()
{
	PrimaryComponentTick.bCanEverTick = false;
}

void UDragComponent::ComputeForce(const FCustomRigidBodyState& Body, const FAeroState& Aero, const FWingGeometry& Wing,
	float DeltaTime, float LiftDependentCD, float SpeedBrakeCmd)
{
	LastForceWorldN = FVector::ZeroVector;

	if (!Aero.bValid)
	{
		return;
	}

	// Speed brake actuator: constant-rate travel.
	const float Target = FMath::Clamp(SpeedBrakeCmd, 0.0f, 1.0f);
	const float MaxStep = DeltaTime / FMath::Max(SpeedBrakeTravelTimeS, 0.01f);
	SpeedBrakeDeployment += FMath::Clamp(Target - SpeedBrakeDeployment, -MaxStep, MaxStep);

	if (Aero.AirspeedMS <= KINDA_SMALL_NUMBER)
	{
		return;
	}

	// Panel projected area ~ sin(panel angle).
	const double MaxAngleRad = FMath::DegreesToRadians(static_cast<double>(SpeedBrakeMaxAngleDeg));
	const double ProjectedFraction = FMath::Sin(SpeedBrakeDeployment * MaxAngleRad) / FMath::Sin(MaxAngleRad);
	const double BrakeCD = SpeedBrakeMaxDeltaCD * ProjectedFraction;

	double DragN = Aero.DynamicPressure * Wing.AreaM2 * (ZeroLiftDragCoefficient + LiftDependentCD + BrakeCD);

	// Stability clamp: one step must not remove more speed than the body has.
	if (DeltaTime > KINDA_SMALL_NUMBER)
	{
		DragN = FMath::Min(DragN, Body.MassKg * Aero.AirspeedMS / DeltaTime);
	}

	LastForceWorldN = -Aero.AirVelocityMS.GetSafeNormal() * DragN;
}

void UDragComponent::ResetState()
{
	SpeedBrakeDeployment = 0.0f;
	LastForceWorldN = FVector::ZeroVector;
}