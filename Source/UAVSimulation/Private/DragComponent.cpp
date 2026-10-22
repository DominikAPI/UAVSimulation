#include "DragComponent.h"

#include "WingGeometry.h"
#include "AeroState.h"


UDragComponent::UDragComponent()
{
	PrimaryComponentTick.bCanEverTick = false;
}

void UDragComponent::ApplyForce(UPrimitiveComponent* Body, const FAeroState& Aero, const FWingGeometry& Wing,
	float DeltaTime, float LiftDependentCD, float SpeedBrakeCmd)
{
	if (!IsValid(Body) || !Body->IsSimulatingPhysics() || !Aero.bValid)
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
	const double MaxAngleRad = FMath::DegreesToRadians(SpeedBrakeMaxAngleDeg);
	const double ProjectedFraction = FMath::Sin(SpeedBrakeDeployment * MaxAngleRad) / FMath::Sin(MaxAngleRad);
	const double BrakeCD = SpeedBrakeMaxDeltaCD * ProjectedFraction;

	double DragN = Aero.DynamicPressure * Wing.AreaM2 * (ZeroLiftDragCoefficient + LiftDependentCD + BrakeCD);

	if (DeltaTime > KINDA_SMALL_NUMBER)
	{
		DragN = FMath::Min(DragN, (double)Body->GetMass() * Aero.AirspeedMS / DeltaTime);
	}

	Body->AddForce(-Aero.AirVelocityMS.GetSafeNormal() * DragN * 100.0);
}