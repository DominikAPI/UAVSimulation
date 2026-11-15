// DragComponent.h
#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"

#include "AeroState.h"
#include "WingGeometry.h"

#include "DragComponent.generated.h"

UCLASS(ClassGroup = (Custom), meta = (BlueprintSpawnableComponent))
class UAVSIMULATION_API UDragComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UDragComponent();

	/** Zero-lift drag coefficient (fuselage + tail + wing profile), referenced to the wing area. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Drag", meta = (ClampMin = "0.0"))
	float ZeroLiftDragCoefficient = 0.03f;

	/** Extra drag coefficient (wing-area referenced) with the speed brake fully deployed. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Drag|Speed Brake", meta = (ClampMin = "0.0"))
	float SpeedBrakeMaxDeltaCD = 0.06f;

	/** Panel angle at full deployment (deg). Projected area scales with sin(angle). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Drag|Speed Brake", meta = (ClampMin = "10.0", ClampMax = "90.0"))
	float SpeedBrakeMaxAngleDeg = 60.0f;

	/** Seconds for a full retracted-to-deployed travel. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Drag|Speed Brake", meta = (ClampMin = "0.1"))
	float SpeedBrakeTravelTimeS = 1.5f;

	/** Computes the drag force. Does not apply it. */
	void ComputeForce(const FCustomRigidBodyState& Body, const FAeroState& Aero, const FWingGeometry& Wing,
		float DeltaTime, float LiftDependentCD = 0.0f, float SpeedBrakeCmd = 0.0f);

	/** Retracts the speed brake for a new episode. Physics thread only. */
	void ResetState();

	/** Actual (post-actuator) deployment, 0 = retracted, 1 = fully deployed. */
	float GetSpeedBrakeDeployment() const { return SpeedBrakeDeployment; }
	FVector GetLastForceWorldN() const { return LastForceWorldN; }

private:
	float SpeedBrakeDeployment = 0.0f;
	FVector LastForceWorldN = FVector::ZeroVector;
};