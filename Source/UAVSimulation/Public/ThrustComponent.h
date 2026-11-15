// ThrustComponent.h
#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"

#include "AeroState.h"

#include "ThrustComponent.generated.h"


UCLASS(ClassGroup = (Custom), meta = (BlueprintSpawnableComponent))
class UAVSIMULATION_API UThrustComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UThrustComponent();

	/** Sea-level static thrust at 100% throttle, in newtons. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Thrust", meta = (ClampMin = "0.0"))
	float MaxThrustN = 1000.0f;

	/** Density lapse: T = T0 * (rho/rho0)^n. About 0.7 is a decent turbojet approximation. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Thrust", meta = (ClampMin = "0.0", ClampMax = "1.5"))
	float DensityExponent = 0.7f;

	/** Engine spool-up time constant in seconds (0 = instant). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Thrust", meta = (ClampMin = "0.0"))
	float SpoolTimeConstantS = 1.0f;

	/** Engine position in the body's local space (cm). Zero = centre of mass. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Thrust")
	FVector EngineOffsetLocal = FVector::ZeroVector;

	/** Computes thrust force and torque. Does not apply them. */
	void ComputeForce(float Throttle, const FCustomRigidBodyState& Body, const FAeroState& Aero, float DeltaTime);

	/** Restores the engine for a new episode. Physics thread only. */
	void ResetState(float InitialThrottle);

	float GetCurrentThrottle() const { return CurrentThrottle; }
	float GetCurrentThrustN() const { return CurrentThrustN; }
	FVector GetLastTorqueWorldNm() const { return LastTorqueWorldNm; }
	FVector GetLastForceWorldN() const { return LastForceWorldN; }

private:
	float CurrentThrottle = 0.0f; // after spool-up lag
	float CurrentThrustN = 0.0f;
	FVector LastTorqueWorldNm = FVector::ZeroVector;
	FVector LastForceWorldN = FVector::ZeroVector;
};