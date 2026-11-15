#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"

#include "AeroState.h"
#include "WingGeometry.h"

#include "LiftComponent.generated.h"



/** Angle-of-attack dependent aerodynamic coefficients. */
struct FLiftCoefficients
{
	float CL = 0.0f;

	/** Drag due to lift: induced drag (attached flow) or flat-plate drag (separated flow). Excludes CD0. */
	float CDLift = 0.0f;

	/** 0 = attached flow, +1 / -1 = fully separated on the positive / negative side. */
	float SignedStallDepth = 0.0f;
};

UCLASS(ClassGroup = (Custom), meta = (BlueprintSpawnableComponent))
class UAVSIMULATION_API ULiftComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	ULiftComponent();

	/** Lift coefficient at zero angle of attack (camber). 0 = symmetric airfoil. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Lift")
	float ZeroAlphaLiftCoefficient = 0.2f;

	/** 2D airfoil lift slope per radian (thin-airfoil theory: 2*pi). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Lift", meta = (ClampMin = "1.0"))
	float SectionLiftSlope = 6.2832f;

	/** Angle of attack (deg) where the attached-flow region ends (positive side). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Lift|Stall", meta = (ClampMin = "1.0", ClampMax = "30.0"))
	float StallAngleDeg = 14.0f;

	/** Angle range (deg) over which the stall pitch break builds up. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Lift|Stall", meta = (ClampMin = "0.5", ClampMax = "15.0"))
	float StallTransitionDeg = 6.0f;

	/** Flat-plate drag coefficient at 90 deg. Rough value for a finite wing: 1.11 + 0.018 * AR. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Lift|Stall", meta = (ClampMin = "0.5"))
	float PostStallMaxDragCoefficient = 1.25f;

	/** Applies lift to the body and returns the coefficients used (feed CDLift to the drag, stall depth to the moments). */
	FLiftCoefficients ComputeForce(const FCustomRigidBodyState& Body, const FAeroState& Aero, const FWingGeometry& Wing);

	FLiftCoefficients ComputeCoefficients(float AlphaRad, const FWingGeometry& Wing) const;

	/** Clears the last outputs; lift itself is stateless. Physics thread only. */
	void ResetState();

	/** Scans the CL curve for the maximum; for the flight computer's stall protection. */
	void GetStallLimits(const FWingGeometry& Wing, float& OutCLMax, float& OutAlphaAtCLMaxRad) const;

	float GetLastLiftCoefficient() const { return LastCoefficients.CL; }
	float GetLastStallDepth() const { return LastCoefficients.SignedStallDepth; }
	float GetLastLiftN() const { return LastLiftN; }
	FVector GetLastForceWorldN() const { return LastForceWorldN; }

private:
	FLiftCoefficients LastCoefficients;
	float LastLiftN = 0.0f;
	FVector LastForceWorldN = FVector::ZeroVector;
};