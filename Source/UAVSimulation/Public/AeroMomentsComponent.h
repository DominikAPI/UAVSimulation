#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"

#include "WingGeometry.h"
#include "AeroState.h"

#include "AeroMomentsComponent.generated.h"

/** Aerodynamic moments (pitch/roll/yaw), side force and control surface actuators. */
UCLASS(ClassGroup = (Custom), meta = (BlueprintSpawnableComponent))
class UAVSIMULATION_API UAeroMomentsComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UAeroMomentsComponent();

	// ---- Control surfaces ----
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Control Surfaces", meta = (ClampMin = "1.0", ClampMax = "45.0"))
	float MaxElevatorDeflectionDeg = 25.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Control Surfaces", meta = (ClampMin = "1.0", ClampMax = "45.0"))
	float MaxAileronDeflectionDeg = 20.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Control Surfaces", meta = (ClampMin = "1.0", ClampMax = "45.0"))
	float MaxRudderDeflectionDeg = 25.0f;

	/** Servo first-order lag in seconds (0 = instant). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Control Surfaces", meta = (ClampMin = "0.0"))
	float ServoTimeConstantS = 0.05f;

	/** Servo slew rate limit in deg/s. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Control Surfaces", meta = (ClampMin = "1.0"))
	float ServoRateLimitDegPerS = 200.0f;

	/** The linear derivative models are only trusted up to this alpha/beta (deg); beyond it they saturate. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments", meta = (ClampMin = "5.0", ClampMax = "60.0"))
	float MaxLinearAngleDeg = 30.0f;

	// ---- Pitch: Cm = Cm0 + CmAlpha*alpha + CmQ*qHat + CmElevator*elevatorUp (per radian) ----
	/** Tuned so zero elevator trims at alpha ~2.6 deg (cruise, 200 kg, 60 m/s).*/
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Pitch")
	float Cm0 = 0.036f;

	/** Static longitudinal stability, must be negative. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Pitch")
	float CmAlpha = -0.8f;

	/** Pitch damping, must be negative. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Pitch")
	float CmQ = -10.0f;

	/** Pitch moment per radian of nose-up elevator (positive). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Pitch")
	float CmElevator = 0.9f;

	// ---- Roll: Cl = ClBeta*beta + ClP*pHat + ClR*rHat + ClAileron*aileronRight ----
	/** Dihedral effect, must be negative. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Roll")
	float ClBeta = -0.1f;

	/** Roll damping, must be negative. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Roll")
	float ClP = -0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Roll")
	float ClR = 0.1f;

	/** Roll moment per radian of right-roll aileron (positive). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Roll")
	float ClAileron = 0.15f;

	// ---- Yaw: Cn = CnBeta*beta + CnP*pHat + CnR*rHat + CnAileron*aileronRight + CnRudder*rudderRight ----
	/** Weathercock stability, must be positive. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Yaw")
	float CnBeta = 0.1f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Yaw")
	float CnP = -0.03f;

	/** Yaw damping, must be negative. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Yaw")
	float CnR = -0.15f;

	/** Adverse yaw: negative (right roll command yaws the nose left). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Yaw")
	float CnAileron = -0.01f;

	/** Yaw moment per radian of nose-right rudder (positive). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Yaw")
	float CnRudder = 0.07f;

	// ---- Side force: CY = CyBeta*beta ----
	/** Must be negative (the force opposes the sideslip). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Side Force")
	float CyBeta = -0.6f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Moments|Pitch", meta = (ClampMin = "0.0"))
	float StallPitchBreakCm = 0.12f;

	/** Computes moments and side force. Does not apply them.
	 *  Commands are normalized: elevator +1 = nose up, aileron +1 = roll right, rudder +1 = nose right. */
	void ComputeMoments(const FCustomRigidBodyState& Body, const FAeroState& Aero, const FWingGeometry& Wing,
		float AileronCmd, float ElevatorCmd, float RudderCmd, float SignedStallDepth, float DeltaTime);

	/** Centres the control surfaces for a new episode. Physics thread only. */
	void ResetState();

	/** Actual (post-servo) deflections, normalized [-1, 1]. */
	float GetElevatorDeflection() const { return ElevatorDeflection; }
	float GetAileronDeflection() const { return AileronDeflection; }
	float GetRudderDeflection() const { return RudderDeflection; }

	FVector GetLastTorqueWorldNm() const { return LastTorqueWorldNm; }
	FVector GetLastSideForceWorldN() const { return LastSideForceWorldN; }
	double GetLastCm() const { return LastCm; }
	double GetLastPitchMomentNm() const { return LastPitchMomentNm; }

private:
	static float StepActuator(float Current, float Target, float DeltaTime, float TimeConstantS, float RateLimitPerS);

	float ElevatorDeflection = 0.0f;
	float AileronDeflection = 0.0f;
	float RudderDeflection = 0.0f;

	FVector LastTorqueWorldNm = FVector::ZeroVector;
	FVector LastSideForceWorldN = FVector::ZeroVector;
	double LastCm = 0.0;
	double LastPitchMomentNm = 0.0;
};