#include "AeroMomentsComponent.h"

UAeroMomentsComponent::UAeroMomentsComponent()
{
	PrimaryComponentTick.bCanEverTick = false;
}

float UAeroMomentsComponent::StepActuator(float Current, float Target, float DeltaTime, float TimeConstantS, float RateLimitPerS)
{
	Target = FMath::Clamp(Target, -1.0f, 1.0f);

	float Desired = Target;
	if (TimeConstantS > KINDA_SMALL_NUMBER && DeltaTime > 0.0f)
	{
		Desired = Current + (Target - Current) * (1.0f - FMath::Exp(-DeltaTime / TimeConstantS));
	}

	const float MaxStep = RateLimitPerS * DeltaTime;
	return Current + FMath::Clamp(Desired - Current, -MaxStep, MaxStep);
}

void UAeroMomentsComponent::ComputeMoments(const FCustomRigidBodyState& Body, const FAeroState& Aero, const FWingGeometry& Wing,
	float AileronCmd, float ElevatorCmd, float RudderCmd, float SignedStallDepth, float DeltaTime)
{
	LastTorqueWorldNm = FVector::ZeroVector;
	LastSideForceWorldN = FVector::ZeroVector;
	LastCm = 0.0;
	LastPitchMomentNm = 0.0;

	if (!Aero.bValid)
	{
		return;
	}

	// Servo dynamics (rate limit converted from deg/s to normalized units/s).
	ElevatorDeflection = StepActuator(ElevatorDeflection, ElevatorCmd, DeltaTime, ServoTimeConstantS,
		ServoRateLimitDegPerS / MaxElevatorDeflectionDeg);
	AileronDeflection = StepActuator(AileronDeflection, AileronCmd, DeltaTime, ServoTimeConstantS,
		ServoRateLimitDegPerS / MaxAileronDeflectionDeg);
	RudderDeflection = StepActuator(RudderDeflection, RudderCmd, DeltaTime, ServoTimeConstantS,
		ServoRateLimitDegPerS / MaxRudderDeflectionDeg);

	const double DeltaE = ElevatorDeflection * FMath::DegreesToRadians(static_cast<double>(MaxElevatorDeflectionDeg));
	const double DeltaA = AileronDeflection * FMath::DegreesToRadians(static_cast<double>(MaxAileronDeflectionDeg));
	const double DeltaR = RudderDeflection * FMath::DegreesToRadians(static_cast<double>(MaxRudderDeflectionDeg));

	// Linear derivative models only hold for moderate angles.
	const double MaxAngle = FMath::DegreesToRadians(static_cast<double>(MaxLinearAngleDeg));
	const double Alpha = FMath::Clamp(Aero.AlphaRad, -MaxAngle, MaxAngle);
	const double Beta = FMath::Clamp(Aero.BetaRad, -MaxAngle, MaxAngle);

	// Non-dimensional body rates.
	const double V = FMath::Max(Aero.AirspeedMS, 1.0);
	const double Span = Wing.SpanM;
	const double Chord = Wing.GetMeanChordM();
	const double PHat = Aero.RollRateRad * Span / (2.0 * V);
	const double QHat = Aero.PitchRateRad * Chord / (2.0 * V);
	const double RHat = Aero.YawRateRad * Span / (2.0 * V);

	const double Cm = Cm0 + CmAlpha * Alpha + CmQ * QHat + CmElevator * DeltaE
		- StallPitchBreakCm * SignedStallDepth;
	const double Cl = ClBeta * Beta + ClP * PHat + ClR * RHat + ClAileron * DeltaA;
	const double Cn = CnBeta * Beta + CnP * PHat + CnR * RHat + CnAileron * DeltaA + CnRudder * DeltaR;
	const double Cy = CyBeta * Beta;

	const double QS = Aero.DynamicPressure * Wing.AreaM2;
	const double PitchMomentNm = QS * Chord * Cm; // nose up positive
	const double RollMomentNm = QS * Span * Cl;   // right wing down positive
	const double YawMomentNm = QS * Span * Cn;    // nose right positive
	const double SideForceN = QS * Cy;            // along body +Y (right)

	LastCm = Cm;
	LastPitchMomentNm = PitchMomentNm;

	// Aerospace moments -> Unreal body-frame torque (left-handed, see FAeroState::Compute) -> world.
	const FVector TorqueBodyNm(-RollMomentNm, -PitchMomentNm, YawMomentNm);
	LastTorqueWorldNm = Body.ToWorld(TorqueBodyNm);
	LastSideForceWorldN = Body.Right() * SideForceN;
}

void UAeroMomentsComponent::ResetState()
{
	// Servo lag carries state between steps: start from neutral surfaces.
	ElevatorDeflection = 0.0f;
	AileronDeflection = 0.0f;
	RudderDeflection = 0.0f;

	LastTorqueWorldNm = FVector::ZeroVector;
	LastSideForceWorldN = FVector::ZeroVector;
	LastCm = 0.0;
	LastPitchMomentNm = 0.0;
}