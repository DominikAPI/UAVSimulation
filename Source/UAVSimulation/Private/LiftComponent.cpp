#include "LiftComponent.h"

#include "AeroState.h"
#include "WingGeometry.h"

ULiftComponent::ULiftComponent()
{
	PrimaryComponentTick.bCanEverTick = false;
}

FLiftCoefficients ULiftComponent::ComputeCoefficients(float AlphaRad, const FWingGeometry& Wing) const
{
	const float AR = Wing.GetAspectRatio();
	const float InducedK = 1.0f / (UE_PI * Wing.OswaldEfficiency * AR);

	// Finite-wing lift slope: a = a0 / (1 + a0 / (pi * e * AR))
	const float CLAlpha = SectionLiftSlope / (1.0f + SectionLiftSlope * InducedK);

	// Work relative to the zero-lift angle, so the stall model is symmetric.
	const float AlphaZeroLift = -ZeroAlphaLiftCoefficient / CLAlpha;
	const float A = AlphaRad - AlphaZeroLift;
	const float AStall = FMath::DegreesToRadians(StallAngleDeg) - AlphaZeroLift; // > 0

	const float Sign = (A >= 0.0f) ? 1.0f : -1.0f;
	const float AbsA = FMath::Abs(A);

	FLiftCoefficients Out;

	// Attached flow.
	if (AbsA <= AStall)
	{
		Out.CL = CLAlpha * A;
		Out.CDLift = InducedK * Out.CL * Out.CL;
		return Out;
	}

	// Separated flow: Viterna-Corrigan post-stall extension.
	// CL = (CDmax / 2) * sin(2A) + A2 * cos^2(A) / sin(A),  CD = CDmax * sin^2(A)
	// A2 makes CL continuous at the stall angle. Beyond 90 deg only the flat-plate term remains.
	const float CDMax = PostStallMaxDragCoefficient;
	const float SinA = FMath::Sin(AbsA);
	const float CosA = FMath::Cos(AbsA);

	float CLMagnitude = 0.5f * CDMax * FMath::Sin(2.0f * AbsA);
	if (AbsA < 0.5f * UE_PI)
	{
		const float SinS = FMath::Sin(AStall);
		const float CosS = FMath::Cos(AStall);
		const float A2 = (CLAlpha * AStall - CDMax * SinS * CosS) * SinS / (CosS * CosS);
		CLMagnitude += A2 * CosA * CosA / SinA;
	}

	Out.CL = Sign * CLMagnitude;
	Out.CDLift = CDMax * SinA * SinA;

	// How deep into the stall are we (drives the pitch break).
	const float WidthRad = FMath::DegreesToRadians(StallTransitionDeg);
	Out.SignedStallDepth = Sign * FMath::SmoothStep(AStall, AStall + WidthRad, AbsA);

	return Out;
}

void ULiftComponent::GetStallLimits(const FWingGeometry& Wing, float& OutCLMax, float& OutAlphaAtCLMaxRad) const
{
	OutCLMax = -FLT_MAX;
	OutAlphaAtCLMaxRad = 0.0f;

	for (float AlphaDeg = 0.0f; AlphaDeg <= 40.0f; AlphaDeg += 0.1f)
	{
		const float AlphaRad = FMath::DegreesToRadians(AlphaDeg);
		const float CL = ComputeCoefficients(AlphaRad, Wing).CL;
		if (CL > OutCLMax)
		{
			OutCLMax = CL;
			OutAlphaAtCLMaxRad = AlphaRad;
		}
	}
}

FLiftCoefficients ULiftComponent::ApplyForce(UPrimitiveComponent* Body, const FAeroState& Aero, const FWingGeometry& Wing)
{
	LastCoefficients = FLiftCoefficients();
	LastLiftN = 0.0f;

	if (!IsValid(Body) || !Body->IsSimulatingPhysics() || !Aero.bValid || Aero.AirspeedMS <= KINDA_SMALL_NUMBER)
	{
		return LastCoefficients;
	}

	LastCoefficients = ComputeCoefficients(static_cast<float>(Aero.AlphaRad), Wing);

	double LiftN = Aero.DynamicPressure * Wing.AreaM2 * LastCoefficients.CL;

	const double MaxLiftN = MaxLoadFactor * Body->GetMass() * 9.80665;
	LiftN = FMath::Clamp(LiftN, -MaxLiftN, MaxLiftN);
	LastLiftN = static_cast<float>(LiftN);

	// Lift is perpendicular to the airflow and to the wing span axis.
	const FVector Airflow = Aero.AirVelocityMS.GetSafeNormal();
	const FVector LiftDir = FVector::CrossProduct(Airflow, Body->GetRightVector()).GetSafeNormal();
	if (!LiftDir.IsNearlyZero())
	{
		Body->AddForce(LiftDir * LiftN * 100.0); // N -> Unreal force units
	}

	return LastCoefficients;
}