#pragma once

#include "CoreMinimal.h"
#include "Components/PrimitiveComponent.h"

/** The airframe's air-relative state. SI units; world frame unless noted. */
struct FAeroState
{
	static constexpr double SeaLevelDensity = 1.225; // kg/m^3

	FVector AirVelocityMS = FVector::ZeroVector; // body velocity - wind
	double AirspeedMS = 0.0;
	double AirDensity = SeaLevelDensity;
	double DynamicPressure = 0.0;                // Pa
	double AlphaRad = 0.0;                       // angle of attack
	double BetaRad = 0.0;                        // sideslip
	double AltitudeM = 0.0;
	bool bValid = false;

	// Body angular rates, aerospace sign convention (rad/s)
	double RollRateRad = 0.0;   // p: right wing down positive
	double PitchRateRad = 0.0;  // q: nose up positive
	double YawRateRad = 0.0;    // r: nose right positive

	/** ISA troposphere (0-11 km). */
	static double IsaDensity(double AltitudeM)
	{
		const double H = FMath::Clamp(AltitudeM, 0.0, 11000.0);
		const double TempK = 288.15 - 0.0065 * H;
		return SeaLevelDensity * FMath::Pow(TempK / 288.15, 4.2559);
	}

	static FAeroState Compute(UPrimitiveComponent* Body, const FVector& WindMS, double OriginAltitudeM)
	{
		FAeroState S;
		if (!IsValid(Body) || !Body->IsSimulatingPhysics())
		{
			return S;
		}

		S.AltitudeM = OriginAltitudeM + Body->GetComponentLocation().Z / 100.0;
		S.AirDensity = IsaDensity(S.AltitudeM);

		S.AirVelocityMS = Body->GetPhysicsLinearVelocity() / 100.0 - WindMS;
		S.AirspeedMS = S.AirVelocityMS.Size();
		S.DynamicPressure = 0.5 * S.AirDensity * FMath::Square(S.AirspeedMS);

		if (S.AirspeedMS > KINDA_SMALL_NUMBER)
		{
			// Body frame: X forward, Y right, Z up (the mesh must follow this!)
			const FVector VBody =
				Body->GetComponentTransform().InverseTransformVectorNoScale(S.AirVelocityMS);

			S.AlphaRad = FMath::Atan2(-VBody.Z, VBody.X);
			S.BetaRad = FMath::Asin(FMath::Clamp(VBody.Y / S.AirspeedMS, -1.0, 1.0));

			// Unreal is left-handed: positive numeric rotation about +X lifts the right wing,
			// about +Y pitches the nose down, about +Z yaws the nose right.
			const FVector OmegaBody = Body->GetComponentTransform().InverseTransformVectorNoScale(
				Body->GetPhysicsAngularVelocityInRadians());
			S.RollRateRad = -OmegaBody.X;
			S.PitchRateRad = -OmegaBody.Y;
			S.YawRateRad = OmegaBody.Z;
		}

		S.bValid = true;
		return S;
	}
};