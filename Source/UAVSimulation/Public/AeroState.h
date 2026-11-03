#pragma once

#include "CoreMinimal.h"
#include "AeroState.generated.h"

/** Rigid body state read on the physics thread. Unreal units (cm, cm/s, rad/s), world frame. */
USTRUCT(BlueprintType)
struct FCustomRigidBodyState
{
	GENERATED_BODY()

	FVector PositionCm = FVector::ZeroVector;
	FQuat Rotation = FQuat::Identity;
	FVector VelocityCmS = FVector::ZeroVector;
	FVector AngularVelocityRad = FVector::ZeroVector;
	double MassKg = 0.0;

	FVector Forward() const { return Rotation.GetForwardVector(); }
	FVector Right() const { return Rotation.GetRightVector(); }
	FVector ToBody(const FVector& World) const { return Rotation.UnrotateVector(World); }
	FVector ToWorld(const FVector& Local) const { return Rotation.RotateVector(Local); }
};

/** The airframe's air-relative state. SI units; world frame unless noted. */
USTRUCT(BlueprintType)
struct FAeroState
{
	GENERATED_BODY()

	static constexpr double SeaLevelDensity = 1.225; // kg/m^3

	FVector AirVelocityMS = FVector::ZeroVector;
	double AirspeedMS = 0.0;
	double AirDensity = SeaLevelDensity;
	double DynamicPressure = 0.0;
	double AlphaRad = 0.0;
	double BetaRad = 0.0;
	double AltitudeM = 0.0;
	bool bValid = false;

	// Body angular rates, aerospace sign convention (rad/s)
	double RollRateRad = 0.0;   // p: right wing down positive
	double PitchRateRad = 0.0;  // q: nose up positive
	double YawRateRad = 0.0;    // r: nose right positive

	static double IsaDensity(double AltitudeM)
	{
		const double H = FMath::Clamp(AltitudeM, 0.0, 11000.0);
		const double TempK = 288.15 - 0.0065 * H;
		return SeaLevelDensity * FMath::Pow(TempK / 288.15, 4.2559);
	}

	static FAeroState Compute(const FCustomRigidBodyState& Body, const FVector& WindMS, double OriginAltitudeM)
	{
		FAeroState S;

		S.AltitudeM = OriginAltitudeM + Body.PositionCm.Z / 100.0;
		S.AirDensity = IsaDensity(S.AltitudeM);

		S.AirVelocityMS = Body.VelocityCmS / 100.0 - WindMS;
		S.AirspeedMS = S.AirVelocityMS.Size();
		S.DynamicPressure = 0.5 * S.AirDensity * FMath::Square(S.AirspeedMS);

		// Unreal is left-handed: positive rotation about +X lifts the right wing,
		// about +Y pitches the nose down, about +Z yaws the nose right.
		const FVector OmegaBody = Body.ToBody(Body.AngularVelocityRad);
		S.RollRateRad = -OmegaBody.X;
		S.PitchRateRad = -OmegaBody.Y;
		S.YawRateRad = OmegaBody.Z;

		if (S.AirspeedMS > KINDA_SMALL_NUMBER)
		{
			// Body frame: X forward, Y right, Z up
			const FVector VBody = Body.ToBody(S.AirVelocityMS);
			S.AlphaRad = FMath::Atan2(-VBody.Z, VBody.X);
			S.BetaRad = FMath::Asin(FMath::Clamp(VBody.Y / S.AirspeedMS, -1.0, 1.0));
		}

		S.bValid = (Body.MassKg > 0.0);
		return S;
	}
};