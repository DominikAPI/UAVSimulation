// RaycastSensorComponent.cpp
#include "RaycastSensorComponent.h"

#include "CollisionQueryParams.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"

URaycastSensorComponent::URaycastSensorComponent()
{
	PrimaryComponentTick.bCanEverTick = false;

	auto AddRing = [this](float ConeDeg, int32 Count, float RollDeg, float RangeM)
		{
			FRaycastRing Ring;
			Ring.ConeAngleDeg = ConeDeg;
			Ring.RayCount = Count;
			Ring.RollOffsetDeg = RollDeg;
			Ring.MaxRangeM = RangeM;
			Rings.Add(Ring);
		};

	// Forward-biased layout for a fixed-wing aircraft: long range ahead,
	// shorter range off-axis, one ray below the belly. 16 rays in total.
	AddRing(0.f, 1, 0.f, 1000.f);
	AddRing(15.f, 6, 0.f, 700.f);
	AddRing(40.f, 8, 22.5f, 400.f);
	AddRing(90.f, 1, -90.f, 400.f);
}

void URaycastSensorComponent::OnRegister()
{
	Super::OnRegister();
	BuildDirections();
}

void URaycastSensorComponent::BuildDirections()
{
	LocalDirections.Reset();
	MaxRangesCm.Reset();

	for (const FRaycastRing& Ring : Rings)
	{
		const float Cone = FMath::DegreesToRadians(Ring.ConeAngleDeg);

		for (int32 i = 0; i < Ring.RayCount; ++i)
		{
			const float Phi = FMath::DegreesToRadians(
				Ring.RollOffsetDeg + 360.f * static_cast<float>(i) / static_cast<float>(Ring.RayCount));

			LocalDirections.Add(FVector(
				FMath::Cos(Cone),
				FMath::Sin(Cone) * FMath::Cos(Phi),
				FMath::Sin(Cone) * FMath::Sin(Phi)));

			MaxRangesCm.Add(Ring.MaxRangeM * 100.f);
		}
	}

	Readings.Init(0.f, LocalDirections.Num());
}

void URaycastSensorComponent::UpdateSensor()
{
	UWorld* World = GetWorld();
	if (World == nullptr)
	{
		return;
	}

	FCollisionQueryParams Params(SCENE_QUERY_STAT(UAVRaycastSensor), false, GetOwner());

	const FTransform& Xf = GetComponentTransform();
	const FVector Origin = Xf.GetLocation();

	for (int32 i = 0; i < LocalDirections.Num(); ++i)
	{
		const FVector Dir = Xf.TransformVectorNoScale(LocalDirections[i]);
		const FVector End = Origin + Dir * MaxRangesCm[i];

		FHitResult Hit;
		const bool bHit = World->LineTraceSingleByChannel(Hit, Origin, End, TraceChannel, Params);

		// Proximity encoding: closer obstacles produce larger values.
		Readings[i] = bHit ? 1.f - Hit.Time : 0.f;

		if (bDrawDebug)
		{
			DrawDebugLine(World, Origin, bHit ? Hit.ImpactPoint : End,
				bHit ? FColor::Red : FColor::Green, false, 0.1f, 0, 3.f);
		}
	}

	// AGL is measured along world down, independent of the aircraft's attitude.
	const FVector GroundEnd = Origin - FVector::UpVector * AGLMaxRangeM * 100.f;
	FHitResult GroundHit;
	AGLMeters = World->LineTraceSingleByChannel(GroundHit, Origin, GroundEnd, TraceChannel, Params)
		? GroundHit.Distance / 100.f
		: AGLMaxRangeM;

	// Log scaling keeps resolution near the ground while still covering high altitudes.
	NormalizedAGL = FMath::Loge(1.f + AGLMeters / 10.f) / FMath::Loge(1.f + AGLMaxRangeM / 10.f);


}