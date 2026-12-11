// UAVTargetPoint.cpp
#include "UAVTargetPoint.h"

#include "UAVScenarioComponent.h"

AUAVTargetPoint::AUAVTargetPoint()
{
	PrimaryActorTick.bCanEverTick = true;

	SceneRoot = CreateDefaultSubobject<USceneComponent>(TEXT("SceneRoot"));
	RootComponent = SceneRoot;
}

void AUAVTargetPoint::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	if (HorizontalVelocity.IsNearlyZero() || (DeltaTime <= 0.f))
	{
		CurrentVelocity = FVector::ZeroVector;
		return;
	}

	const FVector OldLocation = GetActorLocation();
	FVector NewLocation = OldLocation + HorizontalVelocity * DeltaTime;

	// Reflect at the arena walls so the target never leaves the play area.
	if (MovementBounds.IsValid)
	{
		for (int32 Axis = 0; Axis < 2; ++Axis)
		{
			if ((NewLocation[Axis] < MovementBounds.Min[Axis]) || (NewLocation[Axis] > MovementBounds.Max[Axis]))
			{
				HorizontalVelocity[Axis] = -HorizontalVelocity[Axis];
				NewLocation[Axis] = FMath::Clamp(NewLocation[Axis], MovementBounds.Min[Axis], MovementBounds.Max[Axis]);
			}
		}
	}

	// Vertical: hold the cruise altitude (or cruise height above ground), climb early for terrain
	// ahead, and never get closer to the ground than the minimum clearance.
	const double GroundNow = TraceGroundZ(NewLocation);
	const double GroundAhead = TraceGroundZ(NewLocation + HorizontalVelocity * TerrainLookaheadS);
	const double FloorZ = FMath::Max(GroundNow, GroundAhead) + MinClearanceCm;
	const double DesiredZ = bFollowTerrain
		? FMath::Max(GroundNow + CruiseAGLCm, FloorZ)
		: FMath::Max(CruiseZ, FloorZ);

	const double MaxStepCm = MaxClimbRateMS * 100.0 * DeltaTime;
	NewLocation.Z = FMath::Clamp(DesiredZ, OldLocation.Z - MaxStepCm, OldLocation.Z + MaxStepCm);

	// Hard guarantee, independent of the climb-rate limit (e.g. at a cliff).
	NewLocation.Z = FMath::Max(NewLocation.Z, GroundNow + MinClearanceCm);
	if (MovementBounds.IsValid)
	{
		NewLocation.Z = FMath::Min(NewLocation.Z, MovementBounds.Max.Z);
	}

	SetActorLocation(NewLocation);
	CurrentVelocity = (NewLocation - OldLocation) / DeltaTime;   // what the ZEM and LOS rate must see
	CachedAGLCm = static_cast<float>(NewLocation.Z - GroundNow);
}

double AUAVTargetPoint::TraceGroundZ(const FVector& Location) const
{
	const double TopZ = MovementBounds.IsValid ? MovementBounds.Max.Z : Location.Z + 1.0e6;
	const double BottomZ = MovementBounds.IsValid ? MovementBounds.Min.Z - 1.0e4 : Location.Z - 1.0e6;

	FHitResult Hit;
	FCollisionQueryParams Params(SCENE_QUERY_STAT(UAVTargetGround), false, this);
	if (GetWorld()->LineTraceSingleByChannel(Hit,
		FVector(Location.X, Location.Y, TopZ), FVector(Location.X, Location.Y, BottomZ), ECC_UAV_Sensor, Params))
	{
		return Hit.ImpactPoint.Z;
	}
	return BottomZ;
}

void AUAVTargetPoint::SetMotion(const FVector& InHorizontalVelocity, const bool bInFollowTerrain, const float InMinClearanceCm)
{
	HorizontalVelocity = FVector(InHorizontalVelocity.X, InHorizontalVelocity.Y, 0.0);
	CurrentVelocity = HorizontalVelocity;
	bFollowTerrain = bInFollowTerrain;
	MinClearanceCm = InMinClearanceCm;

	const FVector Location = GetActorLocation();
	const double GroundZ = TraceGroundZ(Location);
	CruiseZ = Location.Z;
	CruiseAGLCm = Location.Z - GroundZ;
	CachedAGLCm = static_cast<float>(CruiseAGLCm);
}
