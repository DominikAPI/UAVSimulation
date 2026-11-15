// UAVScenarioComponent.cpp
#include "UAVScenarioComponent.h"

#include "Engine/World.h"
#include "UAVTargetPoint.h"
#include "EngineUtils.h"
#include "LandscapeProxy.h"

void UUAVScenarioComponent::BeginPlay()
{
	Super::BeginPlay();

	if (bArenaFromLandscape)
	{
		FBox LandscapeBounds(ForceInit);
		for (TActorIterator<ALandscapeProxy> It(GetWorld()); It; ++It)
		{
			LandscapeBounds += It->GetComponentsBoundingBox();
		}

		if (LandscapeBounds.IsValid)
		{
			// Leave room above the terrain for the high-altitude curriculum stage.
			LandscapeBounds.Max.Z += ArenaCeilingAboveTerrainM * 100.0;
			ArenaBounds = LandscapeBounds;
		}
	}

	UE_LOG(LogTemp, Log, TEXT("Arena bounds: %s"), *ArenaBounds.ToString());

	if (Seed != 0)
	{
		Rng.Initialize(Seed);
	}
	else
	{
		Rng.GenerateNewSeed();
	}

	if (TargetClass == nullptr)
	{
		TargetClass = AUAVTargetPoint::StaticClass();
	}
}

UUAVScenarioComponent::FStageParams UUAVScenarioComponent::GetStageParams() const
{
	switch (Stage)
	{
	case EUAVCurriculumStage::StaticOpenSky:
		// Above the highest terrain and buildings: obstacles are effectively absent.
		return { FVector2D(1500.f, 3000.f), FVector2D(1000.f, 2500.f), 45.f, FVector2D::ZeroVector };
	case EUAVCurriculumStage::StaticWithTerrain:
		return { FVector2D(150.f, 1500.f), FVector2D(1000.f, 2500.f), 120.f, FVector2D::ZeroVector };
	case EUAVCurriculumStage::MovingStraight:
	default:
		return { FVector2D(150.f, 1500.f), FVector2D(1000.f, 2500.f), 180.f, FVector2D(20.f, 60.f) };
	}
}

void UUAVScenarioComponent::ResetAgent(AUAVActor& UAV, int32 AgentId)
{
	const FStageParams Params = GetStageParams();
	const FUAVSpawnState Spawn = SampleUAVSpawn(Params);

	UAV.ResetToState(Spawn);

	AUAVTargetPoint* Target = GetOrSpawnTarget(AgentId);
	UE_LOG(LogTemp, Log, TEXT("Scenario agent %d: target=%s, class=%s"),
		AgentId, Target ? *Target->GetName() : TEXT("null"), *GetNameSafe(TargetClass));

	if (Target != nullptr)
	{
		PlaceTarget(*Target, Spawn, Params);
		UAV.SetCurrentTarget(Target);
		UE_LOG(LogTemp, Log, TEXT("  placed at %s, active=%d, UAV sees target=%d"),
			*Target->GetActorLocation().ToString(), Target->IsTargetActive(), UAV.GetCurrentTarget() != nullptr);
	}
}

FUAVSpawnState UUAVScenarioComponent::SampleUAVSpawn(const FStageParams& Params)
{
	const FBox Bounds = GetSpawnBounds();
	const FVector2D XY(
		Rng.FRandRange(Bounds.Min.X, Bounds.Max.X),
		Rng.FRandRange(Bounds.Min.Y, Bounds.Max.Y));

	const double GroundCm = TraceGroundHeightCm(XY);
	const double AGLCm = Rng.FRandRange(Params.SpawnAGLM.X, Params.SpawnAGLM.Y) * 100.0;

	FUAVSpawnState Spawn;
	Spawn.LocationCm = FVector(XY.X, XY.Y, FMath::Min(GroundCm + AGLCm, Bounds.Max.Z));
	Spawn.Rotation = FRotator(0.0, Rng.FRandRange(-180.0, 180.0), 0.0); // level, random heading
	Spawn.AirspeedMS = Rng.FRandRange(SpawnAirspeedMS.X, SpawnAirspeedMS.Y);
	Spawn.Throttle = SpawnThrottle;
	return Spawn;
}

void UUAVScenarioComponent::PlaceTarget(
	AUAVTargetPoint& Target, const FUAVSpawnState& Spawn, const FStageParams& Params)
{
	// Direction relative to the UAV heading: bearing within the cone, small elevation.
	const double Bearing = Rng.FRandRange(-Params.TargetConeDeg, Params.TargetConeDeg);
	const double Elevation = Rng.FRandRange(-MaxTargetElevationDeg, MaxTargetElevationDeg);
	const FVector Direction = FRotator(Elevation, Spawn.Rotation.Yaw + Bearing, 0.0).Vector();
	const double DistanceCm = Rng.FRandRange(Params.TargetDistanceM.X, Params.TargetDistanceM.Y) * 100.0;

	FVector Location = GetSpawnBounds().GetClosestPointTo(Spawn.LocationCm + Direction * DistanceCm);

	// Never inside terrain or a building.
	const double GroundCm = TraceGroundHeightCm(FVector2D(Location));
	Location.Z = FMath::Max(Location.Z, GroundCm + MinTargetAGLM * 100.0);

	FVector Velocity = FVector::ZeroVector;
	if (Params.TargetSpeedMS.Y > 0.f)
	{
		// Horizontal straight-line motion in a random direction.
		const double Heading = Rng.FRandRange(-180.0, 180.0);
		const double Speed = Rng.FRandRange(Params.TargetSpeedMS.X, Params.TargetSpeedMS.Y);
		Velocity = FRotator(0.0, Heading, 0.0).Vector() * Speed * 100.0;
	}

	Target.SetActorLocation(Location, false, nullptr, ETeleportType::TeleportPhysics);
	Target.SetTargetVelocity(Velocity);
	Target.SetTargetCaptureRadius(TargetCaptureRadiusM * 100.f);
	Target.SetTargetActive(true);
}

AUAVTargetPoint* UUAVScenarioComponent::GetOrSpawnTarget(int32 AgentId)
{
	if (TObjectPtr<AUAVTargetPoint>* Existing = Targets.Find(AgentId))
	{
		if (IsValid(*Existing))
		{
			return *Existing;
		}
	}

	UWorld* World = GetWorld();
	if (World == nullptr)
	{
		UE_LOG(LogTemp, Error, TEXT("GetOrSpawnTarget: no world."));
		return nullptr;
	}

	FActorSpawnParameters Params;
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;

	AUAVTargetPoint* Target = World->SpawnActor<AUAVTargetPoint>(TargetClass, FTransform::Identity, Params);
	if (Target == nullptr)
	{
		UE_LOG(LogTemp, Error, TEXT("GetOrSpawnTarget: SpawnActor failed for %s (see LogSpawn)."),
			*GetNameSafe(TargetClass));
		return nullptr; // do not cache a null entry
	}

	Targets.Add(AgentId, Target);
	return Target;
}

double UUAVScenarioComponent::TraceGroundHeightCm(const FVector2D& XYCm) const
{
	const FVector Start(XYCm.X, XYCm.Y, ArenaBounds.Max.Z);
	const FVector End(XYCm.X, XYCm.Y, ArenaBounds.Min.Z);

	FHitResult Hit;
	FCollisionQueryParams Params(SCENE_QUERY_STAT(UAVScenarioGround), false);

	// Static geometry only (landscape, buildings, foliage): UAVs and targets never count as ground.
	const FCollisionObjectQueryParams ObjectParams(ECC_UAV_Sensor);

	if (GetWorld()->LineTraceSingleByObjectType(Hit, Start, End, ObjectParams, Params))
	{
		return Hit.ImpactPoint.Z;
	}
	return ArenaBounds.Min.Z;
}