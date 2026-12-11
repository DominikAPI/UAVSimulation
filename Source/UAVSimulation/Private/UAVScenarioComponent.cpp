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

UUAVScenarioComponent::FStageParams UUAVScenarioComponent::GetStageParams(const EUAVCurriculumStage InStage) const
{
	switch (InStage)
	{
	case EUAVCurriculumStage::StaticHigh:
		return { {1500.f, 3000.f}, {1000.f, 2500.f}, {1500.f, 3000.f},  45.f, 15.f, {0.f, 0.f},   false };
	case EUAVCurriculumStage::StaticMedium:
		return { { 300.f,  800.f}, {1000.f, 2500.f}, { 150.f,  500.f},  90.f, 20.f, {0.f, 0.f},   false };
	case EUAVCurriculumStage::StaticLow:
		return { { 150.f,  400.f}, {1000.f, 2500.f}, {  30.f,  150.f}, 120.f, 25.f, {0.f, 0.f},   false };
	case EUAVCurriculumStage::MovingMedium:
		return { { 400.f, 1000.f}, {1500.f, 3000.f}, { 200.f,  600.f}, 120.f, 20.f, {20.f, 40.f}, false };
	case EUAVCurriculumStage::MovingLow:
	default:
		return { { 200.f,  500.f}, {1500.f, 3000.f}, {  40.f,  150.f}, 180.f, 25.f, {20.f, 50.f}, true };
	}
}

void UUAVScenarioComponent::ResetAgent(AUAVActor& UAV, int32 AgentId)
{
	const FStageParams Params = GetStageParams(SampleStage());
	const FUAVSpawnState Spawn = SampleUAVSpawn(Params);
	UAV.ResetToState(Spawn);

	if (AUAVTargetPoint* Target = GetOrSpawnTarget(AgentId))
	{
		PlaceTarget(*Target, Spawn, Params);
		UAV.SetCurrentTarget(Target);
	}
}

void UUAVScenarioComponent::RetargetAgent(AUAVActor& UAV, int32 AgentId)
{
	const FAgentStateSnapshot State = UAV.GetAgentState();

	// The current flight state stands in for the spawn: the new target lies ahead within the stage's cone.
	FUAVSpawnState Current;
	Current.LocationCm = State.Body.PositionCm;
	Current.Rotation = FRotator(0.0, State.Body.VelocityCmS.Rotation().Yaw, 0.0);
	Current.AirspeedMS = static_cast<float>(State.AirspeedMS);

	if (AUAVTargetPoint* Target = GetOrSpawnTarget(AgentId))
	{
		PlaceTarget(*Target, Current, GetStageParams(SampleStage()));
		UAV.SetCurrentTarget(Target);
	}
}

EUAVCurriculumStage UUAVScenarioComponent::SampleStage()
{
	// Replay earlier stages so the skills learned there are not forgotten.
	const int32 Current = static_cast<int32>(Stage);
	if ((Current > 0) && (Rng.FRand() < ReplayFraction))
	{
		return static_cast<EUAVCurriculumStage>(Rng.RandRange(0, Current - 1));
	}
	return Stage;
}

FUAVSpawnState UUAVScenarioComponent::SampleUAVSpawn(const FStageParams& Params)
{
	const FBox Bounds = GetSpawnBounds();

	FUAVSpawnState Spawn;
	Spawn.AirspeedMS = Rng.FRandRange(SpawnAirspeedMS.X, SpawnAirspeedMS.Y);
	Spawn.Throttle = SpawnThrottle;

	// Retry until straight flight is clear for the first seconds; the last attempt is used anyway.
	for (int32 Attempt = 0; Attempt < MaxPlacementAttempts; ++Attempt)
	{
		const FVector2D XY(Rng.FRandRange(Bounds.Min.X, Bounds.Max.X), Rng.FRandRange(Bounds.Min.Y, Bounds.Max.Y));
		const double GroundCm = TraceGroundHeightCm(XY);
		const double AGLCm = Rng.FRandRange(Params.SpawnAGLM.X, Params.SpawnAGLM.Y) * 100.0;

		Spawn.LocationCm = FVector(XY.X, XY.Y, FMath::Min(GroundCm + AGLCm, Bounds.Max.Z));
		Spawn.Rotation = FRotator(0.0, Rng.FRandRange(-180.0, 180.0), 0.0);

		const FVector ClearEnd = Spawn.LocationCm + Spawn.Rotation.Vector() * (SpawnClearanceM * 100.0);
		if (IsSegmentClear(Spawn.LocationCm, ClearEnd))
		{
			break;
		}
	}
	return Spawn;
}

bool UUAVScenarioComponent::IsSegmentClear(const FVector& From, const FVector& To) const
{
	FHitResult Hit;
	FCollisionQueryParams QueryParams(SCENE_QUERY_STAT(UAVScenarioClearance), false);
	return !GetWorld()->LineTraceSingleByChannel(Hit, From, To, ECC_UAV_Sensor, QueryParams);
}

void UUAVScenarioComponent::PlaceTarget(
	AUAVTargetPoint& Target, const FUAVSpawnState& Spawn, const FStageParams& Params)
{
	const FBox Bounds = GetSpawnBounds();
	const FVector2D SpawnXY(Spawn.LocationCm);
	const double TanMaxElevation = FMath::Tan(FMath::DegreesToRadians(Params.MaxElevationDeg));
	FVector Location = Spawn.LocationCm;

	// Prefer placements with a clear line of sight; the last attempt is used anyway.
	for (int32 Attempt = 0; Attempt < MaxPlacementAttempts; ++Attempt)
	{
		const double Bearing = Rng.FRandRange(-Params.TargetConeDeg, Params.TargetConeDeg);
		const FVector2D Direction(FRotator(0.0, Spawn.Rotation.Yaw + Bearing, 0.0).Vector());
		const double DistanceCm = Rng.FRandRange(Params.TargetDistanceM.X, Params.TargetDistanceM.Y) * 100.0;

		FVector2D XY = SpawnXY + Direction * DistanceCm;
		XY.X = FMath::Clamp(XY.X, Bounds.Min.X, Bounds.Max.X);
		XY.Y = FMath::Clamp(XY.Y, Bounds.Min.Y, Bounds.Max.Y);

		const double GroundCm = TraceGroundHeightCm(XY);
		double Z = GroundCm + Rng.FRandRange(Params.TargetAGLM.X, Params.TargetAGLM.Y) * 100.0;

		// Keep the initial line of sight within the stage's elevation limit.
		const double MaxDeltaZCm = FVector2D::Distance(XY, SpawnXY) * TanMaxElevation;
		Z = FMath::Clamp(Z, Spawn.LocationCm.Z - MaxDeltaZCm, Spawn.LocationCm.Z + MaxDeltaZCm);

		// Never inside terrain or above the arena: these win over the elevation limit.
		Z = FMath::Max(Z, GroundCm + MinTargetAGLM * 100.0);
		Z = FMath::Min(Z, Bounds.Max.Z);

		Location = FVector(XY.X, XY.Y, Z);
		if (IsSegmentClear(Spawn.LocationCm, Location))
		{
			break;
		}
	}

	FVector Velocity = FVector::ZeroVector;
	if (Params.TargetSpeedMS.Y > 0.f)
	{
		const double Speed = Rng.FRandRange(Params.TargetSpeedMS.X, Params.TargetSpeedMS.Y) * 100.0;

		// Pick a horizontal heading that keeps the target inside the arena for the lookahead time.
		bool bFound = false;
		for (int32 Attempt = 0; (Attempt < 16) && !bFound; ++Attempt)
		{
			Velocity = FRotator(0.0, Rng.FRandRange(-180.0, 180.0), 0.0).Vector() * Speed;
			bFound = Bounds.IsInsideXY(Location + Velocity * TargetLookaheadS);
		}
		if (!bFound)
		{
			Velocity = (Bounds.GetCenter() - Location).GetSafeNormal2D() * Speed;
		}
	}

	Target.SetActorLocation(Location, false, nullptr, ETeleportType::TeleportPhysics);
	Target.SetMovementBounds(Bounds);   // before SetMotion: the ground traces use it
	Target.SetMotion(Velocity, Params.bTargetFollowsTerrain, MinTargetAGLM * 100.f);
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

FBox UUAVScenarioComponent::GetSpawnBounds() const
{
	// Shrink horizontally only: valleys below "lowest terrain + margin" must stay reachable.
	const FVector Margin(ArenaMarginM * 100.0, ArenaMarginM * 100.0, 0.0);
	return FBox(ArenaBounds.Min + Margin, ArenaBounds.Max - Margin);
}

double UUAVScenarioComponent::TraceGroundHeightCm(const FVector2D& XYCm) const
{
	const FVector Start(XYCm.X, XYCm.Y, ArenaBounds.Max.Z);
	const FVector End(XYCm.X, XYCm.Y, ArenaBounds.Min.Z);

	FHitResult Hit;
	FCollisionQueryParams Params(SCENE_QUERY_STAT(UAVScenarioGround), false);

	// UAV_Sensor is a trace channel: static geometry blocks it, UAVs ignore it.
	if (GetWorld()->LineTraceSingleByChannel(Hit, Start, End, ECC_UAV_Sensor, Params))
	{
		return Hit.ImpactPoint.Z;
	}

	// Inside the landscape bounds this should never happen: make it visible.
	UE_LOG(LogTemp, Warning, TEXT("TraceGroundHeightCm: no ground found at %s"), *XYCm.ToString());
	return ArenaBounds.Min.Z;
}