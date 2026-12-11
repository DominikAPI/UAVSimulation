// UAVScenarioComponent.h
#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "UAVActor.h"
#include "UAVScenarioComponent.generated.h"

class AUAVTargetPoint;

constexpr ECollisionChannel ECC_UAV_Sensor = ECC_GameTraceChannel1;

UENUM(BlueprintType)
enum class EUAVCurriculumStage : uint8
{
	StaticHigh,
	StaticMedium,
	StaticLow,
	MovingMedium,
	MovingLow
};

/** Decides where agents and their targets start each episode. */
UCLASS(ClassGroup = (UAV), meta = (BlueprintSpawnableComponent))
class UAVSIMULATION_API UUAVScenarioComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	// Samples a new episode for the agent: UAV spawn state and target placement.
	void ResetAgent(AUAVActor& UAV, int32 AgentId);

	const FBox& GetArenaBounds() const { return ArenaBounds; }

	// Height of the terrain/building top below the given XY, in cm.
	double TraceGroundHeightCm(const FVector2D& XYCm) const;

	// Places a new target for a UAV that keeps flying (inference demo after a hit).
	void RetargetAgent(AUAVActor& UAV, int32 AgentId);

	// Derive the arena from the landscape bounds at BeginPlay.
	UPROPERTY(EditAnywhere, Category = "Scenario")
	bool bArenaFromLandscape = true;

	// Arena ceiling above the highest landscape point, in meters.
	UPROPERTY(EditAnywhere, Category = "Scenario")
	float ArenaCeilingAboveTerrainM = 4000.f;

	// Share of episodes sampled from an earlier stage (prevents forgetting).
	UPROPERTY(EditAnywhere, Category = "Scenario", meta = (ClampMin = "0", ClampMax = "1"))
	float ReplayFraction = 0.25f;

	// The first part of straight, level flight from the spawn must be free of terrain.
	UPROPERTY(EditAnywhere, Category = "Scenario|Spawn", meta = (ClampMin = "0"))
	float SpawnClearanceM = 1500.f;

protected:
	virtual void BeginPlay() override;

	UPROPERTY(EditAnywhere, Category = "Scenario")
	EUAVCurriculumStage Stage = EUAVCurriculumStage::StaticHigh;

	UPROPERTY(EditAnywhere, Category = "Scenario")
	FBox ArenaBounds = FBox(FVector(-200000.0, -200000.0, -10000.0), FVector(200000.0, 200000.0, 500000.0));

	// Distance kept from the arena walls when spawning, in meters.
	UPROPERTY(EditAnywhere, Category = "Scenario")
	float ArenaMarginM = 500.f;

	UPROPERTY(EditAnywhere, Category = "Scenario")
	TSubclassOf<AUAVTargetPoint> TargetClass;

	// Fixed seed for reproducible runs; 0 = random each play.
	UPROPERTY(EditAnywhere, Category = "Scenario")
	int32 Seed = 1234;

	UPROPERTY(EditAnywhere, Category = "Scenario|Spawn")
	FVector2D SpawnAirspeedMS = FVector2D(70.f, 90.f);

	UPROPERTY(EditAnywhere, Category = "Scenario|Spawn")
	float SpawnThrottle = 0.75f;

	UPROPERTY(EditAnywhere, Category = "Scenario|Target")
	float MinTargetAGLM = 30.f;

	UPROPERTY(EditAnywhere, Category = "Scenario|Target")
	float TargetCaptureRadiusM = 15.f;

	// Moving targets get a heading that keeps them inside the arena for this long.
	UPROPERTY(EditAnywhere, Category = "Scenario|Target", meta = (ClampMin = 1))
	float TargetLookaheadS = 60.f;

private:
	static constexpr int32 MaxPlacementAttempts = 8;

	/** Ranges that depend on the curriculum stage. */
	struct FStageParams
	{
		FVector2D SpawnAGLM;
		FVector2D TargetDistanceM;        // horizontal
		FVector2D TargetAGLM;             // above the ground below the target
		float TargetConeDeg = 0.f;
		float MaxElevationDeg = 15.f;     // line of sight from the spawn
		FVector2D TargetSpeedMS = FVector2D::ZeroVector;
		bool bTargetFollowsTerrain = false;
	};

	EUAVCurriculumStage SampleStage();
	FStageParams GetStageParams(EUAVCurriculumStage InStage) const;

	FUAVSpawnState SampleUAVSpawn(const FStageParams& Params);
	void PlaceTarget(AUAVTargetPoint& Target, const FUAVSpawnState& Spawn, const FStageParams& Params);
	bool IsSegmentClear(const FVector& From, const FVector& To) const;
	AUAVTargetPoint* GetOrSpawnTarget(int32 AgentId);

	FBox GetSpawnBounds() const;

	FRandomStream Rng;

	// One reusable target per agent: moved every episode, never respawned.
	UPROPERTY()
	TMap<int32, TObjectPtr<AUAVTargetPoint>> Targets;
};