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
	StaticOpenSky,
	StaticWithTerrain,
	MovingStraight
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

	// Derive the arena from the landscape bounds at BeginPlay.
	UPROPERTY(EditAnywhere, Category = "Scenario")
	bool bArenaFromLandscape = true;

	// Arena ceiling above the highest landscape point, in meters.
	UPROPERTY(EditAnywhere, Category = "Scenario")
	float ArenaCeilingAboveTerrainM = 4000.f;

protected:
	virtual void BeginPlay() override;

	UPROPERTY(EditAnywhere, Category = "Scenario")
	EUAVCurriculumStage Stage = EUAVCurriculumStage::StaticOpenSky;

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
	FVector2D SpawnAirspeedMS = FVector2D(50.f, 80.f);

	UPROPERTY(EditAnywhere, Category = "Scenario|Spawn")
	float SpawnThrottle = 0.75f;

	UPROPERTY(EditAnywhere, Category = "Scenario|Target")
	float MaxTargetElevationDeg = 15.f;

	UPROPERTY(EditAnywhere, Category = "Scenario|Target")
	float MinTargetAGLM = 30.f;

	UPROPERTY(EditAnywhere, Category = "Scenario|Target")
	float TargetCaptureRadiusM = 15.f;

private:
	/** Ranges that depend on the curriculum stage. */
	struct FStageParams
	{
		FVector2D SpawnAGLM;
		FVector2D TargetDistanceM;
		float TargetConeDeg;
		FVector2D TargetSpeedMS;
	};

	FStageParams GetStageParams() const;
	FUAVSpawnState SampleUAVSpawn(const FStageParams& Params);
	void PlaceTarget(AUAVTargetPoint& Target, const FUAVSpawnState& Spawn, const FStageParams& Params);
	AUAVTargetPoint* GetOrSpawnTarget(int32 AgentId);

	FBox GetSpawnBounds() const { return ArenaBounds.ExpandBy(-ArenaMarginM * 100.0); }

	FRandomStream Rng;

	// One reusable target per agent: moved every episode, never respawned.
	UPROPERTY()
	TMap<int32, TObjectPtr<AUAVTargetPoint>> Targets;
};