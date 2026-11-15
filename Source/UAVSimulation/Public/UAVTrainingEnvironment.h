// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "LearningAgentsTrainingEnvironment.h"
#include "UAVActor.h"
#include "UAVTrainingEnvironment.generated.h"

class UUAVScenarioComponent;

/**
 * 
 */
UCLASS()
class UAVSIMULATION_API UUAVTrainingEnvironment : public ULearningAgentsTrainingEnvironment
{
	GENERATED_BODY()

public:
	virtual void GatherAgentReward_Implementation(float& OutReward, const int32 AgentId) override;
	virtual void GatherAgentCompletion_Implementation(
		ELearningAgentsCompletion& OutCompletion, 
		const int32 AgentId) override;
	virtual void ResetAgentEpisode_Implementation(const int32 AgentId) override;

	void SetScenario(UUAVScenarioComponent* InScenario) { Scenario = InScenario; }

protected:
	// --- Terminal ---
	UPROPERTY(EditAnywhere, Category = "Reward|Terminal")
	float HitReward = 10.f;

	// Extra hit reward at the reference closing speed (kinetic kill: faster impact is better).
	UPROPERTY(EditAnywhere, Category = "Reward|Terminal")
	float HitSpeedBonus = 20.f;

	UPROPERTY(EditAnywhere, Category = "Reward|Terminal", meta = (ClampMin = 1))
	float ReferenceClosingSpeedMS = 120.f;

	UPROPERTY(EditAnywhere, Category = "Reward|Terminal")
	float CrashPenalty = 20.f;

	// Episode length in decision steps (1200 * 0.1 s = 120 s).
	UPROPERTY(EditAnywhere, Category = "Reward|Terminal", meta = (ClampMin = 1))
	int32 MaxEpisodeSteps = 1200;

	// --- Progress ---
	UPROPERTY(EditAnywhere, Category = "Reward|Progress")
	float ProgressWeight = 1.f;

	// Closing this distance yields +1 reward.
	UPROPERTY(EditAnywhere, Category = "Reward|Progress", meta = (ClampMin = 1))
	float ProgressDistanceScaleM = 150.f;

	UPROPERTY(EditAnywhere, Category = "Reward|Progress")
	float MissWeight = 1.f;

	// Reducing the predicted miss distance by this much yields +1 reward.
	UPROPERTY(EditAnywhere, Category = "Reward|Progress", meta = (ClampMin = 1))
	float MissDistanceScaleM = 150.f;

	// Per decision step; makes circling around the target costly.
	UPROPERTY(EditAnywhere, Category = "Reward|Progress")
	float TimePenalty = 0.005f;

	// --- Safety ---
	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float SafeAGLM = 150.f;

	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float TerrainWeight = 1.f;

	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float ObstacleWeight = 0.5f;

	// ~1.35x the 1 g stall speed (~33 m/s).
	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float MinAirspeedMS = 45.f;

	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float AirspeedWeight = 0.5f;

	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float StallPenalty = 0.5f;

	// --- Smoothness ---
	UPROPERTY(EditAnywhere, Category = "Reward|Smoothness")
	float SmoothnessWeight = 0.1f;

	UPROPERTY(EditAnywhere, Category = "Reward|Smoothness")
	float PedalWeight = 0.02f;


private:

	UPROPERTY()
	TObjectPtr<UUAVScenarioComponent> Scenario;

	enum class EAgentOutcome : uint8
	{
		None,
		Hit,
		Crashed,
		OutOfBounds,
		TimedOut,
		Invalid
	};

	/** Per-agent bookkeeping across decision steps of one episode. */
	struct FAgentEpisodeState
	{
		uint64 EvaluatedFrame = MAX_uint64;
		int32 StepCount = 0;

		float PreviousMissCm = 0.f;

		bool bHasPreviousTarget = false;
		FVector PreviousRelativePosition = FVector::ZeroVector; // cm
		float PreviousDistanceCm = 0.f;

		bool bHasPreviousCommand = false;
		FlightComputer::FlightCommand PreviousCommand = {};

		float StepReward = 0.f;
		EAgentOutcome Outcome = EAgentOutcome::None;
	};

	// Computes reward and outcome once per decision step, whichever gather runs first.
	FAgentEpisodeState& EvaluateStep(const int32 AgentId);

	float ComputeSafetyReward(const AUAVActor& UAV, const FAgentStateSnapshot& State) const;
	float ComputeSmoothnessReward(const FlightComputer::FlightCommand& Command, FAgentEpisodeState& Episode) const;

	TMap<int32, FAgentEpisodeState> EpisodeStates;
	
};
