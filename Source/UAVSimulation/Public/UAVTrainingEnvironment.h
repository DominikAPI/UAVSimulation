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
	float HitReward = 20.f;

	// Extra hit reward at the reference closing speed.
	UPROPERTY(EditAnywhere, Category = "Reward|Terminal")
	float HitSpeedBonus = 0.0f;

	UPROPERTY(EditAnywhere, Category = "Reward|Terminal", meta = (ClampMin = 1))
	float ReferenceClosingSpeedMS = 120.f;

	UPROPERTY(EditAnywhere, Category = "Reward|Terminal")
	float CrashPenalty = 30.f;

	// Episode length in decision steps (1200 * 0.1 s = 120 s).
	UPROPERTY(EditAnywhere, Category = "Reward|Terminal", meta = (ClampMin = 1))
	int32 MaxEpisodeSteps = 1200;

	// One attack pass per episode: a missed closest approach ends the episode (mission failed).
	UPROPERTY(EditAnywhere, Category = "Reward|Terminal")
	bool bSinglePass = true;

	UPROPERTY(EditAnywhere, Category = "Reward|Terminal")
	float MissPenalty = 30.f;

	// A pass counts once the UAV has come this close and starts moving away.
	UPROPERTY(EditAnywhere, Category = "Reward|Terminal", meta = (ClampMin = 1))
	float PassDetectionRangeM = 300.f;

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
	float MissDistanceScaleM = 50.f;

	// Per decision step; makes circling around the target costly.
	UPROPERTY(EditAnywhere, Category = "Reward|Progress")
	float TimePenalty = 0.005f;

	// --- Safety ---
	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float SafeAGLM = 29.f;

	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float TerrainWeight = 1.f;

	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float ObstacleWeight = 0.5f;

	// Below this time to impact the safety penalty starts (quadratic towards zero time).
	UPROPERTY(EditAnywhere, Category = "Reward|Safety", meta = (ClampMin = 0.5))
	float ImpactWarningTimeS = 5.f;

	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float ImpactWeight = 1.f;

	// Must match the range of the sensor's centre ray (ring 0).
	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float ForwardRayRangeM = 1000.f;

	// ~1.35x the 1 g stall speed (~33 m/s).
	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float MinAirspeedMS = 45.f;

	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float AirspeedWeight = 0.5f;

	UPROPERTY(EditAnywhere, Category = "Reward|Safety")
	float StallPenalty = 0.5f;

	// Inside this range the terrain and obstacle penalties fade out linearly,
	// so attacking a low target is not punished. Real collisions are still crashes.
	UPROPERTY(EditAnywhere, Category = "Reward|Safety", meta = (ClampMin = 1))
	float TerminalPhaseRangeM = 0.f;

	// the pass must come this much earlier than the predicted impact
	UPROPERTY(EditAnywhere, Category = "Reward|Safety", meta = (ClampMin = "0"))
	float PassFirstMarginS = 1.0f;   

	// the flight path must point at the target within this cone
	UPROPERTY(EditAnywhere, Category = "Reward|Safety", meta = (ClampMin = "0", ClampMax = "90"))
	float PassFirstConeDeg = 30.f;   

	// --- Smoothness ---
	UPROPERTY(EditAnywhere, Category = "Reward|Smoothness")
	float SmoothnessWeight = 0.1f;

	UPROPERTY(EditAnywhere, Category = "Reward|Smoothness")
	float PedalWeight = 0.02f;

	// Penalty on the change of the measured load factor per decision step (anti-nodding).
	UPROPERTY(EditAnywhere, Category = "Reward|Smoothness")
	float LoadFactorJerkWeight = 0.2f;

	// Penalty on the squared body roll rate (rad/s), discourages bang-bang rolling.
	UPROPERTY(EditAnywhere, Category = "Reward|Smoothness")
	float RollRateWeight = 0.02f;

	// Per-axis penalty on the change of the attitude commands per decision step (sign-flipping inputs).
	// Faded near the target by ProximityScale, so terminal aiming corrections stay free.
	UPROPERTY(EditAnywhere, Category = "Reward|Smoothness")
	float PitchCommandChangeWeight = 0.05f;

	UPROPERTY(EditAnywhere, Category = "Reward|Smoothness")
	float RollCommandChangeWeight = 0.2f;

	UPROPERTY(EditAnywhere, Category = "Reward|Smoothness")
	float YawCommandChangeWeight = 0.1f;


private:

	UPROPERTY()
	TObjectPtr<UUAVScenarioComponent> Scenario;

	enum class EAgentOutcome : uint8
	{
		None,
		Hit,
		Crashed,
		OutOfBounds,
		Missed,
		TimedOut,
		Invalid
	};

	struct FSafetyBreakdown
	{
		float Forward = 0.f;
		float Downward = 0.f;
		float Floor = 0.f;
		float Energy = 0.f;   // airspeed + stall
		float Sum = 0.f;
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

		bool bPassLogged = false;
		float PreviousLoadFactor = 1.f;
		bool bHasPreviousLoadFactor = false;

		FSafetyBreakdown SafetyBreadown;
	};

	// Computes reward and outcome once per decision step, whichever gather runs first.
	FAgentEpisodeState& EvaluateStep(const int32 AgentId);

	float ComputeSafetyReward(const AUAVActor& UAV, const FAgentStateSnapshot& State, float ProximityScale,
		const FVector& ToTargetCm, float ClosingSpeedMS, FSafetyBreakdown& SafetyBreakdown) const;
	float ComputeSmoothnessReward(const FlightComputer::FlightCommand& Command,
		FAgentEpisodeState& Episode, float ProximityScale) const;
	float ComputeMotionReward(const FAgentStateSnapshot& State, FAgentEpisodeState& Episode, float ProximityScale) const;


	TMap<int32, FAgentEpisodeState> EpisodeStates;
	
	struct FPassBucket
	{
		int32 Passes = 0;
		int32 Hits = 0;
		double SumMissM = 0.0;
		double SumOffsetZM = 0.0;
		FSafetyBreakdown SafetyBreakdown;
	};

	void RecordPass(float TargetAGLM, const FVector& OffsetM, bool bHit, const FSafetyBreakdown& SafetyBreakdown);

	FPassBucket LowPasses;   // target below LowTargetAGLM
	FPassBucket HighPasses;
	int32 PassesSinceReport = 0;

	static constexpr float LowTargetAGLM = 80.f;
	static constexpr int32 PassesPerReport = 200;
};
