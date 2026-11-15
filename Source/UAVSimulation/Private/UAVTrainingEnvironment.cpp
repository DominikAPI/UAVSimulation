// UAVTrainingEnvironment.cpp
#include "UAVTrainingEnvironment.h"

#include "UAVScenarioComponent.h"
#include "UAVTarget.h"

namespace
{
	// First-order smoothing per decision step: cmd += Alpha * (target - cmd).
	// At 10 Hz, 0.5 ~ 0.14 s and 0.3 ~ 0.28 s time constant.
	constexpr float PitchAlpha = 0.5f;
	constexpr float RollAlpha = 0.5f;
	constexpr float YawAlpha = 0.5f;
	constexpr float ThrottleAlpha = 0.3f;   // the engine spools slowly anyway
	constexpr float SpeedbrakeAlpha = 0.3f;

	float Smooth(const float Previous, const float Target, const float Alpha)
	{
		return Previous + Alpha * (Target - Previous);
	}

	// Zero-effort miss: closest approach if both keep their current velocity.
	float ComputeMissDistanceCm(const FVector& RelativePosition, const FVector& RelativeVelocity)
	{
		const double SpeedSq = RelativeVelocity.SizeSquared();
		const double TimeToGo = (SpeedSq > KINDA_SMALL_NUMBER)
			? -FVector::DotProduct(RelativePosition, RelativeVelocity) / SpeedSq
			: 0.0;

		// Not closing: the closest point of approach is now.
		if (TimeToGo <= 0.0)
		{
			return RelativePosition.Size();
		}
		return (RelativePosition + RelativeVelocity * TimeToGo).Size();
	}
}

UUAVTrainingEnvironment::FAgentEpisodeState& UUAVTrainingEnvironment::EvaluateStep(const int32 AgentId)
{
	FAgentEpisodeState& Episode = EpisodeStates.FindOrAdd(AgentId);
	if (Episode.EvaluatedFrame == GFrameCounter)
	{
		return Episode; // already evaluated this decision step
	}
	Episode.EvaluatedFrame = GFrameCounter;
	Episode.StepReward = 0.f;
	Episode.Outcome = EAgentOutcome::None;

	const AUAVActor* UAV = Cast<AUAVActor>(GetAgent(AgentId));
	if (UAV == nullptr)
	{
		Episode.Outcome = EAgentOutcome::Invalid;
		return Episode;
	}

	const FAgentStateSnapshot State = UAV->GetAgentState();
	if (!State.bValid)
	{
		return Episode; // no physics step yet, nothing to judge
	}

	++Episode.StepCount;
	const FVector Position = State.Body.PositionCm;
	float Reward = 0.f;
	bool bHit = UAV->HasHitTarget(); // physical contact with the assigned target

	float ClosingSpeedMS = 0.f;

	// --- Progress and swept capture test ---
	const IUAVTarget* Target = UAV->GetCurrentTarget();
	if ((Target != nullptr) && Target->IsTargetActive())
	{
		const FVector RelativePosition = Target->GetTargetWorldLocation() - Position;
		const FVector RelativeVelocity = Target->GetTargetWorldVelocity() - State.Body.VelocityCmS;

		// Closing speed along the line of sight (previous LOS is more reliable right at the hit).
		const FVector LineOfSight = Episode.bHasPreviousTarget
			? Episode.PreviousRelativePosition.GetSafeNormal()
			: RelativePosition.GetSafeNormal();
		ClosingSpeedMS = FMath::Max(0.f, -FVector::DotProduct(RelativeVelocity, LineOfSight)) / 100.f;

		const float DistanceCm = RelativePosition.Size();
		const float MissCm = ComputeMissDistanceCm(RelativePosition, RelativeVelocity);
		const float CaptureRadiusCm = Target->GetCaptureRadius();

		if (Episode.bHasPreviousTarget)
		{
			// Potential-based shaping: the episode sum only depends on start and end distance.
			Reward += ProgressWeight * (Episode.PreviousDistanceCm - DistanceCm) / (ProgressDistanceScaleM * 100.f);

			// Potential-based shaping on the predicted miss: rewards lining up early, while energy is still available.
			Reward += MissWeight * (Episode.PreviousMissCm - MissCm) / (MissDistanceScaleM * 100.f);

			// At high closing speeds the UAV can pass through the capture sphere between
			// two decisions, so test the whole relative path of this step (assumed straight).
			const float ClosestCm = FMath::PointDistToSegment(
				FVector::ZeroVector, Episode.PreviousRelativePosition, RelativePosition);
			bHit |= (ClosestCm <= CaptureRadiusCm);
		}
		else
		{
			bHit |= (DistanceCm <= CaptureRadiusCm);
		}

		Episode.PreviousRelativePosition = RelativePosition;
		Episode.PreviousDistanceCm = DistanceCm;
		Episode.bHasPreviousTarget = true;
		Episode.PreviousMissCm = MissCm;
	}

	// --- Shaping terms ---
	Reward += ComputeSafetyReward(*UAV, State);
	Reward += ComputeSmoothnessReward(UAV->GetLatchedCommand(), Episode);
	Reward -= TimePenalty;

	const bool bBelowTerrain = (Scenario != nullptr) && (Position.Z < Scenario->TraceGroundHeightCm(FVector2D(Position)) - 100.0);

	// --- Terminal events (a hit wins over a crash in the same step, e.g. a ramming kill) ---
	if (bHit)
	{
		Episode.Outcome = EAgentOutcome::Hit;
		const float SpeedRatio = FMath::Clamp(ClosingSpeedMS / ReferenceClosingSpeedMS, 0.f, 1.5f);
		Reward += HitReward + HitSpeedBonus * SpeedRatio;
	}
	else if (UAV->HasCrashed() || bBelowTerrain)
	{
		Episode.Outcome = EAgentOutcome::Crashed;
		Reward -= CrashPenalty;
	}
	else if (Scenario->GetArenaBounds().IsValid && !Scenario->GetArenaBounds().IsInsideOrOn(Position))
	{
		Episode.Outcome = EAgentOutcome::OutOfBounds;
		Reward -= CrashPenalty;
	}
	else if (Episode.StepCount >= MaxEpisodeSteps)
	{
		Episode.Outcome = EAgentOutcome::TimedOut; // no penalty, truncated
	}

	Episode.StepReward = FMath::IsFinite(Reward) ? Reward : 0.f;
	return Episode;
}

float UUAVTrainingEnvironment::ComputeSafetyReward(const AUAVActor& UAV, const FAgentStateSnapshot& State) const
{
	float Penalty = 0.f;

	// Terrain: quadratic below the safe height, zero above it.
	const float AGL = UAV.GetAGLMeters();
	if (AGL < SafeAGLM)
	{
		Penalty += TerrainWeight * FMath::Square(1.f - (AGL / SafeAGLM));
	}

	// Obstacles: readings are already proximity in [0, 1].
	float MaxProximity = 0.f;
	for (const float Proximity : UAV.GetRaycastSensorReadings())
	{
		MaxProximity = FMath::Max(MaxProximity, Proximity);
	}
	Penalty += ObstacleWeight * FMath::Square(MaxProximity);

	// Energy state: the flight computer guards alpha, but not airspeed.
	const float Airspeed = static_cast<float>(State.AirspeedMS);
	if (Airspeed < MinAirspeedMS)
	{
		Penalty += AirspeedWeight * FMath::Square((MinAirspeedMS - Airspeed) / MinAirspeedMS);
	}

	if (State.bStalled)
	{
		Penalty += StallPenalty;
	}

	// The load factor limiter is deliberately not penalized: max-performance turns are desired.
	return -Penalty;
}

float UUAVTrainingEnvironment::ComputeSmoothnessReward(
	const FlightComputer::FlightCommand& Command, FAgentEpisodeState& Episode) const
{
	float Penalty = 0.f;

	if (Episode.bHasPreviousCommand)
	{
		const FlightComputer::FlightCommand& Prev = Episode.PreviousCommand;

		// Roll has no rate limit in the flight computer, pitch has a 6 g/s prefilter.
		const float Change =
			1.0f * FMath::Square(Command.rollCommand - Prev.rollCommand) +
			0.5f * FMath::Square(Command.pitchCommand - Prev.pitchCommand) +
			0.3f * FMath::Square(Command.yawCommand - Prev.yawCommand) +
			0.3f * FMath::Square(Command.throttle - Prev.throttle) +
			0.1f * FMath::Square(Command.speedbrake - Prev.speedbrake);

		Penalty += SmoothnessWeight * Change;
	}

	// The flight computer coordinates turns at neutral pedal; pedal is for fine aiming only.
	Penalty += PedalWeight * FMath::Square(Command.yawCommand);

	Episode.PreviousCommand = Command;
	Episode.bHasPreviousCommand = true;

	return -Penalty;
}

void UUAVTrainingEnvironment::GatherAgentReward_Implementation(float& OutReward, const int32 AgentId)
{
	OutReward = EvaluateStep(AgentId).StepReward;
}

void UUAVTrainingEnvironment::GatherAgentCompletion_Implementation(
	ELearningAgentsCompletion& OutCompletion,
	const int32 AgentId)
{
	switch (EvaluateStep(AgentId).Outcome)
	{
	case EAgentOutcome::Hit:
	case EAgentOutcome::Crashed:
	case EAgentOutcome::OutOfBounds:
	case EAgentOutcome::Invalid:
		OutCompletion = ELearningAgentsCompletion::Termination;
		break;
	case EAgentOutcome::TimedOut:
		// Cut off, not failed: the trainer bootstraps the remaining value.
		OutCompletion = ELearningAgentsCompletion::Truncation;
		break;
	default:
		OutCompletion = ELearningAgentsCompletion::Running;
		break;
	}
}

void UUAVTrainingEnvironment::ResetAgentEpisode_Implementation(const int32 AgentId)
{
	EpisodeStates.Add(AgentId, FAgentEpisodeState());

	AUAVActor* UAV = Cast<AUAVActor>(GetAgent(AgentId));
	UE_LOG(LogTemp, Log, TEXT("ResetAgentEpisode %d: UAV=%s, Scenario=%s"),
		AgentId, UAV ? *UAV->GetName() : TEXT("null"), Scenario ? TEXT("ok") : TEXT("null"));
	if ((UAV != nullptr) && (Scenario != nullptr))
	{
		Scenario->ResetAgent(*UAV, AgentId);
	}
}