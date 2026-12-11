// UAVTrainingEnvironment.cpp
#include "UAVTrainingEnvironment.h"

#include "UAVScenarioComponent.h"
#include "UAVTarget.h"

namespace
{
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
	float ProximityScale = 1.f;
	bool bMissedPass = false;
	FVector RelativePosition = FVector::ZeroVector;

	// --- Progress and swept capture test ---
	const IUAVTarget* Target = UAV->GetCurrentTarget();
	if ((Target != nullptr) && Target->IsTargetActive())
	{
		RelativePosition = Target->GetTargetWorldLocation() - Position;
		const FVector RelativeVelocity = Target->GetTargetWorldVelocity() - State.Body.VelocityCmS;

		// Closing speed along the line of sight (previous LOS is more reliable right at the hit).
		const FVector LineOfSight = Episode.bHasPreviousTarget
			? Episode.PreviousRelativePosition.GetSafeNormal()
			: RelativePosition.GetSafeNormal();
		ClosingSpeedMS = FMath::Max(0.f, -FVector::DotProduct(RelativeVelocity, LineOfSight)) / 100.f;

		const float DistanceCm = RelativePosition.Size();
		const float MissCm = ComputeMissDistanceCm(RelativePosition, RelativeVelocity);
		const float CaptureRadiusCm = Target->GetCaptureRadius();

		ProximityScale = FMath::Clamp(DistanceCm / (TerminalPhaseRangeM * 100.f), 0.f, 1.f);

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

			// Diagnostics: log the closest approach of every missed pass within 300 m.
			const bool bPassingAway = (DistanceCm > Episode.PreviousDistanceCm);
			bMissedPass = !bHit && bPassingAway && (Episode.PreviousDistanceCm < PassDetectionRangeM * 100.f);

			if (bHit || bMissedPass)
			{
				Episode.bPassLogged = true;

				const FVector ClosestRel = FMath::ClosestPointOnSegment(
					FVector::ZeroVector, Episode.PreviousRelativePosition, RelativePosition);
				const FVector OffsetM = -ClosestRel / 100.f; // UAV relative to target

				const FVector TargetLoc = Target->GetTargetWorldLocation();
				const float TargetAGLM = (Scenario != nullptr)
					? (TargetLoc.Z - Scenario->TraceGroundHeightCm(FVector2D(TargetLoc))) / 100.f
					: 0.f;

				RecordPass(TargetAGLM, OffsetM, bHit, Episode.SafetyBreadown);
			}
			else if (!bPassingAway && (DistanceCm > 50000.f))
			{
				Episode.bPassLogged = false; // a new approach has started
			}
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
	Reward += ComputeSafetyReward(*UAV, State, ProximityScale, RelativePosition, ClosingSpeedMS, Episode.SafetyBreadown);
	Reward += ComputeSmoothnessReward(UAV->GetLatchedCommand(), Episode, ProximityScale);
	Reward -= TimePenalty;
	Reward += ComputeMotionReward(State, Episode, ProximityScale);

	const bool bBelowTerrain = (Scenario != nullptr) && (Position.Z < Scenario->TraceGroundHeightCm(FVector2D(Position)) - 100.0);

	// --- Terminal events (a hit wins over a crash in the same step, e.g. a ramming kill) ---
	if (bHit)
	{
		Episode.Outcome = EAgentOutcome::Hit;
		// Kinetic bonus saturates at the reference closing speed: trading altitude for speed
		// beyond it no longer pays off, so the agent stays on the aiming line instead of diving under it.
		const float SpeedRatio = FMath::Clamp(ClosingSpeedMS / ReferenceClosingSpeedMS, 0.f, 1.f);
		Reward += HitReward + HitSpeedBonus * SpeedRatio;
	}
	else if (UAV->HasCrashed() || UAV->HasStructuralFailure() || bBelowTerrain)
	{
		Episode.Outcome = EAgentOutcome::Crashed;
		Reward -= CrashPenalty;
	}
	else if ((Scenario != nullptr) && Scenario->GetArenaBounds().IsValid && !Scenario->GetArenaBounds().IsInsideOrOn(Position))
	{
		Episode.Outcome = EAgentOutcome::OutOfBounds;
		Reward -= CrashPenalty;
	}
	else if (bSinglePass && bMissedPass)
	{
		// Mission failed: ending here removes any incentive to break away and retry.
		Episode.Outcome = EAgentOutcome::Missed;
		Reward -= MissPenalty;
	}
	else if (Episode.StepCount >= MaxEpisodeSteps)
	{
		Episode.Outcome = EAgentOutcome::TimedOut; // no penalty, truncated
	}

	Episode.StepReward = FMath::IsFinite(Reward) ? Reward : 0.f;
	return Episode;
}

float UUAVTrainingEnvironment::ComputeSafetyReward(
	const AUAVActor& UAV, const FAgentStateSnapshot& State, const float ProximityScale,
	const FVector& ToTargetCm, const float ClosingSpeedMS, FSafetyBreakdown& SafetyBreakdown) const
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

	const float Airspeed = static_cast<float>(State.AirspeedMS);
	if (Airspeed < MinAirspeedMS)
	{
		float Energy = AirspeedWeight * FMath::Square((MinAirspeedMS - Airspeed) / MinAirspeedMS);
		Penalty += Energy;
		SafetyBreakdown.Energy -= Energy;
	}

	if (State.bStalled)
	{
		Penalty += StallPenalty;
		SafetyBreakdown.Energy -= StallPenalty;
	}

	SafetyBreakdown.Sum -= Penalty;
	return -Penalty;
}

float UUAVTrainingEnvironment::ComputeSmoothnessReward(
	const FlightComputer::FlightCommand& Command, FAgentEpisodeState& Episode, const float ProximityScale) const
{
	float Penalty = 0.f;

	if (Episode.bHasPreviousCommand)
	{
		const FlightComputer::FlightCommand& Prev = Episode.PreviousCommand;

		// Attitude axes: sign-flipping commands cost, faded near the target so terminal aiming stays free.
		const float AttitudeChange =
			PitchCommandChangeWeight * FMath::Square(Command.pitchCommand - Prev.pitchCommand) +
			RollCommandChangeWeight * FMath::Square(Command.rollCommand - Prev.rollCommand) +
			YawCommandChangeWeight * FMath::Square(Command.yawCommand - Prev.yawCommand);
		Penalty += ProximityScale * AttitudeChange;

		// Engine and speed brake: slow actuators anyway, a light constant penalty is enough.
		const float LeverChange =
			0.3f * FMath::Square(Command.throttle - Prev.throttle) +
			0.1f * FMath::Square(Command.speedbrake - Prev.speedbrake);
		Penalty += SmoothnessWeight * LeverChange;
	}

	// The flight computer coordinates turns at neutral pedal; pedal is for fine aiming only.
	Penalty += ProximityScale * PedalWeight * FMath::Square(Command.yawCommand);

	Episode.PreviousCommand = Command;
	Episode.bHasPreviousCommand = true;

	return -Penalty;
}

float UUAVTrainingEnvironment::ComputeMotionReward(
	const FAgentStateSnapshot& State, FAgentEpisodeState& Episode, const float ProximityScale) const
{
	float Penalty = 0.f;

	// Load factor change per decision step: a single pull-up costs little, constant nodding a lot.
	const float LoadFactor = static_cast<float>(State.LoadFactor);
	if (Episode.bHasPreviousLoadFactor)
	{
		Penalty += ProximityScale * LoadFactorJerkWeight * FMath::Square(LoadFactor - Episode.PreviousLoadFactor);
	}
	Episode.PreviousLoadFactor = LoadFactor;
	Episode.bHasPreviousLoadFactor = true;

	// Body roll rate: discourages bang-bang rolling; faded so terminal aiming stays free.
	const FVector BodyRates = State.Body.Rotation.UnrotateVector(State.Body.AngularVelocityRad);
	Penalty += ProximityScale * RollRateWeight * FMath::Square(static_cast<float>(BodyRates.X));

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
	case EAgentOutcome::Missed:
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

void UUAVTrainingEnvironment::RecordPass(const float TargetAGLM, const FVector& OffsetM, const bool bHit, const FSafetyBreakdown& SafetyBreakdown)
{
	FPassBucket& Bucket = (TargetAGLM < LowTargetAGLM) ? LowPasses : HighPasses;
	++Bucket.Passes;
	Bucket.Hits += bHit ? 1 : 0;
	Bucket.SumMissM += OffsetM.Size();
	Bucket.SumOffsetZM += OffsetM.Z;
	Bucket.SafetyBreakdown.Downward += SafetyBreakdown.Downward;
	Bucket.SafetyBreakdown.Energy += SafetyBreakdown.Energy;
	Bucket.SafetyBreakdown.Floor += SafetyBreakdown.Floor;
	Bucket.SafetyBreakdown.Sum += SafetyBreakdown.Sum;
	Bucket.SafetyBreakdown.Forward += SafetyBreakdown.Forward;

	if (++PassesSinceReport < PassesPerReport)
	{
		return;
	}

	const auto Describe = [](const FPassBucket& B)
		{
			const double N = FMath::Max(B.Passes, 1);
			//return FString::Printf(TEXT("%d passes, hit %.0f%%, mean miss %.1f m, mean dZ %+.1f m, average safety penalties : Down : %.3f | Forward : %.3f | Floor : %.3f | Energy : %.3f | Sum %.3f "),
			//	B.Passes, 100.0 * B.Hits / N, B.SumMissM / N, B.SumOffsetZM / N, B.SafetyBreakdown.Downward / N, B.SafetyBreakdown.Forward / N, B.SafetyBreakdown.Floor / N, B.SafetyBreakdown.Energy / N, B.SafetyBreakdown.Sum / N);
			return FString::Printf(TEXT("%d passes, hit %.0f%% "), B.Passes, 100.0 * B.Hits / N);
		};

	UE_LOG(LogTemp, Log, TEXT("[Passes] low (<%.0f m AGL): %s | high: %s"),
		LowTargetAGLM, *Describe(LowPasses), *Describe(HighPasses));

	LowPasses = FPassBucket();
	HighPasses = FPassBucket();
	PassesSinceReport = 0;
}