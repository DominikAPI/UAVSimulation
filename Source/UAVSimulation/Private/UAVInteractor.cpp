
#include "UAVInteractor.h"

#include "LearningAgentsObservations.h"
#include "UAVActor.h"
#include "UAVTarget.h"
#include "LearningAgentsActions.h"

namespace
{
	// Guards the flight computer against NaN/Inf coming out of the policy.
	float SanitizeAxis(const float Value, const float Min, const float Max)
	{
		return FMath::IsFinite(Value) ? FMath::Clamp(Value, Min, Max) : 0.f;
	}

	/** World-space snapshot of everything one agent observes. Defaults are safe fallbacks. */
	struct FUAVObservationData
	{
		FTransform BodyTransform = FTransform::Identity;

		FVector Velocity = FVector::ZeroVector;         // world, cm/s
		FVector AngularVelocity = FVector::ZeroVector;  // world, rad/s
		float AngleOfAttack = 0.f;                      // rad
		float Sideslip = 0.f;                           // rad
		float LoadFactor = 1.f;                         // g
		float Airspeed = 0.f;							// m/s
		float ThrustFraction = 0.f;						// [0, 1]
		float Stalled = 0.f;							// 0 / 1
		float LimitActive = 0.f;						// 0 / 1
		float PrevPitch = 0.f;
		float PrevRoll = 0.f;
		float PrevYaw = 0.f;
		float PrevThrottle = 0.f;
		float PrevSpeedbrake = 0.f;		
		float NormalizedAGL = 0.f;                      // [0, 1], log-scaled
		TArray<float, TInlineAllocator<UUAVInteractor::ExpectedRayCount>> Rays;

		FVector TargetDirection = FVector::ForwardVector; // world, unit
		float TargetLogDistance = 0.f;                    // [0, ~1]
		FVector RelativeVelocity = FVector::ZeroVector;   // world, cm/s
		FVector LOSRate = FVector::ZeroVector;            // world, rad/s
	};

	void CollectSelfData(const AUAVActor& UAV, FUAVObservationData& Data)
	{
		// Physics-thread snapshot: body state and aero data from the same step.
		const FAgentStateSnapshot State = UAV.GetAgentState();
		if (State.bValid)
		{
			Data.BodyTransform = FTransform(State.Body.Rotation, State.Body.PositionCm);
			Data.Velocity = State.Body.VelocityCmS;                // inertial, world, cm/s
			Data.AngularVelocity = State.Body.AngularVelocityRad;  // world, rad/s
			Data.Airspeed = static_cast<float>(State.AirspeedMS);
			Data.AngleOfAttack = static_cast<float>(State.AlphaRad);
			Data.Sideslip = static_cast<float>(State.BetaRad);
			Data.LoadFactor = static_cast<float>(State.LoadFactor);
			Data.ThrustFraction = static_cast<float>(State.ThrustFraction);
			Data.Stalled = State.bStalled ? 1.f : 0.f;
			Data.LimitActive = State.bLimitActive ? 1.f : 0.f;
		}

		// The command currently held by the UAV, i.e. the previous action.
		const FlightComputer::FlightCommand Cmd = UAV.GetLatchedCommand();
		Data.PrevPitch = Cmd.pitchCommand;
		Data.PrevRoll = Cmd.rollCommand;
		Data.PrevYaw = Cmd.yawCommand;
		Data.PrevThrottle = Cmd.throttle;
		Data.PrevSpeedbrake = Cmd.speedbrake;

		Data.NormalizedAGL = UAV.GetNormalizedAGL();

		const TArray<float>& Readings = UAV.GetRaycastSensorReadings();
		ensureMsgf(Readings.Num() == UUAVInteractor::ExpectedRayCount,
			TEXT("Ray count mismatch: sensor has %d rays, schema expects %d."),
			Readings.Num(), UUAVInteractor::ExpectedRayCount);

		// Copy what fits; missing entries are padded below.
		const int32 Count = FMath::Min(Readings.Num(), UUAVInteractor::ExpectedRayCount);
		Data.Rays.Append(Readings.GetData(), Count);

		// Always produce exactly ExpectedRayCount entries.
		while (Data.Rays.Num() < UUAVInteractor::ExpectedRayCount)
		{
			Data.Rays.Add(0.f);
		}
	}

	void CollectTargetData(const AUAVActor& UAV, const float MaxDistanceM, FUAVObservationData& Data)
	{
		// Fallback: target straight ahead, nothing relative. The episode should be
		// ended by the completion logic when the target is lost, so this is rarely seen.
		Data.TargetDirection = Data.BodyTransform.GetUnitAxis(EAxis::X);

		const IUAVTarget* Target = UAV.GetCurrentTarget();
		if (Target == nullptr || !Target->IsTargetActive())
		{
			return;
		}

		const FVector RelPos = Target->GetTargetWorldLocation() - Data.BodyTransform.GetLocation(); // cm
		const FVector RelVel = Target->GetTargetWorldVelocity() - Data.Velocity;                    // cm/s
		const float DistanceCm = RelPos.Size();

		Data.RelativeVelocity = RelVel;

		if (DistanceCm > KINDA_SMALL_NUMBER)
		{
			Data.TargetDirection = RelPos / DistanceCm;

			// Line-of-sight rotation rate: omega = (r x v_rel) / |r|^2. Units cancel to rad/s.
			Data.LOSRate = FVector::CrossProduct(RelPos, RelVel) / (DistanceCm * DistanceCm);
		}

		// log(1 + d / 100 m), normalized so MaxDistanceM maps to 1.
		const float DistanceM = DistanceCm / 100.f;
		Data.TargetLogDistance = FMath::Loge(1.f + DistanceM / 100.f) / FMath::Loge(1.f + MaxDistanceM / 100.f);
	}

	FLearningAgentsObservationObjectElement PackObservation(
		ULearningAgentsObservationObject* Obj, const FUAVObservationData& Data)
	{
		using Obs = ULearningAgentsObservations;
		const FTransform& Body = Data.BodyTransform;

		// Self state. Vector observations are rotated into the body frame via Body.
		TArray<FLearningAgentsObservationObjectElement> RayElements;
		RayElements.Reserve(Data.Rays.Num());
		for (const float Ray : Data.Rays)
		{
			RayElements.Add(Obs::MakeFloatObservation(Obj, Ray));
		}

		TMap<FName, FLearningAgentsObservationObjectElement> PrevAction;
		PrevAction.Add("Pitch", Obs::MakeFloatObservation(Obj, Data.PrevPitch));
		PrevAction.Add("Roll", Obs::MakeFloatObservation(Obj, Data.PrevRoll));
		PrevAction.Add("Yaw", Obs::MakeFloatObservation(Obj, Data.PrevYaw));
		PrevAction.Add("Throttle", Obs::MakeFloatObservation(Obj, Data.PrevThrottle));
		PrevAction.Add("Speedbrake", Obs::MakeFloatObservation(Obj, Data.PrevSpeedbrake));

		TMap<FName, FLearningAgentsObservationObjectElement> Self;
		Self.Add("Velocity", Obs::MakeVelocityObservation(Obj, Data.Velocity, Body));
		Self.Add("Up", Obs::MakeDirectionObservation(Obj, FVector::UpVector, Body));
		Self.Add("AngVel", Obs::MakeVelocityObservation(Obj, Data.AngularVelocity, Body));
		Self.Add("Airspeed", Obs::MakeFloatObservation(Obj, Data.Airspeed));
		Self.Add("Alpha", Obs::MakeFloatObservation(Obj, Data.AngleOfAttack));
		Self.Add("Beta", Obs::MakeFloatObservation(Obj, Data.Sideslip));
		Self.Add("LoadFactor", Obs::MakeFloatObservation(Obj, Data.LoadFactor));
		Self.Add("Thrust", Obs::MakeFloatObservation(Obj, Data.ThrustFraction));
		Self.Add("Stalled", Obs::MakeFloatObservation(Obj, Data.Stalled));
		Self.Add("LimitActive", Obs::MakeFloatObservation(Obj, Data.LimitActive));
		Self.Add("AGL", Obs::MakeFloatObservation(Obj, Data.NormalizedAGL));
		Self.Add("Rays", Obs::MakeStaticArrayObservation(Obj, RayElements));
		Self.Add("PrevAction", Obs::MakeStructObservation(Obj, PrevAction));

		// Target, relative to the UAV and expressed in the body frame.
		TMap<FName, FLearningAgentsObservationObjectElement> Target;
		Target.Add("Direction", Obs::MakeDirectionObservation(Obj, Data.TargetDirection, Body));
		Target.Add("LogDistance", Obs::MakeFloatObservation(Obj, Data.TargetLogDistance));
		Target.Add("RelVelocity", Obs::MakeVelocityObservation(Obj, Data.RelativeVelocity, Body));
		Target.Add("LOSRate", Obs::MakeVelocityObservation(Obj, Data.LOSRate, Body));

		TMap<FName, FLearningAgentsObservationObjectElement> Root;
		Root.Add("Self", Obs::MakeStructObservation(Obj, Self));
		Root.Add("Target", Obs::MakeStructObservation(Obj, Target));
		return Obs::MakeStructObservation(Obj, Root);
	}
}

void UUAVInteractor::SpecifyAgentObservation_Implementation(
	FLearningAgentsObservationSchemaElement& OutObservationSchemaElement, 
	ULearningAgentsObservationSchema* InObservationSchema)
{
    using Obs = ULearningAgentsObservations;
	TMap<FName, FLearningAgentsObservationSchemaElement> PrevAction;
	PrevAction.Add("Pitch", Obs::SpecifyFloatObservation(InObservationSchema, 1.f));
	PrevAction.Add("Roll", Obs::SpecifyFloatObservation(InObservationSchema, 1.f));
	PrevAction.Add("Yaw", Obs::SpecifyFloatObservation(InObservationSchema, 1.f));
	PrevAction.Add("Throttle", Obs::SpecifyFloatObservation(InObservationSchema, 1.f));
	PrevAction.Add("Speedbrake", Obs::SpecifyFloatObservation(InObservationSchema, 1.f));

	TMap<FName, FLearningAgentsObservationSchemaElement> Self;
	Self.Add("Velocity", Obs::SpecifyVelocityObservation(InObservationSchema, 10000.f)); // cm/s, inertial
	Self.Add("Up", Obs::SpecifyDirectionObservation(InObservationSchema));
	Self.Add("AngVel", Obs::SpecifyVelocityObservation(InObservationSchema, 1.f));     // rad/s
	Self.Add("Airspeed", Obs::SpecifyFloatObservation(InObservationSchema, 100.f));      // m/s
	Self.Add("Alpha", Obs::SpecifyFloatObservation(InObservationSchema, 0.3f));       // rad
	Self.Add("Beta", Obs::SpecifyFloatObservation(InObservationSchema, 0.3f));       // rad
	Self.Add("LoadFactor", Obs::SpecifyFloatObservation(InObservationSchema, 7.5f));
	Self.Add("Thrust", Obs::SpecifyFloatObservation(InObservationSchema, 1.f));
	Self.Add("Stalled", Obs::SpecifyFloatObservation(InObservationSchema, 1.f));        // 0 / 1
	Self.Add("LimitActive", Obs::SpecifyFloatObservation(InObservationSchema, 1.f));        // 0 / 1
	Self.Add("AGL", Obs::SpecifyFloatObservation(InObservationSchema, 1.f));
	Self.Add("Rays", Obs::SpecifyStaticArrayObservation(InObservationSchema,
		Obs::SpecifyFloatObservation(InObservationSchema, 1.f), ExpectedRayCount));
	Self.Add("PrevAction", Obs::SpecifyStructObservation(InObservationSchema, PrevAction));

    TMap<FName, FLearningAgentsObservationSchemaElement> Target;
    Target.Add("Direction", Obs::SpecifyDirectionObservation(InObservationSchema));
    Target.Add("LogDistance", Obs::SpecifyFloatObservation(InObservationSchema, 1.f));
    Target.Add("RelVelocity", Obs::SpecifyVelocityObservation(InObservationSchema, 10000.f));
    Target.Add("LOSRate", Obs::SpecifyVelocityObservation(InObservationSchema, 0.5f));

    TMap<FName, FLearningAgentsObservationSchemaElement> Root;
    Root.Add("Self", Obs::SpecifyStructObservation(InObservationSchema, Self));
    Root.Add("Target", Obs::SpecifyStructObservation(InObservationSchema, Target));
    OutObservationSchemaElement = Obs::SpecifyStructObservation(InObservationSchema, Root);
}

void UUAVInteractor::GatherAgentObservation_Implementation(
	FLearningAgentsObservationObjectElement& OutObservationObjectElement,
	ULearningAgentsObservationObject* InObservationObject,
	const int32 AgentId)
{
	FUAVObservationData Data;

	if (const AUAVActor* UAV = Cast<AUAVActor>(GetAgent(AgentId)))
	{
		CollectSelfData(*UAV, Data);
		CollectTargetData(*UAV, MaxTargetDistanceM, Data);
	}
	else
	{
		ensureMsgf(false, TEXT("Agent %d is not a valid AUAVActor."), AgentId);
		Data.Rays.Init(0.f, ExpectedRayCount);
	}

	OutObservationObjectElement = PackObservation(InObservationObject, Data);
}

void UUAVInteractor::SpecifyAgentAction_Implementation(
	FLearningAgentsActionSchemaElement& OutActionSchemaElement,
	ULearningAgentsActionSchema* InActionSchema)
{
	using Act = ULearningAgentsActions;

	// All raw outputs are centered around 0 with unit scale.
	// Mapping to the FlightCommand ranges happens in PerformAgentAction.
	TMap<FName, FLearningAgentsActionSchemaElement> Elements;
	Elements.Add("Pitch", Act::SpecifyFloatAction(InActionSchema, 1.f));
	Elements.Add("Roll", Act::SpecifyFloatAction(InActionSchema, 1.f));
	Elements.Add("Yaw", Act::SpecifyFloatAction(InActionSchema, 1.f));
	Elements.Add("Throttle", Act::SpecifyFloatAction(InActionSchema, 1.f));
	Elements.Add("Speedbrake", Act::SpecifyFloatAction(InActionSchema, 1.f));

	OutActionSchemaElement = Act::SpecifyStructAction(InActionSchema, Elements);
}

void UUAVInteractor::PerformAgentAction_Implementation(
	const ULearningAgentsActionObject* InActionObject,
	const FLearningAgentsActionObjectElement& InActionObjectElement,
	const int32 AgentId)
{
	using Act = ULearningAgentsActions;

	AUAVActor* UAV = Cast<AUAVActor>(GetAgent(AgentId));
	if (UAV == nullptr)
	{
		return;
	}

	TMap<FName, FLearningAgentsActionObjectElement> Elements;
	if (!Act::GetStructAction(Elements, InActionObject, InActionObjectElement))
	{
		return; // keep the previously latched command
	}

	float Pitch = 0.f;
	float Roll = 0.f;
	float Yaw = 0.f;
	float Throttle = 0.f;
	float Speedbrake = 0.f;

	bool bValid = true;
	bValid &= Act::GetFloatAction(Pitch, InActionObject, Elements.FindChecked("Pitch"));
	bValid &= Act::GetFloatAction(Roll, InActionObject, Elements.FindChecked("Roll"));
	bValid &= Act::GetFloatAction(Yaw, InActionObject, Elements.FindChecked("Yaw"));
	bValid &= Act::GetFloatAction(Throttle, InActionObject, Elements.FindChecked("Throttle"));
	bValid &= Act::GetFloatAction(Speedbrake, InActionObject, Elements.FindChecked("Speedbrake"));

	if (!ensureMsgf(bValid, TEXT("Agent %d: failed to read action."), AgentId))
	{
		return; // keep the previously latched command
	}

	FlightComputer::FlightCommand Command;
	Command.pitchCommand = static_cast<Float32>(SanitizeAxis(Pitch, -1.f, 1.f));
	Command.rollCommand = static_cast<Float32>(SanitizeAxis(Roll, -1.f, 1.f));
	Command.yawCommand = static_cast<Float32>(SanitizeAxis(Yaw, -1.f, 1.f));

	// Biased mapping: raw 0 -> 75 % throttle, so exploration happens around high power.
	// The full range stays reachable: raw -1.5 -> idle, raw +0.5 -> full.
	Command.throttle = static_cast<Float32>(SanitizeAxis(0.75f + 0.5f * Throttle, 0.f, 1.f));

	// One-sided mapping: raw <= 0 -> fully retracted, so the brake is closed by default.
	Command.speedbrake = static_cast<Float32>(SanitizeAxis(Speedbrake, 0.f, 1.f));

	UAV->SetFlightCommand(Command);
}
