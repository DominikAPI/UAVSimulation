// Fill out your copyright notice in the Description page of Project Settings.


#include "UAVActor.h"

#include "ThrustComponent.h"
#include "DragComponent.h"
#include "LiftComponent.h"
#include "AeroMomentsComponent.h"
#include "RaycastSensorComponent.h"

#include "AeroState.h"

#include "Engine/Engine.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

DEFINE_LOG_CATEGORY_STATIC(LogUAVFlight, Log, All);

// Sets default values
AUAVActor::AUAVActor()
{
 	// Set this actor to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;
	bAsyncPhysicsTickEnabled = true;

	Mesh = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Mesh"));
	RootComponent = Mesh;

	Thrust = CreateDefaultSubobject<UThrustComponent>(TEXT("Thrust"));
	Drag = CreateDefaultSubobject<UDragComponent>(TEXT("Drag"));
	Lift = CreateDefaultSubobject<ULiftComponent>(TEXT("Lift"));
	Moments = CreateDefaultSubobject<UAeroMomentsComponent>(TEXT("Moments"));
	RaycastSensors = CreateDefaultSubobject<URaycastSensorComponent>(TEXT("RaycastSensors"));

	RaycastSensors->SetupAttachment(Mesh);
	RaycastSensors->SetRelativeLocation(FVector(180.0, 0.0, 0.0));

	Mesh->SetSimulatePhysics(true);
	Mesh->SetNotifyRigidBodyCollision(true);
	Mesh->OnComponentHit.AddDynamic(this, &AUAVActor::OnMeshHit);
}

// Called when the game starts or when spawned
void AUAVActor::BeginPlay()
{
	Super::BeginPlay();

	Mesh->SetLinearDamping(0.0f);
	Mesh->SetAngularDamping(0.0f);
	Mesh->SetEnableGravity(true);
	Mesh->SetWorldScale3D(FVector(0.15, 0.15, 0.15));

	// The flight computer knows its own airframe: keep it consistent with the physics.
	FlightComputer::FlightComputerConfig Config = FlightComputerUnit.MakeDefaultConfig();
	Config.massKg = static_cast<Float32>(Mesh->GetMass());
	Config.wingAreaM2 = Wing.AreaM2;
	FlightComputerUnit.Initialize(Config);
}

FlightComputer::FlightComputerInput AUAVActor::BuildFlightComputerInput(const FCustomRigidBodyState& Body, const FAeroState& Aero) const
{
	// Unreal body (X fwd, Y right, Z up) -> FRD (X fwd, Y right, Z down)
	const FlightComputer::Vector3 SpecificForceFRD(
		static_cast<Float32>(LastSpecificForceBody.X),
		static_cast<Float32>(LastSpecificForceBody.Y),
		static_cast<Float32>(-LastSpecificForceBody.Z));

	// FAeroState rates already follow the aerospace (FRD) convention.
	const FlightComputer::Vector3 RatesFRD(
		static_cast<Float32>(Aero.RollRateRad),
		static_cast<Float32>(Aero.PitchRateRad),
		static_cast<Float32>(Aero.YawRateRad));

	const FlightComputer::FlightComputerInput Input =
	{
		ToNED(Body.PositionCm),
		ToNED(Body.VelocityCmS),
		ToNED(Body.Rotation),
		RatesFRD,
		SpecificForceFRD,
		static_cast<Float32>(Aero.AltitudeM),
		static_cast<Float32>(Aero.AirspeedMS),
		static_cast<Float32>(Aero.AlphaRad),
		static_cast<Float32>(Aero.BetaRad),
		static_cast<Float32>(Aero.DynamicPressure)
	};
	return Input;
}


FlightComputer::Vector3 AUAVActor::ToNED(const FVector& unrealVector) const
{
	constexpr float kCentimetersToMeters = 0.01f;

	return FlightComputer::Vector3(
		static_cast<Float32>(unrealVector.X * kCentimetersToMeters),
		static_cast<Float32>(unrealVector.Y * kCentimetersToMeters),
		static_cast<Float32>(-unrealVector.Z *kCentimetersToMeters));
}

FlightComputer::Quaternion AUAVActor::ToNED(const FQuat& Q) const
{
	return FlightComputer::Quaternion(
		static_cast<Float32>(Q.W), 
		static_cast<Float32>(-Q.X),
		static_cast<Float32>(-Q.Y), 
		static_cast<Float32>(Q.Z));
}

FVector AUAVActor::ToUnreal(const FlightComputer::Vector3& NEDVector) const
{
	constexpr float kMetersToCentimeters = 100.0f;

	return FVector(
		static_cast<double>(NEDVector.x * kMetersToCentimeters),
		static_cast<double>(NEDVector.y * kMetersToCentimeters),
		static_cast<double>(-NEDVector.z * kMetersToCentimeters)
	);
}

FQuat AUAVActor::ToUnreal(const FlightComputer::Quaternion& Q) const
{
	return FQuat(
		static_cast<double>(-Q.x), 
		static_cast<double>(-Q.y),
		static_cast<double>(Q.z), 
		static_cast<double>(Q.w));
}


// Called every frame
void AUAVActor::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	const UWorld* World = GetWorld();
	const APlayerController* PC = (World != nullptr) ? World->GetFirstPlayerController() : nullptr;
	bIsViewTarget.store((PC != nullptr) && (PC->GetViewTarget() == this), std::memory_order_relaxed);

	FFlightTelemetry T;
	{
		FScopeLock Lock(&TelemetryLock);
		T = LatestTelemetry;
	}

	if (GEngine != nullptr && bLogTelemetry)
	{
		GEngine->AddOnScreenDebugMessage(1, 0.0f, T.bStalled ? FColor::Red : FColor::Green,
			FString::Printf(TEXT("V %.1f m/s | Alt %.0f m | Alpha %.1f deg | n %.2f g (cmd %.2f)%s%s"),
				T.AirspeedMS, T.AltitudeM, T.AlphaDeg, T.LoadFactor, T.CommandedLoadFactor,
				T.bLimitActive ? TEXT(" | LIMIT") : TEXT(""),
				T.bStalled ? TEXT(" | STALL") : TEXT("")));
	}
}

void AUAVActor::AsyncPhysicsTickActor(float DeltaTime, float SimTime)
{
	Super::AsyncPhysicsTickActor(DeltaTime, SimTime);

	FBodyInstanceAsyncPhysicsTickHandle Handle = Mesh->GetBodyInstanceAsyncPhysicsTickHandle();
	if (!Handle.IsValid())
	{
		return;
	}

	FlightComputer::FlightCommand Command;
	FPendingReset Reset;
	{
		FScopeLock Lock(&CommandLock);
		Command = PendingCommand;
		Reset = PendingReset; // Generation is copied even when no reset is pending
		PendingReset.bRequested = false;
	}

	// The reset generation this step belongs to; checked again before publishing.
	const uint32 StepGeneration = Reset.Generation;

	if (Reset.bRequested)
	{
		ApplyResetOnPhysicsThread(Handle, Reset);
	}

	// Physics-thread state (includes the reset if one was just applied).
	FCustomRigidBodyState Body;
	Body.PositionCm = Handle->X();
	Body.Rotation = FQuat(Handle->R());
	Body.VelocityCmS = Handle->V();
	Body.AngularVelocityRad = Handle->W();
	Body.MassKg = Handle->M();

	const FAeroState Aero = FAeroState::Compute(Body, WindVelocityMS, OriginAltitudeM);
	if (!Aero.bValid)
	{
		return;
	}

	const FlightComputer::FlightComputerInput Input = BuildFlightComputerInput(Body, Aero);
	const FlightComputer::ControlOutput Output =
		FlightComputerUnit.Update(Input, Command, static_cast<Float32>(DeltaTime));

	FVector ForceN = FVector::ZeroVector;
	FVector TorqueNm = FVector::ZeroVector;
	UpdateFlightDynamics(Output, Body, Aero, DeltaTime, ForceN, TorqueNm);

	Handle->AddForce(ForceN * 100.0);      // N -> kg*cm/s^2
	Handle->AddTorque(TorqueNm * 1.0e4);   // N*m -> kg*cm^2/s^2

	RecordTelemetry(SimTime, Body, Aero, Output, StepGeneration);
}

void AUAVActor::SetFlightCommand(const FlightComputer::FlightCommand& NewCommand)
{
	// Read by AsyncPhysicsTickActor on the physics thread every step until the next decision.
	FScopeLock Lock(&CommandLock);
	PendingCommand = NewCommand;
}

void AUAVActor::UpdateSensors()
{
	RaycastSensors->UpdateSensor();
}

const TArray<float>& AUAVActor::GetRaycastSensorReadings() const { return RaycastSensors->GetReadings(); }

int32 AUAVActor::GetRayCount() const { return RaycastSensors->GetRayCount(); }

float AUAVActor::GetAGLMeters() const { return RaycastSensors->GetAGLMeters(); }

float AUAVActor::GetNormalizedAGL() const { return RaycastSensors->GetNormalizedAGL(); }


void AUAVActor::UpdateFlightDynamics(const FlightComputer::ControlOutput& Output, const FCustomRigidBodyState& Body,
	const FAeroState& Aero, float DeltaTime, FVector& OutForceN, FVector& OutTorqueNm)
{
	const FLiftCoefficients Coeff = Lift->ComputeForce(Body, Aero, Wing);
	Thrust->ComputeForce(Output.throttle, Body, Aero, DeltaTime);
	Drag->ComputeForce(Body, Aero, Wing, DeltaTime, Coeff.CDLift, Output.speedbrake);
	Moments->ComputeMoments(Body, Aero, Wing, Output.aileron, Output.elevator, Output.rudder,
		Coeff.SignedStallDepth, DeltaTime);

	OutForceN = Lift->GetLastForceWorldN() + Thrust->GetLastForceWorldN()
		+ Drag->GetLastForceWorldN() + Moments->GetLastSideForceWorldN();
	OutTorqueNm = Moments->GetLastTorqueWorldNm() + Thrust->GetLastTorqueWorldNm();

	// Accelerometer model: sum of all non-gravitational forces / mass, body frame.
	LastSpecificForceBody = Body.ToBody(OutForceN / Body.MassKg);

	// Structural monitor: beyond ultimate load the airframe fails (end the RL episode).
	const double LoadFactor = LastSpecificForceBody.Z / GRAVITY;
	if ((LoadFactor > UltimatePositiveLoadFactor) || (LoadFactor < -UltimateNegativeLoadFactor))
	{
		bStructuralFailure = true;
	}
}

void AUAVActor::ApplyResetOnPhysicsThread(FBodyInstanceAsyncPhysicsTickHandle& Handle, const FPendingReset& Reset)
{
	Handle->SetX(Reset.Body.PositionCm);
	Handle->SetR(Reset.Body.Rotation);
	Handle->SetV(Reset.Body.VelocityCmS);
	Handle->SetW(Reset.Body.AngularVelocityRad);

	FlightComputerUnit.ResetState();
	Thrust->ResetState(Reset.Throttle);
	Moments->ResetState();
	Drag->ResetState();
	Lift->ResetState();

	// Level 1 g flight: the flight computer must not see the crash impact as a load spike.
	LastSpecificForceBody = FVector(0.0, 0.0, GRAVITY);
}

void AUAVActor::RecordTelemetry(double SimTime, const FCustomRigidBodyState& Body, const FAeroState& Aero,
	const FlightComputer::ControlOutput& Output, uint32 StepGeneration)
{
	FFlightTelemetry T;

	const FRotator Attitude = Body.Rotation.Rotator();
	const FVector VelocityMS = Body.VelocityCmS / 100.0;
	const double GroundSpeedMS = VelocityMS.Size();

	T.SimTimeS = SimTime;
	T.AirspeedMS = Aero.AirspeedMS;
	T.AltitudeM = Aero.AltitudeM;
	T.AlphaDeg = FMath::RadiansToDegrees(Aero.AlphaRad);
	T.BetaDeg = FMath::RadiansToDegrees(Aero.BetaRad);
	T.PitchDeg = Attitude.Pitch;
	T.RollDeg = Attitude.Roll;
	T.FlightPathDeg = (GroundSpeedMS > KINDA_SMALL_NUMBER)
		? FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(VelocityMS.Z / GroundSpeedMS, -1.0, 1.0)))
		: 0.0;
	T.PitchRateDegS = FMath::RadiansToDegrees(Aero.PitchRateRad);
	T.CL = Lift->GetLastLiftCoefficient();
	T.Cm = Moments->GetLastCm();
	T.LoadFactor = LastSpecificForceBody.Z / GRAVITY;

	const FlightComputer::FlightComputerStatus& Status = FlightComputerUnit.GetStatus();
	T.CommandedLoadFactor = Status.commandedLoadFactor;
	T.bLimitActive = Status.loadFactorLimitActive;

	T.ElevatorCmd = Output.elevator;
	T.ElevatorDeflection = Moments->GetElevatorDeflection();
	T.ThrustN = Thrust->GetCurrentThrustN();
	T.DragN = Drag->GetLastForceWorldN().Size();
	T.bStalled = FMath::Abs(Lift->GetLastStallDepth()) > 0.01f;

	T.RollRateDegS = FMath::RadiansToDegrees(Aero.RollRateRad);
	T.CommandedRollRateDegS = FMath::RadiansToDegrees(Status.commandedRollRate);
	T.AileronDeflection = Moments->GetAileronDeflection();

	T.RudderDeflection = Moments->GetRudderDeflection();
	T.YawRateDegS = FMath::RadiansToDegrees(Aero.YawRateRad);

	const bool bFocused = !bLogOnlyWhenViewTarget || bIsViewTarget.load(std::memory_order_relaxed);
	const bool bLogThisStep = (TelemetryStepCounter % static_cast<uint32>(FMath::Max(LogEveryNSteps, 1))) == 0;

	if (bLogTelemetry && bFocused && bLogThisStep)
	{
		UE_LOG(LogUAVFlight, Log,
			TEXT("[Agent %d] t %.3f | V %.1f | Alt %.1f | a %.1f b %.1f | pitch %.1f roll %.1f gamma %.1f | q %.1f deg/s | CL %.2f Cm %.3f | n %.2f cmd %.2f%s | elev %.2f->%.2f | thr %.2f->%.2f | T %.0f D %.0f%s | Roll rate DegS : %.2f  Commanded roll rate DegS : %.2f  Aileron deflection: %.2f | Rudder deflection: %.2f  Yaw Rate DegS: %.2f"),
			AgentId, T.SimTimeS, T.AirspeedMS, T.AltitudeM, T.AlphaDeg, T.BetaDeg,
			T.PitchDeg, T.RollDeg, T.FlightPathDeg, T.PitchRateDegS,
			T.CL, T.Cm, T.LoadFactor, T.CommandedLoadFactor, T.bLimitActive ? TEXT(" LIM") : TEXT(""),
			T.ElevatorCmd, T.ElevatorDeflection,
			Output.throttle, Thrust->GetCurrentThrottle(),
			T.ThrustN, T.DragN,
			T.bStalled ? TEXT(" | STALL") : TEXT(""),
			T.RollRateDegS, T.CommandedRollRateDegS, T.AileronDeflection,
			T.RudderDeflection, T.YawRateDegS);
	}

	FAgentStateSnapshot State;
	State.Body = Body;
	State.AirspeedMS = T.AirspeedMS;
	State.AlphaRad = FMath::DegreesToRadians(T.AlphaDeg);
	State.BetaRad = FMath::DegreesToRadians(T.BetaDeg);
	State.LoadFactor = T.LoadFactor;
	State.ThrustFraction = Thrust->GetCurrentThrottle();
	State.bStalled = T.bStalled;
	State.bLimitActive = T.bLimitActive;
	State.bValid = true;

	FScopeLock Lock(&StateLock);
	if (StepGeneration != ResetGeneration.load())
	{
		return;
	}

	++TelemetryStepCounter;

	LatestTelemetry = T;
	LatestAgentState = State;
}

FAgentStateSnapshot AUAVActor::GetAgentState() const
{
	FScopeLock Lock(&StateLock);
	return LatestAgentState;
}

FlightComputer::FlightCommand AUAVActor::GetLatchedCommand() const
{
	FScopeLock Lock(&CommandLock);
	return PendingCommand;
}

void AUAVActor::OnMeshHit(UPrimitiveComponent* HitComp, AActor* OtherActor,
	UPrimitiveComponent* OtherComp, FVector NormalImpulse, const FHitResult& Hit)
{
	// Ramming the assigned target counts as a hit, anything else as a crash.
	if ((OtherActor != nullptr) && (OtherActor == CurrentTarget.Get()))
	{
		bHitTarget = true;
	}
	else
	{
		bCrashed = true;
	}
}

FCustomRigidBodyState AUAVActor::MakeBodyState(const FUAVSpawnState& Spawn) const
{
	const FQuat Rotation = Spawn.Rotation.Quaternion();

	FCustomRigidBodyState Body;
	Body.PositionCm = Spawn.LocationCm;
	Body.Rotation = Rotation;
	// Airspeed is relative to the air mass, so the inertial velocity includes the wind.
	Body.VelocityCmS = (Rotation.GetForwardVector() * Spawn.AirspeedMS + WindVelocityMS) * 100.0;
	Body.AngularVelocityRad = FVector::ZeroVector;
	Body.MassKg = Mesh->GetMass();
	return Body;
}

FUAVSpawnState AUAVActor::MakeSpawnStateFromPlacement() const
{
	FUAVSpawnState Spawn;
	Spawn.LocationCm = GetActorLocation();
	Spawn.Rotation = GetActorRotation();
	Spawn.AirspeedMS = InitialAirspeedMS;
	return Spawn;
}

void AUAVActor::ResetToState(const FUAVSpawnState& Spawn)
{
	const FCustomRigidBodyState Body = MakeBodyState(Spawn);
	const uint32 Generation = ++ResetGeneration;

	// 1. Hand the reset to the physics thread, together with a neutral command.
	{
		FScopeLock Lock(&CommandLock);

		PendingCommand = FlightComputer::FlightCommand();
		PendingCommand.pitchCommand = 0.0F;  // 1 g
		PendingCommand.rollCommand = 0.0F;
		PendingCommand.yawCommand = 0.0F;
		PendingCommand.throttle = static_cast<Float32>(Spawn.Throttle);
		PendingCommand.speedbrake = 0.0F;

		PendingReset.Body = Body;
		PendingReset.Throttle = Spawn.Throttle;
		PendingReset.Generation = Generation;
		PendingReset.bRequested = true;
	}

	// 2. Move the game-thread copy right away, so sensors trace from the new pose.
	SetActorLocationAndRotation(Spawn.LocationCm, Spawn.Rotation, false, nullptr, ETeleportType::TeleportPhysics);

	// 3. Seed the snapshot: the trainer gathers observations right after a reset.
	{
		FAgentStateSnapshot Seed;
		Seed.Body = Body;
		Seed.AirspeedMS = Spawn.AirspeedMS;
		Seed.LoadFactor = 1.0;
		Seed.ThrustFraction = Spawn.Throttle; // approximation until the engine reports
		Seed.bValid = true;

		FScopeLock Lock(&StateLock);
		LatestAgentState = Seed;
		LatestTelemetry = FFlightTelemetry();
	}

	ClearContactFlags();
	UpdateSensors();
}
