// Fill out your copyright notice in the Description page of Project Settings.


#include "UAVActor.h"

#include "ThrustComponent.h"
#include "DragComponent.h"
#include "LiftComponent.h"
#include "AeroMomentsComponent.h"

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

	Mesh->SetSimulatePhysics(true);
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

	ApplyInitialState();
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

	TestTimer += DeltaTime;

	if (TestTimer > 11.0f) 
	{
		PendingCommand = {
		   0.0F, //pitch
		   0.0F, //roll
		   0.0F, //yaw
		   1.0F, //throttle
		   0.0F  //speedbrake
		};
	}

	FFlightTelemetry T;
	{
		FScopeLock Lock(&TelemetryLock);
		T = LatestTelemetry;
	}

	if (GEngine != nullptr)
	{
		GEngine->AddOnScreenDebugMessage(1, 0.0f, T.bStalled ? FColor::Red : FColor::Green,
			FString::Printf(TEXT("V %.1f m/s | Alt %.0f m | Alpha %.1f deg | n %.2f g (cmd %.2f)%s%s"),
				T.AirspeedMS, T.AltitudeM, T.AlphaDeg, T.LoadFactor, T.CommandedLoadFactor,
				T.bLimitActive ? TEXT(" | LIMIT") : TEXT(""),
				T.bStalled ? TEXT(" | STALL") : TEXT("")));
	}
}

void AUAVActor::ApplyInitialState()
{
	Mesh->SetPhysicsLinearVelocity(GetActorForwardVector() * InitialAirspeedMS * 100.0); // m/s -> cm/s
	Mesh->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
}

void AUAVActor::AsyncPhysicsTickActor(float DeltaTime, float SimTime)
{
	Super::AsyncPhysicsTickActor(DeltaTime, SimTime);

	FBodyInstanceAsyncPhysicsTickHandle Handle = Mesh->GetBodyInstanceAsyncPhysicsTickHandle();
	if (!Handle.IsValid())
	{
		return;
	}

	// Physics-thread state (not the game-thread copy).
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

	FlightComputer::FlightCommand Command;
	{
		FScopeLock Lock(&CommandLock);
		Command = PendingCommand;
	}

	const FlightComputer::FlightComputerInput Input = BuildFlightComputerInput(Body, Aero);
	const FlightComputer::ControlOutput Output =
		FlightComputerUnit.Update(Input, Command, static_cast<Float32>(DeltaTime));

	FVector ForceN = FVector::ZeroVector;
	FVector TorqueNm = FVector::ZeroVector;
	UpdateFlightDynamics(Output, Body, Aero, DeltaTime, ForceN, TorqueNm);

	// Apply on the physics thread for exactly this step.
	Handle->AddForce(ForceN * 100.0);      // N -> kg*cm/s^2
	Handle->AddTorque(TorqueNm * 1.0e4);   // N*m -> kg*cm^2/s^2

	RecordTelemetry(SimTime, Body, Aero, Output);
}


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
	const double LoadFactor = LastSpecificForceBody.Z / 9.80665;
	if ((LoadFactor > UltimatePositiveLoadFactor) || (LoadFactor < -UltimateNegativeLoadFactor))
	{
		bStructuralFailure = true;
	}
}

void AUAVActor::RecordTelemetry(double SimTime, const FCustomRigidBodyState& Body, const FAeroState& Aero,
	const FlightComputer::ControlOutput& Output)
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
	T.LoadFactor = LastSpecificForceBody.Z / 9.80665;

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

	// UE_LOG is thread-safe, so the physics thread can log directly.
	if (bLogTelemetry && ((TelemetryStepCounter % static_cast<uint32>(FMath::Max(LogEveryNSteps, 1))) == 0))
	{
		UE_LOG(LogUAVFlight, Log,
			TEXT("t %.3f | V %.1f | Alt %.1f | a %.1f b %.1f | pitch %.1f roll %.1f gamma %.1f | q %.1f deg/s | CL %.2f Cm %.3f | n %.2f cmd %.2f%s | elev %.2f->%.2f | T %.0f D %.0f%s | Roll rate DegS : %.2f  Commanded roll rate DegS : %.2f  Aileron deflection: %.2f | Rudder deflection: %.2f  Yaw Rate DegS: %.2f"),
			T.SimTimeS, T.AirspeedMS, T.AltitudeM, T.AlphaDeg, T.BetaDeg,
			T.PitchDeg, T.RollDeg, T.FlightPathDeg, T.PitchRateDegS,
			T.CL, T.Cm, T.LoadFactor, T.CommandedLoadFactor, T.bLimitActive ? TEXT(" LIM") : TEXT(""),
			T.ElevatorCmd, T.ElevatorDeflection, T.ThrustN, T.DragN,
			T.bStalled ? TEXT(" | STALL") : TEXT(""),
			T.RollRateDegS, T.CommandedRollRateDegS, T.AileronDeflection,
			T.RudderDeflection, T.YawRateDegS);
	}
	++TelemetryStepCounter;

	FScopeLock Lock(&TelemetryLock);
	LatestTelemetry = T;
}
