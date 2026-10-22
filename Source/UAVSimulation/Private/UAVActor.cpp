// Fill out your copyright notice in the Description page of Project Settings.


#include "UAVActor.h"

#include "ThrustComponent.h"
#include "DragComponent.h"
#include "LiftComponent.h"
#include "AeroMomentsComponent.h"

#include "AeroState.h"

#include "Engine/Engine.h"

// Sets default values
AUAVActor::AUAVActor()
{
 	// Set this actor to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;
	bAsyncPhysicsTickEnabled = true;

	FlightComputer.Initialize();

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

	ApplyInitialState();
}

FlightComputer::Vector3 AUAVActor::ToNED(const FVector& unrealVector) const
{
	constexpr float kCentimetersToMeters = 0.01f;

	return FlightComputer::Vector3(
		static_cast<Float32>(unrealVector.X * kCentimetersToMeters),
		static_cast<Float32>(unrealVector.Y * kCentimetersToMeters),
		static_cast<Float32>(-unrealVector.Z *kCentimetersToMeters));
}

FlightComputer::Quaternion AUAVActor::ToNED(const FQuat& unrealRotation) const
{
	return FlightComputer::Quaternion(
		static_cast<Float32>(unrealRotation.W),
		static_cast<Float32>(unrealRotation.X),
		static_cast<Float32>(unrealRotation.Y),
		static_cast<Float32>(-unrealRotation.Z)
	);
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

FQuat AUAVActor::ToUnreal(const FlightComputer::Quaternion& NEDRotation) const
{
	return FQuat(
		static_cast<double>(NEDRotation.x),
		static_cast<double>(NEDRotation.y),
		static_cast<double>(-NEDRotation.z),
		static_cast<double>(NEDRotation.w)
	);
}


// Called every frame
void AUAVActor::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);	

	const FAeroState Aero = FAeroState::Compute(Mesh, WindVelocityMS, OriginAltitudeM);
	if (!Aero.bValid)
	{
		return;
	}

	const float AlphaDeg = FMath::RadiansToDegrees(Aero.AlphaRad);
	const float LiftN = Lift->GetLastLiftN();
	const float LoadFactor = LiftN / (Mesh->GetMass() * 9.80665f);
	const bool bStalled = FMath::Abs(Lift->GetLastStallDepth()) > 0.01f;

	GEngine->AddOnScreenDebugMessage(1, 0.0f, bStalled ? FColor::Red : FColor::Green,
		FString::Printf(TEXT("V %.1f m/s | Alt %.0f m | Alpha %.1f deg | CL %.2f | n %.2f g %s"),
			Aero.AirspeedMS, Aero.AltitudeM, AlphaDeg, Lift->GetLastLiftCoefficient(), LoadFactor,
			bStalled ? TEXT("| STALL") : TEXT("")));

	UE_LOG(LogTemp, Log, TEXT("V %.1f m/s | Alt %.0f m | Alpha %.1f deg | CL %.2f | n %.2f g %s"),
		Aero.AirspeedMS, Aero.AltitudeM, AlphaDeg, Lift->GetLastLiftCoefficient(), LoadFactor,
		bStalled ? TEXT("| STALL") : TEXT(""));
}

void AUAVActor::ApplyInitialState()
{
	Mesh->SetPhysicsLinearVelocity(GetActorForwardVector() * InitialAirspeedMS * 100.0); // m/s -> cm/s
	Mesh->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
}

void AUAVActor::AsyncPhysicsTickActor(float DeltaTime, float SimTime)
{
	Super::AsyncPhysicsTickActor(DeltaTime, SimTime);

	const FlightComputer::Vector3 position = ToNED(GetActorLocation());

	const FlightComputer::Vector3 velocity = ToNED(GetVelocity());

	const FlightComputer::Quaternion attitude = ToNED(GetActorQuat());

	const Float32 altitude = static_cast<Float32>(-position.z);

	const Float32 airspeed = velocity.Magnitude();

	FlightComputer::FlightComputerInput input =
	{
		position,
		velocity,
		attitude,
		FlightComputer::Vector3(0.0F, 0.0F, 0.0F),
		FlightComputer::Vector3(0.0F, 0.0F, 0.0F),
		altitude,
		airspeed
	};

	FlightComputer::FlightCommand command =
	{
		0.0F,   // desiredRoll
		0.0F,   // desiredPitch
		0.0F,   // desiredHeading
		100.0F  // desiredAirspeed
	};

	const FlightComputer::ControlOutput Output =
		FlightComputer.Update(
			input,
			command,
			static_cast<Float32>(DeltaTime));

	UpdateFlightDynamics(Output, DeltaTime);
}

void AUAVActor::UpdateFlightDynamics(const FlightComputer::ControlOutput& Output, float DeltaTime)
{

	UE_LOG(LogTemp, Log, TEXT("Cmd: ail %.2f elev %.2f rud %.2f thr %.2f"),
		Output.aileron, Output.elevator, Output.rudder, Output.throttle);

	const FAeroState Aero = FAeroState::Compute(Mesh, WindVelocityMS, OriginAltitudeM);
	if (!Aero.bValid)
	{
		return;
	}

	const FLiftCoefficients Coeff = Lift->ApplyForce(Mesh, Aero, Wing);
	Thrust->ApplyForce(Output.throttle, Mesh, Aero, DeltaTime);
	Drag->ApplyForce(Mesh, Aero, Wing, DeltaTime, Coeff.CDLift, Output.speedbrake);
	Moments->ApplyMoments(Mesh, Aero, Wing, Output.aileron, Output.elevator, Output.rudder,
		Coeff.SignedStallDepth, DeltaTime);
}
