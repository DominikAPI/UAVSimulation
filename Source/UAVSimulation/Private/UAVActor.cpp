// Fill out your copyright notice in the Description page of Project Settings.


#include "UAVActor.h"

// Sets default values
AUAVActor::AUAVActor()
{
 	// Set this actor to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;
	FlightComputer.Initialize();

	Root = CreateDefaultSubobject<USceneComponent>(TEXT("RootComponent"));
	RootComponent = Root;

	Mesh = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Mesh"));
	Mesh->SetupAttachment(Root);

	ForwardSpeed = 0.0F;
	MaxAcceleration = 1000.0F;
	MaxForwardSpeed = 10000.0F;

	MaxRollRate = FMath::DegreesToRadians(90.0F);
	MaxPitchRate = FMath::DegreesToRadians(45.0F);
	MaxYawRate = FMath::DegreesToRadians(45.0F);
}

// Called when the game starts or when spawned
void AUAVActor::BeginPlay()
{
	Super::BeginPlay();

	//Mesh->SetWorldScale3D(FVector(0.005, 0.005, 0.005));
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

	const FlightComputer::Vector3 position =
		ToNED(GetActorLocation());

	const FlightComputer::Vector3 velocity =
		ToNED(GetVelocity());

	const FlightComputer::Quaternion attitude =
		ToNED(GetActorQuat());

	const Float32 altitude =
		static_cast<Float32>(-position.z);

	const Float32 airspeed =
		velocity.Magnitude();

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
		50.0F  // desiredAirspeed
	};

	const FlightComputer::ControlOutput output =
		FlightComputer.Update(
			input,
			command,
			static_cast<Float32>(DeltaTime));

	ForwardSpeed += output.throttle * MaxAcceleration * DeltaTime;
	ForwardSpeed = FMath::Min(ForwardSpeed, MaxForwardSpeed);

	const float RollRate =
		output.aileron * MaxRollRate;

	const float PitchRate =
		output.elevator * MaxPitchRate;

	const float YawRate =
		output.rudder * MaxYawRate;

	const FVector AngularVelocity(
		RollRate,
		PitchRate,
		-YawRate);

	const float AngularSpeed = AngularVelocity.Size();

	if (AngularSpeed > KINDA_SMALL_NUMBER)
	{
		const FVector RotationAxis = AngularVelocity / AngularSpeed;

		const FQuat DeltaRotation(
			RotationAxis,
			AngularSpeed * DeltaTime);

		SetActorRotation(
			GetActorQuat() * DeltaRotation);
	}

	const FVector ForwardDirection =
		GetActorForwardVector();

	AddActorWorldOffset(
		ForwardDirection * ForwardSpeed * DeltaTime);
}

