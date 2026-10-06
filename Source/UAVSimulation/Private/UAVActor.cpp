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
}

// Called when the game starts or when spawned
void AUAVActor::BeginPlay()
{
	Super::BeginPlay();

	Mesh->SetWorldScale3D(FVector(0.005, 0.005, 0.005));
}

// Called every frame
void AUAVActor::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	FlightComputer::FlightComputerInput input =
	{
		FlightComputer::Vector3(0.0F, 0.0F, 0.0F),
		FlightComputer::Vector3(0.0F, 0.0F, 0.0F),
		FlightComputer::Quaternion::Identity(),
		FlightComputer::Vector3(0.0F, 0.0F, 0.0F),
		FlightComputer::Vector3(0.0F, 0.0F, 0.0F),
		0.0F,
		0.0F
	};

	FlightComputer::FlightCommand command =
	{
		0.0F,
		0.0F,
		0.0F,
		0.0F
	};

	const FlightComputer::ControlOutput output =
		FlightComputer.Update(
			input,
			command,
			static_cast<Float32>(DeltaTime));

	ForwardSpeed += output.throttle * MaxAcceleration * DeltaTime;

	ForwardSpeed = FMath::Min(ForwardSpeed, MaxForwardSpeed);

	const FVector ForwardDirection = GetActorForwardVector();

	AddActorWorldOffset(
		ForwardDirection * ForwardSpeed * DeltaTime);

}

