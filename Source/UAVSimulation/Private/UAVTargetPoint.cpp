// UAVTargetPoint.cpp
#include "UAVTargetPoint.h"

AUAVTargetPoint::AUAVTargetPoint()
{
	PrimaryActorTick.bCanEverTick = true;

	SceneRoot = CreateDefaultSubobject<USceneComponent>(TEXT("SceneRoot"));
	RootComponent = SceneRoot;
}

void AUAVTargetPoint::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	// Kinematic motion: velocity is known exactly, no finite differencing needed.
	if (!Velocity.IsNearlyZero())
	{
		SetActorLocation(GetActorLocation() + Velocity * DeltaTime);
	}
}