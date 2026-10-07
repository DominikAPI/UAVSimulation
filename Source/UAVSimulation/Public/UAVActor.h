// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "FlightComputer.h"

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "UAVActor.generated.h"

UCLASS()
class UAVSIMULATION_API AUAVActor : public AActor
{
	GENERATED_BODY()

private:

	UPROPERTY()
	TObjectPtr<USceneComponent> Root;

	FlightComputer::FlightComputer FlightComputer;

	float ForwardSpeed;
	float MaxAcceleration;
	float MaxForwardSpeed;

	float MaxRollRate;
	float MaxPitchRate;
	float MaxYawRate;

	FlightComputer::Vector3 ToNED(const FVector& unrealVector) const;

	FlightComputer::Quaternion ToNED(const FQuat& unrealRotation) const;

	FVector ToUnreal(const FlightComputer::Vector3& NEDVector) const;

	FQuat ToUnreal(const FlightComputer::Quaternion& NEDRotation) const;
	
public:	
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "UAV")
	TObjectPtr<UStaticMeshComponent> Mesh;

	// Sets default values for this actor's properties
	AUAVActor();

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

public:	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

};
