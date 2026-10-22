#pragma once

#include "FlightComputer.h"
#include "WingGeometry.h"

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "UAVActor.generated.h"

class UThrustComponent;
class UDragComponent;
class ULiftComponent;
class UAeroMomentsComponent;
struct FWingGeometry;

UCLASS()
class UAVSIMULATION_API AUAVActor : public AActor
{
	GENERATED_BODY()

private:

	FlightComputer::FlightComputer FlightComputer;

	float ForwardSpeed;
	float MaxAcceleration;
	float MaxForwardSpeed;

	float MaxRollRate;
	float MaxPitchRate;
	float MaxYawRate;

	float MaxRollTorque;
	float MaxPitchTorque;
	float MaxYawTorque;

	FlightComputer::Vector3 ToNED(const FVector& unrealVector) const;

	FlightComputer::Quaternion ToNED(const FQuat& unrealRotation) const;

	FVector ToUnreal(const FlightComputer::Vector3& NEDVector) const;

	FQuat ToUnreal(const FlightComputer::Quaternion& NEDRotation) const;
	
public:
	// Sets default values for this actor's properties
	AUAVActor();

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "UAV")
	TObjectPtr<UStaticMeshComponent> Mesh;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "UAV|Thrust")
	TObjectPtr<UThrustComponent> Thrust;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "UAV|Drag")
	TObjectPtr<UDragComponent> Drag;

	UPROPERTY(VisibleAnywhere, Category = "UAV|Flight")
	TObjectPtr<UAeroMomentsComponent> Moments;

	UPROPERTY(EditAnywhere, Category = "Wing")
	FWingGeometry Wing;

	UPROPERTY(VisibleAnywhere, Category = "Flight")
	TObjectPtr<ULiftComponent> Lift;

	UPROPERTY(EditAnywhere, Category = "Environment")
	FVector WindVelocityMS = FVector::ZeroVector;

	/** Altitude above sea level of the Unreal world Z = 0 plane, in meters. */
	UPROPERTY(EditAnywhere, Category = "Environment")
	double OriginAltitudeM = 0.0;

	UPROPERTY(EditAnywhere, Category = "Demo")
	float InitialAirspeedMS = 50.0f;

	UPROPERTY(EditAnywhere, Category = "Demo")
	float InitialAltitudeM = 1000.0f;

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

public:	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

	virtual void AsyncPhysicsTickActor(float DeltaTime, float SimTime) override;

private:
	void ApplyInitialState();

	void UpdateFlightDynamics(const FlightComputer::ControlOutput& Output, float DeltaTime);

};
