#pragma once

#include "FlightComputer.h"

#include "WingGeometry.h"
#include "AeroState.h"

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "UAVActor.generated.h"

class UThrustComponent;
class UDragComponent;
class ULiftComponent;
class UAeroMomentsComponent;

/** One physics step of flight data, recorded on the physics thread. */
struct FFlightTelemetry
{
	double SimTimeS = 0.0;
	double AirspeedMS = 0.0;
	double AltitudeM = 0.0;
	double AlphaDeg = 0.0;
	double BetaDeg = 0.0;
	double PitchDeg = 0.0;
	double RollDeg = 0.0;
	double FlightPathDeg = 0.0;
	double PitchRateDegS = 0.0;
	double CL = 0.0;
	double Cm = 0.0;
	double LoadFactor = 0.0;
	double CommandedLoadFactor = 1.0;
	double ElevatorCmd = 0.0;
	double ElevatorDeflection = 0.0;
	double ThrustN = 0.0;
	double DragN = 0.0;
	double RollRateDegS = 0.0;
	double CommandedRollRateDegS = 0.0;
	double AileronDeflection = 0.0;
	double RudderDeflection = 0.0;
	double YawRateDegS = 0.0;
	bool bStalled = false;
	bool bLimitActive = false;
};

UCLASS()
class UAVSIMULATION_API AUAVActor : public AActor
{
	GENERATED_BODY()

private:

	FlightComputer::FlightComputer FlightComputerUnit;
	FCriticalSection CommandLock;
	FlightComputer::FlightCommand PendingCommand = { 
		1.0F, //pitch
		0.0F, //roll
		0.0F, //yaw
		1.0F, //throttle
		0.0F  //speedbrake
	};

	float TestTimer = 0.0f;

	FVector LastSpecificForceBody = FVector(0.0, 0.0, 9.80665);
	bool bStructuralFailure = false;

	FlightComputer::Vector3 ToNED(const FVector& unrealVector) const;

	FlightComputer::Quaternion ToNED(const FQuat& unrealRotation) const;

	FVector ToUnreal(const FlightComputer::Vector3& NEDVector) const;

	FQuat ToUnreal(const FlightComputer::Quaternion& NEDRotation) const;

	void ApplyInitialState();

	FlightComputer::FlightComputerInput BuildFlightComputerInput(const FCustomRigidBodyState& Body, const FAeroState& Aero) const;

	void UpdateFlightDynamics(const FlightComputer::ControlOutput& Output, const FCustomRigidBodyState& Body,
		const FAeroState& Aero, float DeltaTime, FVector& OutForceN, FVector& OutTorqueNm);

	void RecordTelemetry(double SimTime, const FCustomRigidBodyState& Body, const FAeroState& Aero,
		const FlightComputer::ControlOutput& Output);

	FCriticalSection TelemetryLock;
	FFlightTelemetry LatestTelemetry;
	uint32 TelemetryStepCounter = 0;
	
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

	UPROPERTY(EditAnywhere, Category = "Structure")
	float OriginAltitudeM = 0;

	/** Ultimate load = 1.5 x limit load (standard safety factor). */
	UPROPERTY(EditAnywhere, Category = "Structure")
	float UltimatePositiveLoadFactor = 11.25f;

	UPROPERTY(EditAnywhere, Category = "Structure")
	float UltimateNegativeLoadFactor = 4.5f;

	UPROPERTY(EditAnywhere, Category = "Demo")
	float InitialAirspeedMS = 100.0f;

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bLogTelemetry = true;

	/** Log every Nth physics step (1 = every step). */
	UPROPERTY(EditAnywhere, Category = "Debug", meta = (ClampMin = "1"))
	int32 LogEveryNSteps = 1;

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

public:	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

	virtual void AsyncPhysicsTickActor(float DeltaTime, float SimTime) override;

	/** Called by the AI (game thread). */
	void SetFlightCommand(const FlightComputer::FlightCommand& NewCommand);

	bool HasStructuralFailure() const { return bStructuralFailure; }
};
