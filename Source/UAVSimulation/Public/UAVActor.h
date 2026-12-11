//UAVActor.h
#pragma once

#include "FlightComputer.h"

#include "WingGeometry.h"
#include "AeroState.h"
#include "UAVTarget.h"

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "UAVActor.generated.h"

class UThrustComponent;
class UDragComponent;
class ULiftComponent;
class UAeroMomentsComponent;
class URaycastSensorComponent;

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

/** Physics-thread state snapshot consumed by the learning agent. */
struct FAgentStateSnapshot
{
	FCustomRigidBodyState Body;      // world space, from the same step as the aero data
	double AirspeedMS = 0.0;
	double AlphaRad = 0.0;
	double BetaRad = 0.0;
	double LoadFactor = 1.0;
	double ThrustFraction = 0.0;     // ThrustN / MaxThrustN
	bool bStalled = false;
	bool bLimitActive = false;
	bool bValid = false;             // false until the first valid physics step
};

/** Initial condition of an episode. */
USTRUCT(BlueprintType)
struct FUAVSpawnState
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	FVector LocationCm = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	FRotator Rotation = FRotator::ZeroRotator;

	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	float AirspeedMS = 60.f;

	// Initial throttle, also the latched command until the first decision.
	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	float Throttle = 0.6f;
};

UCLASS()
class UAVSIMULATION_API AUAVActor : public AActor, public IUAVTarget
{
	GENERATED_BODY()

private:

	static constexpr float GRAVITY = 9.80665f;

	/** Reset request handed from the game thread to the physics thread. Guarded by CommandLock. */
	struct FPendingReset
	{
		FCustomRigidBodyState Body;
		float Throttle = 0.f;
		uint32 Generation = 0;
		bool bRequested = false;
	};

	FlightComputer::FlightComputer FlightComputerUnit;

	FlightComputer::FlightCommand PendingCommand = { 
		0.0F, //pitch
		0.0F, //roll
		0.0F, //yaw
		0.0F, //throttle
		0.0F  //speedbrake
	};

	float TestTimer = 0.0f;
	double StepTestTimeS = 0.0;

	int32 AgentId = INDEX_NONE;

	FVector LastSpecificForceBody = FVector(0.0, 0.0, GRAVITY);
	std::atomic<bool> bStructuralFailure{ false };
	bool bIsDestroyed = false;

	TWeakObjectPtr<AActor> CurrentTarget;

	FlightComputer::Vector3 ToNED(const FVector& unrealVector) const;

	FlightComputer::Quaternion ToNED(const FQuat& unrealRotation) const;

	FVector ToUnreal(const FlightComputer::Vector3& NEDVector) const;

	FQuat ToUnreal(const FlightComputer::Quaternion& NEDRotation) const;

	FlightComputer::FlightComputerInput BuildFlightComputerInput(const FCustomRigidBodyState& Body, const FAeroState& Aero) const;

	void UpdateFlightDynamics(const FlightComputer::ControlOutput& Output, const FCustomRigidBodyState& Body,
		const FAeroState& Aero, float DeltaTime, FVector& OutForceN, FVector& OutTorqueNm);

	void RecordTelemetry(double SimTime, const FCustomRigidBodyState& Body, const FAeroState& Aero,
		const FlightComputer::ControlOutput& Output, uint32 StepGeneration);

	// Applies a pending reset to the body and all stateful components. Physics thread only.
	void ApplyResetOnPhysicsThread(FBodyInstanceAsyncPhysicsTickHandle& Handle, const FPendingReset& Reset);

	UFUNCTION()
	void OnMeshHit(UPrimitiveComponent* HitComp, AActor* OtherActor,
		UPrimitiveComponent* OtherComp, FVector NormalImpulse, const FHitResult& Hit);

	bool bCrashed = false;
	bool bHitTarget = false;

	// Protects LatestTelemetry and LatestAgentState (written on the physics thread).

	mutable FCriticalSection TelemetryLock;
	mutable FCriticalSection StateLock;
	mutable FCriticalSection CommandLock;

	FAgentStateSnapshot LatestAgentState;
	FFlightTelemetry LatestTelemetry;
	uint32 TelemetryStepCounter = 0;

	FCustomRigidBodyState MakeBodyState(const FUAVSpawnState& Spawn) const;

	FPendingReset PendingReset;

	// Incremented on every reset; physics steps from an older generation do not publish state.
	std::atomic<uint32> ResetGeneration{ 0 };

	std::atomic<bool> bIsViewTarget{ false };
	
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

	UPROPERTY(EditAnywhere, Category = "UAV|Wing")
	FWingGeometry Wing;

	UPROPERTY(VisibleAnywhere, Category = "UAV|Flight")
	TObjectPtr<ULiftComponent> Lift;

	UPROPERTY(VisibleAnywhere, Category = "UAV|Sensors")
	TObjectPtr<URaycastSensorComponent> RaycastSensors;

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

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bLogOnlyWhenViewTarget = true;

	/** Log every Nth physics step (1 = every step). */
	UPROPERTY(EditAnywhere, Category = "Debug", meta = (ClampMin = "1"))
	int32 LogEveryNSteps = 60;

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

public:	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

	virtual void AsyncPhysicsTickActor(float DeltaTime, float SimTime) override;

	// Thread-safe copies for the game thread.
	FAgentStateSnapshot GetAgentState() const;
	FlightComputer::FlightCommand GetLatchedCommand() const;

	/** Called by the AI (game thread). */
	void SetFlightCommand(const FlightComputer::FlightCommand& NewCommand);

	// Restores the UAV to the given state. Game thread only.
	void ResetToState(const FUAVSpawnState& Spawn);

	// Spawn state from the editor placement and InitialAirspeedMS (demo / inference).
	FUAVSpawnState MakeSpawnStateFromPlacement() const;

	// Kept for the demo: resets to the editor placement.
	void ApplyInitialState() { ResetToState(MakeSpawnStateFromPlacement()); }

	void SetCurrentTarget(AActor* NewTarget) { CurrentTarget = NewTarget; }

	void UpdateSensors();

	bool HasStructuralFailure() const { return bStructuralFailure.load(); }

	int32 GetAgentId() const { return AgentId; }

	void SetAgentId(int32 NewId) { AgentId = NewId; }

	const TArray<float>& GetRaycastSensorReadings() const;

	int32 GetRayCount() const;

	float GetAGLMeters() const;

	float GetNormalizedAGL() const;

	virtual FVector GetTargetWorldLocation() const override { return GetAgentState().Body.PositionCm; }
	virtual FVector GetTargetWorldVelocity() const override { return GetAgentState().Body.VelocityCmS; }
	virtual bool IsTargetActive() const override { return !bIsDestroyed; }
	virtual float GetCaptureRadius() const override { return Wing.SpanM * 100; }
	IUAVTarget* GetCurrentTarget() const { return Cast<IUAVTarget>(CurrentTarget.Get()); }
	virtual float GetTargetAGLCm() const override { return GetAGLMeters() * 100.f; }

	bool HasCrashed() const { return bCrashed; }
	bool HasHitTarget() const { return bHitTarget; }
	void ClearContactFlags() { bCrashed = false; bHitTarget = false; }
	bool IsViewTarget() const { return bIsViewTarget.load(std::memory_order_relaxed); }
};
