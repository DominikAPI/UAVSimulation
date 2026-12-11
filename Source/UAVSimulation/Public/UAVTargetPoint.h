// UAVTargetPoint.h
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "UAVTarget.h"
#include "UAVTargetPoint.generated.h"

/** Static or constant-velocity target, used for training curriculum stages. */
UCLASS()
class UAVSIMULATION_API AUAVTargetPoint : public AActor, public IUAVTarget
{
	GENERATED_BODY()

public:
	AUAVTargetPoint();

	virtual void Tick(float DeltaTime) override;

	void SetMotion(const FVector& InHorizontalVelocity, bool bInFollowTerrain, float InMinClearanceCm);

	virtual FVector GetTargetWorldLocation() const override { return GetActorLocation(); }
	virtual FVector GetTargetWorldVelocity() const override { return CurrentVelocity; }
	virtual bool IsTargetActive() const override { return bActive; }
	virtual float GetCaptureRadius() const override { return CaptureRadiusCm; }
	virtual float GetTargetAGLCm() const override { return CachedAGLCm; }

	void SetTargetActive(bool bInActive) { bActive = bInActive; }
	void SetTargetVelocity(FVector NewVelocity) { Velocity = NewVelocity; }
	void SetTargetCaptureRadius(float NewCaptureRadiusCm) { CaptureRadiusCm = NewCaptureRadiusCm; }
	void SetMovementBounds(const FBox& InBounds) { MovementBounds = InBounds; }

protected:
	UPROPERTY(VisibleAnywhere, Category = "Target")
	TObjectPtr<USceneComponent> SceneRoot;

	// Constant world-space velocity in cm/s. Zero means a static target.
	UPROPERTY(EditAnywhere, Category = "Target")
	FVector Velocity = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, Category = "Target", meta = (ClampMin = 0))
	float CaptureRadiusCm = 1500.f;

	// Climbs this early for terrain ahead.
	UPROPERTY(EditAnywhere, Category = "Target|Motion", meta = (ClampMin = "0"))
	float TerrainLookaheadS = 3.f;

	UPROPERTY(EditAnywhere, Category = "Target|Motion", meta = (ClampMin = "1"))
	float MaxClimbRateMS = 30.f;

private:
	bool bActive = true;
	FBox MovementBounds = FBox(ForceInit);

	double TraceGroundZ(const FVector& Location) const;

	FVector HorizontalVelocity = FVector::ZeroVector;  // cm/s, Z = 0
	FVector CurrentVelocity = FVector::ZeroVector;     // cm/s, actual motion incl. climbs
	double CruiseZ = 0.0;                              // constant-altitude mode
	double CruiseAGLCm = 0.0;                          // terrain-following mode
	float MinClearanceCm = 3000.f;
	float CachedAGLCm = 0.f;
	bool bFollowTerrain = false;
};