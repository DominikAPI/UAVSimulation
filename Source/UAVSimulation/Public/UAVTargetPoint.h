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

	virtual FVector GetTargetWorldLocation() const override { return GetActorLocation(); }
	virtual FVector GetTargetWorldVelocity() const override { return Velocity; }
	virtual bool IsTargetActive() const override { return bActive; }
	virtual float GetCaptureRadius() const override { return CaptureRadiusCm; }

	void SetTargetActive(bool bInActive) { bActive = bInActive; }
	void SetTargetVelocity(FVector NewVelocity) { Velocity = NewVelocity; }
	void SetTargetCaptureRadius(float NewCaptureRadiusCm) { CaptureRadiusCm = NewCaptureRadiusCm; }

protected:
	UPROPERTY(VisibleAnywhere, Category = "Target")
	TObjectPtr<USceneComponent> SceneRoot;

	// Constant world-space velocity in cm/s. Zero means a static target.
	UPROPERTY(EditAnywhere, Category = "Target")
	FVector Velocity = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, Category = "Target", meta = (ClampMin = 0))
	float CaptureRadiusCm = 1500.f;

private:
	bool bActive = true;
};