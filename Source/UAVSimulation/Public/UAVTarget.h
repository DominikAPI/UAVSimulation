// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "UAVTarget.generated.h"

// This class does not need to be modified.
UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UUAVTarget : public UInterface
{
	GENERATED_BODY()
};

/**
 * 
 */
class UAVSIMULATION_API IUAVTarget
{
	GENERATED_BODY()

public:
	// World-space position, in cm.
	// (Not named GetTargetLocation to avoid clashing with AActor::GetTargetLocation.)
	virtual FVector GetTargetWorldLocation() const = 0;

	// World-space velocity, in cm/s. Zero for static targets.
	virtual FVector GetTargetWorldVelocity() const = 0;

	// False once the target is destroyed, intercepted or reached.
	virtual bool IsTargetActive() const = 0;

	// Distance at which the target counts as reached / hit, in cm.
	virtual float GetCaptureRadius() const = 0;

	virtual float GetTargetAGLCm() const = 0;
};
