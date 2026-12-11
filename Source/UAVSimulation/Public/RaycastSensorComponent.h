// RaycastSensorComponent.h
#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "RaycastSensorComponent.generated.h"

/** A ring of rays evenly distributed around the sensor's forward axis. */
USTRUCT(BlueprintType)
struct FRaycastRing
{
	GENERATED_BODY()

	// Angle between each ray and the forward axis, in degrees (0 = straight ahead).
	UPROPERTY(EditAnywhere, Category = "Sensor")
	float ConeAngleDeg = 0.f;

	// Number of rays in the ring.
	UPROPERTY(EditAnywhere, Category = "Sensor", meta = (ClampMin = 1))
	int32 RayCount = 1;

	// Roll offset of the first ray around the forward axis, in degrees.
	// 0 = right (+Y), -90 = down (-Z).
	UPROPERTY(EditAnywhere, Category = "Sensor")
	float RollOffsetDeg = 0.f;

	// Maximum detection range, in meters.
	UPROPERTY(EditAnywhere, Category = "Sensor", meta = (ClampMin = 1))
	float MaxRangeM = 250.f;
};

UCLASS(ClassGroup = (UAV), meta = (BlueprintSpawnableComponent))
class UAVSIMULATION_API URaycastSensorComponent : public USceneComponent
{
	GENERATED_BODY()

public:
	URaycastSensorComponent();

	// Performs all traces and refreshes the normalized readings.
	// Call this right before observations are gathered.
	void UpdateSensor();

	// Normalized proximity per ray: 0 = nothing in range, 1 = contact.
	const TArray<float>& GetReadings() const { return Readings; }
	int32 GetRayCount() const { return LocalDirections.Num(); }

	// Height above whatever is below (terrain or building), along world down.
	float GetAGLMeters() const { return AGLMeters; }
	// Log-scaled AGL in [0, 1].
	float GetNormalizedAGL() const { return NormalizedAGL; }

protected:
	virtual void OnRegister() override;

	UPROPERTY(EditAnywhere, Category = "Sensor")
	TArray<FRaycastRing> Rings;

	UPROPERTY(EditAnywhere, Category = "Sensor", meta = (ClampMin = 1))
	float AGLMaxRangeM = 3000.f;

	UPROPERTY(EditAnywhere, Category = "Sensor")
	TEnumAsByte<ECollisionChannel> TraceChannel = ECC_Visibility;

	UPROPERTY(EditAnywhere, Category = "Sensor|Debug")
	bool bDrawDebug = false;

private:
	// Rebuilds the cached ray directions from the ring configuration.
	void BuildDirections();

	TArray<FVector> LocalDirections; // unit vectors in component space
	TArray<float> MaxRangesCm;
	TArray<float> Readings;

	float AGLMeters = 0.f;
	float NormalizedAGL = 0.f;
	int32 DebugCallCounter = 0;
};