#pragma once

#include "CoreMinimal.h"
#include "WingGeometry.generated.h"

USTRUCT(BlueprintType)
struct FWingGeometry
{
	GENERATED_BODY()

	/** Reference area for ALL aerodynamic coefficients. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wing", meta = (ClampMin = "0.1"))
	float AreaM2 = 2.1f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wing", meta = (ClampMin = "0.1"))
	float SpanM = 4.2f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wing", meta = (ClampMin = "0.1", ClampMax = "1.0"))
	float OswaldEfficiency = 0.8f;

	float GetAspectRatio() const { return (SpanM * SpanM) / AreaM2; }

	float GetMeanChordM() const { return AreaM2 / SpanM; }
};