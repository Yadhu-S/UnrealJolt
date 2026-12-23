#pragma once

#include "Engine/AssetUserData.h"
#include "JoltWorldUserData.generated.h"

/**
 * World Settings User Data. Can be added to the "World Settings" via details panel in the Editor (same tab where GameMode is configured)
 */
UCLASS()
class UNREALJOLT_API UJoltWorldUserData : public UAssetUserData
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "Jolt")
	bool bInitializeJolt = true;
};
