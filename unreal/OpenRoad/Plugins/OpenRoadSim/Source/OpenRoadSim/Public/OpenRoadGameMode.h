#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "OpenRoadGameMode.generated.h"

/** Spawns the simulation world actor (if the level has none) and uses the
 *  OpenRoad player controller, which spawns and possesses vehicles. */
UCLASS()
class OPENROADSIM_API AOpenRoadGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	AOpenRoadGameMode();
	virtual void StartPlay() override;
	virtual void HandleStartingNewPlayer_Implementation(APlayerController* NewPlayer) override;
};
