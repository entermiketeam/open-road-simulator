#include "OpenRoadGameMode.h"

#include "Engine/World.h"
#include "OpenRoadPlayerController.h"
#include "OpenRoadWorldActor.h"

AOpenRoadGameMode::AOpenRoadGameMode()
{
	PlayerControllerClass = AOpenRoadPlayerController::StaticClass();
	DefaultPawnClass = nullptr; // vehicles are spawned by the controller
}

void AOpenRoadGameMode::StartPlay()
{
	if (!AOpenRoadWorldActor::Find(GetWorld()))
	{
		GetWorld()->SpawnActor<AOpenRoadWorldActor>();
	}
	Super::StartPlay();
}

void AOpenRoadGameMode::HandleStartingNewPlayer_Implementation(APlayerController* NewPlayer)
{
	// No default pawn: AOpenRoadPlayerController spawns the vehicle once the
	// simulation world is ready.
	InitializeHUDForPlayer(NewPlayer);
}
