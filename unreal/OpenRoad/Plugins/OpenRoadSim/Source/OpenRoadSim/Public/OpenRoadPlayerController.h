// Reads driver input (keyboard, mouse, gamepad), manages the active
// vehicle, cameras, menus and the HUD. All driving physics is in Go; this
// class only forwards controls and commands across the C bridge.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/PlayerController.h"
#include "OpenRoadVehiclePawn.h"
#include "OpenRoadPlayerController.generated.h"

class AOpenRoadWorldActor;
class SOpenRoadHUD;
class SWidget;

/** Entry from the simulation's vehicle catalog. */
struct FOpenRoadCatalogVehicle
{
	FString Id, Name, Description, Engine, Drivetrain;
	float PowerKW = 0, MassKg = 0;
};

UCLASS()
class OPENROADSIM_API AOpenRoadPlayerController : public APlayerController
{
	GENERATED_BODY()

public:
	AOpenRoadPlayerController();

	/** Vehicle spawned at start. */
	UPROPERTY(EditAnywhere, Category = "OpenRoad")
	FString StartVehicle = TEXT("sedan");

	// --- Commands (used by keys and the menu).
	void SelectVehicle(const FString& Id);
	void SpawnParkedVehicle(const FString& Id);
	void ClearParkedVehicles();
	void LoadMap(const FString& MapName);
	void TeleportTo(const FString& SpawnName);
	void ResetVehicle(bool bAtSpawn);
	void SetCameraMode(EOpenRoadCamera Mode);
	void ToggleOption(const FString& Key);
	void SetTimeScale(float Scale);
	void TogglePause();
	void ToggleMenu();
	void ToggleHelp() { bShowHelp = !bShowHelp; }

	// --- State for the HUD.
	AOpenRoadVehiclePawn* GetVehicle() const { return Vehicle.Get(); }
	AOpenRoadWorldActor* GetWorldActor() const { return WorldActor.Get(); }
	const TArray<FOpenRoadCatalogVehicle>& GetCatalog() const { return Catalog; }
	const TArray<FString>& GetMaps() const { return Maps; }
	const TArray<FString>& GetPartNames() const { return PartNames; }
	bool IsMenuOpen() const { return bMenuOpen; }
	bool ShowHelp() const { return bShowHelp; }
	const FString& GetStatusMessage() const { return StatusMessage; }
	int32 GetParkedCount() const { return Parked.Num(); }

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void PlayerTick(float DeltaTime) override;

private:
	void LoadCatalog();
	AOpenRoadVehiclePawn* SpawnVehicle(const FString& Id, const FVector& SimPos, float SimYaw);
	void ReadDrivingInput(float DeltaTime);
	void ReadCommandKeys();
	void Status(const FString& Msg);
	void RebuildMenu();

	TWeakObjectPtr<AOpenRoadWorldActor> WorldActor;
	TWeakObjectPtr<AOpenRoadVehiclePawn> Vehicle;
	TArray<TWeakObjectPtr<AOpenRoadVehiclePawn>> Parked;
	TArray<FOpenRoadCatalogVehicle> Catalog;
	TArray<FString> Maps, PartNames;

	TSharedPtr<SOpenRoadHUD> HUDWidget;
	TSharedPtr<SWidget> MenuWidget;
	bool bMenuOpen = false;
	bool bShowHelp = true;
	FString StatusMessage;
	float StatusTime = 0.f;
	float Clutch = 0.f;
};
