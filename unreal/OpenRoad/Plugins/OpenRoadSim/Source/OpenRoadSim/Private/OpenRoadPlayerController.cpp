#include "OpenRoadPlayerController.h"

#include "Dom/JsonObject.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "Framework/Application/SlateApplication.h"
#include "InputCoreTypes.h"
#include "OpenRoadConvert.h"
#include "OpenRoadLibrary.h"
#include "OpenRoadWorldActor.h"
#include "SOpenRoadHUD.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

namespace
{
	float SimYawFromQuat(const float Q[4])
	{
		const float W = Q[0], X = Q[1], Y = Q[2], Z = Q[3];
		return FMath::Atan2(2.f * (W * Z + X * Y), 1.f - 2.f * (Y * Y + Z * Z));
	}
}

AOpenRoadPlayerController::AOpenRoadPlayerController()
{
	bShowMouseCursor = false;
}

void AOpenRoadPlayerController::BeginPlay()
{
	Super::BeginPlay();
	LoadCatalog();
	if (IsLocalController() && GEngine && GEngine->GameViewport)
	{
		HUDWidget = SNew(SOpenRoadHUD).Controller(this);
		GEngine->GameViewport->AddViewportWidgetContent(HUDWidget.ToSharedRef(), 10);
	}
	SetInputMode(FInputModeGameOnly());
	if (!OpenRoadAPI().bLoaded)
	{
		Status(OpenRoadAPI().LoadError);
	}
}

void AOpenRoadPlayerController::EndPlay(const EEndPlayReason::Type Reason)
{
	if (GEngine && GEngine->GameViewport)
	{
		if (HUDWidget.IsValid())
		{
			GEngine->GameViewport->RemoveViewportWidgetContent(HUDWidget.ToSharedRef());
		}
		if (MenuWidget.IsValid())
		{
			GEngine->GameViewport->RemoveViewportWidgetContent(MenuWidget.ToSharedRef());
		}
	}
	HUDWidget.Reset();
	MenuWidget.Reset();
	Super::EndPlay(Reason);
}

void AOpenRoadPlayerController::LoadCatalog()
{
	FOpenRoadAPI& API = OpenRoadAPI();
	if (!API.bLoaded)
	{
		return;
	}
	TSharedPtr<FJsonObject> Root;
	const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(UTF8_TO_TCHAR(API.ors_catalog_json()));
	if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
	{
		return;
	}
	for (const TSharedPtr<FJsonValue>& V : Root->GetArrayField(TEXT("vehicles")))
	{
		const TSharedPtr<FJsonObject> O = V->AsObject();
		FOpenRoadCatalogVehicle C;
		C.Id = O->GetStringField(TEXT("id"));
		C.Name = O->GetStringField(TEXT("name"));
		C.Description = O->GetStringField(TEXT("description"));
		C.Engine = O->GetStringField(TEXT("engine"));
		C.Drivetrain = O->GetStringField(TEXT("drivetrain"));
		C.PowerKW = O->GetNumberField(TEXT("power_kw"));
		C.MassKg = O->GetNumberField(TEXT("mass_kg"));
		Catalog.Add(C);
	}
	for (const TSharedPtr<FJsonValue>& V : Root->GetArrayField(TEXT("maps")))
	{
		Maps.Add(V->AsString());
	}
	for (const TSharedPtr<FJsonValue>& V : Root->GetArrayField(TEXT("parts")))
	{
		PartNames.Add(V->AsString());
	}
}

AOpenRoadVehiclePawn* AOpenRoadPlayerController::SpawnVehicle(const FString& Id, const FVector& SimPos, float SimYaw)
{
	AOpenRoadWorldActor* WA = WorldActor.Get();
	if (!WA || !WA->IsReady())
	{
		return nullptr;
	}
	FOpenRoadAPI& API = OpenRoadAPI();
	const ors_vehicle H = API.ors_vehicle_spawn_at(WA->GetSimWorld(), TCHAR_TO_UTF8(*Id), SimPos.X, SimPos.Y, SimPos.Z, SimYaw);
	if (H == 0)
	{
		Status(FString::Printf(TEXT("Spawn failed: %s"), *API.LastError()));
		return nullptr;
	}
	FActorSpawnParameters Params;
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	AOpenRoadVehiclePawn* Pawn = GetWorld()->SpawnActor<AOpenRoadVehiclePawn>(
		OpenRoad::ToUE(SimPos.X, SimPos.Y, SimPos.Z), FRotator(0, OpenRoad::YawToUE(SimYaw), 0), Params);
	if (!Pawn)
	{
		API.ors_vehicle_remove(WA->GetSimWorld(), H);
		return nullptr;
	}
	Pawn->InitVehicle(WA, H);
	return Pawn;
}

void AOpenRoadPlayerController::SelectVehicle(const FString& Id)
{
	AOpenRoadWorldActor* WA = WorldActor.Get();
	if (!WA || !WA->IsReady())
	{
		return;
	}
	FVector Pos;
	float Yaw;
	EOpenRoadCamera Cam = EOpenRoadCamera::Chase;
	if (AOpenRoadVehiclePawn* Old = Vehicle.Get())
	{
		const ors_telemetry& T = Old->GetTelemetry();
		Pos = FVector(T.pos[0], T.pos[1], T.pos[2]);
		Yaw = SimYawFromQuat(T.rot);
		Cam = Old->GetCameraMode();
		UnPossess();
		Old->Destroy();
	}
	else if (WA->GetSpawnPoints().Num() > 0)
	{
		Pos = WA->GetSpawnPoints()[0].SimPos;
		Yaw = WA->GetSpawnPoints()[0].SimYaw;
	}
	else
	{
		Pos = FVector::ZeroVector;
		Yaw = 0.f;
	}
	if (AOpenRoadVehiclePawn* NewPawn = SpawnVehicle(Id, Pos, Yaw))
	{
		Possess(NewPawn);
		SetViewTarget(NewPawn);
		NewPawn->SetCameraMode(Cam == EOpenRoadCamera::Free ? EOpenRoadCamera::Chase : Cam);
		Vehicle = NewPawn;
		Status(FString::Printf(TEXT("Driving %s"), *NewPawn->GetDisplayName()));
	}
}

void AOpenRoadPlayerController::SpawnParkedVehicle(const FString& Id)
{
	AOpenRoadVehiclePawn* V = Vehicle.Get();
	if (!V)
	{
		return;
	}
	// 15 m ahead of the player, side-on: a ready-made crash target.
	const ors_telemetry& T = V->GetTelemetry();
	const float Yaw = SimYawFromQuat(T.rot);
	const FVector Pos(T.pos[0] + FMath::Cos(Yaw) * 15.f, T.pos[1] + FMath::Sin(Yaw) * 15.f, T.pos[2]);
	if (AOpenRoadVehiclePawn* P = SpawnVehicle(Id, Pos, Yaw + HALF_PI))
	{
		ors_input Hold = {};
		Hold.handbrake = 1.f;
		P->SetDriverInput(Hold);
		Parked.Add(P);
		Status(FString::Printf(TEXT("Parked %s ahead (%d parked)"), *P->GetDisplayName(), Parked.Num()));
	}
}

void AOpenRoadPlayerController::ClearParkedVehicles()
{
	for (const TWeakObjectPtr<AOpenRoadVehiclePawn>& P : Parked)
	{
		if (P.IsValid())
		{
			P->Destroy();
		}
	}
	Parked.Reset();
}

void AOpenRoadPlayerController::LoadMap(const FString& MapName)
{
	AOpenRoadWorldActor* WA = WorldActor.Get();
	if (!WA)
	{
		return;
	}
	const FString Id = Vehicle.IsValid() ? Vehicle->GetVehicleId() : StartVehicle;
	ClearParkedVehicles();
	if (Vehicle.IsValid())
	{
		UnPossess();
		Vehicle->Destroy();
		Vehicle.Reset();
	}
	Status(FString::Printf(TEXT("Loading %s..."), *MapName));
	if (WA->LoadMap(MapName))
	{
		SelectVehicle(Id);
	}
}

void AOpenRoadPlayerController::TeleportTo(const FString& SpawnName)
{
	AOpenRoadWorldActor* WA = WorldActor.Get();
	if (!WA || !Vehicle.IsValid())
	{
		return;
	}
	for (const FOpenRoadSpawnPoint& S : WA->GetSpawnPoints())
	{
		if (S.Name == SpawnName)
		{
			const FString Id = Vehicle->GetVehicleId();
			const EOpenRoadCamera Cam = Vehicle->GetCameraMode();
			UnPossess();
			Vehicle->Destroy();
			if (AOpenRoadVehiclePawn* P = SpawnVehicle(Id, S.SimPos, S.SimYaw))
			{
				Possess(P);
				SetViewTarget(P);
				P->SetCameraMode(Cam);
				Vehicle = P;
			}
			Status(FString::Printf(TEXT("Teleported to %s"), *SpawnName));
			return;
		}
	}
}

void AOpenRoadPlayerController::ResetVehicle(bool bAtSpawn)
{
	if (Vehicle.IsValid())
	{
		Vehicle->ResetVehicle(bAtSpawn);
		Status(bAtSpawn ? TEXT("Vehicle repaired and returned to spawn") : TEXT("Vehicle repaired and set upright"));
	}
}

void AOpenRoadPlayerController::SetCameraMode(EOpenRoadCamera Mode)
{
	if (Vehicle.IsValid())
	{
		Vehicle->SetCameraMode(Mode);
	}
}

void AOpenRoadPlayerController::ToggleOption(const FString& Key)
{
	if (AOpenRoadVehiclePawn* V = Vehicle.Get())
	{
		const bool bNew = !V->GetOption(Key);
		V->SetOption(TCHAR_TO_UTF8(*Key), bNew ? 1.f : 0.f);
		Status(FString::Printf(TEXT("%s: %s"), *Key, bNew ? TEXT("on") : TEXT("off")));
	}
}

void AOpenRoadPlayerController::SetTimeScale(float Scale)
{
	if (WorldActor.IsValid())
	{
		WorldActor->SetTimeScale(Scale);
	}
}

void AOpenRoadPlayerController::TogglePause()
{
	if (WorldActor.IsValid())
	{
		WorldActor->SetPaused(!WorldActor->IsSimPaused());
		Status(WorldActor->IsSimPaused() ? TEXT("Physics paused") : TEXT("Physics running"));
	}
}

void AOpenRoadPlayerController::RebuildMenu()
{
	if (!GEngine || !GEngine->GameViewport)
	{
		return;
	}
	if (MenuWidget.IsValid())
	{
		GEngine->GameViewport->RemoveViewportWidgetContent(MenuWidget.ToSharedRef());
	}
	MenuWidget = MakeOpenRoadMenu(this);
	GEngine->GameViewport->AddViewportWidgetContent(MenuWidget.ToSharedRef(), 20);
}

void AOpenRoadPlayerController::ToggleMenu()
{
	bMenuOpen = !bMenuOpen;
	if (bMenuOpen)
	{
		RebuildMenu();
		FInputModeGameAndUI Mode;
		Mode.SetHideCursorDuringCapture(false);
		SetInputMode(Mode);
		bShowMouseCursor = true;
	}
	else
	{
		if (MenuWidget.IsValid() && GEngine && GEngine->GameViewport)
		{
			GEngine->GameViewport->RemoveViewportWidgetContent(MenuWidget.ToSharedRef());
		}
		MenuWidget.Reset();
		SetInputMode(FInputModeGameOnly());
		bShowMouseCursor = false;
	}
}

void AOpenRoadPlayerController::Status(const FString& Msg)
{
	StatusMessage = Msg;
	StatusTime = 4.f;
}

void AOpenRoadPlayerController::PlayerTick(float DeltaTime)
{
	Super::PlayerTick(DeltaTime);

	if (!WorldActor.IsValid())
	{
		WorldActor = AOpenRoadWorldActor::Find(GetWorld());
	}
	// Spawn the first vehicle once the simulation world exists.
	if (!Vehicle.IsValid() && WorldActor.IsValid() && WorldActor->IsReady())
	{
		SelectVehicle(StartVehicle);
	}
	if (StatusTime > 0.f && (StatusTime -= DeltaTime) <= 0.f)
	{
		StatusMessage.Reset();
	}
	ReadCommandKeys();
	ReadDrivingInput(DeltaTime);
}

void AOpenRoadPlayerController::ReadCommandKeys()
{
	if (WasInputKeyJustPressed(EKeys::Tab) || WasInputKeyJustPressed(EKeys::M) || WasInputKeyJustPressed(EKeys::Escape) ||
		WasInputKeyJustPressed(EKeys::Gamepad_Special_Right))
	{
		ToggleMenu();
	}
	if (WasInputKeyJustPressed(EKeys::F1))
	{
		ToggleHelp();
	}
	if (bMenuOpen)
	{
		return;
	}
	AOpenRoadVehiclePawn* V = Vehicle.Get();
	if (!V)
	{
		return;
	}
	const bool bFree = V->GetCameraMode() == EOpenRoadCamera::Free;
	if (WasInputKeyJustPressed(EKeys::C) || WasInputKeyJustPressed(EKeys::Gamepad_Special_Left))
	{
		V->CycleCamera();
	}
	if (!bFree)
	{
		if (WasInputKeyJustPressed(EKeys::E) || WasInputKeyJustPressed(EKeys::Gamepad_RightShoulder))
		{
			V->Shift(+1);
		}
		if (WasInputKeyJustPressed(EKeys::Q) || WasInputKeyJustPressed(EKeys::Gamepad_LeftShoulder))
		{
			V->Shift(-1);
		}
	}
	if (WasInputKeyJustPressed(EKeys::R) || WasInputKeyJustPressed(EKeys::Gamepad_FaceButton_Top))
	{
		ResetVehicle(false);
	}
	if (WasInputKeyJustPressed(EKeys::BackSpace) || WasInputKeyJustPressed(EKeys::Home))
	{
		ResetVehicle(true);
	}
	if (WasInputKeyJustPressed(EKeys::T)) ToggleOption(TEXT("automatic"));
	if (WasInputKeyJustPressed(EKeys::L)) ToggleOption(TEXT("diff_lock"));
	if (WasInputKeyJustPressed(EKeys::P)) TogglePause();
	if (WasInputKeyJustPressed(EKeys::G)) SpawnParkedVehicle(V->GetVehicleId());
	const FKey NumberKeys[] = {EKeys::One, EKeys::Two, EKeys::Three, EKeys::Four, EKeys::Five, EKeys::Six, EKeys::Seven, EKeys::Eight, EKeys::Nine};
	for (int32 I = 0; I < Catalog.Num() && I < 9; I++)
	{
		if (WasInputKeyJustPressed(NumberKeys[I]))
		{
			SelectVehicle(Catalog[I].Id);
			return;
		}
	}
}

void AOpenRoadPlayerController::ReadDrivingInput(float DeltaTime)
{
	AOpenRoadVehiclePawn* V = Vehicle.Get();
	if (!V)
	{
		return;
	}
	ors_input In = {};
	if (bMenuOpen)
	{
		In.brake = 0.f; // coast while the menu is open
		V->SetDriverInput(In);
		return;
	}
	auto Key = [this](const FKey& K) { return IsInputKeyDown(K) ? 1.f : 0.f; };

	// Mouse / right stick look.
	float MX = 0.f, MY = 0.f;
	GetInputMouseDelta(MX, MY);
	const float RX = GetInputAnalogKeyState(EKeys::Gamepad_RightX);
	const float RY = GetInputAnalogKeyState(EKeys::Gamepad_RightY);
	V->AddLookInput(FVector2D(MX * 1.5f + RX * 120.f * DeltaTime, MY * 1.5f + RY * 120.f * DeltaTime));

	if (V->GetCameraMode() == EOpenRoadCamera::Free)
	{
		// Free camera flies; the vehicle is left without input.
		const FVector Move(Key(EKeys::W) - Key(EKeys::S), Key(EKeys::D) - Key(EKeys::A), Key(EKeys::E) - Key(EKeys::Q));
		V->AddFreeCameraInput(Move * (IsInputKeyDown(EKeys::LeftShift) ? 4.f : 1.f), DeltaTime);
		V->SetDriverInput(In);
		return;
	}

	In.throttle = FMath::Max(FMath::Max(Key(EKeys::W), Key(EKeys::Up)), GetInputAnalogKeyState(EKeys::Gamepad_RightTriggerAxis));
	In.brake = FMath::Max(FMath::Max(Key(EKeys::S), Key(EKeys::Down)), GetInputAnalogKeyState(EKeys::Gamepad_LeftTriggerAxis));
	// Simulation steer: +1 = left. Gamepad stick X is +1 = right.
	const float Stick = GetInputAnalogKeyState(EKeys::Gamepad_LeftX);
	In.steer = FMath::Clamp(Key(EKeys::A) + Key(EKeys::Left) - Key(EKeys::D) - Key(EKeys::Right) - Stick, -1.f, 1.f);
	In.handbrake = FMath::Max(Key(EKeys::SpaceBar), Key(EKeys::Gamepad_FaceButton_Right));
	// Clutch pedal (manual mode): ramp so a key press behaves like a pedal.
	const float ClutchTarget = FMath::Max(Key(EKeys::LeftShift), Key(EKeys::Gamepad_FaceButton_Left));
	Clutch = FMath::FInterpConstantTo(Clutch, ClutchTarget, DeltaTime, 4.f);
	In.clutch = Clutch;
	V->SetDriverInput(In);
}
