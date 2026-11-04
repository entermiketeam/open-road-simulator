#include "OpenRoadVehiclePawn.h"

#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "OpenRoadConvert.h"
#include "OpenRoadEngineAudio.h"
#include "OpenRoadLibrary.h"
#include "OpenRoadMaterials.h"
#include "OpenRoadWorldActor.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

namespace
{
	// Matches the skin material ids in sim/vehicle/parts.go.
	enum ESkinMaterial : uint8 { Paint, Glass, Trim, Underbody, Headlight, Taillight };

	FVector SimNormalToUE(const FVector& N) { return FVector(N.X, -N.Y, N.Z); }
}

AOpenRoadVehiclePawn::AOpenRoadVehiclePawn()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PostPhysics;

	Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	RootComponent = Root;

	// The body mesh lives in world space: vertices are the simulated node
	// positions, so the component itself never moves.
	BodyMesh = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Body"));
	BodyMesh->SetupAttachment(Root);
	BodyMesh->SetUsingAbsoluteLocation(true);
	BodyMesh->SetUsingAbsoluteRotation(true);
	BodyMesh->SetUsingAbsoluteScale(true);
	BodyMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	BodyMesh->SetCastShadow(true);

	Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
	Camera->SetupAttachment(Root);
	Camera->SetUsingAbsoluteLocation(true);
	Camera->SetUsingAbsoluteRotation(true);

	EngineAudio = CreateDefaultSubobject<UOpenRoadEngineAudio>(TEXT("EngineAudio"));
	EngineAudio->SetupAttachment(Root);
}

ors_world AOpenRoadVehiclePawn::SimWorld() const
{
	return WorldActor.IsValid() ? WorldActor->GetSimWorld() : 0;
}

void AOpenRoadVehiclePawn::InitVehicle(AOpenRoadWorldActor* InWorld, ors_vehicle InHandle)
{
	WorldActor = InWorld;
	Handle = InHandle;
	AddTickPrerequisiteActor(InWorld); // render after the physics step
	RefreshInfo();
	BuildMesh();
	UpdateFromSim();
}

void AOpenRoadVehiclePawn::RefreshInfo()
{
	FOpenRoadAPI& API = OpenRoadAPI();
	char* Json = API.ors_vehicle_info_json(SimWorld(), Handle);
	if (!Json)
	{
		return;
	}
	const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(UTF8_TO_TCHAR(Json));
	API.ors_free_string(Json);
	TSharedPtr<FJsonObject> Obj;
	if (!FJsonSerializer::Deserialize(Reader, Obj) || !Obj.IsValid())
	{
		return;
	}
	Info = Obj;
	VehicleId = Obj->GetStringField(TEXT("id"));
	DisplayName = Obj->GetStringField(TEXT("name"));
	VehicleLength = Obj->GetNumberField(TEXT("length"));
	auto Arr3 = [&](const TCHAR* Field)
	{
		const TArray<TSharedPtr<FJsonValue>>& A = Obj->GetArrayField(Field);
		return FVector(A[0]->AsNumber(), A[1]->AsNumber(), A[2]->AsNumber());
	};
	const FVector C = Arr3(TEXT("color"));
	PaintColor = FLinearColor(C.X, C.Y, C.Z);
	const FVector Eye = Arr3(TEXT("cockpit_eye"));
	const FVector Hood = Arr3(TEXT("hood_camera"));
	EyeLocal = OpenRoad::ToUE(Eye.X, Eye.Y, Eye.Z);
	HoodLocal = OpenRoad::ToUE(Hood.X, Hood.Y, Hood.Z);

	const FString Engine = Obj->GetStringField(TEXT("engine"));
	EngineAudio->Cylinders = Engine.Contains(TEXT("V8")) ? 8 : Engine.Contains(TEXT("diesel")) ? 4 : 6;
}

bool AOpenRoadVehiclePawn::GetOption(const FString& Key) const
{
	if (!Info.IsValid())
	{
		return false;
	}
	if (Key == TEXT("automatic"))
	{
		return Info->GetBoolField(TEXT("automatic_now"));
	}
	if (Key == TEXT("diff_lock"))
	{
		return Info->GetBoolField(TEXT("diff_lock"));
	}
	const TSharedPtr<FJsonObject>* Assists;
	if (Info->TryGetObjectField(TEXT("assists"), Assists))
	{
		return (*Assists)->GetBoolField(Key);
	}
	return false;
}

void AOpenRoadVehiclePawn::BuildMesh()
{
	FOpenRoadAPI& API = OpenRoadAPI();
	const ors_world W = SimWorld();
	const int32 NumNodes = API.ors_vehicle_node_count(W, Handle);
	const int32 NumTris = API.ors_vehicle_tri_count(W, Handle);
	Nodes.SetNumZeroed(NumNodes * 3);
	TriIdx.SetNumZeroed(NumTris * 3);
	TriMat.SetNumZeroed(NumTris);
	TriVis.Init(1, NumTris);
	API.ors_vehicle_copy_tris(W, Handle, TriIdx.GetData(), TriMat.GetData(), NumTris);
	API.ors_vehicle_copy_nodes(W, Handle, Nodes.GetData(), NumNodes);

	for (int32 M = 0; M < NumMaterials; M++)
	{
		SectionTris[M].Reset();
	}
	for (int32 T = 0; T < NumTris; T++)
	{
		SectionTris[FMath::Min<int32>(TriMat[T], NumMaterials - 1)].Add(T);
	}

	const FLinearColor Colors[NumMaterials] = {
		PaintColor,
		FLinearColor(0.02f, 0.03f, 0.04f),  // glass
		FLinearColor(0.025f, 0.025f, 0.025f), // trim / bumpers
		FLinearColor(0.015f, 0.015f, 0.015f), // underbody
		FLinearColor(1.f, 0.95f, 0.8f),     // headlights
		FLinearColor(0.7f, 0.02f, 0.02f),   // taillights
	};
	BodyMesh->ClearAllMeshSections();
	for (int32 M = 0; M < NumMaterials; M++)
	{
		const int32 N = SectionTris[M].Num() * 3;
		TArray<FVector> Verts, Normals;
		TArray<int32> Indices;
		Verts.SetNumZeroed(N);
		Normals.SetNumZeroed(N);
		Indices.SetNumUninitialized(N);
		for (int32 I = 0; I < N; I++)
		{
			Indices[I] = I; // flat shading: unique vertices per triangle
		}
		BodyMesh->CreateMeshSection(M, Verts, Indices, Normals, TArray<FVector2D>(), TArray<FColor>(), TArray<FProcMeshTangent>(), false);
		BodyMesh->SetMaterial(M, OpenRoadMaterials::MakeColor(this, Colors[M]));
	}

	// Wheels: engine cylinder (tire) plus a bar so rotation is visible.
	for (UStaticMeshComponent* C : WheelMeshes) { if (C) C->DestroyComponent(); }
	for (UStaticMeshComponent* C : HubMeshes) { if (C) C->DestroyComponent(); }
	WheelMeshes.Reset();
	HubMeshes.Reset();
	const int32 NumWheels = API.ors_vehicle_wheel_count(W, Handle);
	Wheels.SetNumZeroed(NumWheels);
	UMaterialInstanceDynamic* TireMat = OpenRoadMaterials::MakeColor(this, FLinearColor(0.02f, 0.02f, 0.02f));
	UMaterialInstanceDynamic* RimMat = OpenRoadMaterials::MakeColor(this, FLinearColor(0.6f, 0.6f, 0.62f));
	for (int32 I = 0; I < NumWheels; I++)
	{
		auto Make = [&](UStaticMesh* Mesh, UMaterialInstanceDynamic* Mat)
		{
			UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(this);
			C->SetStaticMesh(Mesh);
			C->SetMaterial(0, Mat);
			C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
			C->SetUsingAbsoluteLocation(true);
			C->SetUsingAbsoluteRotation(true);
			C->SetUsingAbsoluteScale(true);
			C->SetupAttachment(Root);
			C->RegisterComponent();
			return C;
		};
		WheelMeshes.Add(Make(OpenRoadMaterials::Cylinder(), TireMat));
		HubMeshes.Add(Make(OpenRoadMaterials::Cube(), RimMat));
	}
	PartDamage.SetNumZeroed(32);
}

void AOpenRoadVehiclePawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (!WorldActor.IsValid() || Handle == 0)
	{
		return;
	}
	UpdateFromSim();
	UpdateCamera(DeltaSeconds);
	UpdateAudio();
}

void AOpenRoadVehiclePawn::UpdateFromSim()
{
	FOpenRoadAPI& API = OpenRoadAPI();
	const ors_world W = SimWorld();
	if (!API.ors_vehicle_get_telemetry(W, Handle, &Telemetry))
	{
		return;
	}
	API.ors_vehicle_copy_nodes(W, Handle, Nodes.GetData(), Nodes.Num() / 3);
	API.ors_vehicle_copy_tri_visibility(W, Handle, TriVis.GetData(), TriVis.Num());
	API.ors_vehicle_copy_wheels(W, Handle, Wheels.GetData(), Wheels.Num());
	const int32 NP = API.ors_vehicle_copy_damage(W, Handle, PartDamage.GetData(), PartDamage.Num());
	PartDamage.SetNum(NP, EAllowShrinking::No);

	// The actor follows the centre of mass (used by audio, cameras, AI).
	SetActorLocationAndRotation(OpenRoad::ToUE(Telemetry.pos), OpenRoad::ToUEQuat(Telemetry.rot));
	UpdateBodyMesh();
	UpdateWheelMeshes();
}

void AOpenRoadVehiclePawn::UpdateBodyMesh()
{
	const bool bFlip = OpenRoad::FlipWinding();
	auto SimNode = [&](int32 I) { return FVector(Nodes[I * 3], Nodes[I * 3 + 1], Nodes[I * 3 + 2]); };
	TArray<FVector> Verts, Normals;
	for (int32 M = 0; M < NumMaterials; M++)
	{
		const TArray<int32>& Tris = SectionTris[M];
		Verts.SetNumUninitialized(Tris.Num() * 3, EAllowShrinking::No);
		Normals.SetNumUninitialized(Tris.Num() * 3, EAllowShrinking::No);
		for (int32 K = 0; K < Tris.Num(); K++)
		{
			const int32 T = Tris[K];
			const FVector A = SimNode(TriIdx[T * 3]), B = SimNode(TriIdx[T * 3 + 1]), C = SimNode(TriIdx[T * 3 + 2]);
			FVector N = SimNormalToUE(FVector::CrossProduct(B - A, C - A).GetSafeNormal());
			FVector PA = OpenRoad::ToUE(A.X, A.Y, A.Z), PB = OpenRoad::ToUE(B.X, B.Y, B.Z), PC = OpenRoad::ToUE(C.X, C.Y, C.Z);
			if (!TriVis[T])
			{
				PB = PC = PA; // torn off: collapse to a point
			}
			Verts[K * 3] = PA;
			Verts[K * 3 + 1] = bFlip ? PB : PC;
			Verts[K * 3 + 2] = bFlip ? PC : PB;
			Normals[K * 3] = Normals[K * 3 + 1] = Normals[K * 3 + 2] = N;
		}
		BodyMesh->UpdateMeshSection(M, Verts, Normals, TArray<FVector2D>(), TArray<FColor>(), TArray<FProcMeshTangent>());
	}
}

void AOpenRoadVehiclePawn::UpdateWheelMeshes()
{
	// The engine cylinder's axis is Z; the simulation's wheel axle is local Y.
	const FQuat AxleFromZ(FVector::XAxisVector, -HALF_PI);
	for (int32 I = 0; I < Wheels.Num() && I < WheelMeshes.Num(); I++)
	{
		const ors_wheel& Wh = Wheels[I];
		const FQuat Q = OpenRoad::ToUEQuat(Wh.rot) * AxleFromZ;
		const FVector Pos = OpenRoad::ToUE(Wh.pos);
		const float D = Wh.radius * 2.f;
		const float RadiusScale = Wh.flat ? 0.88f : 1.f;
		WheelMeshes[I]->SetWorldTransform(FTransform(Q, Pos, FVector(D * RadiusScale, D * RadiusScale, Wh.width)));
		HubMeshes[I]->SetWorldTransform(FTransform(Q, Pos, FVector(D * 0.8f, 0.1f, Wh.width * 1.04f)));
	}
}

void AOpenRoadVehiclePawn::UpdateCamera(float DeltaSeconds)
{
	const FVector COM = OpenRoad::ToUE(Telemetry.pos);
	const FQuat BodyQ = OpenRoad::ToUEQuat(Telemetry.rot);

	LookIdle += DeltaSeconds;
	if (LookIdle > 2.f && CameraMode == EOpenRoadCamera::Chase)
	{
		LookOffset = FMath::RInterpTo(LookOffset, FRotator::ZeroRotator, DeltaSeconds, 2.f);
	}

	FVector CamPos;
	FRotator CamRot;
	float FOV = 75.f;
	switch (CameraMode)
	{
	case EOpenRoadCamera::Chase:
	{
		const float Heading = BodyQ.Rotator().Yaw;
		if (!bChaseInit)
		{
			ChaseYaw = Heading;
			bChaseInit = true;
		}
		ChaseYaw += FRotator::NormalizeAxis(Heading - ChaseYaw) * FMath::Min(1.f, 3.5f * DeltaSeconds);
		const float Dist = (3.5f + VehicleLength * 0.6f) * 100.f;
		const FRotator Orbit(FMath::Clamp(-10.f + LookOffset.Pitch, -80.f, 30.f), ChaseYaw + LookOffset.Yaw, 0.f);
		const FVector Target = COM + FVector(0, 0, 70);
		CamPos = Target - Orbit.Vector() * Dist + FVector(0, 0, 60);
		// Keep the camera above the ground.
		float X, Y, Z;
		OpenRoad::ToSim(CamPos, X, Y, Z);
		const float Ground = OpenRoadAPI().ors_world_ground_height(SimWorld(), X, Y) * 100.f + 40.f;
		CamPos.Z = FMath::Max(CamPos.Z, Ground);
		CamRot = (Target - CamPos).Rotation();
		FOV = 70.f;
		break;
	}
	case EOpenRoadCamera::Cockpit:
		CamPos = COM + BodyQ.RotateVector(EyeLocal);
		CamRot = (BodyQ * LookOffset.Quaternion()).Rotator();
		FOV = 80.f;
		break;
	case EOpenRoadCamera::Hood:
		CamPos = COM + BodyQ.RotateVector(HoodLocal);
		CamRot = (BodyQ * LookOffset.Quaternion()).Rotator();
		break;
	case EOpenRoadCamera::Free:
		CamPos = FreeCamPos;
		CamRot = FreeCamRot;
		FOV = 80.f;
		break;
	}
	Camera->SetWorldLocationAndRotation(CamPos, CamRot);
	Camera->SetFieldOfView(FOV);
}

void AOpenRoadVehiclePawn::UpdateAudio()
{
	float Squeal = 0.f, Gravel = 0.f;
	for (const ors_wheel& Wh : Wheels)
	{
		if (!Wh.contact)
		{
			continue;
		}
		const float Slip = FMath::Max(FMath::Abs(Wh.slip_ratio) - 0.12f, FMath::Abs(Wh.slip_angle) - 0.1f);
		const bool bPaved = Wh.surface <= 1; // asphalt, concrete
		const float LoadFactor = FMath::Clamp(Wh.load / 4000.f, 0.f, 1.5f);
		if (bPaved)
		{
			Squeal = FMath::Max(Squeal, FMath::Clamp(Slip * 4.f, 0.f, 1.f) * LoadFactor);
		}
		else
		{
			Gravel = FMath::Max(Gravel, FMath::Clamp(FMath::Abs(Telemetry.speed) / 20.f + Slip, 0.f, 1.f));
		}
	}
	EngineAudio->SetState(Telemetry.rpm, Telemetry.throttle, Squeal, Gravel);
}

void AOpenRoadVehiclePawn::SetDriverInput(const ors_input& In)
{
	OpenRoadAPI().ors_vehicle_set_input(SimWorld(), Handle, &In);
}

void AOpenRoadVehiclePawn::Shift(int32 Delta)
{
	OpenRoadAPI().ors_vehicle_shift(SimWorld(), Handle, Delta);
}

void AOpenRoadVehiclePawn::ResetVehicle(bool bAtSpawn)
{
	OpenRoadAPI().ors_vehicle_reset(SimWorld(), Handle, bAtSpawn ? 1 : 0);
	bChaseInit = false;
}

bool AOpenRoadVehiclePawn::SetOption(const char* Key, float Value)
{
	const bool bOk = OpenRoadAPI().ors_vehicle_set_option(SimWorld(), Handle, Key, Value) != 0;
	RefreshInfo();
	return bOk;
}

void AOpenRoadVehiclePawn::SetCameraMode(EOpenRoadCamera Mode)
{
	if (Mode == EOpenRoadCamera::Free && CameraMode != EOpenRoadCamera::Free)
	{
		FreeCamPos = Camera->GetComponentLocation();
		FreeCamRot = Camera->GetComponentRotation();
	}
	CameraMode = Mode;
	LookOffset = FRotator::ZeroRotator;
}

void AOpenRoadVehiclePawn::CycleCamera()
{
	SetCameraMode(static_cast<EOpenRoadCamera>((static_cast<uint8>(CameraMode) + 1) % 4));
}

void AOpenRoadVehiclePawn::AddLookInput(const FVector2D& Delta)
{
	if (Delta.IsNearlyZero())
	{
		return;
	}
	LookIdle = 0.f;
	if (CameraMode == EOpenRoadCamera::Free)
	{
		FreeCamRot.Yaw += Delta.X;
		FreeCamRot.Pitch = FMath::Clamp(FreeCamRot.Pitch + Delta.Y, -89.f, 89.f);
		return;
	}
	LookOffset.Yaw = FMath::Clamp(LookOffset.Yaw + Delta.X, -150.f, 150.f);
	LookOffset.Pitch = FMath::Clamp(LookOffset.Pitch + Delta.Y, -60.f, 60.f);
}

void AOpenRoadVehiclePawn::AddFreeCameraInput(const FVector& LocalMove, float DeltaSeconds)
{
	const FQuat Q = FreeCamRot.Quaternion();
	FreeCamPos += Q.RotateVector(LocalMove) * 1500.f * DeltaSeconds;
}

void AOpenRoadVehiclePawn::EndPlay(const EEndPlayReason::Type Reason)
{
	if (Handle != 0 && WorldActor.IsValid() && OpenRoadAPI().bLoaded)
	{
		OpenRoadAPI().ors_vehicle_remove(SimWorld(), Handle);
	}
	Handle = 0;
	Super::EndPlay(Reason);
}
