#include "OpenRoadWorldActor.h"

#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/DirectionalLight.h"
#include "Engine/ExponentialHeightFog.h"
#include "Engine/SkyLight.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "OpenRoadConvert.h"
#include "OpenRoadLibrary.h"
#include "OpenRoadMaterials.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

DEFINE_LOG_CATEGORY_STATIC(LogOpenRoadWorld, Log, All);

AOpenRoadWorldActor::AOpenRoadWorldActor()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics; // step physics before vehicles render
	RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
}

AOpenRoadWorldActor* AOpenRoadWorldActor::Find(const UWorld* World)
{
	if (!World)
	{
		return nullptr;
	}
	for (TActorIterator<AOpenRoadWorldActor> It(World); It; ++It)
	{
		return *It;
	}
	return nullptr;
}

void AOpenRoadWorldActor::BeginPlay()
{
	Super::BeginPlay();
	if (bSpawnLighting)
	{
		SpawnLighting();
	}
	LoadMap(MapName);
}

void AOpenRoadWorldActor::EndPlay(const EEndPlayReason::Type Reason)
{
	DestroySimWorld();
	Super::EndPlay(Reason);
}

void AOpenRoadWorldActor::DestroySimWorld()
{
	if (SimWorld != 0 && OpenRoadAPI().bLoaded)
	{
		OpenRoadAPI().ors_world_destroy(SimWorld);
	}
	SimWorld = 0;
}

bool AOpenRoadWorldActor::LoadMap(const FString& Name)
{
	FOpenRoadAPI& API = OpenRoadAPI();
	if (!API.bLoaded)
	{
		UE_LOG(LogOpenRoadWorld, Error, TEXT("Simulation library not loaded: %s"), *API.LoadError);
		return false;
	}
	DestroySimWorld();
	ClearVisuals();
	SimWorld = API.ors_world_create(TCHAR_TO_UTF8(*Name));
	if (SimWorld == 0)
	{
		UE_LOG(LogOpenRoadWorld, Error, TEXT("Could not create world '%s': %s"), *Name, *API.LastError());
		return false;
	}
	LoadedMap = Name;
	API.ors_world_set_option(SimWorld, "time_scale", TimeScale);
	API.ors_world_set_option(SimWorld, "paused", bPaused ? 1.f : 0.f);
	BuildTerrain();
	BuildProps();
	UE_LOG(LogOpenRoadWorld, Log, TEXT("Loaded map %s (%d spawn points)"), *Name, Spawns.Num());
	return true;
}

void AOpenRoadWorldActor::SetTimeScale(float Scale)
{
	TimeScale = FMath::Clamp(Scale, 0.05f, 2.f);
	if (SimWorld)
	{
		OpenRoadAPI().ors_world_set_option(SimWorld, "time_scale", TimeScale);
	}
}

void AOpenRoadWorldActor::SetPaused(bool bPause)
{
	bPaused = bPause;
	if (SimWorld)
	{
		OpenRoadAPI().ors_world_set_option(SimWorld, "paused", bPaused ? 1.f : 0.f);
	}
}

void AOpenRoadWorldActor::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (SimWorld)
	{
		// Clamp hitches; the simulation also caps substeps per call.
		OpenRoadAPI().ors_world_step(SimWorld, FMath::Min(DeltaSeconds, 0.1f));
	}
}

void AOpenRoadWorldActor::ClearVisuals()
{
	for (UProceduralMeshComponent* C : TerrainChunks)
	{
		if (C)
		{
			C->DestroyComponent();
		}
	}
	TerrainChunks.Reset();
	for (auto& Pair : PropComponents)
	{
		if (Pair.Value)
		{
			Pair.Value->DestroyComponent();
		}
	}
	PropComponents.Reset();
	Spawns.Reset();
}

void AOpenRoadWorldActor::BuildTerrain()
{
	FOpenRoadAPI& API = OpenRoadAPI();
	ors_terrain_info Info;
	if (!API.ors_world_terrain_info(SimWorld, &Info))
	{
		return;
	}
	const int32 NX = Info.nx, NY = Info.ny;
	TArray<float> Heights;
	Heights.SetNumUninitialized(NX * NY);
	TArray<uint8> Surf;
	Surf.SetNumUninitialized((NX - 1) * (NY - 1));
	API.ors_world_copy_heights(SimWorld, Heights.GetData(), Heights.Num());
	API.ors_world_copy_surfaces(SimWorld, Surf.GetData(), Surf.Num());

	// Surface colours from the catalog.
	TArray<FLinearColor> SurfaceColors;
	{
		TSharedPtr<FJsonObject> Catalog;
		const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(UTF8_TO_TCHAR(API.ors_catalog_json()));
		if (FJsonSerializer::Deserialize(Reader, Catalog) && Catalog.IsValid())
		{
			for (const TSharedPtr<FJsonValue>& V : Catalog->GetArrayField(TEXT("surfaces")))
			{
				const TArray<TSharedPtr<FJsonValue>>& C = V->AsObject()->GetArrayField(TEXT("color"));
				SurfaceColors.Add(FLinearColor(C[0]->AsNumber(), C[1]->AsNumber(), C[2]->AsNumber()));
			}
		}
	}
	TArray<UMaterialInstanceDynamic*> SurfaceMats;
	for (const FLinearColor& C : SurfaceColors)
	{
		SurfaceMats.Add(OpenRoadMaterials::MakeColor(this, C));
	}

	auto H = [&](int32 I, int32 J) { return Heights[FMath::Clamp(J, 0, NY - 1) * NX + FMath::Clamp(I, 0, NX - 1)]; };
	auto VertexPos = [&](int32 I, int32 J)
	{
		return OpenRoad::ToUE(Info.origin_x + I * Info.cell, Info.origin_y + J * Info.cell, H(I, J));
	};
	auto VertexNormal = [&](int32 I, int32 J)
	{
		// Central differences in simulation space, then mirrored to UE.
		const float DX = (H(I + 1, J) - H(I - 1, J)) / (2 * Info.cell);
		const float DY = (H(I, J + 1) - H(I, J - 1)) / (2 * Info.cell);
		return FVector(-DX, DY, 1.f).GetSafeNormal();
	};
	const bool bFlip = OpenRoad::FlipWinding();
	const int32 NumSurfaces = FMath::Max(SurfaceColors.Num(), 1);
	const int32 Cells = FMath::Max(ChunkCells, 16);

	for (int32 CJ = 0; CJ < NY - 1; CJ += Cells)
	{
		for (int32 CI = 0; CI < NX - 1; CI += Cells)
		{
			UProceduralMeshComponent* Chunk = NewObject<UProceduralMeshComponent>(this);
			Chunk->SetupAttachment(RootComponent);
			Chunk->SetCollisionEnabled(ECollisionEnabled::NoCollision); // physics lives in Go
			Chunk->bUseAsyncCooking = true;
			Chunk->RegisterComponent();
			TerrainChunks.Add(Chunk);

			const int32 I1 = FMath::Min(CI + Cells, NX - 1);
			const int32 J1 = FMath::Min(CJ + Cells, NY - 1);
			for (int32 S = 0; S < NumSurfaces; S++)
			{
				TArray<FVector> Verts, Normals;
				TArray<FVector2D> UVs;
				TArray<int32> Tris;
				TMap<int32, int32> Remap;
				auto Vert = [&](int32 I, int32 J)
				{
					const int32 Key = J * NX + I;
					if (const int32* Found = Remap.Find(Key))
					{
						return *Found;
					}
					const int32 Idx = Verts.Add(VertexPos(I, J));
					Normals.Add(VertexNormal(I, J));
					UVs.Add(FVector2D(I * Info.cell / 4.0, J * Info.cell / 4.0));
					Remap.Add(Key, Idx);
					return Idx;
				};
				auto Tri = [&](int32 A, int32 B, int32 C)
				{
					// Simulation order is counter-clockwise from above; the Y
					// mirror reverses it (see OpenRoadConvert.h).
					if (bFlip)
					{
						Tris.Append({A, B, C});
					}
					else
					{
						Tris.Append({A, C, B});
					}
				};
				for (int32 J = CJ; J < J1; J++)
				{
					for (int32 I = CI; I < I1; I++)
					{
						if (Surf[J * (NX - 1) + I] != S)
						{
							continue;
						}
						const int32 V00 = Vert(I, J), V10 = Vert(I + 1, J), V01 = Vert(I, J + 1), V11 = Vert(I + 1, J + 1);
						Tri(V00, V10, V11); // same diagonal split as the physics heightfield
						Tri(V00, V11, V01);
					}
				}
				if (Tris.Num() == 0)
				{
					continue;
				}
				const int32 Section = Chunk->GetNumSections();
				Chunk->CreateMeshSection(Section, Verts, Tris, Normals, UVs, TArray<FColor>(), TArray<FProcMeshTangent>(), false);
				if (SurfaceMats.IsValidIndex(S))
				{
					Chunk->SetMaterial(Section, SurfaceMats[S]);
				}
			}
		}
	}
}

UInstancedStaticMeshComponent* AOpenRoadWorldActor::GetPropComponent(const FString& Key, UStaticMesh* Mesh, const FLinearColor& Color)
{
	if (TObjectPtr<UInstancedStaticMeshComponent>* Found = PropComponents.Find(Key))
	{
		return *Found;
	}
	UInstancedStaticMeshComponent* ISM = NewObject<UInstancedStaticMeshComponent>(this);
	ISM->SetStaticMesh(Mesh);
	ISM->SetMaterial(0, OpenRoadMaterials::MakeColor(this, Color));
	ISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	ISM->SetupAttachment(RootComponent);
	ISM->RegisterComponent();
	PropComponents.Add(Key, ISM);
	return ISM;
}

void AOpenRoadWorldActor::BuildProps()
{
	TSharedPtr<FJsonObject> Root;
	const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(UTF8_TO_TCHAR(OpenRoadAPI().ors_world_props_json(SimWorld)));
	if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
	{
		UE_LOG(LogOpenRoadWorld, Error, TEXT("Could not parse props JSON"));
		return;
	}
	auto Vec3 = [](const TSharedPtr<FJsonObject>& O, const TCHAR* Field, float Out[3])
	{
		const TArray<TSharedPtr<FJsonValue>>& A = O->GetArrayField(Field);
		for (int32 K = 0; K < 3; K++)
		{
			Out[K] = A[K]->AsNumber();
		}
	};
	static const TMap<FString, FLinearColor> KindColors = {
		{TEXT("wall"), FLinearColor(0.45f, 0.45f, 0.43f)},
		{TEXT("building"), FLinearColor(0.55f, 0.5f, 0.42f)},
		{TEXT("ramp"), FLinearColor(0.5f, 0.5f, 0.5f)},
		{TEXT("container"), FLinearColor(0.6f, 0.15f, 0.08f)},
		{TEXT("curb"), FLinearColor(0.7f, 0.7f, 0.68f)},
		{TEXT("bump"), FLinearColor(0.75f, 0.6f, 0.05f)},
		{TEXT("platform"), FLinearColor(0.42f, 0.42f, 0.4f)},
		{TEXT("barrier"), FLinearColor(0.8f, 0.8f, 0.78f)},
		{TEXT("rock"), FLinearColor(0.3f, 0.29f, 0.27f)},
	};

	for (const TSharedPtr<FJsonValue>& V : Root->GetArrayField(TEXT("boxes")))
	{
		const TSharedPtr<FJsonObject> B = V->AsObject();
		float C[3], Half[3], Q[4];
		Vec3(B, TEXT("c"), C);
		Vec3(B, TEXT("h"), Half);
		const TArray<TSharedPtr<FJsonValue>>& QA = B->GetArrayField(TEXT("q"));
		for (int32 K = 0; K < 4; K++)
		{
			Q[K] = QA[K]->AsNumber();
		}
		const FString Kind = B->GetStringField(TEXT("kind"));
		const FLinearColor* Color = KindColors.Find(Kind);
		UInstancedStaticMeshComponent* ISM = GetPropComponent(Kind, OpenRoadMaterials::Cube(), Color ? *Color : FLinearColor::Gray);
		// The engine cube is 100 cm, so scale = full extent in metres.
		ISM->AddInstance(FTransform(OpenRoad::ToUEQuat(Q), OpenRoad::ToUE(C), FVector(Half[0] * 2, Half[1] * 2, Half[2] * 2)));
	}

	for (const TSharedPtr<FJsonValue>& V : Root->GetArrayField(TEXT("cylinders")))
	{
		const TSharedPtr<FJsonObject> Cyl = V->AsObject();
		float Base[3];
		Vec3(Cyl, TEXT("base"), Base);
		const float R = Cyl->GetNumberField(TEXT("r"));
		const float Height = Cyl->GetNumberField(TEXT("h"));
		const FString Kind = Cyl->GetStringField(TEXT("kind"));
		const FVector BaseUE = OpenRoad::ToUE(Base);
		if (Kind == TEXT("tree"))
		{
			UInstancedStaticMeshComponent* Trunk = GetPropComponent(TEXT("trunk"), OpenRoadMaterials::Cylinder(), FLinearColor(0.18f, 0.11f, 0.06f));
			Trunk->AddInstance(FTransform(FQuat::Identity, BaseUE + FVector(0, 0, Height * 50), FVector(R * 2, R * 2, Height)));
			// Canopy: purely visual (only the trunk collides in the simulation).
			const float Canopy = Height * 0.75f, Diameter = 2.5f + R * 6.f;
			UInstancedStaticMeshComponent* Leaves = GetPropComponent(TEXT("canopy"), OpenRoadMaterials::Cone(), FLinearColor(0.04f, 0.16f, 0.05f));
			Leaves->AddInstance(FTransform(FQuat::Identity, BaseUE + FVector(0, 0, (Height * 0.3f + Canopy * 0.5f) * 100), FVector(Diameter, Diameter, Canopy)));
		}
		else
		{
			UInstancedStaticMeshComponent* Pole = GetPropComponent(TEXT("pole"), OpenRoadMaterials::Cylinder(), FLinearColor(0.35f, 0.35f, 0.38f));
			Pole->AddInstance(FTransform(FQuat::Identity, BaseUE + FVector(0, 0, Height * 50), FVector(R * 2, R * 2, Height)));
		}
	}

	for (const TSharedPtr<FJsonValue>& V : Root->GetArrayField(TEXT("spawns")))
	{
		const TSharedPtr<FJsonObject> S = V->AsObject();
		FOpenRoadSpawnPoint SP;
		SP.Name = S->GetStringField(TEXT("name"));
		float P[3];
		Vec3(S, TEXT("pos"), P);
		SP.SimPos = FVector(P[0], P[1], P[2]);
		SP.SimYaw = S->GetNumberField(TEXT("yaw"));
		Spawns.Add(SP);
	}
}

void AOpenRoadWorldActor::SpawnLighting()
{
	UWorld* World = GetWorld();
	for (TActorIterator<ADirectionalLight> It(World); It; ++It)
	{
		return; // the level provides its own lighting
	}
	FActorSpawnParameters Params;
	Params.Owner = this;

	ADirectionalLight* Sun = World->SpawnActor<ADirectionalLight>(FVector::ZeroVector, FRotator(-40.f, 35.f, 0.f), Params);
	if (Sun)
	{
		Sun->SetMobility(EComponentMobility::Movable);
		if (UDirectionalLightComponent* L = Cast<UDirectionalLightComponent>(Sun->GetLightComponent()))
		{
			L->SetIntensity(8.f);
			L->SetAtmosphereSunLight(true);
			L->SetDynamicShadowDistanceMovableLight(30000.f);
		}
	}
	if (ASkyAtmosphere* Sky = World->SpawnActor<ASkyAtmosphere>(FVector::ZeroVector, FRotator::ZeroRotator, Params))
	{
		(void)Sky;
	}
	if (ASkyLight* SkyLight = World->SpawnActor<ASkyLight>(FVector::ZeroVector, FRotator::ZeroRotator, Params))
	{
		if (USkyLightComponent* L = SkyLight->GetLightComponent())
		{
			L->SetMobility(EComponentMobility::Movable);
			L->bRealTimeCapture = true;
			L->SetIntensity(1.f);
			L->RecaptureSky();
		}
	}
	if (AExponentialHeightFog* Fog = World->SpawnActor<AExponentialHeightFog>(FVector(0, 0, -500), FRotator::ZeroRotator, Params))
	{
		if (UExponentialHeightFogComponent* F = Fog->GetComponent())
		{
			F->SetFogDensity(0.004f);
			F->SetFogHeightFalloff(0.1f);
		}
	}
}
