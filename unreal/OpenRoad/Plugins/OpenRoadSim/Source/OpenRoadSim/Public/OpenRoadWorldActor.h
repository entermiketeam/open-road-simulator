// Owns a simulation world: steps the Go physics every frame and builds the
// visual terrain, props and lighting from the simulation's own data, so
// what you see is exactly what the physics collides with.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "openroad_types.h"
#include "OpenRoadWorldActor.generated.h"

class UProceduralMeshComponent;
class UInstancedStaticMeshComponent;

USTRUCT(BlueprintType)
struct FOpenRoadSpawnPoint
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "OpenRoad")
	FString Name;

	/** Simulation-space position (metres) and yaw (radians). */
	FVector SimPos = FVector::ZeroVector;
	float SimYaw = 0.f;
};

UCLASS()
class OPENROADSIM_API AOpenRoadWorldActor : public AActor
{
	GENERATED_BODY()

public:
	AOpenRoadWorldActor();

	/** Map to load: "proving_ground" (compact test map) or "valley" (open world). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "OpenRoad")
	FString MapName = TEXT("proving_ground");

	/** Spawn sun, sky, atmosphere and fog if the level has no directional light. */
	UPROPERTY(EditAnywhere, Category = "OpenRoad")
	bool bSpawnLighting = true;

	/** Terrain chunk size in cells (one procedural mesh component per chunk). */
	UPROPERTY(EditAnywhere, Category = "OpenRoad", meta = (ClampMin = 16, ClampMax = 256))
	int32 ChunkCells = 64;

	static AOpenRoadWorldActor* Find(const UWorld* World);

	bool IsReady() const { return SimWorld != 0; }
	ors_world GetSimWorld() const { return SimWorld; }
	const TArray<FOpenRoadSpawnPoint>& GetSpawnPoints() const { return Spawns; }
	const FString& GetLoadedMap() const { return LoadedMap; }

	/** Destroys the current simulation world and builds a new one. Vehicle
	 *  pawns of the old world must be destroyed by the caller first. */
	bool LoadMap(const FString& Name);

	void SetTimeScale(float Scale);
	void SetPaused(bool bPause);
	bool IsSimPaused() const { return bPaused; }
	float GetTimeScale() const { return TimeScale; }

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void Tick(float DeltaSeconds) override;

private:
	void DestroySimWorld();
	void ClearVisuals();
	void BuildTerrain();
	void BuildProps();
	void SpawnLighting();

	UInstancedStaticMeshComponent* GetPropComponent(const FString& Key, class UStaticMesh* Mesh, const FLinearColor& Color);

	ors_world SimWorld = 0;
	FString LoadedMap;
	float TimeScale = 1.f;
	bool bPaused = false;
	TArray<FOpenRoadSpawnPoint> Spawns;

	UPROPERTY()
	TArray<TObjectPtr<UProceduralMeshComponent>> TerrainChunks;

	UPROPERTY()
	TMap<FString, TObjectPtr<UInstancedStaticMeshComponent>> PropComponents;
};
