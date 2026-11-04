// A vehicle driven by the Go simulation. Every frame it copies the
// soft-body node positions and rebuilds the body mesh from them, so all
// visible deformation is the real simulated deformation.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "openroad_types.h"
#include "OpenRoadVehiclePawn.generated.h"

class AOpenRoadWorldActor;
class UCameraComponent;
class UOpenRoadEngineAudio;
class UProceduralMeshComponent;
class UStaticMeshComponent;

UENUM(BlueprintType)
enum class EOpenRoadCamera : uint8
{
	Chase,
	Cockpit,
	Hood,
	Free,
};

UCLASS()
class OPENROADSIM_API AOpenRoadVehiclePawn : public APawn
{
	GENERATED_BODY()

public:
	AOpenRoadVehiclePawn();

	/** Binds this pawn to a simulated vehicle (call right after spawning). */
	void InitVehicle(AOpenRoadWorldActor* InWorld, ors_vehicle InHandle);

	ors_vehicle GetHandle() const { return Handle; }
	const FString& GetVehicleId() const { return VehicleId; }
	const FString& GetDisplayName() const { return DisplayName; }

	// --- Driving.
	void SetDriverInput(const ors_input& In);
	void Shift(int32 Delta);
	void ResetVehicle(bool bAtSpawn);
	bool SetOption(const char* Key, float Value);
	bool GetOption(const FString& Key) const;

	// --- Data for HUD.
	const ors_telemetry& GetTelemetry() const { return Telemetry; }
	const TArray<ors_wheel>& GetWheels() const { return Wheels; }
	const TArray<float>& GetPartDamage() const { return PartDamage; }

	// --- Cameras.
	void SetCameraMode(EOpenRoadCamera Mode);
	void CycleCamera();
	EOpenRoadCamera GetCameraMode() const { return CameraMode; }
	void AddLookInput(const FVector2D& Delta);
	void AddFreeCameraInput(const FVector& LocalMove, float DeltaSeconds);

protected:
	virtual void Tick(float DeltaSeconds) override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
	void BuildMesh();
	void UpdateFromSim();
	void UpdateBodyMesh();
	void UpdateWheelMeshes();
	void UpdateCamera(float DeltaSeconds);
	void UpdateAudio();
	void RefreshInfo();
	ors_world SimWorld() const;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> Root;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UProceduralMeshComponent> BodyMesh;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UCameraComponent> Camera;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UOpenRoadEngineAudio> EngineAudio;

	UPROPERTY()
	TArray<TObjectPtr<UStaticMeshComponent>> WheelMeshes;

	UPROPERTY()
	TArray<TObjectPtr<UStaticMeshComponent>> HubMeshes;

	TWeakObjectPtr<AOpenRoadWorldActor> WorldActor;
	ors_vehicle Handle = 0;
	FString VehicleId, DisplayName;
	FLinearColor PaintColor = FLinearColor::Gray;
	TSharedPtr<class FJsonObject> Info;

	// Topology (fixed per vehicle) and per-frame data.
	static constexpr int32 NumMaterials = 6;
	TArray<int32> TriIdx;
	TArray<uint8> TriMat, TriVis;
	TArray<float> Nodes;
	TArray<int32> SectionTris[NumMaterials];
	ors_telemetry Telemetry = {};
	TArray<ors_wheel> Wheels;
	TArray<float> PartDamage;

	// Cameras (UE units, relative to the centre of mass).
	EOpenRoadCamera CameraMode = EOpenRoadCamera::Chase;
	FVector EyeLocal = FVector(0, -37, 60);
	FVector HoodLocal = FVector(150, 0, 50);
	float VehicleLength = 4.5f;
	FRotator LookOffset = FRotator::ZeroRotator;
	float LookIdle = 0.f;
	float ChaseYaw = 0.f;
	bool bChaseInit = false;
	FVector FreeCamPos = FVector::ZeroVector;
	FRotator FreeCamRot = FRotator::ZeroRotator;
};
