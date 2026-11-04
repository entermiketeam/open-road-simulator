#include "OpenRoadMaterials.h"

#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"

namespace
{
	template <typename T>
	T* LoadEngineAsset(const TCHAR* Path)
	{
		return LoadObject<T>(nullptr, Path);
	}
}

UMaterialInstanceDynamic* OpenRoadMaterials::MakeColor(UObject* Outer, const FLinearColor& Color)
{
	static TWeakObjectPtr<UMaterialInterface> Base;
	if (!Base.IsValid())
	{
		Base = LoadEngineAsset<UMaterialInterface>(TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	}
	UMaterialInstanceDynamic* MID = UMaterialInstanceDynamic::Create(Base.Get(), Outer);
	if (MID)
	{
		MID->SetVectorParameterValue(TEXT("Color"), Color);
	}
	return MID;
}

UStaticMesh* OpenRoadMaterials::Cube() { return LoadEngineAsset<UStaticMesh>(TEXT("/Engine/BasicShapes/Cube.Cube")); }
UStaticMesh* OpenRoadMaterials::Cylinder() { return LoadEngineAsset<UStaticMesh>(TEXT("/Engine/BasicShapes/Cylinder.Cylinder")); }
UStaticMesh* OpenRoadMaterials::Cone() { return LoadEngineAsset<UStaticMesh>(TEXT("/Engine/BasicShapes/Cone.Cone")); }
UStaticMesh* OpenRoadMaterials::Sphere() { return LoadEngineAsset<UStaticMesh>(TEXT("/Engine/BasicShapes/Sphere.Sphere")); }
