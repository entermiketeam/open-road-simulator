#pragma once

#include "CoreMinimal.h"

class UMaterialInstanceDynamic;
class UStaticMesh;

/** Asset-free materials and meshes: everything is built from engine
 *  content (/Engine/BasicShapes) so the project needs no binary assets. */
namespace OpenRoadMaterials
{
	/** Opaque lit material tinted with Color (BasicShapeMaterial "Color" param). */
	OPENROADSIM_API UMaterialInstanceDynamic* MakeColor(UObject* Outer, const FLinearColor& Color);
	OPENROADSIM_API UStaticMesh* Cube();
	OPENROADSIM_API UStaticMesh* Cylinder();
	OPENROADSIM_API UStaticMesh* Cone();
	OPENROADSIM_API UStaticMesh* Sphere();
}
