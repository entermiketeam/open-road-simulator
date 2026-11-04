// Simulator HUD and menu, written in pure Slate (no UMG assets).
#pragma once

#include "CoreMinimal.h"
#include "Widgets/SLeafWidget.h"

class AOpenRoadPlayerController;

/** Full-screen overlay: gauges, gear, damage diagram, status and help. */
class OPENROADSIM_API SOpenRoadHUD : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SOpenRoadHUD) {}
		SLATE_ARGUMENT(AOpenRoadPlayerController*, Controller)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);

	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(1, 1); }
	virtual int32 OnPaint(const FPaintArgs& Args, const FGeometry& Geometry, const FSlateRect& CullingRect,
		FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& Style, bool bParentEnabled) const override;

private:
	TWeakObjectPtr<AOpenRoadPlayerController> Controller;
};

/** Builds the vehicle / map / camera / settings menu. */
OPENROADSIM_API TSharedRef<class SWidget> MakeOpenRoadMenu(AOpenRoadPlayerController* PC);
