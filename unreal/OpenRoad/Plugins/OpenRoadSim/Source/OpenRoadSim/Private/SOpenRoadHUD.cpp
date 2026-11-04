#include "SOpenRoadHUD.h"

#include "OpenRoadPlayerController.h"
#include "OpenRoadVehiclePawn.h"
#include "OpenRoadWorldActor.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SSlider.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SUniformGridPanel.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "OpenRoadHUD"

namespace
{
	const FLinearColor Panel(0.f, 0.f, 0.f, 0.45f);
	const FLinearColor TextCol(0.95f, 0.95f, 0.95f);
	const FLinearColor Accent(1.f, 0.6f, 0.1f);
	const FLinearColor Red(0.95f, 0.15f, 0.1f);

	const FSlateBrush* WhiteBrush() { return FCoreStyle::Get().GetBrush("GenericWhiteBox"); }

	FPaintGeometry Rect(const FGeometry& G, float X, float Y, float W, float H)
	{
		return G.ToPaintGeometry(FVector2f(W, H), FSlateLayoutTransform(FVector2f(X, Y)));
	}

	void Box(FSlateWindowElementList& Out, int32 Layer, const FGeometry& G, float X, float Y, float W, float H, const FLinearColor& C)
	{
		FSlateDrawElement::MakeBox(Out, Layer, Rect(G, X, Y, W, H), WhiteBrush(), ESlateDrawEffect::None, C);
	}

	void Text(FSlateWindowElementList& Out, int32 Layer, const FGeometry& G, float X, float Y, const FString& S, int32 Size,
		const FLinearColor& C = TextCol, bool bBold = false)
	{
		const FSlateFontInfo Font = FCoreStyle::GetDefaultFontStyle(bBold ? "Bold" : "Regular", Size);
		FSlateDrawElement::MakeText(Out, Layer, Rect(G, X, Y, 800, Size * 1.6f), S, Font, ESlateDrawEffect::None, C);
	}

	void Arc(FSlateWindowElementList& Out, int32 Layer, const FGeometry& G, FVector2D C, float R, float A0, float A1,
		const FLinearColor& Col, float Thick)
	{
		TArray<FVector2D> Pts;
		const int32 N = 40;
		for (int32 I = 0; I <= N; I++)
		{
			const float A = FMath::Lerp(A0, A1, I / float(N));
			Pts.Add(C + FVector2D(FMath::Cos(A), FMath::Sin(A)) * R);
		}
		FSlateDrawElement::MakeLines(Out, Layer, G.ToPaintGeometry(), Pts, ESlateDrawEffect::None, Col, true, Thick);
	}

	/** Analog dial: Value in [0, Max], ticks every Step, red zone from Red0. */
	void Dial(FSlateWindowElementList& Out, int32 Layer, const FGeometry& G, FVector2D C, float R, float Value, float Max,
		float Step, float Red0, const FString& Label, float LabelScale)
	{
		const float A0 = FMath::DegreesToRadians(135.f), A1 = FMath::DegreesToRadians(405.f);
		auto Ang = [&](float V) { return FMath::Lerp(A0, A1, FMath::Clamp(V / Max, 0.f, 1.f)); };
		Arc(Out, Layer, G, C, R, A0, A1, FLinearColor(1, 1, 1, 0.5f), 3.f);
		if (Red0 < Max)
		{
			Arc(Out, Layer + 1, G, C, R, Ang(Red0), A1, Red, 5.f);
		}
		for (float V = 0; V <= Max + 1e-3f; V += Step)
		{
			const FVector2D D(FMath::Cos(Ang(V)), FMath::Sin(Ang(V)));
			TArray<FVector2D> Tick = {C + D * (R - 12.f), C + D * R};
			FSlateDrawElement::MakeLines(Out, Layer + 1, G.ToPaintGeometry(), Tick, ESlateDrawEffect::None, TextCol, true, 2.f);
			const FVector2D LP = C + D * (R - 30.f) - FVector2D(10, 9);
			Text(Out, Layer + 1, G, LP.X, LP.Y, FString::Printf(TEXT("%d"), FMath::RoundToInt(V * LabelScale)), 10);
		}
		const FVector2D D(FMath::Cos(Ang(Value)), FMath::Sin(Ang(Value)));
		TArray<FVector2D> Needle = {C - D * 10.f, C + D * (R - 6.f)};
		FSlateDrawElement::MakeLines(Out, Layer + 2, G.ToPaintGeometry(), Needle, ESlateDrawEffect::None, Accent, true, 4.f);
		Text(Out, Layer + 2, G, C.X - 22, C.Y + R * 0.45f, Label, 11, FLinearColor(1, 1, 1, 0.7f));
	}

	FLinearColor DamageColor(float D)
	{
		return FLinearColor::LerpUsingHSV(FLinearColor(0.2f, 0.85f, 0.2f), FLinearColor(0.95f, 0.1f, 0.05f), FMath::Clamp(D, 0.f, 1.f));
	}

	FString GearString(const ors_telemetry& T)
	{
		if (T.gear < 0) return TEXT("R");
		if (T.gear == 0) return TEXT("N");
		return T.automatic ? FString::Printf(TEXT("D%d"), T.gear) : FString::Printf(TEXT("%d"), T.gear);
	}
}

void SOpenRoadHUD::Construct(const FArguments& InArgs)
{
	Controller = InArgs._Controller;
	SetVisibility(EVisibility::HitTestInvisible);
}

int32 SOpenRoadHUD::OnPaint(const FPaintArgs& Args, const FGeometry& G, const FSlateRect& CullingRect,
	FSlateWindowElementList& Out, int32 Layer, const FWidgetStyle& Style, bool bParentEnabled) const
{
	AOpenRoadPlayerController* PC = Controller.Get();
	if (!PC)
	{
		return Layer;
	}
	const FVector2D Size = G.GetLocalSize();
	AOpenRoadVehiclePawn* V = PC->GetVehicle();

	// Status line (top centre).
	if (!PC->GetStatusMessage().IsEmpty())
	{
		Box(Out, Layer, G, Size.X * 0.5f - 300, 20, 600, 34, Panel);
		Text(Out, Layer + 1, G, Size.X * 0.5f - 285, 25, PC->GetStatusMessage(), 14, Accent);
	}
	if (!V)
	{
		Text(Out, Layer, G, 40, 40, TEXT("Waiting for simulation..."), 18);
		return Layer + 3;
	}
	const ors_telemetry& T = V->GetTelemetry();

	// --- Top left: vehicle, camera, assists.
	static const TCHAR* CamNames[] = {TEXT("Chase"), TEXT("Cockpit"), TEXT("Hood"), TEXT("Free")};
	Box(Out, Layer, G, 20, 20, 330, 92, Panel);
	Text(Out, Layer + 1, G, 32, 26, V->GetDisplayName(), 16, TextCol, true);
	Text(Out, Layer + 1, G, 32, 52, FString::Printf(TEXT("Camera: %s   Map: %s"), CamNames[static_cast<int32>(V->GetCameraMode())],
		PC->GetWorldActor() ? *PC->GetWorldActor()->GetLoadedMap() : TEXT("-")), 11);
	Text(Out, Layer + 1, G, 32, 72, FString::Printf(TEXT("ABS %s  TCS %s  %s  Diff %s%s"),
		V->GetOption(TEXT("abs")) ? TEXT("on") : TEXT("off"), V->GetOption(TEXT("tcs")) ? TEXT("on") : TEXT("off"),
		T.automatic ? TEXT("Auto") : TEXT("Manual"), V->GetOption(TEXT("diff_lock")) ? TEXT("locked") : TEXT("open"),
		(PC->GetWorldActor() && PC->GetWorldActor()->IsSimPaused()) ? TEXT("  [PAUSED]") : TEXT("")), 11);
	if (T.abs_active) Text(Out, Layer + 1, G, 260, 90, TEXT("ABS"), 11, Accent, true);
	if (T.tcs_active) Text(Out, Layer + 1, G, 300, 90, TEXT("TCS"), 11, Accent, true);

	// --- Bottom right: speedometer and tachometer.
	const float R = 95.f;
	const FVector2D Speedo(Size.X - 130, Size.Y - 130), Tacho(Size.X - 360, Size.Y - 130);
	Box(Out, Layer, G, Tacho.X - 120, Tacho.Y - 120, 480, 240, Panel);
	const float Kmh = FMath::Abs(T.speed) * 3.6f;
	const float MaxSpeed = Kmh > 200.f ? 320.f : 240.f;
	Dial(Out, Layer + 1, G, Speedo, R, Kmh, MaxSpeed, 40.f, MaxSpeed + 1, TEXT("km/h"), 1.f);
	const float MaxRPM = FMath::CeilToFloat((T.redline_rpm + 1000.f) / 1000.f) * 1000.f;
	Dial(Out, Layer + 1, G, Tacho, R, T.rpm, MaxRPM, 1000.f, T.redline_rpm, TEXT("x1000 rpm"), 0.001f);
	Text(Out, Layer + 4, G, Speedo.X - 30, Speedo.Y - 18, FString::Printf(TEXT("%3d"), FMath::RoundToInt(Kmh)), 24, TextCol, true);
	Text(Out, Layer + 4, G, Tacho.X - 16, Tacho.Y - 22, GearString(T), 28, Accent, true);
	// Pedals.
	const float PX = Tacho.X - 112, PY = Tacho.Y + 110;
	Box(Out, Layer + 1, G, PX, PY - 60 * T.throttle, 8, 60 * T.throttle, FLinearColor(0.2f, 0.9f, 0.2f));
	Box(Out, Layer + 1, G, PX + 12, PY - 60 * T.brake, 8, 60 * T.brake, Red);
	Box(Out, Layer + 1, G, PX + 24, PY - 60 * T.clutch, 8, 60 * T.clutch, FLinearColor(0.3f, 0.5f, 1.f));

	// --- Bottom left: damage diagram and engine state.
	const float DX = 20, DY = Size.Y - 290;
	Box(Out, Layer, G, DX, DY, 300, 270, Panel);
	Text(Out, Layer + 1, G, DX + 12, DY + 8, FString::Printf(TEXT("Damage %d%%"), FMath::RoundToInt(T.damage * 100)), 14, DamageColor(T.damage), true);
	const TArray<float>& D = V->GetPartDamage();
	const TArray<FString>& Names = PC->GetPartNames();
	auto Part = [&](const TCHAR* Name)
	{
		const int32 I = Names.IndexOfByKey(FString(Name));
		return (I != INDEX_NONE && D.IsValidIndex(I)) ? D[I] : 0.f;
	};
	// Top-down car diagram (front up): each panel coloured by its damage.
	const float CX = DX + 95, CY = DY + 40;
	auto Cell = [&](float X, float Y, float W, float H, const TCHAR* Name) { Box(Out, Layer + 1, G, CX + X, CY + Y, W, H, DamageColor(Part(Name))); };
	Cell(10, 0, 60, 12, TEXT("front_bumper"));
	Cell(10, 14, 60, 34, TEXT("hood"));
	Cell(0, 14, 8, 34, TEXT("fender_fl"));
	Cell(72, 14, 8, 34, TEXT("fender_fr"));
	Cell(0, 50, 8, 34, TEXT("door_fl"));
	Cell(72, 50, 8, 34, TEXT("door_fr"));
	Cell(0, 86, 8, 30, TEXT("door_rl"));
	Cell(72, 86, 8, 30, TEXT("door_rr"));
	Cell(10, 50, 60, 66, TEXT("roof"));
	Cell(0, 118, 8, 30, TEXT("quarter_rl"));
	Cell(72, 118, 8, 30, TEXT("quarter_rr"));
	Cell(10, 118, 60, 30, TEXT("trunk"));
	Cell(10, 150, 60, 12, TEXT("rear_bumper"));
	// Wheels: colour by alignment/suspension state.
	const TArray<ors_wheel>& Wh = V->GetWheels();
	const FVector2D WheelPos[4] = {{-14, 20}, {84, 20}, {-14, 116}, {84, 116}};
	for (int32 I = 0; I < Wh.Num() && I < 4; I++)
	{
		float WD = FMath::Clamp((FMath::Abs(Wh[I].toe) + FMath::Abs(Wh[I].camber)) * 6.f, 0.f, 1.f);
		if (Wh[I].flat) WD = FMath::Max(WD, 0.6f);
		if (Wh[I].broken) WD = 1.f;
		Box(Out, Layer + 1, G, CX + WheelPos[I].X, CY + WheelPos[I].Y, 10, 28, DamageColor(WD));
	}
	const float TY = DY + 210;
	Text(Out, Layer + 1, G, DX + 12, TY, FString::Printf(TEXT("Engine %d%%   %d C   coolant %d%%"),
		FMath::RoundToInt(T.engine_health * 100), FMath::RoundToInt(T.engine_temp), FMath::RoundToInt(T.coolant * 100)),
		11, T.engine_temp > 115 ? Red : TextCol);
	Text(Out, Layer + 1, G, DX + 12, TY + 20, FString::Printf(TEXT("Radiator %d%%   Frame %d%%"),
		FMath::RoundToInt(Part(TEXT("radiator")) * 100), FMath::RoundToInt(Part(TEXT("frame")) * 100)), 11);
	Text(Out, Layer + 1, G, DX + 12, TY + 40, FString::Printf(TEXT("G lat %+.2f  long %+.2f   %.1f km"),
		T.lat_g, T.long_g, T.odometer / 1000.f), 11);

	// --- Help (top right).
	if (PC->ShowHelp())
	{
		const TCHAR* Lines[] = {
			TEXT("W/S throttle, brake   A/D steer   Space handbrake"),
			TEXT("E/Q shift up/down   Shift clutch   T auto/manual"),
			TEXT("C camera   mouse look   R recover   Backspace respawn"),
			TEXT("1-5 vehicles   G park a crash target   L diff lock"),
			TEXT("P pause physics   Tab/M menu   F1 hide help"),
		};
		Box(Out, Layer, G, Size.X - 430, 20, 410, 118, Panel);
		for (int32 I = 0; I < static_cast<int32>(UE_ARRAY_COUNT(Lines)); I++)
		{
			Text(Out, Layer + 1, G, Size.X - 418, 28 + I * 21, Lines[I], 11);
		}
	}
	return Layer + 5;
}

// ---------------------------------------------------------------------------
// Menu

namespace
{
	TSharedRef<SWidget> Header(const FString& S)
	{
		return SNew(STextBlock).Text(FText::FromString(S)).Font(FCoreStyle::GetDefaultFontStyle("Bold", 15)).ColorAndOpacity(Accent);
	}

	TSharedRef<SWidget> Button(const FString& Label, TFunction<void()> OnClick, const FString& Tooltip = FString())
	{
		return SNew(SBox).Padding(3).MinDesiredWidth(150)
		[
			SNew(SButton)
			.ToolTipText(FText::FromString(Tooltip))
			.OnClicked_Lambda([OnClick]() { OnClick(); return FReply::Handled(); })
			[
				SNew(STextBlock).Text(FText::FromString(Label)).Font(FCoreStyle::GetDefaultFontStyle("Regular", 12))
			]
		];
	}
}

TSharedRef<SWidget> MakeOpenRoadMenu(AOpenRoadPlayerController* PC)
{
	TWeakObjectPtr<AOpenRoadPlayerController> Weak(PC);
	auto Do = [Weak](TFunction<void(AOpenRoadPlayerController*)> F)
	{
		return [Weak, F]() { if (Weak.IsValid()) F(Weak.Get()); };
	};

	TSharedRef<SVerticalBox> Vehicles = SNew(SVerticalBox);
	for (const FOpenRoadCatalogVehicle& C : PC->GetCatalog())
	{
		const FString Id = C.Id;
		Vehicles->AddSlot().AutoHeight()
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth()[Button(C.Name, Do([Id](AOpenRoadPlayerController* P) { P->SelectVehicle(Id); P->ToggleMenu(); }), C.Description)]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(8, 0)
			[
				SNew(STextBlock).Font(FCoreStyle::GetDefaultFontStyle("Regular", 10)).ColorAndOpacity(FLinearColor(0.8f, 0.8f, 0.8f))
				.Text(FText::FromString(FString::Printf(TEXT("%s, %.0f kW, %s, %.0f kg"), *C.Engine, C.PowerKW, *C.Drivetrain, C.MassKg)))
			]
			+ SHorizontalBox::Slot().AutoWidth()[Button(TEXT("Park one ahead"), Do([Id](AOpenRoadPlayerController* P) { P->SpawnParkedVehicle(Id); }), TEXT("Spawn this vehicle 15 m ahead as a crash target"))]
		];
	}

	TSharedRef<SHorizontalBox> MapsRow = SNew(SHorizontalBox);
	for (const FString& M : PC->GetMaps())
	{
		MapsRow->AddSlot().AutoWidth()[Button(M, Do([M](AOpenRoadPlayerController* P) { P->ToggleMenu(); P->LoadMap(M); }))];
	}
	TSharedRef<SUniformGridPanel> Spawns = SNew(SUniformGridPanel);
	if (AOpenRoadWorldActor* WA = PC->GetWorldActor())
	{
		int32 I = 0;
		for (const FOpenRoadSpawnPoint& S : WA->GetSpawnPoints())
		{
			const FString Name = S.Name;
			Spawns->AddSlot(I % 4, I / 4)[Button(Name, Do([Name](AOpenRoadPlayerController* P) { P->TeleportTo(Name); P->ToggleMenu(); }))];
			I++;
		}
	}

	auto Toggle = [Weak](const FString& Key, const FString& Label)
	{
		return SNew(SCheckBox)
			.IsChecked_Lambda([Weak, Key]()
			{
				const AOpenRoadVehiclePawn* V = Weak.IsValid() ? Weak->GetVehicle() : nullptr;
				return V && V->GetOption(Key) ? ECheckBoxState::Checked : ECheckBoxState::Unchecked;
			})
			.OnCheckStateChanged_Lambda([Weak, Key](ECheckBoxState) { if (Weak.IsValid()) Weak->ToggleOption(Key); })
			[
				SNew(STextBlock).Text(FText::FromString(Label)).Font(FCoreStyle::GetDefaultFontStyle("Regular", 12))
			];
	};

	return SNew(SBox).HAlign(HAlign_Center).VAlign(VAlign_Center)
	[
		SNew(SBorder).BorderImage(FCoreStyle::Get().GetBrush("GenericWhiteBox")).BorderBackgroundColor(FLinearColor(0.02f, 0.02f, 0.03f, 0.92f)).Padding(24)
		[
			SNew(SBox).WidthOverride(980).MaxDesiredHeight(780)
			[
				SNew(SScrollBox)
				+ SScrollBox::Slot()[SNew(STextBlock).Text(LOCTEXT("Title", "OPEN ROAD SIMULATOR")).Font(FCoreStyle::GetDefaultFontStyle("Bold", 22))]
				+ SScrollBox::Slot().Padding(0, 14, 0, 4)[Header(TEXT("Vehicles"))]
				+ SScrollBox::Slot()[Vehicles]
				+ SScrollBox::Slot().Padding(0, 6)[Button(TEXT("Remove parked vehicles"), Do([](AOpenRoadPlayerController* P) { P->ClearParkedVehicles(); }))]
				+ SScrollBox::Slot().Padding(0, 14, 0, 4)[Header(TEXT("Map"))]
				+ SScrollBox::Slot()[MapsRow]
				+ SScrollBox::Slot().Padding(0, 8, 0, 4)[Header(TEXT("Teleport"))]
				+ SScrollBox::Slot()[Spawns]
				+ SScrollBox::Slot().Padding(0, 14, 0, 4)[Header(TEXT("Camera"))]
				+ SScrollBox::Slot()
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().AutoWidth()[Button(TEXT("Chase"), Do([](AOpenRoadPlayerController* P) { P->SetCameraMode(EOpenRoadCamera::Chase); }))]
					+ SHorizontalBox::Slot().AutoWidth()[Button(TEXT("Cockpit"), Do([](AOpenRoadPlayerController* P) { P->SetCameraMode(EOpenRoadCamera::Cockpit); }))]
					+ SHorizontalBox::Slot().AutoWidth()[Button(TEXT("Hood"), Do([](AOpenRoadPlayerController* P) { P->SetCameraMode(EOpenRoadCamera::Hood); }))]
					+ SHorizontalBox::Slot().AutoWidth()[Button(TEXT("Free"), Do([](AOpenRoadPlayerController* P) { P->SetCameraMode(EOpenRoadCamera::Free); }))]
				]
				+ SScrollBox::Slot().Padding(0, 14, 0, 4)[Header(TEXT("Driving settings"))]
				+ SScrollBox::Slot()
				[
					SNew(SUniformGridPanel).SlotPadding(FMargin(4))
					+ SUniformGridPanel::Slot(0, 0)[Toggle(TEXT("abs"), TEXT("ABS"))]
					+ SUniformGridPanel::Slot(1, 0)[Toggle(TEXT("tcs"), TEXT("Traction control"))]
					+ SUniformGridPanel::Slot(2, 0)[Toggle(TEXT("steer_assist"), TEXT("Speed-sensitive steering"))]
					+ SUniformGridPanel::Slot(0, 1)[Toggle(TEXT("automatic"), TEXT("Automatic gearbox"))]
					+ SUniformGridPanel::Slot(1, 1)[Toggle(TEXT("arcade_reverse"), TEXT("Brake to reverse (auto)"))]
					+ SUniformGridPanel::Slot(2, 1)[Toggle(TEXT("diff_lock"), TEXT("Lock differentials"))]
					+ SUniformGridPanel::Slot(0, 2)[Toggle(TEXT("auto_clutch"), TEXT("Auto clutch (manual)"))]
				]
				+ SScrollBox::Slot().Padding(0, 14, 0, 4)[Header(TEXT("Simulation"))]
				+ SScrollBox::Slot()
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
					[
						SNew(STextBlock).Text_Lambda([Weak]()
						{
							const float S = (Weak.IsValid() && Weak->GetWorldActor()) ? Weak->GetWorldActor()->GetTimeScale() : 1.f;
							return FText::FromString(FString::Printf(TEXT("Time scale %.2fx  "), S));
						})
					]
					+ SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)
					[
						SNew(SSlider).MinValue(0.05f).MaxValue(1.f)
						.Value_Lambda([Weak]() { return (Weak.IsValid() && Weak->GetWorldActor()) ? Weak->GetWorldActor()->GetTimeScale() : 1.f; })
						.OnValueChanged_Lambda([Weak](float V) { if (Weak.IsValid()) Weak->SetTimeScale(V); })
					]
					+ SHorizontalBox::Slot().AutoWidth()[Button(TEXT("Pause / resume"), Do([](AOpenRoadPlayerController* P) { P->TogglePause(); }))]
				]
				+ SScrollBox::Slot().Padding(0, 14, 0, 4)[Header(TEXT("Vehicle"))]
				+ SScrollBox::Slot()
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().AutoWidth()[Button(TEXT("Recover here (R)"), Do([](AOpenRoadPlayerController* P) { P->ResetVehicle(false); P->ToggleMenu(); }))]
					+ SHorizontalBox::Slot().AutoWidth()[Button(TEXT("Respawn (Backspace)"), Do([](AOpenRoadPlayerController* P) { P->ResetVehicle(true); P->ToggleMenu(); }))]
					+ SHorizontalBox::Slot().AutoWidth()[Button(TEXT("Resume"), Do([](AOpenRoadPlayerController* P) { P->ToggleMenu(); }))]
				]
			]
		]
	];
}

#undef LOCTEXT_NAMESPACE
