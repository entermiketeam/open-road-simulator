// Procedural vehicle audio: an additive engine synthesiser driven by the
// simulated RPM and load, plus tire squeal and gravel noise driven by
// tire slip. Runs on the audio render thread; parameters are set from the
// game thread through atomics.
#pragma once

#include "CoreMinimal.h"
#include "Components/SynthComponent.h"
#include <atomic>
#include "OpenRoadEngineAudio.generated.h"

UCLASS(ClassGroup = OpenRoad, meta = (BlueprintSpawnableComponent))
class OPENROADSIM_API UOpenRoadEngineAudio : public USynthComponent
{
	GENERATED_BODY()

public:
	UOpenRoadEngineAudio(const FObjectInitializer& ObjectInitializer);

	/** Number of cylinders (sets the firing frequency). */
	UPROPERTY(EditAnywhere, Category = "OpenRoad")
	int32 Cylinders = 6;

	/** rpm, load 0..1, squeal 0..1 (paved tire slip), gravel 0..1 (loose-surface rolling). */
	void SetState(float RPM, float Load, float Squeal, float Gravel);

protected:
	virtual bool Init(int32& SampleRate) override;
	virtual int32 OnGenerateAudio(float* OutAudio, int32 NumSamples) override;

private:
	std::atomic<float> TargetRPM{800.f};
	std::atomic<float> TargetLoad{0.f};
	std::atomic<float> TargetSqueal{0.f};
	std::atomic<float> TargetGravel{0.f};

	// Audio-thread state.
	float Rate = 48000.f;
	float RPM = 800.f, Load = 0.f, Squeal = 0.f, Gravel = 0.f;
	double Phase = 0.0, SquealPhase = 0.0;
	float NoiseLP = 0.f, GravelLP = 0.f;
	uint32 Seed = 0x12345678u;
	float Noise();
};
