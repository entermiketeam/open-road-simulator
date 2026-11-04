#include "OpenRoadEngineAudio.h"

UOpenRoadEngineAudio::UOpenRoadEngineAudio(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	NumChannels = 1;
	bAutoActivate = true;
}

bool UOpenRoadEngineAudio::Init(int32& SampleRate)
{
	Rate = static_cast<float>(SampleRate);
	NumChannels = 1;
	return true;
}

void UOpenRoadEngineAudio::SetState(float InRPM, float InLoad, float InSqueal, float InGravel)
{
	TargetRPM.store(FMath::Max(InRPM, 0.f));
	TargetLoad.store(FMath::Clamp(InLoad, 0.f, 1.f));
	TargetSqueal.store(FMath::Clamp(InSqueal, 0.f, 1.f));
	TargetGravel.store(FMath::Clamp(InGravel, 0.f, 1.f));
}

float UOpenRoadEngineAudio::Noise()
{
	Seed = Seed * 1664525u + 1013904223u;
	return static_cast<float>(Seed >> 8) / 8388608.f - 1.f;
}

int32 UOpenRoadEngineAudio::OnGenerateAudio(float* OutAudio, int32 NumSamples)
{
	const float TRPM = TargetRPM.load(), TLoad = TargetLoad.load();
	const float TSqueal = TargetSqueal.load(), TGravel = TargetGravel.load();
	const float Smooth = 1.f - FMath::Exp(-1.f / (0.02f * Rate)); // ~20 ms parameter smoothing
	const float FiringsPerRev = Cylinders * 0.5f;

	for (int32 I = 0; I < NumSamples; I++)
	{
		RPM += (TRPM - RPM) * Smooth;
		Load += (TLoad - Load) * Smooth;
		Squeal += (TSqueal - Squeal) * Smooth;
		Gravel += (TGravel - Gravel) * Smooth;

		// Engine: firing-frequency fundamental with decaying harmonics,
		// sub-harmonic rumble, and load-dependent combustion noise.
		const float Fire = RPM / 60.f * FiringsPerRev;
		Phase += Fire / Rate;
		if (Phase > 1.0) Phase -= 1.0;
		const float P = static_cast<float>(Phase) * 2.f * PI;
		float Engine = 0.f;
		const float Bright = 0.35f + 0.65f * Load;
		for (int32 H = 1; H <= 6; H++)
		{
			Engine += FMath::Sin(P * H + H * 0.7f) * FMath::Pow(Bright, static_cast<float>(H - 1)) / H;
		}
		Engine += 0.6f * FMath::Sin(P * 0.5f);
		NoiseLP += (Noise() - NoiseLP) * FMath::Clamp(Fire * 4.f / Rate, 0.01f, 0.5f);
		Engine += NoiseLP * (0.2f + 1.2f * Load);
		Engine *= 0.18f * (0.45f + 0.55f * Load);

		// Tire squeal: a wavering ~900 Hz tone plus filtered noise.
		SquealPhase += (850.0 + 120.0 * FMath::Sin(P * 0.03f)) / Rate;
		if (SquealPhase > 1.0) SquealPhase -= 1.0;
		const float Sq = (0.6f * FMath::Sin(static_cast<float>(SquealPhase) * 2.f * PI) + 0.4f * Noise()) * Squeal * 0.25f;

		// Gravel crunch: low-passed noise bursts.
		GravelLP += (Noise() - GravelLP) * 0.15f;
		const float Gr = GravelLP * Gravel * 0.5f;

		OutAudio[I] = FMath::Clamp(Engine + Sq + Gr, -1.f, 1.f);
	}
	return NumSamples;
}
