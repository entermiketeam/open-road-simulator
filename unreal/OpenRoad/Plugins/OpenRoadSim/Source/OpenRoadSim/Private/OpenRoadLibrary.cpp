#include "OpenRoadLibrary.h"

#include "HAL/PlatformProcess.h"
#include "Interfaces/IPluginManager.h"
#include "Misc/Paths.h"

DEFINE_LOG_CATEGORY_STATIC(LogOpenRoadLib, Log, All);

#ifndef OPENROAD_LIB_SUBPATH
#define OPENROAD_LIB_SUBPATH TEXT("")
#endif

bool FOpenRoadAPI::Load()
{
	if (bLoaded)
	{
		return true;
	}
	const TSharedPtr<IPlugin> Plugin = IPluginManager::Get().FindPlugin(TEXT("OpenRoadSim"));
	if (!Plugin.IsValid())
	{
		LoadError = TEXT("OpenRoadSim plugin not found");
		return false;
	}
	const FString Path = FPaths::ConvertRelativePathToFull(FPaths::Combine(Plugin->GetBaseDir(), OPENROAD_LIB_SUBPATH));
	void* Handle = FPlatformProcess::GetDllHandle(*Path);
	if (!Handle)
	{
		LoadError = FString::Printf(TEXT("Could not load %s. Run scripts/build_lib.sh to build the Go simulation library."), *Path);
		UE_LOG(LogOpenRoadLib, Error, TEXT("%s"), *LoadError);
		return false;
	}

	TArray<FString> Missing;
#define OPENROAD_RESOLVE(Ret, Name, Params) \
	Name = reinterpret_cast<Ret (*) Params>(FPlatformProcess::GetDllExport(Handle, TEXT(#Name))); \
	if (!Name) { Missing.Add(TEXT(#Name)); }
	OPENROAD_FUNCTIONS(OPENROAD_RESOLVE)
#undef OPENROAD_RESOLVE

	if (Missing.Num() > 0)
	{
		LoadError = FString::Printf(TEXT("libopenroad is missing exports: %s"), *FString::Join(Missing, TEXT(", ")));
		UE_LOG(LogOpenRoadLib, Error, TEXT("%s"), *LoadError);
		return false;
	}
	if (ors_api_version() != ORS_API_VERSION)
	{
		LoadError = FString::Printf(TEXT("libopenroad API version %d, plugin expects %d. Rebuild the library."),
			ors_api_version(), ORS_API_VERSION);
		UE_LOG(LogOpenRoadLib, Error, TEXT("%s"), *LoadError);
		return false;
	}
	bLoaded = true;
	UE_LOG(LogOpenRoadLib, Log, TEXT("Loaded Go simulation library %s"), *Path);
	return true;
}

FOpenRoadAPI& OpenRoadAPI()
{
	static FOpenRoadAPI API;
	if (!API.bLoaded)
	{
		API.Load();
	}
	return API;
}
