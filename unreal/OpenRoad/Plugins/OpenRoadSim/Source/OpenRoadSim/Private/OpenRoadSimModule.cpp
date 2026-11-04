#include "OpenRoadSimModule.h"

#include "HAL/IConsoleManager.h"
#include "Modules/ModuleManager.h"
#include "OpenRoadConvert.h"
#include "OpenRoadLibrary.h"

static TAutoConsoleVariable<int32> CVarFlipWinding(
	TEXT("ors.FlipWinding"), 0,
	TEXT("1 = invert triangle winding of simulation meshes (use if vehicles/terrain render inside-out)."),
	ECVF_Default);

bool OpenRoad::FlipWinding() { return CVarFlipWinding.GetValueOnAnyThread() != 0; }

void FOpenRoadSimModule::StartupModule()
{
	// Load the Go library early so problems are reported at startup.
	OpenRoadAPI();
}

IMPLEMENT_MODULE(FOpenRoadSimModule, OpenRoadSim)
