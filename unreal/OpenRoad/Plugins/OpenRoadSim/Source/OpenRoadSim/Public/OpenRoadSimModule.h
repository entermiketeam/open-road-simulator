#pragma once

#include "Modules/ModuleInterface.h"

class FOpenRoadSimModule : public IModuleInterface
{
public:
	virtual void StartupModule() override;
	virtual void ShutdownModule() override {}
};
