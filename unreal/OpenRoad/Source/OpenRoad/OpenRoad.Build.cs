using UnrealBuildTool;

// Thin primary game module; all functionality lives in the OpenRoadSim plugin.
public class OpenRoad : ModuleRules
{
	public OpenRoad(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "OpenRoadSim" });
	}
}
