using UnrealBuildTool;

public class OpenRoadTarget : TargetRules
{
	public OpenRoadTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Game;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("OpenRoad");
	}
}
