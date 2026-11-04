using UnrealBuildTool;

public class OpenRoadEditorTarget : TargetRules
{
	public OpenRoadEditorTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Editor;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("OpenRoad");
	}
}
