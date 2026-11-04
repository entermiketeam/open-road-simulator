using System.IO;
using UnrealBuildTool;

public class OpenRoadSim : ModuleRules
{
	public OpenRoadSim(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;

		PublicDependencyModuleNames.AddRange(new[]
		{
			"Core", "CoreUObject", "Engine", "InputCore",
			"ProceduralMeshComponent", "Slate", "SlateCore", "AudioMixer",
			"Json", "Projects"
		});

		// The Go simulation is a plain C shared library. It is loaded at
		// runtime (see OpenRoadLibrary.cpp), so only its headers are needed
		// at compile time; the binary is staged as a runtime dependency.
		string LibRoot = Path.Combine(PluginDirectory, "Source", "ThirdParty", "OpenRoadLib");
		PublicIncludePaths.Add(Path.Combine(LibRoot, "include"));

		string Plat = null, Lib = null;
		if (Target.Platform == UnrealTargetPlatform.Win64) { Plat = "Win64"; Lib = "openroad.dll"; }
		else if (Target.Platform == UnrealTargetPlatform.Mac) { Plat = "Mac"; Lib = "libopenroad.dylib"; }
		else if (Target.Platform == UnrealTargetPlatform.Linux) { Plat = "Linux"; Lib = "libopenroad.so"; }
		if (Plat != null)
		{
			RuntimeDependencies.Add(Path.Combine("$(PluginDir)", "Source", "ThirdParty", "OpenRoadLib", Plat, Lib));
			PublicDefinitions.Add("OPENROAD_LIB_SUBPATH=TEXT(\"Source/ThirdParty/OpenRoadLib/" + Plat + "/" + Lib + "\")");
		}
	}
}
