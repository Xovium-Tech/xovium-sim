using UnrealBuildTool;

public class XoviumViewTarget : TargetRules
{
    public XoviumViewTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Game;
        DefaultBuildSettings = BuildSettingsVersion.V5;
        IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_6;
        ExtraModuleNames.Add("XoviumView");
    }
}
