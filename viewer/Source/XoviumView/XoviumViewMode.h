#pragma once
#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "xovium/view.hpp"
#include "XoviumViewMode.generated.h"

class ACameraActor;
class UProceduralMeshComponent;

UCLASS()
class AXoviumViewMode : public AGameModeBase
{
    GENERATED_BODY()
public:
    AXoviumViewMode();
    virtual void BeginPlay() override;
    virtual void Tick(float DeltaSeconds) override;
    xovium::view::Frame Frame{};
    int32 CameraIndex = 0;
    bool bStale = true;
private:
    void BuildAirfield();
    void RefreshTerrain();
    bool LoadTile(const FString& Name);
    FString TerrainDirectory;
    TArray<FString> TerrainIndex;
    TMap<FString, int64> TerrainPacketSizes;
    TSet<FString> ReadyImages;
    double NextTerrainPoll = 0;
    UPROPERTY() TMap<FString, TObjectPtr<UProceduralMeshComponent>> TerrainTiles;
    UPROPERTY() TObjectPtr<AActor> LandscapeRoot;
    bool LoadCessna();
    void ApplyPose();
    FString PoseFile, Screenshot;
    xovium::view::Channel Channel;
    double LastUpdate = 0, ShotAt = 5;
    int64 LastLogged = -1;
    UPROPERTY() TObjectPtr<ACameraActor> Camera;
    UPROPERTY() TObjectPtr<AActor> Plane;
    UPROPERTY() TMap<FString, TObjectPtr<UProceduralMeshComponent>> Parts;
};

UCLASS()
class AXoviumHUD : public AHUD
{
    GENERATED_BODY()
public:
    virtual void DrawHUD() override;
};
