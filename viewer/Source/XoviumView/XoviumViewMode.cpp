#include "XoviumViewMode.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/SceneComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "InputCoreTypes.h"
#include "UnrealClient.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/FileHelper.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

AXoviumViewMode::AXoviumViewMode()
{
    PrimaryActorTick.bCanEverTick = true;
    DefaultPawnClass = nullptr;
    HUDClass = AXoviumHUD::StaticClass();
}

bool AXoviumViewMode::LoadCessna()
{
    FString Text;
    TArray<TSharedPtr<FJsonValue>> Data;
    if (!FFileHelper::LoadFileToString(Text, *(FPaths::ProjectContentDir() / TEXT("Cessna.json"))) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Data)) return false;
    auto* Material = LoadObject<UMaterialInterface>(nullptr,
        TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
    if (!Material) return false;
    Plane = GetWorld()->SpawnActor<AActor>();
    auto* Root = NewObject<USceneComponent>(Plane);
    Plane->SetRootComponent(Root);
    Plane->AddInstanceComponent(Root);
    Root->RegisterComponent();
    for (const auto& Entry : Data)
    {
        const auto Section = Entry->AsObject();
        const auto Link = Section->GetStringField(TEXT("link"));
        auto& Mesh = Parts.FindOrAdd(Link);
        if (!Mesh)
        {
            Mesh = NewObject<UProceduralMeshComponent>(Plane);
            Plane->AddInstanceComponent(Mesh);
            Mesh->SetupAttachment(Root);
            Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Mesh->SetGenerateOverlapEvents(false);
            Mesh->RegisterComponent();
        }
        const auto& Vertices = Section->GetArrayField(TEXT("vertices"));
        const auto& Indices = Section->GetArrayField(TEXT("indices"));
        const auto& Color = Section->GetArrayField(TEXT("rgb"));
        if (Vertices.Num()%3 || Indices.Num()%3 || Color.Num()!=3) return false;
        TArray<FVector> P, N;
        TArray<int32> I;
        for (int32 J=0; J<Vertices.Num(); J+=3)
            P.Emplace(Vertices[J]->AsNumber(), Vertices[J+1]->AsNumber(), Vertices[J+2]->AsNumber());
        N.Init(FVector::ZeroVector, P.Num());
        for (const auto& Index : Indices)
        {
            const int32 K = static_cast<int32>(Index->AsNumber());
            if (!P.IsValidIndex(K)) return false;
            I.Add(K);
        }
        for (int32 J=0; J<I.Num(); J+=3)
        {
            const auto A=I[J], B=I[J+1], C=I[J+2];
            const FVector Normal = FVector::CrossProduct(P[C]-P[A], P[B]-P[A]).GetSafeNormal();
            N[A]+=Normal; N[B]+=Normal; N[C]+=Normal;
        }
        for (auto& V : N) V.Normalize();
        const int32 Id = Mesh->GetNumSections();
        Mesh->CreateMeshSection(Id, P, I, N, {}, {}, {}, false);
        auto* Paint = UMaterialInstanceDynamic::Create(Material, Mesh);
        Paint->SetVectorParameterValue(TEXT("Color"), FLinearColor(
            Color[0]->AsNumber(), Color[1]->AsNumber(), Color[2]->AsNumber()));
        Mesh->SetMaterial(Id, Paint);
    }
    UE_LOG(LogTemp, Display, TEXT("RC Cessna: %d parts, %d mesh sections"), Parts.Num(), Data.Num());
    return Parts.Contains(TEXT("base_link")) && Parts.Contains(TEXT("rotor_puller"));
}

void AXoviumViewMode::BeginPlay()
{
    Super::BeginPlay();
    if (!FParse::Value(FCommandLine::Get(), TEXT("XoviumPose="), PoseFile) || !LoadCessna())
    {
        UE_LOG(LogTemp, Error, TEXT("Missing -XoviumPose= or Cessna.json. Run tools/build-view.sh."));
        FPlatformMisc::RequestExitWithStatus(false, 1);
        return;
    }
    FParse::Value(FCommandLine::Get(), TEXT("XoviumShot="), Screenshot);
    FParse::Value(FCommandLine::Get(), TEXT("XoviumShotAt="), ShotAt);
    FParse::Value(FCommandLine::Get(), TEXT("XoviumTerrain="), TerrainDirectory);
    float ViewFPS = 60;
    FParse::Value(FCommandLine::Get(), TEXT("XoviumFPS="), ViewFPS);
    IConsoleManager::Get().FindConsoleVariable(TEXT("t.MaxFPS"))->Set(ViewFPS, ECVF_SetByCode);
    BuildAirfield();
    Camera = GetWorld()->SpawnActor<ACameraActor>();
    if (LandscapeRoot)
    {
        auto& Settings = Camera->GetCameraComponent()->PostProcessSettings;
        Settings.bOverride_AutoExposureBias = true;
        Settings.AutoExposureBias = .15f;
    }
    auto* Player = GetWorld()->GetFirstPlayerController();
    Player->bAutoManageActiveCameraTarget = false;
    Player->SetViewTarget(Camera);
    Frame.frd_to_ned[0] = 1;
    Frame.origin_ned[2] = -.15;
    ApplyPose();
    UE_LOG(LogTemp, Display, TEXT("XOVIUM_VIEW_READY"));
}

void AXoviumViewMode::ApplyPose()
{
    const auto& P = Frame.origin_ned;
    const auto& Q = Frame.frd_to_ned;
    const FVector Location = 100. * FVector(P[0], P[1], -P[2]);
    // Reflect Z for both world and body frames. Quaternion vector components are axial.
    const FQuat Rotation(-Q[1], -Q[2], Q[3], Q[0]);
    Plane->SetActorLocationAndRotation(Location, Rotation);
    auto Hinge = [&](const TCHAR* Link, FVector Pivot, FVector Axis, double Angle)
    {
        if (auto* Part = Parts.Find(Link))
        {
            const FQuat R(Axis, Angle);
            (*Part)->SetRelativeLocationAndRotation(Pivot - R.RotateVector(Pivot), R);
        }
    };
    Hinge(TEXT("rotor_puller"), FVector(22,0,0), FVector::ForwardVector, Frame.propeller_rad);
    Hinge(TEXT("left_elevon"), FVector(-7,-40,8), FVector::RightVector, -.78*Frame.roll);
    Hinge(TEXT("right_elevon"), FVector(-7,40,8), FVector::RightVector, .78*Frame.roll);
    Hinge(TEXT("elevator"), FVector(-50,0,-1), FVector::RightVector, .78*Frame.pitch);
    Hinge(TEXT("rudder"), FVector(-50,0,5), FVector::UpVector, -.55*Frame.yaw);

    const FRotator Yaw(0, Rotation.Rotator().Yaw, 0);
    if (CameraIndex == 2)
    {
        Camera->GetCameraComponent()->SetFieldOfView(85);
        Camera->SetActorLocationAndRotation(Location + Rotation.RotateVector(FVector(32,0,8)), Rotation);
    }
    else
    {
        const FVector Offset = CameraIndex == 0 ? FVector(-251, 139, 53) : FVector(-190, 262, 65);
        const FVector Eye = Location + Yaw.RotateVector(Offset);
        Camera->GetCameraComponent()->SetFieldOfView(55);
        Camera->SetActorLocationAndRotation(Eye, (Location + FVector(0,0,13) - Eye).Rotation());
    }
}

void AXoviumViewMode::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);
    if (!Camera) return;
    if (LandscapeRoot) RefreshTerrain();
    auto* Player = GetWorld()->GetFirstPlayerController();
    const int32 OldIndex = CameraIndex;
    if (Player->WasInputKeyJustPressed(EKeys::One)) CameraIndex = 0;
    if (Player->WasInputKeyJustPressed(EKeys::Two)) CameraIndex = 1;
    if (Player->WasInputKeyJustPressed(EKeys::Three)) CameraIndex = 2;

    if (!Channel.connected()) Channel.open_file(TCHAR_TO_UTF8(*PoseFile), false);
    xovium::view::Frame Sample{};
    const double Now = FPlatformTime::Seconds();
    if (Channel.read(Sample) && Sample.time_us > Frame.time_us)
    {
        Frame = Sample;
        LastUpdate = Now;
        ApplyPose();
        if (LastLogged < 0 || Frame.time_us >= LastLogged + 1000000)
        {
            UE_LOG(LogTemp, Display, TEXT("XOVIUM_POSE time_us=%lld world_cm=%s frame=%llu"),
                static_cast<long long>(Frame.time_us), *Plane->GetActorLocation().ToString(), static_cast<unsigned long long>(GFrameCounter));
            LastLogged = Frame.time_us;
        }
    }
    else if (CameraIndex != OldIndex) ApplyPose();
    if (!Screenshot.IsEmpty() && Frame.time_us * 1.e-6 >= ShotAt &&
        (!LandscapeRoot || (!TerrainIndex.IsEmpty() && TerrainTiles.Num() == TerrainIndex.Num())))
    {
        FScreenshotRequest::RequestScreenshot(Screenshot, true, false);
        Screenshot.Reset();
    }
    bStale = !LastUpdate || Now - LastUpdate > 1.;
}

void AXoviumHUD::DrawHUD()
{
    Super::DrawHUD();
    const auto* Mode = GetWorld()->GetAuthGameMode<AXoviumViewMode>();
    if (!Mode || !Canvas) return;
    const auto& F = Mode->Frame;
    const float K = FMath::Clamp(Canvas->SizeX/1440.f, .75f, 1.5f);
    const FLinearColor Accent(.28f,.91f,.76f);
    const FLinearColor Panel(.008f,.018f,.035f,.86f);
    const float Left = 25*K, Y = Canvas->SizeY - 97*K;
    DrawRect(Panel, Left, Y, 464*K, 72*K);
    DrawRect(Accent, Left, Y, 3*K, 72*K);
    auto Item = [&](float X, const FString& Label, const FString& Value) {
        DrawText(Label, Accent, Left+X*K, Y+11*K, GEngine->GetMediumFont(), .85f*K);
        DrawText(Value, FLinearColor::White, Left+X*K, Y+32*K, GEngine->GetLargeFont(), 1.05f*K);
    };
    Item(18, Mode->bStale ? TEXT("WAITING") : TEXT("RC  CESSNA"),
        FString::Printf(TEXT("%02d:%02d"), int(F.time_us/60000000), int(F.time_us/1000000%60)));
    Item(141, TEXT("AIRSPEED"), FString::Printf(TEXT("%.1f m/s"), F.airspeed_mps));
    Item(265, TEXT("AGL"), FString::Printf(TEXT("%.1f m"), F.agl_m));
    Item(371, TEXT("THROTTLE"), FString::Printf(TEXT("%.0f%%"), 100*F.throttle));
}
