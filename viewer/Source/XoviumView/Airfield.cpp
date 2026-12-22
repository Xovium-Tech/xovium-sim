#include "XoviumViewMode.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Engine/DirectionalLight.h"
#include "Engine/ExponentialHeightFog.h"
#include "Engine/SkyLight.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

void AXoviumViewMode::BuildAirfield()
{
    auto* World = GetWorld();
    auto* Sun = World->SpawnActor<ADirectionalLight>(FVector(0,0,20000), FRotator(-31, -42, 0));
    auto* Light = CastChecked<UDirectionalLightComponent>(Sun->GetLightComponent());
    Light->SetMobility(EComponentMobility::Movable);
    Light->SetIntensity(4.f);
    Light->SetLightColor(FLinearColor(1.f,.88f,.72f));
    Light->SetAtmosphereSunLight(true);
    Light->SetDynamicShadowDistanceMovableLight(18000.f);
    auto* SkyActor = World->SpawnActor<AActor>();
    auto* Air = NewObject<USkyAtmosphereComponent>(SkyActor);
    SkyActor->SetRootComponent(Air);
    SkyActor->AddInstanceComponent(Air);
    Air->RegisterComponent();
    auto* Fog = World->SpawnActor<AExponentialHeightFog>()->GetComponent();
    Fog->SetMobility(EComponentMobility::Movable);
    Fog->SetFogDensity(.0038f);
    Fog->SetFogHeightFalloff(.21f);
    Fog->SetFogInscatteringColor(FLinearColor(.46f,.63f,.78f));
    auto* Sky = World->SpawnActor<ASkyLight>()->GetLightComponent();
    Sky->SetMobility(EComponentMobility::Movable);
    Sky->SetIntensity(.75f);
    Sky->RecaptureSky();
    if (!TerrainDirectory.IsEmpty())
    {
        LandscapeRoot = World->SpawnActor<AActor>();
        auto* Scene = NewObject<USceneComponent>(LandscapeRoot);
        LandscapeRoot->SetRootComponent(Scene);
        LandscapeRoot->AddInstanceComponent(Scene);
        Scene->RegisterComponent();
        return;
    }

    // A flat runway at world Z=0, matching the plane in the contact model.
    // The surrounding scenery is decorative and has no collision.
    auto* Ground = World->SpawnActor<AActor>();
    auto* Root = NewObject<USceneComponent>(Ground);
    Ground->SetRootComponent(Root);
    Ground->AddInstanceComponent(Root);
    Root->RegisterComponent();
    auto* Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
    auto* Cube = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
    auto* Cone = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cone.Cone"));
    auto Group = [&](UStaticMesh* Shape, const FLinearColor& Color) {
        auto* Mesh = NewObject<UInstancedStaticMeshComponent>(Ground);
        Ground->AddInstanceComponent(Mesh);
        Mesh->SetupAttachment(Root);
        Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Mesh->SetGenerateOverlapEvents(false);
        Mesh->SetStaticMesh(Shape);
        auto* Paint = UMaterialInstanceDynamic::Create(Base, Mesh);
        Paint->SetVectorParameterValue(TEXT("Color"), Color);
        Mesh->SetMaterial(0, Paint);
        Mesh->RegisterComponent();
        return Mesh;
    };
    auto Place = [](UInstancedStaticMeshComponent* Mesh, FVector Position, FVector Size) {
        Mesh->AddInstance(FTransform(FQuat::Identity, 100*Position, Size));
    };
    auto* Asphalt = Group(Cube, {.058f,.066f,.077f});
    auto* White = Group(Cube, {.87f,.88f,.83f});
    auto* Ochre = Group(Cube, {.95f,.56f,.035f});
    auto* Meadow = Group(Cube, {.102f,.209f,.063f});
    Place(Meadow, {0,0,-1.03}, {15000,15000,2});
    auto* Mown = Group(Cube, {.093f,.19f,.056f});
    for (int I=-7; I<=34; ++I)
        Place(Mown, {double(I*16),0,-.029}, {8,224,.01});
    Place(Asphalt, {180,0,-.05}, {440,18,.1});
    Place(Asphalt, {95,-34,-.06}, {180,36,.1});
    Place(Asphalt, {45,-12,-.06}, {9,13,.1});
    for (int32 X=-27; X<390; X+=12) Place(White, {double(X),0,.003}, {5,.14,.006});
    for (int S : {-1,1})
    {
        Place(White, {180,S*8.6,.003}, {440,.18,.006});
        for (int X : {12, 348}) Place(White, {double(X),S*5.7,.003}, {13,1.35,.007});
        for (int J=1; J<=6; ++J)
        {
            Place(White, {-35,S*1.12*J,.003}, {7,.64,.006});
            Place(White, {395,S*1.12*J,.003}, {7,.64,.006});
        }
        for (int X=-39; X<=400; X+=20)
            Place(Ochre, {double(X), S*9.65, .12}, {.12,.12,.27});
    }
    Place(Ochre, {45,-15,.002}, {.13,29,.005});
    Place(Ochre, {95,-29,.002}, {100,.13,.005});

    auto* Wall = Group(Cube, {.43f,.48f,.49f});
    auto* Roof = Group(Cube, {.13f,.19f,.26f});
    auto* Window = Group(Cube, {.028f,.08f,.13f});
    for (int X=35; X<=160; X+=33)
    {
        Place(Wall, {double(X),-55,3.8}, {28,19,7.6});
        Place(Window, {double(X),-45.4,3.2}, {23,.35,6.4});
        Place(Roof, {double(X),-55,7.75}, {29.5,20,.4});
        for (int I=-2; I<=2; ++I) Place(Wall, {X+I*4.3,-45,3.25}, {.1,.3,6.5});
    }
    Place(White, {8,-43,6}, {4.5,4.5,12});
    Place(Window, {8,-43,13.2}, {7,7,2.4});
    Place(Roof, {8,-43,14.6}, {8,8,.45});
    Place(White, {8,-43,16.3}, {.16,.16,3.2});
    FRandomStream Random(156);
    UInstancedStaticMeshComponent* Fields[] = {Group(Cube,{.32f,.39f,.12f}), Group(Cube,{.41f,.34f,.13f}),
                      Group(Cube,{.095f,.24f,.105f}), Group(Cube,{.17f,.27f,.068f})};
    auto* Grove = Group(Cone, {.022f,.086f,.055f});
    auto* Leaf = Group(Cone, {.047f,.138f,.053f});
    auto* Trunk = Group(Cube, {.105f,.068f,.042f});
    for (int I=-7; I<=7; ++I) for (int J=-12; J<=12; ++J)
    {
        if (FMath::Abs(J)<=1 && I>=-1 && I<=2) continue;
        const double X=200.*I, Y=88.*J;
        Place(Fields[Random.RandRange(0,3)], {X,Y,-.065}, {199,87,.1});
        if (Random.FRand()>.48f) continue;
        for (int T=0; T<23; ++T)
        {
            const double Height = Random.FRandRange(3.5,12);
            const double Tx = X-98+Random.FRandRange(-6,6), Ty = Y-42+T*3.8;
            Place(Trunk, {Tx,Ty,Height*.17}, {.32,.32,Height*.34});
            auto* Foliage = T%3 ? Grove : Leaf;
            Place(Foliage, {Tx,Ty,Height*.48}, {Height*.61,Height*.61,Height*.70});
            Place(Foliage, {Tx,Ty,Height*.69}, {Height*.43,Height*.43,Height*.68});
        }
    }

    // Concentric ridges outside the airport, with a continuous silhouette at the seam.
    auto* Ridge = NewObject<UProceduralMeshComponent>(Ground);
    Ground->AddInstanceComponent(Ridge);
    Ridge->SetupAttachment(Root);
    Ridge->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Ridge->RegisterComponent();
    constexpr int Segments = 512;
    for (int Layer=0; Layer<3; ++Layer)
    {
        TArray<FVector> P, N;
        TArray<int32> I;
        for (int Row=0; Row<=12; ++Row) for (int J=0; J<Segments; ++J)
        {
            const double Angle = 2*UE_DOUBLE_PI*J/Segments;
            const double X=FMath::Cos(Angle), Y=FMath::Sin(Angle);
            const double R = 1100 + 1080*Layer + Row*78;
            const FVector2D V = FVector2D(X,Y) * (4+Layer) + FVector2D(21*Layer,Row*.034);
            const double Peak = (78+Layer*115)*(1 + .68*FMath::PerlinNoise2D(V) +
                .38*FMath::PerlinNoise2D(V*3) + .13*FMath::PerlinNoise2D(V*10));
            const double Z = Peak*FMath::Sin(Row*UE_DOUBLE_PI/12) - 5;
            P.Add(100*FVector(R*X,R*Y,Z));
            N.Add(FVector::ZeroVector);
            if (Row==12) continue;
            const int A=Row*Segments+J, B=Row*Segments+(J+1)%Segments;
            I.Append({A,B,A+Segments,B,B+Segments,A+Segments});
        }
        for (int J=0; J<I.Num(); J+=3)
        {
            const auto A=I[J], B=I[J+1], C=I[J+2];
            const FVector Normal = FVector::CrossProduct(P[C]-P[A],P[B]-P[A]).GetSafeNormal();
            N[A]+=Normal; N[B]+=Normal; N[C]+=Normal;
        }
        for (auto& V : N) V.Normalize();
        Ridge->CreateMeshSection(Layer,P,I,N,{},{},{},false);
        auto* Paint = UMaterialInstanceDynamic::Create(Base,Ridge);
        Paint->SetVectorParameterValue(TEXT("Color"), FLinearColor(.025f,.075f,.06f+.04f*Layer));
        Ridge->SetMaterial(Layer,Paint);
    }
}
