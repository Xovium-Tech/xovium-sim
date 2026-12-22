#include "XoviumViewMode.h"
#include "xovium/terrain_frame.hpp"

#include "Engine/Texture2D.h"
#include "HAL/FileManager.h"
#include "ImageCore.h"
#include "ImageUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/MemoryReader.h"

namespace
{
UTexture2D* ReadImagery(FMemoryReader& Reader, int32 Side)
{
    if (Side != 1 && Side != 2 && Side != 4) return nullptr;
    constexpr int32 Size = 256;
    const int32 Width = Size * Side;
    TArray<FColor> Atlas;
    Atlas.SetNumUninitialized(Width * Width);
    for (int32 Row = 0; Row < Side; ++Row)
    {
        for (int32 Col = 0; Col < Side; ++Col)
        {
            uint32 Count = 0;
            Reader << Count;
            if (Reader.IsError() || Count == 0 || Count > 1024*1024 || Count > Reader.TotalSize()-Reader.Tell())
                return nullptr;
            TArray<uint8> Encoded;
            Encoded.SetNumUninitialized(Count);
            Reader.Serialize(Encoded.GetData(), Count);
            FImage Image;
            if (!FImageUtils::DecompressImage(Encoded.GetData(), Count, Image) ||
                Image.SizeX != Size || Image.SizeY != Size || Image.NumSlices != 1) return nullptr;
            Image.ChangeFormat(ERawImageFormat::BGRA8, EGammaSpace::sRGB);
            for (int32 Y = 0; Y < Size; ++Y)
                FMemory::Memcpy(Atlas.GetData() + (Row*Size+Y)*Width + Col*Size,
                                Image.AsBGRA8().GetData()+Y*Size, Size*sizeof(FColor));
        }
    }
    UTexture2D* Texture = UTexture2D::CreateTransient(Width, Width, PF_B8G8R8A8);
    if (!Texture) return nullptr;
    Texture->SRGB = true;
    Texture->NeverStream = true;
    Texture->AddressX = TA_Clamp;
    Texture->AddressY = TA_Clamp;
    auto& Bulk = Texture->GetPlatformData()->Mips[0].BulkData;
    FMemory::Memcpy(Bulk.Lock(LOCK_READ_WRITE), Atlas.GetData(), Atlas.Num()*sizeof(FColor));
    Bulk.Unlock();
    Texture->UpdateResource();
    return Texture;
}
}

bool AXoviumViewMode::LoadTile(const FString& Name)
{
    using namespace xovium::view;
    constexpr int32 S = tile_side;
    TArray<uint8> Bytes;
    if (!FFileHelper::LoadFileToArray(Bytes, *(TerrainDirectory / (Name+TEXT(".xvt"))))) return false;
    FMemoryReader Reader(Bytes);
    TileHeader Header{};
    Reader.Serialize(&Header, sizeof(Header));
    if (Header.version != tile_version || FString::Printf(TEXT("%d_%d"),Header.x,Header.y) != Name)
        return false;
    double North[S], East[S];
    TArray<float> Up;
    Up.SetNumUninitialized(S*S);
    Reader.Serialize(North, sizeof(North));
    Reader.Serialize(East, sizeof(East));
    Reader.Serialize(Up.GetData(), Up.Num()*sizeof(float));
    if (Reader.IsError()) return false;
    auto* Texture = ReadImagery(Reader, Header.image_side);
    auto* Base = LoadObject<UMaterialInterface>(nullptr, Texture ?
        TEXT("/Game/M_Terrain.M_Terrain") : TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
    if (!Base) return false;
    if (Header.image_side < 4) TerrainPacketSizes.Add(Name, Bytes.Num());
    else TerrainPacketSizes.Remove(Name);
    if (auto* Existing = TerrainTiles.Find(Name))
    {
        if (!Texture) return false;
        auto* Paint = UMaterialInstanceDynamic::Create(Base, Existing->Get());
        Paint->SetTextureParameterValue(TEXT("TerrainTexture"), Texture);
        (*Existing)->SetMaterial(0, Paint);
        UE_LOG(LogTemp, Display, TEXT("XOVIUM_TERRAIN_TEXTURE %s texture=%d"), *Name, Texture->GetSizeX());
        return true;
    }

    // Display the core's grid verbatim. NE--SW diagonal, UE clockwise winding.
    TArray<FVector> P, N;
    TArray<FVector2D> UV;
    TArray<int32> I;
    P.Reserve(S*S);
    UV.Reserve(S*S);
    I.Reserve(6*(S-1)*(S-1));
    for (int32 Y=0; Y<S; ++Y)
    {
        for (int32 X=0; X<S; ++X)
        {
            const int32 A=Y*S+X;
            if (!FMath::IsFinite(North[Y]) || !FMath::IsFinite(East[X]) || !FMath::IsFinite(Up[A])) return false;
            P.Emplace(100*North[Y], 100*East[X], 100.*Up[A]);
            UV.Emplace(double(X)/(S-1), double(Y)/(S-1));
            if (Y+1<S && X+1<S)
            {
                I.Add(A); I.Add(A+S); I.Add(A+1);
                I.Add(A+1); I.Add(A+S); I.Add(A+S+1);
            }
        }
    }
    // Smooth normals for shading only.
    N.Reserve(S*S);
    for (int32 V=0; V<S*S; ++V)
    {
        const FVector EastTangent = P[V%S==S-1 ? V : V+1] - P[V%S==0 ? V : V-1];
        const FVector SouthTangent = P[V>=S*(S-1) ? V : V+S] - P[V<S ? V : V-S];
        N.Add(FVector::CrossProduct(EastTangent, SouthTangent).GetSafeNormal());
    }
    auto* Mesh = NewObject<UProceduralMeshComponent>(LandscapeRoot);
    LandscapeRoot->AddInstanceComponent(Mesh);
    Mesh->SetupAttachment(LandscapeRoot->GetRootComponent());
    Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Mesh->SetGenerateOverlapEvents(false);
    Mesh->SetCanEverAffectNavigation(false);
    Mesh->RegisterComponent();
    Mesh->CreateMeshSection(0, P, I, N, UV, {}, {}, false);
    auto* Paint = UMaterialInstanceDynamic::Create(Base, Mesh);
    if (Texture) Paint->SetTextureParameterValue(TEXT("TerrainTexture"), Texture);
    else Paint->SetVectorParameterValue(TEXT("Color"), FLinearColor(.15f,.23f,.10f));
    Mesh->SetMaterial(0, Paint);
    TerrainTiles.Add(Name, Mesh);
    UE_LOG(LogTemp, Display, TEXT("XOVIUM_TERRAIN_TILE %s texture=%d"), *Name, Texture ? Texture->GetSizeX() : 0);
    return true;
}

void AXoviumViewMode::RefreshTerrain()
{
    const double Now = FPlatformTime::Seconds();
    if (Now >= NextTerrainPoll)
    {
        NextTerrainPoll = Now + .1;
        TArray<FString> Lines;
        const FString IndexFile = TerrainDirectory / TEXT("index");
        if (FPaths::FileExists(IndexFile) && FFileHelper::LoadFileToStringArray(Lines, *IndexFile) &&
            Lines.Num() >= 2 && Lines.Num() <= 50 && Lines[0] == TEXT("XVT1"))
        {
            Lines.RemoveAt(0);
            for (const auto& Key : Lines)
            {
                FString X, Y;
                if (!Key.Split(TEXT("_"), &X, &Y) || !X.IsNumeric() || !Y.IsNumeric()) return;
            }
            TerrainIndex = MoveTemp(Lines);
            for (auto It=TerrainTiles.CreateIterator(); It; ++It)
            {
                if (!TerrainIndex.Contains(It.Key()))
                {
                    TerrainPacketSizes.Remove(It.Key());
                    ReadyImages.Remove(It.Key());
                    It.Value()->DestroyComponent();
                    It.RemoveCurrent();
                }
            }
            // Atomically replaced packets can add a missing base texture or
            // refine the tile under the aircraft without a change of position.
            for (const auto& Packet : TerrainPacketSizes)
            {
                const int64 Size = IFileManager::Get().FileSize(*(TerrainDirectory / (Packet.Key+TEXT(".xvt"))));
                if (Size > 0 && Size != Packet.Value) ReadyImages.Add(Packet.Key);
            }
        }
    }
    // At most one mesh upload per frame, starting under the aircraft.
    for (const auto& Key : TerrainIndex)
    {
        if (TerrainTiles.Contains(Key))
        {
            if (!ReadyImages.Remove(Key)) continue;
            LoadTile(Key);
            break;
        }
        if (LoadTile(Key) && TerrainIndex.Num() == TerrainTiles.Num())
            UE_LOG(LogTemp, Display, TEXT("XOVIUM_TERRAIN_READY center=%s tiles=%d"),
                   *TerrainIndex[0], TerrainTiles.Num());
        break;
    }
}
