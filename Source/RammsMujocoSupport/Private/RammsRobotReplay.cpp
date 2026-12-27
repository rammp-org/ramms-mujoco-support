// Copyright Epic Games, Inc. All Rights Reserved.

#include "RammsRobotReplay.h"

#include "Async/ParallelFor.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/TextRenderComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "MuJoCo/Core/AMjManager.h"
#include "MuJoCo/Core/MjArticulation.h"
#include "MuJoCo/Core/MjPhysicsEngine.h"
#include "MuJoCo/Elements/MjBody.h"
#include "MuJoCo/Utils/URLabAxisConv.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

#include <mujoco/mujoco.h>

DEFINE_LOG_CATEGORY_STATIC(LogRammsRobotReplay, Log, All);

namespace
{
	constexpr int32 NumbersABody = 7;

	/** N numbers of the header, a list of them. */
	bool ReadNumbers(const TSharedPtr<FJsonValue>& V, int32 N, double* Out)
	{
		const TArray<TSharedPtr<FJsonValue>>* A = nullptr;
		if (!V.IsValid() || !V->TryGetArray(A) || A->Num() != N)
		{
			return false;
		}
		for (int32 i = 0; i < N; ++i)
		{
			if (!(*A)[i]->TryGetNumber(Out[i]) || !FMath::IsFinite(Out[i]))
			{
				return false;
			}
		}
		return true;
	}

	FTransform PoseOf(const double Pos[3], const double Quat[4])
	{
		FQuat Q = URLabAxisConv::MjQuatToUe(Quat);
		Q.Normalize();
		return FTransform(Q, URLabAxisConv::MjPositionToUe(Pos));
	}
} // namespace

bool FRammsReplayRecording::Parse(TArray<uint8>&& Bytes, FString& OutWhy)
{
	*this = FRammsReplayRecording();
	uint32 Head[2] = {}; // version, the header's length
	if (Bytes.Num() < 12 || FMemory::Memcmp(Bytes.GetData(), "RRPL", 4) != 0)
	{
		OutWhy = TEXT("it is not a robot recording");
		return false;
	}
	FMemory::Memcpy(Head, Bytes.GetData() + 4, sizeof(Head));
	if (Head[0] != 1)
	{
		OutWhy = FString::Printf(TEXT("it is version %u of a robot recording, and this reads 1"), Head[0]);
		return false;
	}
	const int64 Data = 12 + static_cast<int64>(Head[1]);
	if (Data > Bytes.Num())
	{
		OutWhy = TEXT("it is cut short in its header");
		return false;
	}
	const FUTF8ToTCHAR		Text(reinterpret_cast<const ANSICHAR*>(Bytes.GetData() + 12), static_cast<int32>(Head[1]));
	TSharedPtr<FJsonObject> Header;
	if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(FString(Text.Length(), Text.Get())), Header) || !Header.IsValid()
		|| !Header->TryGetStringArrayField(TEXT("bodies"), Bodies) || Bodies.IsEmpty() || !Header->TryGetNumberField(TEXT("fps"), Fps) || !(Fps > 0.0))
	{
		OutWhy = TEXT("its header does not say what bodies it has, and how many frames a second");
		return false;
	}
	const TArray<TSharedPtr<FJsonValue>>* All = nullptr;
	int64								  At = 0;
	if (Header->TryGetArrayField(TEXT("robots"), All))
	{
		for (const TSharedPtr<FJsonValue>& V : *All)
		{
			const TSharedPtr<FJsonObject>* O = nullptr;
			FRammsReplayRobot&			   R = Robots.AddDefaulted_GetRef();
			if (!V->TryGetObject(O) || !(*O)->TryGetNumberField(TEXT("frames"), R.Frames) || R.Frames < 1)
			{
				OutWhy = FString::Printf(TEXT("robot %d of its header has no frames"), Robots.Num() - 1);
				return false;
			}
			(*O)->TryGetStringField(TEXT("label"), R.Label);
			R.First = At;
			At += static_cast<int64>(R.Frames) * Bodies.Num() * NumbersABody;
			if (At > (Bytes.Num() - Data) / static_cast<int64>(sizeof(float)))
			{
				OutWhy = FString::Printf(TEXT("it is cut short: robot %d of it is not all there"), Robots.Num() - 1);
				return false;
			}
			const TArray<TSharedPtr<FJsonValue>>* Ground = nullptr;
			if ((*O)->TryGetArrayField(TEXT("ground"), Ground))
			{
				for (const TSharedPtr<FJsonValue>& V2 : *Ground)
				{
					const TSharedPtr<FJsonObject>*		  Piece = nullptr;
					const TArray<TSharedPtr<FJsonValue>>* Top = nullptr;
					FRammsReplayGround&					  G = R.Ground.AddDefaulted_GetRef();
					double								  Color[3] = { 0.5, 0.5, 0.5 };
					bool								  bRead = V2->TryGetObject(Piece) && (*Piece)->TryGetArrayField(TEXT("top"), Top) && Top->Num() >= 3
						&& (*Piece)->TryGetNumberField(TEXT("bottom"), G.Bottom);
					for (int32 i = 0; bRead && i < Top->Num(); ++i)
					{
						double P[3];
						bRead = ReadNumbers((*Top)[i], 3, P);
						G.Top.Add(URLabAxisConv::MjPositionToUe(P));
					}
					if (!bRead)
					{
						OutWhy = FString::Printf(TEXT("the ground of robot %d of its header is not to be read"), Robots.Num() - 1);
						return false;
					}
					ReadNumbers((*Piece)->TryGetField(TEXT("color")), 3, Color);
					G.Bottom *= 100.0;
					G.Color = FLinearColor(static_cast<float>(Color[0]), static_cast<float>(Color[1]), static_cast<float>(Color[2]));
				}
			}
		}
	}
	if (Robots.IsEmpty())
	{
		OutWhy = TEXT("it has no robots");
		return false;
	}
	if (Bytes.Num() - Data != At * static_cast<int64>(sizeof(float)))
	{
		OutWhy = FString::Printf(TEXT("it has %lld bytes of poses, and its header %lld"), Bytes.Num() - Data, At * static_cast<int64>(sizeof(float)));
		return false;
	}
	Numbers.SetNumUninitialized(IntCastChecked<int32>(At));
	FMemory::Memcpy(Numbers.GetData(), Bytes.GetData() + Data, At * sizeof(float));
	Bytes.Empty();
	for (const float N : Numbers)
	{
		if (!FMath::IsFinite(N))
		{
			Numbers.Empty();
			OutWhy = TEXT("a pose of it is no number");
			return false;
		}
	}
	return true;
}

double FRammsReplayRecording::Seconds() const
{
	int32 Most = 1;
	for (const FRammsReplayRobot& R : Robots)
	{
		Most = FMath::Max(Most, R.Frames);
	}
	return (Most - 1) / Fps;
}

FTransform FRammsReplayRecording::Pose(int32 Robot, int32 Body, double Time) const
{
	const FRammsReplayRobot& R = Robots[Robot];
	const double			 At = FMath::Clamp(Time * Fps, 0.0, static_cast<double>(R.Frames - 1));
	const int32				 A = FMath::Min(static_cast<int32>(At), R.Frames - 1), B = FMath::Min(A + 1, R.Frames - 1);
	const auto				 Of = [&](int32 Frame) {
		  const float* N = Numbers.GetData() + R.First + (static_cast<int64>(Frame) * Bodies.Num() + Body) * NumbersABody;
		  const double Pos[3] = { N[0], N[1], N[2] }, Quat[4] = { N[3], N[4], N[5], N[6] };
		  return PoseOf(Pos, Quat);
	};
	const FTransform From = Of(A);
	if (A == B || At == A)
	{
		return From;
	}
	const FTransform To = Of(B);
	return FTransform(FQuat::Slerp(From.GetRotation(), To.GetRotation(), At - A), FMath::Lerp(From.GetLocation(), To.GetLocation(), At - A));
}

ARammsRobotReplay::ARammsRobotReplay()
{
	PrimaryActorTick.bCanEverTick = true;
	RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	RootComponent->SetMobility(EComponentMobility::Movable);
}

void ARammsRobotReplay::Clear()
{
	for (UActorComponent* C : Made)
	{
		if (C)
		{
			C->DestroyComponent();
		}
	}
	Made.Reset();
	Labels.Reset();
	Looks.Reset();
	Recording = FRammsReplayRecording();
	Time = 0.0;
	Shown = -1.0;
}

FTransform ARammsRobotReplay::Lane(int32 Robot) const
{
	return FTransform(FVector((Robot / Beside) * Spacing.X, (Robot % Beside - 0.5 * (Beside - 1)) * Spacing.Y, 0.0));
}

UInstancedStaticMeshComponent* ARammsRobotReplay::AddInstances(UStaticMesh* Mesh, const TArray<UMaterialInterface*>& Materials, bool bShadow)
{
	UInstancedStaticMeshComponent* C = NewObject<UInstancedStaticMeshComponent>(this);
	C->SetMobility(EComponentMobility::Movable);
	C->SetStaticMesh(Mesh);
	for (int32 i = 0; i < Materials.Num(); ++i)
	{
		C->SetMaterial(i, Materials[i]);
	}
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	C->SetCastShadow(bShadow);
	C->SetCanEverAffectNavigation(false);
	C->SetupAttachment(RootComponent);
	C->RegisterComponent();
	Made.Add(C);
	return C;
}

bool ARammsRobotReplay::Load(const FString& Path, AMjArticulation* Source, FString& OutWhy)
{
	Clear();
	const int64 Size = IFileManager::Get().FileSize(*Path);
	if (Size < 0 || Size > MAX_int32)
	{
		OutWhy = Size < 0 ? TEXT("there is no such file") : TEXT("it is over 2 GB, which is more than is read at once: record fewer robots");
		return false;
	}
	TArray<uint8> Bytes;
	if (!FFileHelper::LoadFileToArray(Bytes, *Path))
	{
		OutWhy = TEXT("it cannot be read");
		return false;
	}
	FRammsReplayRecording Read;
	if (!Read.Parse(MoveTemp(Bytes), OutWhy))
	{
		return false;
	}

	// The robot of the level that has the most of its bodies, by their names in the compiled model.
	const UMjPhysicsEngine* Engine = AAMjManager::ResolveEngine(this);
	const mjModel*			Model = Engine ? Engine->GetModel() : nullptr;
	if (!Model)
	{
		OutWhy = TEXT("no MuJoCo robot is playing in this level to take the looks of");
		return false;
	}
	TMap<FString, int32> BodyAt;
	for (int32 b = 0; b < Read.Bodies.Num(); ++b)
	{
		BodyAt.Add(Read.Bodies[b], b);
	}
	const auto Matched = [&](const AMjArticulation& Robot) {
		TMap<const UMjBody*, int32> Out;
		const FString				Prefix = Robot.GetCompiledPrefix();
		for (const UMjBody* Body : Robot.GetBodies())
		{
			const TOptional<int32> Id = Body ? Body->GetBoundId() : TOptional<int32>();
			const char*			   Name = Id.IsSet() && Id.GetValue() < Model->nbody ? mj_id2name(Model, mjOBJ_BODY, Id.GetValue()) : nullptr;
			FString				   Own = Name ? FString(UTF8_TO_TCHAR(Name)) : FString();
			Own.RemoveFromStart(Prefix, ESearchCase::CaseSensitive);
			if (const int32* At = BodyAt.Find(Own); At && !Own.IsEmpty())
			{
				Out.Add(Body, *At);
			}
		}
		return Out;
	};
	TMap<const UMjBody*, int32> Bodies;
	if (Source)
	{
		Bodies = Matched(*Source);
	}
	else
	{
		for (TActorIterator<AMjArticulation> It(GetWorld()); It; ++It)
		{
			TMap<const UMjBody*, int32> Its = Matched(**It);
			if (Its.Num() > Bodies.Num())
			{
				Bodies = MoveTemp(Its);
				Source = *It;
			}
		}
	}
	if (Bodies.Num() < (Read.Bodies.Num() + 1) / 2)
	{
		OutWhy = FString::Printf(TEXT("no robot of its kind is playing in this level: %s has %d of its %d bodies"), Source ? *Source->GetName() : TEXT("none"),
			Bodies.Num(), Read.Bodies.Num());
		return false;
	}
	Recording = MoveTemp(Read);
	LooksOf = Source;
	const int32 N = Recording.Robots.Num();
	Beside = Columns > 0 ? FMath::Min(Columns, N) : FMath::Clamp(FMath::RoundToInt32(FMath::Sqrt(N * Spacing.X / Spacing.Y)), 1, N);

	// What it looks like: each mesh that is seen, by the body it is on. Those of one mesh in the same materials are drawn as one.
	TInlineComponentArray<UStaticMeshComponent*> Seen(Source);
	int32										 Parts = 0;
	TArray<TArray<UMaterialInterface*>>			 Materials;
	for (UStaticMeshComponent* Part : Seen)
	{
		// (Not what only a camera of the simulation sees: URLab's copy of the robot in one color a body, for segmentation.)
		if (!Part || !Part->GetStaticMesh() || !Part->IsVisible() || Part->bVisibleInSceneCaptureOnly || Part->IsA<UInstancedStaticMeshComponent>())
		{
			continue;
		}
		const UMjBody* Body = nullptr;
		for (const USceneComponent* P = Part->GetAttachParent(); P && !Body; P = P->GetAttachParent())
		{
			Body = Cast<UMjBody>(P);
		}
		const int32* At = Body ? Bodies.Find(Body) : nullptr;
		if (!At)
		{
			continue;
		}
		const TArray<UMaterialInterface*> In = Part->GetMaterials();
		int32							  L = 0;
		while (L < Looks.Num() && !(Looks[L].Instances->GetStaticMesh() == Part->GetStaticMesh() && Looks[L].Instances->CastShadow == Part->CastShadow && Materials[L] == In))
		{
			++L;
		}
		if (L == Looks.Num())
		{
			Looks.AddDefaulted_GetRef().Instances = AddInstances(Part->GetStaticMesh(), In, Part->CastShadow);
			Materials.Add(In);
		}
		Looks[L].Parts.Add({ *At, Part->GetComponentTransform().GetRelativeTransform(Body->GetComponentTransform()) });
		++Parts;
	}
	if (Parts == 0)
	{
		OutWhy = FString::Printf(TEXT("no static mesh of %s is to be seen, to take the looks of"), *Source->GetName());
		Clear();
		return false;
	}
	for (FLook& L : Looks)
	{
		L.Now.SetNum(N * L.Parts.Num());
		L.Instances->AddInstances(L.Now, /*bShouldReturnIndices=*/false);
	}

	AddGround();
	for (int32 r = 0; r < N; ++r)
	{
		if (bLabels && !Recording.Robots[r].Label.IsEmpty())
		{
			UTextRenderComponent* Label = NewObject<UTextRenderComponent>(this);
			Label->SetText(FText::FromString(Recording.Robots[r].Label));
			Label->SetHorizontalAlignment(EHTA_Center);
			Label->SetWorldSize(24.0f);
			Label->SetTextRenderColor(FColor::White);
			Label->SetupAttachment(RootComponent);
			Label->RegisterComponent();
			Label->SetRelativeLocation(Lane(r).TransformPosition(FVector(0.0, 0.0, 180.0)));
			Made.Add(Label);
			Labels.Add(Label);
		}
	}
	Show();
	UE_LOG(LogRammsRobotReplay, Display, TEXT("%s: %d robots, %.1f s, looking as %s does: %d parts, %d meshes"), *Path, N, Recording.Seconds(), *Source->GetName(), Parts,
		Looks.Num());
	return true;
}

/** What each of them is on, a section a color: tops, and sides down to their bottoms. */
void ARammsRobotReplay::AddGround()
{
	struct FSection
	{
		TArray<FVector> Vertices, Normals;
		TArray<int32>	Triangles;
	};
	TMap<FLinearColor, FSection> Sections;
	for (int32 r = 0; r < Recording.Robots.Num(); ++r)
	{
		const FTransform Offset = Lane(r);
		for (const FRammsReplayGround& G : Recording.Robots[r].Ground)
		{
			FSection&  S = Sections.FindOrAdd(G.Color);
			const auto Face = [&](TConstArrayView<FVector> Corners, const FVector& Normal) {
				const int32 First = S.Vertices.Num();
				for (const FVector& C : Corners)
				{
					S.Vertices.Add(Offset.TransformPosition(C));
					S.Normals.Add(Normal);
				}
				for (int32 i = 1; i + 1 < Corners.Num(); ++i)
				{
					S.Triangles.Append({ First, First + i, First + i + 1 });
				}
			};
			const FVector Up = FVector::CrossProduct(G.Top[2] - G.Top[0], G.Top[1] - G.Top[0]).GetSafeNormal();
			Face(G.Top, Up);
			for (int32 i = 0; i < G.Top.Num(); ++i)
			{
				const FVector A = G.Top[i], B = G.Top[(i + 1) % G.Top.Num()];
				Face({ FVector(A.X, A.Y, G.Bottom), FVector(B.X, B.Y, G.Bottom), B, A }, FVector::CrossProduct(FVector::UpVector, B - A).GetSafeNormal());
			}
		}
	}
	UMaterialInterface* Plain = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	if (Sections.IsEmpty() || !Plain)
	{
		return;
	}
	UProceduralMeshComponent* Mesh = NewObject<UProceduralMeshComponent>(this);
	Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Mesh->SetCanEverAffectNavigation(false);
	Mesh->SetupAttachment(RootComponent);
	Mesh->RegisterComponent();
	Made.Add(Mesh);
	int32 k = 0;
	for (const TPair<FLinearColor, FSection>& S : Sections)
	{
		UMaterialInstanceDynamic* Dyed = UMaterialInstanceDynamic::Create(Plain, this);
		Dyed->SetVectorParameterValue(TEXT("Color"), S.Key);
		Mesh->CreateMeshSection(k, S.Value.Vertices, S.Value.Triangles, S.Value.Normals, TArray<FVector2D>(), TArray<FColor>(), TArray<FProcMeshTangent>(), false);
		Mesh->SetMaterial(k++, Dyed);
	}
}

void ARammsRobotReplay::Show()
{
	const int32	 N = Recording.Robots.Num(), B = Recording.Bodies.Num();
	const double Now = FMath::Min(Time, Recording.Seconds()); // (past the end nothing moves)
	if (N == 0 || Shown == Now)
	{
		return;
	}
	Shown = Now;
	TArray<FTransform> At; // every body of every robot
	At.SetNum(N * B);
	ParallelFor(N, [&](int32 r) {
		const FTransform L = Lane(r);
		for (int32 b = 0; b < B; ++b)
		{
			At[r * B + b] = Recording.Pose(r, b, Now) * L;
		}
	});
	ParallelFor(Looks.Num(), [&](int32 k) {
		FLook& L = Looks[k];
		for (int32 r = 0, i = 0; r < N; ++r)
		{
			for (const FLook::FPart& P : L.Parts)
			{
				L.Now[i++] = P.OnBody * At[r * B + P.Body];
			}
		}
	});
	for (FLook& L : Looks)
	{
		if (UInstancedStaticMeshComponent* C = L.Instances.Get())
		{
			C->BatchUpdateInstancesTransforms(0, L.Now, /*bWorldSpace=*/false, /*bMarkRenderStateDirty=*/false, /*bTeleport=*/false);
		}
	}
}

void ARammsRobotReplay::SetTime(float Seconds)
{
	Time = FMath::Clamp(static_cast<double>(Seconds), 0.0, Recording.Seconds() + LoopPauseSeconds);
	Show();
}

void ARammsRobotReplay::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (Recording.Robots.IsEmpty())
	{
		return;
	}
	const double End = Recording.Seconds() + LoopPauseSeconds;
	Time += static_cast<double>(DeltaSeconds) * Speed;
	Time = Time > End ? (bLoop ? 0.0 : End) : FMath::Max(0.0, Time);
	Show();
	const APlayerController* Player = GetWorld()->GetFirstPlayerController();
	if (Player && Player->PlayerCameraManager)
	{
		const FVector Eye = Player->PlayerCameraManager->GetCameraLocation();
		for (UTextRenderComponent* Label : Labels)
		{
			Label->SetWorldRotation(FRotator(0.0, (Eye - Label->GetComponentLocation()).Rotation().Yaw, 0.0));
		}
	}
}

void ARammsRobotReplay::SetViewed(bool bView)
{
	APlayerController* Player = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (!Player)
	{
		return;
	}
	if (!bView)
	{
		if (Camera && Player->GetViewTarget() == Camera && ViewedBefore.IsValid())
		{
			Player->SetViewTarget(ViewedBefore.Get());
		}
		if (Camera)
		{
			Camera->Destroy();
			Camera = nullptr;
		}
		return;
	}
	if (!Camera)
	{
		FActorSpawnParameters How;
		How.Owner = this;
		How.ObjectFlags |= RF_Transient;
		Camera = GetWorld()->SpawnActor<ACameraActor>(How);
		if (!Camera)
		{
			return;
		}
		Camera->GetCameraComponent()->SetConstraintAspectRatio(false);
		ViewedBefore = Player->GetViewTarget();
	}
	// From before them and to one side, from above, as near as shows all of them in a view 90 deg wide and 16 by 9.
	const int32	  Rows = FMath::DivideAndRoundUp(FMath::Max(1, Recording.Robots.Num()), Beside);
	const FVector Half(0.5 * Rows * Spacing.X, 0.5 * Beside * Spacing.Y, 0.0), Middle(0.5 * (Rows - 1) * Spacing.X, 0.0, 0.0);
	const FQuat	  Way = FRotator(-32.0, 215.0, 0.0).Quaternion();
	// (Each side of the view lies on a corner: with t the slope of the sides, t EyeX - EyeY is the least of t X - Y over the corners,
	// t EyeX + EyeY that of t X + Y.)
	const double Across = 0.94, Upright = Across * 9.0 / 16.0;
	double		 Side[4];
	for (double& S : Side)
	{
		S = TNumericLimits<double>::Max();
	}
	for (int32 k = 0; k < 8; ++k)
	{
		const FVector C = Way.UnrotateVector(FVector(k & 1 ? Half.X : -Half.X, k & 2 ? Half.Y : -Half.Y, k & 4 ? 200.0 : -40.0));
		Side[0] = FMath::Min(Side[0], Across * C.X - C.Y);
		Side[1] = FMath::Min(Side[1], Across * C.X + C.Y);
		Side[2] = FMath::Min(Side[2], Upright * C.X - C.Z);
		Side[3] = FMath::Min(Side[3], Upright * C.X + C.Z);
	}
	const FVector Eye(FMath::Min((Side[0] + Side[1]) / (2.0 * Across), (Side[2] + Side[3]) / (2.0 * Upright)), 0.5 * (Side[1] - Side[0]), 0.5 * (Side[3] - Side[2]));
	Camera->SetActorTransform(FTransform(Way, Middle + Way.RotateVector(Eye)) * GetActorTransform());
	Player->SetViewTarget(Camera);
}

void ARammsRobotReplay::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	SetViewed(false);
	Clear();
	Super::EndPlay(EndPlayReason);
}

ARammsRobotReplay* ARammsRobotReplay::PlayFile(const UObject* WorldContext, const FString& Path, float PlaySpeed)
{
	UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContext, EGetWorldErrorMode::LogAndReturnNull) : nullptr;
	if (!World || !World->IsGameWorld())
	{
		UE_LOG(LogRammsRobotReplay, Error, TEXT("%s: nothing is playing to show it in"), *Path);
		return nullptr;
	}
	ARammsRobotReplay* Replay = World->SpawnActor<ARammsRobotReplay>();
	FString			   Why;
	if (!Replay || !Replay->Load(Path, nullptr, Why))
	{
		UE_LOG(LogRammsRobotReplay, Error, TEXT("%s: %s"), *Path, *Why);
		if (Replay)
		{
			Replay->Destroy();
		}
		return nullptr;
	}
	// (Only now that there is another: a file that is none leaves what plays.)
	for (TActorIterator<ARammsRobotReplay> It(World); It; ++It)
	{
		if (*It != Replay)
		{
			It->Destroy();
		}
	}
	// Beside the robot it looks as, clear of its street; what the recording has at height 0 is there in the level too.
	const AMjArticulation* Robot = Replay->LooksOf.Get();
	const TArray<UMjBody*> Bodies = Robot ? Robot->GetBodies() : TArray<UMjBody*>();
	const FVector		   At = !Bodies.IsEmpty() && Bodies[0] ? Bodies[0]->GetComponentLocation() : (Robot ? Robot->GetActorLocation() : FVector::ZeroVector);
	Replay->SetActorLocation(FVector(At.X, At.Y + 0.5 * Replay->Beside * Replay->Spacing.Y + 2500.0, 0.0));
	Replay->Speed = PlaySpeed;
	Replay->SetViewed(true);
	return Replay;
}

void ARammsRobotReplay::ReadCommand(const TArray<FString>& Words, FString& OutPath, float& OutSpeed)
{
	// The console parts its words at every space, those of a quoted path too.
	FString Rest = FString::Join(Words, TEXT(" "));
	OutSpeed = 1.0f;
	if (Rest.RemoveFromStart(TEXT("\"")))
	{
		FString Speed;
		if (Rest.Split(TEXT("\""), &OutPath, &Speed))
		{
			Speed.TrimStartAndEndInline();
			OutSpeed = Speed.IsNumeric() ? FCString::Atof(*Speed) : OutSpeed;
		}
		else
		{
			OutPath = Rest;
		}
		return;
	}
	if (Words.Num() > 1 && Words.Last().IsNumeric())
	{
		OutSpeed = FCString::Atof(*Words.Last());
		Rest.LeftChopInline(Words.Last().Len() + 1);
	}
	OutPath = Rest;
}

namespace
{
	ARammsRobotReplay* Playing(UWorld* World)
	{
		// (One that is placed in a level that is being edited is its maker's.)
		if (World && World->IsGameWorld())
		{
			if (TActorIterator<ARammsRobotReplay> It(World); It)
			{
				return *It;
			}
		}
		UE_LOG(LogRammsRobotReplay, Display, TEXT("no robot replay is playing (ramms.RobotReplay <file>)"));
		return nullptr;
	}

	FAutoConsoleCommandWithWorldAndArgs GRobotReplay(TEXT("ramms.RobotReplay"),
		TEXT("ramms.RobotReplay <file> [speed]: many recorded robots at once, looking as the level's robot does (ARammsRobotReplay)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			if (Args.IsEmpty())
			{
				UE_LOG(LogRammsRobotReplay, Display, TEXT("ramms.RobotReplay <file> [speed]"));
				return;
			}
			FString Path;
			float	Speed = 1.0f;
			ARammsRobotReplay::ReadCommand(Args, Path, Speed);
			ARammsRobotReplay::PlayFile(World, Path, Speed);
		}));
	FAutoConsoleCommandWithWorldAndArgs GRobotReplaySpeed(TEXT("ramms.RobotReplay.Speed"), TEXT("ramms.RobotReplay.Speed <x>: times as fast as it was; 0: it stands still."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			if (ARammsRobotReplay* R = Playing(World); R && Args.Num() > 0)
			{
				R->Speed = FCString::Atof(*Args[0]);
			}
		}));
	FAutoConsoleCommandWithWorldAndArgs GRobotReplayTime(TEXT("ramms.RobotReplay.Time"), TEXT("ramms.RobotReplay.Time <s>: to that time of the recording."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			if (ARammsRobotReplay* R = Playing(World); R && Args.Num() > 0)
			{
				R->SetTime(FCString::Atof(*Args[0]));
			}
		}));
	FAutoConsoleCommandWithWorldAndArgs GRobotReplayStop(TEXT("ramms.RobotReplay.Stop"), TEXT("The recorded robots are gone, and the view is as before."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World) {
			if (ARammsRobotReplay* R = Playing(World))
			{
				R->Destroy();
			}
		}));
} // namespace
