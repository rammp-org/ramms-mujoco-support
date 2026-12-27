// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "RammsRobotReplay.generated.h"

class ACameraActor;
class AMjArticulation;
class UInstancedStaticMeshComponent;
class UMaterialInterface;
class UStaticMesh;
class UTextRenderComponent;

/** A piece of a recorded robot's ground: a flat top of any convex outline, its sides straight down to Bottom, and what it is drawn in. */
struct FRammsReplayGround
{
	TArray<FVector> Top; // counterclockwise in MuJoCo's axes, seen from above (cm, Unreal's axes)
	double			Bottom = 0.0;
	FLinearColor	Color = FLinearColor::Gray;
};

/** One recorded robot: where each of its bodies was, frame by frame. */
struct FRammsReplayRobot
{
	FString					   Label;
	int32					   Frames = 0;
	int64					   First = 0; // of its numbers in the recording's
	TArray<FRammsReplayGround> Ground;
};

/**
 * What a simulation outside Unreal recorded of many robots of one kind (mujoco/robot_host/recording.py in ramms-sim writes it):
 *
 *   "RRPL"  uint32 version (1)  uint32 length  a JSON header of that length  float32 numbers, little-endian
 *
 * The header has "bodies" (their names in the robot's model, without its prefix), "fps", and "robots": for each its "label", its
 * "frames", and its "ground" (pieces of it, each a "top" of corners x y z, a "bottom" z, and a "color"; m). The numbers are, robot by robot
 * and frame by frame, seven a body: x y z (m) and w x y z, as MuJoCo has them (xpos, xquat).
 */
struct RAMMSMUJOCOSUPPORT_API FRammsReplayRecording
{
	/** Takes a file's bytes. False, with why, where they are not a whole recording. */
	bool Parse(TArray<uint8>&& Bytes, FString& OutWhy);

	/** The longest robot's time (s). */
	double Seconds() const;
	/** Where a body of a robot was (cm, Unreal's axes), between its frames; past the last, there. */
	FTransform Pose(int32 Robot, int32 Body, double Time) const;

	TArray<FString>			  Bodies;
	double					  Fps = 30.0;
	TArray<FRammsReplayRobot> Robots;

private:
	TArray<float> Numbers;
};

/**
 * Many recorded robots at once, each on ground of its own, side by side: hundreds of curb crossings of a bench, say, played together.
 *
 * It takes its looks from a robot of the same kind in the level: every visible static mesh of that one, by the body it is on, is drawn
 * once a recorded robot as an instance (skeletal and generated meshes are not). Nothing is simulated, so a hundred cost what drawing
 * them does.
 *
 * In a level that is playing with that robot:
 *
 *     ramms.RobotReplay <file> [speed]      ramms.RobotReplay.Speed <x>      ramms.RobotReplay.Time <s>      ramms.RobotReplay.Stop
 *
 * or from a Blueprint, PlayFile.
 */
UCLASS()
class RAMMSMUJOCOSUPPORT_API ARammsRobotReplay : public AActor
{
	GENERATED_BODY()

public:
	ARammsRobotReplay();

	/** Plays a recording beside the level's robot, in place of the one before. Null, and why in the log, where it cannot be. */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Replay", meta = (WorldContext = "WorldContext"))
	static ARammsRobotReplay* PlayFile(const UObject* WorldContext, const FString& Path, float PlaySpeed = 1.0f);

	/** The file and the speed that ramms.RobotReplay's words name: a path with spaces comes in several, in quotes or not. */
	static void ReadCommand(const TArray<FString>& Words, FString& OutPath, float& OutSpeed);

	/** Makes the robots of a recording, looking as Source does (null: the level's robot that has its bodies). */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Replay")
	bool Load(const FString& Path, AMjArticulation* Source, FString& OutWhy);

	/** Shows them as they were at a time (s) of the recording. */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Replay")
	void SetTime(float Seconds);

	UFUNCTION(BlueprintPure, Category = "Ramms|Replay")
	float GetTime() const { return static_cast<float>(Time); }

	/** How long the recording is (s). */
	UFUNCTION(BlueprintPure, Category = "Ramms|Replay")
	float GetSeconds() const { return static_cast<float>(Recording.Seconds()); }

	UFUNCTION(BlueprintPure, Category = "Ramms|Replay")
	int32 GetRobotCount() const { return Recording.Robots.Num(); }

	/** The player sees them all from over their near corner, and again as before with false. */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Replay")
	void SetViewed(bool bView);

	virtual void Tick(float DeltaSeconds) override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

	/** Times as fast as it was; 0: it stands still. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ramms|Replay")
	float Speed = 1.0f;

	/** From the beginning again, LoopPauseSeconds after the longest has ended. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ramms|Replay")
	bool bLoop = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ramms|Replay")
	float LoopPauseSeconds = 1.5f;

	/** From one robot to the next (cm): along the way they go, and beside it. Read by Load. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ramms|Replay")
	FVector2D Spacing = FVector2D(620.0, 280.0);

	/** How many are side by side; 0: as many as makes about a square of ground. Read by Load. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ramms|Replay")
	int32 Columns = 0;

	/** Each robot's label over it, turned to the viewer. Read by Load. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ramms|Replay")
	bool bLabels = true;

private:
	/** The parts that look the same, on all robots: one component, an instance a part a robot. */
	struct FLook
	{
		TWeakObjectPtr<UInstancedStaticMeshComponent> Instances;
		struct FPart
		{
			int32	   Body = 0;
			FTransform OnBody;
		};
		TArray<FPart>	   Parts;
		TArray<FTransform> Now; // robot by robot, part by part
	};

	void Clear();
	/** Where a robot's place is, from the actor's own. */
	FTransform					   Lane(int32 Robot) const;
	UInstancedStaticMeshComponent* AddInstances(UStaticMesh* Mesh, const TArray<UMaterialInterface*>& Materials, bool bShadow);
	void						   AddGround();
	void						   Show();

	FRammsReplayRecording Recording;
	TArray<FLook>		  Looks;
	int32				  Beside = 1; // robots in a row
	double				  Time = 0.0, Shown = -1.0;

	UPROPERTY(Transient)
	TArray<TObjectPtr<UActorComponent>> Made;

	UPROPERTY(Transient)
	TArray<TObjectPtr<UTextRenderComponent>> Labels;

	UPROPERTY(Transient)
	TObjectPtr<ACameraActor> Camera;

	TWeakObjectPtr<AActor>				  ViewedBefore;
	TWeakObjectPtr<const AMjArticulation> LooksOf;
};
