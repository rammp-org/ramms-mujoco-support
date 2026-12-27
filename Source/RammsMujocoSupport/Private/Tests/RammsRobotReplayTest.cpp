// Copyright Epic Games, Inc. All Rights Reserved.

// A recording of robots, as a simulation outside Unreal writes one (RammsRobotReplay.h): what is in it is read, poses come between
// frames and in Unreal's axes, and one that is cut short or is none is refused, and says why.

#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"

#include "RammsRobotReplay.h"

#include <limits>

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	TArray<uint8> Recorded(const FString& Header, const TArray<float>& Numbers)
	{
		TArray<uint8>	   Out;
		const FTCHARToUTF8 Text(*Header);
		const uint32	   Head[2] = { 1, static_cast<uint32>(Text.Length()) };
		Out.Append(reinterpret_cast<const uint8*>("RRPL"), 4);
		Out.Append(reinterpret_cast<const uint8*>(Head), sizeof(Head));
		Out.Append(reinterpret_cast<const uint8*>(Text.Get()), Text.Length());
		Out.Append(reinterpret_cast<const uint8*>(Numbers.GetData()), Numbers.Num() * sizeof(float));
		return Out;
	}
} // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsRobotReplayRecording, "Ramms.MuJoCo.RobotReplay.Recording", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsRobotReplayRecording::RunTest(const FString& Parameters)
{
	// Two robots of two bodies, ten frames a second: the first with two frames, the second with one.
	const FString		Header = TEXT("{\"bodies\":[\"base\",\"wheel\"],\"fps\":10,\"robots\":[{\"label\":\"17 crossed\",\"frames\":2,\"ground\":[{\"top\":[[0,0,0.1],[1,0,0.1],"
											"[1,2,0.1]],\"bottom\":-0.2,\"color\":[1,0,0]}]},{\"frames\":1}]}");
	const float			H = FMath::Sqrt(0.5f);
	const TArray<float> Numbers = {
		0, 0, 1, 1, 0, 0, 0, /**/ 1, 2, 3, 1, 0, 0, 0, // the first's first frame
		1, 0, 1, H, 0, 0, H, /**/ 1, 2, 3, 1, 0, 0, 0, // its second: a meter on, a quarter turn to the left
		5, 0, 0, 1, 0, 0, 0, /**/ 5, 0, 1, 1, 0, 0, 0, // the second's
	};
	FRammsReplayRecording R;
	FString				  Why;
	if (!TestTrue(TEXT("read"), R.Parse(Recorded(Header, Numbers), Why)))
	{
		AddError(Why);
		return false;
	}
	TestEqual(TEXT("robots"), R.Robots.Num(), 2);
	TestEqual(TEXT("label"), R.Robots[0].Label, FString(TEXT("17 crossed")));
	TestNearlyEqual(TEXT("as long as its longest"), R.Seconds(), 0.1, 1e-9);
	TestTrue(TEXT("a body in Unreal's axes: y to the right"), R.Pose(0, 1, 0.0).GetLocation().Equals(FVector(100, -200, 300), 1e-3));
	const FTransform Half = R.Pose(0, 0, 0.05);
	TestTrue(TEXT("half way between two frames"), Half.GetLocation().Equals(FVector(50, 0, 100), 1e-3));
	TestNearlyEqual(TEXT("and half the turn, which to the left is negative here"), Half.Rotator().Yaw, -45.0, 1e-3);
	TestTrue(TEXT("past its last frame it stays there"), R.Pose(1, 0, 9.0).GetLocation().Equals(FVector(500, 0, 0), 1e-3));
	TestTrue(TEXT("and before its first at that"), R.Pose(0, 0, -1.0).GetLocation().Equals(FVector(0, 0, 100), 1e-3));
	{
		// The same turn with its quaternion's sign the other way, as MuJoCo may have it from one frame to the next.
		TArray<float> Flipped = Numbers;
		Flipped[17] = -H;
		Flipped[20] = -H;
		FRammsReplayRecording F;
		if (TestTrue(TEXT("read, a sign the other way"), F.Parse(Recorded(Header, Flipped), Why)))
		{
			TestNearlyEqual(TEXT("it turns the short way all the same"), F.Pose(0, 0, 0.05).Rotator().Yaw, -45.0, 1e-3);
		}
	}
	if (TestEqual(TEXT("ground"), R.Robots[0].Ground.Num(), 1) && TestEqual(TEXT("its corners"), R.Robots[0].Ground[0].Top.Num(), 3))
	{
		TestTrue(TEXT("one of them"), R.Robots[0].Ground[0].Top[2].Equals(FVector(100, -200, 10), 1e-6));
		TestNearlyEqual(TEXT("its bottom"), R.Robots[0].Ground[0].Bottom, -20.0, 1e-9);
		TestEqual(TEXT("its color"), R.Robots[0].Ground[0].Color, FLinearColor::Red);
	}

	TArray<float> Short = Numbers, Long = Numbers, NoNumber = Numbers;
	Short.Pop();
	Long.Add(0.0f);
	NoNumber[3] = std::numeric_limits<float>::quiet_NaN();
	struct FWrong
	{
		const TCHAR*  What;
		TArray<uint8> Bytes;
	};
	const FWrong Wrong[] = {
		{ TEXT("no recording"), { 1, 2, 3 } },
		{ TEXT("a number short"), Recorded(Header, Short) },
		{ TEXT("a number too many"), Recorded(Header, Long) },
		{ TEXT("a pose that is no number"), Recorded(Header, NoNumber) },
		{ TEXT("more frames than there can be"),
			Recorded(TEXT("{\"bodies\":[\"base\",\"wheel\"],\"fps\":10,\"robots\":[{\"frames\":2147483647},{\"frames\":2147483647}]}"), Numbers) },
		{ TEXT("no frames a second"), Recorded(TEXT("{\"bodies\":[\"base\"],\"fps\":0,\"robots\":[{\"frames\":1}]}"), { 0, 0, 0, 1, 0, 0, 0 }) },
		{ TEXT("a header of nothing"), Recorded(TEXT("{}"), {}) },
		{ TEXT("a header cut short"), Recorded(Header.Left(40), {}) },
		{ TEXT("no robots"), Recorded(TEXT("{\"bodies\":[\"base\"],\"fps\":10,\"robots\":[]}"), {}) },
		{ TEXT("no frames"), Recorded(TEXT("{\"bodies\":[\"base\"],\"fps\":10,\"robots\":[{\"frames\":0}]}"), {}) },
	};
	for (const FWrong& W : Wrong)
	{
		Why.Reset();
		TArray<uint8> Copy = W.Bytes;
		TestFalse(W.What, R.Parse(MoveTemp(Copy), Why));
		TestFalse(FString::Printf(TEXT("%s: it says why (%s)"), W.What, *Why), Why.IsEmpty());
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsRobotReplayCommand, "Ramms.MuJoCo.RobotReplay.Command", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsRobotReplayCommand::RunTest(const FString& Parameters)
{
	const struct
	{
		const TCHAR* Typed;
		const TCHAR* Path;
		float		 Speed;
	} Cases[] = {
		{ TEXT("C:/runs/a.rrpl"), TEXT("C:/runs/a.rrpl"), 1.0f },
		{ TEXT("C:/runs/a.rrpl 0.5"), TEXT("C:/runs/a.rrpl"), 0.5f },
		{ TEXT("\"C:/Unreal Projects/a.rrpl\""), TEXT("C:/Unreal Projects/a.rrpl"), 1.0f },
		{ TEXT("\"C:/Unreal Projects/run 2\" 3"), TEXT("C:/Unreal Projects/run 2"), 3.0f },
		{ TEXT("C:/Unreal Projects/a.rrpl 2"), TEXT("C:/Unreal Projects/a.rrpl"), 2.0f },
		{ TEXT("\"C:/Unreal Projects/a.rrpl"), TEXT("C:/Unreal Projects/a.rrpl"), 1.0f },
	};
	for (const auto& C : Cases)
	{
		TArray<FString> Words; // as the console parts them
		FString(C.Typed).ParseIntoArrayWS(Words);
		FString Path;
		float	Speed = 0.0f;
		ARammsRobotReplay::ReadCommand(Words, Path, Speed);
		TestEqual(FString::Printf(TEXT("%s: the file"), C.Typed), Path, FString(C.Path));
		TestEqual(FString::Printf(TEXT("%s: the speed"), C.Typed), Speed, C.Speed);
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
