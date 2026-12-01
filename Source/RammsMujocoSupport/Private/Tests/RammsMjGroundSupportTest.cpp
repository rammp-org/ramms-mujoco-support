// Copyright Epic Games, Inc. All Rights Reserved.

// The ground support's recorders (RammsMjGroundSupportRecorder.h) as URammsMjGroundSupportLibrary keeps them: which
// recorder a read goes to, a consumer's (GetGroundSupport) or a looker's (PeekGroundSupport: a debug view, a trace),
// and a looker's own recorder stopping once it is no longer read -- on a small made-up robot compiled from MJCF (a box
// on a floor with a wheel under it), stepped by hand, each recorder given every step as the post-step callback gives
// it. What must hold: a looker never hands a consumer a recorder it started (the consumer's first reads would then be
// another window than without the looker), reads the consumers' where there is one, and leaves no recording running
// once it stops asking.

#include "CoreMinimal.h"
#include "Engine/DataTable.h"
#include "Misc/AutomationTest.h"
#include "UObject/Package.h"

#include "RammsMjGroundSupportLibrary.h"
#include "RammsMjGroundSupportRecorder.h"

#include <mujoco/mujoco.h>

#if WITH_DEV_AUTOMATION_TESTS

namespace RammsMjGroundSupportTest
{
	using namespace RammsMjGroundSupport;

	const char* const ModelXml = R"MJCF(
<mujoco>
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <worldbody>
    <geom name="floor" type="plane" size="5 5 0.1"/>
    <body name="robot" pos="0 0 0.25">
      <freejoint name="float"/>
      <geom type="box" size="0.3 0.2 0.05" mass="20"/>
      <body name="wheel" pos="0.2 0 -0.1">
        <joint name="axle" type="hinge" axis="0 1 0"/>
        <geom type="cylinder" size="0.1 0.02" euler="90 0 0" mass="1"/>
      </body>
    </body>
  </worldbody>
</mujoco>
)MJCF";

	/** The model compiled, with its data; freed with the scope. */
	struct FCompiled
	{
		mjModel* M = nullptr;
		mjData*	 D = nullptr;
		FCompiled()
		{
			char	Error[512] = {};
			mjSpec* Spec = mj_parseXMLString(ModelXml, nullptr, Error, sizeof(Error));
			if (Spec)
			{
				M = mj_compile(Spec, nullptr);
				mj_deleteSpec(Spec);
			}
			if (M)
			{
				D = mj_makeData(M);
				mj_forward(M, D);
			}
		}
		~FCompiled()
		{
			if (D)
			{
				mj_deleteData(D);
			}
			if (M)
			{
				mj_deleteModel(M);
			}
		}
		bool IsValid() const { return M && D; }

		/** The robot as a recorder numbers it: its root, its one wheel. */
		FRobotIds Ids() const
		{
			FRobotIds Out;
			Out.Model = M;
			const int32 Robot = mj_name2id(M, mjOBJ_BODY, "robot");
			Out.Root = Robot >= 0 ? M->body_rootid[Robot] : INDEX_NONE;
			Out.WheelBody.Add(mj_name2id(M, mjOBJ_BODY, "wheel"));
			return Out;
		}

		/** Steps for Seconds, every recorder given each step as the engine's post-step callback gives it. */
		void Run(double Seconds, TConstArrayView<FRecorder*> Recorders)
		{
			const int32 Steps = FMath::RoundToInt32(Seconds / M->opt.timestep);
			for (int32 i = 0; i < Steps; ++i)
			{
				mj_step(M, D);
				for (FRecorder* R : Recorders)
				{
					R->Record(M, D);
				}
			}
		}
	};

	TSharedPtr<FRecorder, ESPMode::ThreadSafe> Started(TArray<FRecorderEntry>& Entries, const UObject* Engine, const UObject* Articulation, const TArray<FName>& Wheels,
		const mjModel* M, bool bLook)
	{
		TSharedPtr<FRecorder, ESPMode::ThreadSafe> R = MakeShared<FRecorder, ESPMode::ThreadSafe>();
		R->Ids.Model = M;
		R->bLook = bLook;
		FRecorderEntry& E = Entries.AddDefaulted_GetRef();
		E.Engine = Engine;
		E.Articulation = Articulation;
		E.Wheels = Wheels;
		E.bLook = bLook;
		E.Recorder = R;
		return R;
	}
} // namespace RammsMjGroundSupportTest

// Catches: a looker's read that starts the recorder the consumers of the same wheels are then given (their first read
// would be a window of the looker's making, where without the looker it is the latest step alone), a looker that
// starts a recorder of its own beside the consumers' one, and a recompiled model read through the old numbering.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjGroundSupportLookerApart, "Ramms.MuJoCo.GroundSupport.ALookerNeverHandsAConsumerItsRecorder",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsMjGroundSupportLookerApart::RunTest(const FString& Parameters)
{
	using namespace RammsMjGroundSupportTest;
	FCompiled First, Second;
	if (!TestTrue(TEXT("compiled"), First.IsValid() && Second.IsValid()))
	{
		return false;
	}
	// (Any two objects stand for the engine and the articulation: the recorders are found by them.)
	const UObject*		   Engine = NewObject<UDataTable>(GetTransientPackage());
	const UObject*		   Articulation = NewObject<UDataTable>(GetTransientPackage());
	const TArray<FName>	   Wheels = { TEXT("drive_l"), TEXT("drive_r") };
	TArray<FRecorderEntry> Entries;

	// A looker reads first: none yet, so it starts its own.
	TestFalse(TEXT("a looker's first read: no recorder yet"), FindRecorder(Entries, Engine, Articulation, Wheels, First.M, /*bLook=*/true).IsValid());
	const TSharedPtr<FRecorder, ESPMode::ThreadSafe> Own = Started(Entries, Engine, Articulation, Wheels, First.M, /*bLook=*/true);
	TestTrue(TEXT("... read again, its own"), FindRecorder(Entries, Engine, Articulation, Wheels, First.M, true) == Own);
	// A consumer of the same wheels then: not given the looker's.
	TestFalse(TEXT("a consumer's first read after it: no recorder of its own kind, the looker's never given"),
		FindRecorder(Entries, Engine, Articulation, Wheels, First.M, /*bLook=*/false).IsValid());
	const TSharedPtr<FRecorder, ESPMode::ThreadSafe> Shared = Started(Entries, Engine, Articulation, Wheels, First.M, /*bLook=*/false);
	TestTrue(TEXT("a second consumer shares the first's"), FindRecorder(Entries, Engine, Articulation, Wheels, First.M, false) == Shared);
	TestTrue(TEXT("the looker now reads the consumers' (reading changes nothing in it)"), FindRecorder(Entries, Engine, Articulation, Wheels, First.M, true) == Shared);
	// Another wheel set is another recorder.
	TestFalse(TEXT("another wheel set: none"), FindRecorder(Entries, Engine, Articulation, TArray<FName>(), First.M, false).IsValid());
	// The model compiled again: every recorder of the old one is dropped.
	TestFalse(TEXT("recompiled: none"), FindRecorder(Entries, Engine, Articulation, Wheels, Second.M, true).IsValid());
	TestEqual(TEXT("... the old ones gone"), Entries.Num(), 0);
	return true;
}

// Catches: a looker's own recorder that records every step for as long as the engine lives once looked at (a debug view
// turned on once leaves the cost on), or that stops and does not start again when it is read again; and a consumer's
// that stops.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjGroundSupportLookerStops, "Ramms.MuJoCo.GroundSupport.ALookersRecorderStopsWhenNoLongerRead",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsMjGroundSupportLookerStops::RunTest(const FString& Parameters)
{
	using namespace RammsMjGroundSupportTest;
	FCompiled C;
	if (!TestTrue(TEXT("compiled"), C.IsValid()))
	{
		return false;
	}
	FRecorder Look, Consumer;
	Look.Ids = Consumer.Ids = C.Ids();
	Look.bLook = true;
	TestTrue(TEXT("the robot found"), Look.Ids.Root > 0 && Look.Ids.WheelBody[0] > 0);
	FRammsMjGroundSupport Out;
	Look.Read(C.M, C.D, 0.05f, Out);
	TestTrue(TEXT("the first read: the latest step alone"), Out.bValid && Out.WindowSeconds == 0.0f);
	C.Run(0.5, { &Look, &Consumer });
	Look.Read(C.M, C.D, 0.05f, Out);
	TestTrue(*FString::Printf(TEXT("read while it records: a window of 50 ms (%.4f s), the wheel bearing on the floor"), Out.WindowSeconds),
		Out.bValid && FMath::IsNearlyEqual(Out.WindowSeconds, 0.05f, 0.0025f) && Out.Wheels.Num() == 1 && Out.Wheels[0].NormalForceN > 1.0f);
	const int64 AtLastRead = Look.Gathered;

	// Not read for 1.5 s: it records for the second after its last read, then nothing.
	C.Run(1.0 - 0.01, { &Look, &Consumer });
	const int64 BeforeIdle = Look.Gathered;
	TestTrue(TEXT("within a second of its last read it still records"), BeforeIdle > AtLastRead);
	C.Run(0.5, { &Look, &Consumer });
	TestTrue(*FString::Printf(TEXT("past a second unread it has stopped (%lld steps gathered since, %lld in the last 0.5 s)"), Look.Gathered - AtLastRead, Look.Gathered - BeforeIdle),
		Look.Gathered - BeforeIdle <= 10 && Look.Num == 0);
	const int64 Stopped = Look.Gathered;
	C.Run(0.5, { &Look, &Consumer });
	TestEqual(TEXT("... and stays stopped"), Look.Gathered, Stopped);
	TestEqual(TEXT("a consumer's never stops"), Consumer.Gathered, static_cast<int64>(FMath::RoundToInt32(2.49 / C.M->opt.timestep)));

	// Read again: it starts afresh, a first read's latest step, then its windows again.
	Look.Read(C.M, C.D, 0.05f, Out);
	TestTrue(TEXT("read again: the latest step alone"), Out.bValid && Out.WindowSeconds == 0.0f);
	C.Run(0.1, { &Look, &Consumer });
	Look.Read(C.M, C.D, 0.05f, Out);
	TestTrue(*FString::Printf(TEXT("... then a window of 50 ms again (%.4f s)"), Out.WindowSeconds), Out.bValid && FMath::IsNearlyEqual(Out.WindowSeconds, 0.05f, 0.0025f));
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
