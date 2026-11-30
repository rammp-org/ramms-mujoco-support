// Copyright Epic Games, Inc. All Rights Reserved.

// A robot's stop as it is kept in a compiled MuJoCo model (RammsMjActuatorHold.h), on a small model compiled from
// MJCF and stepped by hand, the stop restored and applied around every mj_step as the backend's pre-step callback
// does: a loaded arm on a position servo, a loaded axle on a plain motor, and a third joint the "robot" may or may
// not own. An actuator switched off gives no force whatever its control; one pinned keeps its servo's law and is
// deaf to its control; a stop brake holds to its figure and slips past it; a brake that does not slip does not
// creep; power back with the brake's load as the servo's command does not sag (and without it, does); the stop
// survives a model compiled again; a dead table leaves the model as it was authored; and only the robot's own
// actuators are touched.

#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"

#include "RammsMjActuatorHold.h"
#include "RammsMjArmLaws.h"

#include <mujoco/mujoco.h>

#if WITH_DEV_AUTOMATION_TESTS

namespace RammsMjStopTest
{
	using namespace RammsMjHold;

	const char* const ModelXml = R"MJCF(
<mujoco>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"/>
  <worldbody>
    <body name="arm" pos="0 0 1">
      <joint name="shoulder" type="hinge" axis="0 1 0" damping="0.5"/>
      <geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.03" mass="4"/>
    </body>
    <body name="crank" pos="0 1 1">
      <joint name="axle" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="2"/>
    </body>
    <body name="forearm" pos="0 2 1">
      <joint name="elbow" type="hinge" axis="0 1 0" damping="0.5"/>
      <geom type="capsule" fromto="0 0 0 0.4 0 0" size="0.03" mass="1"/>
    </body>
  </worldbody>
  <actuator>
    <position name="shoulder_servo" joint="shoulder" kp="2000" kv="60" ctrlrange="-2 2"/>
    <motor name="axle_motor" joint="axle" ctrlrange="-30 30"/>
    <position name="elbow_servo" joint="elbow" kp="800" kv="30"/>
  </actuator>
</mujoco>
)MJCF";

	/** The model compiled, with its data; freed with the scope. */
	struct FCompiled
	{
		mjModel* M = nullptr;
		mjData*	 D = nullptr;
		int32	 Shoulder = -1, Axle = -1, Elbow = -1;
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
				Shoulder = mj_name2id(M, mjOBJ_ACTUATOR, "shoulder_servo");
				Axle = mj_name2id(M, mjOBJ_ACTUATOR, "axle_motor");
				Elbow = mj_name2id(M, mjOBJ_ACTUATOR, "elbow_servo");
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
		bool   IsReady() const { return M && D && Shoulder >= 0 && Axle >= 0 && Elbow >= 0; }
		double Q(int32 Actuator) const { return D->qpos[M->jnt_qposadr[M->actuator_trnid[2 * Actuator]]]; }
		double Qd(int32 Actuator) const { return D->qvel[M->jnt_dofadr[M->actuator_trnid[2 * Actuator]]]; }
	};

	FActuatorStop Named(const TCHAR* Name, EMode Mode, bool bBrake = false, double BrakeTorque = NoSlipBrakeNm, double Command = NAN)
	{
		FActuatorStop S;
		S.Name = Name;
		S.Mode = Mode;
		S.bBrake = bBrake;
		S.BrakeTorque = BrakeTorque;
		S.Command = Command;
		return S;
	}

	/** Steps of the model with the stop kept around each, as the backend's callback keeps it. Write(Step): called
	 *  after the stop is applied and before the step, as a controller that writes controls itself would be. */
	void Run(FCompiled& C, FStopSet& Stops, int32 Steps, TConstArrayView<int32> Owned, TFunctionRef<void(int32)> Write, TFunctionRef<void(int32)> After)
	{
		for (int32 k = 0; k < Steps; ++k)
		{
			Stops.ReadLoads(C.M, C.D);
			Stops.Restore(C.M);
			Stops.Apply(C.M, C.D, Owned, /*bAlive=*/true, [&C](int32 Id, double Control) { C.D->ctrl[Id] = Control; });
			Write(k);
			mj_step(C.M, C.D);
			After(k);
		}
	}
} // namespace RammsMjStopTest

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopOff, "Ramms.MuJoCo.Stop.OffGivesZeroForce", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopOff::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	FCompiled C;
	if (!C.IsReady())
	{
		AddError(TEXT("the model did not compile"));
		return false;
	}
	const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
	const auto	Nothing = [](int32) {};
	FStopSet	Stops;
	// The servo holding its arm level, the motor holding its crank with what gravity asks.
	C.D->ctrl[C.Axle] = -2.943;
	Run(C, Stops, 500, All, Nothing, Nothing);
	TestTrue(*FString::Printf(TEXT("before: the servo holds the arm (%.4f rad, force %.2f N.m)"), C.Q(C.Shoulder), C.D->actuator_force[C.Shoulder]),
		FMath::Abs(C.Q(C.Shoulder)) < 0.01 && FMath::Abs(C.D->actuator_force[C.Shoulder]) > 5.0);
	// Switched off, no brake, and written every step by something that does not know: no force, on any step.
	Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Off), Named(TEXT("axle_motor"), EMode::Off) }, EMode::None, false, NoSlipBrakeNm, {});
	double Most = 0.0;
	Run(
		C, Stops, 200, All,
		[&](int32) {
			C.D->ctrl[C.Shoulder] = 1.0;
			C.D->ctrl[C.Axle] = 20.0;
		},
		[&](int32) { Most = FMath::Max3(Most, FMath::Abs(C.D->actuator_force[C.Shoulder]), FMath::Abs(C.D->actuator_force[C.Axle])); });
	TestEqual(TEXT("switched off: no actuator force on any step, whatever is written to the controls"), Most, 0.0);
	TestTrue(*FString::Printf(TEXT("...and the arm and the crank fall (%.2f, %.2f rad)"), C.Q(C.Shoulder), C.Q(C.Axle)), C.Q(C.Shoulder) > 0.1 && C.Q(C.Axle) > 0.1);
	TestTrue(TEXT("the elbow, not named, is untouched"), C.M->actuator_gainprm[C.Elbow * mjNGAIN] == 800.0);
	// Lifted: the model as authored again.
	Stops.Set({}, EMode::None, false, NoSlipBrakeNm, {});
	Run(C, Stops, 2, All, Nothing, Nothing);
	TestTrue(TEXT("lifted: the servo's gain and bias are its own again"), C.M->actuator_gainprm[C.Shoulder * mjNGAIN] == 2000.0 && C.M->actuator_biasprm[C.Shoulder * mjNBIAS + 1] == -2000.0 && C.M->actuator_biasprm[C.Shoulder * mjNBIAS + 2] == -60.0 && C.M->actuator_gainprm[C.Axle * mjNGAIN] == 1.0);
	TestTrue(TEXT("...and nothing is left of the stop"), Stops.IsEmpty());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopPin, "Ramms.MuJoCo.Stop.PinIgnoresControl", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopPin::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	FCompiled C;
	if (!C.IsReady())
	{
		AddError(TEXT("the model did not compile"));
		return false;
	}
	const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
	const auto	Nothing = [](int32) {};
	FStopSet	Stops;
	C.D->ctrl[C.Shoulder] = 0.3;
	Run(C, Stops, 1000, All, Nothing, Nothing);
	const double Held = C.Q(C.Shoulder);
	const double Force = C.D->actuator_force[C.Shoulder];
	// Held where it is commanded now; then written -1 every step, as a controller that does not know would.
	Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Hold) }, EMode::None, false, NoSlipBrakeNm, {});
	double Moved = 0.0, ForceOff = 0.0;
	Run(
		C, Stops, 1000, All, [&](int32) { C.D->ctrl[C.Shoulder] = -1.0; },
		[&](int32) {
			Moved = FMath::Max(Moved, FMath::Abs(C.Q(C.Shoulder) - Held));
			ForceOff = FMath::Max(ForceOff, FMath::Abs(C.D->actuator_force[C.Shoulder] - Force));
		});
	TestTrue(*FString::Printf(TEXT("pinned: the joint does not move whatever is written (%.2e rad)"), Moved), Moved < 1e-5);
	TestTrue(*FString::Printf(TEXT("...its servo holding as it held (force within %.2e N.m)"), ForceOff), ForceOff < 1e-3);
	// The same request again every step (as the robot base sends it) keeps what it is pinned at.
	for (int32 k = 0; k < 50; ++k)
	{
		Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Hold) }, EMode::None, false, NoSlipBrakeNm, {});
		Run(C, Stops, 1, All, [&](int32) { C.D->ctrl[C.Shoulder] = -1.0; }, Nothing);
	}
	TestTrue(*FString::Printf(TEXT("sent again every step it stays pinned where it was (%.2e rad off)"), FMath::Abs(C.Q(C.Shoulder) - Held)), FMath::Abs(C.Q(C.Shoulder) - Held) < 1e-5);
	// Lifted: the control it was pinned at is what it begins with, and nothing steps.
	Stops.Set({}, EMode::None, false, NoSlipBrakeNm, {});
	double Stepped = 0.0;
	Run(C, Stops, 500, All, Nothing, [&](int32) { Stepped = FMath::Max(Stepped, FMath::Abs(C.Q(C.Shoulder) - Held)); });
	TestTrue(*FString::Printf(TEXT("lifted: it begins with the control it was pinned at (%.3f) and nothing steps (%.2e rad)"), C.D->ctrl[C.Shoulder], Stepped),
		FMath::IsNearlyEqual(C.D->ctrl[C.Shoulder], 0.3, 1e-9) && Stepped < 1e-5);
	// Pinned at a place given: it goes there and stays, and a place within its control range only.
	Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Hold, false, NoSlipBrakeNm, 0.6) }, EMode::None, false, NoSlipBrakeNm, {});
	Run(C, Stops, 1500, All, [&](int32) { C.D->ctrl[C.Shoulder] = -1.0; }, Nothing);
	TestTrue(*FString::Printf(TEXT("pinned at a place given, it holds there (%.3f rad for 0.6)"), C.Q(C.Shoulder)), FMath::Abs(C.Q(C.Shoulder) - 0.6) < 0.02);
	// A plain motor cannot be pinned: asked to be held, it is switched off and braked instead.
	C.D->ctrl[C.Axle] = 0.0;
	Stops.Set({ Named(TEXT("axle_motor"), EMode::Hold) }, EMode::None, false, NoSlipBrakeNm, {});
	const double Axle = C.Q(C.Axle);
	double		 AxleForce = 0.0;
	Run(C, Stops, 1000, All, [&](int32) { C.D->ctrl[C.Axle] = 20.0; }, [&](int32) { AxleForce = FMath::Max(AxleForce, FMath::Abs(C.D->actuator_force[C.Axle])); });
	TestTrue(*FString::Printf(TEXT("a plain motor asked to be held: off and braked where it is (%.2e rad, force %.2e)"), FMath::Abs(C.Q(C.Axle) - Axle), AxleForce),
		FMath::Abs(C.Q(C.Axle) - Axle) < 1e-3 && AxleForce == 0.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopBrake, "Ramms.MuJoCo.Stop.BrakeHoldsToItsFigureAndSlipsPastIt", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopBrake::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	const auto Nothing = [](int32) {};
	// The crank level, its weight asking 2.94 N.m of whatever holds it.
	const double Asked = 2.0 * 9.81 * 0.15;
	{
		FCompiled C;
		if (!C.IsReady())
		{
			AddError(TEXT("the model did not compile"));
			return false;
		}
		const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
		FStopSet	Stops;
		Stops.Set({ Named(TEXT("axle_motor"), EMode::Off, true, 5.0) }, EMode::None, false, NoSlipBrakeNm, {});
		Run(C, Stops, 2000, All, Nothing, Nothing);
		const FActuatorStop* E = Stops.Stops.Find(TEXT("axle_motor"));
		TestTrue(*FString::Printf(TEXT("a 5 N.m brake holds 2.94 N.m: moved %.2e rad in 4 s"), FMath::Abs(C.Q(C.Axle))), FMath::Abs(C.Q(C.Axle)) < 2e-3);
		TestTrue(*FString::Printf(TEXT("...and its load is read (%.2f N.m of %.2f)"), E ? E->Load : 0.0, Asked), E && E->bLoadRead && FMath::IsNearlyEqual(FMath::Abs(E->Load), Asked, 0.1 * Asked));
		// The same brake as a request left closed after the stop (None + brake): still holds, the motor its own again.
		Stops.Set({ Named(TEXT("axle_motor"), EMode::None, true, 5.0) }, EMode::None, false, NoSlipBrakeNm, {});
		Run(C, Stops, 1000, All, Nothing, Nothing);
		TestTrue(*FString::Printf(TEXT("left closed after the stop it still holds (%.2e rad), the motor's gain its own"), FMath::Abs(C.Q(C.Axle))),
			FMath::Abs(C.Q(C.Axle)) < 3e-3 && C.M->actuator_gainprm[C.Axle * mjNGAIN] == 1.0);
		// Lifted: the joint's own friction and solver parameters again, and the crank falls.
		Stops.Set({}, EMode::None, false, NoSlipBrakeNm, {});
		Run(C, Stops, 300, All, Nothing, Nothing);
		const int32 Dof = C.M->jnt_dofadr[C.M->actuator_trnid[2 * C.Axle]];
		TestTrue(*FString::Printf(TEXT("lifted: the joint's friction is its own (%.3f) and the crank falls (%.2f rad)"), C.M->dof_frictionloss[Dof], C.Q(C.Axle)),
			C.M->dof_frictionloss[Dof] == 0.0 && C.Q(C.Axle) > 0.1);
	}
	{
		FCompiled	C;
		const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
		FStopSet	Stops;
		Stops.Set({ Named(TEXT("axle_motor"), EMode::Off, true, 1.0) }, EMode::None, false, NoSlipBrakeNm, {});
		Run(C, Stops, 500, All, Nothing, Nothing);
		TestTrue(*FString::Printf(TEXT("a 1 N.m brake slips under 2.94 N.m: %.2f rad in 1 s"), C.Q(C.Axle)), C.Q(C.Axle) > 0.2);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopCreep, "Ramms.MuJoCo.Stop.BrakedJointCreep", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopCreep::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	// A loaded arm switched off and held by a brake that does not slip, for a minute of simulated time: how far it
	// creeps (the friction constraint is soft), and that it does not chatter.
	FCompiled C;
	if (!C.IsReady())
	{
		AddError(TEXT("the model did not compile"));
		return false;
	}
	const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
	const auto	Nothing = [](int32) {};
	FStopSet	Stops;
	C.D->ctrl[C.Axle] = -2.943; // the crank held level by its motor until the brake takes it
	Run(C, Stops, 1000, All, Nothing, Nothing);
	const double From = C.Q(C.Shoulder);
	Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Off, true, NoSlipBrakeNm), Named(TEXT("axle_motor"), EMode::Off, true, 5.0) }, EMode::None, false, NoSlipBrakeNm, {});
	double		 MostRate = 0.0, Half = 0.0;
	const double AxleFrom = C.Q(C.Axle);
	Run(C, Stops, 30000, All, Nothing, [&](int32 k) {
		if (k > 50)
		{
			MostRate = FMath::Max(MostRate, FMath::Abs(C.Qd(C.Shoulder)));
		}
		if (k == 14999)
		{
			Half = C.Q(C.Shoulder) - From;
		}
	});
	const double Crept = C.Q(C.Shoulder) - From;
	AddInfo(FString::Printf(TEXT("a no-slip brake under 9.8 N.m for 60 s: crept %.5f deg (%.5f in the first half), fastest %.2e rad/s; the 5 N.m brake under 2.9 N.m: %.5f deg"),
		FMath::RadiansToDegrees(Crept), FMath::RadiansToDegrees(Half), MostRate, FMath::RadiansToDegrees(C.Q(C.Axle) - AxleFrom)));
	TestTrue(*FString::Printf(TEXT("a brake that does not slip creeps under 0.05 deg in a minute (%.5f)"), FMath::RadiansToDegrees(Crept)), FMath::Abs(FMath::RadiansToDegrees(Crept)) < 0.05);
	TestTrue(*FString::Printf(TEXT("...not faster in the second half than the first (%.5f then %.5f deg)"), FMath::RadiansToDegrees(Half), FMath::RadiansToDegrees(Crept - Half)),
		FMath::Abs(Crept - Half) <= FMath::Abs(Half) + 1e-6);
	TestTrue(*FString::Printf(TEXT("...and does not chatter (fastest %.2e rad/s)"), MostRate), MostRate < 0.01);
	TestTrue(*FString::Printf(TEXT("a rated brake inside its figure creeps under 0.5 deg in a minute (%.4f)"), FMath::RadiansToDegrees(C.Q(C.Axle) - AxleFrom)),
		FMath::Abs(FMath::RadiansToDegrees(C.Q(C.Axle) - AxleFrom)) < 0.5);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopRestore, "Ramms.MuJoCo.Stop.RestoreDoesNotSag", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopRestore::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	// The arm on its servo stands a little below its command (the load over the servo's stiffness). Power lost: off
	// and braked. Power back with the command under which the servo carries what the brake carried: the joint does
	// not step. Given the joint's own reading instead, it sags by that difference -- once per power cycle.
	const auto	 Nothing = [](int32) {};
	const double Limit = FMath::DegreesToRadians(0.1);
	for (const bool bPreload : { true, false })
	{
		FCompiled C;
		if (!C.IsReady())
		{
			AddError(TEXT("the model did not compile"));
			return false;
		}
		const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
		FStopSet	Stops;
		C.D->ctrl[C.Shoulder] = 0.2;
		Run(C, Stops, 1500, All, Nothing, Nothing);
		const double Stood = C.Q(C.Shoulder);
		double		 Sagged = 0.0;
		for (int32 Cycle = 0; Cycle < 10; ++Cycle)
		{
			Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Off, true, NoSlipBrakeNm) }, EMode::None, false, NoSlipBrakeNm, {});
			Run(C, Stops, 500, All, Nothing, Nothing);
			const FActuatorStop* E = Stops.Stops.Find(TEXT("shoulder_servo"));
			if (!E || !E->bResumeKnown)
			{
				AddError(TEXT("no resume control was worked out"));
				return false;
			}
			const double Resume = bPreload ? E->ResumeCtrl : C.Q(C.Shoulder);
			if (Cycle == 0)
			{
				AddInfo(FString::Printf(TEXT("%s: the brake carries %.2f N.m; the joint at %.5f rad, commanded %.5f before, resumed with %.5f"), bPreload ? TEXT("with the preload") : TEXT("without"),
					E->Load, C.Q(C.Shoulder), 0.2, Resume));
			}
			Stops.Set({ Named(TEXT("shoulder_servo"), EMode::None, false, NoSlipBrakeNm, Resume) }, EMode::None, false, NoSlipBrakeNm, {});
			Run(C, Stops, 500, All, Nothing, Nothing);
			Sagged = C.Q(C.Shoulder) - Stood;
		}
		if (bPreload)
		{
			TestTrue(*FString::Printf(TEXT("ten power cycles with the brake's load as the command: the joint %.4f deg from where it stood"), FMath::RadiansToDegrees(Sagged)),
				FMath::Abs(Sagged) < Limit);
			TestTrue(*FString::Printf(TEXT("...and the servo commanded what it was before (%.4f for 0.2)"), C.D->ctrl[C.Shoulder]), FMath::IsNearlyEqual(C.D->ctrl[C.Shoulder], 0.2, 2e-3));
		}
		else
		{
			TestTrue(*FString::Printf(TEXT("given the joint's reading instead it sags, more each cycle (%.4f deg after ten): the fault the preload is for"), FMath::RadiansToDegrees(Sagged)),
				FMath::Abs(Sagged) > 2.0 * Limit);
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopRecompile, "Ramms.MuJoCo.Stop.StopSurvivesRecompile", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopRecompile::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	const auto Nothing = [](int32) {};
	FCompiled  First, Second;
	if (!First.IsReady() || !Second.IsReady())
	{
		AddError(TEXT("the model did not compile"));
		return false;
	}
	const int32 All[] = { First.Shoulder, First.Axle, First.Elbow };
	FStopSet	Stops;
	Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Off, true, NoSlipBrakeNm), Named(TEXT("axle_motor"), EMode::Off, true, 5.0) }, EMode::Hold, false, NoSlipBrakeNm, {});
	Run(First, Stops, 200, All, Nothing, Nothing);
	// The model compiled again (another model, the same names): the stop is in force in it from its first step,
	// bound again by name; nothing of the old model is written to.
	double Most = 0.0;
	Run(Second, Stops, 500, All, [&](int32) { Second.D->ctrl[Second.Shoulder] = 1.0; }, [&](int32) { Most = FMath::Max(Most, FMath::Abs(Second.D->actuator_force[Second.Shoulder])); });
	TestEqual(TEXT("in the new model the switched-off actuator gives no force"), Most, 0.0);
	TestTrue(*FString::Printf(TEXT("...its brake holds there (%.2e rad)"), FMath::Abs(Second.Q(Second.Shoulder))), FMath::Abs(Second.Q(Second.Shoulder)) < 1e-3);
	TestTrue(TEXT("...and the rest of the robot is pinned there"), Second.M->actuator_gainprm[Second.Elbow * mjNGAIN] == 0.0);
	// A table whose backend has gone: the model as authored, and nothing kept.
	Stops.Restore(Second.M);
	Stops.Apply(Second.M, Second.D, TConstArrayView<int32>(), /*bAlive=*/false, [](int32, double) {});
	const int32 Dof = Second.M->jnt_dofadr[Second.M->actuator_trnid[2 * Second.Shoulder]];
	TestTrue(TEXT("a dead table leaves the model as authored"), Second.M->actuator_gainprm[Second.Shoulder * mjNGAIN] == 2000.0 && Second.M->actuator_biasprm[Second.Shoulder * mjNBIAS + 1] == -2000.0 && Second.M->actuator_gainprm[Second.Elbow * mjNGAIN] == 800.0 && Second.M->actuator_gainprm[Second.Axle * mjNGAIN] == 1.0 && Second.M->dof_frictionloss[Dof] == 0.0 && Second.M->dof_solimp[Dof * mjNIMP] != BrakeImpedance);
	TestTrue(TEXT("...and keeps nothing"), Stops.IsEmpty());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopOwn, "Ramms.MuJoCo.Stop.OnlyOwnActuators", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopOwn::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	const auto Nothing = [](int32) {};
	FCompiled  C;
	if (!C.IsReady())
	{
		AddError(TEXT("the model did not compile"));
		return false;
	}
	// The robot owns the shoulder and the axle; the elbow is someone else's. Its registry names the axle only.
	const int32 Owned[] = { C.Shoulder, C.Axle };
	FStopSet	Stops;
	C.D->ctrl[C.Shoulder] = 0.1;
	C.D->ctrl[C.Elbow] = 0.1;
	Run(C, Stops, 800, Owned, Nothing, Nothing);
	const double Shoulder = C.Q(C.Shoulder), Elbow = C.Q(C.Elbow);
	Stops.Set({ Named(TEXT("axle_motor"), EMode::Off, true, 5.0) }, EMode::Hold, false, NoSlipBrakeNm, {});
	Run(
		C, Stops, 800, Owned,
		[&](int32) {
			C.D->ctrl[C.Shoulder] = -0.5;
			C.D->ctrl[C.Elbow] = -0.5;
		},
		Nothing);
	TestTrue(*FString::Printf(TEXT("the robot's unnamed actuator is held with the rest (moved %.2e rad)"), FMath::Abs(C.Q(C.Shoulder) - Shoulder)), FMath::Abs(C.Q(C.Shoulder) - Shoulder) < 1e-5);
	TestTrue(*FString::Printf(TEXT("an actuator it does not own is not touched: it follows its control (%.3f to %.3f rad)"), Elbow, C.Q(C.Elbow)),
		C.Q(C.Elbow) < Elbow - 0.3 && C.M->actuator_gainprm[C.Elbow * mjNGAIN] == 800.0);
	// A power loss on the rest of the robot, one of them named free of a brake.
	FCompiled	D;
	const int32 All[] = { D.Shoulder, D.Axle, D.Elbow };
	FStopSet	Loss;
	Run(D, Loss, 500, All, Nothing, Nothing);
	const double Braked = D.Q(D.Shoulder);
	Loss.Set({ Named(TEXT("axle_motor"), EMode::Off, true, 5.0) }, EMode::Off, true, NoSlipBrakeNm, { FString(TEXT("elbow_servo")) });
	Run(D, Loss, 500, All, Nothing, Nothing);
	TestTrue(*FString::Printf(TEXT("no power: the rest of the robot is braked where it stands (%.2e rad)"), FMath::Abs(D.Q(D.Shoulder) - Braked)), FMath::Abs(D.Q(D.Shoulder) - Braked) < 1e-3);
	TestTrue(*FString::Printf(TEXT("...but for the one named without a brake, which falls (%.2f rad)"), D.Q(D.Elbow)), D.Q(D.Elbow) > 0.1);
	// Power back: every one of them its own again.
	Loss.Set({}, EMode::None, false, NoSlipBrakeNm, {});
	Run(D, Loss, 2, All, Nothing, Nothing);
	TestTrue(TEXT("lifted: every actuator as authored, nothing kept"), D.M->actuator_gainprm[D.Shoulder * mjNGAIN] == 2000.0 && D.M->actuator_gainprm[D.Elbow * mjNGAIN] == 800.0 && Loss.IsEmpty());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopNoSlip, "Ramms.MuJoCo.Stop.NoSlipBrakeIsThePin", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopNoSlip::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	// Switched off behind a brake that does not slip, an actuator that can be pinned is pinned where it is commanded:
	// it does not creep at all, it carries its load as it did, nothing steps when the brake opens, and what it resumes
	// with is what it was pinned at. A plain motor (it cannot be pinned) gets the friction brake at that figure.
	const auto Nothing = [](int32) {};
	FCompiled  C;
	if (!C.IsReady())
	{
		AddError(TEXT("the model did not compile"));
		return false;
	}
	const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
	FStopSet	Stops;
	C.D->ctrl[C.Shoulder] = 0.2;
	C.D->ctrl[C.Axle] = -2.943;
	Run(C, Stops, 1500, All, Nothing, Nothing);
	const double  Stood = C.Q(C.Shoulder), Force = C.D->actuator_force[C.Shoulder], Axle = C.Q(C.Axle);
	FActuatorStop Arm = Named(TEXT("shoulder_servo"), EMode::Off, true, NoSlipBrakeNm);
	Arm.bNoSlip = true;
	FActuatorStop Crank = Named(TEXT("axle_motor"), EMode::Off, true, NoSlipBrakeNm);
	Crank.bNoSlip = true;
	Stops.Set({ Arm, Crank }, EMode::Off, true, NoSlipBrakeNm, {}, /*bInOthersNoSlip=*/true);
	double Most = 0.0, AxleForce = 0.0;
	Run(
		C, Stops, 15000, All, [&](int32) { C.D->ctrl[C.Shoulder] = -1.0; },
		[&](int32) {
			Most = FMath::Max(Most, FMath::Abs(C.Q(C.Shoulder) - Stood));
			AxleForce = FMath::Max(AxleForce, FMath::Abs(C.D->actuator_force[C.Axle]));
		});
	const FActuatorStop* E = Stops.Stops.Find(TEXT("shoulder_servo"));
	TestTrue(*FString::Printf(TEXT("30 s behind a brake that does not slip: the arm moved %.2e rad"), Most), Most < 1e-6);
	TestTrue(*FString::Printf(TEXT("...carrying its load as it did (%.2f N.m, %.2f before)"), C.D->actuator_force[C.Shoulder], Force), FMath::IsNearlyEqual(C.D->actuator_force[C.Shoulder], Force, 1e-3));
	TestTrue(*FString::Printf(TEXT("...and what it resumes with is what it was pinned at (%.4f)"), E ? E->ResumeCtrl : -1.0), E && E->bResumeKnown && FMath::IsNearlyEqual(E->ResumeCtrl, 0.2, 1e-9));
	TestTrue(*FString::Printf(TEXT("a plain motor is switched off (force %.2e) and friction-braked (moved %.2e rad)"), AxleForce, FMath::Abs(C.Q(C.Axle) - Axle)),
		AxleForce == 0.0 && FMath::Abs(C.Q(C.Axle) - Axle) < 2e-3);
	TestTrue(TEXT("the rest of the robot, behind brakes that do not slip, is pinned too"), C.M->actuator_gainprm[C.Elbow * mjNGAIN] == 0.0);
	Stops.Set({ Named(TEXT("shoulder_servo"), EMode::None, false, NoSlipBrakeNm, E->ResumeCtrl) }, EMode::None, false, NoSlipBrakeNm, {});
	double Stepped = 0.0;
	Run(C, Stops, 500, All, Nothing, [&](int32) { Stepped = FMath::Max(Stepped, FMath::Abs(C.Q(C.Shoulder) - Stood)); });
	TestTrue(*FString::Printf(TEXT("the brake opened: nothing steps (%.2e rad)"), Stepped), Stepped < 1e-5);
	return true;
}

namespace RammsMjStopTest
{
	// A second model, for what the first has none of: a servo with a force range pressing its arm against a stop (its
	// joint's range), and a loaded crank on a servo of its joint's RATE (a wheel on a <velocity> actuator).
	const char* const PressModelXml = R"MJCF(
<mujoco>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"/>
  <worldbody>
    <body name="press" pos="0 0 1">
      <joint name="press_joint" type="hinge" axis="0 1 0" damping="0.5" range="-0.3 0.3" limited="true"/>
      <geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.03" mass="1"/>
    </body>
    <body name="roller" pos="0 1 1">
      <joint name="roller_joint" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="2"/>
    </body>
  </worldbody>
  <actuator>
    <position name="press_servo" joint="press_joint" kp="2000" kv="60" ctrlrange="-2 2" forcerange="-200 200"/>
    <velocity name="roller_rate" joint="roller_joint" kv="40"/>
  </actuator>
</mujoco>
)MJCF";

	struct FPressModel
	{
		mjModel* M = nullptr;
		mjData*	 D = nullptr;
		int32	 Press = -1, Roller = -1;
		FPressModel()
		{
			char	Error[512] = {};
			mjSpec* Spec = mj_parseXMLString(PressModelXml, nullptr, Error, sizeof(Error));
			if (Spec)
			{
				M = mj_compile(Spec, nullptr);
				mj_deleteSpec(Spec);
			}
			if (M)
			{
				D = mj_makeData(M);
				Press = mj_name2id(M, mjOBJ_ACTUATOR, "press_servo");
				Roller = mj_name2id(M, mjOBJ_ACTUATOR, "roller_rate");
			}
		}
		~FPressModel()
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
		bool   IsReady() const { return M && D && Press >= 0 && Roller >= 0; }
		double Q(int32 Actuator) const { return D->qpos[M->jnt_qposadr[M->actuator_trnid[2 * Actuator]]]; }
		/** Steps with the stop kept around each (as Run above). */
		void Run(FStopSet& Stops, int32 Steps, TFunctionRef<void(int32)> Write, TFunctionRef<void(int32)> After)
		{
			const int32 Owned[] = { Press, Roller };
			for (int32 k = 0; k < Steps; ++k)
			{
				Stops.ReadLoads(M, D);
				Stops.Restore(M);
				Stops.Apply(M, D, Owned, /*bAlive=*/true, [this](int32 Id, double Control) { D->ctrl[Id] = Control; });
				Write(k);
				mj_step(M, D);
				After(k);
			}
		}
	};

	FActuatorStop NoSlip(const TCHAR* Name)
	{
		FActuatorStop S = Named(Name, EMode::Off, true, NoSlipBrakeNm);
		S.bNoSlip = true;
		return S;
	}
} // namespace RammsMjStopTest

// Catches: a simulated power loss that drives a joint ON to wherever it was commanded, with the motor's whole force
// -- a brake that does not slip taken as the actuator pinned at its control, not as the joint held where it stands.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopBrakeWhereItStands, "Ramms.MuJoCo.Stop.ABrakeThatDoesNotSlipHoldsTheJointWhereItStands", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopBrakeWhereItStands::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	const auto Nothing = [](int32) {};
	{
		// In the middle of a move: the arm settled at 0.2 rad, told 1.2 in one step, the power lost a hundredth of a
		// second on with the arm on its way. It stops near where it was; it is not driven on to 1.2.
		FCompiled C;
		if (!C.IsReady())
		{
			AddError(TEXT("the model did not compile"));
			return false;
		}
		const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
		FStopSet	Stops;
		C.D->ctrl[C.Shoulder] = 0.2;
		Run(C, Stops, 1500, All, Nothing, Nothing);
		C.D->ctrl[C.Shoulder] = 1.2;
		Run(C, Stops, 5, All, Nothing, Nothing);
		const double At = C.Q(C.Shoulder), Rate = C.Qd(C.Shoulder);
		Stops.Set({ NoSlip(TEXT("shoulder_servo")) }, EMode::None, false, NoSlipBrakeNm, {});
		double Furthest = At;
		Run(C, Stops, 1500, All, Nothing, [&](int32) { Furthest = FMath::Max(Furthest, C.Q(C.Shoulder)); });
		const FActuatorStop* E = Stops.Stops.Find(TEXT("shoulder_servo"));
		AddInfo(FString::Printf(TEXT("power lost in a move from 0.2 to 1.2 rad, at %.3f rad and %.2f rad/s: it went on to %.3f at most and rests at %.3f, pinned at %.4f"), At, Rate, Furthest, C.Q(C.Shoulder), E ? E->Pin : -1.0));
		TestTrue(*FString::Printf(TEXT("(the arm was in the middle of its move: at %.3f rad, %.2f rad/s)"), At, Rate), At > 0.22 && At < 0.9 && Rate > 1.0);
		TestTrue(*FString::Printf(TEXT("the brake closed: it rests where it stood (%.3f rad, was %.3f)"), C.Q(C.Shoulder), At), FMath::Abs(C.Q(C.Shoulder) - At) < 0.03);
		TestTrue(*FString::Printf(TEXT("...stopped within what its own motion carries it (%.3f rad at most), not driven on to 1.2"), Furthest), Furthest < At + 0.25 && Furthest < 1.0);
		TestTrue(TEXT("...and what it resumes with is where it is pinned"), E && E->bResumeKnown && FMath::IsNearlyEqual(E->ResumeCtrl, E->Pin, 1e-9));
		// Power back on that command: nothing steps.
		const double Rest = C.Q(C.Shoulder);
		Stops.Set({ Named(TEXT("shoulder_servo"), EMode::None, false, NoSlipBrakeNm, E->ResumeCtrl) }, EMode::None, false, NoSlipBrakeNm, {});
		double Stepped = 0.0;
		Run(C, Stops, 500, All, Nothing, [&](int32) { Stepped = FMath::Max(Stepped, FMath::Abs(C.Q(C.Shoulder) - Rest)); });
		TestTrue(*FString::Printf(TEXT("power back with that command: nothing steps (%.2e rad)"), Stepped), Stepped < 1e-4);
	}
	{
		// Settled on its command under its load: pinned at that command, as before -- it carries its load as it did.
		FCompiled	C;
		const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
		FStopSet	Stops;
		C.D->ctrl[C.Shoulder] = 0.2;
		Run(C, Stops, 2500, All, Nothing, Nothing);
		const double Stood = C.Q(C.Shoulder), Force = C.D->actuator_force[C.Shoulder];
		Stops.Set({ NoSlip(TEXT("shoulder_servo")) }, EMode::None, false, NoSlipBrakeNm, {});
		Run(C, Stops, 1000, All, Nothing, Nothing);
		const FActuatorStop* E = Stops.Stops.Find(TEXT("shoulder_servo"));
		TestTrue(*FString::Printf(TEXT("settled under its load: pinned at its command (%.6f for 0.2), where it stood (%.2e rad off), the load as it was (%.3f N.m, %.3f before)"), E ? E->Pin : -1.0,
					 FMath::Abs(C.Q(C.Shoulder) - Stood), C.D->actuator_force[C.Shoulder], Force),
			E && FMath::IsNearlyEqual(E->Pin, 0.2, 1e-5) && FMath::Abs(C.Q(C.Shoulder) - Stood) < 1e-5 && FMath::IsNearlyEqual(C.D->actuator_force[C.Shoulder], Force, 1e-2));
	}
	{
		// Pressing on a stop at a force limit (a load cap in force: 20 N.m of its 200), far short of its command. The
		// power lost and the limit lifted in the same step: it goes on pressing with what it pressed with, not with
		// all it has.
		FPressModel P;
		if (!P.IsReady())
		{
			AddError(TEXT("the second model did not compile"));
			return false;
		}
		FStopSet	 Stops;
		const double Own[2] = { P.M->actuator_forcerange[2 * P.Press], P.M->actuator_forcerange[2 * P.Press + 1] };
		P.M->actuator_forcerange[2 * P.Press] = -20.0;
		P.M->actuator_forcerange[2 * P.Press + 1] = 20.0;
		P.D->ctrl[P.Press] = -1.0; // up against its range's end at -0.3
		P.Run(Stops, 1500, Nothing, Nothing);
		const double Before = P.D->actuator_force[P.Press], Where = P.Q(P.Press);
		Stops.Set({ NoSlip(TEXT("press_servo")) }, EMode::None, false, NoSlipBrakeNm, {});
		P.M->actuator_forcerange[2 * P.Press] = Own[0];
		P.M->actuator_forcerange[2 * P.Press + 1] = Own[1];
		double Most = 0.0;
		P.Run(Stops, 1000, Nothing, [&](int32) { Most = FMath::Max(Most, FMath::Abs(P.D->actuator_force[P.Press])); });
		AddInfo(FString::Printf(TEXT("pressing on a stop at a 20 N.m limit (%.2f N.m, at %.4f rad, told -1.0): the power lost and the limit lifted, it pressed with %.2f N.m at most, at %.4f rad"), Before, Where, Most, P.Q(P.Press)));
		TestTrue(*FString::Printf(TEXT("(it pressed at its limit: %.2f N.m)"), Before), FMath::IsNearlyEqual(FMath::Abs(Before), 20.0, 0.01));
		TestTrue(*FString::Printf(TEXT("the power lost, the limit lifted: it presses no harder than it did (%.2f N.m at most, 200 its own)"), Most), Most <= 21.0);
		TestTrue(*FString::Printf(TEXT("...where it stood (%.2e rad off)"), FMath::Abs(P.Q(P.Press) - Where)), FMath::Abs(P.Q(P.Press) - Where) < 1e-3);
	}
	{
		// The same, held under power within its limit (what an emergency stop asks for a motor whose torque is
		// limited as it latches: at its command only as far as the limit lets it press where it stands), the limit
		// lifted in the same step: it presses no harder, it stays where it is, and what it resumes with is where it
		// is pinned.
		FPressModel	 P;
		FStopSet	 Stops;
		const double Own[2] = { P.M->actuator_forcerange[2 * P.Press], P.M->actuator_forcerange[2 * P.Press + 1] };
		P.M->actuator_forcerange[2 * P.Press] = -20.0;
		P.M->actuator_forcerange[2 * P.Press + 1] = 20.0;
		P.D->ctrl[P.Press] = -1.0;
		P.Run(Stops, 1500, Nothing, Nothing);
		const double  Where = P.Q(P.Press);
		FActuatorStop Standing = Named(TEXT("press_servo"), EMode::Hold, false, NoSlipBrakeNm, -1.0);
		Standing.PinForceLo = -20.0;
		Standing.PinForceHi = 20.0;
		Stops.Set({ Standing }, EMode::None, false, NoSlipBrakeNm, {});
		P.M->actuator_forcerange[2 * P.Press] = Own[0];
		P.M->actuator_forcerange[2 * P.Press + 1] = Own[1];
		double Most = 0.0;
		P.Run(Stops, 1000, [&](int32) { P.D->ctrl[P.Press] = -1.5; }, [&](int32) { Most = FMath::Max(Most, FMath::Abs(P.D->actuator_force[P.Press])); });
		const FActuatorStop* E = Stops.Stops.Find(TEXT("press_servo"));
		TestTrue(*FString::Printf(TEXT("held within its limit, the limit lifted: it presses no harder than it did (%.2f N.m at most), where it stood (%.2e rad off)"), Most, FMath::Abs(P.Q(P.Press) - Where)),
			Most <= 21.0 && FMath::Abs(P.Q(P.Press) - Where) < 1e-3);
		TestTrue(*FString::Printf(TEXT("...pinned where it gives that force as it stands (%.4f; told -1.0), which is what it resumes with"), E ? E->Pin : 0.0),
			E && E->bResumeKnown && FMath::Abs(E->Pin - (Where - 20.0 / 2000.0)) < 2e-3 && FMath::IsNearlyEqual(E->ResumeCtrl, E->Pin, 1e-9));
		// Asked again every step with the place it was pinned at (as the robot base sends it once the backend has
		// said), it stays pinned there.
		const double Pin = E->Pin;
		for (int32 k = 0; k < 20; ++k)
		{
			Stops.Set({ Named(TEXT("press_servo"), EMode::Hold, false, NoSlipBrakeNm, Pin) }, EMode::None, false, NoSlipBrakeNm, {});
			P.Run(Stops, 1, Nothing, Nothing);
		}
		TestTrue(TEXT("...asked again every step, the place stands"), Stops.Stops.Find(TEXT("press_servo")) && Stops.Stops.Find(TEXT("press_servo"))->Pin == Pin);
		// A limit that is not binding changes nothing: the arm of the first model, settled on its command under
		// 9.8 N.m, held within 40: pinned at its command, to the bit.
		{
			FCompiled	C;
			const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
			FStopSet	Loose;
			C.D->ctrl[C.Shoulder] = 0.2;
			RammsMjStopTest::Run(C, Loose, 2000, All, Nothing, Nothing);
			FActuatorStop Within = Named(TEXT("shoulder_servo"), EMode::Hold, false, NoSlipBrakeNm, 0.2);
			Within.PinForceLo = -40.0;
			Within.PinForceHi = 40.0;
			Loose.Set({ Within }, EMode::None, false, NoSlipBrakeNm, {});
			RammsMjStopTest::Run(C, Loose, 5, All, Nothing, Nothing);
			TestTrue(TEXT("a limit that does not bind: held at its command, to the bit"), Loose.Stops.Find(TEXT("shoulder_servo")) && Loose.Stops.Find(TEXT("shoulder_servo"))->Pin == 0.2);
		}
		// (Held at its command instead with the limit lifted, it presses with all it has: the fault this is for.)
		FPressModel Q;
		FStopSet	AtCommand;
		Q.M->actuator_forcerange[2 * Q.Press] = -20.0;
		Q.M->actuator_forcerange[2 * Q.Press + 1] = 20.0;
		Q.D->ctrl[Q.Press] = -1.0;
		Q.Run(AtCommand, 1500, Nothing, Nothing);
		AtCommand.Set({ Named(TEXT("press_servo"), EMode::Hold) }, EMode::None, false, NoSlipBrakeNm, {});
		Q.M->actuator_forcerange[2 * Q.Press] = Own[0];
		Q.M->actuator_forcerange[2 * Q.Press + 1] = Own[1];
		double Hard = 0.0;
		Q.Run(AtCommand, 200, Nothing, [&](int32) { Hard = FMath::Max(Hard, FMath::Abs(Q.D->actuator_force[Q.Press])); });
		TestTrue(*FString::Printf(TEXT("(held at its command with the limit lifted it presses with %.0f N.m)"), Hard), Hard > 150.0);
	}
	{
		// The same, held under power (an emergency stop) with the limit left in force: pinned at its command, it
		// goes on pressing at the limit; what it resumes with is the command under which it gives that force where it
		// stands, so that with the hold let go and the limit lifted together nothing more is asked of it.
		FPressModel	 P;
		FStopSet	 Stops;
		const double Own[2] = { P.M->actuator_forcerange[2 * P.Press], P.M->actuator_forcerange[2 * P.Press + 1] };
		P.M->actuator_forcerange[2 * P.Press] = -20.0;
		P.M->actuator_forcerange[2 * P.Press + 1] = 20.0;
		P.D->ctrl[P.Press] = -1.0;
		P.Run(Stops, 1500, Nothing, Nothing);
		const double Where = P.Q(P.Press);
		Stops.Set({ Named(TEXT("press_servo"), EMode::Hold) }, EMode::None, false, NoSlipBrakeNm, {});
		P.Run(Stops, 500, Nothing, Nothing);
		const FActuatorStop* E = Stops.Stops.Find(TEXT("press_servo"));
		if (!TestTrue(TEXT("held: pinned at its command, a resume worked out"), E && E->bResumeKnown && FMath::IsNearlyEqual(E->Pin, -1.0, 1e-9)))
		{
			return false;
		}
		const double Resume = E->ResumeCtrl;
		TestTrue(*FString::Printf(TEXT("held at the limit: still pressing with it (%.2f N.m)"), P.D->actuator_force[P.Press]), FMath::IsNearlyEqual(FMath::Abs(P.D->actuator_force[P.Press]), 20.0, 0.01));
		TestTrue(*FString::Printf(TEXT("...and what it resumes with is not its pin but where it gives that force as it stands (%.4f; pinned at -1.0, standing at %.4f)"), Resume, Where),
			FMath::Abs(Resume - (Where - 20.0 / 2000.0)) < 2e-3);
		Stops.Set({ Named(TEXT("press_servo"), EMode::None, false, NoSlipBrakeNm, Resume) }, EMode::None, false, NoSlipBrakeNm, {});
		P.M->actuator_forcerange[2 * P.Press] = Own[0];
		P.M->actuator_forcerange[2 * P.Press + 1] = Own[1];
		double Most = 0.0;
		P.Run(Stops, 1000, Nothing, [&](int32) { Most = FMath::Max(Most, FMath::Abs(P.D->actuator_force[P.Press])); });
		TestTrue(*FString::Printf(TEXT("the hold let go and the limit lifted together: it presses no harder (%.2f N.m at most)"), Most), Most <= 21.0);
		// (Let go on its old pin instead, it would press with all it has: the fault the resume is for.)
		FPressModel Q;
		FStopSet	Old;
		Q.D->ctrl[Q.Press] = -1.0;
		Q.Run(Old, 1500, Nothing, Nothing);
		TestTrue(*FString::Printf(TEXT("(un-pinned on its old command with no limit it presses with %.0f N.m)"), FMath::Abs(Q.D->actuator_force[Q.Press])), FMath::Abs(Q.D->actuator_force[Q.Press]) > 150.0);
	}
	return true;
}

// Catches: a wheel on a servo of its joint's rate (a <velocity> actuator) given, for its stop brake, the servo
// pinned at rest -- a damper: no static hold, the wheel creeps under its load, and its motor is not off.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopRateServoBrake, "Ramms.MuJoCo.Stop.ARateServoIsBrakedNotDamped", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopRateServoBrake::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	const auto	Nothing = [](int32) {};
	FPressModel P;
	if (!P.IsReady())
	{
		AddError(TEXT("the second model did not compile"));
		return false;
	}
	// The roller's arm level: its weight asks 2.94 N.m of whatever holds it.
	FStopSet Stops;
	Stops.Set({ NoSlip(TEXT("roller_rate")) }, EMode::None, false, NoSlipBrakeNm, {});
	double Most = 0.0;
	P.Run(Stops, 2500, Nothing, [&](int32) { Most = FMath::Max(Most, FMath::Abs(P.D->actuator_force[P.Roller])); });
	TestEqual(TEXT("switched off behind a brake that does not slip: its motor gives nothing"), Most, 0.0);
	TestTrue(*FString::Printf(TEXT("...and the brake holds it where it stands: %.2e rad in 5 s (a damper would let it fall at load / kv: 0.37 rad)"), FMath::Abs(P.Q(P.Roller))), FMath::Abs(P.Q(P.Roller)) < 2e-3);
	// A brake with a figure under the load slips, as any brake.
	FPressModel Weak;
	FStopSet	Rated;
	Rated.Set({ Named(TEXT("roller_rate"), EMode::Off, true, 1.0) }, EMode::None, false, NoSlipBrakeNm, {});
	Weak.Run(Rated, 500, Nothing, Nothing);
	TestTrue(*FString::Printf(TEXT("a 1 N.m brake under 2.94 N.m slips (%.2f rad in 1 s)"), Weak.Q(Weak.Roller)), Weak.Q(Weak.Roller) > 0.2);
	// Held under power (an emergency stop's Hold on an actuator that is no wheel): a rate servo at rest, as it was.
	FPressModel Held;
	FStopSet	Hold;
	Held.D->ctrl[Held.Roller] = 3.0;
	Hold.Set({ Named(TEXT("roller_rate"), EMode::Hold) }, EMode::None, false, NoSlipBrakeNm, {});
	Held.Run(Hold, 50, Nothing, Nothing);
	const FActuatorStop* E = Hold.Stops.Find(TEXT("roller_rate"));
	TestTrue(TEXT("held under power, a rate servo is pinned at rest, not at the rate it was asked"), E && E->bPinTaken && E->Pin == 0.0);
	return true;
}

// Catches: the same stop asked again with no place given, before the place it was first given has been taken (two
// askings with no physics step between: a paused simulation, a game tick faster than the physics), losing that place.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopAskedTwice, "Ramms.MuJoCo.Stop.APlaceGivenStandsUntilItIsTaken", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopAskedTwice::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	const auto Nothing = [](int32) {};
	FCompiled  C;
	if (!C.IsReady())
	{
		AddError(TEXT("the model did not compile"));
		return false;
	}
	const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
	FStopSet	Stops;
	C.D->ctrl[C.Shoulder] = 0.1;
	Run(C, Stops, 800, All, Nothing, Nothing);
	Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Hold, false, NoSlipBrakeNm, 0.6) }, EMode::None, false, NoSlipBrakeNm, {});
	Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Hold) }, EMode::None, false, NoSlipBrakeNm, {});
	Run(C, Stops, 1500, All, Nothing, Nothing);
	const FActuatorStop* E = Stops.Stops.Find(TEXT("shoulder_servo"));
	TestTrue(*FString::Printf(TEXT("asked again before a step: pinned at the place first given (%.3f for 0.6; its control was 0.1)"), E ? E->Pin : -1.0), E && FMath::IsNearlyEqual(E->Pin, 0.6, 1e-9));
	// Once taken, asked again with no place it stays; with a new place it moves there.
	Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Hold) }, EMode::None, false, NoSlipBrakeNm, {});
	Run(C, Stops, 10, All, Nothing, Nothing);
	TestTrue(TEXT("taken, and asked again with no place: it stays"), E && FMath::IsNearlyEqual(Stops.Stops.Find(TEXT("shoulder_servo"))->Pin, 0.6, 1e-9));
	Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Hold, false, NoSlipBrakeNm, 0.3) }, EMode::None, false, NoSlipBrakeNm, {});
	Run(C, Stops, 10, All, Nothing, Nothing);
	TestTrue(TEXT("a new place given: pinned there"), FMath::IsNearlyEqual(Stops.Stops.Find(TEXT("shoulder_servo"))->Pin, 0.3, 1e-9));
	return true;
}

// Catches: one of the robot's actuators with no entry of its own (an arm's joint, which an IK commands ahead of where
// it is in the middle of a move) held at its command, so that it runs on to it after the stop; and a controller that
// writes such an actuator itself not finding where the stop pinned it (RammsMjArmLaws.h), so that it steps as the
// stop lifts.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopOtherWhereItStands, "Ramms.MuJoCo.Stop.AnActuatorWithoutAnEntryIsHeldWhereItStands", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopOtherWhereItStands::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	const auto Nothing = [](int32) {};
	// The shoulder driven as an IK drives an arm: its command a long way ahead of where it is (0.2 rad), every step;
	// stopped in the middle of the move, then written that command every step on. Held as one of the Others (an
	// emergency stop: the rest of the robot held) or, to compare, as a named entry held with no place given (at the
	// control in force).
	const auto Moving = [&](bool bAsOther, double& OutStood, double& OutRunOn, double& OutPin, double& OutStepped, bool& bOutLifted) {
		FCompiled C;
		if (!C.IsReady())
		{
			return false;
		}
		const int32			  All[] = { C.Shoulder, C.Axle, C.Elbow };
		const int32			  ArmIds[] = { C.Shoulder, C.Elbow };
		RammsMjArmLaws::FLaws Laws;
		Laws.Read(C.M, ArmIds);
		FStopSet Stops;
		C.D->ctrl[C.Shoulder] = 0.0;
		Run(C, Stops, 800, All, Nothing, Nothing);
		Run(C, Stops, 15, All, [&](int32) { C.D->ctrl[C.Shoulder] = C.Q(C.Shoulder) + 0.2; }, Nothing);
		OutStood = C.Q(C.Shoulder);
		const double Lead = C.Q(C.Shoulder) + 0.2;
		if (bAsOther)
		{
			Stops.Set({}, EMode::Hold, false, NoSlipBrakeNm, {});
		}
		else
		{
			Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Hold) }, EMode::None, false, NoSlipBrakeNm, {});
		}
		OutRunOn = 0.0;
		OutPin = NAN;
		Run(
			C, Stops, 1500, All,
			[&](int32 k) {
				if (k == 0)
				{
					Laws.PinnedAt(C.M, C.Shoulder, 0, OutPin); // (what a controller reads back, in the step the hold is first in force)
				}
				C.D->ctrl[C.Shoulder] = Lead;
			},
			[&](int32) { OutRunOn = FMath::Max(OutRunOn, FMath::Abs(C.Q(C.Shoulder) - OutStood)); });
		// Lifted, the controller writing what it read back: nothing steps.
		const double Held = C.Q(C.Shoulder);
		Stops.Set({}, EMode::None, false, NoSlipBrakeNm, {});
		OutStepped = 0.0;
		bOutLifted = true;
		const double Pin = OutPin;
		Run(
			C, Stops, 800, All,
			[&](int32 k) {
				double Unused = 0.0;
				if (k == 0)
				{
					bOutLifted = !Laws.PinnedAt(C.M, C.Shoulder, 0, Unused);
				}
				C.D->ctrl[C.Shoulder] = Pin;
			},
			[&](int32) { OutStepped = FMath::Max(OutStepped, FMath::Abs(C.Q(C.Shoulder) - Held)); });
		return true;
	};
	double StoodO = 0.0, RunOnO = 0.0, PinO = 0.0, SteppedO = 0.0, StoodN = 0.0, RunOnN = 0.0, PinN = 0.0, SteppedN = 0.0;
	bool   bLiftedO = false, bLiftedN = false;
	if (!Moving(true, StoodO, RunOnO, PinO, SteppedO, bLiftedO) || !Moving(false, StoodN, RunOnN, PinN, SteppedN, bLiftedN))
	{
		AddError(TEXT("the model did not compile"));
		return false;
	}
	AddInfo(FString::Printf(TEXT("stopped moving at %.3f rad: held as one of the Others it went on %.4f rad; held at its command %.4f"), StoodO, RunOnO, RunOnN));
	TestTrue(*FString::Printf(TEXT("before: in the middle of its move (%.3f rad)"), StoodO), StoodO > 0.05 && StoodO < 1.0);
	TestTrue(*FString::Printf(TEXT("a named entry held with no place runs on to its command (%.4f rad)"), RunOnN), RunOnN > 0.15);
	TestTrue(*FString::Printf(TEXT("one of the Others is held where it stood, not run on to its command (%.4f rad; at its command %.4f)"), RunOnO, RunOnN), RunOnO < 0.5 * RunOnN && RunOnO < 0.08);
	TestTrue(*FString::Printf(TEXT("a controller reads the pin from the model (%.4f)"), PinO), FMath::IsFinite(PinO));
	TestTrue(TEXT("lifted: the model no longer reads as pinned"), bLiftedO && bLiftedN);
	TestTrue(*FString::Printf(TEXT("lifted and commanded at the pin read back: nothing steps (%.2e rad)"), SteppedO), SteppedO < 1e-4);
	return true;
}

// Catches: a simulation reset under a stop that stays (a person's) leaving each pin where the joint was held before the
// reset, so that from its start the joint is driven back there (a run's worth of travel); a place named by a caller that
// has not seen the reset yet taken over where it stands; and the law's rest read wrong for a joint the stop left free.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjStopAfterReset, "Ramms.MuJoCo.Stop.AResetUnderAStopHoldsWhereItStandsAtTheStart", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjStopAfterReset::RunTest(const FString& Parameters)
{
	using namespace RammsMjStopTest;
	const auto Nothing = [](int32) {};
	// The shoulder held at 0.8 rad (named, under power) and the elbow at 0.6 (one of the Others); then the model reset to
	// its start (every joint at 0) under the same stop. bRetake: as the backend does once its clock has gone back.
	const auto Case = [&](bool bRetake, bool bStaleAsk, double& OutShoulder, double& OutElbow) {
		FCompiled C;
		if (!C.IsReady())
		{
			return false;
		}
		const int32 All[] = { C.Shoulder, C.Axle, C.Elbow };
		FStopSet	Stops;
		C.D->ctrl[C.Shoulder] = 0.8;
		C.D->ctrl[C.Elbow] = 0.6;
		Run(C, Stops, 1500, All, Nothing, Nothing);
		Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Hold, false, NoSlipBrakeNm, 0.8) }, EMode::Hold, false, NoSlipBrakeNm, {});
		Run(C, Stops, 200, All, Nothing, Nothing);
		mj_resetData(C.M, C.D);
		mj_forward(C.M, C.D);
		if (bRetake)
		{
			Stops.Retake();
			Stops.bResetSeen = true;
		}
		if (bStaleAsk)
		{
			// The robot base, not yet aware of the reset, asks the same stop again with the place it gave before.
			Stops.Set({ Named(TEXT("shoulder_servo"), EMode::Hold, false, NoSlipBrakeNm, 0.8) }, EMode::Hold, false, NoSlipBrakeNm, {});
		}
		Run(C, Stops, 1000, All, Nothing, Nothing);
		OutShoulder = C.Q(C.Shoulder);
		OutElbow = C.Q(C.Elbow);
		return true;
	};
	double ShoulderOld = 0.0, ElbowOld = 0.0, Shoulder = 0.0, Elbow = 0.0, ShoulderStale = 0.0, ElbowStale = 0.0;
	if (!Case(false, false, ShoulderOld, ElbowOld) || !Case(true, false, Shoulder, Elbow) || !Case(true, true, ShoulderStale, ElbowStale))
	{
		AddError(TEXT("the model did not compile"));
		return false;
	}
	TestTrue(*FString::Printf(TEXT("kept as it was, the reset joints are driven back to where they were held (%.3f, %.3f rad)"), ShoulderOld, ElbowOld), ShoulderOld > 0.6 && ElbowOld > 0.4);
	TestTrue(*FString::Printf(TEXT("taken afresh: each held where it stands at the start (%.4f, %.4f rad)"), Shoulder, Elbow), FMath::Abs(Shoulder) < 0.05 && FMath::Abs(Elbow) < 0.05);
	TestTrue(*FString::Printf(TEXT("...and a place asked by a caller that has not seen the reset is not taken (%.4f, %.4f rad)"), ShoulderStale, ElbowStale),
		FMath::Abs(ShoulderStale) < 0.05 && FMath::Abs(ElbowStale) < 0.05);
	// The law's rest: for a position servo, its joint where it stands.
	{
		FCompiled			  C;
		const int32			  Ids[] = { C.Shoulder };
		RammsMjArmLaws::FLaws Laws;
		Laws.Read(C.M, Ids);
		C.D->qpos[C.M->jnt_qposadr[C.M->actuator_trnid[2 * C.Shoulder]]] = 0.37;
		mj_forward(C.M, C.D);
		double Rest = 0.0;
		TestTrue(*FString::Printf(TEXT("a servo's rest where it stands (%.4f for 0.37)"), Rest), Laws.RestingAt(C.M, C.D, C.Shoulder, 0, Rest) && FMath::IsNearlyEqual(Rest, 0.37, 1e-9));
	}
	return true;
}

// The scene's noslip pass while a wheel brake is closed (RammsMjNoSlip.h), on small robots: a 40 kg box on four 8 kg
// cylinder wheels on a plane, gravity tilted 12 deg along the robot so that the slope pulls each braked wheel's tyre
// along the ground (3.7 N.m of the wheel's 100 N.m brake). Each robot's stop is kept and its vote cast around every
// mj_step as the backend's pre-step callback keeps them, one robot after the other.
namespace RammsMjNoSlipTest
{
	using namespace RammsMjHold;

	/** That many robots (one or two), side by side 2 m apart; Option: more of the model's <option>. */
	FString RobotsXml(int32 Robots, const TCHAR* Option)
	{
		const double Slope = FMath::DegreesToRadians(12.0);
		FString		 Xml = FString::Printf(TEXT("<mujoco><option timestep='0.002' gravity='%.6f 0 %.6f' integrator='implicitfast' cone='elliptic' %s/><worldbody>")
											   TEXT("<geom name='floor' type='plane' size='0 0 1'/>"),
				 9.81 * FMath::Sin(Slope), -9.81 * FMath::Cos(Slope), Option);
		FString		 Actuators;
		for (int32 R = 0; R < Robots; ++R)
		{
			Xml += FString::Printf(TEXT("<body name='chassis%d' pos='0 %d 0.15'><freejoint/><geom type='box' size='0.3 0.2 0.05' mass='40'/>"), R, 2 * R);
			const TCHAR* Corners[] = { TEXT("fl"), TEXT("fr"), TEXT("rl"), TEXT("rr") };
			const double X[] = { 0.25, 0.25, -0.25, -0.25 };
			const double Y[] = { 0.26, -0.26, 0.26, -0.26 };
			for (int32 W = 0; W < 4; ++W)
			{
				Xml += FString::Printf(TEXT("<body pos='%.2f %.2f -0.05'><joint name='axle%d_%s' type='hinge' axis='0 1 0'/>")
										   TEXT("<geom type='cylinder' size='0.1 0.03' euler='90 0 0' mass='8'/></body>"),
					X[W], Y[W], R, Corners[W]);
				Actuators += FString::Printf(TEXT("<motor name='wheel%d_%s' joint='axle%d_%s' ctrlrange='-50 50'/>"), R, Corners[W], R, Corners[W]);
			}
			Xml += TEXT("</body>");
		}
		return Xml + TEXT("</worldbody><actuator>") + Actuators + TEXT("</actuator></mujoco>");
	}

	/** The model compiled, with its data; freed with the scope. */
	struct FRobots
	{
		mjModel*	  M = nullptr;
		mjData*		  D = nullptr;
		int32		  Count = 0;
		TArray<int32> Wheels[2];
		int32		  Root[2] = { INDEX_NONE, INDEX_NONE }; // each chassis' free joint's qpos
		FRobots(int32 InRobots, const TCHAR* Option = TEXT(""))
			: Count(InRobots)
		{
			char	Error[512] = {};
			mjSpec* Spec = mj_parseXMLString(TCHAR_TO_UTF8(*RobotsXml(InRobots, Option)), nullptr, Error, sizeof(Error));
			if (Spec)
			{
				M = mj_compile(Spec, nullptr);
				mj_deleteSpec(Spec);
			}
			if (M)
			{
				D = mj_makeData(M);
				for (int32 R = 0; R < Count && R < 2; ++R)
				{
					const int32 Body = mj_name2id(M, mjOBJ_BODY, TCHAR_TO_UTF8(*FString::Printf(TEXT("chassis%d"), R)));
					Root[R] = Body >= 0 && M->body_jntnum[Body] > 0 ? M->jnt_qposadr[M->body_jntadr[Body]] : INDEX_NONE;
					for (const TCHAR* Corner : { TEXT("fl"), TEXT("fr"), TEXT("rl"), TEXT("rr") })
					{
						Wheels[R].Add(mj_name2id(M, mjOBJ_ACTUATOR, TCHAR_TO_UTF8(*FString::Printf(TEXT("wheel%d_%s"), R, Corner))));
					}
				}
			}
		}
		~FRobots()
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
		bool IsReady() const
		{
			if (!M || !D || Count < 1 || Count > 2)
			{
				return false;
			}
			for (int32 R = 0; R < Count; ++R)
			{
				if (Wheels[R].Num() != 4 || Wheels[R].Contains(INDEX_NONE) || Root[R] == INDEX_NONE)
				{
					return false;
				}
			}
			return true;
		}
		/** Robot R's chassis on the ground plane (m). */
		FVector2D Place(int32 R) const { return FVector2D(D->qpos[Root[R]], D->qpos[Root[R] + 1]); }
	};

	/** Robot R's wheels switched off and braked (an emergency stop), each brake rated Nm. */
	void Brake(FStopSet& Stops, int32 R, double Nm)
	{
		TArray<FActuatorStop> Named;
		for (const TCHAR* Corner : { TEXT("fl"), TEXT("fr"), TEXT("rl"), TEXT("rr") })
		{
			FActuatorStop S;
			S.Name = FString::Printf(TEXT("wheel%d_%s"), R, Corner);
			S.Mode = EMode::Off;
			S.bBrake = true;
			S.BrakeTorque = Nm;
			Named.Add(MoveTemp(S));
		}
		Stops.Set(MoveTemp(Named), EMode::None, false, NoSlipBrakeNm, {});
	}

	/** Steps with each robot's stop kept and its vote cast before each, robot 0 first. After(k): after each step. */
	void Run(FRobots& C, FStopSet* Stops, RammsMjNoSlip::FVotes& Votes, int32 Mode, int32 Steps, TFunctionRef<void(int32)> After)
	{
		for (int32 k = 0; k < Steps; ++k)
		{
			for (int32 R = 0; R < C.Count; ++R)
			{
				Stops[R].ReadLoads(C.M, C.D);
				Stops[R].Restore(C.M);
				Stops[R].Apply(C.M, C.D, C.Wheels[R], /*bAlive=*/true, [&C](int32 Id, double Control) { C.D->ctrl[Id] = Control; });
				Votes.Vote(C.M, C.D->time, &Stops[R], RammsMjNoSlip::Wants(Mode, true, Stops[R].AnyBrakeWritten(C.M), false), RammsMjNoSlip::DefaultIterations,
					RammsMjNoSlip::DefaultTolerance);
			}
			mj_step(C.M, C.D);
			After(k);
		}
	}

	/** Creep (cm/min) of robot R over Seconds, from where it stands now. */
	double Creep(FRobots& C, FStopSet* Stops, RammsMjNoSlip::FVotes& Votes, int32 Mode, int32 R, double Seconds)
	{
		const FVector2D From = C.Place(R);
		Run(C, Stops, Votes, Mode, FMath::RoundToInt(Seconds / C.M->opt.timestep), [](int32) {});
		return 100.0 * FVector2D::Distance(C.Place(R), From) * 60.0 / Seconds;
	}
} // namespace RammsMjNoSlipTest

// Catches: the pass not switched on under a stop brake, or switched on without one; and a brake's load misread under it.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjNoSlipHolds, "Ramms.MuJoCo.Stop.NoSlipHoldsABrakedRobotOnASlope", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjNoSlipHolds::RunTest(const FString& Parameters)
{
	using namespace RammsMjNoSlipTest;
	// Braked on the slope for 4 s (it settles), then 20 s measured: with the switch at 1 (the default) and at 0.
	double		 Crept[2] = {};
	double		 Load[2] = {};
	bool		 bRead[2] = {};
	int32		 MostIterations[2] = {};
	const double Asked = 72.0 * 9.81 * FMath::Sin(FMath::DegreesToRadians(12.0)) / 4.0 * 0.1;
	for (int32 Case = 0; Case < 2; ++Case)
	{
		const int32 Mode = Case == 0 ? 1 : 0;
		FRobots		C(1);
		if (!C.IsReady())
		{
			AddError(TEXT("the model did not compile"));
			return false;
		}
		FStopSet			  Stops[1];
		RammsMjNoSlip::FVotes Votes;
		Brake(Stops[0], 0, 100.0);
		Run(C, Stops, Votes, Mode, 2000, [&](int32) { MostIterations[Case] = FMath::Max(MostIterations[Case], C.M->opt.noslip_iterations); });
		Crept[Case] = Creep(C, Stops, Votes, Mode, 0, 20.0);
		const FActuatorStop* E = Stops[0].Stops.Find(TEXT("wheel0_fl"));
		Load[Case] = E ? FMath::Abs(E->Load) : 0.0;
		bRead[Case] = E && E->bLoadRead;
	}
	AddInfo(FString::Printf(TEXT("braked on 12 deg: %.4f cm/min with the pass, %.3f without; a front brake's load %.2f / %.2f N.m of %.2f asked"), Crept[0], Crept[1], Load[0], Load[1], Asked));
	TestTrue(*FString::Printf(TEXT("with the pass (switch 1) a braked robot on 12 deg creeps under 0.01 cm/min (%.4f)"), Crept[0]), Crept[0] < 0.01);
	TestTrue(*FString::Printf(TEXT("with the switch at 0 it creeps over 0.3 cm/min, as MuJoCo's soft friction gives (%.3f)"), Crept[1]), Crept[1] > 0.3);
	TestTrue(*FString::Printf(TEXT("...and the model's noslip pass is never touched then (most iterations %d)"), MostIterations[1]), MostIterations[1] == 0);
	TestTrue(*FString::Printf(TEXT("with it, it is on (%d iterations)"), MostIterations[0]), MostIterations[0] == RammsMjNoSlip::DefaultIterations);
	// (Each wheel carries about a quarter: 3.7 N.m, the same with the pass and without.)
	TestTrue(*FString::Printf(TEXT("the brake's load is read under the pass, near its share of the slope's pull (%.2f N.m for about %.2f)"), Load[0], Asked),
		bRead[0] && Load[0] > 0.5 * Asked && Load[0] < 1.5 * Asked);
	TestTrue(*FString::Printf(TEXT("...as it is without the pass (%.2f against %.2f N.m)"), Load[0], Load[1]), bRead[1] && FMath::IsNearlyEqual(Load[0], Load[1], 0.15 * Load[1]));
	return true;
}

// Catches: the model's own noslip values not put back once the brakes open (or put back at MuJoCo's defaults rather
// than the model's), a model authored with more than the pass asks for lowered, and a value set from elsewhere while
// the pass is on lost.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjNoSlipRelease, "Ramms.MuJoCo.Stop.NoSlipIsPutBackOnRelease", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjNoSlipRelease::RunTest(const FString& Parameters)
{
	using namespace RammsMjNoSlipTest;
	const auto Nothing = [](int32) {};
	// Authored 3 iterations at 1e-7: raised to 20 at 1e-10 while braked, back to 3 at 1e-7 the step after the release.
	{
		FRobots C(1, TEXT("noslip_iterations='3' noslip_tolerance='1e-7'"));
		if (!C.IsReady())
		{
			AddError(TEXT("the model did not compile"));
			return false;
		}
		FStopSet			  Stops[1];
		RammsMjNoSlip::FVotes Votes;
		Run(C, Stops, Votes, 2, 10, Nothing);
		TestTrue(TEXT("no brake: the model's own (3, 1e-7)"), C.M->opt.noslip_iterations == 3 && C.M->opt.noslip_tolerance == 1e-7 && !Votes.IsRaised(C.M));
		Brake(Stops[0], 0, 100.0);
		Run(C, Stops, Votes, 2, 10, Nothing);
		TestTrue(*FString::Printf(TEXT("braked: raised (%d, %.0e)"), C.M->opt.noslip_iterations, C.M->opt.noslip_tolerance),
			C.M->opt.noslip_iterations == 20 && C.M->opt.noslip_tolerance == 1e-10 && Votes.IsRaised(C.M));
		// Set from elsewhere while raised (the simulate panel, a remote client): taken as the model's own from then on.
		C.M->opt.noslip_iterations = 7;
		Run(C, Stops, Votes, 2, 1, Nothing);
		TestTrue(*FString::Printf(TEXT("set from elsewhere while raised: raised again over it (%d, %.0e)"), C.M->opt.noslip_iterations, C.M->opt.noslip_tolerance),
			C.M->opt.noslip_iterations == 20 && C.M->opt.noslip_tolerance == 1e-10);
		Stops[0].Set({}, EMode::None, false, NoSlipBrakeNm, {});
		Run(C, Stops, Votes, 2, 1, Nothing);
		TestTrue(*FString::Printf(TEXT("the step after the release: the model's own again, the one set meanwhile (%d, %.0e)"), C.M->opt.noslip_iterations, C.M->opt.noslip_tolerance),
			C.M->opt.noslip_iterations == 7 && C.M->opt.noslip_tolerance == 1e-7 && !Votes.IsRaised(C.M));
		// Not raised, a value set from elsewhere is the model's own the next time it is raised.
		C.M->opt.noslip_iterations = 4;
		Brake(Stops[0], 0, 100.0);
		Run(C, Stops, Votes, 2, 5, Nothing);
		Stops[0].Set({}, EMode::None, false, NoSlipBrakeNm, {});
		Run(C, Stops, Votes, 2, 1, Nothing);
		TestTrue(*FString::Printf(TEXT("braked and let go again: back to the value set while it was off (%d)"), C.M->opt.noslip_iterations), C.M->opt.noslip_iterations == 4);
	}
	// Authored with more than the pass asks (50 iterations at 1e-12): kept as authored throughout.
	{
		FRobots C(1, TEXT("noslip_iterations='50' noslip_tolerance='1e-12'"));
		if (!C.IsReady())
		{
			AddError(TEXT("the model did not compile"));
			return false;
		}
		FStopSet			  Stops[1];
		RammsMjNoSlip::FVotes Votes;
		Brake(Stops[0], 0, 100.0);
		Run(C, Stops, Votes, 2, 10, Nothing);
		TestTrue(*FString::Printf(TEXT("a model authored with more is not lowered (%d, %.0e)"), C.M->opt.noslip_iterations, C.M->opt.noslip_tolerance),
			C.M->opt.noslip_iterations == 50 && C.M->opt.noslip_tolerance == 1e-12);
		Stops[0].Set({}, EMode::None, false, NoSlipBrakeNm, {});
		Run(C, Stops, Votes, 2, 1, Nothing);
		TestTrue(TEXT("...nor after"), C.M->opt.noslip_iterations == 50 && C.M->opt.noslip_tolerance == 1e-12);
	}
	// The switch at 0: a braked robot's model is never touched.
	{
		FRobots C(1, TEXT("noslip_iterations='3' noslip_tolerance='1e-7'"));
		if (!C.IsReady())
		{
			AddError(TEXT("the model did not compile"));
			return false;
		}
		FStopSet			  Stops[1];
		RammsMjNoSlip::FVotes Votes;
		Brake(Stops[0], 0, 100.0);
		Run(C, Stops, Votes, 0, 10, Nothing);
		TestTrue(TEXT("switch 0, braked: the model's own (3, 1e-7)"), C.M->opt.noslip_iterations == 3 && C.M->opt.noslip_tolerance == 1e-7 && !Votes.IsRaised(C.M));
	}
	return true;
}

// Catches: one robot letting go switching the pass off under another that is still braked (a save and restore per
// robot), in either order; a vote kept from a callback that no longer runs, or from before a reset.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjNoSlipTwo, "Ramms.MuJoCo.Stop.NoSlipStaysOnUntilEveryRobotLetsGo", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjNoSlipTwo::RunTest(const FString& Parameters)
{
	using namespace RammsMjNoSlipTest;
	const auto Nothing = [](int32) {};
	for (int32 First = 0; First < 2; ++First)
	{
		const int32 Second = 1 - First;
		FRobots		C(2);
		if (!C.IsReady())
		{
			AddError(TEXT("the model did not compile"));
			return false;
		}
		FStopSet			  Stops[2];
		RammsMjNoSlip::FVotes Votes;
		Brake(Stops[0], 0, 100.0);
		Brake(Stops[1], 1, 100.0);
		Run(C, Stops, Votes, 2, 2000, Nothing);
		// Robot First lets go; Second still braked: on, and Second still does not creep.
		Stops[First].Set({}, EMode::None, false, NoSlipBrakeNm, {});
		Run(C, Stops, Votes, 2, 1, Nothing);
		const bool	 bOnAfterOne = C.M->opt.noslip_iterations == 20 && Votes.IsRaised(C.M);
		const double Crept = Creep(C, Stops, Votes, 2, Second, 10.0);
		TestTrue(*FString::Printf(TEXT("robot %d let go first: still on for robot %d (%d iterations)"), First, Second, C.M->opt.noslip_iterations), bOnAfterOne);
		TestTrue(*FString::Printf(TEXT("...which still stands (%.4f cm/min)"), Crept), Crept < 0.01);
		Stops[Second].Set({}, EMode::None, false, NoSlipBrakeNm, {});
		Run(C, Stops, Votes, 2, 1, Nothing);
		TestTrue(*FString::Printf(TEXT("both let go (robot %d last): the model's own (%d)"), Second, C.M->opt.noslip_iterations), C.M->opt.noslip_iterations == 0 && !Votes.IsRaised(C.M));
	}
	// Votes alone, on one compiled model: a voter that stops voting (its callback gone) is forgotten after a while; one
	// from before a reset (its time later than the step's) is not counted.
	{
		FRobots C(1);
		if (!C.IsReady())
		{
			AddError(TEXT("the model did not compile"));
			return false;
		}
		RammsMjNoSlip::FVotes Votes;
		int32				  A = 0, B = 0;
		Votes.Vote(C.M, 5.0, &A, true, 20, 1e-10);
		Votes.Vote(C.M, 5.0, &B, false, 20, 1e-10);
		TestTrue(TEXT("one of two wants it: on"), C.M->opt.noslip_iterations == 20);
		Votes.Vote(C.M, 5.5, &B, false, 20, 1e-10);
		TestTrue(TEXT("...half a second on, A not heard from: still on"), C.M->opt.noslip_iterations == 20);
		Votes.Vote(C.M, 6.0 + 1e-6, &B, false, 20, 1e-10);
		TestTrue(*FString::Printf(TEXT("...past %.1f s not heard from: forgotten, off (%d)"), RammsMjNoSlip::StaleSeconds, C.M->opt.noslip_iterations),
			C.M->opt.noslip_iterations == 0 && !Votes.IsRaised(C.M));
		Votes.Vote(C.M, 5.0, &A, true, 20, 1e-10);
		Votes.Vote(C.M, 0.0, &B, false, 20, 1e-10);
		TestTrue(TEXT("a reset (the clock back to 0): A's vote from before it is not counted"), C.M->opt.noslip_iterations == 0);
		Votes.Vote(C.M, 0.0, &A, true, 20, 1e-10);
		TestTrue(TEXT("...until A votes again in that step"), C.M->opt.noslip_iterations == 20);
		Votes.Vote(C.M, 0.002, &A, false, 20, 1e-10);
		TestTrue(TEXT("...and off once it lets go"), C.M->opt.noslip_iterations == 0 && !Votes.IsRaised(C.M));
	}
	return true;
}

// Catches: the pass holding a brake that is rated under its load (it must still slip at the rate it did), and the
// switch's modes.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjNoSlipUnderrated, "Ramms.MuJoCo.Stop.AnUnderratedBrakeStillSlipsUnderNoSlip", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjNoSlipUnderrated::RunTest(const FString& Parameters)
{
	using namespace RammsMjNoSlipTest;
	// 2 N.m brakes under 3.7 N.m each: the robot runs down the slope, the same with the pass as without.
	double Gone[2] = {};
	int32  On[2] = {};
	for (int32 Case = 0; Case < 2; ++Case)
	{
		const int32 Mode = Case == 0 ? 2 : 0;
		FRobots		C(1);
		if (!C.IsReady())
		{
			AddError(TEXT("the model did not compile"));
			return false;
		}
		FStopSet			  Stops[1];
		RammsMjNoSlip::FVotes Votes;
		Brake(Stops[0], 0, 2.0);
		const FVector2D From = C.Place(0);
		Run(C, Stops, Votes, Mode, 1000, [](int32) {});
		Gone[Case] = 100.0 * FVector2D::Distance(C.Place(0), From);
		On[Case] = C.M->opt.noslip_iterations;
	}
	TestTrue(*FString::Printf(TEXT("a 2 N.m brake under 3.7 N.m slips with the pass on (%d iterations): %.1f cm in 2 s"), On[0], Gone[0]), On[0] == 20 && Gone[0] > 50.0);
	TestTrue(*FString::Printf(TEXT("...as far as without it (%.1f against %.1f cm)"), Gone[0], Gone[1]), FMath::IsNearlyEqual(Gone[0], Gone[1], 0.02 * Gone[1]));
	// The switch: 0 never; 1 under a stop brake; 2 under a stop brake or a drive's; a robot gone never.
	using RammsMjNoSlip::Wants;
	TestTrue(TEXT("switch 0: never"), !Wants(0, true, true, true));
	TestTrue(TEXT("switch 1: a stop brake, not a drive's"), Wants(1, true, true, false) && !Wants(1, true, false, true));
	TestTrue(TEXT("switch 2: either"), Wants(2, true, true, false) && Wants(2, true, false, true) && !Wants(2, true, false, false));
	TestTrue(TEXT("a robot gone: never"), !Wants(2, false, true, true) && !Wants(1, false, true, false));
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
