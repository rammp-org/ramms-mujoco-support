// Copyright Epic Games, Inc. All Rights Reserved.

// What a wheel's own leg turns it by, as a speed loop that follows its leg reads it in the compiled model
// (RammsMjLegFollow.h), on a small made-up robot compiled from MJCF: a body that floats, a leg hinged on it, a wheel
// hinged on the leg; and a second wheel hinged on the body itself. The velocities are those of the joint rates as
// they stand, not the ones MuJoCo last worked out; the carrier's turn comes off, the hub's motion over the body is
// rolled, the body's own motion is not the leg's; and what is no leg (a wheel on the body itself, a robot whose body
// does not float, a joint that is no hinge) is not followed.

#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"

#include "RammsMjLegFollow.h"

#include <mujoco/mujoco.h>

#if WITH_DEV_AUTOMATION_TESTS

namespace RammsMjLegFollowTest
{
	const char* const ModelXml = R"MJCF(
<mujoco>
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <worldbody>
    <body name="chassis" pos="0 0 1">
      <freejoint name="float"/>
      <geom type="box" size="0.3 0.2 0.05" mass="20"/>
      <body name="leg" pos="0.1 0.25 0">
        <joint name="hip" type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.3" size="0.02" mass="1"/>
        <body name="wheel" pos="0 0 -0.3">
          <joint name="axle" type="hinge" axis="0 1 0"/>
          <geom type="cylinder" size="0.1 0.02" euler="90 0 0" mass="1"/>
        </body>
      </body>
      <body name="fixed_wheel" pos="-0.2 -0.25 -0.1">
        <joint name="fixed_axle" type="hinge" axis="0 1 0"/>
        <geom type="cylinder" size="0.1 0.02" euler="90 0 0" mass="1"/>
      </body>
      <body name="slider" pos="0 0 0.1">
        <joint name="slide" type="slide" axis="1 0 0"/>
        <geom type="box" size="0.02 0.02 0.02" mass="0.2"/>
      </body>
    </body>
    <body name="post" pos="2 0 1">
      <body name="post_arm" pos="0 0 0">
        <joint name="post_hip" type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.3" size="0.02" mass="1"/>
        <body name="post_wheel" pos="0 0 -0.3">
          <joint name="post_axle" type="hinge" axis="0 1 0"/>
          <geom type="cylinder" size="0.1 0.02" euler="90 0 0" mass="1"/>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
)MJCF";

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
		bool  IsReady() const { return M && D; }
		int32 Joint(const char* Name) const { return mj_name2id(M, mjOBJ_JOINT, Name); }
		int32 Dof(const char* Name) const { return M->jnt_dofadr[Joint(Name)]; }
		int32 Body(const char* Name) const { return mj_name2id(M, mjOBJ_BODY, Name); }
	};
} // namespace RammsMjLegFollowTest

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsMjLegFollowRate, "Ramms.MuJoCo.LegFollow.TheLegsMotionAsTheJointRatesStand", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsMjLegFollowRate::RunTest(const FString& Parameters)
{
	using namespace RammsMjLegFollowTest;
	FCompiled C;
	if (!C.IsReady())
	{
		AddError(TEXT("the model did not compile"));
		return false;
	}
	const mjModel* M = C.M;
	mjData*		   D = C.D;
	const int32	   Float = C.Dof("float"), Hip = C.Dof("hip"), Axle = C.Dof("axle");
	const double   Radius = 0.1, LegLength = 0.3;

	// What is a leg and what is not.
	int32 Wheel = -1, Carrier = -1, Root = -1;
	TestTrue(TEXT("a wheel hinged on a link of a robot whose body floats: a leg to follow"), RammsMjLegFollow::Bodies(M, C.Joint("axle"), Wheel, Carrier, Root));
	TestTrue(TEXT("...its wheel, its carrier and the robot's body are those"), Wheel == C.Body("wheel") && Carrier == C.Body("leg") && Root == C.Body("chassis"));
	TestFalse(TEXT("a wheel hinged on the robot's body itself: no leg"), RammsMjLegFollow::Bodies(M, C.Joint("fixed_axle"), Wheel, Carrier, Root));
	TestFalse(TEXT("a slide: no wheel"), RammsMjLegFollow::Bodies(M, C.Joint("slide"), Wheel, Carrier, Root));
	TestFalse(TEXT("a wheel on a link of something that does not float: its root is no robot's body"), RammsMjLegFollow::Bodies(M, C.Joint("post_axle"), Wheel, Carrier, Root));
	TestFalse(TEXT("a link hinged on the robot's body is no wheel on a leg either"), RammsMjLegFollow::Bodies(M, C.Joint("hip"), Wheel, Carrier, Root));
	TestEqual(TEXT("no leg: nothing to follow"), RammsMjLegFollow::Rate(M, D, C.Dof("fixed_axle"), Radius), 0.0);
	TestEqual(TEXT("...on a post either"), RammsMjLegFollow::Rate(M, D, C.Dof("post_axle"), Radius), 0.0);

	// The body's velocities as MuJoCo gives them, for rates it has run its kinematics on: the same.
	mj_resetData(M, D);
	D->qpos[M->jnt_qposadr[C.Joint("hip")]] = 0.35;
	for (int32 k = 0; k < M->nv; ++k)
	{
		D->qvel[k] = 0.3 * FMath::Sin(1.7 * k + 0.4) + 0.1;
	}
	mj_forward(M, D);
	double Most = 0.0;
	for (const char* Name : { "chassis", "leg", "wheel", "fixed_wheel", "post_wheel" })
	{
		mjtNum Theirs[6];
		double Ours[6];
		mj_objectVelocity(M, D, mjOBJ_XBODY, C.Body(Name), Theirs, 0);
		RammsMjLegFollow::BodyVelocity(M, D, C.Body(Name), Ours);
		for (int32 k = 0; k < 6; ++k)
		{
			Most = FMath::Max(Most, FMath::Abs(Ours[k] - Theirs[k]));
		}
	}
	TestTrue(*FString::Printf(TEXT("with the kinematics run on these rates, a body's velocity is MuJoCo's own (%.2e off at most)"), Most), Most < 1e-12);

	// The rates changed since (a step run: MuJoCo's own are then a step old): ours are the new rates'.
	mj_resetData(M, D);
	mj_forward(M, D);
	const double Stale = RammsMjLegFollow::Rate(M, D, Axle, Radius);
	TestEqual(TEXT("at rest: nothing to follow"), Stale, 0.0);
	const double HipRate = 1.5;
	D->qvel[Hip] = HipRate; // (no mj_forward: as a step leaves it)
	{
		mjtNum Theirs[6];
		mj_objectVelocity(M, D, mjOBJ_XBODY, C.Body("leg"), Theirs, 0);
		TestTrue(TEXT("(MuJoCo's own velocity of the leg is still the old one: at rest)"), FMath::Abs(Theirs[1]) < 1e-12);
	}
	// The leg hangs straight down and swings at +1.5 rad/s about +Y: the carrier turns +1.5 about the axle, and the
	// hub, 0.3 m below the hip, moves at -0.45 m/s along +X (w x r). A wheel that spins +w about +Y rolls along +X,
	// so the hub's motion asks -0.45 / 0.1 of spin: -1.5 - 4.5 in all.
	const double Fresh = RammsMjLegFollow::Rate(M, D, Axle, Radius);
	TestTrue(*FString::Printf(TEXT("the leg swinging at %.1f rad/s: its turn taken off and its hub's motion rolled (%.4f rad/s for %.4f)"), HipRate, Fresh, -HipRate - HipRate * LegLength / Radius),
		FMath::IsNearlyEqual(Fresh, -HipRate - HipRate * LegLength / Radius, 1e-9));
	TestTrue(*FString::Printf(TEXT("...with no rolling radius, the carrier's turn alone (%.4f)"), RammsMjLegFollow::Rate(M, D, Axle, 0.0)), FMath::IsNearlyEqual(RammsMjLegFollow::Rate(M, D, Axle, 0.0), -HipRate, 1e-9));
	// The wheel's own spin is not its leg's motion.
	D->qvel[Axle] = 7.0;
	TestTrue(TEXT("the wheel's own spin changes nothing"), FMath::IsNearlyEqual(RammsMjLegFollow::Rate(M, D, Axle, Radius), Fresh, 1e-9));
	// Nor is the body's travel: carried along, the hub does not move over the body.
	D->qvel[Float + 0] = 0.8;
	D->qvel[Float + 1] = -0.3;
	D->qvel[Float + 2] = 0.2;
	TestTrue(*FString::Printf(TEXT("the body's own travel is not the leg's (%.6f)"), RammsMjLegFollow::Rate(M, D, Axle, Radius)), FMath::IsNearlyEqual(RammsMjLegFollow::Rate(M, D, Axle, Radius), Fresh, 1e-9));
	// The body turning about the vertical swings the hub round with it: over the body the hub still does not move.
	D->qvel[Float + 5] = 0.9;
	TestTrue(*FString::Printf(TEXT("...nor its turning about the vertical (%.6f)"), RammsMjLegFollow::Rate(M, D, Axle, Radius)), FMath::IsNearlyEqual(RammsMjLegFollow::Rate(M, D, Axle, Radius), Fresh, 1e-9));
	// The body pitching carries the link with it: the link's turn in the world is the body's and its own, and all
	// of it comes off the joint's rate (the hub's motion over the body is still the leg's alone).
	const double Pitching = 0.6;
	D->qvel[Float + 4] = Pitching;
	const double WithPitch = RammsMjLegFollow::Rate(M, D, Axle, Radius);
	TestTrue(*FString::Printf(TEXT("the body pitching at %.1f rad/s: the carrier's turn in the world comes off (%.4f for %.4f)"), Pitching, WithPitch, Fresh - Pitching), FMath::IsNearlyEqual(WithPitch, Fresh - Pitching, 1e-9));
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
