// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "RammsActuationBackend.h"

#include <mujoco/mujoco.h>

// What a wheel's own leg turns it by, read in the compiled MuJoCo model for a
// speed loop that follows its leg (FRammsVelocityServoExtras::bFollowLeg): the
// turn of the body the wheel hangs from about the wheel's axle, and the hub's
// motion over the robot's body. Plain MuJoCo: no Unreal object, so a small
// compiled model exercises it in the tests.
//
// WHEN IT IS READ. The loop runs before each mj_step, with the joint rates
// (qvel) the step before left. The bodies' velocities MuJoCo keeps (cvel) are
// not those: mj_step leaves them as its own start found them, one step older
// than the wheel's rate they are added to. A loop fed that way has the
// carrier's turn of a step ago in a target it compares with this step's wheel
// rate: on the link the wheel hangs from, the motor's reaction then carries a
// term in the CHANGE of that link's rate over one step, times the loop's gain
// -- which a light link with a stiff loop does not stand. So the velocities
// here are summed afresh from qvel, each joint's rate through its motion axis
// (cdof). The axes and the places they are resolved at (cdof, xpos, xaxis,
// xanchor, subtree_com) are still those of the step's start: they are off by
// what the bodies turned in one step, which is second order -- a rate times a
// step's angle -- where the rates themselves were first.
namespace RammsMjLegFollow
{
	/**
	 * The bodies a wheel's leg is read from, for the hinge Joint: the wheel's
	 * own, the one it hangs from (the carrier), and the robot's body. False
	 * where there is no leg to follow as this file reads one:
	 *  - Joint is no hinge;
	 *  - the wheel hangs from the world, or from the robot's body itself (no
	 *    link between them moves the hub under the robot, and the body's own
	 *    turn about the axle is the chassis pitching, which whoever commands
	 *    the wheel there has always left to the loop);
	 *  - the root of the wheel's tree does not float on one free joint (the
	 *    "robot's body" would then be a mount, a rail or a carrier's platform,
	 *    and the hub's motion over it is not the leg's alone).
	 * A caller then works the leg's part into its command itself, as before.
	 */
	inline bool Bodies(const mjModel* Model, int32 Joint, int32& OutWheel, int32& OutCarrier, int32& OutRoot)
	{
		if (!Model || Joint < 0 || Joint >= Model->njnt || Model->jnt_type[Joint] != mjJNT_HINGE)
		{
			return false;
		}
		OutWheel = Model->jnt_bodyid[Joint];
		OutCarrier = Model->body_parentid[OutWheel];
		OutRoot = Model->body_rootid[OutWheel];
		if (OutCarrier <= 0 || OutRoot <= 0 || OutCarrier == OutRoot)
		{
			return false;
		}
		return Model->body_jntnum[OutRoot] == 1 && Model->jnt_type[Model->body_jntadr[OutRoot]] == mjJNT_FREE;
	}

	/**
	 * A body's velocity as the joint rates stand NOW: rotation then translation,
	 * world axes, at the body's own frame origin (what mj_objectVelocity gives
	 * for mjOBJ_XBODY once mj_forward has run on these rates) -- summed from
	 * qvel through the motion axes of the last kinematics, not read from cvel
	 * (see the note at the top of this file).
	 */
	inline void BodyVelocity(const mjModel* Model, const mjData* Data, int32 Body, double Out[6])
	{
		double Com[6] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
		// The last dof of the nearest body up the tree that has one; from there
		// every dof the body's motion is made of, by dof_parentid.
		int32 With = Body;
		while (With > 0 && Model->body_dofnum[With] == 0)
		{
			With = Model->body_parentid[With];
		}
		for (int32 Dof = With > 0 ? Model->body_dofadr[With] + Model->body_dofnum[With] - 1 : -1; Dof >= 0; Dof = Model->dof_parentid[Dof])
		{
			const mjtNum* Axis = Data->cdof + 6 * Dof;
			const double  Rate = Data->qvel[Dof];
			for (int32 k = 0; k < 6; ++k)
			{
				Com[k] += Axis[k] * Rate;
			}
		}
		// From the tree's centre of mass, where the motion axes are taken, to
		// the body's origin: v + w x r.
		const mjtNum* At = Data->xpos + 3 * Body;
		const mjtNum* From = Data->subtree_com + 3 * Model->body_rootid[Body];
		const double  R[3] = { At[0] - From[0], At[1] - From[1], At[2] - From[2] };
		Out[0] = Com[0];
		Out[1] = Com[1];
		Out[2] = Com[2];
		Out[3] = Com[3] + Com[1] * R[2] - Com[2] * R[1];
		Out[4] = Com[4] + Com[2] * R[0] - Com[0] * R[2];
		Out[5] = Com[5] + Com[0] * R[1] - Com[1] * R[0];
	}

	/**
	 * What the leg of the wheel on the hinge at DofAdr turns it by this step
	 * (rad/s, the joint's sense; FRammsVelocityServoExtras::LegFollowRate): the
	 * carrier's turn about the axle taken off, and, with RollRadius > 0 (m),
	 * the spin that rolls the wheel as fast as its hub moves over the robot's
	 * body added. 0 where there is no leg to follow (Bodies).
	 */
	inline double Rate(const mjModel* Model, const mjData* Data, int32 DofAdr, double RollRadius)
	{
		if (!Model || !Data || DofAdr < 0 || DofAdr >= Model->nv)
		{
			return 0.0;
		}
		const int32 Joint = Model->dof_jntid[DofAdr];
		int32		Wheel = -1, Carrier = -1, Root = -1;
		if (!Bodies(Model, Joint, Wheel, Carrier, Root))
		{
			return 0.0;
		}
		double CarrierVel[6];
		BodyVelocity(Model, Data, Carrier, CarrierVel);
		const mjtNum* A = Data->xaxis + 3 * Joint;
		const FVector Axis(A[0], A[1], A[2]);
		const double  CarrierTurn = CarrierVel[0] * A[0] + CarrierVel[1] * A[1] + CarrierVel[2] * A[2];
		FVector		  HubOverBody = FVector::ZeroVector;
		if (RollRadius > 0.0)
		{
			double HubVel[6], RootVel[6];
			BodyVelocity(Model, Data, Wheel, HubVel);
			BodyVelocity(Model, Data, Root, RootVel);
			// The hub: the joint's anchor, a point on the axle, which the wheel's
			// own spin does not move. It moves at its body's v + w x r, and the
			// root's point where it is at the root's.
			const mjtNum* At = Data->xanchor + 3 * Joint;
			const mjtNum* P = Data->xpos + 3 * Wheel;
			const mjtNum* Q = Data->xpos + 3 * Root;
			const FVector FromWheel(At[0] - P[0], At[1] - P[1], At[2] - P[2]);
			const FVector FromRoot(At[0] - Q[0], At[1] - Q[1], At[2] - Q[2]);
			const FVector HubMoves = FVector(HubVel[3], HubVel[4], HubVel[5]) + FVector::CrossProduct(FVector(HubVel[0], HubVel[1], HubVel[2]), FromWheel);
			const FVector RootMoves = FVector(RootVel[3], RootVel[4], RootVel[5]) + FVector::CrossProduct(FVector(RootVel[0], RootVel[1], RootVel[2]), FromRoot);
			HubOverBody = HubMoves - RootMoves;
		}
		// Up is against gravity (the model's own; +Z where it has none, and exactly where it points straight down).
		const FVector Gravity(Model->opt.gravity[0], Model->opt.gravity[1], Model->opt.gravity[2]);
		FVector		  Up = FVector::UpVector;
		if (Gravity.X != 0.0 || Gravity.Y != 0.0 || Gravity.Z > 0.0)
		{
			Up = -Gravity.GetSafeNormal();
		}
		return FRammsVelocityServoExtras::LegFollowRate(CarrierTurn, HubOverBody, Axis, Up, RollRadius);
	}
} // namespace RammsMjLegFollow
