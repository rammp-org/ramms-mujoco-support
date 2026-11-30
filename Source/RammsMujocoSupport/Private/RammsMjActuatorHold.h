// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"

#include <mujoco/mujoco.h>

// A robot's stop kept in the compiled MuJoCo model, every physics step: an
// actuator switched off (its gain and bias zeroed: no force, whatever its
// control), an actuator pinned (the same servo law, deaf to its control: its
// gain's term moved into its bias at the control it is pinned at), and a brake
// closed on a joint (its dry friction raised and made hard). Plain MuJoCo: no
// Unreal object, so a small compiled model exercises it in the tests.
//
// What a step writes it puts back at the start of the next (Restore), before
// anything else that rewrites the model that step runs, and writes again at
// the end (Apply), after everything else: nothing else ever saves a stopped
// actuator's zeroed parameters as the actuator's own, and nothing here
// outlives a model compiled since (entries are bound again by name).
//
// A brake that does NOT slip (FActuatorStop::bNoSlip) is not the friction brake.
// MuJoCo's friction constraint is soft: under a steady load it creeps at about
// load x (1 - impedance) x timestep over the inertia its joint sees, and the
// impedance cannot go past 0.9999. On a wheel that is next to nothing. On a
// joint with little inertia of its own under a heavy load -- a leg joint of a
// closed linkage -- it is degrees in a minute. So where the actuator holds a
// position by its own law (a position servo), a brake that does not slip is a
// pin: that law, deaf to its control, pinned WHERE THE JOINT STANDS as the
// brake closes, under the load it stands under there (the control under which
// its law gives, with the joint where it is, the force that would have held
// the joint still in the step before: what the actuator gave, less what was
// left over to accelerate the joint -- StandingForce). A joint settled on its
// command is pinned at that command, and nothing sags. A joint that was short
// of its command -- in the middle of a move, at its force limit, blocked,
// pressing on the ground -- stays where it is, as under a brake; it is not
// driven on to where it was told. Nothing creeps and nothing steps when the
// brake opens; what it costs is that the actuator's force is then not zero
// while its "motor is off": the force stands for the brake's, and the brake
// "slips" past the actuator's own force range. A brake with a figure stays
// the friction brake, and slips past its figure; so does the brake of an
// actuator with no position to hold (a motor, a servo of its joint's rate:
// pinned, that one would be a damper, and a wheel on it would creep).

namespace RammsMjHold
{
	/** A brake that does not slip, N.m about its joint (N on a slide). */
	constexpr double NoSlipBrakeNm = 1.0e6;
	/** A stop brake's friction constraint: its impedance, and its time constant in steps. (MuJoCo's constraints
	 *  are soft: one carrying a steady load creeps at about the load times its regulariser over its damping, and
	 *  the regulariser is (1 - impedance) / impedance of the inverse inertia its joint sees. With no motor beneath
	 *  it a stop brake carries a slope's or a limb's whole load for as long as the robot is left, so it is as hard
	 *  as MuJoCo makes one: 0.9999, its largest impedance. At 0.999 a loaded arm crept 0.19 deg a minute; at this,
	 *  a tenth of that.) */
	constexpr double BrakeImpedance = 0.9999;
	constexpr double BrakeTimeConstSteps = 2.0;
	/** A brake's load is smoothed over this many steps (one step's force swings with the contacts'). */
	constexpr double LoadSmoothSteps = 8.0;

	enum class EMode : uint8
	{
		None,
		/** Pinned at a control. */
		Hold,
		/** No force. */
		Off
	};

	/** One actuator's stop, by its compiled name. */
	struct FActuatorStop
	{
		FString Name;
		EMode	Mode = EMode::None;
		bool	bBrake = false;
		/** What the brake holds against (N.m about the joint; N on a slide). */
		double BrakeTorque = NoSlipBrakeNm;
		/** In the actuator's control units. Hold: pin here (NaN: at the control in force as the hold begins; one
		 *  of the Others that holds a position, where its joint stands then, under the load it stands under).
		 *  None: staged as the stop lifts (NaN: what it was pinned at, else nothing). */
		double Command = NAN;
		/** The brake does not slip: where the actuator can be pinned, switched off and braked is the pin (see the
		 *  note at the top of this file). */
		bool bNoSlip = false;
		/** Hold: the most the pin may ask of the actuator, with the joint where it stands as the pin is taken (the
		 *  actuator's own force units; -max and max: no bound). The pin is brought as near the joint as keeps its
		 *  law's force within these: a torque limit in force as the hold began goes on bounding how hard the
		 *  actuator presses, though the limit itself is lifted. */
		double PinForceLo = -TNumericLimits<double>::Max();
		double PinForceHi = TNumericLimits<double>::Max();
		/** One of the robot's actuators that has no entry of its own (FStopSet's Others). */
		bool bOther = false;
		/** Its next pin is taken where its joint stands, whatever kind of hold it is (FStopSet::Retake: a simulation
		 *  reset put the robot back at its start). */
		bool bWhereItStands = false;

		// --- kept by FStopSet on the physics thread ---
		const mjModel* BoundIn = nullptr;
		int32		   Id = -1;
		/** The joint's dof (a hinge or slide the actuator drives directly), where a brake can close; -1: none. */
		int32 Dof = -1;
		int32 QposAdr = -1;
		/** Fixed gain, affine bias, no dynamics: it can be pinned. */
		bool bPinnable = false;
		/** ... and its law holds a position (its bias has a term in its length): pinned, it holds its joint. */
		bool bHoldsPosition = false;
		/** Fixed gain, no bias, no dynamics: a motor whose control is its force. */
		bool   bPlainMotor = false;
		bool   bPinTaken = false;
		double Pin = 0.0;
		/** The mode in force over the last step. */
		EMode Applied = EMode::None;
		/** What the last Apply wrote over, to put back. */
		bool   bWroteActuator = false;
		mjtNum GainPrm[mjNGAIN] = {};
		mjtNum BiasPrm[mjNBIAS] = {};
		bool   bWroteBrake = false;
		mjtNum Friction = 0.0;
		mjtNum Ref[mjNREF] = {};
		mjtNum Imp[mjNIMP] = {};
		/** What its brake carried over the last steps (the joint's force on its dof), and the control under which
		 *  the actuator's own law would carry it. */
		double Load = 0.0;
		bool   bLoadRead = false;
		double ResumeCtrl = 0.0;
		bool   bResumeKnown = false;
	};

	struct FStopSet
	{
		/** By compiled actuator name. */
		TMap<FString, FActuatorStop> Stops;
		/** Every actuator the robot owns that has no entry of its own. */
		EMode		  OthersMode = EMode::None;
		bool		  bOthersBrake = false;
		bool		  bOthersNoSlip = false;
		double		  OthersBrakeTorque = NoSlipBrakeNm;
		TSet<FString> OthersWithoutBrake;
		/** A simulation reset since the stop was last asked afresh (Retake): a place given meanwhile was given for the
		 *  robot as it stood before the reset, and is not taken. */
		bool bResetSeen = false;

		bool IsEmpty() const { return Stops.Num() == 0 && OthersMode == EMode::None; }

		/** Whether the last Apply closed a stop brake in Model: a joint's friction raised (not a pin). */
		bool AnyBrakeWritten(const mjModel* Model) const
		{
			for (const TPair<FString, FActuatorStop>& Pair : Stops)
			{
				if (Pair.Value.bWroteBrake && Pair.Value.BoundIn == Model)
				{
					return true;
				}
			}
			return false;
		}

		/**
		 * The robot is back at its start (a simulation reset under the stop): every pin is taken afresh where its joint
		 * stands now, and what each was pinned at or given before is forgotten. Without it a pin taken before the reset
		 * would drive its joint from the start back to where it was held.
		 */
		void Retake()
		{
			for (TPair<FString, FActuatorStop>& Pair : Stops)
			{
				FActuatorStop& E = Pair.Value;
				E.bPinTaken = false;
				E.Command = NAN;
				E.bWhereItStands = true;
			}
		}

		/** Replace the whole stop. An entry already in force keeps what it is pinned at unless its Command says
		 *  otherwise; an entry no longer asked for is lifted on the next step. bWhereTheyStand: every pin taken afresh
		 *  where its joint stands, as Retake (the robot base after a simulation reset). */
		void Set(TArray<FActuatorStop>&& Named, EMode InOthersMode, bool bInOthersBrake, double InOthersBrakeTorque, TSet<FString>&& InOthersWithoutBrake,
			bool bInOthersNoSlip = false, bool bWhereTheyStand = false)
		{
			bOthersNoSlip = bInOthersNoSlip;
			if (bResetSeen && !bWhereTheyStand)
			{
				// (Asked by a caller that has not seen the reset yet: the places it names are from before it.)
				for (FActuatorStop& New : Named)
				{
					New.Command = NAN;
				}
			}
			TSet<FString> Asked;
			for (FActuatorStop& New : Named)
			{
				Asked.Add(New.Name);
				FActuatorStop* Old = Stops.Find(New.Name);
				if (!Old)
				{
					Stops.Add(New.Name, MoveTemp(New));
					continue;
				}
				const bool bSameAsked = New.Mode == Old->Mode && !FMath::IsFinite(New.Command);
				if (!bSameAsked)
				{
					// A new kind of stop, or a place given: where it is pinned is taken afresh.
					Old->bPinTaken = false;
				}
				// (The same stop asked again with no place given, before the place it was first given
				// has been taken -- no step run between the two askings: that place stands.)
				if (!(bSameAsked && !Old->bPinTaken && FMath::IsFinite(Old->Command)))
				{
					Old->Command = New.Command;
				}
				Old->Mode = New.Mode;
				Old->bBrake = New.bBrake;
				Old->BrakeTorque = New.BrakeTorque;
				Old->bNoSlip = New.bNoSlip;
				Old->PinForceLo = New.PinForceLo;
				Old->PinForceHi = New.PinForceHi;
				Old->bOther = false;
			}
			for (TPair<FString, FActuatorStop>& Pair : Stops)
			{
				FActuatorStop& Entry = Pair.Value;
				if (!Entry.bOther && !Asked.Contains(Pair.Key))
				{
					// (Lifted on the next step, with what it was pinned at; then forgotten -- unless the rest of
					// the robot is stopped as a whole, which Apply then makes it part of.)
					Entry.Mode = EMode::None;
					Entry.bBrake = false;
					Entry.bNoSlip = false;
					Entry.PinForceLo = -TNumericLimits<double>::Max();
					Entry.PinForceHi = TNumericLimits<double>::Max();
					Entry.Command = NAN;
					Entry.bOther = true;
				}
			}
			OthersMode = InOthersMode;
			bOthersBrake = bInOthersBrake;
			OthersBrakeTorque = InOthersBrakeTorque;
			OthersWithoutBrake = MoveTemp(InOthersWithoutBrake);
			if (bWhereTheyStand)
			{
				Retake();
			}
			if (bWhereTheyStand || (Named.Num() == 0 && InOthersMode == EMode::None && !bInOthersBrake))
			{
				bResetSeen = false; // asked afresh since the reset (or nothing held any more)
			}
		}

		/** After a step, before Restore: what each closed stop brake carried in it. */
		void ReadLoads(const mjModel* Model, const mjData* Data)
		{
			const int32 First = Data->ne;
			const int32 End = FMath::Min<int32>(Data->ne + Data->nf, Data->nefc);
			for (TPair<FString, FActuatorStop>& Pair : Stops)
			{
				FActuatorStop& E = Pair.Value;
				if (E.BoundIn != Model || E.Id < 0 || E.Id >= Model->nu)
				{
					E.bLoadRead = false;
					E.bResumeKnown = false;
					continue;
				}
				bool bRead = false;
				if (E.bWroteBrake && E.Dof >= 0 && E.Dof < Model->nv)
				{
					for (int32 Row = First; Row < End; ++Row)
					{
						if (Data->efc_type[Row] == mjCNSTR_FRICTION_DOF && Data->efc_id[Row] == E.Dof)
						{
							const double Force = Data->efc_force[Row];
							E.Load = E.bLoadRead ? E.Load + (Force - E.Load) / LoadSmoothSteps : Force;
							bRead = true;
							break;
						}
					}
				}
				if (!bRead)
				{
					E.Load = 0.0;
				}
				E.bLoadRead = bRead;
				// The control under which the actuator's own law (as authored: what Apply saved) puts the brake's
				// load on the joint at rest: gear (g0 ctrl + b0 + b1 gear q) = load.
				E.bResumeKnown = false;
				if (E.Applied == EMode::Hold && E.bPinTaken)
				{
					// Pinned: what it is pinned at is what it carries its load at -- unless its force
					// was cut at its range in the step just run (a limit in force, a joint blocked short
					// of its pin): then the control under which its law gives that force where the
					// joint stands, so that nothing more is asked of it as the pin lets go.
					E.ResumeCtrl = E.Pin;
					E.bResumeKnown = true;
					const double G0 = E.GainPrm[0];
					if (E.bWroteActuator && E.bHoldsPosition && FMath::Abs(G0) > 1e-12)
					{
						const double Asked = G0 * E.Pin + E.BiasPrm[0] + E.BiasPrm[1] * Data->actuator_length[E.Id] + E.BiasPrm[2] * Data->actuator_velocity[E.Id];
						const double Gave = Data->actuator_force[E.Id];
						if (FMath::Abs(Asked - Gave) > 1e-6 * FMath::Max(1.0, FMath::Abs(Gave)))
						{
							E.ResumeCtrl = StandingControl(Model, Data, E, Gave);
						}
					}
				}
				else if (E.bWroteActuator && E.bPinnable && E.QposAdr >= 0 && E.QposAdr < Model->nq)
				{
					const double Gear = Model->actuator_gear[6 * E.Id];
					const double G0 = E.GainPrm[0];
					if (FMath::Abs(Gear) > 1e-12 && FMath::Abs(G0) > 1e-12)
					{
						const double Length = Gear * Data->qpos[E.QposAdr];
						E.ResumeCtrl = (E.Load / Gear - E.BiasPrm[0] - E.BiasPrm[1] * Length) / G0;
						if (Model->actuator_ctrllimited[E.Id])
						{
							E.ResumeCtrl = FMath::Clamp(E.ResumeCtrl, Model->actuator_ctrlrange[2 * E.Id], Model->actuator_ctrlrange[2 * E.Id + 1]);
						}
						E.bResumeKnown = true;
					}
				}
			}
		}

		/** At the start of a step: the model as it was before the last Apply. */
		void Restore(mjModel* Model)
		{
			for (TPair<FString, FActuatorStop>& Pair : Stops)
			{
				FActuatorStop& E = Pair.Value;
				if (E.BoundIn == Model && E.Id >= 0 && E.Id < Model->nu)
				{
					if (E.bWroteActuator)
					{
						FMemory::Memcpy(&Model->actuator_gainprm[E.Id * mjNGAIN], E.GainPrm, sizeof(E.GainPrm));
						FMemory::Memcpy(&Model->actuator_biasprm[E.Id * mjNBIAS], E.BiasPrm, sizeof(E.BiasPrm));
					}
					if (E.bWroteBrake && E.Dof >= 0 && E.Dof < Model->nv)
					{
						Model->dof_frictionloss[E.Dof] = E.Friction;
						FMemory::Memcpy(&Model->dof_solref[E.Dof * mjNREF], E.Ref, sizeof(E.Ref));
						FMemory::Memcpy(&Model->dof_solimp[E.Dof * mjNIMP], E.Imp, sizeof(E.Imp));
					}
				}
				// (Written into a model since recompiled: gone with it.)
				E.bWroteActuator = false;
				E.bWroteBrake = false;
			}
		}

		/**
		 * At the end of a step's preparation, after everything else that rewrites the model: every stop written
		 * for the step about to run. Owned: the actuators the robot owns (each without an entry of its own takes
		 * Others' stop). Stage(Id, Control): how a control is staged for an actuator. bAlive false: nothing is
		 * written and everything is forgotten (Restore has put the model back).
		 */
		template <typename StageType>
		void Apply(mjModel* Model, const mjData* Data, TConstArrayView<int32> Owned, bool bAlive, StageType&& Stage)
		{
			if (!bAlive)
			{
				Stops.Reset();
				OthersMode = EMode::None;
				return;
			}
			// The rest of the robot: an entry each, by name, while Others asks for anything.
			if (OthersMode != EMode::None || bOthersBrake)
			{
				TSet<int32> Named;
				for (TPair<FString, FActuatorStop>& Pair : Stops)
				{
					Bind(Pair.Value, Model);
					if (!Pair.Value.bOther && Pair.Value.Id >= 0)
					{
						Named.Add(Pair.Value.Id);
					}
				}
				for (const int32 Id : Owned)
				{
					if (Id < 0 || Id >= Model->nu || Named.Contains(Id))
					{
						continue;
					}
					const char* const Utf8 = mj_id2name(Model, mjOBJ_ACTUATOR, Id);
					if (!Utf8 || !*Utf8)
					{
						continue; // nameless: it cannot be found again in a model compiled later
					}
					FString Name(UTF8_TO_TCHAR(Utf8));
					if (!Stops.Contains(Name))
					{
						FActuatorStop& Added = Stops.Add(Name);
						Added.Name = MoveTemp(Name);
						Added.bOther = true;
					}
				}
			}
			for (auto It = Stops.CreateIterator(); It; ++It)
			{
				FActuatorStop& E = It.Value();
				Bind(E, Model);
				if (E.bOther)
				{
					const bool bFree = OthersWithoutBrake.Contains(E.Name);
					E.Mode = OthersMode;
					E.bBrake = bOthersBrake && !bFree && OthersMode != EMode::None;
					E.bNoSlip = bOthersNoSlip;
					E.BrakeTorque = OthersBrakeTorque;
				}
				if (E.Id < 0)
				{
					if (E.Mode == EMode::None && !E.bBrake)
					{
						It.RemoveCurrent();
					}
					continue;
				}
				EMode Mode = E.Mode;
				bool  bBrake = E.bBrake && E.Dof >= 0;
				// A brake that does not slip, on an actuator that holds a position by its own law, is the
				// pin: where the joint stands (see the note at the top of this file).
				bool bBrakePin = false;
				if (Mode == EMode::Off && E.bBrake && E.bNoSlip && E.bPinnable && E.bHoldsPosition)
				{
					Mode = EMode::Hold;
					bBrake = false;
					bBrakePin = true;
				}
				// What cannot be done as asked: a motor cannot be pinned (it is switched off and braked); an
				// actuator with no joint of its own to brake (a tendon's) is pinned where it stands instead.
				if (Mode == EMode::Hold && !E.bPinnable)
				{
					Mode = EMode::Off;
					bBrake = E.Dof >= 0;
				}
				else if (Mode == EMode::Off && E.bBrake && E.Dof < 0 && E.bPinnable)
				{
					Mode = EMode::Hold;
				}
				mjtNum* const Gain = &Model->actuator_gainprm[E.Id * mjNGAIN];
				mjtNum* const Bias = &Model->actuator_biasprm[E.Id * mjNBIAS];
				if (Mode == EMode::None)
				{
					if (E.Applied != EMode::None)
					{
						// Lifted: the command it begins with, staged for this very step.
						const double Begin = FMath::IsFinite(E.Command) ? E.Command : (E.Applied == EMode::Hold && E.bPinTaken ? E.Pin : NAN);
						if (FMath::IsFinite(Begin))
						{
							Stage(E.Id, Begin);
						}
					}
					E.Applied = EMode::None;
					E.bPinTaken = false;
					if (!bBrake)
					{
						It.RemoveCurrent();
						continue;
					}
				}
				else
				{
					FMemory::Memcpy(E.GainPrm, Gain, sizeof(E.GainPrm));
					FMemory::Memcpy(E.BiasPrm, Bias, sizeof(E.BiasPrm));
					E.bWroteActuator = true;
					if (Mode == EMode::Hold)
					{
						if (!E.bPinTaken)
						{
							// (A servo of the joint's rate is pinned at rest, not at the rate it was asked for.
							// A brake's pin: where the joint stands, under the load it stood under in the step
							// before. So is the pin of one of the robot's actuators that has no entry of its own
							// (an arm's joint, a gripper): what commands it -- an IK, a stow -- may lead the joint
							// by a good way in the middle of a move, and held at that command it would run on to
							// it after the stop.)
							const bool bRateServo = E.BiasPrm[1] == 0.0 && E.BiasPrm[2] < 0.0;
							const bool bWhereItStands = bBrakePin || ((E.bOther || E.bWhereItStands) && E.bHoldsPosition);
							E.Pin = FMath::IsFinite(E.Command) ? E.Command
															   : (bWhereItStands ? StandingControl(Model, Data, E, StandingForce(Model, Data, E))
																				 : (bRateServo ? 0.0 : Data->ctrl[E.Id]));
							if (!bBrakePin && E.bHoldsPosition && E.PinForceLo < E.PinForceHi)
							{
								// Held within a force (a torque limit in force as the hold began): the pin no
								// further from the joint than asks that force of the law where the joint stands.
								const double A = StandingControl(Model, Data, E, E.PinForceLo > -1e300 ? E.PinForceLo : -1e300);
								const double B = StandingControl(Model, Data, E, E.PinForceHi < 1e300 ? E.PinForceHi : 1e300);
								E.Pin = FMath::Clamp(E.Pin, FMath::Min(A, B), FMath::Max(A, B));
							}
							if (Model->actuator_ctrllimited[E.Id])
							{
								E.Pin = FMath::Clamp(E.Pin, Model->actuator_ctrlrange[2 * E.Id], Model->actuator_ctrlrange[2 * E.Id + 1]);
							}
							E.bPinTaken = true;
							E.bWhereItStands = false; // (once: taken where it stood at the start)
						}
						Gain[0] = 0.0;
						Bias[0] = E.BiasPrm[0] + E.GainPrm[0] * E.Pin;
					}
					else
					{
						FMemory::Memzero(Gain, mjNGAIN * sizeof(mjtNum));
						FMemory::Memzero(Bias, mjNBIAS * sizeof(mjtNum));
						if (E.bPlainMotor)
						{
							// (Its control is its torque: at nothing, so that none comes back with the motor.)
							Stage(E.Id, 0.0);
						}
						E.bPinTaken = false;
					}
					E.Applied = Mode;
				}
				if (bBrake)
				{
					mjtNum* const Ref = &Model->dof_solref[E.Dof * mjNREF];
					mjtNum* const Imp = &Model->dof_solimp[E.Dof * mjNIMP];
					E.Friction = Model->dof_frictionloss[E.Dof];
					FMemory::Memcpy(E.Ref, Ref, sizeof(E.Ref));
					FMemory::Memcpy(E.Imp, Imp, sizeof(E.Imp));
					E.bWroteBrake = true;
					Model->dof_frictionloss[E.Dof] = FMath::Max<double>(E.Friction, E.BrakeTorque);
					Ref[0] = BrakeTimeConstSteps * Model->opt.timestep;
					Ref[1] = 1.0;
					Imp[0] = Imp[1] = BrakeImpedance; // a friction constraint sits at the low end: no violation
				}
			}
		}

		/**
		 * The control under which E's own law (as authored: GainPrm and BiasPrm as Apply saved them) gives
		 * Force (the actuator's, its own units) with the joint where it stands now: g0 ctrl + b0 + b1 length
		 * = Force, the length from the joint's position as the step left it (not the step's start). Within
		 * the control's range. Where the law has no gain to solve with: the control in force.
		 */
		static double StandingControl(const mjModel* Model, const mjData* Data, const FActuatorStop& E, double Force)
		{
			const double G0 = E.GainPrm[0];
			if (!(FMath::Abs(G0) > 1e-12))
			{
				return Data->ctrl[E.Id];
			}
			const double Length = E.QposAdr >= 0 && E.QposAdr < Model->nq ? Model->actuator_gear[6 * E.Id] * Data->qpos[E.QposAdr] : Data->actuator_length[E.Id];
			double		 Control = (Force - E.BiasPrm[0] - E.BiasPrm[1] * Length) / G0;
			if (Model->actuator_ctrllimited[E.Id])
			{
				Control = FMath::Clamp(Control, Model->actuator_ctrlrange[2 * E.Id], Model->actuator_ctrlrange[2 * E.Id + 1]);
			}
			return Control;
		}

		/**
		 * The force E's actuator would have had to give in the step just run for its joint to stand still (the
		 * actuator's own units): what it gave, less the joint's share of what was left over to accelerate it
		 * (M qacc = qfrc_smooth + qfrc_constraint, about the joint, over the gear). At rest that is what it gave:
		 * the load it carries, a push against the ground or a stop included. In the middle of a move it is the
		 * load alone, without what the move asked. Within the actuator's own force range. An actuator with no
		 * joint of its own: what it gave.
		 */
		static double StandingForce(const mjModel* Model, const mjData* Data, const FActuatorStop& E)
		{
			double		 Force = Data->actuator_force[E.Id];
			const double Gear = Model->actuator_gear[6 * E.Id];
			if (E.Dof >= 0 && E.Dof < Model->nv && FMath::Abs(Gear) > 1e-12)
			{
				Force -= (Data->qfrc_smooth[E.Dof] + Data->qfrc_constraint[E.Dof]) / Gear;
			}
			if (Model->actuator_forcelimited[E.Id])
			{
				Force = FMath::Clamp(Force, Model->actuator_forcerange[2 * E.Id], Model->actuator_forcerange[2 * E.Id + 1]);
			}
			return Force;
		}

		/** An entry bound to Model, by its name. */
		static void Bind(FActuatorStop& E, const mjModel* Model)
		{
			if (E.BoundIn == Model)
			{
				return;
			}
			E.BoundIn = Model;
			E.bWroteActuator = E.bWroteBrake = false;
			E.bLoadRead = E.bResumeKnown = false;
			E.Dof = E.QposAdr = -1;
			E.bPinnable = E.bPlainMotor = E.bHoldsPosition = false;
			E.Id = E.Name.IsEmpty() ? -1 : mj_name2id(Model, mjOBJ_ACTUATOR, TCHAR_TO_UTF8(*E.Name));
			if (E.Id < 0 || E.Id >= Model->nu)
			{
				E.Id = -1;
				return;
			}
			const bool bStateless = Model->actuator_dyntype[E.Id] == mjDYN_NONE;
			const bool bFixed = Model->actuator_gaintype[E.Id] == mjGAIN_FIXED;
			E.bPinnable = bStateless && bFixed && Model->actuator_biastype[E.Id] == mjBIAS_AFFINE;
			E.bPlainMotor = bStateless && bFixed && Model->actuator_biastype[E.Id] == mjBIAS_NONE;
			E.bHoldsPosition = E.bPinnable && Model->actuator_biasprm[E.Id * mjNBIAS + 1] != 0.0;
			if (Model->actuator_trntype[E.Id] == mjTRN_JOINT)
			{
				const int32 Joint = Model->actuator_trnid[2 * E.Id];
				if (Joint >= 0 && Joint < Model->njnt && (Model->jnt_type[Joint] == mjJNT_HINGE || Model->jnt_type[Joint] == mjJNT_SLIDE))
				{
					E.Dof = Model->jnt_dofadr[Joint];
					E.QposAdr = Model->jnt_qposadr[Joint];
				}
			}
		}
	};
} // namespace RammsMjHold
