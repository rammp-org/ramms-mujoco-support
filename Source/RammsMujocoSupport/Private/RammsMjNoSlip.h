// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "HAL/CriticalSection.h"
#include "Misc/ScopeLock.h"

#include <mujoco/mujoco.h>

// MuJoCo's noslip pass, switched on in a compiled model while a robot in it holds a wheel brake closed.
//
// MuJoCo's friction is a soft constraint that acts on velocity alone: a friction row has damping and no position term,
// so a contact carrying a steady sideways load slides at a steady speed -- the load times its regulariser over its
// damping -- for as long as it is left. A braked wheel on a slope does not turn, but its tyre (an omni wheel's roller)
// slides on the ground: a robot stopped on a slope crept a centimetre or more a minute where a real one, at the friction
// it is given, would stand. The noslip pass solves the friction rows again after the main solve, without the
// regulariser and inside the same friction cones: the contacts' friction and the joints' friction loss (the brakes). A
// load inside its cone then holds; one past it slides as dry friction does, so a brake rated too low still slips and a
// tyre past its grip still slides.
//
// It is a scene option: it reaches every contact in the model and costs every step it runs. So it is on only while
// some robot asks for it, and the model's own (authored) values are back once none does. Each robot's backend votes
// from its own pre-step callback, every step, and the callbacks run one after another: so each voter's vote is kept,
// and the options are written from all of them (a plain save and restore per robot would leave the pass on when two
// robots let go in the other order). The physics thread; plain MuJoCo, so the tests run it on a small model.

namespace RammsMjNoSlip
{
	/** What a voter asks for while it wants the pass on (Ramms.MuJoCo.BrakeNoSlipIterations / ...Tolerance). */
	constexpr int32	 DefaultIterations = 20;
	constexpr double DefaultTolerance = 1e-10;

	/** A vote this much older than the step being voted on (simulated seconds) is forgotten: every voter whose callback
	 *  still runs votes every step, so a vote that old is from a callback that no longer does. */
	constexpr double StaleSeconds = 1.0;

	/**
	 * Whether a robot wants the pass on, by the switch (Ramms.MuJoCo.BrakeNoSlip): 0 never; 1 while one of its stop
	 * brakes is closed (an emergency stop, a power loss, or the brakes left closed after one); 2 also while its drive
	 * holds a wheel braked (SetMotorBrake). Never for a robot that is gone (bAlive false).
	 */
	inline bool Wants(int32 Mode, bool bAlive, bool bStopBrake, bool bHoldBrake)
	{
		return bAlive && Mode > 0 && (bStopBrake || (Mode >= 2 && bHoldBrake));
	}

	class FVotes
	{
	public:
		/**
		 * Voter's vote in Model at Time (the model's mjData::time as it votes), then Model's noslip options written:
		 * while any voter wants the pass, noslip_iterations at least the most any of them asks for and
		 * noslip_tolerance at most the least; once none does, the values the model had before the first of them. A
		 * voter leaves by voting false (a backend gone still votes false every step). True when the pass is raised in
		 * Model after this vote.
		 *
		 * The model's own values are read as it is first raised, so a value set from elsewhere while it was not (the
		 * simulate panel, a remote client) is the one put back. A raised model whose option is no longer what this
		 * wrote -- set from elsewhere while raised, or a model compiled since at the same address -- has what it holds
		 * now taken as its own, that option by itself. A vote from a later time than the one being cast (a reset, a model
		 * of a session before at the same address) or older than StaleSeconds (a callback that no longer runs) is not
		 * counted, and is forgotten.
		 */
		bool Vote(mjModel* Model, double Time, const void* Voter, bool bWant, int32 Iterations, double Tolerance)
		{
			if (!Model)
			{
				return false;
			}
			FScopeLock Guard(&Lock);
			FScene*	   Scene = Scenes.Find(Model);
			if (Scene)
			{
				if (Model->opt.noslip_iterations != Scene->WrittenIterations)
				{
					Scene->AuthoredIterations = Model->opt.noslip_iterations;
				}
				if (Model->opt.noslip_tolerance != Scene->WrittenTolerance)
				{
					Scene->AuthoredTolerance = Model->opt.noslip_tolerance;
				}
			}
			else
			{
				if (!bWant)
				{
					return false; // nothing raised and nothing asked: the model is left as it is
				}
				Scene = &Scenes.Add(Model);
				Scene->AuthoredIterations = Model->opt.noslip_iterations;
				Scene->AuthoredTolerance = Model->opt.noslip_tolerance;
			}
			if (bWant)
			{
				Scene->Wanting.Add(Voter, FWant{ Time, Iterations, Tolerance });
			}
			else
			{
				Scene->Wanting.Remove(Voter);
			}
			// (A vote from a later time is from before a reset; one too old, from a callback that no longer runs.)
			int32  Most = Scene->AuthoredIterations;
			mjtNum Least = Scene->AuthoredTolerance;
			for (auto It = Scene->Wanting.CreateIterator(); It; ++It)
			{
				const FWant& Want = It.Value();
				if (Want.Time > Time || Want.Time < Time - StaleSeconds)
				{
					It.RemoveCurrent();
					continue;
				}
				Most = FMath::Max(Most, Want.Iterations);
				Least = FMath::Min<mjtNum>(Least, Want.Tolerance);
			}
			if (Scene->Wanting.Num() == 0)
			{
				Model->opt.noslip_iterations = Scene->AuthoredIterations;
				Model->opt.noslip_tolerance = Scene->AuthoredTolerance;
				Scenes.Remove(Model);
				return false;
			}
			Model->opt.noslip_iterations = Most;
			Model->opt.noslip_tolerance = Least;
			Scene->WrittenIterations = Most;
			Scene->WrittenTolerance = Least;
			return true;
		}

		/** Whether the pass is raised in Model now (its votes as last counted). */
		bool IsRaised(const mjModel* Model) const
		{
			FScopeLock Guard(&Lock);
			return Scenes.Contains(Model);
		}

		/** Every backend's votes, in this process. */
		static FVotes& Get()
		{
			static FVotes Votes;
			return Votes;
		}

	private:
		struct FWant
		{
			double Time = 0.0;
			int32  Iterations = DefaultIterations;
			double Tolerance = DefaultTolerance;
		};
		/** A model the pass is raised in: what it had before, what was written, and who wants it. */
		struct FScene
		{
			int32					 AuthoredIterations = 0;
			mjtNum					 AuthoredTolerance = 0.0;
			int32					 WrittenIterations = 0;
			mjtNum					 WrittenTolerance = 0.0;
			TMap<const void*, FWant> Wanting;
		};
		mutable FCriticalSection	 Lock;
		TMap<const mjModel*, FScene> Scenes;
	};
} // namespace RammsMjNoSlip
