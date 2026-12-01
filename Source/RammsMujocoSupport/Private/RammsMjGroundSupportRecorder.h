// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "UObject/WeakObjectPtrTemplates.h"

#include <mujoco/mujoco.h>

struct FRammsMjGroundSupport;

/**
 * What URammsMjGroundSupportLibrary keeps between reads (RammsMjGroundSupportLibrary.cpp): one recorder per robot and
 * wheel set, recording every physics step's contacts on the robot after the step, in the engine's lock, for the last
 * KeepSeconds of simulated time; a read averages its steps over the window it asks for. Kept here, apart from the
 * library, so the tests can reach it with a model compiled and stepped by hand.
 *
 * Two kinds of reader. A consumer (GetGroundSupport: a drive, the level assist, a crossing) shares one recorder with
 * every consumer of the same wheel set, started by the first. A looker (PeekGroundSupport: a debug view, a trace)
 * never changes what a consumer is given: it reads the consumers' recorder where there is one, and otherwise one of
 * its own that no consumer is ever handed, and which stops recording (its steps dropped) once it is not read for
 * LookIdleSeconds of simulated time, so turning a view on once leaves no cost behind.
 */
namespace RammsMjGroundSupport
{
	/** The simulated time a recorder keeps, and so the longest window a read can average over (s). */
	inline constexpr double KeepSeconds = 1.0;

	/** A looker's own recorder not read for this long (simulated s) stops recording until it is read again. */
	inline constexpr double LookIdleSeconds = 1.0;

	/** One step's load on one robot body: a wheel's (Slot >= 0: its index among the wheels asked about) or another
	 *  body's (Slot < 0: -1 - its body id). */
	struct FStepLoad
	{
		int32  Slot = 0;
		double Force = 0.0;						// the step's contacts on it together (N)
		double Weighted[3] = { 0.0, 0.0, 0.0 }; // their points (MuJoCo world, m) weighted by their force
		double Friction = 0.0;					// their sliding friction coefficients, weighted likewise
		double Normal[3] = { 0.0, 0.0, 0.0 };	// their normals (MuJoCo world, out of what it bears on), weighted likewise
		int32  Contacts = 0;
	};

	struct FStep
	{
		double								   Dt = 0.0;
		double								   Com[3] = { 0.0, 0.0, 0.0 };
		TArray<FStepLoad, TInlineAllocator<8>> Loads;
	};

	/** A robot as one compiled model numbers it: its root body (MuJoCo's body_rootid) and each wheel's body. */
	struct FRobotIds
	{
		const mjModel* Model = nullptr;
		int32		   Root = INDEX_NONE;
		TArray<int32>  WheelBody;
	};

	/** One step's contacts on the robot, gathered per wheel and per other body, and its centre of mass. Under the
	 *  engine's lock. */
	void GatherStep(const FRobotIds& Ids, const mjModel* M, const mjData* D, FStep& Out);

	/** The last KeepSeconds of a robot's steps: recorded on the physics thread after every step, in the engine's
	 *  lock, and read under the same lock. */
	struct FRecorder
	{
		FRobotIds	  Ids;
		TArray<FStep> Ring;
		int32		  Next = 0;
		int32		  Num = 0;
		double		  LastTime = -1.0;
		bool		  bStale = false;
		/** A looker's own (see above): it stops recording LookIdleSeconds after its last read. */
		bool bLook = false;
		/** The physics' time it was last read at (s; under 0: not yet), and whether it has stopped for want of a read. */
		double AskedAt = -1.0;
		bool   bIdle = false;
		/** Steps gathered since it was made (for the tests: whether it records). */
		int64 Gathered = 0;

		/** The step just taken (the post-step callback). */
		void Record(const mjModel* M, const mjData* D);
		/** The robot as it stands over the last WindowSeconds of steps, Out set afresh (the first read, or the first after a
		 *  looker's recorder stopped: the latest step alone), the read noted. Under the engine's lock. */
		void Read(const mjModel* M, const mjData* D, float WindowSeconds, FRammsMjGroundSupport& Out);
	};

	/** A recorder started for one robot (its engine and articulation) and one wheel set, a consumer's or a looker's
	 *  (game thread only). */
	struct FRecorderEntry
	{
		TWeakObjectPtr<const UObject>			   Engine;
		TWeakObjectPtr<const UObject>			   Articulation;
		TArray<FName>							   Wheels;
		bool									   bLook = false;
		TSharedPtr<FRecorder, ESPMode::ThreadSafe> Recorder;
	};

	/**
	 * The recorder a read of Wheels on (Engine, Articulation), compiled as M, goes to, from Entries: the consumers'
	 * where there is one; for a looker (bLook) otherwise its own. Null: there is none yet -- the caller starts one of
	 * the reader's kind and adds it. Entries whose engine or articulation has gone, or that were made for another
	 * compile of the model, are dropped first.
	 */
	TSharedPtr<FRecorder, ESPMode::ThreadSafe> FindRecorder(TArray<FRecorderEntry>& Entries, const UObject* Engine, const UObject* Articulation,
		const TArray<FName>& Wheels, const mjModel* M, bool bLook);
} // namespace RammsMjGroundSupport
