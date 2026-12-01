// Copyright Epic Games, Inc. All Rights Reserved.

#include "RammsMjGroundSupportLibrary.h"
#include "RammsMjGroundSupportRecorder.h"
#include "RammsMujocoActuationBackend.h"
#include "RammsRobotBaseComponent.h"
#include "MuJoCo/Core/AMjManager.h"
#include "MuJoCo/Core/MjArticulation.h"
#include "MuJoCo/Core/MjPhysicsEngine.h"
#include "MuJoCo/Elements/MjBody.h"
#include "MuJoCo/Utils/URLabAxisConv.h"
#include "mujoco/mujoco.h"

DEFINE_LOG_CATEGORY_STATIC(LogRammsMjGroundSupport, Log, All);

namespace RammsMjGroundSupport
{
	void GatherStep(const FRobotIds& Ids, const mjModel* M, const mjData* D, FStep& Out)
	{
		Out.Loads.Reset();
		for (int32 k = 0; k < 3; ++k)
		{
			Out.Com[k] = D->subtree_com[3 * Ids.Root + k];
		}
		// The wheel a robot body belongs to: itself or the nearest of its ancestors that is a wheel's body.
		auto WheelOf = [&](int32 Body) -> int32 {
			for (int32 B = Body; B > 0; B = M->body_parentid[B])
			{
				const int32 Wheel = Ids.WheelBody.IndexOfByKey(B);
				if (Wheel != INDEX_NONE)
				{
					return Wheel;
				}
				if (B == Ids.Root)
				{
					break;
				}
			}
			return INDEX_NONE;
		};
		auto LoadOn = [&Out](int32 Slot) -> FStepLoad& {
			for (FStepLoad& L : Out.Loads)
			{
				if (L.Slot == Slot)
				{
					return L;
				}
			}
			FStepLoad& L = Out.Loads.AddDefaulted_GetRef();
			L.Slot = Slot;
			return L;
		};
		for (int32 i = 0; i < D->ncon; ++i)
		{
			const mjContact& C = D->contact[i];
			if (C.efc_address < 0 || C.geom[0] < 0 || C.geom[1] < 0)
			{
				continue; // detected, but not in the solve (inside the margin's gap, or excluded)
			}
			const int32 B0 = M->geom_bodyid[C.geom[0]];
			const int32 B1 = M->geom_bodyid[C.geom[1]];
			const bool	bOn0 = B0 > 0 && M->body_rootid[B0] == Ids.Root;
			const bool	bOn1 = B1 > 0 && M->body_rootid[B1] == Ids.Root;
			if (bOn0 == bOn1)
			{
				continue; // the robot against itself, or two other things
			}
			mjtNum Force[6];
			mj_contactForce(M, D, i, Force);
			if (Force[0] <= 0.0)
			{
				continue;
			}
			const int32 Body = bOn0 ? B0 : B1;
			const int32 Wheel = WheelOf(Body);
			FStepLoad&	L = LoadOn(Wheel != INDEX_NONE ? Wheel : -1 - Body);
			// (A contact's normal runs from its first geom to its second: out of the surface where the robot's
			// body is the second, into it where it is the first.)
			const double Side = bOn0 ? -1.0 : 1.0;
			for (int32 k = 0; k < 3; ++k)
			{
				L.Weighted[k] += C.pos[k] * Force[0];
				L.Normal[k] += Side * C.frame[k] * Force[0];
			}
			L.Force += Force[0];
			L.Friction += C.friction[0] * Force[0];
			++L.Contacts;
		}
	}

	void FRecorder::Record(const mjModel* M, const mjData* D)
	{
		if (bStale || M != Ids.Model)
		{
			bStale = true; // recompiled: its bodies are numbered anew
			return;
		}
		if (bLook && AskedAt >= 0.0 && D->time - AskedAt > LookIdleSeconds)
		{
			// A looker's, not read for a while: it records nothing until it is read again (and then starts afresh).
			if (!bIdle)
			{
				bIdle = true;
				UE_LOG(LogRammsMjGroundSupport, Verbose, TEXT("a looker's ground-support recorder (%d wheels) stopped: not read for %.1f s"), Ids.WheelBody.Num(),
					LookIdleSeconds);
			}
			Num = 0;
			Next = 0;
			LastTime = -1.0;
			return;
		}
		if (LastTime >= 0.0 && D->time <= LastTime)
		{
			if (D->time < LastTime)
			{
				Num = 0; // reset: start over
				LastTime = D->time;
			}
			return; // paused: the callbacks run without a step
		}
		const double Dt = LastTime >= 0.0 ? D->time - LastTime : M->opt.timestep;
		LastTime = D->time;
		if (Ring.Num() == 0)
		{
			Ring.SetNum(FMath::Clamp(FMath::CeilToInt32(KeepSeconds / FMath::Max(M->opt.timestep, 1e-5)) + 1, 16, 20000));
		}
		FStep& S = Ring[Next];
		GatherStep(Ids, M, D, S);
		S.Dt = Dt;
		Next = (Next + 1) % Ring.Num();
		Num = FMath::Min(Num + 1, Ring.Num());
		++Gathered;
	}
} // namespace RammsMjGroundSupport

namespace
{
	/** A body's load over a window, as it is summed. */
	struct FMean
	{
		double Impulse = 0.0;
		double Weighted[3] = { 0.0, 0.0, 0.0 };
		double Bearing = 0.0;
		double Friction = 0.0;
		double Normal[3] = { 0.0, 0.0, 0.0 };
		int32  Contacts = 0;

		void Add(const RammsMjGroundSupport::FStepLoad& L, double Dt)
		{
			Impulse += L.Force * Dt;
			Friction += L.Friction * Dt;
			for (int32 k = 0; k < 3; ++k)
			{
				Weighted[k] += L.Weighted[k] * Dt;
				Normal[k] += L.Normal[k] * Dt;
			}
			Bearing += Dt;
			Contacts = FMath::Max(Contacts, L.Contacts);
		}

		void To(FRammsMjBodyContact& Out, double Span) const
		{
			Out.Contacts = Contacts;
			Out.NormalForceN = static_cast<float>(Impulse / Span);
			Out.BearingShare = static_cast<float>(Bearing / Span);
			if (Impulse > 0.0)
			{
				const double Mean[3] = { Weighted[0] / Impulse, Weighted[1] / Impulse, Weighted[2] / Impulse };
				Out.Point = URLabAxisConv::MjPositionToUe(Mean);
				Out.Friction = static_cast<float>(Friction / Impulse);
				Out.Normal = URLabAxisConv::MjDirectionToUe(Normal).GetSafeNormal();
			}
		}
	};

	FName BodyName(const mjModel* M, int32 Body)
	{
		const char* Name = mj_id2name(M, mjOBJ_BODY, Body);
		return Name ? FName(UTF8_TO_TCHAR(Name)) : FName(*FString::Printf(TEXT("body_%d"), Body));
	}

	/** Steps (newest first) averaged into Out, over Span seconds of them. */
	void Emit(const RammsMjGroundSupport::FRobotIds& Ids, const mjModel* M, TConstArrayView<const RammsMjGroundSupport::FStep*> Steps, FRammsMjGroundSupport& Out)
	{
		TArray<FMean>	   Wheels;
		TMap<int32, FMean> Others;
		Wheels.SetNum(Ids.WheelBody.Num());
		double Com[3] = { 0.0, 0.0, 0.0 };
		double Span = 0.0;
		for (const RammsMjGroundSupport::FStep* S : Steps)
		{
			for (int32 k = 0; k < 3; ++k)
			{
				Com[k] += S->Com[k] * S->Dt;
			}
			for (const RammsMjGroundSupport::FStepLoad& L : S->Loads)
			{
				(L.Slot >= 0 ? Wheels[L.Slot] : Others.FindOrAdd(-1 - L.Slot)).Add(L, S->Dt);
			}
			Span += S->Dt;
		}
		if (Span <= 0.0)
		{
			return;
		}
		const double Mean[3] = { Com[0] / Span, Com[1] / Span, Com[2] / Span };
		Out.CenterOfMass = URLabAxisConv::MjPositionToUe(Mean);
		Out.Wheels.SetNum(Wheels.Num());
		for (int32 w = 0; w < Wheels.Num(); ++w)
		{
			const int32 Body = Ids.WheelBody[w];
			Out.Wheels[w].Body = Body > 0 && Body < M->nbody ? BodyName(M, Body) : NAME_None;
			Wheels[w].To(Out.Wheels[w], Span);
		}
		for (const TPair<int32, FMean>& Other : Others)
		{
			FRammsMjBodyContact& Row = Out.Others.AddDefaulted_GetRef();
			Row.Body = BodyName(M, Other.Key);
			Other.Value.To(Row, Span);
		}
		Out.bValid = true;
	}

	/** The recorders started: the consumers', one per robot and wheel set, and the lookers' (game thread only). */
	TArray<RammsMjGroundSupport::FRecorderEntry> GRecorders;

	/** A read of the ground support: a consumer's (shares its recorder) or a looker's (never changes a consumer's). */
	FRammsMjGroundSupport ReadGroundSupport(const URammsRobotBaseComponent* Base, const TArray<FName>& WheelMotors, float WindowSeconds, bool bLook)
	{
		check(IsInGameThread());
		FRammsMjGroundSupport Out;
		AMjArticulation*	  Art = Base ? FRammsMujocoActuationBackend::FindArticulation(*Base) : nullptr;
		UMjPhysicsEngine*	  Engine = Art ? AAMjManager::ResolveEngine(Art) : nullptr;
		const mjModel*		  M = Engine && Engine->IsInitialized() ? Engine->GetModel() : nullptr;
		if (!M)
		{
			return Out;
		}

		TSharedPtr<RammsMjGroundSupport::FRecorder, ESPMode::ThreadSafe> Recorder = RammsMjGroundSupport::FindRecorder(GRecorders, Engine, Art, WheelMotors, M, bLook);
		if (!Recorder)
		{
			// The robot is the tree under the world its bodies hang from (MuJoCo's body_rootid: the ancestor that is a
			// direct child of the world): the articulation's free-jointed base and all it carries.
			RammsMjGroundSupport::FRobotIds Ids;
			Ids.Model = M;
			for (const UMjBody* Body : Art->GetBodies())
			{
				const TOptional<int32>& Id = Body ? Body->GetBoundId() : TOptional<int32>();
				if (Id.IsSet() && Id.GetValue() > 0 && Id.GetValue() < M->nbody)
				{
					Ids.Root = M->body_rootid[Id.GetValue()];
					break;
				}
			}
			if (Ids.Root == INDEX_NONE)
			{
				return Out; // not compiled yet
			}
			// Each wheel motor's body: the body of the joint its actuator drives.
			for (const FName Motor : WheelMotors)
			{
				int32					Body = INDEX_NONE;
				const UMjNodeComponent* Actuator = Art->GetActuator(Motor.ToString());
				const TOptional<int32>& Id = Actuator ? Actuator->GetBoundId() : TOptional<int32>();
				if (Id.IsSet() && Id.GetValue() >= 0 && Id.GetValue() < M->nu && M->actuator_trntype[Id.GetValue()] == mjTRN_JOINT)
				{
					const int32 Joint = M->actuator_trnid[2 * Id.GetValue()];
					Body = Joint >= 0 && Joint < M->njnt ? M->jnt_bodyid[Joint] : INDEX_NONE;
				}
				Ids.WheelBody.Add(Body);
			}
			Recorder = MakeShared<RammsMjGroundSupport::FRecorder, ESPMode::ThreadSafe>();
			Recorder->Ids = MoveTemp(Ids);
			Recorder->bLook = bLook;
			UE_LOG(LogRammsMjGroundSupport, Verbose, TEXT("%s: a %s ground-support recorder started (%d wheels)"), *GetNameSafe(Art), bLook ? TEXT("looker's") : TEXT("consumers'"),
				WheelMotors.Num());
			Engine->RegisterPostStepCallback([Recorder](mjModel* Model, mjData* Data) { Recorder->Record(Model, Data); });
			RammsMjGroundSupport::FRecorderEntry& Entry = GRecorders.AddDefaulted_GetRef();
			Entry.Engine = Engine;
			Entry.Articulation = Art;
			Entry.Wheels = WheelMotors;
			Entry.bLook = bLook;
			Entry.Recorder = Recorder;
		}

		// mjData and the ring are the physics thread's: read them between steps, in the lock it records under.
		FScopeLock	  Lock(&Engine->CallbackMutex);
		const mjData* D = Engine->GetData();
		if (!D || Engine->GetModel() != M)
		{
			return Out;
		}
		Recorder->Read(M, D, WindowSeconds, Out);
		return Out;
	}
} // namespace

namespace RammsMjGroundSupport
{
	void FRecorder::Read(const mjModel* M, const mjData* D, float WindowSeconds, FRammsMjGroundSupport& Out)
	{
		if (bIdle)
		{
			bIdle = false;
			UE_LOG(LogRammsMjGroundSupport, Verbose, TEXT("a looker's ground-support recorder (%d wheels) started again"), Ids.WheelBody.Num());
		}
		Out = FRammsMjGroundSupport();
		AskedAt = D->time;
		Out.Time = D->time;
		Out.MassKg = static_cast<float>(M->body_subtreemass[Ids.Root]);
		TArray<const FStep*, TInlineAllocator<64>> Steps;
		double									   Span = 0.0;
		for (int32 i = 0; i < Num && Span < WindowSeconds; ++i)
		{
			const FStep& S = Ring[(Next - 1 - i + Ring.Num()) % Ring.Num()];
			Steps.Add(&S);
			Span += S.Dt;
		}
		if (Steps.Num() > 0)
		{
			Out.WindowSeconds = static_cast<float>(Span);
			Emit(Ids, M, Steps, Out);
		}
		else
		{
			// Nothing recorded yet (the first read): the latest step alone.
			FStep Now;
			GatherStep(Ids, M, D, Now);
			Now.Dt = 1.0;
			const FStep* One[] = { &Now };
			Emit(Ids, M, One, Out);
		}
	}

	TSharedPtr<FRecorder, ESPMode::ThreadSafe> FindRecorder(TArray<FRecorderEntry>& Entries, const UObject* Engine, const UObject* Articulation,
		const TArray<FName>& Wheels, const mjModel* M, bool bLook)
	{
		Entries.RemoveAll([](const FRecorderEntry& E) { return !E.Engine.IsValid() || !E.Articulation.IsValid() || !E.Recorder; });
		const auto Same = [&](const FRecorderEntry& E) { return E.Engine.Get() == Engine && E.Articulation.Get() == Articulation && E.Wheels == Wheels; };
		// Recompiled: its bodies are numbered anew, so a recorder for the new model is started.
		Entries.RemoveAll([&](const FRecorderEntry& E) { return Same(E) && E.Recorder->Ids.Model != M; });
		// The consumers' own, which a looker reads too (reading changes nothing in it) ...
		if (const FRecorderEntry* Shared = Entries.FindByPredicate([&](const FRecorderEntry& E) { return Same(E) && !E.bLook; }))
		{
			return Shared->Recorder;
		}
		// ... and a looker's, which no consumer is ever handed.
		const FRecorderEntry* Own = bLook ? Entries.FindByPredicate([&](const FRecorderEntry& E) { return Same(E) && E.bLook; }) : nullptr;
		return Own ? Own->Recorder : nullptr;
	}
} // namespace RammsMjGroundSupport

FRammsMjGroundSupport URammsMjGroundSupportLibrary::GetGroundSupport(const URammsRobotBaseComponent* Base, const TArray<FName>& WheelMotors,
	float WindowSeconds)
{
	return ReadGroundSupport(Base, WheelMotors, WindowSeconds, /*bLook=*/false);
}

FRammsMjGroundSupport URammsMjGroundSupportLibrary::PeekGroundSupport(const URammsRobotBaseComponent* Base, const TArray<FName>& WheelMotors,
	float WindowSeconds)
{
	return ReadGroundSupport(Base, WheelMotors, WindowSeconds, /*bLook=*/true);
}
