// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"

#include <mujoco/mujoco.h>

// An arm's position servos' laws as authored, and where a robot's stop has
// pinned each (RammsMjActuatorHold.h: a pinned servo's gain goes into its bias
// at the control it is pinned at, so the model it steps says where). A
// controller that writes the arm's controls itself (the end-effector IK) reads
// the pin from the model and takes it as its own command, so that when the stop
// lifts it goes on from exactly what held the arm: nothing steps. Plain MuJoCo:
// no Unreal object, so a small compiled model exercises it in the tests.

namespace RammsMjArmLaws
{
	struct FLaws
	{
		/** Per actuator (in the order read): its gain and the first two terms of its bias, as authored. */
		TArray<double> Gain;
		TArray<double> Bias0;
		TArray<double> Bias1;

		/** Read from a model as compiled (before any stop has written into it). */
		void Read(const mjModel* Model, TConstArrayView<int32> Ids)
		{
			Gain.Reset();
			Bias0.Reset();
			Bias1.Reset();
			for (const int32 Id : Ids)
			{
				const bool bIn = Model && Id >= 0 && Id < Model->nu;
				Gain.Add(bIn ? Model->actuator_gainprm[Id * mjNGAIN] : 0.0);
				Bias0.Add(bIn ? Model->actuator_biasprm[Id * mjNBIAS] : 0.0);
				Bias1.Add(bIn ? Model->actuator_biasprm[Id * mjNBIAS + 1] : 0.0);
			}
		}

		/** Where actuator Id (the Index-th read) is pinned in Model now: true, with OutPin in its control's units,
		 *  while its law has no gain and still its length term (switched off, a law has neither: not pinned). */
		bool PinnedAt(const mjModel* Model, int32 Id, int32 Index, double& OutPin) const
		{
			if (!Model || Id < 0 || Id >= Model->nu || !Gain.IsValidIndex(Index) || FMath::Abs(Gain[Index]) < 1e-12 || Bias1[Index] == 0.0)
			{
				return false;
			}
			const double G0 = Model->actuator_gainprm[Id * mjNGAIN];
			const double B1 = Model->actuator_biasprm[Id * mjNBIAS + 1];
			if (G0 != 0.0 || B1 != Bias1[Index])
			{
				return false;
			}
			OutPin = (Model->actuator_biasprm[Id * mjNBIAS] - Bias0[Index]) / Gain[Index];
			return true;
		}
	};
} // namespace RammsMjArmLaws
