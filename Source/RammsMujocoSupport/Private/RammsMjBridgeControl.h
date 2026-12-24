// Copyright (c) RAMMP. All rights reserved.

#pragma once

#include "CoreMinimal.h"
#include "MuJoCo/Core/AMjManager.h"
#include "MuJoCo/Core/MjArticulation.h"
#include "MuJoCo/Core/MjPhysicsEngine.h"

/**
 * Who commands an articulation: RAMMS, or a client of URLab's bridge (a training or evaluation loop).
 *
 * A client takes a robot in two calls: claim_control, which makes it the owner of the robot's controls, and
 * set_control_source with "zmq", which makes the values it sends the ones that reach the actuators
 * (AMjArticulation::ControlSource). From then on the robot is the client's. RAMMS's own controllers go on
 * commanding on game ticks without knowing. What they stage goes into the other slot and is ignored, but a brake,
 * a torque limit and a stiffened drive are written into the model itself, on whatever step the game thread
 * reaches: a parking brake would lock the wheels the client is driving, on a different step each run. So the
 * backend keeps those out of the model while a client has the robot.
 */
namespace RammsMjBridge
{
	/** The client's values are the ones applied to Art. True as well before RAMMS's backend has taken the robot. */
	inline bool CommandsArrive(const AMjArticulation& Art)
	{
		return Art.ControlSource == static_cast<uint8>(EControlSource::ZMQ);
	}

	/** A bridge client has claimed Art. Game thread. The bridge answers as soon as the scene has compiled, which is
	 *  before a robot has finished its own start-up, so that start-up asks before it takes the controls. */
	inline bool IsClaimed(const AMjArticulation& Art)
	{
		const AAMjManager* const Manager = AAMjManager::GetManager();
		FURLabRpcDispatcher* const Dispatcher = Manager ? Manager->GetStepDispatcher() : nullptr;
		return Dispatcher && Dispatcher->GetControlOwnership().GetActiveOwners().Contains(Art.GetFName());
	}
} // namespace RammsMjBridge
