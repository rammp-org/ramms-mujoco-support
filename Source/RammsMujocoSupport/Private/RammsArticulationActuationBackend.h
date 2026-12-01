// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "RammsActuationBackend.h"
#include "RammsMujocoActuationBackend.h"
#include "UObject/WeakObjectPtr.h"

class AMjArticulation;
class URammsChaosArticulationComponent;

/**
 * IRammsActuationBackend for a URLab articulation that URammsChaosArticulationComponent simulates with
 * Chaos. Motors are addressed by MJCF actuator name, as on MuJoCo, and every reading is in the same
 * units: GetValue / GetVelocity are the actuator's joint coordinate and rate (rad, or cm for a slide),
 * GetMotorTransform the body that joint moves. Commands are the actuator's ctrl, read by its MJCF kind
 * (a <motor> takes torque, a <position> a target). SetVelocityDrive runs the speed loop in the
 * component's physics-rate callback. The clock is the game's (Chaos steps with it).
 */
class FRammsChaosArticulationBackend final : public IRammsActuationBackend
{
public:
	virtual bool  Initialize(URammsRobotBaseComponent& Base) override;
	virtual void  SetCommand(FName MotorId, float Value) override;
	virtual float GetValue(FName MotorId) const override;
	virtual float GetVelocity(FName MotorId) const override;
	/** A slide's joint (GetValue in cm). */
	virtual bool  IsMotorLinear(FName MotorId) const override;
	virtual bool  ReleaseMotor(FName MotorId) override;
	virtual bool  GetMotorTransform(FName MotorId, FTransform& OutWorld) const override;
	virtual bool  SetVelocityDrive(FName MotorId, float TargetRate, const FRammsVelocityGains& Gains,
		float TorqueMin, float TorqueMax) override;
	virtual void  ClearVelocityDrive(FName MotorId) override;
	/** False for a torque motor: a controller's own loop on its angle, closed once a game frame on a
	 *  reading a physics step old, does not hold a wheel against Chaos' implicit solve (it rings, and
	 *  a lightly loaded wheel spins up). SetMotorBrake holds it instead, with the joint's drive. */
	virtual bool SimulatesMotorJoint(FName MotorId) const override;
	virtual bool SetMotorBrake(FName MotorId, bool bEngaged) override;

	/** Whether the articulation is (or is about to be, once its component's BeginPlay builds it)
	 *  simulated by Chaos: it carries a URammsChaosArticulationComponent that is on and has not failed. */
	bool IsActive() const;

private:
	/** The articulation's Chaos component, looked for again at most once a frame while it has none
	 *  (SwitchToChaos adds one at runtime). */
	URammsChaosArticulationComponent* Component() const;

	/** The motor's joint and whether it is a slide (its readings in cm), or None. */
	FName JointOf(FName MotorId, bool& bOutSlide) const;

	TWeakObjectPtr<AMjArticulation>							 Articulation;
	mutable TWeakObjectPtr<URammsChaosArticulationComponent> Chaos;
	mutable uint64											 LastLookFrame = MAX_uint64;
};

/**
 * What RammsMujocoSupport registers as RammsCore's MuJoCo backend: a URLab articulation's motors, on
 * whichever engine simulates it. Everything goes to the Chaos backend while the articulation carries
 * an active URammsChaosArticulationComponent, to the MuJoCo one otherwise, so a robot switched to Chaos
 * (in its Blueprint, or at runtime with SwitchToChaos) keeps its controllers and its control surface.
 */
class FRammsArticulationActuationBackend final : public IRammsActuationBackend
{
public:
	/** bSwitchToChaos: RammsCore's Chaos articulation backend (Backend = Chaos). Initialize switches the
	 *  articulation to Chaos (SwitchToChaos, in the robot's URammsMjSimControlComponent InitialKeyframe
	 *  when it has one) and fails for a robot with no articulation, so the base falls back. */
	explicit FRammsArticulationActuationBackend(bool bInSwitchToChaos = false)
		: bSwitchToChaos(bInSwitchToChaos) {}

	virtual bool   Initialize(URammsRobotBaseComponent& Base) override;
	virtual void   SetCommand(FName MotorId, float Value) override { Active().SetCommand(MotorId, Value); }
	virtual float  GetValue(FName MotorId) const override { return Active().GetValue(MotorId); }
	virtual float  GetVelocity(FName MotorId) const override { return Active().GetVelocity(MotorId); }
	virtual bool   IsMotorLinear(FName MotorId) const override { return Active().IsMotorLinear(MotorId); }
	virtual bool   ReleaseMotor(FName MotorId) override { return Active().ReleaseMotor(MotorId); }
	virtual bool   GetMotorTransform(FName MotorId, FTransform& OutWorld) const override { return Active().GetMotorTransform(MotorId, OutWorld); }
	virtual double GetSimulationTime() const override { return Active().GetSimulationTime(); }
	virtual double GetTransformTime() const override { return Active().GetTransformTime(); }
	virtual bool   SetVelocityDrive(FName MotorId, float TargetRate, const FRammsVelocityGains& Gains,
		float TorqueMin, float TorqueMax) override;
	virtual void   ClearVelocityDrive(FName MotorId) override;
	virtual bool   SetPositionProfile(FName MotorId, float Target, float MaxVelocity, float MaxAcceleration,
		float StartFrom) override;
	virtual void   ClearPositionProfile(FName MotorId) override;
	virtual bool   SimulatesMotorJoint(FName MotorId) const override { return Active().SimulatesMotorJoint(MotorId); }
	virtual bool   HasMotorBrake(FName MotorId) const override { return Active().HasMotorBrake(MotorId); }
	virtual bool   SetMotorBrake(FName MotorId, bool bEngaged) override { return Active().SetMotorBrake(MotorId, bEngaged); }
	virtual bool   GetMotorEffort(FName MotorId, double WindowSeconds, FRammsMotorEffort& Out) const override
	{
		return Active().GetMotorEffort(MotorId, WindowSeconds, Out);
	}
	virtual bool SetMotorTorqueLimit(FName MotorId, float MinTorque, float MaxTorque) override
	{
		return Active().SetMotorTorqueLimit(MotorId, MinTorque, MaxTorque);
	}
	/** The active engine's (the Chaos articulation has none of these: a caller's loop is then its own, once a
	 *  tick, and nothing is known of the ground). */
	virtual bool SetVelocityServo(FName MotorId, float TargetRate, const FRammsVelocityGains& Gains, float TorqueMin, float TorqueMax,
		const FRammsVelocityServoExtras& Extras) override;
	virtual bool GetVelocityDriveIntegral(FName MotorId, float& OutTorque) const override { return Active().GetVelocityDriveIntegral(MotorId, OutTorque); }
	virtual bool CanFollowLeg(FName MotorId) const override { return Active().CanFollowLeg(MotorId); }
	virtual bool SetMotorStops(const FRammsStopRequest& Request, TArray<float>* OutHeldAt = nullptr) override { return Active().SetMotorStops(Request, OutHeldAt); }
	virtual bool GetMotorStopState(FName MotorId, FRammsMotorStopState& Out) const override { return Active().GetMotorStopState(MotorId, Out); }
	virtual bool GetMotorBrakeLoad(FName MotorId, float& OutTorque) const override { return Active().GetMotorBrakeLoad(MotorId, OutTorque); }
	virtual bool GetGroundSupport(TConstArrayView<FName> WheelMotors, float WindowSeconds, FRammsGroundSupport& Out) const override
	{
		return Active().GetGroundSupport(WheelMotors, WindowSeconds, Out);
	}
	virtual bool PeekGroundSupport(TConstArrayView<FName> WheelMotors, float WindowSeconds, FRammsGroundSupport& Out) const override
	{
		return Active().PeekGroundSupport(WheelMotors, WindowSeconds, Out);
	}

private:
	IRammsActuationBackend& Active() const;

	FRammsMujocoActuationBackend   Mujoco;
	FRammsChaosArticulationBackend Chaos;
	FString						   OwnerName;
	bool						   bSwitchToChaos = false;
	mutable TOptional<bool>		   bWasChaos; // for logging the engine once, and again on a switch
};
