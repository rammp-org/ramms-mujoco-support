// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "HAL/CriticalSection.h"
#include "RammsActuationBackend.h"
#include "RammsMjActuatorHold.h"
#include "RammsMotionProfile.h"
#include "UObject/WeakObjectPtr.h"

struct mjModel_;
struct mjData_;

class AMjArticulation;
class UMjNodeComponent;
class UMjPhysicsEngine;

/**
 * IRammsActuationBackend backed by a URLab/MuJoCo articulation.
 *
 * A motor's registry Id is the MuJoCo actuator name (FRammsMotorSpec::Id is the
 * canonical, backend-neutral name and MuJoCo's by default). Commands stage onto
 * the actuator's internal (UI/Blueprint) control slot, clamped to the compiled
 * ctrlrange (the base component may also clamp to the registry ControlRange
 * first). MuJoCo interprets a staged value by the actuator's own kind (a <motor>
 * takes torque, a <position> a target, a <velocity> a speed), so the registry
 * type only documents intent and the same scalar is written for every type.
 *
 * Reads go through the actuator's **joint transmission** (actuator -> joint via
 * the compiled model), not the actuator itself: GetValue / GetVelocity return
 * the joint's own qpos / qvel (radians, or cm for a slide joint), never the
 * gear-scaled actuator length/velocity; GetMotorTransform reports the body that
 * joint belongs to (the wheel for a drive motor). Actuators with a non-joint
 * transmission (tendon / site / body) are unsupported: reads return 0 and the
 * transform is reported unavailable, with a one-time warning.
 *
 * Only an articulation that IS the owner actor, or is attached under it, is
 * driven — never one found elsewhere in the level — because Initialize also
 * switches that articulation's ControlSource to the UI slot (taking it away
 * from the ZMQ bridge), which must not happen to an unrelated robot.
 *
 * An articulation controller on the same articulation (an arm's IK on a
 * composed robot) coexists with this backend: URLab's
 * AMjArticulation::ApplyControls copies the staged slots into d->ctrl first,
 * then lets an enabled, bound UMjArticulationController overwrite only the
 * actuators it drives, so the base's motors keep their commands
 * (rammp-org/UnrealRoboticsLab#8). Before that change the controller took the
 * whole step and the staged commands were dropped.
 */
class FRammsMujocoActuationBackend final : public IRammsActuationBackend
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
	/** mjData::time as of the last snapshot the engine stepping this articulation
	 *  published; negative before the first one. */
	virtual double GetSimulationTime() const override;
	/** The time of the snapshot the manager last put on the bodies' components (what GetMotorTransform reads):
	 *  with the simulation stepping on its own thread that is up to a frame behind GetSimulationTime, by a
	 *  different amount each tick. */
	virtual double GetTransformTime() const override;
	/** Runs the loop in a URLab pre-step callback, every physics step. */
	virtual bool SetVelocityDrive(FName MotorId, float TargetRate, const FRammsVelocityGains& Gains,
		float TorqueMin, float TorqueMax) override;
	virtual void ClearVelocityDrive(FName MotorId) override;
	/** SetVelocityDrive's loop with a caller's gains, its target moving at
	 *  Extras.TargetAcceleration between commands (never through rest) and
	 *  Extras.FeedForwardTorque added to its output, in the same callback.
	 *  (A stiff loop -- Gains.StiffDamping under ramms.mj.StiffDrive -- takes
	 *  the torque fed forward and not the target's own rate of change.) */
	virtual bool SetVelocityServo(FName MotorId, float TargetRate, const FRammsVelocityGains& Gains, float TorqueMin, float TorqueMax,
		const FRammsVelocityServoExtras& Extras) override;
	virtual bool GetVelocityDriveIntegral(FName MotorId, float& OutTorque) const override;
	/** A compiled actuator on a hinge whose body hangs from another body of
	 *  the robot: its loop reads, every physics step, how that body turns
	 *  about the hinge's axis and how the hinge's own body moves over the
	 *  robot's root body (FRammsVelocityServoExtras::bFollowLeg). */
	virtual bool CanFollowLeg(FName MotorId) const override;
	/** The force of the joint's friction-loss constraint in the last step's
	 *  solve (the brake is that friction, raised), smoothed over a few steps.
	 *  (With the noslip pass on, Ramms.MuJoCo.BrakeNoSlip, the force that pass
	 *  left: what the brake held with no give.) */
	virtual bool GetMotorBrakeLoad(FName MotorId, float& OutTorque) const override;
	/** URammsMjGroundSupportLibrary's reading: each wheel asked about and
	 *  each other body that bears, with the surface it bears on. */
	virtual bool GetGroundSupport(TConstArrayView<FName> WheelMotors, float WindowSeconds, FRammsGroundSupport& Out) const override;
	/** URammsMjGroundSupportLibrary::PeekGroundSupport's: never changes what
	 *  GetGroundSupport's readers are given. */
	virtual bool PeekGroundSupport(TConstArrayView<FName> WheelMotors, float WindowSeconds, FRammsGroundSupport& Out) const override;
	/** Steps the profile in the same pre-step callback, every physics step. */
	virtual bool SetPositionProfile(FName MotorId, float Target, float MaxVelocity, float MaxAcceleration,
		float StartFrom) override;
	virtual void ClearPositionProfile(FName MotorId) override;
	/** A plain force actuator (<motor>) on a hinge or slide joint. */
	virtual bool HasMotorBrake(FName MotorId) const override;
	/** Holds the joint with MuJoCo's own dry friction: its friction loss
	 *  raised to the brake's rating (FRammsMotorSpec::BrakeTorque), else to
	 *  the most the actuator can apply, in the same pre-step
	 *  callback, so the step's solver holds it against the contacts every
	 *  physics step -- a slope's pull, or the robot turning about the other
	 *  wheel. The actuator's own command still acts (a motor holding a slope's
	 *  pull, the brake the rest); a velocity loop on the motor is dropped, and
	 *  SetVelocityDrive releases the brake. With Ramms.MuJoCo.BrakeNoSlip at 2
	 *  (not the default) the scene's noslip pass is on while it is closed:
	 *  without it the wheel's tyre creeps on the ground under a slope's pull. */
	virtual bool SetMotorBrake(FName MotorId, bool bEngaged) override;

	/** The motor's actuator force (times its gear: the joint's sense) recorded
	 *  every physics step from the first call on it, a trailing second or so
	 *  kept; folded over WindowSeconds on the simulation's clock. */
	virtual bool GetMotorEffort(FName MotorId, double WindowSeconds, FRammsMotorEffort& Out) const override;
	/** A plain position servo's force range narrowed to [MinTorque,
	 *  MaxTorque] (the joint's sense, within its own range) by the pre-step
	 *  callback every physics step, and put back once cleared
	 *  (ramms.mj.TorqueCaps). Not for a servo a stiff speed loop runs. */
	virtual bool SetMotorTorqueLimit(FName MotorId, float MinTorque, float MaxTorque) override;

	/**
	 * The robot's stop, kept in the compiled model every physics step
	 * (RammsMjActuatorHold.h): an actuator switched off has its gain and bias
	 * zeroed (no force whatever is staged or written to its control, the
	 * arm's physics-rate controller included); one held is pinned at a
	 * control; a stop brake is the joint's friction loss raised and made
	 * hard, a request apart from SetMotorBrake's (a controller releasing its
	 * own brake does not open it). Every actuator the articulation owns that
	 * the request does not name takes its Others. While a motor is stopped,
	 * SetCommand, SetVelocityServo, SetPositionProfile and ReleaseMotor on it
	 * do nothing. While a stop brake is closed the scene's noslip pass is on
	 * (Ramms.MuJoCo.BrakeNoSlip 1 or 2; RammsMjNoSlip.h).
	 */
	virtual bool SetMotorStops(const FRammsStopRequest& Request, TArray<float>* OutHeldAt = nullptr) override;
	virtual bool GetMotorStopState(FName MotorId, FRammsMotorStopState& Out) const override;

	virtual ~FRammsMujocoActuationBackend() override;

	/** The articulation a base component drives: its owner, else one attached under it (never one
	 *  elsewhere in the level). Null when there is none. */
	static AMjArticulation* FindArticulation(const URammsRobotBaseComponent& Base);

private:
	/** The joint an actuator's transmission drives, plus what a read needs. */
	struct FTransmission
	{
		TWeakObjectPtr<UMjNodeComponent> Joint;
		int32							 BodyId = -1;
		bool							 bSlide = false;	// qpos/qvel in metres -> cm
		bool							 bServo = false;	// a position servo: its ctrl is a target for its length (gear x q)
		double							 CtrlPerUnit = 1.0; // a servo's ctrl per robot unit of its joint (gear / 100 on a slide); else 1
	};

	/** Resolve (and cache) the actuator node for a motor Id, or nullptr. */
	UMjNodeComponent* ResolveActuator(FName MotorId) const;

	/** Resolve (and cache) the joint transmission for a motor Id; nullptr when
	 *  the model isn't compiled yet or the actuator has no joint transmission. */
	const FTransmission* ResolveTransmission(FName MotorId) const;

	TWeakObjectPtr<AMjArticulation> Articulation;

	/** The robot base this backend drives: its motor registry rates the brakes
	 *  (FRammsMotorSpec::BrakeTorque). */
	TWeakObjectPtr<const URammsRobotBaseComponent> BaseComponent;

	/** Id -> actuator node, filled on first use. mutable: reads resolve lazily. */
	mutable TMap<FName, TWeakObjectPtr<UMjNodeComponent>> ActuatorByMotor;

	/** Id -> joint transmission, filled on first successful resolve. */
	mutable TMap<FName, FTransmission> TransmissionByMotor;

	/** Motors already warned about for a non-joint transmission. */
	mutable TSet<FName> WarnedUnsupported;

	/** One motor's speed loop, as the physics thread runs it. */
	struct FPhysicsDrive
	{
		int32  ActuatorId = INDEX_NONE;
		int32  DofAdr = INDEX_NONE;
		double Scale = 1.0; // robot units per qvel unit (100 for a slide joint)
		double Target = 0.0;
		/** Simulated seconds since the game thread last gave Target
		 *  (SetVelocityDrive): the physics thread counts it up every step and
		 *  drives to rest once the command is stale. */
		double SinceCommand = 0.0;
		double Kp = 0.0;
		double Ki = 0.0;
		double MaxIntegral = 0.0;
		double Lo = 0.0;
		double Hi = 0.0;
		double Integral = 0.0;
		/** SetVelocityServo's extras: the target's own rate of change between
		 *  commands (never through rest) and a torque added to the output. */
		double TargetAcceleration = 0.0;
		double FeedForward = 0.0;
		/** ...and that the loop follows its wheel's leg (FRammsVelocityServoExtras::
		 *  bFollowLeg), the wheel rolling on RollRadius (m; 0: its link's turn alone). */
		bool   bFollowLeg = false;
		double RollRadius = 0.0;
		/** A stiff loop's damping and integral at the joint (0: the plain loop),
		 *  and the gains' own figures (a change starts the integral over). */
		double StiffKd = 0.0;
		double StiffKi = 0.0;
		float  StiffKdGiven = 0.0f;
		float  StiffKiGiven = 0.0f;
	};

	/** One position actuator's profile (SetPositionProfile), as the physics
	 *  thread steps it. Target and the setpoint are in the robot's units (cm
	 *  for a slide joint); ctrl is the setpoint x CtrlPerUnit. */
	struct FPhysicsProfile
	{
		int32				   ActuatorId = INDEX_NONE;
		int32				   QposAdr = INDEX_NONE;
		double				   Scale = 1.0;		  // robot units per qpos unit (100 for a slide joint)
		double				   CtrlPerUnit = 1.0; // ctrl per robot unit (FTransmission::CtrlPerUnit for a servo)
		double				   Lo = 0.0;		  // ctrlrange in robot units; Lo >= Hi: none
		double				   Hi = 0.0;
		double				   MaxVelocity = 0.0;
		double				   MaxAcceleration = 0.0;
		double				   Target = 0.0;
		double				   StartFrom = 0.0;
		bool				   bStartGiven = false;
		uint32				   Commands = 0; // counts every command; the physics thread notes the last it saw
		uint32				   SeenCommands = 0;
		bool				   bStarted = false;
		RammsMotion::FFollower Follower;
	};

	/** One motor's brake (SetMotorBrake), as the physics thread applies it:
	 *  its joint's friction loss raised to Torque while engaged, the friction
	 *  made hard, and both put back once released. */
	struct FPhysicsBrake
	{
		/** The model DofAdr indexes; the brake holds only in that one. */
		const mjModel_* Model = nullptr;
		int32			DofAdr = INDEX_NONE;
		/** The braked joint's name in the compiled model (empty: it has none):
		 *  the physics thread finds the joint again by it after a recompile,
		 *  which can move the dof. */
		FString			JointName;
		double			Torque = 0.0;
		bool			bEngaged = false;
		/** The model the friction is raised in now (null: not raised), and the
		 *  joint's own friction loss and its solver parameters, to put back. */
		const mjModel_* RaisedIn = nullptr;
		double			Original = 0.0;
		double			OriginalRef[2] = {};
		double			OriginalImp[5] = {};
		/** What the friction held in the last steps (N*m, the joint's sense;
		 *  GetMotorBrakeLoad), and whether a step has been read since it was
		 *  engaged. */
		double Load = 0.0;
		bool   bLoadRead = false;
	};

	/** A motor's brake as SetMotorBrake would apply it: the model, the joint
	 *  (its id in that model), its dof and the torque it holds with. False
	 *  when the motor has none (not compiled yet, not a plain force actuator
	 *  on a hinge or slide). */
	bool ResolveBrake(FName MotorId, UMjPhysicsEngine*& OutEngine, const mjModel_*& OutModel, int32& OutJoint, int32& OutDofAdr,
		double& OutTorque) const;

	/** A motor's compiled joint-transmission actuator: its engine, model and
	 *  id. False before it is compiled, or for another transmission. */
	bool ResolveJointActuator(FName MotorId, UMjPhysicsEngine*& OutEngine, const mjModel_*& OutModel, int32& OutActuatorId) const;

	/** What a wheel's leg turns it by this step (rad/s, the joint's sense;
	 *  FRammsVelocityServoExtras::LegFollowRate): the body the joint at DofAdr
	 *  hangs from as it turns about the joint's axis, and the joint's own body
	 *  as it moves over the robot's root body, from the joint rates as they
	 *  stand (RammsMjLegFollow.h). 0 where there is no leg to follow: a joint
	 *  that is no hinge, one hung from the world or from the robot's body
	 *  itself, a robot whose body does not float. */
	static double LegFollowRate(const mjModel_* Model, const mjData_* Data, int32 DofAdr, double RollRadius);

	/** One physics step of a motor's actuator force (GetMotorEffort): the
	 *  joint-sense force over the step just finished, how long the step was,
	 *  and whether it sat at its applied lower (1) or upper (2) limit or at
	 *  its own rating (4). */
	struct FEffortSample
	{
		double Time = 0.0;
		float  Force = 0.0f;
		float  Dt = 0.0f;
		uint8  Flags = 0;
	};
	static constexpr int32 EffortSamples = 1024;
	struct FPhysicsEffort
	{
		int32				  ActuatorId = INDEX_NONE;
		const mjModel_*		  Model = nullptr;
		double				  Gear = 1.0;
		TArray<FEffortSample> Ring; // EffortSamples long once watched
		int32				  Head = 0;
		int32				  Count = 0;
	};

	/** One servo's torque limit (SetMotorTorqueLimit), in actuator force:
	 *  +-the largest double keeps the actuator's own limit on that side. */
	struct FPhysicsCap
	{
		int32			ActuatorId = INDEX_NONE;
		const mjModel_* Model = nullptr;
		double			Lo = 0.0;
		double			Hi = 0.0;
		bool			bRemove = false;
	};
	/** A capped actuator's own force limits, to put back. */
	struct FCappedRange
	{
		bool   ForceLimited = false;
		double Range[2] = {};
	};

	/**
	 * The loops, profiles and brakes, shared with the pre-step callback. The
	 * callback outlives this backend -- URLab has no way to unregister one -- so
	 * it holds the table, and the destructor marks the table dead under its
	 * lock rather than freeing anything the physics thread may be reading (the
	 * callback puts back what the brakes raised).
	 */
	/** A force actuator made a velocity servo while a stiff speed loop drives
	 *  it (ramms.mj.StiffDrive): its own gain, bias and limits, to put back. */
	struct FStiffened
	{
		int32  GainType = 0;
		double GainPrm[10] = {};
		int32  BiasType = 0;
		double BiasPrm[10] = {};
		bool   ForceLimited = false;
		double ForceRange[2] = {};
		bool   CtrlLimited = false;
		double CtrlRange[2] = {};
		/** The torque range the loop runs the actuator to (its force, set every
		 *  step it runs): the motor's rating while the loop has it -- the model's
		 *  own range then flips between the loop's and the plain motor's. */
		bool   bLoopRange = false;
		double LoopRange[2] = {};
	};

	struct FDriveTable
	{
		FCriticalSection			 Lock;
		TMap<FName, FPhysicsDrive>	 Drives;
		TMap<FName, FPhysicsProfile> Profiles;
		TMap<FName, FPhysicsBrake>	 Brakes;
		/** Actuator id -> what it was, for those made servos in StiffenedIn. */
		TMap<int32, FStiffened> Stiffened;
		const mjModel_*			StiffenedIn = nullptr;
		/** The actuator forces watched (GetMotorEffort), the torque limits
		 *  (SetMotorTorqueLimit), and what each capped actuator's own limits
		 *  were in CappedIn. */
		TMap<FName, FPhysicsEffort> Efforts;
		TMap<FName, FPhysicsCap>	Caps;
		/** The robot's stop (SetMotorStops), and the motors it stops: their commands are refused meanwhile. */
		RammsMjHold::FStopSet		Stops;
		TSet<FName>					StoppedMotors;
		TMap<int32, FCappedRange>	CapOriginal;
		const mjModel_*				CappedIn = nullptr;
		AMjArticulation*			Articulation = nullptr;
		bool						bAlive = true;
		/** A bridge client commands the robot (RammsMjBridgeControl.h), as of this step: the drives, profiles,
		 *  brakes and torque limits are out of the model, and come back with the robot. The robot's stop stays. */
		bool						bClientCommands = false;
		/** mjData::time at the last callback; negative before the first. */
		double LastTime = -1.0;
	};
	mutable TSharedPtr<FDriveTable, ESPMode::ThreadSafe> DriveTable;
	mutable bool										 bDriveCallbackRegistered = false;
	/** A motor's actuator by its compiled name, as last resolved: what a stop is kept by across a recompile. */
	mutable TMap<FName, FString> StopActuatorNames;
	/** A stop has the motor: nothing else commands it. */
	bool IsMotorStopped(FName MotorId) const;

	/** The table, made on first use, and the callback that steps it registered
	 *  with Engine (const: a read of the efforts starts their recording). */
	FDriveTable& EnsureDriveTable(UMjPhysicsEngine& Engine) const;

	/** One physics step of every loop, profile and brake; physics thread,
	 *  under CallbackMutex. Time is the simulation's: no step while it is
	 *  paused. */
	static void StepTable(FDriveTable& Table, mjModel_* Model, const mjData_* Data);
	static void StepBrakes(FDriveTable& Table, mjModel_* Model);
	/** Each engaged brake's load, from the solve of the step just finished. */
	static void ReadBrakeLoads(FDriveTable& Table, const mjModel_* Model, const mjData_* Data);
	/** This robot's vote for the scene's noslip pass in the step about to run (RammsMjNoSlip.h,
	 *  Ramms.MuJoCo.BrakeNoSlip): on while a stop brake or a drive's brake is closed. */
	static void VoteNoSlip(FDriveTable& Table, mjModel_* Model, const mjData_* Data);
	static void StepDrives(FDriveTable& Table, mjModel_* Model, const mjData_* Data, double Dt);
	/** Puts back every actuator StepDrives made a servo that is not in Keep
	 *  (null: every one). */
	static void RestoreStiffened(FDriveTable& Table, mjModel_* Model, const TSet<int32>* Keep);
	static void StepProfiles(FDriveTable& Table, const mjModel_* Model, const mjData_* Data, double Dt);
	/** Records each watched actuator's force over the step just finished. */
	static void StepEfforts(FDriveTable& Table, const mjModel_* Model, const mjData_* Data, double Dt);
	/** Actuator Id's force limits in Model (its force; bLimited false:
	 *  none): those in force now (bRated false), or its own rating -- a
	 *  stiff speed loop's range while one runs it, a capped actuator's saved
	 *  range, else the model's. */
	static void ForceLimitsOf(const FDriveTable& Table, const mjModel_* Model, int32 Id, bool bRated, bool& bOutLimited, double& OutLo, double& OutHi);
	/** Narrows each capped servo's force range, and puts back the ones
	 *  cleared (also on a dead table). */
	static void StepCaps(FDriveTable& Table, mjModel_* Model);
};
