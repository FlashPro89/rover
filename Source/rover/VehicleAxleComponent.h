// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "Engine/EngineTypes.h"
#include "Physics/PhysicsInterfaceDeclares.h"
#include "VehicleAxleComponent.generated.h"

class UStaticMesh;
class UVehicleWheelComponent;
class UVehicleWheelData;
struct FPropertyChangedEvent;

namespace Chaos
{
class FRigidBodyHandle_Internal;
}

/**
 * Groups a left/right UVehicleWheelComponent pair (fixed pair, created as default subobjects).
 *
 *  - AxleDependency: 0.0 = fully independent suspension,
 *    0.1-0.4 = independent with anti-roll bar force transfer,
 *    0.8-1.0 = solid axle beam behavior (shared compression / load).
 *  - Ackermann steering angle distribution (MaxSteerAngleDeg + AckermannFactor + WheelBaseCm).
 *  - Inter-wheel differential lock couples the left/right wheel spin states (J key).
 *  - Center-lock coupling hooks (K key, powertrain-driven): a load-weighted sync weight and a
 *    hard axle speed shift toward the powertrain's CommonAxleOmega (rigid axle-pair chain).
 *
 * Threading contract:
 *  - SetChassisPhysicsContext(): game thread (AVehiclePawn::BeginPlay) - caches the chassis
 *    FPhysicsActorHandle and pushes it + the chassis-local geometry cache into both wheels.
 *  - UpdateSuspensionSweeps() + SimulateAxle(): PHYSICS THREAD, called per fixed async tick by
 *    AVehiclePawn::AsyncPhysicsTickActor with the LIVE solver body handle
 *    (Chaos::FRigidBodyHandle_Internal from GetPhysicsThreadAPI): sweeps via
 *    FPhysicsInterface::GeomSweepSingle, all forces accumulated straight into the solver body
 *    (AddForce / AddTorque - no FPhysicsCommand wrappers).
 *  - DrawDebugTelemetry(): game thread (AVehiclePawn::Tick), DrawDebug* only.
 */
UCLASS(ClassGroup = (Vehicle), meta = (BlueprintSpawnableComponent))
class ROVER_API UVehicleAxleComponent : public USceneComponent
{
	GENERATED_BODY()

public:
	UVehicleAxleComponent();

	// ------------------------------------------------------------------
	// Wheels (fixed pair)
	// ------------------------------------------------------------------

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Axle")
	TObjectPtr<UVehicleWheelComponent> LeftWheel = nullptr;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Axle")
	TObjectPtr<UVehicleWheelComponent> RightWheel = nullptr;

	// ------------------------------------------------------------------
	// Shared wheel configuration (symmetric: pushed to BOTH wheels in BeginPlay)
	// ------------------------------------------------------------------

	/** Wheel / tire / suspension tuning asset for BOTH wheels of this axle (null = shared safe defaults). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle")
	TObjectPtr<UVehicleWheelData> WheelData = nullptr;

	/** Visual tire mesh for BOTH wheels of this axle (null = keep the wheel's Blueprint tire assignment). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle")
	TObjectPtr<UStaticMesh> TireMeshOverride = nullptr;

	/**
	 * Yaw the RIGHT wheel's tire mesh 180 deg around its vertical axis: a single shared tire
	 * asset is modeled with its outward face to one side, so the right side would otherwise show
	 * the backface. Disable for a side-symmetric mesh.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Visual")
	bool bMirrorRightTireMesh = true;

	// ------------------------------------------------------------------
	// Sweep (shared, pushed to BOTH wheels in BeginPlay)
	// ------------------------------------------------------------------

	/** Trace channel used by the suspension sweeps of BOTH wheels: the ground must block it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Sweep")
	TEnumAsByte<ECollisionChannel> SweepChannel = ECC_Visibility;

	/** Sweep against complex (per-poly) collision instead of simple shapes, BOTH wheels. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Sweep")
	bool bSweepComplex = true;

	// ------------------------------------------------------------------
	// Geometry
	// ------------------------------------------------------------------

	/** Distance between the left and right wheel hardpoints, cm (wheels are placed at +/- half of it). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Geometry",
			  meta = (ClampMin = "10", UIMin = "100", UIMax = "400", Units = "cm"))
	float TrackWidthCm = 160.f;

	// ------------------------------------------------------------------
	// Suspension coupling
	// ------------------------------------------------------------------

	/** 0 = fully independent, 0.1-0.4 = anti-roll bar transfer, 0.8-1.0 = solid axle beam. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Suspension",
			  meta = (ClampMin = "0", ClampMax = "1", UIMin = "0", UIMax = "1"))
	float AxleDependency = 0.2f;

	/** Anti-roll bar rate: force per cm of left/right compression difference, N/cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Suspension",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "20000"))
	float AntiRollBarStiffnessNPerCm = 1200.f;

	// ------------------------------------------------------------------
	// Steering
	// ------------------------------------------------------------------

	/**
	 * Max steer angle, degrees. 0 = non-steerable axle. The MAGNITUDE is the steering limit;
	 * the SIGN is the response phase: positive = the axle steers in phase with the shared steer
	 * command (front axles), negative = COUNTER-PHASE - the axle mirrors the command and turns
	 * to the opposite side (rear axles of a counter-steering rig).
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Steering",
			  meta = (ClampMin = "-60", ClampMax = "60", UIMin = "-60", UIMax = "60", Units = "deg"))
	float MaxSteerAngleDeg = 0.f;

	/** 0 = parallel steering, 1 = full Ackermann geometry. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Steering",
			  meta = (ClampMin = "0", ClampMax = "1", UIMin = "0", UIMax = "1"))
	float AckermannFactor = 0.6f;

	// ------------------------------------------------------------------
	// Drivetrain
	// ------------------------------------------------------------------

	/** Inter-wheel differential lock: couples the left/right wheel spin states. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Drivetrain")
	bool bAxleDiffLocked = false;

	/** This axle receives drive torque from the powertrain. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Drivetrain")
	bool bDriven = true;

	/** Handbrake locks this axle's wheels. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Drivetrain")
	bool bHandbrakeAxle = false;

	// ------------------------------------------------------------------
	// Runtime state
	// ------------------------------------------------------------------

	/** Steer angle currently applied, degrees. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Axle|State")
	float SteerAngleDeg = 0.f;

	// ------------------------------------------------------------------
	// Commands / queries
	// ------------------------------------------------------------------

	/**
	 * Steer command for this frame, degrees. The angle is distributed to the left/right wheels
	 * using the Ackermann geometry (TrackWidthCm, WheelBaseCm, AckermannFactor).
	 */
	void SetSteerAngle(float Degrees, float WheelBaseCm);

	/**
	 * Normalized steer command for this frame, -1..1. Every steerable axle scales the SAME
	 * normalized command by its OWN MaxSteerAngleDeg, so multiple steerable axles always start,
	 * ramp and reach full lock SIMULTANEOUSLY (synchronized multi-axle steering) while each axle
	 * still respects its individual limit. A NEGATIVE MaxSteerAngleDeg counter-steers: the axle
	 * mirrors the shared command and reaches full lock at the same |command|. WheelBaseCm is THIS
	 * axle's effective distance to the turn-center anchor: it scales the left/right Ackermann
	 * split to the axle's real geometry.
	 */
	void SetSteerAngleNormalized(float NormalizedCommand, float WheelBaseCm);

	/** Inter-wheel differential lock push (J key on the pawn, applied per async tick from the
	 *  control snapshot). Locked axle = equal 50/50 drive torque split (SetDriveTorque is
	 *  already symmetric) + HARD spin equalization in CoupleWheelSpeeds, so on a diagonal
	 *  hangout the loaded wheels keep dragging the rover forward. */
	void SetAxleDiffLocked(bool bLocked);

	/** Rigid center-diff coupling push from UVehiclePowertrainComponent::ApplyCenterDiffLockCoupling
	 *  (physics thread, AFTER this step's wheel dynamics): shift this axle's spin so its AVERAGE
	 *  omega equals CommonOmega - the dog clutch between the axle pairs (1-2 / 3-4 through the
	 *  transfer case). An open inter-wheel diff keeps its left/right delta (turning stays
	 *  possible); with bAxleDiffLocked engaged as well both wheels are set EXACTLY to CommonOmega,
	 *  so every wheel of the rover ends the step at the same CommonWheelOmega. */
	void SyncAxleSpeedToCommon(float CommonOmega);

	/** Center-lock sync weight of this axle: the sum of both wheels' normal loads with an
	 *  unloaded floor, so a hanging axle still follows the rigid drivetrain speed. */
	float GetCenterLockSyncWeight() const;

	/** Drive torque command for this frame, N*m per wheel. */
	void SetDriveTorque(float TorquePerWheelNm);

	/** Signed throttle command snapshot (-1..1) for this frame, forwarded to both wheels: the
	 *  released-throttle gate of the wheel's standstill spin killer. */
	void SetThrottleCommand(float SignedThrottle);

	/** Service brake torque command for this frame, N*m per wheel (ABS-capped per wheel). */
	void SetBrakeTorque(float TorquePerWheelNm);

	/** Handbrake / auto-hold torque command for this frame, N*m per wheel (never ABS-capped:
	 *  these brakes lock the wheels by design). */
	void SetHandbrakeTorque(float TorquePerWheelNm);

	/** Tuned safety cap for the spring / bump-stop force of both wheels, Newtons (0 = uncapped).
	 *  SimulateAxle combines it with the hard numerical ceiling (HardVerticalForceCapN). */
	void SetMaxSuspensionForceN(float Newtons);

	/** Physics-thread context push from AVehiclePawn::BeginPlay (game thread): caches the
	 *  chassis FPhysicsActorHandle (force target for the AxleDependency coupling) and pushes
	 *  the handle + chassis mass fallback into both wheels. */
	void SetChassisPhysicsContext(const FPhysicsActorHandle& InChassisHandle, float InChassisMassKgFallback);

	/** Alt+Tab / hitch recovery: zero the damper velocity of both wheels for the current tick
	 *  (previous compression := current compression). Physics thread only, called by
	 *  SimulateAxle when the incoming delta is pathological. */
	void ResetDamperState();

	/** Per-wheel sprung mass share (chassis mass / total wheels), kg. Pushed by AVehiclePawn::BeginPlay
	 *  and forwarded to both wheels for the dt-aware spring / damper stability clamps. */
	void SetSprungMassPerWheelKg(float Kilograms);

	/** Average spin of both wheels, rad/s (the powertrain derives its RPM from this). */
	float GetAverageAngularVelocity() const;

	int32 GetGroundedWheelCount() const;
	bool IsSteerable() const
	{
		// Negative limits steer too: the sign only flips the response phase (counter-steering).
		return FMath::Abs(MaxSteerAngleDeg) > KINDA_SMALL_NUMBER;
	}
	bool IsDriven() const
	{
		return bDriven;
	}
	bool UsesHandbrake() const
	{
		return bHandbrakeAxle;
	}

	void SetTelemetryEnabled(bool bEnabled);

	/** Game thread (AVehiclePawn::Tick, telemetry flag only): L/R contact line + steer /
	 *  dependency / diff-lock state. DrawDebug* is render-thread work - never call from the
	 *  physics thread. */
	void DrawDebugTelemetry() const;

	// ------------------------------------------------------------------
	// Pipeline
	// ------------------------------------------------------------------

	/** Physics thread: run the suspension sweep for both wheels against the physics scene from
	 *  the CURRENT solver pose (ChassisPTBody->X()/R()). */
	void UpdateSuspensionSweeps(Chaos::FRigidBodyHandle_Internal* ChassisPTBody);

	/** Physics tick: wheels (pose / velocity / mass reads + force accumulation through the
	 *  physics-thread solver body) + AxleDependency coupling + diff-lock coupling. Receives the
	 *  FIXED async delta (0.016667 s). Also enforces the hard per-wheel vertical-force ceiling
	 *  (3.5 g of the chassis weight share) on the suspension AND the AxleDependency transfer. */
	void SimulateAxle(float FixedDeltaTime, Chaos::FRigidBodyHandle_Internal* ChassisPTBody);

protected:
	virtual void BeginPlay() override;

#if WITH_EDITOR
	virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
#endif

private:
	/** Place the wheel hardpoints at +/- TrackWidthCm/2 (spawn, BeginPlay and track edits). */
	void PlaceWheels();

	/** Push WheelData / TireMeshOverride into both wheels (runtime BeginPlay only, never in editor hooks). */
	void ApplySharedWheelConfiguration();

	bool bDrawTelemetry = false;

	/** Tuned spring / bump-stop ceiling pushed by AVehiclePawn::BeginPlay, Newtons per wheel
	 *  (0 = uncapped). Combined with HardVerticalForceCapN in SimulateAxle. */
	float TunedMaxSuspensionForceN = 0.f;

	/** Hard numerical-stability ceiling on ONE wheel's total vertical force (spring + damper +
	 *  bump stop), Newtons: 3.5 g of the chassis weight share (= 3.5 * ChassisMassKg * 980 /
	 *  TotalWheels in native kg*cm/s^2). Never tunable, keeps extreme impacts numerically
	 *  stable. Computed in BeginPlay (ComputeHardForceCap). */
	float HardVerticalForceCapN = 0.f;

	/** Compute the hard per-wheel vertical-force ceiling from AVehiclePawn::ChassisMassKg and
	 *  the total wheel count (BeginPlay, game thread). */
	void ComputeHardForceCap();

	/** Effective per-wheel vertical-force ceiling: min(tuned cap, hard numerical cap). */
	float ComputeEffectiveSuspensionCapN() const;

	/** AxleDependency force transfer (anti-roll bar / solid beam) between the two wheels, clamped
	 *  to MaxForcePerWheelN (the same vertical-force ceiling as the suspension itself). Applied
	 *  directly to the physics-thread solver body (ChassisPTBody->AddForce / AddTorque at the
	 *  L/R contact points, native kg*cm/s^2). */
	void ApplyCouplingForces(float MaxForcePerWheelN, Chaos::FRigidBodyHandle_Internal* ChassisPTBody);

	/** bAxleDiffLocked: HARD-equalize both wheel spins to their average ((Left + Right) * 0.5),
	 *  no interpolation lag. Runs at the end of SimulateAxle, BEFORE the powertrain's center
	 *  diff sync (ApplyCenterDiffLockCoupling), so both locks compose into one CommonWheelOmega. */
	void CoupleWheelSpeeds(float DeltaTime);

	/** Chassis FPhysicsActorHandle, cached on the game thread in SetChassisPhysicsContext. The
	 *  pawn resolves the live physics-thread handle per tick and passes it into SimulateAxle;
	 *  this cached proxy is the BeginPlay-time ownership of the context. */
	FPhysicsActorHandle ChassisPhysicsActorHandle = nullptr;
};
