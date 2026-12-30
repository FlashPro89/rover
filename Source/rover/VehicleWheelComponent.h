// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "Engine/EngineTypes.h"
#include "Physics/PhysicsInterfaceDeclares.h"
#include "VehicleTypes.h"
#include "VehicleWheelComponent.generated.h"

class UStaticMeshComponent;
class UStaticMesh;
class UPhysicalMaterial;
class UVehicleWheelData;
class AActor;
class UWorld;

namespace Chaos
{
	class FRigidBodyHandle_Internal;
}

/**
 * Single wheel of the modular N-axle rover.
 *
 * Responsibilities:
 *  - Shape sweep (Sphere / Capsule) instead of a single line trace to prevent
 *    micro-explosions on curbs, logs and rocks.
 *  - Hooke spring + damper with bump/rebound limits, accumulated straight into the solver body
 *    (Chaos::FRigidBodyHandle_Internal AddForce / AddTorque from the native async physics tick).
 *  - Stick-zone tire model: inside |omega * R - ground speed| <
 *    UVehicleWheelData::StickSlipThresholdCmPerS an implicit ground-reaction hold force pins
 *    the wheel spin onto the rolling speed (exact 1-to-1 rolling, unconditionally stable at the
 *    fixed async step); traction demand above mu * load breaks away into honest wheelspin and
 *    beyond the zone the patch saturates into kinetic sliding friction. WheelAngularVelocity is
 *    never kinematically overwritten with the chassis travel speed, so the visual spin angle
 *    always matches the true wheel spin; with the throttle released, any brake channel engaged
 *    (service brake / handbrake / auto-hold) AND the chassis nearly stopped (< 20 cm/s) the
 *    wheel is dead-locked at zero spin - on the move the brakes decelerate the wheel AND the
 *    chassis together through the contact patch (no locked-wheel ski slide while braking).
 *  - Simple ABS: the service brake is capped at a fraction of the available grip while rolling;
 *    handbrake / auto-hold bypass the cap (they lock the wheel by design).
 *  - Lateral stick anchor (brush model): while grounded, loaded and nearly at rest a virtual
 *    tread imprint is pinned to the world; a soft spring-damper restores the lateral deflection,
 *    capped at mu * NormalLoad with the anchor dragging behind the wheel on saturation (honest
 *    breakaway). A rover parked across a slope stands still on dry ground and slides smoothly
 *    on ice / over-steep grades instead of creeping sideways through pure viscous damping.
 *  - Longitudinal stick anchor (parking hold): while grounded, loaded, braked (service brake /
 *    handbrake / auto-hold channel) and nearly at rest along the rolling axis a second virtual
 *    tread imprint is pinned to the world; the same soft spring-damper brush restores the
 *    longitudinal deflection, capped at mu * NormalLoad. Below the ceiling a braked rover stands
 *    absolutely still on a grade (0 cm/s, no downhill creep); beyond it the anchor is DROPPED
 *    and the wheel honestly slides (ice / over-steep grades). Throttle demand, released brakes
 *    or liftoff free the wheel instantly.
 *  - Visual tire mesh moved along a virtual swing-arm arc with natural camber tilt.
 *  - Physical material query under the contact patch for friction and rolling resistance.
 *
 * Threading contract:
 *  - CacheChassisLocalGeometry(): game thread, once at BeginPlay (static chassis-relative data)
 *    plus the physics-thread context (chassis FPhysicsActorHandle, world / owner raw pointers).
 *  - UpdateSuspensionSweep() + SimulateSuspension(): PHYSICS THREAD, called per fixed async tick
 *    by AVehiclePawn::AsyncPhysicsTickActor with the LIVE solver body handle
 *    (Chaos::FRigidBodyHandle_Internal from FSingleParticlePhysicsProxy::GetPhysicsThreadAPI).
 *    Pose / velocity / mass reads (X/R/V/W/M) and the spring + tire force application
 *    (AddForce / AddTorque, native kg*cm/s^2) all go through that handle; the shape sweep runs
 *    against the physics scene (FPhysicsInterface::GeomSweepSingle). No FPhysicsCommand
 *    wrappers (game-thread-only ensures + stale game-thread pose), no game-thread-only UObject
 *    getters.
 *  - UpdateVisualTransform(): game thread (component tick, TG_PostUpdateWork): tire mesh
 *    transform + debug telemetry drawing only.
 */
UCLASS(ClassGroup = (Vehicle), meta = (BlueprintSpawnableComponent))
class ROVER_API UVehicleWheelComponent : public USceneComponent
{
	GENERATED_BODY()

public:
	UVehicleWheelComponent();

	// ------------------------------------------------------------------
	// Configuration
	// ------------------------------------------------------------------

	/**
	 * Axle-wide wheel / tire / suspension tuning asset, pushed by UVehicleAxleComponent::BeginPlay
	 * so both wheels of an axle always share one symmetric configuration. Read-only: configure the
	 * asset on the owning axle (UVehicleAxleComponent::WheelData), never per wheel. Falls back to a
	 * shared safe default when null.
	 */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Wheel", Transient)
	TObjectPtr<UVehicleWheelData> WheelConfig = nullptr;

	/**
	 * Trace channel used by the suspension sweep. Pushed by the owning axle
	 * (UVehicleAxleComponent::SweepChannel): read-only per wheel, configure it on the axle so
	 * both sides always stay symmetric. Defaults to ECC_Visibility when never pushed.
	 */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Wheel|Sweep", Transient)
	TEnumAsByte<ECollisionChannel> SweepChannel = ECC_Visibility;

	/**
	 * Sweep against complex (per-poly) collision instead of simple shapes. Pushed by the owning
	 * axle (UVehicleAxleComponent::bSweepComplex): read-only per wheel, configure it on the axle.
	 */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Wheel|Sweep", Transient)
	bool bSweepComplex = true;

	/** Visual tire mesh pushed by the owning axle and applied to TireMesh (read-only per wheel). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Wheel|Visual", Transient)
	TObjectPtr<UStaticMesh> TireMeshOverride = nullptr;

	/** Visual tire mesh child (moved along the virtual swing-arm arc, non-physical). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Wheel|Visual")
	TObjectPtr<UStaticMeshComponent> TireMesh = nullptr;

	// ------------------------------------------------------------------
	// Runtime state (updated by the suspension pipeline, read-only)
	// ------------------------------------------------------------------

	/** True when the suspension supports the wheel on the ground. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Wheel|State")
	bool bIsGrounded = false;

	/** Current distance between the hardpoint and the wheel center, cm. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Wheel|State")
	float SuspensionLengthCm = 0.f;

	/** Current compression normalized to 0..1 of the travel length. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Wheel|State")
	float Compression01 = 0.f;

	/** Vertical (suspension) load carried by this wheel, Newtons. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Wheel|State")
	float NormalLoadN = 0.f;

	/** Wheel spin angular velocity, rad/s (the powertrain derives its RPM from this). */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Wheel|State")
	float WheelAngularVelocity = 0.f;

	/** Steer angle currently applied, degrees. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Wheel|State")
	float SteerAngleDeg = 0.f;

	/** Friction multiplier from the physical material under the contact patch. Game-thread
	 *  mirror of the physics-thread POD CurrentSurfaceFriction (written once per sweep). */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Wheel|State")
	float SurfaceFriction = 1.f;

	/** Rolling resistance multiplier from the physical material under the contact patch. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Wheel|State")
	float RollingResistance = 1.f;

	// ------------------------------------------------------------------
	// Commands (called by UVehicleAxleComponent / AVehiclePawn)
	// ------------------------------------------------------------------

	/**
	 * Symmetric configuration push from the owning axle (UVehicleAxleComponent::BeginPlay, runtime):
	 * the shared tuning asset + tire mesh + sweep settings (channel, complex-trace flag).
	 * A null asset resets this wheel to the shared transient defaults inside GetEffectiveConfig().
	 */
	void SetAxleConfiguration(UVehicleWheelData* InWheelData, UStaticMesh* InTireMeshOverride,
		TEnumAsByte<ECollisionChannel> InSweepChannel, bool bInSweepComplex);

	/**
	 * Side marker pushed by the owning axle for the RIGHT wheel: yaw the shared tire mesh 180 deg
	 * around its own vertical axis so its molded outward face points away from the chassis, and
	 * treat this side as the camber tilt reference (the opposite side inverts the angle).
	 * Spin and steering behavior is unaffected.
	 */
	void SetTireMeshMirrored(bool bMirrored);

	/** Steer angle command for this frame, degrees. */
	void SetSteerAngle(float Degrees);

	/** Drive torque command for this frame, N*m per wheel. */
	void SetDriveTorque(float NewtonMeters);

	/** Service brake torque command for this frame, N*m per wheel. Capped by the optional ABS
	 *  at a fraction of the available grip while rolling (SimulateSuspension), so the contact
	 *  patch stays unsaturated and the wheel keeps rolling with the ground. */
	void SetBrakeTorque(float NewtonMeters);

	/** Handbrake / auto-hold torque command for this frame, N*m per wheel. NEVER capped by the
	 *  ABS: these brakes lock the wheel by design (drifting, holding on a slope). */
	void SetHandbrakeTorque(float NewtonMeters);

	/** Signed throttle command snapshot (-1..1) pushed every async tick by the pawn: released-
	 *  throttle gate of the standstill spin killer. An airborne wheel under throttle must keep
	 *  spinning up to the free-spin rev limiter instead of decaying to rest mid-air. */
	void SetThrottleCommand(float SignedThrottle);

	/** Alt+Tab / hitch recovery: previous compression := current compression, so the next
	 *  suspension substep computes zero damper velocity (no phantom impulse after a huge frame).
	 *  Physics thread only, called by UVehicleAxleComponent::ResetDamperState. */
	void ResetDamperDelta();

	/** Per-wheel sprung mass share (chassis mass / total wheels), kg. Pushed by the axle from
	 *  AVehiclePawn::BeginPlay and consumed by the dt-aware spring / damper stability clamps in
	 *  SimulateSuspension. 0 = fallback (chassis body mass / 8). */
	void SetSprungMassPerWheelKg(float Kilograms);

	/** Safety cap for the spring / bump-stop force of this wheel, Newtons (0 = uncapped).
	 *  Set by the pawn from the chassis mass so a light rover cannot be launched by the bump stop. */
	float MaxSuspensionForceN = 0.f;

	float GetAngularVelocity() const
	{
		return WheelAngularVelocity;
	}
	bool IsGrounded() const
	{
		return bIsGrounded;
	}
	float GetNormalLoad() const
	{
		return NormalLoadN;
	}

	/** PHYSICS THREAD read (buoyancy paddle model): the wheel center of THIS async tick =
	 *  hardpoint + down x suspension length, straight from the sweep caches that
	 *  UpdateSuspensionSweep wrote earlier in the same fixed step. */
	FVector GetWheelCenterWorldThisTick() const
	{
		return HardpointWorldThisTick + DownWorldThisTick * SuspensionLengthCm;
	}

	/** PHYSICS THREAD read: the steered forward axis of THIS async tick (sweep cache). */
	const FVector& GetForwardWorldThisTick() const
	{
		return ForwardWorldThisTick;
	}

	/** Rolling radius of the tire from the effective config (UVehicleWheelData::WheelRadiusCm), cm. */
	float GetWheelRadiusCm() const;

	/** Current spring compression in cm (may exceed the travel inside the bump-stop zone). */
	float GetCompressionCm() const;

	/** Cached world-space contact point (falls back to the wheel location when airborne). */
	FVector GetContactPointWorld() const;

	/** Debug-draw anchor on the INTERPOLATED VISUAL chain (game thread only): the rendered wheel
	 *  center (tire mesh world location) lowered by the wheel radius along the chassis up axis.
	 *  Never anchor drawing on the raw physics-thread contact cache - it steps at the fixed async
	 *  tick while the visual meshes glide at the render rate. */
	FVector GetVisualContactPointWorld() const;

	/** Directly set the wheel spin state (used by the axle diff-lock coupling). */
	void SetAngularVelocity(float RadiansPerSecond);

	/** Read-only state snapshot for HUD / debug purposes. */
	FVehicleWheelTelemetry GetTelemetry() const;

	void SetTelemetryEnabled(bool bEnabled);

	// ------------------------------------------------------------------
	// Pipeline
	// ------------------------------------------------------------------

	/** Game thread (BeginPlay, via the axle): cache the STATIC chassis-relative geometry
	 *  (hardpoint offset, suspension axis, wheel rotation) and the physics-thread context
	 *  (world / owner raw pointers). Nothing here changes during simulation. */
	void CacheChassisLocalGeometry();

	/** Physics thread context push from AVehiclePawn::BeginPlay: the cached chassis
	 *  FPhysicsActorHandle + the chassis mass fallback for the stability clamps. */
	void SetChassisPhysicsContext(const FPhysicsActorHandle& InChassisHandle, float InChassisMassKgFallback);

	/**
	 * Physics tick (fixed async step): read the CURRENT solver pose (ChassisPTBody->X()/R()),
	 * run the shape sweep against the physics scene (FPhysicsInterface::GeomSweepSingle,
	 * ignoring the chassis actor), then recompute the suspension length from that chassis body
	 * transform versus the world contact point. Must only be called from the physics thread
	 * (AVehiclePawn::AsyncPhysicsTickActor pipeline).
	 */
	void UpdateSuspensionSweep(Chaos::FRigidBodyHandle_Internal* ChassisPTBody);

	/**
	 * Physics tick, right after UpdateSuspensionSweep(): apply spring / damper / bump-stop
	 * forces at the strut hardpoint and longitudinal + lateral tire forces at the contact patch
	 * by accumulating them straight into the solver body (ChassisPTBody->AddForce / AddTorque,
	 * native kg*cm/s^2 = Newtons * 100), and integrate the wheel spin. Receives the FIXED async
	 * delta (0.016667 s). Body velocity / mass reads go through the same physics-thread handle
	 * (V/W/M). Must only be called from the physics thread.
	 */
	void SimulateSuspension(float FixedDeltaTime, Chaos::FRigidBodyHandle_Internal* ChassisPTBody);

	/** Post-physics: place the tire mesh on the virtual swing-arm arc with camber / steer / spin.
	 *  The spin angle itself integrates on the physics thread (SimulateSuspension); DeltaTime is
	 *  unused and kept for signature compatibility. */
	void UpdateVisualTransform(float DeltaTime);

	virtual void TickComponent(float DeltaTime, ELevelTick TickType,
							   FActorComponentTickFunction* ThisTickFunction) override;

private:
	/** Effective config: WheelConfig when set, otherwise the GC-safe cached transient default. */
	const UVehicleWheelData& GetEffectiveConfig() const;

	/** Game thread: lazily create the transient fallback config (NewObject with Outer = this). */
	void EnsureDefaultConfig();

	/** GC-safe transient fallback config (Outer = this), held in a UPROPERTY so GC keeps it alive. */
	UPROPERTY(Transient)
	TObjectPtr<UVehicleWheelData> CachedWheelDefaults = nullptr;

	// Contact data cached on the physics thread by UpdateSuspensionSweep().
	bool bSweepHitCached = false;
	// Diagnostics: logs the very first sweep result of this wheel.
	bool bLoggedFirstSweep = false;
	FVector CachedImpactPoint = FVector::ZeroVector; // world space contact point
	FVector CachedImpactNormal = FVector::UpVector;	 // world space contact normal
	// Surface friction (mu) of the CURRENT contact patch: POD extracted ONCE from the
	// UPhysicalMaterial hit by UpdateSuspensionSweep (the physics thread dereferences the
	// material pointer exactly once, under a validity check in CachePhysicalMaterial; all
	// consumers - SimulateSuspension grip budgets, telemetry mirror - read only this float).
	// 1.0 when the surface has no UPhysicalMaterial or the wheel is airborne. No object /
	// weak pointer is cached here: TWeakObjectPtr bookkeeping is game-thread-only state.
	float CurrentSurfaceFriction = 1.f;

	// Chassis-relative geometry cached ONCE on the game thread (CacheChassisLocalGeometry) and
	// re-applied to the CURRENT chassis pose every async tick (thread-safe pipeline).
	FVector HardpointOffsetFromChassis = FVector::ZeroVector;
	FVector SuspensionAxisChassisLocal = FVector(0.f, 0.f, -1.f);
	FQuat WheelQuatChassisLocal = FQuat::Identity;

	// Physics-thread context, cached on the game thread in BeginPlay so the async tick never
	// calls game-thread-only UObject getters: the chassis body proxy (the pawn resolves the live
	// solver handle per tick via GetPhysicsThreadAPI and passes it down), the real chassis mass
	// (stability-clamp fallback), the owning world (sweep scene) and the owning actor (sweep
	// ignore filter). Raw pointers are safe to READ from the physics thread for the lifetime of
	// the vehicle; they are never dereferenced as UObject interfaces.
	FPhysicsActorHandle ChassisPhysicsActorHandle = nullptr;
	float ChassisMassKgFallback = 3000.f;
	UWorld* CachedWorldRaw = nullptr;
	AActor* CachedOwnerRaw = nullptr;

	// Pose-derived world vectors of the CURRENT async tick (physics thread only, filled by
	// UpdateSuspensionSweep and consumed by SimulateSuspension on the same thread).
	FVector HardpointWorldThisTick = FVector::ZeroVector;
	FVector DownWorldThisTick = FVector(0.f, 0.f, -1.f);
	FVector ForwardWorldThisTick = FVector::ForwardVector;

	// Damper state: suspension length of the previous substep, cm.
	float LastSuspensionLengthCm = 0.f;

	// Commanded torques for the current frame, N*m.
	float DriveTorqueNm = 0.f;
	float BrakeTorqueNm = 0.f;

	// Handbrake / auto-hold torque channel, N*m: bypasses the service-brake ABS cap on purpose
	// (these brakes lock the wheel by design: drifting, holding on a slope).
	float HandbrakeTorqueNm = 0.f;

	// Signed throttle command of the current tick (-1..1, pawn control snapshot): released-
	// throttle gate of the standstill spin killer. POD write/read on the physics thread
	// (AVehiclePawn::AsyncPhysicsTickActor -> UVehicleAxleComponent::SetThrottleCommand).
	float ThrottleCommand = 0.f;

	// Compression velocity from the previous substep, cm/s (damper input).
	float LastCompressionVelocityCmPerS = 0.f;

	// Per-wheel sprung mass share (chassis mass / total wheels), kg. Set by the axle from
	// AVehiclePawn::BeginPlay; feeds the dt-aware spring / damper stability clamps.
	float SprungMassKgPerWheel = 0.f;

	// One-shot damper freeze, set by ResetDamperDelta after a pathological frame (pause /
	// Alt+Tab): the next substep computes zero compression velocity regardless of the length
	// delta, then the flag clears itself.
	bool bFreezeDamperNextSubstep = false;

	// Integrated visual spin angle, degrees. Integrated on the PHYSICS thread inside
	// SimulateSuspension (substep-accurate), ALWAYS from the physical WheelAngularVelocity -
	// never from the chassis travel speed and never from a stick-regime substitution: while
	// the contact honestly sticks, the slip-friction brush keeps the spin on the rolling
	// speed; while the wheel slips, the mesh spins with the surplus slip; and while the
	// handbrake / full brake locks the wheel (spin pinned to zero) the tire mesh honestly
	// freezes and slides locked. UpdateVisualTransform only reads it.
	float VisualSpinAngleDeg = 0.f;

	// Rolling speed reference of the last grounded substep, rad/s (0 when airborne): the
	// telemetry slip readout subtracts it from WheelAngularVelocity.
	float LastRollingOmegaRadPerS = 0.f;

	// True when the last substep saturated the friction circle (sliding contact regime): the
	// wheel spin decouples from the rolling speed and the surplus slip survives.
	bool bContactSliding = false;

	// Lateral stick anchor (static tread grip / brush model, physics thread only): world-space
	// pin of the virtual tread imprint. Valid=false while airborne / unloaded / after a
	// ResetDamperDelta recovery - the next rest tick re-pins it at the fresh contact point.
	FVector LateralStickAnchorWorld = FVector::ZeroVector;
	bool bLateralStickAnchorValid = false;

	// Longitudinal stick anchor (static parking grip, physics thread only): world-space pin of
	// the BRAKED contact patch. Valid=false while airborne / unloaded / under throttle / with
	// the brakes released / after a saturation breakaway / after a ResetDamperDelta recovery -
	// the next braked rest tick re-pins it at the fresh contact point.
	FVector LongitudinalAnchorWorld = FVector::ZeroVector;
	bool bHasLongitudinalAnchor = false;

	// Stick-anchor diagnostics refreshed per substep (physics thread writes, game-thread debug
	// draw reads the PODs): anchor engagement flag + current lateral deflection, cm.
	bool bLateralStickEngaged = false;
	float LateralStickDeflectionCm = 0.f;

	// Longitudinal stick-anchor diagnostics refreshed per substep (physics thread writes,
	// game-thread debug draw reads the PODs): parking-hold engagement flag + current
	// longitudinal deflection, cm.
	bool bLongitudinalStickEngaged = false;
	float LongitudinalStickDeflectionCm = 0.f;

	// Mirrored tire visual (right side of an axle): UpdateVisualTransform yaws the shared tire
	// mesh 180 deg around its own vertical axis so the molded outward face points outwards.
	// Also marks the camber reference side: the opposite (left) wheels invert the tilt angle.
	bool bTireMeshMirrored = false;

	bool bDrawTelemetry = false;

	// Internal: physical material caching from the sweep hit (physics thread, POD reads only).
	void CachePhysicalMaterial(UPhysicalMaterial* PhysMaterial);
	void DrawDebugTelemetry() const;
};
