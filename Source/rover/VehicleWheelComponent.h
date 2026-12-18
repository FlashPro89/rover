// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "Engine/EngineTypes.h"
#include "VehicleTypes.h"
#include "VehicleWheelComponent.generated.h"

class UStaticMeshComponent;
class UStaticMesh;
class UPhysicalMaterial;
class UVehicleWheelData;
struct FBodyInstance;

/**
 * Single wheel of the modular N-axle rover.
 *
 * Responsibilities:
 *  - Shape sweep (Sphere / Capsule) instead of a single line trace to prevent
 *    micro-explosions on curbs, logs and rocks.
 *  - Hooke spring + damper with bump/rebound limits, applied via AddForceAtLocation
 *    inside the chassis physics substep (no physics work on the component tick).
 *  - Two-regime tire spin model: STICK (longitudinal demand inside the friction circle) locks
 *    the spin onto the rolling speed, so the tire mesh always matches the ground travel;
 *    SLIDE (saturated circle: mud wheelspin, handbrake lock-up) keeps the surplus slip through
 *    a gentle viscous coupling.
 *  - Simple ABS: the service brake is capped at a fraction of the available grip while rolling;
 *    handbrake / auto-hold bypass the cap (they lock the wheel by design).
 *  - Visual tire mesh moved along a virtual swing-arm arc with natural camber tilt.
 *  - Physical material query under the contact patch for friction and rolling resistance.
 *
 * Threading contract:
 *  - UpdateSuspensionSweep(): game thread, called once per frame by AVehiclePawn.
 *  - SimulateSuspension(): physics thread, called by AVehiclePawn::CustomPhysics per substep;
 *    the compression is recomputed against the CURRENT chassis body transform
 *    (ChassisBody->GetUnrealWorldTransform()) relative to the cached world contact point.
 *  - UpdateVisualTransform(): game thread (component tick, TG_PostPhysics).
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

	/** Trace channel used by the suspension sweep. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Sweep")
	TEnumAsByte<ECollisionChannel> SweepChannel = ECC_Visibility;

	/** Sweep against complex (per-poly) collision instead of simple shapes. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Sweep")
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

	/** Friction multiplier from the physical material under the contact patch. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Wheel|State")
	float SurfaceFriction = 1.f;

	/** Rolling resistance multiplier from the physical material under the contact patch. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Wheel|State")
	float RollingResistance = 1.f;

	// ------------------------------------------------------------------
	// Commands (called by UVehicleAxleComponent / AVehiclePawn)
	// ------------------------------------------------------------------

	/**
	 * Symmetric configuration push from the owning axle (UVehicleAxleComponent::BeginPlay, runtime).
	 * A null asset resets this wheel to the shared transient defaults inside GetEffectiveConfig().
	 */
	void SetAxleConfiguration(UVehicleWheelData* InWheelData, UStaticMesh* InTireMeshOverride);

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

	/** Current spring compression in cm (may exceed the travel inside the bump-stop zone). */
	float GetCompressionCm() const;

	/** Cached world-space contact point (falls back to the wheel location when airborne). */
	FVector GetContactPointWorld() const;

	/** Directly set the wheel spin state (used by the axle diff-lock coupling). */
	void SetAngularVelocity(float RadiansPerSecond);

	/** Read-only state snapshot for HUD / debug purposes. */
	FVehicleWheelTelemetry GetTelemetry() const;

	void SetTelemetryEnabled(bool bEnabled);

	// ------------------------------------------------------------------
	// Pipeline
	// ------------------------------------------------------------------

	/** Game thread: run the shape sweep, refresh the cached contact point / normal / physical material. */
	void UpdateSuspensionSweep();

	/**
	 * Physics substep: recompute the suspension length from the CURRENT chassis body transform
	 * versus the cached world contact point, then apply spring / damper / bump-stop forces and
	 * longitudinal tire forces, and integrate the wheel spin.
	 * Receives the RAW solver delta: it is clamped internally for the compression-velocity math
	 * and used as-is by the dt-aware spring / damper stability clamps (their numerical limits
	 * depend on the REAL solver step, not on the clamped value).
	 * Must only be called from AVehiclePawn::CustomPhysics.
	 */
	void SimulateSuspension(float SolverDeltaTime, FBodyInstance* ChassisBody);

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

	// Contact data cached on the game thread by UpdateSuspensionSweep().
	bool bSweepHitCached = false;
	// Diagnostics: logs the very first sweep result of this wheel.
	bool bLoggedFirstSweep = false;
	FVector CachedImpactPoint = FVector::ZeroVector; // world space contact point
	FVector CachedImpactNormal = FVector::UpVector;	 // world space contact normal
	TWeakObjectPtr<UPhysicalMaterial> CachedPhysMaterial;

	// Chassis-relative geometry cached by UpdateSuspensionSweep() and re-applied to the
	// CURRENT chassis body transform inside the physics substep (thread-safe pipeline).
	FVector HardpointOffsetFromChassis = FVector::ZeroVector;
	FVector SuspensionAxisChassisLocal = FVector(0.f, 0.f, -1.f);
	FVector WheelForwardChassisLocal = FVector::ForwardVector;

	// Damper state: suspension length of the previous substep, cm.
	float LastSuspensionLengthCm = 0.f;

	// Commanded torques for the current frame, N*m.
	float DriveTorqueNm = 0.f;
	float BrakeTorqueNm = 0.f;

	// Handbrake / auto-hold torque channel, N*m: bypasses the service-brake ABS cap on purpose
	// (these brakes lock the wheel by design: drifting, holding on a slope).
	float HandbrakeTorqueNm = 0.f;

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
	// SimulateSuspension (substep-accurate): while the contact sticks, the accumulated angle
	// equals the exact ground travel, so the tire mesh cannot visibly slip against the chassis
	// movement. UpdateVisualTransform only reads it.
	float VisualSpinAngleDeg = 0.f;

	// Rolling speed reference of the last grounded substep, rad/s (0 when airborne): the
	// telemetry slip readout subtracts it from WheelAngularVelocity.
	float LastRollingOmegaRadPerS = 0.f;

	// True when the last substep saturated the friction circle (sliding contact regime): the
	// wheel spin decouples from the rolling speed and the surplus slip survives.
	bool bContactSliding = false;

	// Mirrored tire visual (right side of an axle): UpdateVisualTransform yaws the shared tire
	// mesh 180 deg around its own vertical axis so the molded outward face points outwards.
	// Also marks the camber reference side: the opposite (left) wheels invert the tilt angle.
	bool bTireMeshMirrored = false;

	bool bDrawTelemetry = false;

	// Internal steps of the physics substep.
	void ApplySuspensionForces(float DeltaTime, FBodyInstance* ChassisBody);
	void ApplyLongitudinalForces(float DeltaTime, FBodyInstance* ChassisBody);
	void CachePhysicalMaterial(UPhysicalMaterial* PhysMaterial);
	void DrawDebugTelemetry() const;
};
