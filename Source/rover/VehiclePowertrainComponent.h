// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "VehiclePowertrainComponent.generated.h"

class UVehicleAxleComponent;
class UVehicleEngineData;
class UVehicleTransmissionData;

/**
 * Simplified arcade-sim powertrain for the modular N-axle rover.
 *
 *  - Engine RPM is derived from the average driven wheel angular velocity
 *    (wheel omega * gear ratio * final drive * low range), smoothed with FMath::FInterpTo
 *    and clamped between IdleRPM and MaxRPM.
 *  - Engine torque is read from UVehicleEngineData::TorqueCurve (X = RPM, Y = N*m).
 *  - Launch under load: with throttle in the engaged gear and slow wheels (gear 1 / R), the
 *    clutch slips (torque-converter mode): the engine revs toward a throttle-dependent launch
 *    target instead of being clamped to IdleRPM by the standing wheels, and the transmitted
 *    torque is multiplied by TorqueConverterStallMult (fading to x1.0 as the clutch locks).
 *  - Supports LOW/HIGH transfer case range and a RIGID center differential lock: when engaged,
 *    ApplyCenterDiffLockCoupling (physics thread, after the wheel-dynamics step) hard-syncs
 *    every driven axle's average spin to one load-weighted CommonAxleOmega (dog clutches).
 *
 * Threading contract: UpdatePowertrain() runs ON THE PHYSICS THREAD once per fixed async tick
 * (called by AVehiclePawn::AsyncPhysicsTickActor): it reads the wheel spin states this same
 * thread maintains and pushes per-axle drive torque. Configs are primed on the game thread
 * (PrimeConfigs, BeginPlay) so the lazy NewObject fallback never runs on the physics thread;
 * DrawDebugTelemetry is game-thread only (AVehiclePawn::Tick).
 */
UCLASS(ClassGroup = (Vehicle), meta = (BlueprintSpawnableComponent))
class ROVER_API UVehiclePowertrainComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UVehiclePowertrainComponent();

	// ------------------------------------------------------------------
	// Configuration
	// ------------------------------------------------------------------

	/** Engine tuning asset. Falls back to a GC-safe cached transient default when null. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Powertrain|Engine")
	TObjectPtr<UVehicleEngineData> EngineConfig = nullptr;

	/** Transmission tuning asset. Falls back to a GC-safe cached transient default when null. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Powertrain|Gearbox")
	TObjectPtr<UVehicleTransmissionData> TransmissionConfig = nullptr;

	/** R <-> D (reverse <-> first) direction shift delay, seconds. While it counts down around a
	 *  standstill, releasing the throttle engages the auto brake hold until the next throttle touch. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Powertrain|Gearbox",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "3", Units = "s"))
	float DirectionShiftDelay = 0.65f;

	// ------------------------------------------------------------------
	// Launch clutch / torque converter (launch-under-load slip region)
	// ------------------------------------------------------------------

	/** Launch slip target engine speed at ZERO throttle demand, RPM: TargetLaunchRPM interpolates
	 *  from this value up to LaunchTargetRPMMax with the throttle. While the wheels are too slow
	 *  to derive this speed, the clutch slips and the engine revs here instead of idling. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Powertrain|Launch",
			  meta = (ClampMin = "800", ClampMax = "4000", UIMin = "1000", UIMax = "3000", Units = "RPM"))
	float LaunchTargetRPMMin = 1100.f;

	/** Launch slip target engine speed at FULL throttle, RPM: the engine leaves the idle dead
	 *  spot and pulls the peak of the torque curve while the wheels are still nearly stopped. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Powertrain|Launch",
			  meta = (ClampMin = "900", ClampMax = "5000", UIMin = "1500", UIMax = "4000", Units = "RPM"))
	float LaunchTargetRPMMax = 2600.f;

	/** FInterpTo rate (1/s) the engine revs toward the launch target while the clutch slips. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Powertrain|Launch",
			  meta = (ClampMin = "0.5", UIMin = "1", UIMax = "12"))
	float LaunchRevInterpSpeed = 4.f;

	/** Clutch coupling ramp start, RPM: engine speed at/below which the coupling sits at its
	 *  floor (deep torque-converter stall). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Powertrain|Launch",
			  meta = (ClampMin = "500", ClampMax = "2000", UIMin = "700", UIMax = "1200", Units = "RPM"))
	float ClutchCouplingStartRPM = 850.f;

	/** Clutch coupling ramp width above ClutchCouplingStartRPM, RPM:
	 *  coupling = (RPM - Start) / Span, clamped to [ClutchCouplingMin, 1]. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Powertrain|Launch",
			  meta = (ClampMin = "200", ClampMax = "4000", UIMin = "800", UIMax = "2500", Units = "RPM"))
	float ClutchCouplingSpanRPM = 1400.f;

	/** Floor of the clutch coupling while slipping (0..1): even a fully stalled converter still
	 *  transmits at least this share of the multiplied torque to the drivetrain. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Powertrain|Launch",
			  meta = (ClampMin = "0.05", ClampMax = "1.0", UIMin = "0.1", UIMax = "1.0"))
	float ClutchCouplingMin = 0.25f;

	/** Torque converter stall multiplier: impeller-to-output torque multiplication at the full
	 *  stall (coupling floor), fading linearly to x1.0 as the clutch locks up. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Powertrain|Launch",
			  meta = (ClampMin = "1.0", ClampMax = "3.0", UIMin = "1.0", UIMax = "2.5"))
	float TorqueConverterStallMult = 1.6f;

	// ------------------------------------------------------------------
	// Runtime state (read-only)
	// ------------------------------------------------------------------

	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	float CurrentRPM = 0.f;

	/** Current gear: 0 = reverse, 1..N = forward gears. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	int32 CurrentGear = 1;

	/** True when the transfer case is in the LOW range. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	bool bLowRange = false;

	/** True when the center differential is locked (equal torque split, coupled prop-shaft speeds). */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	bool bCenterDiffLocked = false;

	/** Common drivetrain omega of the last rigid center-lock sync, rad/s (0 while the center
	 *  diff is open): every driven axle's average spin was forced to this value. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	float CommonAxleOmega = 0.f;

	/** Engine torque sampled from the torque curve for the current RPM, N*m. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	float CurrentEngineTorqueNm = 0.f;

	/** Smoothed throttle 0..1 actually used by the torque computation. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	float CurrentThrottle = 0.f;

	/** True while the auto brake hold keeps the stopped rover in place with brake torque
	 *  (engaged during the R <-> D shift delay only AFTER the rover stopped below ~15 cm/s with
	 *  the throttle fully released; released instantly by any raw throttle press > 0.05). */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	bool bAutoBrakeHold = false;

	/** Countdown of the pending R <-> D direction shift, seconds (0 = no shift pending). */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	float DirectionShiftTimer = 0.f;

	/** True while the launch slip region is active (throttle in the engaged gear + slow wheels
	 *  on gear 1 / R): the engine revs toward the launch target instead of being dragged down by
	 *  the wheels, and the torque converter multiplies the engine torque. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	bool bClutchSlipping = false;

	/** Current clutch coupling 0..1 (coupling floor = fully stalled converter, 1 = locked);
	 *  drives the torque converter torque multiplier during the launch slip. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	float ClutchCoupling = 0.f;

	/** Neutral latch set by AVehiclePawn::ExitVehicle (driver stepped out): drive torque is cut,
	 *  the engine idles decoupled from the wheels and the auto gearbox stops shifting. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	bool bNeutralGear = false;

	// ------------------------------------------------------------------
	// Setup
	// ------------------------------------------------------------------

	/** Wire up the axles fed by the center differential. Called once by AVehiclePawn after axle discovery. */
	void Initialize(const TArray<UVehicleAxleComponent*>& InDrivenAxles);

	/** Game thread only (AVehiclePawn::BeginPlay): resolve the effective engine / transmission
	 *  configs so the lazy NewObject fallbacks exist BEFORE the physics thread reads them in
	 *  UpdatePowertrain (NewObject is not thread-safe). */
	void PrimeConfigs();

	// ------------------------------------------------------------------
	// Per-frame update (game thread)
	// ------------------------------------------------------------------

	/** Reads wheel speeds, updates RPM / gearing and pushes per-axle drive torque. */
	void UpdatePowertrain(float DeltaTime);

	/** bCenterDiffLocked rigid coupling (PHYSICS THREAD only: AVehiclePawn::AsyncPhysicsTickActor
	 *  calls it AFTER the axle wheel-dynamics loop of this fixed step). Weight-averages all
	 *  driven axle spins (weight = wheel normal loads with an unloaded floor) into one
	 *  CommonAxleOmega and hard-syncs every driven axle to it within the SAME tick - the axle
	 *  pairs (1-2 / 3-4) cannot spin at different speeds under load. With the inter-wheel axle
	 *  locks engaged as well, all 8 wheels end the step at exactly the same CommonWheelOmega.
	 *  No DrawDebug* / game-thread UObject access here. */
	void ApplyCenterDiffLockCoupling();

	// ------------------------------------------------------------------
	// Driver inputs
	// ------------------------------------------------------------------

	/** @param Value smoothed throttle input: 0..1 forward, negative values request reverse. */
	void SetThrottle(float Value);

	float GetThrottle() const
	{
		return CurrentThrottle;
	}
	float GetRPM() const
	{
		return CurrentRPM;
	}

	/** True while the auto brake hold clamps the stopped rover (the pawn applies its torque). */
	bool IsAutoBrakeHoldActive() const
	{
		return bAutoBrakeHold;
	}

	void ToggleLowRange();
	void SetLowRange(bool bEnabled);

	void ToggleCenterDiffLock();
	void SetCenterDiffLocked(bool bLocked);

	/** Neutral latch for the driver-out state (game-thread single-bool write - the same
	 *  "atomic-enough toggle" contract as SetLowRange / SetCenterDiffLocked). */
	void SetNeutral(bool bNeutral);

	void SetTelemetryEnabled(bool bEnabled);

	/** Game thread only (AVehiclePawn::Tick): debug string with RPM / gear / range / center diff.
	 *  DrawDebug* is render-thread work - never call from the physics thread. */
	void DrawDebugTelemetry() const;

private:
	/**
	 * Effective configs. When a public asset reference is null, a cached transient default
	 * (created via NewObject with Outer = this and held in a UPROPERTY(Transient) field) is
	 * returned so the garbage collector can never collect the fallback out from under us.
	 */
	const UVehicleEngineData& GetEngineConfig() const;
	const UVehicleTransmissionData& GetTransmissionConfig() const;

	/** GC-safe transient defaults (Outer = this), created lazily on the game thread in the cpp. */
	UPROPERTY(Transient)
	TObjectPtr<UVehicleEngineData> CachedEngineDefaults = nullptr;

	UPROPERTY(Transient)
	TObjectPtr<UVehicleTransmissionData> CachedTransmissionDefaults = nullptr;

	/** Axles fed by the center differential (set via Initialize()). */
	UPROPERTY(Transient)
	TArray<TObjectPtr<UVehicleAxleComponent>> DrivenAxles;

	/** Raw throttle before the response smoothing is applied. */
	float RawThrottle = 0.f;

	/** Timer enforcing ShiftCooldown between automatic shifts, seconds. */
	float ShiftCooldownTimer = 0.f;

	bool bDrawTelemetry = false;

	// Internal steps of UpdatePowertrain().
	void UpdateEngineRPM(float DeltaTime);
	void UpdateGearing(float DeltaTime);
	void DistributeDriveTorque(float DeltaTime);
};
