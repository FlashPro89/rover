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
	 *  (engaged during the R <-> D shift delay with released throttle; released by gas). */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	bool bAutoBrakeHold = false;

	/** Countdown of the pending R <-> D direction shift, seconds (0 = no shift pending). */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Powertrain|State")
	float DirectionShiftTimer = 0.f;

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
