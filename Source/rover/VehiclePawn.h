// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "InputActionValue.h"
#include "PhysicsEngine/BodyInstance.h"
#include "VehiclePawn.generated.h"

class UStaticMeshComponent;
class USpringArmComponent;
class UCameraComponent;
class UInputMappingContext;
class UInputAction;
class UEnhancedInputComponent;
class UVehiclePowertrainComponent;
class UVehicleAxleComponent;
class UVehicleCameraData;

/**
 * 8x8 offroad rover pawn.
 *
 *  - Root: UStaticMeshComponent chassis with SimulatePhysics = true.
 *  - Custom physics sub-stepping: FCalculateCustomPhysics bound to BodyInstance->AddCustomPhysics;
 *    the callback simulates every axle (spring/damper, coupling, tire forces) with the substep delta.
 *  - Camera rig: 3rd person orbit boom (mouse / gamepad right stick, auto-return behind the
 *    rover) + wheel/suspension close-up camera, toggled by hotkey. Tuning: UVehicleCameraData.
 *  - Axles added in a Blueprint are auto-discovered in BeginPlay, sorted front-to-back
 *    by local X, and the wheelbase is computed automatically (used for Ackermann).
 *  - Enhanced Input: Throttle, Brake, Steering, Handbrake, LowRangeToggle, DiffLockToggle,
 *    DebugDrawToggle, CameraToggle, Look (mouse) and GamepadLook (right stick).
 */
UCLASS()
class ROVER_API AVehiclePawn : public APawn
{
	GENERATED_BODY()

public:
	AVehiclePawn();

	// ------------------------------------------------------------------
	// Chassis
	// ------------------------------------------------------------------

	/** Root chassis mesh, physics simulation enabled. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Chassis")
	TObjectPtr<UStaticMeshComponent> Chassis = nullptr;

	/** Chassis mass override, kg. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Chassis",
			  meta = (ClampMin = "100", UIMin = "500", UIMax = "10000"))
	float ChassisMassKg = 3000.f;

	/** Center of mass offset relative to the chassis origin, cm. Lowering it stabilizes tall rovers. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Chassis", meta = (Units = "cm"))
	FVector CenterOfMassOffset = FVector(0.f, 0.f, -15.f);

	/** Suspension force ceiling per wheel, in g of that wheel's chassis weight share. Caps
	 * bump-stop launches on light vehicles (300 kg on default bump stops would exceed 1000 g). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Chassis",
			  meta = (ClampMin = "2", ClampMax = "20", UIMin = "2", UIMax = "10"))
	float MaxSuspensionGForce = 4.f;

	// ------------------------------------------------------------------
	// Axles
	// ------------------------------------------------------------------

	/** All axles discovered in BeginPlay (added in the Blueprint), sorted front-to-back by local X. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Axles")
	TArray<TObjectPtr<UVehicleAxleComponent>> Axles;

	/** Effective Ackermann wheelbase of the frontmost (reference) steerable axle, cm: its distance
	 *  to the steering turn-center anchor (see ComputeWheelBase). Computed from the sorted axle
	 *  positions in BeginPlay; with a single steerable axle this is the classic bicycle wheelbase. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Axles", meta = (Units = "cm"))
	float WheelBaseCm = 280.f;

	// ------------------------------------------------------------------
	// Powertrain
	// ------------------------------------------------------------------

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Powertrain")
	TObjectPtr<UVehiclePowertrainComponent> Powertrain = nullptr;

	// ------------------------------------------------------------------
	// Steering response
	// ------------------------------------------------------------------

	/** Rate at which the steering chases the input, deg/s. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Steering",
			  meta = (ClampMin = "10", UIMin = "60", UIMax = "400"))
	float SteerSpeedDegPerS = 120.f;

	/** Rate at which the steering returns to center, deg/s. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Steering",
			  meta = (ClampMin = "10", UIMin = "60", UIMax = "600"))
	float SteerReturnSpeedDegPerS = 180.f;

	// ------------------------------------------------------------------
	// Brakes
	// ------------------------------------------------------------------

	/** Service brake torque per wheel, N*m. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Brakes",
			  meta = (ClampMin = "0", UIMin = "500", UIMax = "10000"))
	float ServiceBrakeTorqueNm = 3000.f;

	/** Handbrake torque per wheel, N*m (applied to axles flagged bHandbrakeAxle). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Brakes",
			  meta = (ClampMin = "0", UIMin = "500", UIMax = "20000"))
	float HandbrakeTorqueNm = 5000.f;

	/** True: a throttle request against the direction of travel acts as a service brake until the
	 *  rover slows below ReverseEngageSpeedKmh, then the same key becomes a reverse gear request.
	 *  Without it, S (negative throttle) only yields a weak engine brake while driving forward. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Brakes")
	bool bReverseAsBrake = true;

	/** Speed below which an opposing throttle request stops braking and engages reverse, km/h.
	 *  Keep it small ("almost stopped") so the rover brakes to a near-full stop, then reverses. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Brakes",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "20"))
	float ReverseEngageSpeedKmh = 1.f;

	/** Auto brake hold torque per wheel, N*m. The powertrain engages the hold during the R <-> D
	 *  shift delay at a standstill with released throttle; any throttle touch releases it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Brakes",
			  meta = (ClampMin = "0", UIMin = "500", UIMax = "20000"))
	float AutoBrakeHoldTorqueNm = 3000.f;

	// ------------------------------------------------------------------
	// Camera rig
	// ------------------------------------------------------------------

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Camera")
	TObjectPtr<USpringArmComponent> CameraBoom = nullptr;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Camera")
	TObjectPtr<UCameraComponent> ChaseCamera = nullptr;

	/** Spring arm re-attached to the focus wheel in BeginPlay for the close-up view. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Camera")
	TObjectPtr<USpringArmComponent> WheelCameraBoom = nullptr;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Camera")
	TObjectPtr<UCameraComponent> WheelCamera = nullptr;

	/** Index into Axles[] followed by the wheel close-up camera. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Camera",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "3"))
	int32 WheelCameraAxleIndex = 0;

/** Chase camera tuning asset. Unassigned pawns get a GC-safe transient default in BeginPlay. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Camera")
	TObjectPtr<UVehicleCameraData> CameraConfig = nullptr;

	// ------------------------------------------------------------------
	// Enhanced Input (assign the assets in the Blueprint child; missing assets fall back to runtime defaults)
	// ------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputMappingContext> DefaultMappingContext = nullptr;

	/** Axis1D: -1..1 (W/S; negative = brake while moving, reverse near a standstill). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> ThrottleAction = nullptr;

	/** Axis1D: 0..1. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> BrakeAction = nullptr;

	/** Axis1D: -1..1 (A/D). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> SteeringAction = nullptr;

	/** Bool: hold to lock the handbrake axles. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> HandbrakeAction = nullptr;

	/** Bool: pressed - toggle the LOW/HIGH transfer case range. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> LowRangeToggle = nullptr;

	/** Bool: pressed - toggle the center differential lock. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> DiffLockToggle = nullptr;

	/** Bool: pressed - toggle bShowDebugTelemetry on the whole rover. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> DebugDrawToggle = nullptr;

	/** Bool: pressed - toggle between the 3rd person and the wheel close-up camera. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> CameraToggle = nullptr;

/** Axis2D (raw mouse deltas): X = yaw delta, Y = pitch delta. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> LookAction = nullptr;

	/** Axis2D (-1..1, gamepad right stick): X = yaw rate, Y = pitch rate. Kept separate from
	 *  LookAction because stick input is a rate (scaled by DeltaTime) while mouse input is a
	 *  per-frame delta. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> GamepadLookAction = nullptr;

	// ------------------------------------------------------------------
	// Input state (read-only)
	// ------------------------------------------------------------------

	/** Raw throttle input, -1..1. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Input")
	float ThrottleInput = 0.f;

	/** Raw brake input, 0..1. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Input")
	float BrakeInput = 0.f;

	/** Steering input smoothed toward the raw value, -1..1. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Input")
	float SteeringInput = 0.f;

	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Input")
	bool bHandbrakeActive = false;

	// ------------------------------------------------------------------
	// Debug
	// ------------------------------------------------------------------

	/** Single telemetry flag propagated to every rover component. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Debug")
	bool bShowDebugTelemetry = false;

	// ------------------------------------------------------------------
	// Blueprint helpers
	// ------------------------------------------------------------------

	/** Ground speed of the chassis, km/h. */
	UFUNCTION(BlueprintPure, Category = "Vehicle")
	float GetSpeedKmh() const;

	UFUNCTION(BlueprintPure, Category = "Vehicle")
	UVehiclePowertrainComponent* GetPowertrain() const
	{
		return Powertrain;
	}

	UFUNCTION(BlueprintCallable, Category = "Vehicle")
	void SetTelemetryEnabled(bool bEnabled);

protected:
	virtual void BeginPlay() override;
	virtual void Tick(float DeltaSeconds) override;
	virtual void SetupPlayerInputComponent(UInputComponent* PlayerInputComponent) override;

	// ------------------------------------------------------------------
	// Custom physics sub-stepping
	// ------------------------------------------------------------------

	/** Registered on the chassis body in BeginPlay and re-registered every tick: a sleeping body
	 *  ignores the callback and a recreated physics state drops the registration silently. */
	FCalculateCustomPhysics OnCalculateCustomPhysics;

	/** Physics thread callback: simulates every axle with the RAW substep delta. Each level
	 *  clamps it internally for the velocity math and applies dt-aware spring / damper stability
	 *  clamps against the real solver step. A pathological frame (pause / Alt+Tab, dt > 0.1 s or
	 *  ~zero) zeroes the wheel damper velocity for that frame. */
	void CustomPhysics(float DeltaTime, FBodyInstance* ChassisBody);

private:
	// ------------------------------------------------------------------
	// Game thread pipeline helpers
	// ------------------------------------------------------------------

	/** Discover Blueprint-added axles, sort them front-to-back by local X. */
	void ResolveAxles();

	/** Compute the steering geometry from the sorted axle positions: the turn-center anchor line,
	 *  the per-steerable-axle effective wheelbases (SteerAnchorDistanceCm) and WheelBaseCm (the
	 *  frontmost steerable axle's distance to the anchor). */
	void ComputeWheelBase();

	/** Smooth the steering input and push Ackermann angles to every steerable axle. */
	void UpdateSteering(float DeltaTime);

	/** Push throttle to the powertrain and brake/handbrake torques to the axles. */
	void UpdateDrivingInputs(float DeltaTime);

	/** Run the suspension sweep for every wheel (game thread contact caching). */
	void UpdateSuspensionSweeps();

	/** Attach the wheel close-up camera boom to the focus wheel. */
	void SetupCameraRig();

	/** Toggle between the chase camera and the wheel close-up camera. */
	void ToggleCameraView();

	/** Resolve the camera tuning asset, creating a GC-safe transient default (Outer = this). */
	UVehicleCameraData* ResolveCameraConfig();

	/** Add look deltas (deg): free yaw, pitch clamped by the camera config limits. */
	void AddCameraOrbitInput(float YawDeltaDeg, float PitchDeltaDeg);

	/** Auto-return the orbit after an input pause and apply the world-space boom rotation. */
	void UpdateCameraOrbit(float DeltaSeconds);

	/** Register the mapping context on the local player when possessed. */
	void ApplyDefaultMappingContext();

	void DrawPawnTelemetry() const;

	void BindInputActions(UEnhancedInputComponent* EnhancedInputComponent);

	/** Build a runtime keyboard mapping for any unassigned input assets (demo fallback). */
	void CreateRuntimeInputFallback();

	/** Raw steering input from Enhanced Input before smoothing. */
	float RawSteeringInput = 0.f;

	/** Smoothed steering angle sent to the steerable axles, degrees. */
	float CurrentSteerAngleDeg = 0.f;

	/** Per-axle effective Ackermann wheelbase, cm: distance from the axle to the steering
	 *  turn-center anchor (parallel to Axles, 0 for non-steerable axles). Computed once in
	 *  ComputeWheelBase; each steerable axle's left/right Ackermann split is built on its own
	 *  distance instead of the short steerable-to-steerable span. */
	TArray<float> SteerAnchorDistanceCm;

	/** Default boom view cached in BeginPlay (Blueprint-overridable). Its pitch/yaw fold into
	 *  the world-space boom rotation in UpdateCameraOrbit; the base roll is ignored (roll 0). */
	FRotator CameraBaseRotation = FRotator::ZeroRotator;

	/** Orbit state around the base view, deg (free yaw, pitch clamped by UVehicleCameraData). */
	float CameraOrbitYaw = 0.f;

	float CameraOrbitPitch = 0.f;

	/** Seconds since the last look input (mouse or right stick). */
	float TimeSinceLastLookInput = 0.f;

	// Diagnostics: one-shot flags for the physics pipeline health logs.
	bool bLoggedFirstCustomPhysics = false;
	bool bLoggedSleepWake = false;

	// ------------------------------------------------------------------
	// Physics-rate diagnostics (accumulated on the physics thread, flushed from Tick at 1 Hz)
	// ------------------------------------------------------------------

	/** Substeps executed since the last flush. */
	int32 DiagnosticSubstepCount = 0;

	/** Min / max substep delta since the last flush, seconds. */
	float DiagnosticMinSubstepDt = TNumericLimits<float>::Max();

	float DiagnosticMaxSubstepDt = 0.0f;

	/** Seconds accumulated toward the next 1 Hz diagnostics flush. */
	float DiagnosticFlushTimer = 0.0f;

	/** Set from Tick on a huge game-thread delta; CustomPhysics zeroes the wheel damper velocity
	 *  for that frame (one stale-anchor frame cannot inject phantom compression rates). */
	bool bBackgroundFrame = false;

	// ------------------------------------------------------------------
	// Enhanced Input handlers
	// ------------------------------------------------------------------

	void OnThrottleTriggered(const FInputActionValue& Value);
	void OnThrottleCompleted(const FInputActionValue& Value);
	void OnBrakeTriggered(const FInputActionValue& Value);
	void OnBrakeCompleted(const FInputActionValue& Value);
	void OnSteeringTriggered(const FInputActionValue& Value);
	void OnSteeringCompleted(const FInputActionValue& Value);
	void OnHandbrakeStarted(const FInputActionValue& Value);
	void OnHandbrakeCompleted(const FInputActionValue& Value);
	void OnLowRangeToggleStarted(const FInputActionValue& Value);
	void OnDiffLockToggleStarted(const FInputActionValue& Value);
	void OnDebugDrawToggleStarted(const FInputActionValue& Value);
	void OnCameraToggleStarted(const FInputActionValue& Value);

	void OnLookTriggered(const FInputActionValue& Value);

	void OnGamepadLookTriggered(const FInputActionValue& Value);
};
