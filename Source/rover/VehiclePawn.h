// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "InputActionValue.h"
#include "Physics/PhysicsInterfaceDeclares.h"
#include "VehiclePawn.generated.h"

class ARoverCharacter;
class APlayerController;
class UStaticMeshComponent;
class USpringArmComponent;
class UCameraComponent;
class UInputMappingContext;
class UInputAction;
class UEnhancedInputComponent;
class UVehiclePowertrainComponent;
class UVehicleAxleComponent;
class UVehicleBuoyancyComponent;
class UVehicleCameraData;
class AVehicleWaterBody;

/**
 * 8x8 offroad rover pawn.
 *
 *  - Root: UStaticMeshComponent chassis with SimulatePhysics = true.
 *  - Native async physics: AsyncPhysicsTickActor runs the ENTIRE vehicle simulation (steering
 *    distribution, powertrain, per-wheel sweeps and spring/damper/tire forces via the
 *    FPhysicsInterface Read/Write API) on the physics thread at the fixed async step
 *    (Project Settings -> Tick Physics Async, Async Fixed Time Step Size = 1/60 s), fully
 *    decoupled from the render frame rate.
 *  - Camera rig: 3rd person orbit boom (mouse / gamepad right stick, auto-return behind the
 *    rover) + wheel/suspension close-up camera, toggled by hotkey. Tuning: UVehicleCameraData.
 *  - Axles added in a Blueprint are auto-discovered in BeginPlay, sorted front-to-back
 *    by local X, and the wheelbase is computed automatically (used for Ackermann).
 *  - Spawn: the pawn auto-possesses Player0 (level-placed, no GameMode needed), then relocates
 *    ONCE to the engine-chosen APlayerStart (tags / occupation aware) with a ResetPhysics
 *    teleport + configurable lift; levels without a PlayerStart keep the placed pose.
 *  - Enhanced Input: Throttle, Brake, Steering, Handbrake, LowRangeToggle, DiffLockToggle,
 *    AxleDiffLockToggle, DebugDrawToggle, CameraToggle, Look (mouse), GamepadLook (right stick)
 *    and InteractToggle (F key: exit the vehicle / hand control to the on-foot driver).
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
	// Spawn placement
	// ------------------------------------------------------------------

	/** True: on the FIRST possession the pawn relocates to the PlayerStart selected by the engine
	 *  (AGameModeBase::FindPlayerStart - honors PlayerStart tags / occupation), instead of staying
	 *  where the pawn is placed in the level (AutoPossessPlayer captures the pawn in place and the
	 *  GameMode never runs SpawnDefaultPawnFor). No PlayerStart in the level: the placed pose is
	 *  kept and a warning is logged. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Spawn")
	bool bSpawnAtPlayerStart = true;

	/** Vertical lift above the PlayerStart origin, cm: lets the wheel colliders start clear of the
	 *  ground (axles hang below the chassis origin); the suspension settles the short drop. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Spawn",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "200"))
	float SpawnHeightOffsetCm = 25.f;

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

	/** Water simulation (advanced on the PHYSICS thread from AsyncPhysicsTickActor, after the
	 *  axle loop): hull pontoon buoyancy, flow drag and the spinning-wheel paddle thrust. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Buoyancy")
	TObjectPtr<UVehicleBuoyancyComponent> Buoyancy = nullptr;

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
	 *  shift delay at a standstill with released throttle; a raw throttle press toward the
	 *  engaged gear releases it on the very first tick (a launch on a slope never fights it,
	 *  even after a slight backward roll). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Brakes",
			  meta = (ClampMin = "0", UIMin = "500", UIMax = "20000"))
	float AutoBrakeHoldTorqueNm = 3000.f;

	// ------------------------------------------------------------------
	// Driver (on-foot character, F key enter / exit)
	// ------------------------------------------------------------------

	/** Character class spawned on the first exit and reused afterwards. The default is set in
	 *  the constructor (ARoverCharacter::StaticClass); Blueprint children may override it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Driver")
	TSubclassOf<ARoverCharacter> DriverCharacterClass = nullptr;

	/** Horizontal exit offset from the chassis center to the side exit points, cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Driver",
			  meta = (ClampMin = "50", UIMin = "100", UIMax = "600", Units = "cm"))
	float ExitSideOffsetCm = 230.f;

	/** Vertical lift of the exit points above the chassis origin, cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Driver",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "300", Units = "cm"))
	float ExitLiftCm = 90.f;

	/** True: the F-key exit is refused ONLY while the rover is actually FLOATING (Buoyancy
	 *  reports water AND not a single wheel touches the ground). A shallow ford at the bank
	 *  (wheels on the bottom) stays fully exitable, so the driver can step out and walk
	 *  ashore; a floating rover is a no-exit zone (the driver cannot swim). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Driver")
	bool bBlockExitWhileInWater = true;

	/** Seat the driver: hide + park the character, hand control back to the vehicle, release the
	 *  neutral latch and the forced parking brake. */
	UFUNCTION(BlueprintCallable, Category = "Vehicle|Driver")
	void EnterVehicle(ARoverCharacter* Driver);

	/** Step out: resolve a swept-safe exit point (left side first, right side as fallback),
	 *  spawn / reuse the driver character, put the gearbox in neutral + parking brake and hand
	 *  control to the character. The possession itself is STAGED (see ResolvePendingPawnSwap):
	 *  it must never run inside the Enhanced Input dispatch. Refused ONLY while the rover is
	 *  floating in water with no wheel on the ground (IsExitBlockedByWater). */
	UFUNCTION(BlueprintCallable, Category = "Vehicle|Driver")
	void ExitVehicle();

	/** True while a player controller is seated (possession-based: also true for the initial
	 *  auto-possess before the very first exit). */
	UFUNCTION(BlueprintPure, Category = "Vehicle|Driver")
	bool HasDriver() const
	{
		return Controller != nullptr;
	}

	/** The character currently parked inside the rover (hidden while seated), null until the
	 *  first exit spawned it. */
	UFUNCTION(BlueprintPure, Category = "Vehicle|Driver")
	ARoverCharacter* GetParkedDriverCharacter() const
	{
		return CachedDriverCharacter;
	}

	/** True when the F-key exit is currently refused: the hull is in water AND no wheel touches
	 *  the ground (the rover is actually floating - a shallow ford stays exitable). */
	UFUNCTION(BlueprintPure, Category = "Vehicle|Driver")
	bool IsExitBlockedByWater() const;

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

	/** Bool: pressed - toggle the inter-wheel (axle) differential locks (key J in the runtime fallback). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> AxleDiffLockToggle = nullptr;

	/** Bool: pressed - toggle bShowDebugTelemetry on the whole rover. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> DebugDrawToggle = nullptr;

	/** Bool: pressed - toggle between the 3rd person and the wheel close-up camera. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> CameraToggle = nullptr;

	/** Bool: pressed - exit the vehicle (F key in the runtime fallback; the on-foot character
	 *  uses its own interact action to enter). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Input")
	TObjectPtr<UInputAction> InteractAction = nullptr;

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

	/** True while the inter-wheel (axle) differential locks are engaged (J key toggle). Published
	 *  to the physics thread through the control snapshot, then pushed into every axle. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Input")
	bool bAxleDiffLocked = false;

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

	/** APawn hook: the level-placed pawn is possessed in place (AutoPossessPlayer), so the very
	 *  first possession performs the one-shot PlayerStart relocation (see MoveToPlayerStart). */
	virtual void PossessedBy(AController* NewController) override;

protected:
	virtual void BeginPlay() override;
	virtual void Tick(float DeltaSeconds) override;
	virtual void SetupPlayerInputComponent(UInputComponent* PlayerInputComponent) override;

	// ------------------------------------------------------------------
	// Native async physics tick (physics thread, fixed 60 Hz step)
	// ------------------------------------------------------------------

	/** The ONLY simulation entry point: runs on the physics thread once per fixed async step
	 *  (DeltaTime is always AsyncPhysicsTick's fixed step, 0.016667 s with the project settings).
	 *  Resolves the LIVE solver body once per tick (FSingleParticlePhysicsProxy::
	 *  GetPhysicsThreadAPI -> Chaos::FRigidBodyHandle_Internal: current X/R/V/W/M solver state)
	 *  and hands it to every axle simulation: chassis-pose reads + wheel sweeps + spring/damper/
	 *  tire forces accumulated straight into the solver body (AddForce / AddTorque). No
	 *  FPhysicsCommand::ExecuteRead / ExecuteWrite wrappers (game-thread-only ensures + stale
	 *  game-thread pose), no render-thread work (DrawDebug / AddOnScreenDebugMessage) and no
	 *  game-thread-only UObject getters here. */
	virtual void AsyncPhysicsTickActor(float DeltaTime, float SimTime) override;

private:
	// ------------------------------------------------------------------
	// Game thread -> physics thread control snapshot (locked)
	// ------------------------------------------------------------------

	/** Per-async-tick driver commands computed on the game thread. The game thread fills the
	 *  pending copy under ControlCommandCriticalSection inside Tick(); the physics thread swaps
	 *  it out under the same lock at the top of AsyncPhysicsTickActor. Plain struct of PODs:
	 *  no UObject pointers cross the boundary. Low range / center diff toggles stay single-bool
	 *  writes on the powertrain (atomic-enough toggles, no tearing); the axle diff lock state
	 *  crosses inside the snapshot instead (the axles are pushed from the physics thread only). */
	struct FVehicleControlCommand
	{
		/** Throttle command AFTER the reverse-as-brake routing, -1..1 (negative = reverse intent). */
		float ThrottleCommand = 0.f;

		/** Service brake command after the reverse-as-brake routing, 0..1. */
		float BrakeCommand = 0.f;

		/** Normalized smoothed steering command, -1..1 (each steerable axle scales it by its own limit). */
		float SteerNormalized = 0.f;

		/** Handbrake hold state (parking brake axles). */
		bool bHandbrake = false;

		/** Inter-wheel (axle) differential lock state (J key): pushed into every axle each tick
		 *  via Axle->SetAxleDiffLocked. */
		bool bAxleDiffLocked = false;

		/** Driverless parking lock (no controller seated, game-thread mirror): the async tick
		 *  force-publishes zero throttle, full service brake and the parking-brake torque to
		 *  ALL axles (bypassing the per-axle bHandbrakeAxle flag) so the abandoned rover
		 *  stands dead still. */
		bool bParkedNoDriver = false;
	};

	FCriticalSection ControlCommandCriticalSection;

	/** Game thread writes, physics thread reads (both under ControlCommandCriticalSection). */
	FVehicleControlCommand PendingControlCommand;

	// ------------------------------------------------------------------
	// Physics thread context, cached once on the game thread in BeginPlay
	// ------------------------------------------------------------------

	/** FPhysicsActorHandle (FSingleParticlePhysicsProxy*) of the chassis body, cached in BeginPlay
	 *  so the physics thread resolves the solver-side Chaos::FRigidBodyHandle_Internal via
	 *  GetPhysicsThreadAPI() per async tick without any game-thread-only UObject getter. */
	FPhysicsActorHandle ChassisPhysicsActorHandle = nullptr;

	/** Actual chassis mass (after the mass override), cached in BeginPlay. Feeds the per-wheel
	 *  mass fallback inside the wheels' numerical-stability clamps. */
	float CachedChassisMassKg = 3000.f;

	// ------------------------------------------------------------------
	// Water zones
	// ------------------------------------------------------------------

	/** Every AVehicleWaterBody in the level, refreshed on the game thread (BeginPlay + 1 Hz
	 *  in Tick). The physics thread only reads the raw pointers and each zone's cached POD
	 *  snapshot (SampleWaterAt) - no UObject transforms / getters cross the boundary. */
	UPROPERTY(Transient)
	TArray<TObjectPtr<AVehicleWaterBody>> WorldWaterBodies;

	/** Game-thread refresh timer of WorldWaterBodies (1 Hz). */
	float WaterBodiesRefreshTimer = 0.f;

	/** Collect all AVehicleWaterBody actors of the world (game thread). */
	void RefreshWaterBodies();

	// ------------------------------------------------------------------
	// Driver enter / exit (game thread)
	// ------------------------------------------------------------------

	/** Cached on-foot driver character: spawned on the first exit, hidden + non-blocking while
	 *  seated inside the rover. */
	UPROPERTY(Transient)
	TObjectPtr<ARoverCharacter> CachedDriverCharacter = nullptr;

	/** Driverless parking lock (game-thread mirror of GetController() == nullptr, refreshed in
	 *  Tick). Crosses to the physics thread inside the control snapshot (FVehicleControlCommand::
	 *  bParkedNoDriver - a plain bool, the same atomic-enough contract as the diff-lock
	 *  toggles; GetController() itself is a UObject accessor and must never run on the physics
	 *  thread). An unpossessed rover force-locks zero throttle + full service brake + parking
	 *  brake on ALL axles so an abandoned rover on a river-bank slope never rolls into the
	 *  water. */
	bool bDriverlessParkLock = false;

	// ------------------------------------------------------------------
	// Staged pawn swap (F-key enter / exit)
	// ------------------------------------------------------------------

	/** Pending control handoff flags. AController::Possess pops the InputComponent that is
	 *  CURRENTLY dispatching input and pushes the new pawn's component in the middle of
	 *  UPlayerInput::ProcessInputStack - the classic "second possess kills all input" desync.
	 *  ExitVehicle / EnterVehicle therefore only stage the swap; Tick() performs it. Tick runs
	 *  in TG_PostUpdateWork, strictly AFTER the PlayerController's input pass of this frame,
	 *  so the staged possess always lands outside the input dispatch. */
	bool bPendingExitPossession = false;

	bool bPendingEnterPossession = false;

	/** Player controller that requested the staged swap (exit: moved onto the driver;
	 *  enter: moved back onto this rover). */
	TWeakObjectPtr<APlayerController> PendingPossessor = nullptr;

	/** Driver character staged by ExitVehicle, resolved when the swap runs. */
	TWeakObjectPtr<ARoverCharacter> PendingDriverCharacter = nullptr;

	/** Executes the staged possess + SetViewTarget (game thread, Tick). */
	void ResolvePendingPawnSwap();

	/** Remove this pawn's mapping context from the local player subsystem (mirrors
	 *  ApplyDefaultMappingContext; called when handing control to the on-foot driver). */
	void RemoveDefaultMappingContext();

	/** Best-effort safe exit point, cm: a short capsule sweep along the left exit corridor first
	 *  (ECC_Pawn, the rover itself is ignored), then the right corridor; if both sides are
	 *  blocked the left point is returned anyway (movement depenetration resolves the overlap). */
	FVector FindSafeExitLocation() const;

	// ------------------------------------------------------------------
	// Game thread pipeline helpers
	// ------------------------------------------------------------------

	/** One-shot spawn relocation (game thread): move to the engine-chosen APlayerStart with a
	 *  ResetPhysics teleport (zeroes the chassis body velocities) + SpawnHeightOffsetCm lift. */
	void MoveToPlayerStart(AController* NewController);

	/** True after the first PlayerStart relocation (PossessedBy) - the pawn never moves again. */
	bool bSpawnRelocationDone = false;

	/** Discover Blueprint-added axles, sort them front-to-back by local X. */
	void ResolveAxles();

	/** Compute the steering geometry from the sorted axle positions: the turn-center anchor line,
	 *  the per-steerable-axle effective wheelbases (SteerAnchorDistanceCm) and WheelBaseCm (the
	 *  frontmost steerable axle's distance to the anchor). */
	void ComputeWheelBase();

	/** Smooth the steering input on the game thread; the per-axle Ackermann distribution runs
	 *  on the physics thread from the locked control snapshot. */
	void UpdateSteering(float DeltaTime);

	/** Build the control snapshot (reverse-as-brake routing + steering + handbrake) and publish
	 *  it to the physics thread under ControlCommandCriticalSection. */
	void PublishControlCommands();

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
	bool bLoggedFirstAsyncTick = false;

	// ------------------------------------------------------------------
	// Async-tick diagnostics (accumulated on the physics thread, flushed from Tick at 1 Hz)
	// ------------------------------------------------------------------

	/** Fixed async ticks executed since the last flush. */
	int32 DiagnosticAsyncTickCount = 0;

	/** Min / max async tick delta since the last flush, seconds (both are the fixed step in a
	 *  healthy session; deviation exposes a config problem, not a frame-rate coupling). */
	float DiagnosticMinTickDt = TNumericLimits<float>::Max();

	float DiagnosticMaxTickDt = 0.0f;

	/** Seconds accumulated toward the next 1 Hz diagnostics flush. */
	float DiagnosticFlushTimer = 0.0f;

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
	void OnAxleDiffLockToggleStarted(const FInputActionValue& Value);

	/** Toggle the inter-wheel (axle) differential locks (J key): flips the game-thread state that
	 *  PublishControlCommands publishes to the physics thread inside the control snapshot. */
	void ToggleAxleDiffLock();

	void OnDebugDrawToggleStarted(const FInputActionValue& Value);
	void OnCameraToggleStarted(const FInputActionValue& Value);

	/** F key: exit the vehicle (spawn / reuse the on-foot driver character). */
	void OnInteractStarted(const FInputActionValue& Value);

	void OnLookTriggered(const FInputActionValue& Value);

	void OnGamepadLookTriggered(const FInputActionValue& Value);
};
