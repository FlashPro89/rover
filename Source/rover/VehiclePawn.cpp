// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehiclePawn.h"
#include "RoverCharacter.h"
#include "VehicleAxleComponent.h"
#include "VehicleBuoyancyComponent.h"
#include "VehicleConfigData.h"
#include "VehiclePhysicsThread.h"
#include "VehiclePowertrainComponent.h"
#include "VehicleWaterBody.h"
#include "VehicleWheelComponent.h"

#include "Camera/CameraComponent.h"
#include "Components/CapsuleComponent.h"
#include "Components/StaticMeshComponent.h"
#include "DrawDebugHelpers.h"
#include "Engine/LocalPlayer.h"
#include "Engine/Scene.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerStart.h"
#include "GameFramework/SpringArmComponent.h"
#include "InputAction.h"
#include "InputMappingContext.h"
#include "InputModifiers.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsEngine/PhysicsSettings.h"

namespace
{
// Steering request mapped from the raw input axis; steerable axles clamp to their own limits.
constexpr float MaxSteerRequestDeg = 45.f;

// Camera look scaling before the UVehicleCameraData::Sensitivity multiplier: mouse deltas are
// per-frame pixel counts, the gamepad right stick is a -1..1 rate.
constexpr float MouseLookDegPerPixel = 0.25f;
constexpr float GamepadLookDegPerS = 120.f;

// Debug geometry depth priority: SDPG_Foreground renders with the depth test disabled, so the
// COM markers and telemetry stay visible through the chassis and terrain.
constexpr uint8 DebugDrawDepthPriority = SDPG_Foreground;

// Throttle deadzone for the reverse-as-brake gear-direction gate (matches the powertrain's
// launch slip / auto-hold deadzone): a smaller throttle press counts as a neutral touch.
constexpr float ThrottleGearGateThreshold = 0.05f;

// Lift of the "Cannot exit - in water" DrawDebugString above the chassis origin (same height
// convention as the on-foot enter hint).
constexpr float ExitBlockedHintLiftCm = 220.f;

// The ENTIRE vehicle simulation runs inside AVehiclePawn::AsyncPhysicsTickActor with the FIXED
// async step from Project Settings (Tick Physics Async = true, Async Fixed Time Step Size =
// 0.016667 s): DeltaTime is identical on every tick, so the explicit spring / damper math always
// integrates inside its numerically stable window no matter what the render frame rate does.
// Pause / Alt+Tab can no longer stretch a solver step - the async tick keeps firing at 60 Hz.
} // namespace

AVehiclePawn::AVehiclePawn()
{
	PrimaryActorTick.bCanEverTick = true;
	// TG_PostUpdateWork: this tick draws the debug telemetry AFTER every visual component of the
	// frame (chassis mesh, tire meshes, camera) has been placed by the engine's async-physics
	// interpolation, so each DrawDebugString anchors on the exact transforms being rendered.
	PrimaryActorTick.TickGroup = TG_PostUpdateWork;

	// The vehicle simulation lives on the physics thread: enable the native async physics tick
	// (bAsyncPhysicsTickEnabled is a protected AActor bitfield - the documented pattern is to set
	// it in the constructor). DeltaTime inside AsyncPhysicsTickActor is the fixed
	// "Async Fixed Time Step Size" (1/60 s), fully decoupled from the render frame rate.
	bAsyncPhysicsTickEnabled = true;

	// Chassis root with physics simulation enabled.
	Chassis = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Chassis"));
	SetRootComponent(Chassis);
	Chassis->SetCollisionProfileName(TEXT("Vehicle"));
	Chassis->SetSimulatePhysics(true);

	// Powertrain component (advanced on the PHYSICS thread from AsyncPhysicsTickActor).
	Powertrain = CreateDefaultSubobject<UVehiclePowertrainComponent>(TEXT("Powertrain"));

	// Buoyancy component (advanced on the PHYSICS thread from AsyncPhysicsTickActor, after the
	// axle loop): boat-hull pontoons, flow drag and the spinning-wheel paddle thrust.
	Buoyancy = CreateDefaultSubobject<UVehicleBuoyancyComponent>(TEXT("Buoyancy"));

	// On-foot driver for the F-key enter / exit cycle: spawned once on the first exit, then
	// reused (hidden inside the rover while seated). Blueprint children may override the class.
	DriverCharacterClass = ARoverCharacter::StaticClass();

	// 3rd person chase rig.
	CameraBoom = CreateDefaultSubobject<USpringArmComponent>(TEXT("CameraBoom"));
	CameraBoom->SetupAttachment(Chassis);
	CameraBoom->TargetArmLength = 800.f;
	CameraBoom->SetRelativeRotation(FRotator(-15.f, 0.f, 0.f));
	CameraBoom->bEnableCameraLag = true;
	CameraBoom->CameraLagSpeed = 12.f;

	ChaseCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("ChaseCamera"));
	ChaseCamera->SetupAttachment(CameraBoom);

	// Wheel / suspension close-up rig (re-attached to the focus wheel in BeginPlay).
	WheelCameraBoom = CreateDefaultSubobject<USpringArmComponent>(TEXT("WheelCameraBoom"));
	WheelCameraBoom->SetupAttachment(Chassis);
	WheelCameraBoom->TargetArmLength = 150.f;
	WheelCameraBoom->SetRelativeRotation(FRotator(-10.f, 30.f, 0.f));
	WheelCameraBoom->bEnableCameraLag = true;
	WheelCameraBoom->CameraLagSpeed = 10.f;

	WheelCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("WheelCamera"));
	WheelCamera->SetupAttachment(WheelCameraBoom);
	WheelCamera->SetAutoActivate(false); // the chase camera is the default view

	// Tech demo convenience: possess player 0 when placed in a level.
	AutoPossessPlayer = EAutoReceiveInput::Player0;
}

void AVehiclePawn::BeginPlay()
{
	Super::BeginPlay();

	// Chassis body tuning: collision + physics on, CCD, sleeping disabled, mass override and a
	// lowered center of mass for stability. A sleeping body would ignore the async physics tick
	// forces (and the suspension could never hold it up), so the sleep threshold stays at zero.
	if (Chassis)
	{
		Chassis->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Chassis->SetSimulatePhysics(true);
		if (FBodyInstance* ChassisBody = Chassis->GetBodyInstance())
		{
			ChassisBody->bUseCCD = true;
			ChassisBody->CustomSleepThresholdMultiplier = 0.f; // never fall asleep
			ChassisBody->SetMassOverride(ChassisMassKg, true);
			ChassisBody->COMNudge = CenterOfMassOffset; // COMNudge is a member vector, not a function
			ChassisBody->UpdateMassProperties();
			Chassis->WakeRigidBody();
		}
	}

	// Axles: auto-discover, sort front-to-back by local X, compute the wheelbase.
	ResolveAxles();
	ComputeWheelBase();
	ResolveCameraConfig();
	SetupCameraRig();

	// Suspension safety cap: per-wheel ceiling = that wheel's chassis weight share * MaxSuspensionGForce.
	// A light rover (300 kg) on stiff bump stops would otherwise be launched into orbit. The same
	// mass share also feeds the dt-aware spring / damper stability clamps inside the wheels.
	const int32 WheelCount = FMath::Max(Axles.Num() * 2, 1);
	const float PerWheelMassKg = ChassisMassKg / static_cast<float>(WheelCount);
	const float MaxPerWheelForceN = PerWheelMassKg * 9.81f * MaxSuspensionGForce;
	for (UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle)
		{
			Axle->SetMaxSuspensionForceN(MaxPerWheelForceN);
			Axle->SetSprungMassPerWheelKg(PerWheelMassKg);
		}
	}

	// Wire the driven axles into the powertrain (center differential consumers) and resolve the
	// engine / transmission configs ON THE GAME THREAD: the physics thread reads them later, and
	// the lazy NewObject fallback must never run there.
	if (Powertrain)
	{
		TArray<UVehicleAxleComponent*> DrivenAxles;
		for (UVehicleAxleComponent* Axle : Axles)
		{
			if (Axle && Axle->IsDriven())
			{
				DrivenAxles.Add(Axle);
			}
		}
		Powertrain->Initialize(DrivenAxles);
		Powertrain->PrimeConfigs();
	}

	// Water simulation: prime the buoyancy config on the game thread (the physics thread must
	// never run the lazy NewObject path) and collect the level's water zones (raw pointers +
	// per-zone snapshot caches only).
	if (Buoyancy)
	{
		Buoyancy->PrimeConfigs();
	}
	RefreshWaterBodies();

	SetTelemetryEnabled(bShowDebugTelemetry);

	// Physics-thread context: cache the chassis FPhysicsActorHandle and the REAL body mass once,
	// so AsyncPhysicsTickActor never calls game-thread-only UObject getters mid-simulation, and
	// push the context (handle + mass fallback) into every wheel.
	if (Chassis)
	{
		if (const FBodyInstance* ChassisBody = Chassis->GetBodyInstance())
		{
			ChassisPhysicsActorHandle = ChassisBody->GetPhysicsActorHandle();
			CachedChassisMassKg = ChassisBody->GetBodyMass();
		}
	}
	for (UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle)
		{
			Axle->SetChassisPhysicsContext(ChassisPhysicsActorHandle, CachedChassisMassKg);
		}
	}

	// Diagnostics (ROVER): one-shot health snapshot of the async physics pipeline.
	// Async physics is configured in Project Settings: Tick Physics Async = true,
	// Async Fixed Time Step Size = 0.016667. If "[ROVER] AsyncPhysicsTickActor running" never
	// appears in the log, the async tick is not firing (check the physics settings).
	const UPhysicsSettings* PhysSettings = UPhysicsSettings::Get();
	UE_LOG(LogTemp, Warning,
		   TEXT("[ROVER] BeginPlay: axles=%d massOverride=%.1fkg body=%s asyncTick=%d fixedDt=%.6f "
				"chassisHandle=%s substepping=%d"),
		   Axles.Num(), ChassisMassKg,
		   (Chassis && Chassis->GetBodyInstance() != nullptr) ? TEXT("ok") : TEXT("NULL"),
		   bAsyncPhysicsTickEnabled ? 1 : 0,
		   PhysSettings->AsyncFixedTimeStepSize,
		   ChassisPhysicsActorHandle ? TEXT("ok") : TEXT("NULL"),
		   PhysSettings->bSubstepping ? 1 : 0);

	// Telemetry anchors: no seeding required - the debug draw reads the INTERPOLATED visual
	// transforms (Chassis / TireMesh) directly, they are valid from the very first rendered frame.
}

void AVehiclePawn::PossessedBy(AController* NewController)
{
	Super::PossessedBy(NewController);

	// Level-placed pawn with AutoPossessPlayer = Player0: possession wins over the GameMode's
	// RestartPlayerAtPlayerStart (the controller already holds a pawn, so SpawnDefaultPawnFor is
	// skipped and the PlayerStart actor is ignored). Relocate to it here instead - once, on the
	// first possession only, so later re-possessions never teleport a driving rover.
	if (bSpawnAtPlayerStart && !bSpawnRelocationDone && HasAuthority())
	{
		MoveToPlayerStart(NewController);
	}
}

void AVehiclePawn::MoveToPlayerStart(AController* NewController)
{
	bSpawnRelocationDone = true; // one-shot, even if the search below falls back to the placed pose

	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}

	// The engine's official choice first: AGameModeBase::FindPlayerStart honors PlayerStart tags
	// ("PlayerStart0" for player 0), disabled / occupied starts and keeps Controller->StartSpot in
	// sync with the rest of the engine. Raw iterator fallback for GameMode-less worlds.
	AActor* StartSpot = nullptr;
	if (NewController && World->GetAuthGameMode())
	{
		StartSpot = World->GetAuthGameMode()->FindPlayerStart(NewController);
	}
	if (!StartSpot)
	{
		for (TActorIterator<APlayerStart> StartIt(World); StartIt; ++StartIt)
		{
			StartSpot = *StartIt;
			break;
		}
	}
	if (!StartSpot)
	{
		UE_LOG(LogTemp, Warning,
			   TEXT("[ROVER] bSpawnAtPlayerStart=true but the level has no PlayerStart - keeping the "
					"placed pose at %s"),
			   *GetActorLocation().ToString());
		return;
	}

	// Yaw-only rotation (pitch / roll stay level) + a small lift so the wheel colliders below the
	// chassis origin start clear of the ground; the suspension settles the drop. ResetPhysics also
	// re-initializes the simulating chassis body (zero velocities - no residual spawn motion).
	const FVector TargetLocation = StartSpot->GetActorLocation() + FVector(0.f, 0.f, SpawnHeightOffsetCm);
	const FRotator TargetRotation = FRotator(0.f, StartSpot->GetActorRotation().Yaw, 0.f);
	SetActorLocationAndRotation(TargetLocation, TargetRotation, false, nullptr, ETeleportType::ResetPhysics);
	if (Chassis)
	{
		Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
		Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
	}

	UE_LOG(LogTemp, Display,
		   TEXT("[ROVER] Spawn relocation: PlayerStart '%s' at %s yaw=%.0f (lift=%.0fcm)"),
		   *StartSpot->GetName(), *TargetLocation.ToString(), TargetRotation.Yaw, SpawnHeightOffsetCm);
}

void AVehiclePawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);

	// Staged F-key pawn swap (see ResolvePendingPawnSwap): executed HERE, in the pawn's
	// TG_PostUpdateWork tick - strictly AFTER the PlayerController finished dispatching input
	// this frame. A possess fired inside the Enhanced Input callback itself pops the
	// InputComponent that is mid-dispatch and desyncs the input stack (the on-return total
	// control loss bug); the same-frame deferral keeps the swap latency at zero visible cost.
	ResolvePendingPawnSwap();

	// Driverless parking lock (game thread): refresh the mirror right AFTER the staged swap so
	// the exit frame already locks the rover and the re-enter frame already unlocks it. This
	// plain-bool mirror is the ONLY cross-thread channel for the controller state: the physics
	// thread reads it through the control snapshot (bParkedNoDriver), never via GetController()
	// (a game-thread UObject accessor).
	bDriverlessParkLock = (Controller == nullptr);

	// Game thread pipeline: steering smoothing -> control snapshot -> camera -> debug draws.
	// NO simulation work here: sweeps, suspension/tire forces and the powertrain all run inside
	// AsyncPhysicsTickActor on the physics thread at the fixed async step, fully decoupled from
	// this frame rate (Alt+Tab / throttled frames cannot stretch a physics step anymore).
	UpdateSteering(DeltaSeconds);
	PublishControlCommands();
	UpdateCameraOrbit(DeltaSeconds);

	// Water-zone list refresh (1 Hz, game thread): picks up runtime-spawned AVehicleWaterBody
	// actors. The physics thread only reads the raw pointers + the zones' cached snapshots.
	WaterBodiesRefreshTimer += DeltaSeconds;
	if (Buoyancy && WaterBodiesRefreshTimer >= 1.0f)
	{
		WaterBodiesRefreshTimer = 0.f;
		RefreshWaterBodies();
	}

	// Async-tick diagnostics flush (1 Hz): the ground truth about the fixed step the physics
	// thread actually feeds the suspension.
	DiagnosticFlushTimer += DeltaSeconds;
	if (DiagnosticFlushTimer >= 1.0f)
	{
		DiagnosticFlushTimer = 0.0f;
		if (DiagnosticAsyncTickCount > 0)
		{
			int32 GroundedWheels = 0;
			float MaxLoadN = 0.0f;
			for (const UVehicleAxleComponent* Axle : Axles)
			{
				if (!Axle)
				{
					continue;
				}
				GroundedWheels += Axle->GetGroundedWheelCount();
				if (Axle->LeftWheel)
				{
					MaxLoadN = FMath::Max(MaxLoadN, Axle->LeftWheel->NormalLoadN);
				}
				if (Axle->RightWheel)
				{
					MaxLoadN = FMath::Max(MaxLoadN, Axle->RightWheel->NormalLoadN);
				}
			}
			const float OmegaRadPerS = (Chassis && Chassis->GetBodyInstance())
				? Chassis->GetBodyInstance()->GetUnrealWorldAngularVelocityInRadians().Size()
				: 0.0f;
			const float ChassisZ = Chassis ? Chassis->GetComponentLocation().Z : 0.0f;
			// F3-gated 1 Hz telemetry: keep the default Output Log clean. Display (not Warning)
			// so the periodic line never renders in the yellow warning color.
			if (bShowDebugTelemetry)
			{
				UE_LOG(LogTemp, Display,
					   TEXT("[ROVER] phys: frameDt=%.3f asyncTicks=%d dt=%.4f..%.4f speed=%.1fkm/h omega=%.2frad/s grounded=%d/%d maxLoad=%.0fN Z=%.0fcm"),
					   DeltaSeconds, DiagnosticAsyncTickCount, DiagnosticMinTickDt, DiagnosticMaxTickDt,
					   GetSpeedKmh(), OmegaRadPerS, GroundedWheels, Axles.Num() * 2, MaxLoadN, ChassisZ);
			}
		}
		DiagnosticAsyncTickCount = 0;
		DiagnosticMinTickDt = TNumericLimits<float>::Max();
		DiagnosticMaxTickDt = 0.0f;
	}

	DrawPawnTelemetry();
}

void AVehiclePawn::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
	Super::SetupPlayerInputComponent(PlayerInputComponent);

	UEnhancedInputComponent* Input = Cast<UEnhancedInputComponent>(PlayerInputComponent);
	if (!Input)
	{
		return;
	}

	// Fill in any unassigned input assets with runtime keyboard defaults, then bind.
	CreateRuntimeInputFallback();
	ApplyDefaultMappingContext();
	BindInputActions(Input);
}

// ---------------------------------------------------------------------------
// Blueprint helpers
// ---------------------------------------------------------------------------

float AVehiclePawn::GetSpeedKmh() const
{
	if (!Chassis)
	{
		return 0.f;
	}
	// cm/s -> km/h: * 3600 / 100000 = * 0.036.
	return Chassis->GetPhysicsLinearVelocity().Size() * 0.036f;
}

void AVehiclePawn::SetTelemetryEnabled(bool bEnabled)
{
	bShowDebugTelemetry = bEnabled;
	if (Powertrain)
	{
		Powertrain->SetTelemetryEnabled(bEnabled);
	}
	if (Buoyancy)
	{
		Buoyancy->SetTelemetryEnabled(bEnabled);
	}
	for (UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle)
		{
			Axle->SetTelemetryEnabled(bEnabled);
		}
	}
}

// ---------------------------------------------------------------------------
// Native async physics tick (physics thread, fixed step) + control snapshot
// ---------------------------------------------------------------------------

void AVehiclePawn::AsyncPhysicsTickActor(float DeltaTime, float SimTime)
{
	// Physics thread: no DrawDebug / AddOnScreenDebugMessage or other render-thread work here,
	// only the vehicle simulation. DeltaTime is the fixed async step (0.016667 s with the project
	// settings); SimTime is the accumulated solver time.
	if (!ChassisPhysicsActorHandle)
	{
		return; // no cached chassis body yet (BeginPlay has not run)
	}

	// PHYSICS THREAD body access: resolve the LIVE solver body from the cached proxy. This is
	// the only sanctioned accessor on this thread: GetPhysicsThreadAPI() returns the
	// Chaos::FRigidBodyHandle_Internal whose X()/R()/V()/W()/M() are the CURRENT solver state
	// and whose AddForce/AddTorque accumulate into the substep being integrated. The old
	// FPhysicsCommand::ExecuteRead/ExecuteWrite path routed through the game-thread API:
	// "Ensure condition failed: IsInGameThreadContext()" off the game thread + a stale 1-2 tick
	// old pose read that fed the springs a phase-shifted anchor (pumping).
	Chaos::FRigidBodyHandle_Internal* ChassisPTBody = ChassisPhysicsActorHandle->GetPhysicsThreadAPI();
	if (!ChassisPTBody)
	{
		return; // solver-side handle already gone (body unregistered)
	}

	// One-shot pipeline health log: proves the physics-thread body reads are live (CoM position
	// and velocity come straight from the solver state of this very tick).
	if (!bLoggedFirstAsyncTick)
	{
		bLoggedFirstAsyncTick = true;
		const FVector PTCoMWorld = RoverPhysicsThread::GetCoMWorldPosition(ChassisPTBody);
		const FVector PTVelocity = RoverPhysicsThread::ToVector(ChassisPTBody->V());
		UE_LOG(LogTemp, Warning,
			   TEXT("[ROVER] AsyncPhysicsTickActor running: first fixed dt=%.6f PT CoM=%s PT V=%s"), DeltaTime,
			   *PTCoMWorld.ToString(), *PTVelocity.ToString());
	}

	// Diagnostics: accumulate the fixed async deltas on the physics thread; Tick() flushes the
	// totals once per second. A healthy session shows asyncTicks ~= 60 and dt == 0.0167 constant.
	++DiagnosticAsyncTickCount;
	DiagnosticMinTickDt = FMath::Min(DiagnosticMinTickDt, DeltaTime);
	DiagnosticMaxTickDt = FMath::Max(DiagnosticMaxTickDt, DeltaTime);

	// Swap out the latest control snapshot (six PODs under one light critical section per tick).
	FVehicleControlCommand Command;
	{
		FScopeLock ControlLock(&ControlCommandCriticalSection);
		Command = PendingControlCommand;
	}

	// Driverless parking lock (physics-thread enforcement): the snapshot's bParkedNoDriver flag
	// is the game-thread mirror of GetController() == nullptr. Force-lock the parked state EVERY
	// fixed async tick - no stale input, no scripted call and no physics glitch can ever push
	// drive torque into an abandoned rover: it stands dead still on full service + parking
	// brake instead of rolling off the bank slope into the water.
	if (Command.bParkedNoDriver)
	{
		Command.ThrottleCommand = 0.f;
		Command.BrakeCommand = 1.f;
		Command.bHandbrake = true;
	}

	// 1) Synchronized multi-axle steering on the physics thread: every steerable axle scales the
	//    SAME normalized command by its OWN MaxSteerAngleDeg (all steerable axles ramp to full
	//    lock simultaneously) with its own effective wheelbase for the Ackermann split. The
	//    smoothing itself ran on the game thread in UpdateSteering. A NEGATIVE axle limit
	//    mirrors the command (counter-phase rear steering).
	for (int32 Index = 0; Index < Axles.Num(); ++Index)
	{
		UVehicleAxleComponent* Axle = Axles[Index];
		if (!Axle || !Axle->IsSteerable())
		{
			continue;
		}

		const float EffectiveWheelBaseCm =
			(SteerAnchorDistanceCm.IsValidIndex(Index) && SteerAnchorDistanceCm[Index] > KINDA_SMALL_NUMBER)
				? SteerAnchorDistanceCm[Index]
				: WheelBaseCm;
		Axle->SetSteerAngleNormalized(Command.SteerNormalized, EffectiveWheelBaseCm);
	}

	// 2) Powertrain advance on the physics thread: throttle smoothing -> gearing -> engine RPM ->
	//    torque split. Reads the wheel spin states this same thread just wrote (consistent), no
	//    game-thread-only UObject access (configs were primed on the game thread in BeginPlay).
	if (Powertrain)
	{
		Powertrain->SetThrottle(Command.ThrottleCommand);
		Powertrain->UpdatePowertrain(DeltaTime);
	}

	// 3) Brake channels, kept SEPARATE on purpose: the service brake goes through the wheel's ABS
	//    cap (wheels keep rolling with the ground while braking), while the auto hold (engaged by
	//    the powertrain during the R <-> D shift delay) and the parking brake bypass the cap -
	//    they lock the wheels by design.
	const float AutoHoldTorque = (Powertrain && Powertrain->IsAutoBrakeHoldActive()) ? AutoBrakeHoldTorqueNm : 0.f;
	const float ServiceTorque = Command.BrakeCommand * ServiceBrakeTorqueNm;
	const float ParkingTorque = Command.bHandbrake ? HandbrakeTorqueNm : 0.f;

	// 4) Simulate every axle with the fixed delta: per-wheel sweep (FPhysicsInterface::
	//    GeomSweepSingle from the solver pose), spring / damper / bump-stop force at the strut
	//    hardpoint, tire friction forces at the contact patch - all accumulated straight into
	//    ChassisPTBody (AddForce / AddTorque) - plus the AxleDependency coupling and the
	//    inter-wheel diff lock.
	for (UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle)
		{
			// Signed throttle snapshot for the wheels' standstill spin killer gate (released
			// throttle only): an airborne wheel under throttle must keep spinning up to the
			// free-spin rev limiter instead of decaying to rest mid-air.
			Axle->SetThrottleCommand(Command.ThrottleCommand);
			// Inter-wheel differential lock state from the control snapshot (J key): locked axles
			// split torque 50/50 and hard-equalize their left/right wheel spins (diagonal
			// hangout keeps driving off the loaded wheels).
			Axle->SetAxleDiffLocked(Command.bAxleDiffLocked);
			Axle->SetBrakeTorque(ServiceTorque);
			// Driverless parking locks the parking-brake channel on EVERY axle (an abandoned
			// rover on a bank slope must stand dead still on all 8 wheels); a seated driver
			// keeps the classic rear-only handbrake axles (drifting).
			const bool bParkThisAxle = (Command.bParkedNoDriver || Axle->UsesHandbrake());
			Axle->SetHandbrakeTorque(AutoHoldTorque + (bParkThisAxle ? ParkingTorque : 0.f));
			Axle->SimulateAxle(DeltaTime, ChassisPTBody);
		}
	}

	// 5) Rigid center-differential coupling (K key), AFTER the wheel dynamics of this fixed
	//    step: the powertrain weight-averages all driven axle spins into one CommonAxleOmega
	//    and hard-syncs every driven axle to it (dog clutches chaining the axle pairs 1-2 / 3-4
	//    through the transfer case). With the inter-wheel locks (J) engaged as well, all 8
	//    wheels end this step at exactly the same CommonWheelOmega.
	if (Powertrain)
	{
		Powertrain->ApplyCenterDiffLockCoupling();
	}

	// 6) Water zones (AFTER the axle loop and the center-diff sync: the paddle model reads the
	//    wheel centers / steer frames cached by THIS tick's sweeps and the FINAL wheel spins).
	//    Hull pontoon buoyancy (Archimedes along the zone surface normal), hydrodynamic drag
	//    against the zone flow (the river current carries the rover sideways / downstream) and
	//    the spinning-wheel paddle thrust - all accumulated straight into ChassisPTBody.
	if (Buoyancy)
	{
		Buoyancy->SimulateBuoyancy(DeltaTime, ChassisPTBody, WorldWaterBodies, Axles);
	}
}

void AVehiclePawn::PublishControlCommands()
{
	// Arcade brake/reverse routing (game thread): a throttle request against the direction of
	// travel acts as a service brake until the rover is slow enough, then becomes a reverse gear
	// request (the gearbox shifts R <-> D around a standstill through DirectionShiftDelay on the
	// physics thread). Without this, S only produces a weak engine brake while driving forward.
	float ThrottleCommand = ThrottleInput;
	float BrakeCommand = BrakeInput;
	if (bReverseAsBrake && Chassis && FMath::Abs(ThrottleCommand) > KINDA_SMALL_NUMBER)
	{
		const float ForwardSpeedCmS =
			FVector::DotProduct(Chassis->GetPhysicsLinearVelocity(), Chassis->GetForwardVector());
		const float StopSpeedCmS = ReverseEngageSpeedKmh / 0.036f; // km/h -> cm/s

		// Gear-direction gate: a throttle press matching the ENGAGED gear (gas in D forward /
		// gas in R backward) is a DRIVE request even against a small residual roll - a rover
		// that just rolled back ~1 km/h on a slope must launch on gas, not brake. Only a press
		// AGAINST the engaged gear routes through the service brake until the rover is slow
		// enough for the R <-> D direction shift. EngagedGear is a single-int cross-thread
		// snapshot from the powertrain (the same "atomic-enough" contract as the bLowRange /
		// bCenterDiffLocked toggles).
		const int32 EngagedGear = Powertrain ? Powertrain->CurrentGear : 1;
		const bool bGearIsReverse = (EngagedGear == 0);
		const bool bThrottleTowardGear = bGearIsReverse ? (ThrottleCommand < -ThrottleGearGateThreshold)
														: (ThrottleCommand > ThrottleGearGateThreshold);

		const bool bRequestingReverse =
			!bThrottleTowardGear && ThrottleCommand < 0.f && ForwardSpeedCmS > StopSpeedCmS;
		const bool bRequestingForward =
			!bThrottleTowardGear && ThrottleCommand > 0.f && ForwardSpeedCmS < -StopSpeedCmS;
		if (bRequestingReverse || bRequestingForward)
		{
			BrakeCommand = FMath::Max(BrakeCommand, FMath::Abs(ThrottleCommand));
			ThrottleCommand = 0.f; // no drive torque while braking against the motion
		}
	}

	// Driverless parking lock (game-thread side of the input handling): with no controller
	// seated, throttle saturates to zero and the service brake saturates to full BEFORE
	// publishing - the exact forces the physics thread re-enforces from the bParkedNoDriver
	// snapshot flag on every async tick.
	if (bDriverlessParkLock)
	{
		ThrottleCommand = 0.f;
		BrakeCommand = 1.f;
	}

	// Publish the per-tick commands to the physics thread (single writer, PODs only).
	FScopeLock ControlLock(&ControlCommandCriticalSection);
	PendingControlCommand.ThrottleCommand = ThrottleCommand;
	PendingControlCommand.BrakeCommand = BrakeCommand;
	PendingControlCommand.SteerNormalized = SteeringInput;
	PendingControlCommand.bHandbrake = bDriverlessParkLock || bHandbrakeActive;
	PendingControlCommand.bAxleDiffLocked = bAxleDiffLocked;
	PendingControlCommand.bParkedNoDriver = bDriverlessParkLock;
}

// ---------------------------------------------------------------------------
// Driver enter / exit (game thread)
// ---------------------------------------------------------------------------

FVector AVehiclePawn::FindSafeExitLocation() const
{
	// Horizontal side axis: GetActorRightVector flattened - on a tilted rover the raw right
	// vector would push the exit point into the slope.
	FVector SideAxis = GetActorRightVector();
	SideAxis.Z = 0.f;
	SideAxis = SideAxis.IsNearlyZero() ? FVector(0.f, 1.f, 0.f) : SideAxis.GetSafeNormal();

	const FVector Center = GetActorLocation() + FVector(0.f, 0.f, ExitLiftCm);
	const FVector CandidateLeft = Center - SideAxis * ExitSideOffsetCm;
	const FVector CandidateRight = Center + SideAxis * ExitSideOffsetCm;

	const UWorld* World = GetWorld();
	if (!World)
	{
		return CandidateLeft;
	}

	// Driver capsule silhouette for the corridor sweep (ACharacter defaults as the fallback;
	// the configured class CDO provides the real capsule size).
	float CapsuleRadius = 34.f;
	float CapsuleHalfHeight = 88.f;
	const ARoverCharacter* DriverCDO = DriverCharacterClass ? DriverCharacterClass.GetDefaultObject() : nullptr;
	if (DriverCDO)
	{
		if (const UCapsuleComponent* DriverCapsule = DriverCDO->GetCapsuleComponent())
		{
			CapsuleRadius = DriverCapsule->GetUnscaledCapsuleRadius();
			CapsuleHalfHeight = DriverCapsule->GetUnscaledCapsuleHalfHeight();
		}
	}

	// Short sweep along each exit corridor (ECC_Pawn: world geometry blocks, the rover itself
	// is ignored - only foreign obstacles like rocks count as "occupied").
	const FCollisionShape CapsuleShape = FCollisionShape::MakeCapsule(CapsuleRadius, CapsuleHalfHeight);
	FCollisionQueryParams QueryParams(TEXT("RoverExitSweep"), false);
	QueryParams.AddIgnoredActor(this);

	FHitResult Hit;
	if (!World->SweepSingleByChannel(Hit, Center, CandidateLeft, FQuat::Identity, ECC_Pawn, CapsuleShape, QueryParams))
	{
		return CandidateLeft;
	}
	if (!World->SweepSingleByChannel(Hit, Center, CandidateRight, FQuat::Identity, ECC_Pawn, CapsuleShape, QueryParams))
	{
		return CandidateRight;
	}

	// Both corridors blocked: exit on the left anyway - the character movement component
	// depenetrates the overlap within the first frames (better than a refused exit).
	UE_LOG(LogTemp, Warning, TEXT("[ROVER] exit: both side corridors blocked, using the left point anyway"));
	return CandidateLeft;
}

bool AVehiclePawn::IsExitBlockedByWater() const
{
	// Buoyancy->bIsInWater is a physics-thread POD mirror - the sanctioned cross-thread read
	// pattern of this codebase (single POD, "atomic-enough", the same contract as the wheel
	// state properties read from Tick).
	if (!bBlockExitWhileInWater || !Buoyancy || !Buoyancy->bIsInWater)
	{
		return false;
	}

	// Softlock guard: block the exit ONLY for a rover that is actually FLOATING - water around
	// the hull AND not a single wheel touching the bottom. A shallow ford at the bank (wheels
	// on the ground) stays fully exitable, so the driver can step out and walk ashore.
	for (const UVehicleAxleComponent* Axle : Axles)
	{
		if (!Axle)
		{
			continue;
		}
		if ((Axle->LeftWheel && Axle->LeftWheel->IsGrounded()) ||
			(Axle->RightWheel && Axle->RightWheel->IsGrounded()))
		{
			return false;
		}
	}
	return true;
}

void AVehiclePawn::ExitVehicle()
{
	APlayerController* PC = Cast<APlayerController>(Controller);
	if (!PC)
	{
		return; // nobody seated: nothing to exit
	}

	// A pawn swap is already staged this frame: ignore repeated F presses until Tick executes it.
	if (bPendingExitPossession || bPendingEnterPossession)
	{
		return;
	}

	// No abandoning a floating rover: the on-foot driver cannot swim, so the exit is refused
	// with an on-screen reason (same DrawDebugString convention as the enter hint).
	if (IsExitBlockedByWater())
	{
		if (UWorld* World = GetWorld())
		{
			DrawDebugString(World, GetActorLocation() + FVector(0.f, 0.f, ExitBlockedHintLiftCm),
							TEXT("Cannot exit - in water"), nullptr, FColor::Red, 1.f, true);
		}
		UE_LOG(LogTemp, Warning,
			   TEXT("[ROVER] driver: exit blocked - rover floating in water with no wheel grounded"));
		return;
	}

	const FVector ExitLocation = FindSafeExitLocation();

	// Spawn once, reuse afterwards (the cached character stays hidden + non-blocking while
	// seated inside the rover).
	ARoverCharacter* Driver = CachedDriverCharacter.Get();
	if (!Driver)
	{
		if (UWorld* World = GetWorld())
		{
			UClass* ClassToSpawn = DriverCharacterClass ? DriverCharacterClass.Get() : ARoverCharacter::StaticClass();
			FActorSpawnParameters SpawnParams;
			SpawnParams.Owner = this;
			SpawnParams.SpawnCollisionHandlingOverride =
				ESpawnActorCollisionHandlingMethod::AdjustIfPossibleButAlwaysSpawn;
			Driver = World->SpawnActor<ARoverCharacter>(ClassToSpawn, ExitLocation, GetActorRotation(), SpawnParams);
		}
	}
	if (!Driver)
	{
		UE_LOG(LogTemp, Warning, TEXT("[ROVER] exit: driver character spawn failed, staying seated"));
		return;
	}
	CachedDriverCharacter = Driver;

	// Reactivate the parked body and teleport it to the safe exit point (ResetPhysics zeroes
	// the residual movement velocities; yaw follows the rover so the driver faces forward).
	Driver->SetActorHiddenInGame(false);
	Driver->SetActorEnableCollision(true);
	Driver->SetActorTickEnabled(true);
	const FRotator ExitRotation(0.f, GetActorRotation().Yaw, 0.f);
	Driver->SetActorLocationAndRotation(ExitLocation, ExitRotation, false, nullptr, ETeleportType::ResetPhysics);

	// Park the rover so it cannot drive away without a driver: zeroed inputs, parking brake
	// (the handbrake channel of the control snapshot) and the gearbox neutral latch. The
	// unpossessed pawn keeps ticking and keeps publishing this frozen snapshot to the physics
	// thread - no input component exists to change it until a driver takes the seat again.
	ThrottleInput = 0.f;
	BrakeInput = 0.f;
	RawSteeringInput = 0.f;
	bHandbrakeActive = true;
	if (Powertrain)
	{
		Powertrain->SetNeutral(true);
	}

	// Hand control to the character: STAGE the swap (Tick performs it), never possess inside
	// the input dispatch. Also drop this pawn's own Enhanced Input mapping context so exactly
	// one context (the character's) is active while on foot - the fallback maps F in BOTH
	// contexts, and leaving them both registered double-fires the key across the swap.
	RemoveDefaultMappingContext();

	// Reset stale on-foot state from the previous cycle before the driver takes over.
	Driver->ClearCachedMoveInput();
	Driver->RemoveDefaultMappingContext();

	PendingDriverCharacter = Driver;
	PendingPossessor = PC;
	bPendingExitPossession = true;

	UE_LOG(LogTemp, Display,
		   TEXT("[ROVER] driver: exit staged at %s (neutral + parking brake; possess lands next "
				"tick)"),
		   *Driver->GetActorLocation().ToString());
}

void AVehiclePawn::EnterVehicle(ARoverCharacter* Driver)
{
	// Only the on-foot player can take the seat: the driver must be currently possessed by a
	// player controller.
	APlayerController* PC = Driver ? Cast<APlayerController>(Driver->GetController()) : nullptr;
	if (!Driver || !PC)
	{
		return;
	}

	// A pawn swap is already staged this frame: ignore repeated F presses until Tick executes it.
	if (bPendingExitPossession || bPendingEnterPossession)
	{
		return;
	}

	// Park the body inside the rover: invisible, non-blocking, not ticking (so the enter hint
	// stops drawing). The pose is kept - the next exit teleports anyway.
	Driver->SetActorHiddenInGame(true);
	Driver->SetActorEnableCollision(false);
	Driver->SetActorTickEnabled(false);
	CachedDriverCharacter = Driver;

	// Drop the on-foot input state: cached WASD axes and the character mapping context must not
	// leak into the driving session (its F mapping would double-fire next to the rover's own).
	Driver->ClearCachedMoveInput();
	Driver->RemoveDefaultMappingContext();

	// The parking-state release (neutral off, handbrake off) is deferred together with the
	// possess in ResolvePendingPawnSwap, so the rover keeps the frozen parked snapshot until
	// the driver actually takes the seat (no one-frame slope creep in between).
	PendingPossessor = PC;
	bPendingEnterPossession = true;

	UE_LOG(LogTemp, Display, TEXT("[ROVER] driver: seat staged, control hands over next tick"));
}

void AVehiclePawn::ResolvePendingPawnSwap()
{
	if (!bPendingExitPossession && !bPendingEnterPossession)
	{
		return;
	}

	APlayerController* PC = PendingPossessor.Get();
	if (!PC)
	{
		// The requesting controller is gone: drop the staged swap entirely.
		bPendingExitPossession = false;
		bPendingEnterPossession = false;
		PendingDriverCharacter = nullptr;
		PendingPossessor = nullptr;
		return;
	}

	if (bPendingExitPossession)
	{
		bPendingExitPossession = false;
		PendingPossessor = nullptr;
		if (ARoverCharacter* Driver = PendingDriverCharacter.Get())
		{
			PendingDriverCharacter = nullptr;
			// Possess already retargets the view; SetViewTarget stays explicit for clarity.
			PC->Possess(Driver);
			PC->SetViewTarget(Driver);

			UE_LOG(LogTemp, Display, TEXT("[ROVER] driver: exited, control handed to the character"));
		}
		else
		{
			UE_LOG(LogTemp, Warning,
				   TEXT("[ROVER] driver: staged exit dropped - driver character no longer valid"));
		}
		return;
	}

	// bPendingEnterPossession: release the ExitVehicle parking state exactly when the driver
	// takes the seat - gearbox back in gear, handbrake channel released, fresh zeroed inputs.
	bPendingEnterPossession = false;
	PendingPossessor = nullptr;

	if (Powertrain)
	{
		Powertrain->SetNeutral(false);
	}
	bHandbrakeActive = false;
	ThrottleInput = 0.f;
	BrakeInput = 0.f;
	RawSteeringInput = 0.f;

	// A fresh chase view: the orbit camera starts behind the rover.
	CameraOrbitYaw = 0.f;
	CameraOrbitPitch = 0.f;
	TimeSinceLastLookInput = 0.f;

	// Control back to the vehicle.
	PC->Possess(this);
	PC->SetViewTarget(this);

	UE_LOG(LogTemp, Display, TEXT("[ROVER] driver: seated, control handed to the rover"));
}

// ---------------------------------------------------------------------------
// Water zones (game thread)
// ---------------------------------------------------------------------------

void AVehiclePawn::RefreshWaterBodies()
{
	WorldWaterBodies.Reset();
	UWorld* World = GetWorld();
	if (!World || !Buoyancy)
	{
		return;
	}
	// Collect every water zone of the level; the physics thread dereferences the raw pointers
	// and each zone's snapshot-cached data only (SampleWaterAt), never UObject transforms.
	for (TActorIterator<AVehicleWaterBody> WaterIt(World); WaterIt; ++WaterIt)
	{
		WorldWaterBodies.Add(*WaterIt);
	}
}

// ---------------------------------------------------------------------------
// Axle discovery (game thread, BeginPlay)
// ---------------------------------------------------------------------------

void AVehiclePawn::ResolveAxles()
{
	Axles.Reset();

	// Discover every UVehicleAxleComponent added in the Blueprint.
	TArray<UVehicleAxleComponent*> DiscoveredAxles;
	GetComponents<UVehicleAxleComponent>(DiscoveredAxles);

	const FTransform RootTM = Chassis ? Chassis->GetComponentTransform() : GetActorTransform();

	// Sort front-to-back by the axle position along the chassis local X (largest X first).
	// TArray dereference wrapper: pointer-array sort predicates receive const T& elements.
	DiscoveredAxles.Sort(
		[&RootTM](const UVehicleAxleComponent& A, const UVehicleAxleComponent& B)
		{
			const float Ax = RootTM.InverseTransformPosition(A.GetComponentLocation()).X;
			const float Bx = RootTM.InverseTransformPosition(B.GetComponentLocation()).X;
			return Ax > Bx;
		});

	for (UVehicleAxleComponent* Axle : DiscoveredAxles)
	{
		Axles.Add(Axle);
	}
}

void AVehiclePawn::ComputeWheelBase()
{
	SteerAnchorDistanceCm.SetNumZeroed(Axles.Num());

	// Axles are sorted front-to-back: one walk collects the frontmost / rearmost STEERABLE
	// indices plus the rearmost axle index of the whole rover.
	int32 FrontSteerIndex = INDEX_NONE;
	int32 RearSteerIndex = INDEX_NONE;
	int32 RearAxleIndex = INDEX_NONE;
	for (int32 Index = 0; Index < Axles.Num(); ++Index)
	{
		const UVehicleAxleComponent* Axle = Axles[Index];
		if (!Axle)
		{
			continue;
		}
		RearAxleIndex = Index;
		if (Axle->IsSteerable())
		{
			if (FrontSteerIndex == INDEX_NONE)
			{
				FrontSteerIndex = Index;
			}
			RearSteerIndex = Index;
		}
	}

	// Nothing steers: keep the configured fallback wheelbase, no per-axle distances.
	if (FrontSteerIndex == INDEX_NONE)
	{
		WheelBaseCm = FMath::Max(WheelBaseCm, 1.f);
		return;
	}

	const float FrontSteerXCm = Axles[FrontSteerIndex]->GetRelativeLocation().X;
	const float RearSteerXCm = Axles[RearSteerIndex]->GetRelativeLocation().X;
	const float SteerSpanCm = FMath::Abs(FrontSteerXCm - RearSteerXCm);

	// Turn-center anchor line (chassis-local X): the vertical line every steered wheel axis must
	// cross. It sits on the rearmost axle while that axle does NOT steer (classic layout: steered
	// axles ahead of fixed axles). When every axle steers there is no fixed reference, so the
	// anchor moves half a steerable span behind the rearmost steered axle - all steered axles
	// then stay on the same-sign, proportional side of one common turn center (no counter-steer
	// surprises, no per-axle clamp stagger).
	// COUNTER-PHASE steering (the frontmost / rearmost steered axles carry OPPOSITE-sign
	// MaxSteerAngleDeg, the rear group mirrors the command): the turn center must sit BETWEEN
	// the two steering groups, so the anchor lands on the midpoint of the steered span. Each
	// axle then feeds its own |distance| into the per-axle Ackermann split, and SetSteerAngle's
	// inner/outer selection flips with the negative angle, giving the rear group the correctly
	// mirrored Ackermann geometry.
	const bool bRearAxleSteerable = (RearAxleIndex == RearSteerIndex);
	const bool bCounterPhaseSteering =
		(FrontSteerIndex != RearSteerIndex) &&
		((Axles[FrontSteerIndex]->MaxSteerAngleDeg < 0.f) != (Axles[RearSteerIndex]->MaxSteerAngleDeg < 0.f));

	float AnchorXCm = 0.f;
	if (bCounterPhaseSteering)
	{
		AnchorXCm = (FrontSteerXCm + RearSteerXCm) * 0.5f;
	}
	else if (bRearAxleSteerable)
	{
		AnchorXCm = RearSteerXCm - SteerSpanCm * 0.5f;
	}
	else
	{
		AnchorXCm = Axles[RearAxleIndex]->GetRelativeLocation().X;
	}

	// Effective Ackermann wheelbase per steerable axle: its own distance to the anchor. The
	// frontmost steered axle has the largest distance and becomes the reference, so WheelBaseCm
	// keeps the classic bicycle-model meaning (front steered axle -> turn-center anchor). This is
	// the fix for multi-steerable-axle desync: the old code fed every steered axle the SHORT
	// steerable-to-steerable span as its wheelbase, which exploded the per-axle inner/outer
	// Ackermann split (the left / right wheels of the same axle turned wildly different angles).
	float ReferenceDistanceCm = 0.f;
	for (int32 Index = 0; Index < Axles.Num(); ++Index)
	{
		const UVehicleAxleComponent* Axle = Axles[Index];
		if (!Axle || !Axle->IsSteerable())
		{
			continue;
		}
		const float DistanceCm =
			FMath::Max(FMath::Abs(Axle->GetRelativeLocation().X - AnchorXCm), 1.f);
		SteerAnchorDistanceCm[Index] = DistanceCm;
		ReferenceDistanceCm = FMath::Max(ReferenceDistanceCm, DistanceCm);
	}
	WheelBaseCm = FMath::Max(ReferenceDistanceCm, 1.f);
}

// ---------------------------------------------------------------------------
// Game thread pipeline helpers
// ---------------------------------------------------------------------------

void AVehiclePawn::UpdateSteering(float DeltaSeconds)
{
	// Smooth the steering angle toward the raw input (axles clamp to their own limits). The
	// normalized result is published to the physics thread in PublishControlCommands; the
	// per-axle Ackermann distribution itself runs inside AsyncPhysicsTickActor, so steering,
	// sweeps and forces always stay in sync within ONE fixed physics step.
	const float TargetDeg = RawSteeringInput * MaxSteerRequestDeg;
	const bool bTurningTowardTarget = FMath::Abs(TargetDeg) > FMath::Abs(CurrentSteerAngleDeg);
	const float RateDegPerS = bTurningTowardTarget ? SteerSpeedDegPerS : SteerReturnSpeedDegPerS;
	CurrentSteerAngleDeg = FMath::FInterpConstantTo(CurrentSteerAngleDeg, TargetDeg, DeltaSeconds, RateDegPerS);
	SteeringInput = FMath::Clamp(CurrentSteerAngleDeg / MaxSteerRequestDeg, -1.f, 1.f);
}

// ---------------------------------------------------------------------------
// Camera rig
// ---------------------------------------------------------------------------

void AVehiclePawn::SetupCameraRig()
{
	// Chase view is the default.
	if (ChaseCamera)
	{
		ChaseCamera->SetActive(true);
	}
	if (WheelCamera)
	{
		WheelCamera->SetActive(false);
	}

	// Orbit boom: world-space rotation driven by CameraOrbitYaw / CameraOrbitPitch in
	// UpdateCameraOrbit - the orbit yaw turns around the WORLD vertical axis and roll is forced
	// to 0 (level horizon). bInheritPitch/Yaw/Roll are NOT used: they only take effect when
	// bUsePawnControlRotation is true, which stays false. The arm length comes from the camera
	// data asset.
	if (CameraBoom)
	{
		const UVehicleCameraData* Config = ResolveCameraConfig();
		CameraBoom->bUsePawnControlRotation = false;
		if (Config)
		{
			CameraBoom->TargetArmLength = Config->TargetArmLengthCm;
		}
		// Cache the Blueprint-overridable base view. Its pitch/yaw fold into the world-space
		// boom rotation; the base roll is intentionally ignored (the horizon always stays level).
		CameraBaseRotation = CameraBoom->GetRelativeRotation();
	}

	// Attach the close-up boom to the focus wheel (left wheel of the configured axle).
	UVehicleAxleComponent* FocusAxle =
		Axles.IsValidIndex(WheelCameraAxleIndex) ? Axles[WheelCameraAxleIndex].Get() : nullptr;
	UVehicleWheelComponent* FocusWheel = FocusAxle ? FocusAxle->LeftWheel.Get() : nullptr;
	if (WheelCameraBoom && FocusWheel)
	{
		WheelCameraBoom->AttachToComponent(FocusWheel, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
		WheelCameraBoom->SetRelativeLocation(FVector(70.f, 90.f, 25.f));
		WheelCameraBoom->SetRelativeRotation(FRotator(-10.f, -35.f, 0.f));
	}
}

void AVehiclePawn::ToggleCameraView()
{
	APlayerController* PC = Cast<APlayerController>(Controller);
	if (!PC)
	{
		return;
	}

	// Both cameras live on this pawn: toggle which component is active and make sure the
	// pawn itself stays the view target (CalcCamera picks the currently active camera).
	const bool bActivateWheelView = WheelCamera && !WheelCamera->IsActive();
	if (WheelCamera)
	{
		WheelCamera->SetActive(bActivateWheelView);
	}
	if (ChaseCamera)
	{
		ChaseCamera->SetActive(!bActivateWheelView);
	}
	PC->SetViewTarget(this);

	// Give the chase orbit a fresh input pause whenever the view is toggled.
	TimeSinceLastLookInput = 0.f;
}

// ---------------------------------------------------------------------------
// Camera orbit (3rd person)
// ---------------------------------------------------------------------------

UVehicleCameraData* AVehiclePawn::ResolveCameraConfig()
{
	if (!CameraConfig)
	{
		// GC-safe fallback: the transient asset lives in the pawn's Outer chain, so it survives
		// exactly as long as the pawn and is collected with it.
		CameraConfig = NewObject<UVehicleCameraData>(this);
	}
	return CameraConfig;
}

void AVehiclePawn::AddCameraOrbitInput(const float YawDeltaDeg, const float PitchDeltaDeg)
{
	// The orbit drives the chase camera only: skip look input while the wheel close-up is active
	// so the chase view does not jump when toggled back.
	if (!ChaseCamera || !ChaseCamera->IsActive())
	{
		return;
	}

	const UVehicleCameraData* Config = ResolveCameraConfig();
	if (!Config || (FMath::IsNearlyZero(YawDeltaDeg) && FMath::IsNearlyZero(PitchDeltaDeg)))
	{
		return;
	}

	// Free yaw (wrapped to +/-180) and config-clamped pitch.
	CameraOrbitYaw = FRotator::NormalizeAxis(CameraOrbitYaw + YawDeltaDeg);
	CameraOrbitPitch = FMath::Clamp(CameraOrbitPitch + PitchDeltaDeg, Config->MinPitchDeg, Config->MaxPitchDeg);
	TimeSinceLastLookInput = 0.f;
}

void AVehiclePawn::UpdateCameraOrbit(const float DeltaSeconds)
{
	const UVehicleCameraData* Config = ResolveCameraConfig();
	const bool bChaseViewActive = ChaseCamera && ChaseCamera->IsActive();

	// Auto-return: after a pause without look input the orbit eases back to the default view.
	TimeSinceLastLookInput += DeltaSeconds;
	if (bChaseViewActive && Config && TimeSinceLastLookInput >= Config->ReturnDelaySec)
	{
		CameraOrbitYaw = FMath::FInterpTo(CameraOrbitYaw, 0.f, DeltaSeconds, Config->ReturnInterpSpeed);
		CameraOrbitPitch = FMath::FInterpTo(CameraOrbitPitch, 0.f, DeltaSeconds, Config->ReturnInterpSpeed);
	}

	if (CameraBoom)
	{
		// World-space boom orientation built as FRotator(Pitch, Yaw, 0): with Roll = 0 the outer
		// yaw rotation turns around the WORLD vertical axis (horizontal orbit circle at constant
		// boom elevation). This replaces the old quaternion composition Base * Orbit, which
		// tilted the orbit axis by the -15 deg base pitch (the camera swung on a cone) and rolled
		// the horizon in the side views. Chassis pitch/yaw fold in for the terrain feel; chassis
		// roll is discarded so the horizon always stays level.
		const FRotator ChassisRot = Chassis ? Chassis->GetComponentRotation() : FRotator::ZeroRotator;
		const FRotator DesiredWorldRot(
			ChassisRot.Pitch + CameraBaseRotation.Pitch + CameraOrbitPitch,
			ChassisRot.Yaw + CameraBaseRotation.Yaw + CameraOrbitYaw,
			0.f);
		CameraBoom->SetWorldRotation(DesiredWorldRot);
	}
}

// ---------------------------------------------------------------------------
// Enhanced Input
// ---------------------------------------------------------------------------

void AVehiclePawn::ApplyDefaultMappingContext()
{
	APlayerController* PC = Cast<APlayerController>(Controller);
	if (!PC)
	{
		return;
	}

	// Game-only input with a hidden cursor: required for smooth mouse look (deltas keep flowing
	// when the cursor reaches the viewport edge).
	FInputModeGameOnly InputMode;
	PC->SetInputMode(InputMode);
	PC->bShowMouseCursor = false;

	if (!DefaultMappingContext)
	{
		return;
	}
	if (const ULocalPlayer* LocalPlayer = PC->GetLocalPlayer())
	{
		if (UEnhancedInputLocalPlayerSubsystem* Subsystem =
				LocalPlayer->GetSubsystem<UEnhancedInputLocalPlayerSubsystem>())
		{
			Subsystem->AddMappingContext(DefaultMappingContext, 0);
		}
	}
}

void AVehiclePawn::RemoveDefaultMappingContext()
{
	APlayerController* PC = Cast<APlayerController>(Controller);
	if (!PC || !DefaultMappingContext)
	{
		return;
	}
	if (const ULocalPlayer* LocalPlayer = PC->GetLocalPlayer())
	{
		if (UEnhancedInputLocalPlayerSubsystem* Subsystem =
				LocalPlayer->GetSubsystem<UEnhancedInputLocalPlayerSubsystem>())
		{
			// Safe to call during input processing: the subsystem defers the change to the end
			// of the current ProcessInputStack pass.
			Subsystem->RemoveMappingContext(DefaultMappingContext);
		}
	}
}

void AVehiclePawn::CreateRuntimeInputFallback()
{
	// All assets assigned in the Blueprint child? Nothing to build.
	if (DefaultMappingContext && ThrottleAction && BrakeAction && SteeringAction && HandbrakeAction && LowRangeToggle &&
		DiffLockToggle && AxleDiffLockToggle && DebugDrawToggle && CameraToggle && LookAction && GamepadLookAction &&
		InteractAction)
	{
		return;
	}

	// Runtime fallback so the tech demo runs without any editor-created input assets.
	if (!DefaultMappingContext)
	{
		DefaultMappingContext = NewObject<UInputMappingContext>(this, TEXT("RuntimeMappingContext"), RF_Transient);
	}
	if (!ThrottleAction)
	{
		ThrottleAction = NewObject<UInputAction>(this, TEXT("RuntimeThrottleAction"), RF_Transient);
		ThrottleAction->ValueType = EInputActionValueType::Axis1D;
	}
	if (!BrakeAction)
	{
		BrakeAction = NewObject<UInputAction>(this, TEXT("RuntimeBrakeAction"), RF_Transient);
		BrakeAction->ValueType = EInputActionValueType::Axis1D;
	}
	if (!SteeringAction)
	{
		SteeringAction = NewObject<UInputAction>(this, TEXT("RuntimeSteeringAction"), RF_Transient);
		SteeringAction->ValueType = EInputActionValueType::Axis1D;
	}
	if (!HandbrakeAction)
	{
		HandbrakeAction = NewObject<UInputAction>(this, TEXT("RuntimeHandbrakeAction"), RF_Transient);
		HandbrakeAction->ValueType = EInputActionValueType::Boolean;
	}
	if (!LowRangeToggle)
	{
		LowRangeToggle = NewObject<UInputAction>(this, TEXT("RuntimeLowRangeAction"), RF_Transient);
		LowRangeToggle->ValueType = EInputActionValueType::Boolean;
	}
	if (!DiffLockToggle)
	{
		DiffLockToggle = NewObject<UInputAction>(this, TEXT("RuntimeDiffLockAction"), RF_Transient);
		DiffLockToggle->ValueType = EInputActionValueType::Boolean;
	}
	if (!AxleDiffLockToggle)
	{
		AxleDiffLockToggle = NewObject<UInputAction>(this, TEXT("RuntimeAxleDiffLockAction"), RF_Transient);
		AxleDiffLockToggle->ValueType = EInputActionValueType::Boolean;
	}
	if (!DebugDrawToggle)
	{
		DebugDrawToggle = NewObject<UInputAction>(this, TEXT("RuntimeDebugDrawAction"), RF_Transient);
		DebugDrawToggle->ValueType = EInputActionValueType::Boolean;
	}
	if (!CameraToggle)
	{
		CameraToggle = NewObject<UInputAction>(this, TEXT("RuntimeCameraAction"), RF_Transient);
		CameraToggle->ValueType = EInputActionValueType::Boolean;
	}
	if (!InteractAction)
	{
		InteractAction = NewObject<UInputAction>(this, TEXT("RuntimeInteractAction"), RF_Transient);
		InteractAction->ValueType = EInputActionValueType::Boolean;
	}
	if (!LookAction)
	{
		LookAction = NewObject<UInputAction>(this, TEXT("RuntimeLookAction"), RF_Transient);
		LookAction->ValueType = EInputActionValueType::Axis2D;
	}
	if (!GamepadLookAction)
	{
		GamepadLookAction = NewObject<UInputAction>(this, TEXT("RuntimeGamepadLookAction"), RF_Transient);
		GamepadLookAction->ValueType = EInputActionValueType::Axis2D;
	}

	// Keyboard layout: W/S throttle (S brakes while moving, reverse near a standstill),
	// Space brake, LeftShift handbrake, A/D steering (A negated), L low range, K center diff
	// lock, J inter-wheel (axle) diff lock, F3 debug telemetry, C camera, F exit vehicle,
	// mouse look.
	// Gamepad layout (racing conventions): RT throttle, LT brake/reverse, left stick steering,
	// right stick camera orbit, R3 camera toggle, A handbrake, D-pad left/right transfer case
	// toggles, View/Back debug telemetry.
	auto MapKey = [this](const UInputAction* Action, const FKey& Key, const bool bNegate, const bool bDeadZone = false)
	{
		FEnhancedActionKeyMapping& Mapping = DefaultMappingContext->MapKey(Action, Key);
		if (bDeadZone)
		{
			// Default 0.2 axial dead zone so stick drift does not steer or look by itself.
			Mapping.Modifiers.Add(NewObject<UInputModifierDeadZone>(this));
		}
		if (bNegate)
		{
			Mapping.Modifiers.Add(NewObject<UInputModifierNegate>(this));
		}
	};

	MapKey(ThrottleAction, EKeys::W, false);
	MapKey(ThrottleAction, EKeys::S, true);
	MapKey(BrakeAction, EKeys::SpaceBar, false);
	MapKey(HandbrakeAction, EKeys::LeftShift, false);
	MapKey(SteeringAction, EKeys::A, true);
	MapKey(SteeringAction, EKeys::D, false);
	MapKey(LowRangeToggle, EKeys::L, false);
	MapKey(DiffLockToggle, EKeys::K, false);
	MapKey(AxleDiffLockToggle, EKeys::J, false);
	MapKey(DebugDrawToggle, EKeys::F3, false);
	MapKey(CameraToggle, EKeys::C, false);
	MapKey(InteractAction, EKeys::F, false);

	// Mouse look: raw per-frame deltas into the orbit camera.
	MapKey(LookAction, EKeys::MouseX, false);
	MapKey(LookAction, EKeys::MouseY, false);

	// Gamepad driving: analog axes get a dead zone.
	MapKey(ThrottleAction, EKeys::Gamepad_RightTriggerAxis, false, true);
	MapKey(ThrottleAction, EKeys::Gamepad_LeftTriggerAxis, true, true);
	MapKey(SteeringAction, EKeys::Gamepad_LeftX, false, true);
	MapKey(GamepadLookAction, EKeys::Gamepad_RightX, false, true);
	MapKey(GamepadLookAction, EKeys::Gamepad_RightY, false, true);
	MapKey(HandbrakeAction, EKeys::Gamepad_FaceButton_Bottom, false);
	MapKey(LowRangeToggle, EKeys::Gamepad_DPad_Left, false);
	MapKey(DiffLockToggle, EKeys::Gamepad_DPad_Right, false);
	MapKey(DebugDrawToggle, EKeys::Gamepad_Special_Left, false);
	MapKey(CameraToggle, EKeys::Gamepad_RightThumbstick, false);
}

void AVehiclePawn::BindInputActions(UEnhancedInputComponent* Input)
{
	if (!Input)
	{
		return;
	}

	// Continuous axes: triggered while pressed, completed on release.
	if (ThrottleAction)
	{
		Input->BindAction(ThrottleAction, ETriggerEvent::Triggered, this, &AVehiclePawn::OnThrottleTriggered);
		Input->BindAction(ThrottleAction, ETriggerEvent::Completed, this, &AVehiclePawn::OnThrottleCompleted);
	}
	if (BrakeAction)
	{
		Input->BindAction(BrakeAction, ETriggerEvent::Triggered, this, &AVehiclePawn::OnBrakeTriggered);
		Input->BindAction(BrakeAction, ETriggerEvent::Completed, this, &AVehiclePawn::OnBrakeCompleted);
	}
	if (SteeringAction)
	{
		Input->BindAction(SteeringAction, ETriggerEvent::Triggered, this, &AVehiclePawn::OnSteeringTriggered);
		Input->BindAction(SteeringAction, ETriggerEvent::Completed, this, &AVehiclePawn::OnSteeringCompleted);
	}
	// Discrete inputs.
	if (HandbrakeAction)
	{
		Input->BindAction(HandbrakeAction, ETriggerEvent::Started, this, &AVehiclePawn::OnHandbrakeStarted);
		Input->BindAction(HandbrakeAction, ETriggerEvent::Completed, this, &AVehiclePawn::OnHandbrakeCompleted);
	}
	if (LowRangeToggle)
	{
		Input->BindAction(LowRangeToggle, ETriggerEvent::Started, this, &AVehiclePawn::OnLowRangeToggleStarted);
	}
	if (DiffLockToggle)
	{
		Input->BindAction(DiffLockToggle, ETriggerEvent::Started, this, &AVehiclePawn::OnDiffLockToggleStarted);
	}
	if (AxleDiffLockToggle)
	{
		Input->BindAction(AxleDiffLockToggle, ETriggerEvent::Started, this, &AVehiclePawn::OnAxleDiffLockToggleStarted);
	}
	if (DebugDrawToggle)
	{
		Input->BindAction(DebugDrawToggle, ETriggerEvent::Started, this, &AVehiclePawn::OnDebugDrawToggleStarted);
	}
	if (CameraToggle)
	{
		Input->BindAction(CameraToggle, ETriggerEvent::Started, this, &AVehiclePawn::OnCameraToggleStarted);
	}
	if (InteractAction)
	{
		Input->BindAction(InteractAction, ETriggerEvent::Started, this, &AVehiclePawn::OnInteractStarted);
	}
	// Camera orbit: mouse deltas and the gamepad right stick feed the same orbit state.
	if (LookAction)
	{
		Input->BindAction(LookAction, ETriggerEvent::Triggered, this, &AVehiclePawn::OnLookTriggered);
	}
	if (GamepadLookAction)
	{
		Input->BindAction(GamepadLookAction, ETriggerEvent::Triggered, this, &AVehiclePawn::OnGamepadLookTriggered);
	}
}

// ---------------------------------------------------------------------------
// Enhanced Input handlers
// ---------------------------------------------------------------------------

void AVehiclePawn::OnThrottleTriggered(const FInputActionValue& Value)
{
	ThrottleInput = FMath::Clamp(Value.GetMagnitude(), -1.f, 1.f);
}

void AVehiclePawn::OnThrottleCompleted(const FInputActionValue& /*Value*/)
{
	ThrottleInput = 0.f;
}

void AVehiclePawn::OnBrakeTriggered(const FInputActionValue& Value)
{
	BrakeInput = FMath::Clamp(Value.GetMagnitude(), 0.f, 1.f);
}

void AVehiclePawn::OnBrakeCompleted(const FInputActionValue& /*Value*/)
{
	BrakeInput = 0.f;
}

void AVehiclePawn::OnSteeringTriggered(const FInputActionValue& Value)
{
	RawSteeringInput = FMath::Clamp(Value.GetMagnitude(), -1.f, 1.f);
}

void AVehiclePawn::OnSteeringCompleted(const FInputActionValue& /*Value*/)
{
	RawSteeringInput = 0.f;
}

void AVehiclePawn::OnHandbrakeStarted(const FInputActionValue& /*Value*/)
{
	bHandbrakeActive = true;
}

void AVehiclePawn::OnHandbrakeCompleted(const FInputActionValue& /*Value*/)
{
	bHandbrakeActive = false;
}

void AVehiclePawn::OnLowRangeToggleStarted(const FInputActionValue& /*Value*/)
{
	if (Powertrain)
	{
		Powertrain->ToggleLowRange();
	}
}

void AVehiclePawn::OnDiffLockToggleStarted(const FInputActionValue& /*Value*/)
{
	if (Powertrain)
	{
		Powertrain->ToggleCenterDiffLock();
	}
}

void AVehiclePawn::OnAxleDiffLockToggleStarted(const FInputActionValue& /*Value*/)
{
	ToggleAxleDiffLock();
}

void AVehiclePawn::ToggleAxleDiffLock()
{
	// Game-thread state flip only: the new value reaches the axles through the control snapshot
	// (PublishControlCommands -> AsyncPhysicsTickActor -> Axle->SetAxleDiffLocked), never by a
	// direct cross-thread write into the axle components.
	bAxleDiffLocked = !bAxleDiffLocked;
}

void AVehiclePawn::OnDebugDrawToggleStarted(const FInputActionValue& /*Value*/)
{
	SetTelemetryEnabled(!bShowDebugTelemetry);
}

void AVehiclePawn::OnCameraToggleStarted(const FInputActionValue& /*Value*/)
{
	ToggleCameraView();
}

void AVehiclePawn::OnInteractStarted(const FInputActionValue& /*Value*/)
{
	// F key while seated: step out (spawn / reuse the on-foot driver character).
	ExitVehicle();
}

void AVehiclePawn::OnLookTriggered(const FInputActionValue& Value)
{
	// Mouse deltas are per-frame pixel counts: no DeltaTime scaling. Mouse Y is negative when
	// the mouse moves up (UE axis convention), hence the negation for "up = look up".
	const FVector2D Look = Value.Get<FVector2D>();
	const UVehicleCameraData* Config = ResolveCameraConfig();
	const float Scale = MouseLookDegPerPixel * (Config ? Config->Sensitivity : 1.f);
	AddCameraOrbitInput(Look.X * Scale, -Look.Y * Scale);
}

void AVehiclePawn::OnGamepadLookTriggered(const FInputActionValue& Value)
{
	// The right stick is a rate (-1..1), so it is scaled by DeltaTime. Right Y is positive when
	// the stick is pushed up (UE gamepad convention, the opposite of the mouse Y sign).
	const FVector2D Look = Value.Get<FVector2D>();
	const UVehicleCameraData* Config = ResolveCameraConfig();
	const UWorld* World = GetWorld();
	const float Rate = GamepadLookDegPerS * (Config ? Config->Sensitivity : 1.f);
	const float Scale = Rate * (World ? World->GetDeltaSeconds() : 0.f);
	AddCameraOrbitInput(Look.X * Scale, Look.Y * Scale);
}

// ---------------------------------------------------------------------------
// Debug telemetry
// ---------------------------------------------------------------------------

void AVehiclePawn::DrawPawnTelemetry() const
{
	if (!bShowDebugTelemetry)
	{
		return;
	}
	const UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}

	int32 GroundedWheels = 0;
	for (const UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle)
		{
			GroundedWheels += Axle->GetGroundedWheelCount();
			// Per-axle debug line (contact points L/R + steer / dependency / diff lock state).
			Axle->DrawDebugTelemetry();
		}
	}
	if (Powertrain)
	{
		// Powertrain debug string (RPM / gear / range / center diff + auto brake hold flag).
		Powertrain->DrawDebugTelemetry();
	}
	if (Buoyancy)
	{
		// Pontoon spheres / lift arrows / hull submersion percent (F3 telemetry).
		Buoyancy->DrawDebugTelemetry(GetActorTransform());
	}

	FString Summary =
		FString::Printf(TEXT("Speed %.1f km/h  Wheels %d/%d grounded"), GetSpeedKmh(), GroundedWheels, Axles.Num() * 2);
	if (Powertrain)
	{
		const FString GearText = Powertrain->bNeutralGear
									 ? TEXT("N")
									 : ((Powertrain->CurrentGear == 0) ? TEXT("R")
																	   : FString::FromInt(Powertrain->CurrentGear));
		Summary += FString::Printf(
			TEXT("\nRPM %.0f  Gear %s  Range %s  CenterDiff %s  AxleLock %s"), Powertrain->GetRPM(), *GearText,
			Powertrain->bLowRange ? TEXT("LOW") : TEXT("HIGH"),
			Powertrain->bCenterDiffLocked ? TEXT("LOCKED") : TEXT("open"),
			bAxleDiffLocked ? TEXT("ON") : TEXT("OFF"));
	}

	if (Powertrain && Powertrain->IsAutoBrakeHoldActive())
	{
		Summary += TEXT("\nAUTO BRAKE HOLD");
	}

	// Anchor EVERYTHING on the INTERPOLATED VISUAL transform of the chassis component: with Tick
	// Physics Async the engine interpolates scene-component transforms at the render rate, while
	// solver-body reads (BodyInstance COM) and physics-thread caches step at the fixed 60 Hz tick
	// - anchoring on those made the labels/markers jump at speed.
	const FTransform ChassisVisualTransform = GetActorTransform(); // root = interpolated Chassis
	const FVector SummaryAnchor = ChassisVisualTransform.TransformPosition(FVector(0.f, 0.f, 150.f));
	// TestBaseActor stays nullptr and Duration 0.f: a non-null base actor would ADD its world
	// location to TextLocation (double offset -> jumps).
	DrawDebugString(World, SummaryAnchor, Summary, nullptr, FColor::Orange, 0.f, true);

	// Center of mass visualization: the COM marker is the tuned local offset (CenterOfMassOffset,
	// == BodyInstance COMNudge) transformed by the interpolated chassis component transform (NOT
	// the solver body COM read), plus the origin-to-COM line and a small local axes cross.
	if (Chassis)
	{
		const FVector COMPosition = ChassisVisualTransform.TransformPosition(CenterOfMassOffset);
		DrawDebugSphere(World, COMPosition, 10.f, 12, FColor::Red, false, -1.f, DebugDrawDepthPriority, 1.5f);
		DrawDebugLine(World, ChassisVisualTransform.GetLocation(), COMPosition, FColor::Red, false, -1.f,
					  DebugDrawDepthPriority, 1.f);
		DrawDebugCoordinateSystem(World, COMPosition, ChassisVisualTransform.Rotator(), 30.f, false, -1.f,
								  DebugDrawDepthPriority, 0.5f);
	}
}
