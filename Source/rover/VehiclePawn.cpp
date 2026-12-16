// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehiclePawn.h"
#include "VehicleAxleComponent.h"
#include "VehicleConfigData.h"
#include "VehiclePowertrainComponent.h"
#include "VehicleWheelComponent.h"

#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "DrawDebugHelpers.h"
#include "Engine/LocalPlayer.h"
#include "Engine/Scene.h"
#include "Engine/World.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "GameFramework/PlayerController.h"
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

// Alt+Tab / pause guard for the custom physics substep: frames beyond 0.1 s (pause, window
// focus loss, debugger break) or ~zero zero the wheel damper velocity for that frame
// (previous compression := current compression). The RAW substep delta is forwarded to the
// axles: they clamp it internally for the velocity math, and the wheels derive their dt-aware
// spring / damper stability clamps from the REAL solver step. Solver substepping itself is
// forced ON in FROVERGameModule::StartupModule (substeps <= 1/60 s), which keeps the raw
// delta inside the numerically stable window of the suspension.
// Diagnostics: paths/logs of the physics frame rate (1 Hz flush), plus the background-frame
// guard threshold: a game-thread delta above this means the whole physics frame runs against
// one set of contact anchors (stale by the full delta).
constexpr float BackgroundFrameDeltaTime = 0.1f;
// Pathological substep guard: deltas beyond this (or ~zero) zero the wheel damper velocity for
// that frame (previous compression := current compression).
constexpr float PathologicalSubstepDeltaTime = 0.1f;
} // namespace

AVehiclePawn::AVehiclePawn()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics; // sweeps + forces are queued before each physics tick

	// Chassis root with physics simulation enabled.
	Chassis = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Chassis"));
	SetRootComponent(Chassis);
	Chassis->SetCollisionProfileName(TEXT("Vehicle"));
	Chassis->SetSimulatePhysics(true);

	// Powertrain component (game thread brain of the drivetrain).
	Powertrain = CreateDefaultSubobject<UVehiclePowertrainComponent>(TEXT("Powertrain"));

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
	// lowered center of mass for stability. A sleeping body stops receiving the custom physics
	// substep callback (and ignores AddCustomPhysics), which would kill the springs.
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
		}
		Chassis->WakeRigidBody();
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

	// Wire the driven axles into the powertrain (center differential consumers).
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
	}
	SetTelemetryEnabled(bShowDebugTelemetry);

	// Custom physics sub-stepping: FCalculateCustomPhysics bound to BodyInstance->AddCustomPhysics.
	if (Chassis && Chassis->GetBodyInstance())
	{
		OnCalculateCustomPhysics.BindUObject(this, &AVehiclePawn::CustomPhysics);
		Chassis->GetBodyInstance()->AddCustomPhysics(OnCalculateCustomPhysics);
	}

	// Diagnostics (ROVER): one-shot health snapshot of the suspension physics pipeline.
	// Solver substepping is forced ON in FROVERGameModule::StartupModule (substeps <= 1/60 s);
	// if "[ROVER] CustomPhysics running" never appears in the log, the delegate is not firing.
	const UPhysicsSettings* PhysSettings = UPhysicsSettings::Get();
	UE_LOG(LogTemp, Warning,
		   TEXT("[ROVER] BeginPlay: axles=%d massOverride=%.1fkg body=%s substepping=%d maxSubsteps=%d maxSubDt=%.4f maxPhysDt=%.4f"),
		   Axles.Num(), ChassisMassKg,
		   (Chassis && Chassis->GetBodyInstance() != nullptr) ? TEXT("ok") : TEXT("NULL"),
		   PhysSettings->bSubstepping ? 1 : 0, PhysSettings->MaxSubsteps,
		   PhysSettings->MaxSubstepDeltaTime, PhysSettings->MaxPhysicsDeltaTime);
}

void AVehiclePawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);

	// The rover is held ONLY by suspension forces (the wheels are visual, they have no physics
	// contacts). A sleeping chassis ignores the substep callback and a recreated physics state
	// drops the registration silently, so keep the body awake and re-register the delegate every
	// frame. Re-registering the already-bound delegate is idempotent (one delegate per body).
	if (Chassis && Chassis->IsSimulatingPhysics())
	{
		Chassis->WakeRigidBody();
		if (FBodyInstance* ChassisBody = Chassis->GetBodyInstance())
		{
			ChassisBody->AddCustomPhysics(OnCalculateCustomPhysics);
		}
		if (!bLoggedSleepWake)
		{
			bLoggedSleepWake = true;
			UE_LOG(LogTemp, Warning, TEXT("[ROVER] Chassis kept awake + custom physics re-registered every tick"));
		}
	}

	// Background / throttled-frame guard: a huge game-thread delta means the whole physics frame
	// will run against one set of contact anchors (stale by the full delta). Zero the wheel damper
	// velocity for that frame so the stale anchors cannot inject phantom compression rates
	// (CustomPhysics consumes the flag on its first substep).
	if (DeltaSeconds > BackgroundFrameDeltaTime)
	{
		bBackgroundFrame = true;
	}

	// Game thread pipeline: steering -> driving inputs -> contact sweeps -> powertrain -> camera.
	UpdateSteering(DeltaSeconds);
	UpdateDrivingInputs(DeltaSeconds);
	UpdateSuspensionSweeps();
	if (Powertrain)
	{
		Powertrain->UpdatePowertrain(DeltaSeconds);
	}
	UpdateCameraOrbit(DeltaSeconds);

	// Physics-rate diagnostics flush (1 Hz): the ground truth about what deltas the solver
	// actually feeds the suspension on throttled / background frames.
	DiagnosticFlushTimer += DeltaSeconds;
	if (DiagnosticFlushTimer >= 1.0f)
	{
		DiagnosticFlushTimer = 0.0f;
		if (DiagnosticSubstepCount > 0)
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
			UE_LOG(LogTemp, Warning,
				   TEXT("[ROVER] phys: frameDt=%.3f substeps=%d dt=%.4f..%.4f speed=%.1fkm/h omega=%.2frad/s grounded=%d/%d maxLoad=%.0fN Z=%.0fcm"),
				   DeltaSeconds, DiagnosticSubstepCount, DiagnosticMinSubstepDt, DiagnosticMaxSubstepDt,
				   GetSpeedKmh(), OmegaRadPerS, GroundedWheels, Axles.Num() * 2, MaxLoadN, ChassisZ);
		}
		DiagnosticSubstepCount = 0;
		DiagnosticMinSubstepDt = TNumericLimits<float>::Max();
		DiagnosticMaxSubstepDt = 0.0f;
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
	for (UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle)
		{
			Axle->SetTelemetryEnabled(bEnabled);
		}
	}
}

// ---------------------------------------------------------------------------
// Custom physics sub-stepping (physics thread)
// ---------------------------------------------------------------------------

void AVehiclePawn::CustomPhysics(float DeltaTime, FBodyInstance* ChassisBody)
{
	// Physics thread: no DrawDebug / AddOnScreenDebugMessage or other render-thread work here,
	// only the axle simulation. Diagnostics: must fire every substep; if this never logs, the
	// delegate is not firing.
	if (!bLoggedFirstCustomPhysics)
	{
		bLoggedFirstCustomPhysics = true;
		UE_LOG(LogTemp, Warning, TEXT("[ROVER] CustomPhysics running: first substep dt=%.4f"), DeltaTime);
	}
	if (!ChassisBody)
	{
		return;
	}

	// Diagnostics: accumulate the REAL solver deltas on the physics thread; Tick() flushes the
	// totals once per second. This is the ground truth for throttled / background frames.
	++DiagnosticSubstepCount;
	DiagnosticMinSubstepDt = FMath::Min(DiagnosticMinSubstepDt, DeltaTime);
	DiagnosticMaxSubstepDt = FMath::Max(DiagnosticMaxSubstepDt, DeltaTime);

	// Alt+Tab / pause guard: a frame after window focus loss (or a debugger break) arrives with a
	// huge substep delta. On a pathological frame (dt > 0.1 s or ~zero) zero the damper velocity
	// for that frame: previous compression := current compression, so no phantom impulse is
	// injected. The RAW delta is forwarded: each level clamps it internally for the velocity
	// math, and the wheels apply their dt-aware spring / damper stability clamps against the
	// REAL solver step (the numerical limits depend on the actual integration step, not on a
	// clamped value). SimulateAxle repeats the pathological guard as defense in depth.
	const bool bResetDamperThisFrame =
		bBackgroundFrame || DeltaTime > PathologicalSubstepDeltaTime || DeltaTime <= KINDA_SMALL_NUMBER;
	bBackgroundFrame = false;

	// Every axle runs its wheels (spring/damper/tire) + coupling + diff lock with the raw dt.
	for (UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle)
		{
			if (bResetDamperThisFrame)
			{
				Axle->ResetDamperState();
			}
			Axle->SimulateAxle(DeltaTime, ChassisBody);
		}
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
	const bool bRearAxleSteerable = (RearAxleIndex == RearSteerIndex);
	const float AnchorXCm = bRearAxleSteerable
								? RearSteerXCm - SteerSpanCm * 0.5f
								: Axles[RearAxleIndex]->GetRelativeLocation().X;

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
	// Smooth the steering angle toward the raw input (axles clamp to their own limits).
	const float TargetDeg = RawSteeringInput * MaxSteerRequestDeg;
	const bool bTurningTowardTarget = FMath::Abs(TargetDeg) > FMath::Abs(CurrentSteerAngleDeg);
	const float RateDegPerS = bTurningTowardTarget ? SteerSpeedDegPerS : SteerReturnSpeedDegPerS;
	CurrentSteerAngleDeg = FMath::FInterpConstantTo(CurrentSteerAngleDeg, TargetDeg, DeltaSeconds, RateDegPerS);
	SteeringInput = FMath::Clamp(CurrentSteerAngleDeg / MaxSteerRequestDeg, -1.f, 1.f);

	// Synchronized multi-axle steering: every steerable axle scales the SAME normalized command
	// (SteeringInput, -1..1 - the ramp progress) by its OWN MaxSteerAngleDeg, so all steerable
	// axles start, ramp and reach full lock SIMULTANEOUSLY regardless of their individual limits.
	// The old absolute-command distribution let each axle clamp the command mid-ramp, which made
	// axles with different MaxSteerAngleDeg hit full lock at different times. Each axle still
	// gets its own effective wheelbase (distance to the turn-center anchor), so the left/right
	// Ackermann split stays proportional to the axle's real geometry instead of exploding on the
	// short steerable-to-steerable span.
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
		Axle->SetSteerAngleNormalized(SteeringInput, EffectiveWheelBaseCm);
	}
}

void AVehiclePawn::UpdateDrivingInputs(float /*DeltaSeconds*/)
{
	// Arcade brake/reverse routing: a throttle request against the direction of travel acts as a
	// service brake until the rover is slow enough, then becomes a reverse gear request (the
	// gearbox shifts R <-> D around a standstill through DirectionShiftDelay). Without this, S
	// only produces a weak engine brake while driving forward and the rover barely slows down.
	float ThrottleCommand = ThrottleInput;
	float BrakeCommand = BrakeInput;
	if (bReverseAsBrake && Chassis && FMath::Abs(ThrottleCommand) > KINDA_SMALL_NUMBER)
	{
		const float ForwardSpeedCmS =
			FVector::DotProduct(Chassis->GetPhysicsLinearVelocity(), Chassis->GetForwardVector());
		const float StopSpeedCmS = ReverseEngageSpeedKmh / 0.036f; // km/h -> cm/s
		const bool bRequestingReverse = ThrottleCommand < 0.f && ForwardSpeedCmS > StopSpeedCmS;
		const bool bRequestingForward = ThrottleCommand > 0.f && ForwardSpeedCmS < -StopSpeedCmS;
		if (bRequestingReverse || bRequestingForward)
		{
			BrakeCommand = FMath::Max(BrakeCommand, FMath::Abs(ThrottleCommand));
			ThrottleCommand = 0.f; // no drive torque while braking against the motion
		}
	}

	// Throttle goes through the powertrain (negative = reverse intent).
	if (Powertrain)
	{
		Powertrain->SetThrottle(ThrottleCommand);
	}

	// Service brakes on every axle; handbrake axles additionally get the parking torque and the
	// powertrain-driven auto brake hold (R <-> D shift delay at a standstill) adds its clamp.
	// Channels are kept SEPARATE on purpose: the service brake goes through the wheel's ABS cap
	// (wheels keep rolling with the ground while braking), while the auto hold and the parking
	// brake bypass the cap - they lock the wheels by design (holding on a slope, drifting).
	const float AutoHoldTorque = (Powertrain && Powertrain->IsAutoBrakeHoldActive()) ? AutoBrakeHoldTorqueNm : 0.f;
	const float ServiceTorque = BrakeCommand * ServiceBrakeTorqueNm;
	const float ParkingTorque = bHandbrakeActive ? HandbrakeTorqueNm : 0.f;
	for (UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle)
		{
			Axle->SetBrakeTorque(ServiceTorque);
			Axle->SetHandbrakeTorque(AutoHoldTorque + (Axle->UsesHandbrake() ? ParkingTorque : 0.f));
		}
	}
}

void AVehiclePawn::UpdateSuspensionSweeps()
{
	// Game thread shape sweeps: refresh the contact caches before the physics substeps run.
	for (UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle)
		{
			Axle->UpdateSuspensionSweeps();
		}
	}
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

void AVehiclePawn::CreateRuntimeInputFallback()
{
	// All assets assigned in the Blueprint child? Nothing to build.
	if (DefaultMappingContext && ThrottleAction && BrakeAction && SteeringAction && HandbrakeAction && LowRangeToggle &&
		DiffLockToggle && DebugDrawToggle && CameraToggle && LookAction && GamepadLookAction)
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
	// lock, F3 debug telemetry, C camera, mouse look.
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
	MapKey(DebugDrawToggle, EKeys::F3, false);
	MapKey(CameraToggle, EKeys::C, false);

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
	if (DebugDrawToggle)
	{
		Input->BindAction(DebugDrawToggle, ETriggerEvent::Started, this, &AVehiclePawn::OnDebugDrawToggleStarted);
	}
	if (CameraToggle)
	{
		Input->BindAction(CameraToggle, ETriggerEvent::Started, this, &AVehiclePawn::OnCameraToggleStarted);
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

void AVehiclePawn::OnDebugDrawToggleStarted(const FInputActionValue& /*Value*/)
{
	SetTelemetryEnabled(!bShowDebugTelemetry);
}

void AVehiclePawn::OnCameraToggleStarted(const FInputActionValue& /*Value*/)
{
	ToggleCameraView();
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
		}
	}

	FString Summary =
		FString::Printf(TEXT("Speed %.1f km/h  Wheels %d/%d grounded"), GetSpeedKmh(), GroundedWheels, Axles.Num() * 2);
	if (Powertrain)
	{
		const FString GearText = (Powertrain->CurrentGear == 0) ? TEXT("R") : FString::FromInt(Powertrain->CurrentGear);
		Summary += FString::Printf(TEXT("\nRPM %.0f  Gear %s  Range %s  CenterDiff %s"), Powertrain->GetRPM(),
								   *GearText, Powertrain->bLowRange ? TEXT("LOW") : TEXT("HIGH"),
								   Powertrain->bCenterDiffLocked ? TEXT("LOCKED") : TEXT("open"));
	}

	if (Powertrain && Powertrain->IsAutoBrakeHoldActive())
	{
		Summary += TEXT("\nAUTO BRAKE HOLD");
	}

	DrawDebugString(World, GetActorLocation() + FVector(0.f, 0.f, 150.f), Summary, nullptr, FColor::Orange, 0.f, true);

	// Center of mass visualization: world COM of the chassis body, its offset from the chassis
	// origin and a small local axes cross (the lowered COM is what keeps the rover stable).
	if (Chassis && Chassis->GetBodyInstance())
	{
		const FVector COMPosition = Chassis->GetBodyInstance()->GetCOMPosition();
		DrawDebugSphere(World, COMPosition, 10.f, 12, FColor::Red, false, -1.f, DebugDrawDepthPriority, 1.5f);
		DrawDebugLine(World, Chassis->GetComponentLocation(), COMPosition, FColor::Red, false, -1.f,
					  DebugDrawDepthPriority, 1.f);
		DrawDebugCoordinateSystem(World, COMPosition, Chassis->GetComponentRotation(), 30.f, false, -1.f,
								  DebugDrawDepthPriority, 0.5f);
	}
}
