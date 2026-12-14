// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehiclePawn.h"
#include "VehicleAxleComponent.h"
#include "VehiclePowertrainComponent.h"
#include "VehicleWheelComponent.h"

#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "DrawDebugHelpers.h"
#include "Engine/LocalPlayer.h"
#include "Engine/World.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/SpringArmComponent.h"
#include "InputAction.h"
#include "InputMappingContext.h"
#include "InputModifiers.h"
#include "PhysicsEngine/BodyInstance.h"

namespace
{
// Steering request mapped from the raw input axis; steerable axles clamp to their own limits.
constexpr float MaxSteerRequestDeg = 45.f;
} // namespace

AVehiclePawn::AVehiclePawn()
{
	PrimaryActorTick.bCanEverTick = true;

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

	// Chassis body tuning: mass override + lowered center of mass for stability.
	if (Chassis)
	{
		Chassis->SetSimulatePhysics(true);
		if (FBodyInstance* ChassisBody = Chassis->GetBodyInstance())
		{
			ChassisBody->SetMassOverride(ChassisMassKg, true);
			ChassisBody->COMNudge = CenterOfMassOffset; // COMNudge is a member vector, not a function
			ChassisBody->UpdateMassProperties();
		}
	}

	// Axles: auto-discover, sort front-to-back by local X, compute the wheelbase.
	ResolveAxles();
	ComputeWheelBase();
	SetupCameraRig();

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
}

void AVehiclePawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);

	// Game thread pipeline: steering -> driving inputs -> contact sweeps -> powertrain.
	UpdateSteering(DeltaSeconds);
	UpdateDrivingInputs(DeltaSeconds);
	UpdateSuspensionSweeps();
	if (Powertrain)
	{
		Powertrain->UpdatePowertrain(DeltaSeconds);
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
	if (!ChassisBody)
	{
		return;
	}
	// Every axle runs its wheels (spring/damper/tire) + coupling + diff lock with the substep dt.
	for (UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle)
		{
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
	const int32 AxleCount = Axles.Num();
	if (AxleCount < 2)
	{
		WheelBaseCm = FMath::Max(WheelBaseCm, 1.f);
		return;
	}

	// Span between the frontmost and rearmost STEERABLE axles (fallback: full axle span).
	int32 FrontIndex = INDEX_NONE;
	int32 RearIndex = INDEX_NONE;
	for (int32 Index = 0; Index < AxleCount; ++Index)
	{
		const UVehicleAxleComponent* Axle = Axles[Index];
		if (Axle && Axle->IsSteerable())
		{
			if (FrontIndex == INDEX_NONE)
			{
				FrontIndex = Index;
			}
			RearIndex = Index;
		}
	}
	if (FrontIndex == INDEX_NONE)
	{
		FrontIndex = 0;
	}
	if (RearIndex == INDEX_NONE || RearIndex <= FrontIndex)
	{
		RearIndex = AxleCount - 1;
	}

	if (Axles.IsValidIndex(FrontIndex) && Axles.IsValidIndex(RearIndex) && FrontIndex != RearIndex)
	{
		const float FrontX = Axles[FrontIndex]->GetRelativeLocation().X;
		const float RearX = Axles[RearIndex]->GetRelativeLocation().X;
		WheelBaseCm = FMath::Max(FMath::Abs(RearX - FrontX), 1.f);
	}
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

	// Ackermann distribution happens inside each axle.
	for (UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle && Axle->IsSteerable())
		{
			Axle->SetSteerAngle(CurrentSteerAngleDeg, WheelBaseCm);
		}
	}
}

void AVehiclePawn::UpdateDrivingInputs(float /*DeltaSeconds*/)
{
	// Throttle goes through the powertrain (negative = reverse intent).
	if (Powertrain)
	{
		Powertrain->SetThrottle(ThrottleInput);
	}

	// Service brakes on every axle; handbrake axles additionally get the parking torque.
	const float ServiceTorque = BrakeInput * ServiceBrakeTorqueNm;
	const float ParkingTorque = bHandbrakeActive ? HandbrakeTorqueNm : 0.f;
	for (UVehicleAxleComponent* Axle : Axles)
	{
		if (Axle)
		{
			Axle->SetBrakeTorque(ServiceTorque + (Axle->UsesHandbrake() ? ParkingTorque : 0.f));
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
}

// ---------------------------------------------------------------------------
// Enhanced Input
// ---------------------------------------------------------------------------

void AVehiclePawn::ApplyDefaultMappingContext()
{
	const APlayerController* PC = Cast<APlayerController>(Controller);
	if (!DefaultMappingContext || !PC)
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
		DiffLockToggle && DebugDrawToggle && CameraToggle)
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

	// Keyboard layout: W/S throttle (S negated), Space brake, LeftShift handbrake,
	// A/D steering (A negated), L low range, K center diff lock, F3 debug telemetry, C camera.
	auto MapKey = [this](const UInputAction* Action, const FKey& Key, const bool bNegate)
	{
		FEnhancedActionKeyMapping& Mapping = DefaultMappingContext->MapKey(Action, Key);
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

	DrawDebugString(World, GetActorLocation() + FVector(0.f, 0.f, 150.f), Summary, nullptr, FColor::Orange, 0.f, true);
}
