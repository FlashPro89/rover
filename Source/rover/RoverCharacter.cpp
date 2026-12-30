// Copyright Epic Games, Inc. All Rights Reserved.

#include "RoverCharacter.h"
#include "VehiclePawn.h"

#include "Camera/CameraComponent.h"
#include "Components/CapsuleComponent.h"
#include "Components/StaticMeshComponent.h"
#include "DrawDebugHelpers.h"
#include "Engine/LocalPlayer.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "GameFramework/CharacterMovementComponent.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/SpringArmComponent.h"
#include "InputAction.h"
#include "InputMappingContext.h"
#include "InputModifiers.h"
#include "UObject/ConstructorHelpers.h"

ARoverCharacter::ARoverCharacter()
{
	// Demo-feel locomotion (still Blueprint-tunable via the CharacterMovementComponent).
	GetCharacterMovement()->JumpZVelocity = 500.f;
	GetCharacterMovement()->AirControl = 0.2f;
	GetCharacterMovement()->MaxWalkSpeed = 500.f;

	// The demo has no authored skeletal mesh (Content/ stays untouched), so a NoCollision engine
	// cube scaled to the default capsule silhouette (34 radius / 88 half height = 68 x 176 cm)
	// gives the on-foot driver a readable body.
	BodyBox = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("BodyBox"));
	BodyBox->SetupAttachment(GetCapsuleComponent());
	BodyBox->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeMeshFinder(TEXT("/Engine/BasicShapes/Cube.Cube"));
	if (CubeMeshFinder.Succeeded())
	{
		BodyBox->SetStaticMesh(CubeMeshFinder.Object);
		BodyBox->SetRelativeScale3D(FVector(0.68f, 0.68f, 1.76f)); // the cube is 100x100x100 cm
	}

	// Standard 3rd person rig: the boom rotates with the controller, the camera rides the boom.
	CameraBoom = CreateDefaultSubobject<USpringArmComponent>(TEXT("CameraBoom"));
	CameraBoom->SetupAttachment(RootComponent);
	CameraBoom->TargetArmLength = 350.f;
	CameraBoom->SetRelativeRotation(FRotator(-20.f, 0.f, 0.f));
	CameraBoom->bUsePawnControlRotation = true;

	FollowCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("FollowCamera"));
	FollowCamera->SetupAttachment(CameraBoom);
}

void ARoverCharacter::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);

	// Camera-relative WASD: the CONTROL yaw defines the move frame (pitch and roll discarded so
	// looking up or down never makes the character climb or dive).
	if (!MovementInputVector.IsNearlyZero())
	{
		const FRotator MoveFrame(0.f, GetControlRotation().Yaw, 0.f);
		AddMovementInput(MoveFrame.Vector(), MovementInputVector.Y);
		AddMovementInput(MoveFrame.RotateVector(FVector::RightVector), MovementInputVector.X);
	}

	// Nearest enterable rover + the on-screen "Press [F] to Enter Vehicle" hint.
	UpdateVehicleInteraction();
}

void ARoverCharacter::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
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
// Interaction
// ---------------------------------------------------------------------------

AVehiclePawn* ARoverCharacter::FindNearestVehicle() const
{
	const UWorld* World = GetWorld();
	if (!World)
	{
		return nullptr;
	}

	AVehiclePawn* Nearest = nullptr;
	float NearestDistSq = FMath::Square(InteractRadiusCm);
	for (TActorIterator<AVehiclePawn> VehicleIt(World); VehicleIt; ++VehicleIt)
	{
		AVehiclePawn* Vehicle = *VehicleIt;
		// Occupied rovers (a player controller is seated) are not enterable.
		if (!Vehicle || Vehicle->HasDriver())
		{
			continue;
		}
		const float DistSq = FVector::DistSquared(GetActorLocation(), Vehicle->GetActorLocation());
		if (DistSq <= NearestDistSq)
		{
			NearestDistSq = DistSq;
			Nearest = Vehicle;
		}
	}
	return Nearest;
}

void ARoverCharacter::UpdateVehicleInteraction()
{
	NearbyVehicle = FindNearestVehicle();
	if (!NearbyVehicle)
	{
		return;
	}

	// Hint anchored above the rover. TestBaseActor stays nullptr and Duration 0.f per the
	// project telemetry convention (a non-null base actor would offset the anchor twice).
	if (UWorld* World = GetWorld())
	{
		DrawDebugString(World, NearbyVehicle->GetActorLocation() + FVector(0.f, 0.f, 220.f),
						TEXT("Press [F] to Enter Vehicle"), nullptr, FColor::Yellow, 0.f, true);
	}
}

void ARoverCharacter::ClearCachedMoveInput()
{
	MovementInputVector = FVector2D::ZeroVector;
}

void ARoverCharacter::RemoveDefaultMappingContext()
{
	APlayerController* PC = Cast<APlayerController>(GetController());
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

// ---------------------------------------------------------------------------
// Enhanced Input
// ---------------------------------------------------------------------------

void ARoverCharacter::ApplyDefaultMappingContext()
{
	APlayerController* PC = Cast<APlayerController>(GetController());
	if (!PC)
	{
		return;
	}

	// Game-only input with a hidden cursor: smooth mouse deltas at the viewport edge (the same
	// mode the rover pawn uses).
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

void ARoverCharacter::CreateRuntimeInputFallback()
{
	// All assets assigned in the Blueprint child? Nothing to build.
	if (DefaultMappingContext && MoveForwardAction && MoveRightAction && LookAction && JumpAction && InteractAction)
	{
		return;
	}

	// Runtime fallback so the demo works without editor-created input assets.
	if (!DefaultMappingContext)
	{
		DefaultMappingContext =
			NewObject<UInputMappingContext>(this, TEXT("CharacterRuntimeMappingContext"), RF_Transient);
	}
	if (!MoveForwardAction)
	{
		MoveForwardAction = NewObject<UInputAction>(this, TEXT("RuntimeMoveForwardAction"), RF_Transient);
		MoveForwardAction->ValueType = EInputActionValueType::Axis1D;
	}
	if (!MoveRightAction)
	{
		MoveRightAction = NewObject<UInputAction>(this, TEXT("RuntimeMoveRightAction"), RF_Transient);
		MoveRightAction->ValueType = EInputActionValueType::Axis1D;
	}
	if (!LookAction)
	{
		LookAction = NewObject<UInputAction>(this, TEXT("RuntimeCharacterLookAction"), RF_Transient);
		LookAction->ValueType = EInputActionValueType::Axis2D;
	}
	if (!JumpAction)
	{
		JumpAction = NewObject<UInputAction>(this, TEXT("RuntimeCharacterJumpAction"), RF_Transient);
		JumpAction->ValueType = EInputActionValueType::Boolean;
	}
	if (!InteractAction)
	{
		InteractAction = NewObject<UInputAction>(this, TEXT("RuntimeCharacterInteractAction"), RF_Transient);
		InteractAction->ValueType = EInputActionValueType::Boolean;
	}

	// Keyboard layout: W/S forward (S negated), A/D strafe (A negated), mouse look, Space jump,
	// F interact (enter vehicle).
	auto MapKey = [this](const UInputAction* Action, const FKey& Key, const bool bNegate)
	{
		FEnhancedActionKeyMapping& Mapping = DefaultMappingContext->MapKey(Action, Key);
		if (bNegate)
		{
			Mapping.Modifiers.Add(NewObject<UInputModifierNegate>(this));
		}
	};

	MapKey(MoveForwardAction, EKeys::W, false);
	MapKey(MoveForwardAction, EKeys::S, true);
	MapKey(MoveRightAction, EKeys::D, false);
	MapKey(MoveRightAction, EKeys::A, true);
	MapKey(LookAction, EKeys::MouseX, false);
	MapKey(LookAction, EKeys::MouseY, false);
	MapKey(JumpAction, EKeys::SpaceBar, false);
	MapKey(InteractAction, EKeys::F, false);
}

void ARoverCharacter::BindInputActions(UEnhancedInputComponent* Input)
{
	if (!Input)
	{
		return;
	}

	// Continuous axes: triggered while pressed, completed on release.
	if (MoveForwardAction)
	{
		Input->BindAction(MoveForwardAction, ETriggerEvent::Triggered, this, &ARoverCharacter::OnMoveForwardTriggered);
		Input->BindAction(MoveForwardAction, ETriggerEvent::Completed, this, &ARoverCharacter::OnMoveForwardCompleted);
	}
	if (MoveRightAction)
	{
		Input->BindAction(MoveRightAction, ETriggerEvent::Triggered, this, &ARoverCharacter::OnMoveRightTriggered);
		Input->BindAction(MoveRightAction, ETriggerEvent::Completed, this, &ARoverCharacter::OnMoveRightCompleted);
	}
	if (LookAction)
	{
		Input->BindAction(LookAction, ETriggerEvent::Triggered, this, &ARoverCharacter::OnLookTriggered);
	}

	// Discrete inputs.
	if (JumpAction)
	{
		Input->BindAction(JumpAction, ETriggerEvent::Started, this, &ARoverCharacter::OnJumpStarted);
		Input->BindAction(JumpAction, ETriggerEvent::Completed, this, &ARoverCharacter::OnJumpCompleted);
	}
	if (InteractAction)
	{
		Input->BindAction(InteractAction, ETriggerEvent::Started, this, &ARoverCharacter::OnInteractStarted);
	}
}

// ---------------------------------------------------------------------------
// Enhanced Input handlers
// ---------------------------------------------------------------------------

void ARoverCharacter::OnMoveForwardTriggered(const FInputActionValue& Value)
{
	MovementInputVector.Y = FMath::Clamp(Value.GetMagnitude(), -1.f, 1.f);
}

void ARoverCharacter::OnMoveForwardCompleted(const FInputActionValue& /*Value*/)
{
	MovementInputVector.Y = 0.f;
}

void ARoverCharacter::OnMoveRightTriggered(const FInputActionValue& Value)
{
	MovementInputVector.X = FMath::Clamp(Value.GetMagnitude(), -1.f, 1.f);
}

void ARoverCharacter::OnMoveRightCompleted(const FInputActionValue& /*Value*/)
{
	MovementInputVector.X = 0.f;
}

void ARoverCharacter::OnLookTriggered(const FInputActionValue& Value)
{
	// Mouse deltas are per-frame pixel counts: no DeltaTime scaling. Mouse Y is negative when
	// the mouse moves up (UE axis convention), hence the negation for "up = look up".
	const FVector2D Look = Value.Get<FVector2D>();
	AddControllerYawInput(Look.X * MouseLookSensitivity);
	AddControllerPitchInput(-Look.Y * MouseLookSensitivity);
}

void ARoverCharacter::OnJumpStarted(const FInputActionValue& /*Value*/)
{
	Jump();
}

void ARoverCharacter::OnJumpCompleted(const FInputActionValue& /*Value*/)
{
	StopJumping();
}

void ARoverCharacter::OnInteractStarted(const FInputActionValue& /*Value*/)
{
	// Enter the nearest free rover: AVehiclePawn::EnterVehicle hides this character and takes
	// over the possession.
	if (AVehiclePawn* Vehicle = FindNearestVehicle())
	{
		Vehicle->EnterVehicle(this);
	}
}