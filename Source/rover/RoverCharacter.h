// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Character.h"
#include "InputActionValue.h"
#include "RoverCharacter.generated.h"

class AVehiclePawn;
class UCameraComponent;
class UEnhancedInputComponent;
class UInputAction;
class UInputMappingContext;
class USpringArmComponent;
class UStaticMeshComponent;

/**
 * On-foot 3rd person character of the rover tech demo.
 *
 *  - Camera rig: standard spring arm boom (TargetArmLength = 350 cm, bUsePawnControlRotation)
 *    with a follow camera attached to it.
 *  - Enhanced Input with a runtime fallback (same pattern as AVehiclePawn, no editor assets
 *    required): WASD movement relative to the camera, mouse look, Space jump, F interact and
 *    R recall.
 *  - Interaction: the nearest free AVehiclePawn within the enter range (horizontal
 *    EnterRangeHorizontalCm + vertical EnterRangeVerticalCm) shows the "Press [F] to Enter
 *    Vehicle" hint; pressing F calls TargetVehicle->EnterVehicle(this). Softlock insurance:
 *    when no rover is in range but one exists in the level (e.g. it drifted into the water),
 *    R - or a repeated F under the "Press [R] to Recall to Vehicle" hint - instantly seats
 *    the player back into the nearest free rover (RecallToNearestVehicle).
 *  - No skeletal mesh asset exists in the project (Content/ is off limits for this demo), so a
 *    NoCollision engine cube (/Engine/BasicShapes/Cube) scaled to the capsule silhouette stands
 *    in for the body.
 */
UCLASS()
class ROVER_API ARoverCharacter : public ACharacter
{
	GENERATED_BODY()

public:
	ARoverCharacter();

	virtual void Tick(float DeltaSeconds) override;
	virtual void SetupPlayerInputComponent(UInputComponent* PlayerInputComponent) override;

	// ------------------------------------------------------------------
	// Camera rig
	// ------------------------------------------------------------------

	/** Boom rotating with the controller (bUsePawnControlRotation). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Character|Camera")
	TObjectPtr<USpringArmComponent> CameraBoom = nullptr;

	/** Follow camera attached to the boom. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Character|Camera")
	TObjectPtr<UCameraComponent> FollowCamera = nullptr;

	/** NoCollision engine cube standing in for the (nonexistent) skeletal mesh of the body. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Character|Visual")
	TObjectPtr<UStaticMeshComponent> BodyBox = nullptr;

	// ------------------------------------------------------------------
	// Interaction
	// ------------------------------------------------------------------

	/** Horizontal enter range, cm (FVector::Dist2D to the rover): large enough to board a rover
	 *  standing deeper in the water or a bit up the bank slope while the player stands at the
	 *  shore edge. Only the HORIZONTAL distance counts against this range. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Character|Interaction",
			  meta = (ClampMin = "50", UIMin = "100", UIMax = "2000", Units = "cm"))
	float EnterRangeHorizontalCm = 550.f;

	/** Vertical enter tolerance, cm (|dZ| between the character and the rover): lets the player
	 *  enter from the shore edge even when the rover rests lower in the water or higher on the
	 *  slope - the vertical delta never shortens the horizontal enter range. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Character|Interaction",
			  meta = (ClampMin = "0", UIMin = "50", UIMax = "1000", Units = "cm"))
	float EnterRangeVerticalCm = 350.f;

	/** Nearest enterable rover (no seated driver, within the enter range), refreshed in Tick. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Character|Interaction")
	TObjectPtr<AVehiclePawn> NearbyVehicle = nullptr;

	/** Mouse look scale, deg per pixel (raw per-frame deltas, no DeltaTime scaling). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Character|Camera",
			  meta = (ClampMin = "0.01", UIMin = "0.05", UIMax = "2.0"))
	float MouseLookSensitivity = 0.25f;

	// ------------------------------------------------------------------
	// Enhanced Input (assign the assets in a Blueprint child; missing assets fall back to
	// runtime defaults)
	// ------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Character|Input")
	TObjectPtr<UInputMappingContext> DefaultMappingContext = nullptr;

	/** Axis1D: -1..1 (W/S, camera-relative forward / backward). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Character|Input")
	TObjectPtr<UInputAction> MoveForwardAction = nullptr;

	/** Axis1D: -1..1 (D/A, camera-relative strafe). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Character|Input")
	TObjectPtr<UInputAction> MoveRightAction = nullptr;

	/** Axis2D: raw mouse deltas, X = yaw delta, Y = pitch delta. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Character|Input")
	TObjectPtr<UInputAction> LookAction = nullptr;

	/** Bool: pressed - Jump(), released - StopJumping(). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Character|Input")
	TObjectPtr<UInputAction> JumpAction = nullptr;

	/** Bool: pressed - enter the nearest rover (F key in the runtime fallback). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Character|Input")
	TObjectPtr<UInputAction> InteractAction = nullptr;

	/** Bool: pressed - recall the player into the nearest free rover anywhere in the level
	 *  (R key in the runtime fallback; softlock insurance after the rover drifted away). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Character|Input")
	TObjectPtr<UInputAction> RecallAction = nullptr;

	// ------------------------------------------------------------------
	// Blueprint helpers
	// ------------------------------------------------------------------

	/** Nearest AVehiclePawn without a seated driver within the enter range (horizontal
	 *  EnterRangeHorizontalCm + vertical EnterRangeVerticalCm), null otherwise. */
	UFUNCTION(BlueprintPure, Category = "Character|Interaction")
	AVehiclePawn* FindNearestVehicle() const;

	/** Softlock insurance: instantly seat the player into the nearest free rover in the level,
	 *  ignoring the enter range (R key, or a repeated F press while the recall hint is up). */
	UFUNCTION(BlueprintCallable, Category = "Character|Interaction")
	void RecallToNearestVehicle();

	/** Zeroes the cached WASD axes: stale axis state must not leak into the next on-foot cycle
	 *  after the driver seats into the rover (AVehiclePawn::EnterVehicle calls this). */
	void ClearCachedMoveInput();

	/** Remove the runtime mapping context from the local player subsystem (mirrors
	 *  ApplyDefaultMappingContext; called when the driver seats into the rover). */
	void RemoveDefaultMappingContext();

private:
	// ------------------------------------------------------------------
	// Game thread helpers
	// ------------------------------------------------------------------

	/** Refresh NearbyVehicle and draw the enter hint above the rover while in range; with a
	 *  free rover elsewhere in the level, draw the "Press [R] to Recall to Vehicle" hint. */
	void UpdateVehicleInteraction();

	/** Nearest AVehiclePawn without a seated driver in the WHOLE level (range-unchecked):
	 *  the recall target of the softlock insurance. */
	AVehiclePawn* FindNearestVehicleAnywhere() const;

	/** Register the mapping context on the local player when possessed (game-only input mode). */
	void ApplyDefaultMappingContext();

	/** Build a runtime keyboard mapping for any unassigned input assets (demo fallback). */
	void CreateRuntimeInputFallback();

	void BindInputActions(UEnhancedInputComponent* EnhancedInputComponent);

	// ------------------------------------------------------------------
	// Enhanced Input handlers
	// ------------------------------------------------------------------

	void OnMoveForwardTriggered(const FInputActionValue& Value);
	void OnMoveForwardCompleted(const FInputActionValue& Value);
	void OnMoveRightTriggered(const FInputActionValue& Value);
	void OnMoveRightCompleted(const FInputActionValue& Value);
	void OnLookTriggered(const FInputActionValue& Value);
	void OnJumpStarted(const FInputActionValue& Value);
	void OnJumpCompleted(const FInputActionValue& Value);
	void OnInteractStarted(const FInputActionValue& Value);
	void OnRecallStarted(const FInputActionValue& Value);

	/** Cached WASD axes: X = right (-1..1), Y = forward (-1..1). Applied relative to the control
	 *  (camera) yaw in Tick. */
	FVector2D MovementInputVector = FVector2D::ZeroVector;
};