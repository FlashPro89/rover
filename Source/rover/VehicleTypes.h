// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "VehicleTypes.generated.h"

/**
 * Shape used for the suspension ground query (Shape Sweep instead of a single line trace
 * to prevent micro-explosions on curbs, logs and rocks).
 */
UENUM(BlueprintType)
enum class EWheelSweepShape : uint8
{
	/** Sphere sweep - cheapest option, good for quick tests. */
	Sphere,

	/** Capsule sweep aligned with the wheel spin axis (lateral axis) - covers the tire footprint. */
	Capsule
};

/**
 * Virtual swing-arm layout of the tire-mesh arc (UVehicleWheelData::ArmLayout). Purely visual:
 * the physical suspension stays a straight vertical strut regardless of the layout.
 */
UENUM(BlueprintType)
enum class EWheelArmLayout : uint8
{
	/** Longitudinal arm: hinge axis runs ACROSS the axle (parallel to Y), the arc shifts the
	 *  tire mesh along the chassis X. SwingArmArcMaxForwardCm sign: + = hinge AHEAD of the wheel
	 *  (hub drifts toward the nose under compression), - = hinge BEHIND (hub drifts aft). */
	Longitudinal,

	/** Transverse arm (wishbone-like): hinge axis runs ALONG the chassis X, the arc shifts the
	 *  tire mesh across the chassis Y. SwingArmArcMaxForwardCm sign: + = hinge on the chassis
	 *  centerline side (hub drifts inboard under compression), - = hinge outboard. The
	 *  inboard/outboard direction mirrors automatically between the axle sides. */
	Transverse
};

/** Read-only snapshot of a single wheel state, safe to poll from Blueprints / debug HUD. */
USTRUCT(BlueprintType)
struct FVehicleWheelTelemetry
{
	GENERATED_BODY()

	/** True when the sweep found ground under the wheel. */
	UPROPERTY(BlueprintReadOnly, Category = "Vehicle|Wheel")
	bool bIsGrounded = false;

	/** Current suspension compression normalized to 0..1 of the travel length. */
	UPROPERTY(BlueprintReadOnly, Category = "Vehicle|Wheel")
	float Compression01 = 0.f;

	/** Current distance between the hardpoint and the wheel center, cm. */
	UPROPERTY(BlueprintReadOnly, Category = "Vehicle|Wheel")
	float SuspensionLengthCm = 0.f;

	/** Vertical (suspension) load carried by this wheel, Newtons. */
	UPROPERTY(BlueprintReadOnly, Category = "Vehicle|Wheel")
	float NormalLoadN = 0.f;

	/** Wheel spin angular velocity, radians per second. */
	UPROPERTY(BlueprintReadOnly, Category = "Vehicle|Wheel")
	float WheelAngularVelocity = 0.f;

	/** Current steer angle of the wheel, degrees. */
	UPROPERTY(BlueprintReadOnly, Category = "Vehicle|Wheel")
	float SteerAngleDeg = 0.f;

	/** Friction multiplier sampled from the physical material under the contact patch. */
	UPROPERTY(BlueprintReadOnly, Category = "Vehicle|Wheel")
	float SurfaceFriction = 1.f;

	/** Rolling resistance multiplier sampled from the physical material under the contact patch. */
	UPROPERTY(BlueprintReadOnly, Category = "Vehicle|Wheel")
	float RollingResistance = 1.f;

	/** Signed longitudinal slip of the contact patch (wheel spin - rolling speed), rad/s.
	 *  ~0 while the tire sticks to the ground; large during wheelspin / brake lock-up. */
	UPROPERTY(BlueprintReadOnly, Category = "Vehicle|Wheel")
	float SlipRadPerS = 0.f;

	/** True when the tire demand saturated the friction circle (sliding contact regime). */
	UPROPERTY(BlueprintReadOnly, Category = "Vehicle|Wheel")
	bool bIsSliding = false;
};
