// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "VehicleTypes.h"
#include "VehicleConfigData.generated.h"

class UCurveFloat;

/**
 * Designer-facing ENGINE tuning for UVehiclePowertrainComponent.
 * All units are "designer friendly": torques in N*m, speed in RPM.
 * The component converts them to UE5 native units internally (torque * 10000)
 * before handing anything to the physics body.
 */
UCLASS(BlueprintType)
class ROVER_API UVehicleEngineData : public UDataAsset
{
	GENERATED_BODY()

public:
	// ------------------------------------------------------------------
	// Engine
	// ------------------------------------------------------------------

	/** Idle engine speed, RPM. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Engine",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "2000"))
	float IdleRPM = 800.f;

	/** Redline engine speed, RPM. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Engine",
			  meta = (ClampMin = "100", UIMin = "1000", UIMax = "10000"))
	float MaxRPM = 6500.f;

	/** RPM smoothing rate used by FMath::FInterpTo when deriving engine speed from the wheels. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Engine",
			  meta = (ClampMin = "0.1", UIMin = "1", UIMax = "30"))
	float RPMInterpolationSpeed = 6.f;

	/** Engine torque curve: X = RPM, Y = torque in N*m. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Engine")
	TObjectPtr<UCurveFloat> TorqueCurve = nullptr;

	/** Engine braking torque at closed throttle, N*m (scaled by RPM inside the component). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Engine",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "500"))
	float EngineBrakingTorqueNm = 80.f;

	/** How fast the smoothed throttle chases the raw input (FMath::FInterpTo speed). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Engine",
			  meta = (ClampMin = "0.1", UIMin = "1", UIMax = "30"))
	float ThrottleResponseSpeed = 12.f;
};

/**
 * Designer-facing TRANSMISSION tuning (gearbox + transfer case) for UVehiclePowertrainComponent.
 */
UCLASS(BlueprintType)
class ROVER_API UVehicleTransmissionData : public UDataAsset
{
	GENERATED_BODY()

public:
	UVehicleTransmissionData();

	// ------------------------------------------------------------------
	// Gearbox
	// ------------------------------------------------------------------

	/** Forward gear ratios, first gear first (index 0 == gear 1). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Gearbox",
			  meta = (ClampMin = "0.01", UIMin = "0.5", UIMax = "8"))
	TArray<float> GearRatios;

	/** Reverse gear ratio (positive value; direction is inverted inside the component). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Gearbox",
			  meta = (ClampMin = "0.01", UIMin = "0.5", UIMax = "8"))
	float ReverseGearRatio = 3.2f;

	/** Enable the simplified automatic gearbox (manual API still works when disabled). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Gearbox")
	bool bAutoGearbox = true;

	/** Shift up above this RPM (automatic gearbox). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Gearbox",
			  meta = (ClampMin = "0", UIMin = "2000", UIMax = "10000"))
	float ShiftUpRPM = 5400.f;

	/** Shift down below this RPM (automatic gearbox). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Gearbox",
			  meta = (ClampMin = "0", UIMin = "500", UIMax = "5000"))
	float ShiftDownRPM = 1900.f;

	/** Minimal pause between automatic shifts, seconds. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Gearbox",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "3"))
	float ShiftCooldown = 0.6f;

	// ------------------------------------------------------------------
	// Final drive & transfer case
	// ------------------------------------------------------------------

	/** Final drive (differential) ratio. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|TransferCase",
			  meta = (ClampMin = "0.1", UIMin = "1", UIMax = "10"))
	float FinalDriveRatio = 4.4f;

	/** LOW range multiplier applied on top of the final drive when the transfer case is in LOW. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|TransferCase",
			  meta = (ClampMin = "1", UIMin = "1", UIMax = "5"))
	float LowRangeMultiplier = 2.7f;

	/** Drivetrain efficiency, 0..1 (multiplies the transmitted torque). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|TransferCase",
			  meta = (ClampMin = "0.1", ClampMax = "1", UIMin = "0.5", UIMax = "1"))
	float DrivetrainEfficiency = 0.85f;
};

/**
 * Designer-facing tuning for a single UVehicleWheelComponent
 * (suspension, sweep shape, tire model and visual swing-arm).
 *
 * All units are "designer friendly": spring/damper rates in N/cm, torques in N*m,
 * lengths in cm, angles in degrees. The wheel component converts them to UE5 native
 * units internally (force * 100, torque * 10000) before applying them to the body.
 */
UCLASS(BlueprintType)
class ROVER_API UVehicleWheelData : public UDataAsset
{
	GENERATED_BODY()

public:
	// ------------------------------------------------------------------
	// Suspension
	// ------------------------------------------------------------------

	/** Distance between the hardpoint and the wheel center at full droop, cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Suspension",
			  meta = (ClampMin = "1", UIMin = "10", UIMax = "150", Units = "cm"))
	float RestLengthCm = 40.f;

	/** Available bump travel measured from the rest position, cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Suspension",
			  meta = (ClampMin = "1", UIMin = "5", UIMax = "80", Units = "cm"))
	float TravelLengthCm = 24.f;

	/** Hooke spring rate, Newtons per cm of compression (F = -k * compression). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Suspension",
			  meta = (ClampMin = "1", UIMin = "500", UIMax = "20000"))
	float SpringRateNPerCm = 4000.f;

	/** Damper rate, Newtons per cm/s of compression velocity (F = -c * velocity). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Suspension",
			  meta = (ClampMin = "0", UIMin = "50", UIMax = "5000"))
	float DamperRateNPerCmPerS = 400.f;

	/** Extra spring rate engaged beyond the bump/rebound limits, Newtons per cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Suspension",
			  meta = (ClampMin = "0", UIMin = "5000", UIMax = "100000"))
	float BumpStopStiffnessNPerCm = 30000.f;

	// ------------------------------------------------------------------
	// Sweep / tire
	// ------------------------------------------------------------------

	/** Sweep shape used for the ground query. Capsule covers the tire footprint. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Sweep")
	EWheelSweepShape SweepShape = EWheelSweepShape::Capsule;

	/** Sweep shape radius (sphere radius / capsule radius), cm. Roughly the tire cross-section radius. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Sweep",
			  meta = (ClampMin = "1", UIMin = "5", UIMax = "60", Units = "cm"))
	float SweepRadiusCm = 16.f;

	/** Capsule half height along the wheel spin axis, cm. Ignored by the sphere shape. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Sweep",
			  meta = (ClampMin = "0", UIMin = "2", UIMax = "40", Units = "cm"))
	float CapsuleHalfHeightCm = 10.f;

	/** Rolling radius of the tire used to convert torque/speed, cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "1", UIMin = "20", UIMax = "100", Units = "cm"))
	float WheelRadiusCm = 40.f;

	/** Wheel spin inertia, kg*m^2. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "0.01", UIMin = "0.5", UIMax = "20"))
	float WheelInertia = 1.5f;

	/** Baseline rolling resistance coefficient (multiplied by the surface value from the physical material). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "0.2"))
	float RollingResistanceCoeff = 0.015f;

	/** Lateral slip speed (cm/s) at which the lateral tire force saturates at the traction limit.
	 *  Lower = grippier / more aggressive lateral damping; higher = slidey. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "10", UIMin = "30", UIMax = "300", Units = "cm/s"))
	float LateralGripSpeedCmPerS = 100.f;

	/** Optional curve mapping the surface friction to a rolling resistance multiplier. Fallback: constant 1. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire")
	TObjectPtr<UCurveFloat> RollingResistanceCurve = nullptr;

	// ------------------------------------------------------------------
	// Visual swing arm
	// ------------------------------------------------------------------

	/** Virtual swing arm length used to arc the tire mesh while the suspension moves, cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Visual",
			  meta = (ClampMin = "1", UIMin = "20", UIMax = "200", Units = "cm"))
	float SwingArmLengthCm = 45.f;

	/** Camber (roll) angle applied at full compression, degrees. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Visual",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "30", Units = "deg"))
	float CamberAtFullTravelDeg = 8.f;
};
