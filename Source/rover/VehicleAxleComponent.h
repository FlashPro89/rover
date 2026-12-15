// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "VehicleAxleComponent.generated.h"

class UVehicleWheelComponent;
struct FBodyInstance;
struct FPropertyChangedEvent;

/**
 * Groups a left/right UVehicleWheelComponent pair (fixed pair, created as default subobjects).
 *
 *  - AxleDependency: 0.0 = fully independent suspension,
 *    0.1-0.4 = independent with anti-roll bar force transfer,
 *    0.8-1.0 = solid axle beam behavior (shared compression / load).
 *  - Ackermann steering angle distribution (MaxSteerAngleDeg + AckermannFactor + WheelBaseCm).
 *  - Inter-wheel differential lock couples the left/right wheel spin states.
 *
 * Threading contract:
 *  - UpdateSuspensionSweeps(): game thread, called once per frame by AVehiclePawn.
 *  - SimulateAxle(): physics thread, called by AVehiclePawn::CustomPhysics per substep.
 */
UCLASS(ClassGroup = (Vehicle), meta = (BlueprintSpawnableComponent))
class ROVER_API UVehicleAxleComponent : public USceneComponent
{
	GENERATED_BODY()

public:
	UVehicleAxleComponent();

	// ------------------------------------------------------------------
	// Wheels (fixed pair)
	// ------------------------------------------------------------------

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Axle")
	TObjectPtr<UVehicleWheelComponent> LeftWheel = nullptr;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Axle")
	TObjectPtr<UVehicleWheelComponent> RightWheel = nullptr;

	// ------------------------------------------------------------------
	// Geometry
	// ------------------------------------------------------------------

	/** Distance between the left and right wheel hardpoints, cm (wheels are placed at +/- half of it). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Geometry",
			  meta = (ClampMin = "10", UIMin = "100", UIMax = "400", Units = "cm"))
	float TrackWidthCm = 160.f;

	// ------------------------------------------------------------------
	// Suspension coupling
	// ------------------------------------------------------------------

	/** 0 = fully independent, 0.1-0.4 = anti-roll bar transfer, 0.8-1.0 = solid axle beam. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Suspension",
			  meta = (ClampMin = "0", ClampMax = "1", UIMin = "0", UIMax = "1"))
	float AxleDependency = 0.2f;

	/** Anti-roll bar rate: force per cm of left/right compression difference, N/cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Suspension",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "20000"))
	float AntiRollBarStiffnessNPerCm = 1200.f;

	// ------------------------------------------------------------------
	// Steering
	// ------------------------------------------------------------------

	/** Max steer angle, degrees. 0 makes the axle non-steerable. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Steering",
			  meta = (ClampMin = "0", ClampMax = "60", UIMin = "0", UIMax = "60", Units = "deg"))
	float MaxSteerAngleDeg = 0.f;

	/** 0 = parallel steering, 1 = full Ackermann geometry. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Steering",
			  meta = (ClampMin = "0", ClampMax = "1", UIMin = "0", UIMax = "1"))
	float AckermannFactor = 0.6f;

	// ------------------------------------------------------------------
	// Drivetrain
	// ------------------------------------------------------------------

	/** Inter-wheel differential lock: couples the left/right wheel spin states. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Drivetrain")
	bool bAxleDiffLocked = false;

	/** This axle receives drive torque from the powertrain. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Drivetrain")
	bool bDriven = true;

	/** Handbrake locks this axle's wheels. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Drivetrain")
	bool bHandbrakeAxle = false;

	// ------------------------------------------------------------------
	// Runtime state
	// ------------------------------------------------------------------

	/** Steer angle currently applied, degrees. */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Axle|State")
	float SteerAngleDeg = 0.f;

	// ------------------------------------------------------------------
	// Commands / queries
	// ------------------------------------------------------------------

	/**
	 * Steer command for this frame, degrees. The angle is distributed to the left/right wheels
	 * using the Ackermann geometry (TrackWidthCm, WheelBaseCm, AckermannFactor).
	 */
	void SetSteerAngle(float Degrees, float WheelBaseCm);

	/** Drive torque command for this frame, N*m per wheel. */
	void SetDriveTorque(float TorquePerWheelNm);

	/** Brake torque command for this frame, N*m per wheel. */
	void SetBrakeTorque(float TorquePerWheelNm);

	/** Safety cap for the spring / bump-stop force of both wheels, Newtons (0 = uncapped). */
	void SetMaxSuspensionForceN(float Newtons);

	/** Average spin of both wheels, rad/s (the powertrain derives its RPM from this). */
	float GetAverageAngularVelocity() const;

	int32 GetGroundedWheelCount() const;
	bool IsSteerable() const
	{
		return MaxSteerAngleDeg > KINDA_SMALL_NUMBER;
	}
	bool IsDriven() const
	{
		return bDriven;
	}
	bool UsesHandbrake() const
	{
		return bHandbrakeAxle;
	}

	void SetTelemetryEnabled(bool bEnabled);

	// ------------------------------------------------------------------
	// Pipeline
	// ------------------------------------------------------------------

	/** Game thread: run the suspension sweep for both wheels. */
	void UpdateSuspensionSweeps();

	/** Physics substep: wheels (spring/damper/tire) + AxleDependency coupling + diff-lock coupling. */
	void SimulateAxle(float DeltaTime, FBodyInstance* ChassisBody);

protected:
	virtual void BeginPlay() override;

#if WITH_EDITOR
	virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
#endif

private:
	/** Place the wheel hardpoints at +/- TrackWidthCm/2 (spawn, BeginPlay and track edits). */
	void PlaceWheels();

	bool bDrawTelemetry = false;

	/** AxleDependency force transfer (anti-roll bar / solid beam) between the two wheels. */
	void ApplyCouplingForces(FBodyInstance* ChassisBody);

	/** bAxleDiffLocked: blend the two wheel spin states toward each other. */
	void CoupleWheelSpeeds(float DeltaTime);

	void DrawDebugTelemetry() const;
};
