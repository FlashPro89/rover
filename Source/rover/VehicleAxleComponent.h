// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "VehicleAxleComponent.generated.h"

class UStaticMesh;
class UVehicleWheelComponent;
class UVehicleWheelData;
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
	// Shared wheel configuration (symmetric: pushed to BOTH wheels in BeginPlay)
	// ------------------------------------------------------------------

	/** Wheel / tire / suspension tuning asset for BOTH wheels of this axle (null = shared safe defaults). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle")
	TObjectPtr<UVehicleWheelData> WheelData = nullptr;

	/** Visual tire mesh for BOTH wheels of this axle (null = keep the wheel's Blueprint tire assignment). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle")
	TObjectPtr<UStaticMesh> TireMeshOverride = nullptr;

	/**
	 * Yaw the RIGHT wheel's tire mesh 180 deg around its vertical axis: a single shared tire
	 * asset is modeled with its outward face to one side, so the right side would otherwise show
	 * the backface. Disable for a side-symmetric mesh.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Axle|Visual")
	bool bMirrorRightTireMesh = true;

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

	/**
	 * Normalized steer command for this frame, -1..1. Every steerable axle scales the SAME
	 * normalized command by its OWN MaxSteerAngleDeg, so multiple steerable axles always start,
	 * ramp and reach full lock SIMULTANEOUSLY (synchronized multi-axle steering) while each axle
	 * still respects its individual limit. WheelBaseCm is THIS axle's effective distance to the
	 * turn-center anchor: it scales the left/right Ackermann split to the axle's real geometry.
	 */
	void SetSteerAngleNormalized(float NormalizedCommand, float WheelBaseCm);

	/** Drive torque command for this frame, N*m per wheel. */
	void SetDriveTorque(float TorquePerWheelNm);

	/** Service brake torque command for this frame, N*m per wheel (ABS-capped per wheel). */
	void SetBrakeTorque(float TorquePerWheelNm);

	/** Handbrake / auto-hold torque command for this frame, N*m per wheel (never ABS-capped:
	 *  these brakes lock the wheels by design). */
	void SetHandbrakeTorque(float TorquePerWheelNm);

	/** Tuned safety cap for the spring / bump-stop force of both wheels, Newtons (0 = uncapped).
	 *  SimulateAxle combines it with the hard numerical ceiling (HardVerticalForceCapN). */
	void SetMaxSuspensionForceN(float Newtons);

	/** Alt+Tab / hitch recovery: zero the damper velocity of both wheels for the current frame
	 *  (previous compression := current compression). Physics thread only, called by
	 *  AVehiclePawn::CustomPhysics when the incoming substep delta is pathological. */
	void ResetDamperState();

	/** Per-wheel sprung mass share (chassis mass / total wheels), kg. Pushed by AVehiclePawn::BeginPlay
	 *  and forwarded to both wheels for the dt-aware spring / damper stability clamps. */
	void SetSprungMassPerWheelKg(float Kilograms);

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

	/** Physics substep: wheels (spring/damper/tire) + AxleDependency coupling + diff-lock coupling.
	 *  Receives the RAW solver delta: the wheels clamp it internally for the compression-velocity
	 *  math and apply their dt-aware spring / damper stability clamps against the real solver
	 *  step; a pathological frame (pause / Alt+Tab, dt > 0.1 s or ~zero) zeroes the damper
	 *  velocity for that frame. Also enforces the hard per-wheel vertical-force ceiling
	 *  (3.5 g of the chassis weight share) on the suspension AND the AxleDependency transfer. */
	void SimulateAxle(float DeltaTime, FBodyInstance* ChassisBody);

protected:
	virtual void BeginPlay() override;

#if WITH_EDITOR
	virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
#endif

private:
	/** Place the wheel hardpoints at +/- TrackWidthCm/2 (spawn, BeginPlay and track edits). */
	void PlaceWheels();

	/** Push WheelData / TireMeshOverride into both wheels (runtime BeginPlay only, never in editor hooks). */
	void ApplySharedWheelConfiguration();

	bool bDrawTelemetry = false;

	/** Tuned spring / bump-stop ceiling pushed by AVehiclePawn::BeginPlay, Newtons per wheel
	 *  (0 = uncapped). Combined with HardVerticalForceCapN in SimulateAxle. */
	float TunedMaxSuspensionForceN = 0.f;

	/** Hard numerical-stability ceiling on ONE wheel's total vertical force (spring + damper +
	 *  bump stop), Newtons: 3.5 g of the chassis weight share (= 3.5 * ChassisMassKg * 980 /
	 *  TotalWheels in native kg*cm/s^2). Never tunable, keeps extreme impacts numerically
	 *  stable. Computed in BeginPlay (ComputeHardForceCap). */
	float HardVerticalForceCapN = 0.f;

	/** Compute the hard per-wheel vertical-force ceiling from AVehiclePawn::ChassisMassKg and
	 *  the total wheel count (BeginPlay, game thread). */
	void ComputeHardForceCap();

	/** Effective per-wheel vertical-force ceiling: min(tuned cap, hard numerical cap). */
	float ComputeEffectiveSuspensionCapN() const;

	/** AxleDependency force transfer (anti-roll bar / solid beam) between the two wheels, clamped
	 *  to MaxForcePerWheelN (the same vertical-force ceiling as the suspension itself). */
	void ApplyCouplingForces(FBodyInstance* ChassisBody, float MaxForcePerWheelN);

	/** bAxleDiffLocked: blend the two wheel spin states toward each other. */
	void CoupleWheelSpeeds(float DeltaTime);

	void DrawDebugTelemetry() const;
};
