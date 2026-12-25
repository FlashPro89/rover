// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h" // UDataAsset + UPrimaryDataAsset (UE5)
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

	/** Enable the simplified automatic gearbox. NOTE: there is NO manual shift API in this
	 *  build - disabling it simply holds the current gear (only the R <-> D direction logic
	 *  keeps running). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Gearbox")
	bool bAutoGearbox = true;

	/** Shift up above this RPM (automatic gearbox). Engine RPM is DERIVED from wheel speed
	 *  (omega * gear * final * low range), so this threshold locks a shift SPEED per gear:
	 *  3200 RPM reaches ~45 km/h in 1st (3.8 x 4.4, 62 cm wheels) -> 2nd, ~71 in 2nd -> 3rd,
	 *  ~106 in 3rd -> 4th, ~148 in 4th -> 5th. Keep ShiftDownRPM below the post-upshift RPM
	 *  (ShiftUpRPM x 2.4/3.8 = 0.63 is the worst ratio step) or the box hunts between gears. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Gearbox",
			  meta = (ClampMin = "0", UIMin = "2000", UIMax = "10000"))
	float ShiftUpRPM = 3200.f;

	/** Shift down below this RPM (automatic gearbox). 1800 stays clear of the 1 -> 2 upshift
	 *  floor (3200 x 2.4/3.8 = 2022 RPM), so a fresh upshift cannot immediately downshift back. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Gearbox",
			  meta = (ClampMin = "0", UIMin = "500", UIMax = "5000"))
	float ShiftDownRPM = 1800.f;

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
	float RestLengthCm = 50.f;

	/** Available bump travel measured from the rest position, cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Suspension",
			  meta = (ClampMin = "1", UIMin = "5", UIMax = "80", Units = "cm"))
	float TravelLengthCm = 35.f;

	/** Hooke spring rate, Newtons per cm of compression (F = -k * compression). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Suspension",
			  meta = (ClampMin = "1", UIMin = "100", UIMax = "20000"))
	float SpringRateNPerCm = 700.f;

	/** Damper rate, Newtons per cm/s of compression velocity (F = -c * velocity). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Suspension",
			  meta = (ClampMin = "0", UIMin = "10", UIMax = "5000"))
	float DamperRateNPerCmPerS = 70.f;

	/** Extra spring rate engaged beyond the bump/rebound limits, Newtons per cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Suspension",
			  meta = (ClampMin = "0", UIMin = "50", UIMax = "100000"))
	float BumpStopStiffnessNPerCm = 200.f;

	// ------------------------------------------------------------------
	// Sweep / tire
	// ------------------------------------------------------------------

	/** Sweep shape used for the ground query. Capsule covers the tire footprint. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Sweep")
	EWheelSweepShape SweepShape = EWheelSweepShape::Capsule;

	/** Sweep FOOTPRINT radius (sphere radius / capsule radius), cm: roughly the tire cross-section
	 *  radius, NOT the rolling radius. The wheel center is kept WheelRadiusCm above the contact;
	 *  this shape only widens the ground query for smooth curb / log roll-over. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Sweep",
			  meta = (ClampMin = "1", UIMin = "5", UIMax = "120", Units = "cm"))
	float SweepRadiusCm = 62.f;

	/** Capsule half height along the wheel spin axis, cm. Ignored by the sphere shape. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Sweep",
			  meta = (ClampMin = "0", UIMin = "2", UIMax = "100", Units = "cm"))
	float CapsuleHalfHeightCm = 62.f;

	/** Rolling radius of the tire, cm. Converts torque/speed (drive force, ABS capacity, wheel spin)
	 *  AND defines the suspension geometry: the wheel center is kept exactly this radius above the
	 *  ground contact, so it must match the actual visual tire mesh radius. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "1", UIMin = "20", UIMax = "120", Units = "cm"))
	float WheelRadiusCm = 62.f;

	/** Wheel spin inertia, kg*m^2. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "0.01", UIMin = "0.5", UIMax = "20"))
	float WheelInertia = 1.5f;

	/** Baseline rolling resistance coefficient (multiplied by the surface value from the physical material). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "0.2"))
	float RollingResistanceCoeff = 0.015f;

	/** Longitudinal grip multiplier (traction AND braking, incl. the ABS friction-torque cap):
	 *  scales the surface mu of the longitudinal force budget. 1 = stock grip from the physical
	 *  material; < 1 = slippery drive wheels, > 1 = hooked up. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "0.1", ClampMax = "3.0"))
	float LongitudinalGripScale = 1.0f;

	/** Small-slip STICK ZONE boundary, cm/s: how far the rim speed (WheelAngularVelocity *
	 *  WheelRadiusCm) may differ from the ground speed (SpeedAlongRollCmS) while the implicit
	 *  ground-reaction hold force pins the wheel spin onto the rolling speed (true 1-to-1
	 *  rolling, no launch overspin). Inside the zone breakaway into honest wheelspin happens
	 *  only when the traction demand exceeds the mu * load limit; beyond the zone the contact
	 *  patch saturates into kinetic sliding friction against the slip direction. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "1", UIMin = "20", UIMax = "300", Units = "cm/s"))
	float StickSlipThresholdCmPerS = 120.f;

	/** Lateral grip multiplier (side force AND the static stick-anchor breakaway ceiling):
	 *  scales the surface mu of the lateral force budget. 1 = stock grip from the physical
	 *  material; < 1 = drifty sideways, > 1 = on rails. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "0.1", ClampMax = "3.0"))
	float LateralGripScale = 1.0f;

	/** Lateral slip speed (cm/s) at which the lateral tire force saturates at the traction limit.
	 *  Lower = grippier / more aggressive lateral damping; higher = slidey. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "10", UIMin = "30", UIMax = "300", Units = "cm/s"))
	float LateralGripSpeedCmPerS = 100.f;

	/** Lateral stick anchor (static tread grip): engages while the wheel is grounded, loaded and
	 *  the TOTAL chassis speed stays below this threshold, cm/s. Below it a soft tread brush
	 *  spring supplies the static friction force (a pure damper cannot hold a rover parked
	 *  across a slope); above it the anchor chases the contact point and the pure viscous model
	 *  runs. The stick force fades out across the fixed 40 cm/s band above the threshold. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "10", UIMin = "20", UIMax = "200", Units = "cm/s"))
	float LateralStickSpeedCmPerS = 60.f;

	/** Lateral stick brush spring (tread shear stiffness), N per cm of anchor deflection. Soft
	 *  on purpose: with the per-wheel sprung mass (~375 kg) omega*dt ~ 0.15 at the fixed 1/60 s
	 *  async step - far inside the explicit stability bound, so a parked rover cannot vibrate.
	 *  Clamped at runtime by the same dt-aware limit as the suspension spring. 0 = static hold
	 *  off (viscous damping only: the rover creeps sideways on slopes again). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "0", UIMin = "50", UIMax = "2000"))
	float StickStiffnessNPerCm = 300.f;

	/** Lateral stick brush damper, N per cm/s of lateral contact speed: kills the residual creep
	 *  velocity inside the anchor. Clamped at runtime by the same dt-aware limit as the
	 *  suspension damper (c * dt / m < 2). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "0", UIMin = "5", UIMax = "500"))
	float StickDampingNPerCmPerS = 40.f;

	/** Optional curve mapping the surface friction to a rolling resistance multiplier. Fallback: constant 1. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire")
	TObjectPtr<UCurveFloat> RollingResistanceCurve = nullptr;

	/** Simple ABS: while the wheel rolls on the ground, cap the SERVICE brake at a fraction of
	 *  the available grip (BrakeABSGripUsage) so the contact patch stays unsaturated and the
	 *  tire keeps rolling with the ground (no visible lock-up slide). The handbrake and the
	 *  automatic brake hold bypass the cap: they lock the wheel by design. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire")
	bool bServiceBrakeABS = true;

	/** Fraction of the friction torque capacity (mu * load * rolling radius) the ABS-capped
	 *  service brake may use. 0.9 decelerates just below the traction limit (stick regime). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "0.1", ClampMax = "1", UIMin = "0.5", UIMax = "1"))
	float BrakeABSGripUsage = 0.9f;

	/** Free-spin ceiling for a wheel with NO ground reaction (airborne or unloaded contact), RPM.
	 *  With the throttle held in the air the drive torque would otherwise accelerate the spin
	 *  without bound: the powertrain clamps its RPM display at MaxRPM, the wheel omega itself
	 *  does not. The cap pins the spin at the engine-redline equivalent through the drivetrain,
	 *  like a rev limiter (default = 6500 engine RPM / (0.9 top gear * 4.4 final drive) ~ 1650
	 *  wheel RPM). 0 = uncapped (not recommended). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Tire",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "5000", Units = "RPM"))
	float MaxFreeSpinWheelRPM = 1650.f;

	// ------------------------------------------------------------------
	// Visual swing arm
	// ------------------------------------------------------------------

	/** Tire-mesh arc excursion magnitude, cm, reached exactly at full compression (the excursion
	 *  saturates with the designed travel - no asin() runaway inside the bump-stop zone - and the
	 *  bound is data-independent, so no arm/travel combination can fling the mesh away). The SIGN
	 *  selects the hinge side per ArmLayout:
	 *   - Longitudinal: + = hinge AHEAD of the wheel (the hub drifts toward the nose under
	 *     compression, trailing-arm look), - = hinge BEHIND (hub drifts aft, leading-arm look).
	 *   - Transverse: + = hinge on the CHASSIS CENTERLINE side (the hub drifts inboard under
	 *     compression), - = hinge outboard (hub drifts toward the track edge). The inboard
	 *     direction mirrors automatically between the axle sides (left wheels sit at -Y, right
	 *     at +Y).
	 *  0 disables the arc entirely (pure vertical strut + camber tilt). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Visual",
			  meta = (ClampMin = "-20", UIMin = "-20", UIMax = "20", Units = "cm"))
	float SwingArmArcMaxForwardCm = 4.f;

	/** Virtual swing-arm layout: which plane the tire-mesh arc moves in. Longitudinal = the arm
	 *  lies along the chassis (hinge axis across the axle), the arc shifts the mesh along X for
	 *  both sides. Transverse = the arm lies across the chassis (hinge axis along X, wishbone
	 *  look), the arc shifts the mesh across Y and mirrors between the left/right wheels. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Visual")
	EWheelArmLayout ArmLayout = EWheelArmLayout::Longitudinal;

	/** Camber (roll) angle applied at full compression, degrees. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Wheel|Visual",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "30", Units = "deg"))
	float CamberAtFullTravelDeg = 8.f;
};

/**
 * Designer-facing CHASE CAMERA tuning for AVehiclePawn (3rd person orbit camera).
 * All angles are in degrees, lengths in cm.
 */
UCLASS(BlueprintType)
class ROVER_API UVehicleCameraData : public UDataAsset
{
	GENERATED_BODY()

public:
	// ------------------------------------------------------------------
	// Chase camera boom
	// ------------------------------------------------------------------

	/** Spring arm length of the chase camera boom, cm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Camera",
			  meta = (ClampMin = "50", UIMin = "100", UIMax = "2000", Units = "cm"))
	float TargetArmLengthCm = 800.f;

	// ------------------------------------------------------------------
	// Orbit
	// ------------------------------------------------------------------

	/** Lower orbit pitch limit, deg (negative = the camera rises above the rover looking down). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Camera",
			  meta = (ClampMin = "-89", ClampMax = "0", UIMin = "-89", UIMax = "0", Units = "deg"))
	float MinPitchDeg = -70.f;

	/** Upper orbit pitch limit, deg (positive = the camera drops below the horizon looking up). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Camera",
			  meta = (ClampMin = "0", ClampMax = "89", UIMin = "0", UIMax = "89", Units = "deg"))
	float MaxPitchDeg = 20.f;

	/** Overall look sensitivity multiplier for mouse and gamepad, 1 = default. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Camera",
			  meta = (ClampMin = "0.01", UIMin = "0.1", UIMax = "3"))
	float Sensitivity = 1.0f;

	// ------------------------------------------------------------------
	// Auto-return
	// ------------------------------------------------------------------

	/** Seconds without look input before the orbit starts returning to the default view. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Camera",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "10"))
	float ReturnDelaySec = 1.8f;

	/** FMath::FInterpTo speed of the auto-return, 1/s. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Camera",
			  meta = (ClampMin = "0.1", UIMin = "0.5", UIMax = "10"))
	float ReturnInterpSpeed = 3.0f;
};

/**
 * Designer-facing WATER (boat hull) tuning for UVehicleBuoyancyComponent.
 *
 * The sealed rover hull floats like a boat: an array of chassis-local PONTOON sampling points
 * around the keel each contribute their share of the total displaced volume (Archimedes lift
 * along the water-zone surface normal), plus hydrodynamic drag against the zone flow velocity
 * and the spinning-wheel paddle thrust.
 * Units are "designer friendly": volumes in m^3, lengths in cm.
 */
UCLASS(BlueprintType)
class ROVER_API UVehicleBuoyancyData : public UPrimaryDataAsset
{
	GENERATED_BODY()

public:
	UVehicleBuoyancyData();

	/** Hull pontoon sampling points, chassis-local cm. Default: 8 points around the keel
	 *  (X = +/-240, +/-80; Y = +/-110; Z = -35). More points = smoother hull contact. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Buoyancy")
	TArray<FVector> PontoonLocalOffsets;

	/** Buoyancy sampling radius of one pontoon, cm. The submerged fraction of a pontoon is
	 *  DepthCm / (2 x PontoonRadiusCm), clamped to 0..1 (full immersion at one diameter). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Buoyancy",
			  meta = (ClampMin = "1", UIMin = "10", UIMax = "150", Units = "cm"))
	float PontoonRadiusCm = 45.f;

	/** Total displaced volume of the sealed boat hull, m^3: with water at 1000 kg/m^3 the hull
	 *  displaces 5.2 t of water - confidently above the ~3.2 t rover mass (never sinks). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Buoyancy",
			  meta = (ClampMin = "0.01", UIMin = "0.5", UIMax = "30"))
	float TotalDisplacedVolumeM3 = 5.2f;

	/** Ceiling for the SUMMED Archimedes lift of ALL pontoons, in multiples of the vehicle
	 *  weight: while deeply submerged the hull can never push harder than this fraction, so a
	 *  dive-in from the shore rises back to the waterline smoothly instead of catapulting the
	 *  rover out of the water. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Buoyancy",
			  meta = (ClampMin = "1", ClampMax = "5", UIMin = "1", UIMax = "3"))
	float MaxBuoyancyLiftWeightFactor = 1.8f;

	/** Linear hydrodynamic drag, 1/s: F = -drag x submerged_water_mass x v_relative_to_flow,
	 *  integrated IMPLICITLY (the force is divided by 1 + drag x m_water x dt / m_chassis):
	 *  the per-step velocity change v / (1 + ...) can never cross zero, so the first water
	 *  contact at speed brakes hard without kicking the rover backward. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Buoyancy|Drag",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "20"))
	float WaterLinearDrag = 1.8f;

	/** Vertical (world Z) water damping scale: multiplies the base per-pontoon damping
	 *  coefficient (1200 N per m/s of vertical slip at scale 1) of the flat-bottom water
	 *  entry. The weak base integrates IMPLICITLY (force divided by 1 + c x dt / m_hull) -
	 *  unconditionally stable at the fixed async step, it can never reverse the vertical
	 *  velocity within one tick - yet keeps enough energy for a shore dive-in to nose deep
	 *  under and settle after 1-2 heavy oscillations on the waterline (no honey effect).
	 *  Below ~0.3 the hull bounces like a cork, above ~3 the old dead-plunge feel returns. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Buoyancy|Drag",
			  meta = (ClampMin = "0.1", ClampMax = "5.0"))
	float WaterVerticalDampingScale = 1.0f;

	/** Angular hydrodynamic drag, 1/s: T = -drag x entrained_water_inertia x omega, integrated
	 *  IMPLICITLY (the torque is divided by 1 + drag x dt): the damper can never reverse the
	 *  hull spin within one fixed step - no explicit dt-cap needed. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Buoyancy|Drag",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "20"))
	float WaterAngularDrag = 2.5f;

	/** Paddle thrust multiplier of the spinning wheels: 0 disables the wheel-paddle effect. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Buoyancy|Paddle",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "10"))
	float WheelPaddleThrustScale = 1.0f;

	/** Physical ceiling of the paddle thrust of ONE wheel, Newtons (applied both ways). The
	 *  default 1200 N x 8 wheels ~ 9.6 kN total drives the ~3.2 t rover on water to a
	 *  realistic 10-14 km/h against the hull drag - full throttle afloat can no longer fire
	 *  the vehicle out of the river like a torpedo (the raw slip-linear model peaked at
	 *  several kN per wheel with no bound at all). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Buoyancy|Paddle",
			  meta = (ClampMin = "0", UIMin = "0", UIMax = "5000", Units = "N"))
	float MaxPaddleForcePerWheelN = 1200.f;
};
