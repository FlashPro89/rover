// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehicleWheelComponent.h"
#include "VehicleConfigData.h"
#include "VehiclePawn.h"
#include "VehiclePhysicsThread.h"

#include "Components/StaticMeshComponent.h"
#include "DrawDebugHelpers.h"
#include "Engine/Scene.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "UObject/Class.h"

namespace
{
// UE5 native unit conversions: 1 N = 100 kg*cm/s^2, 1 N*m = 10000 kg*cm^2/s^2.
constexpr float NewtonsToNative = 100.0f;
// Torque[N*m] -> force[N] at a radius in cm: F = T * 100 / R.
constexpr float NewtonMetersPerCmToNewtons = 100.0f;
// Force[N] -> torque[N*m] at a radius in cm: T = F * R / 100.
constexpr float NewtonsPerCmToNewtonMeters = 0.01f;
// SLIDE regime (saturated friction circle or rim slip beyond the stick band): loose
// kinetic-friction coupling binding the spin to the rolling speed; the surplus (wheelspin in
// mud, handbrake lock-up) survives as slip.
constexpr float RollingCouplingRate = 12.0f;
// Deadzone (cm/s) that smooths the brake direction sign around a standstill.
constexpr float BrakeSpeedDeadzoneCmPerS = 30.0f;
// Wheel RPM -> rad/s (2*PI/60): the airborne free-spin ceiling is tuned in RPM.
constexpr float WheelRPMToRadPerS = PI / 30.0f;
// Standstill spin killer: on a GROUNDED, LOADED wheel with NO throttle demand below this surface
// speed (cm/s) the wheel spin decays exponentially (rate, 1/s) instead of chasing the contact-
// velocity noise through the STICK snap, so the tires stop sawing the ground on a standing rover.
// The grounded + released-throttle gates are LOAD-BEARING: an airborne (or unloaded) wheel never
// sees a surface speed (SpeedAlongRollCmS stays 0), and under throttle a hanging wheel must keep
// accelerating toward the MaxFreeSpinWheelRPM rev limiter instead of decaying to rest mid-air.
constexpr float StandstillSpinKillSpeedCmPerS = 20.0f;
constexpr float StandstillSpinKillRate = 15.0f;
// Released-throttle deadzone (abs of the signed -1..1 command) for the standstill spin killer.
constexpr float StandstillSpinKillThrottleThreshold = 0.01f;
// Minimum torque (N*m) on ANY brake channel - the service brake (BrakeTorqueNm), or the axle's
// handbrake channel (HandbrakeTorqueNm, which merges the parking handbrake and the automatic
// brake hold) - that counts as "a brake is holding this wheel" for the braking / parking dead
// lock at the very end of SimulateSuspension.
constexpr float BrakeHoldTorqueNm = 0.01f;
// Lateral stick anchor (static tread grip): speed band (cm/s) ABOVE the rest threshold
// (UVehicleWheelData::LateralStickSpeedCmPerS) over which the stick brush force fades out into
// the pure viscous lateral tire model. No force step at the mode boundary - the switch cannot
// kick a rover that is creeping away or coming to a stop. 40 keeps the fade inside the default
// LateralGripSpeedCmPerS = 100 saturation speed.
constexpr float LateralStickBlendBandCmPerS = 40.0f;
// Lateral stick anchor: while OUT of rest mode the pinned anchor chases the contact point at
// this FInterpTo rate (1/s), so re-entry into rest never starts from a stale anchor position
// (the anchor is only READ in rest mode - this rate merely shapes the transition band).
constexpr float LateralStickAnchorChaseRate = 15.0f;
// Longitudinal stick anchor (static parking grip): contact speed (cm/s along the rolling axis)
// below which a BRAKED, grounded, loaded wheel pins the virtual tread imprint to the world.
// Deliberately tighter than the lateral rest band (60 cm/s): the parking hold must only engage
// once the rover has genuinely stopped along its rolling axis, never while it still visibly
// rolls to a stop.
constexpr float LongitudinalAnchorRestSpeedCmPerS = 15.0f;
// Brake channel engagement (N*m) that counts as "a brake is holding this wheel" for the parking
// anchor: the service brake (BrakeTorqueNm), or the axle's handbrake channel (HandbrakeTorqueNm,
// which merges the parking handbrake AND the automatic brake hold). Same semantics as
// BrakeHoldTorqueNm above, at the firmer 0.1 N*m floor of the parking-hold spec.
constexpr float LongitudinalAnchorBrakeTorqueNm = 0.1f;
// Signed throttle command magnitude (abs, -1..1) that frees the parking anchor: any real pedal
// press must release the hold instantly, before the powertrain even builds torque.
constexpr float LongitudinalAnchorThrottleThreshold = 0.02f;

// Damper blow-off limit (cm/s): clamps the damper velocity so that spawn / teleport spikes
// cannot inject a destructive force spike; at such speeds the bump stop dominates anyway.
constexpr float MaxDamperVelocityCmPerS = 1000.0f;
// Compression-velocity guard window: the division for the damper velocity is clamped into
// ~4 ms .. ~33 ms (pathological deltas are already neutralized by the one-shot damper freeze
// from UVehicleAxleComponent::ResetDamperState). The dt-aware
// stability clamps below use the clamped dt - their limits depend on the integration
// step, not on an unclamped one.
constexpr float MinSafeSubstepDeltaTime = 1.0f / 240.0f;
constexpr float MaxSafeSubstepDeltaTime = 1.0f / 30.0f;
// Numerical-stability margins of the explicit spring-damper at the CURRENT solver step dt:
// semi-implicit Euler integration stays bounded only while c * dt / m < 2 (damper) and
// w * dt < 2 (spring, w = sqrt(k / m)). The margins keep both products at <= 1.8.
constexpr float DamperStabilityMargin = 0.9f;
constexpr float SpringStabilityMargin = 0.9f;
// Debug geometry depth priority: SDPG_Foreground renders with the depth test disabled, so the
// telemetry lines / spheres stay visible through the chassis, terrain and obstacles.
constexpr uint8 DebugDrawDepthPriority = SDPG_Foreground;
} // namespace

UVehicleWheelComponent::UVehicleWheelComponent()
{
	// Physics runs inside the chassis substep; the component tick only refreshes the visuals.
	PrimaryComponentTick.bCanEverTick = true;
	// TG_PostUpdateWork: visuals + debug draw run at the very end of the game frame, after the
	// chassis mesh / camera are placed - the anchors always match the rendered transforms.
	PrimaryComponentTick.TickGroup = TG_PostUpdateWork;
	SetTickGroup(TG_PostUpdateWork);

	TireMesh = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("TireMesh"));
	TireMesh->SetupAttachment(this);
	TireMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	TireMesh->SetGenerateOverlapEvents(false);
	// Default full-droop rest pose; UpdateVisualTransform() keeps it in sync with the config.
	TireMesh->SetRelativeLocation(FVector(0.f, 0.f, -40.f));
}

// ---------------------------------------------------------------------------
// Commands (called by UVehicleAxleComponent / AVehiclePawn, game thread)
// ---------------------------------------------------------------------------

void UVehicleWheelComponent::SetAxleConfiguration(UVehicleWheelData* InWheelData, UStaticMesh* InTireMeshOverride,
	TEnumAsByte<ECollisionChannel> InSweepChannel, bool bInSweepComplex)
{
	// Unconditional assignment (null allowed): the axle is the single source of truth, so a null
	// asset must reset BOTH wheels to the shared transient defaults and keep the pair symmetric.
	// The sweep settings ride the same push: both sides always query the ground identically.
	WheelConfig = InWheelData;
	TireMeshOverride = InTireMeshOverride;
	SweepChannel = InSweepChannel;
	bSweepComplex = bInSweepComplex;

	// Apply the tire mesh right away so the first rendered frame already shows it.
	if (TireMesh && TireMeshOverride && TireMesh->GetStaticMesh() != TireMeshOverride)
	{
		TireMesh->SetStaticMesh(TireMeshOverride);
	}
}

void UVehicleWheelComponent::SetTireMeshMirrored(bool bMirrored)
{
	// Pure visual flag: UpdateVisualTransform folds it into the tire mesh rotation every tick.
	bTireMeshMirrored = bMirrored;
}

void UVehicleWheelComponent::SetSteerAngle(float Degrees)
{
	EnsureDefaultConfig();
	SteerAngleDeg = Degrees;
}

void UVehicleWheelComponent::SetDriveTorque(float NewtonMeters)
{
	EnsureDefaultConfig();
	DriveTorqueNm = NewtonMeters;
}

void UVehicleWheelComponent::SetBrakeTorque(float NewtonMeters)
{
	EnsureDefaultConfig();
	BrakeTorqueNm = FMath::Max(0.f, NewtonMeters);
}

void UVehicleWheelComponent::SetHandbrakeTorque(float NewtonMeters)
{
	EnsureDefaultConfig();
	// Uncapped by the service-brake ABS on purpose: the handbrake / auto-hold locks the wheel.
	HandbrakeTorqueNm = FMath::Max(0.f, NewtonMeters);
}

void UVehicleWheelComponent::SetThrottleCommand(float SignedThrottle)
{
	// POD snapshot (physics thread) consumed by the standstill spin killer gate: the decay may
	// only run while the throttle is RELEASED. An airborne wheel under throttle keeps spinning.
	ThrottleCommand = FMath::Clamp(SignedThrottle, -1.f, 1.f);
}

void UVehicleWheelComponent::SetAngularVelocity(float RadiansPerSecond)
{
	WheelAngularVelocity = RadiansPerSecond;
}

void UVehicleWheelComponent::SetSprungMassPerWheelKg(float Kilograms)
{
	// Only consumed by the numerical-stability clamps; clamped to a sane non-negative value.
	SprungMassKgPerWheel = FMath::Max(Kilograms, 0.f);
}

void UVehicleWheelComponent::SetChassisPhysicsContext(const FPhysicsActorHandle& InChassisHandle,
													  float InChassisMassKgFallback)
{
	// Game thread (BeginPlay): the async tick later reads these PODs without touching UObject
	// getters. The raw world / owner pointers come from CacheChassisLocalGeometry below.
	ChassisPhysicsActorHandle = InChassisHandle;
	if (InChassisMassKgFallback > KINDA_SMALL_NUMBER)
	{
		ChassisMassKgFallback = InChassisMassKgFallback;
	}
}

void UVehicleWheelComponent::CacheChassisLocalGeometry()
{
	// Game thread (BeginPlay): the wheel never moves inside the component hierarchy, so the
	// chassis-relative hardpoint offset, suspension axis and wheel rotation are STATIC data -
	// the async tick re-applies them to the current chassis pose with pure math.
	USceneComponent* Root = GetAttachmentRoot();
	if (Root)
	{
		const FTransform MyTM = GetComponentTransform();
		const FTransform RootTM = Root->GetComponentTransform();
		const FQuat ComponentQuat = MyTM.GetRotation();
		const FVector DownWorld = ComponentQuat.RotateVector(FVector(0.f, 0.f, -1.f));

		HardpointOffsetFromChassis = RootTM.InverseTransformPosition(MyTM.GetLocation());
		SuspensionAxisChassisLocal = RootTM.InverseTransformVectorNoScale(DownWorld).GetSafeNormal();
		WheelQuatChassisLocal = RootTM.InverseTransformRotation(ComponentQuat);
	}

	// Physics-thread sweep context: raw pointers only (read, never dereferenced as UObject
	// interfaces, on the physics thread).
	CachedWorldRaw = GetWorld();
	CachedOwnerRaw = GetOwner();

	// Warm the transient fallback config on the game thread: the physics thread must never run
	// the lazy NewObject path inside GetEffectiveConfig().
	EnsureDefaultConfig();
}

// ---------------------------------------------------------------------------
// Queries
// ---------------------------------------------------------------------------

float UVehicleWheelComponent::GetCompressionCm() const
{
	return FMath::Max(0.f, GetEffectiveConfig().RestLengthCm - SuspensionLengthCm);
}

FVector UVehicleWheelComponent::GetContactPointWorld() const
{
	return bSweepHitCached ? CachedImpactPoint : GetComponentLocation();
}

FVehicleWheelTelemetry UVehicleWheelComponent::GetTelemetry() const
{
	FVehicleWheelTelemetry Telemetry;
	Telemetry.bIsGrounded = bIsGrounded;
	Telemetry.Compression01 = Compression01;
	Telemetry.SuspensionLengthCm = SuspensionLengthCm;
	Telemetry.NormalLoadN = NormalLoadN;
	Telemetry.WheelAngularVelocity = WheelAngularVelocity;
	Telemetry.SlipRadPerS = WheelAngularVelocity - LastRollingOmegaRadPerS;
	Telemetry.bIsSliding = bContactSliding;
	Telemetry.SteerAngleDeg = SteerAngleDeg;
	Telemetry.SurfaceFriction = SurfaceFriction;
	Telemetry.RollingResistance = RollingResistance;
	return Telemetry;
}

void UVehicleWheelComponent::SetTelemetryEnabled(bool bEnabled)
{
	bDrawTelemetry = bEnabled;
}

float UVehicleWheelComponent::GetWheelRadiusCm() const
{
	// Configs are primed on the game thread; the physics thread only reads the cached data.
	return GetEffectiveConfig().WheelRadiusCm;
}

// ---------------------------------------------------------------------------
// Configuration (GC-safe fallbacks)
// ---------------------------------------------------------------------------

void UVehicleWheelComponent::EnsureDefaultConfig()
{
	if (!CachedWheelDefaults)
	{
		// Cached in a UPROPERTY(Transient) field with Outer = this so the GC keeps it alive.
		CachedWheelDefaults = NewObject<UVehicleWheelData>(this, TEXT("CachedWheelDefaults"), RF_Transient);
	}
}

const UVehicleWheelData& UVehicleWheelComponent::GetEffectiveConfig() const
{
	// The cached default is always created on the game thread (EnsureDefaultConfig), so the
	// physics thread only ever reads it; the CDO is the last-resort read-only fallback.
	return WheelConfig ? *WheelConfig
					   : (CachedWheelDefaults ? *CachedWheelDefaults : *GetMutableDefault<UVehicleWheelData>());
}

void UVehicleWheelComponent::CachePhysicalMaterial(UPhysicalMaterial* PhysMaterial)
{
	// PHYSICS THREAD (UpdateSuspensionSweep, per fixed async tick). Extract the tuning PODs
	// once, right here, with a validity check: SimulateSuspension only ever reads the
	// plain-float caches afterwards - the material UObject pointer itself is NOT stored
	// (TWeakObjectPtr registration is game-thread-only state this thread must not touch).
	if (PhysMaterial)
	{
		// Plain float read of the contact material (validity checked above): this mu drives
		// the longitudinal grip, the lateral grip and the static-anchor breakaway ceiling.
		const float MaterialFriction = PhysMaterial->Friction;
		CurrentSurfaceFriction = FMath::Max(MaterialFriction, 0.05f);
		const UVehicleWheelData& Cfg = GetEffectiveConfig();
		RollingResistance = Cfg.RollingResistanceCurve
								? FMath::Max(Cfg.RollingResistanceCurve->GetFloatValue(MaterialFriction), 0.f)
								: 1.f;
	}
	else
	{
		// Surface without an assigned UPhysicalMaterial (or airborne): neutral grip values.
		CurrentSurfaceFriction = 1.f;
		RollingResistance = 1.f;
	}
	// Game-thread-visible telemetry mirror of the physics-thread POD (plain float copy).
	SurfaceFriction = CurrentSurfaceFriction;
}

// ---------------------------------------------------------------------------
// Physics thread: shape sweep against the physics scene (contact caching)
// ---------------------------------------------------------------------------

void UVehicleWheelComponent::UpdateSuspensionSweep(Chaos::FRigidBodyHandle_Internal* ChassisPTBody)
{
	// PHYSICS THREAD (fixed async tick). The transient fallback config was warmed on the game
	// thread (CacheChassisLocalGeometry); this thread only ever reads it.
	const UVehicleWheelData& Cfg = GetEffectiveConfig();
	if (!ChassisPTBody || !CachedWorldRaw)
	{
		return;
	}

	// Current chassis pose straight from the SOLVER (physics-thread state of THIS substep, no
	// FPhysicsCommand wrapper and no stale game-thread copy): the live handle's X()/R() are the
	// particle (chassis origin) frame - the same frame the cached chassis-relative offsets
	// expect, equivalent to the old GetGlobalPose_AssumesLocked read but with zero phase lag.
	const FTransform BodyTM(RoverPhysicsThread::ToQuat(ChassisPTBody->R()),
							RoverPhysicsThread::ToVector(ChassisPTBody->X()));

	// Static chassis-relative geometry -> world at the CURRENT pose (pure math).
	const FQuat ChassisQuat = BodyTM.GetRotation();
	const FVector HardpointWorld = BodyTM.TransformPosition(HardpointOffsetFromChassis);
	const FVector DownWorld = BodyTM.TransformVectorNoScale(SuspensionAxisChassisLocal).GetSafeNormal();

	// Steered wheel forward direction: yaw about the suspension axis. Steering is applied on
	// this thread during the async tick, so the sweep shape always matches this step's steering.
	const FQuat SteeredQuat =
		ChassisQuat * WheelQuatChassisLocal * FQuat(FVector::ZAxisVector, FMath::DegreesToRadians(SteerAngleDeg));
	const FVector ForwardWorld = SteeredQuat.RotateVector(FVector::ForwardVector).GetSafeNormal();

	// Cache the pose-derived vectors for SimulateSuspension (same thread, same tick).
	HardpointWorldThisTick = HardpointWorld;
	DownWorldThisTick = DownWorld;
	ForwardWorldThisTick = ForwardWorld;

	// ---------------------------------------------------------------
	// Shape sweep against the physics scene: the shape represents the tire footprint
	// (cross-section), so curbs, logs and rocks are rolled over smoothly instead of spiking a
	// ray. The sweep reaches past the footprint radius by the wheel-radius surplus so full droop
	// still puts the VISUAL tire bottom (WheelRadiusCm below the center) exactly onto the
	// ground. The chassis actor itself is excluded via the cached owner filter.
	// ---------------------------------------------------------------
	const float ExtraSweepDepthCm = FMath::Max(0.f, Cfg.WheelRadiusCm - FMath::Max(Cfg.SweepRadiusCm, 1.f));
	const FVector Start = HardpointWorld;
	const FVector End = Start + DownWorld * (Cfg.RestLengthCm + ExtraSweepDepthCm);

	FCollisionShape Shape;
	FQuat SweepRotation = SteeredQuat;
	if (Cfg.SweepShape == EWheelSweepShape::Capsule)
	{
		// FCollisionShape capsules are aligned along their local X; rotate the shape onto
		// the wheel spin axis (local Y) so the capsule covers the tire tread.
		Shape =
			FCollisionShape::MakeCapsule(FMath::Max(Cfg.SweepRadiusCm, 1.f), FMath::Max(Cfg.CapsuleHalfHeightCm, 0.f));
		SweepRotation = SteeredQuat * FQuat(FVector::ZAxisVector, HALF_PI);
	}
	else
	{
		Shape = FCollisionShape::MakeSphere(FMath::Max(Cfg.SweepRadiusCm, 1.f));
	}

	FCollisionQueryParams Params(TEXT("VehicleWheelSuspensionAsync"), bSweepComplex, CachedOwnerRaw);
	// REQUIRED for surface grip: FCollisionQueryParams defaults bReturnPhysicalMaterial to
	// FALSE, so FPhysicsInterface::GeomSweepSingle used to leave Hit.PhysMaterial null on every
	// hit - CachePhysicalMaterial then reset mu to 1.0 forever and Phys Material Overrides on
	// scene cubes (ice 0.05 / rock 1.15) had no effect on the tires. This flag switches on the
	// engine-side extraction (ChaosInterface query conversion -> FHitResult::PhysMaterial).
	Params.bReturnPhysicalMaterial = true;

	FHitResult Hit;
	const bool bHit = FPhysicsInterface::GeomSweepSingle(CachedWorldRaw, Shape, SweepRotation, Hit, Start, End,
														 SweepChannel, Params,
														 FCollisionResponseParams::DefaultResponseParam);

	if (bHit && Hit.bBlockingHit)
	{
		bIsGrounded = true;
		bSweepHitCached = true;
		CachedImpactPoint = Hit.ImpactPoint;
		CachedImpactNormal = Hit.ImpactNormal.GetSafeNormal();
		// UPhysicalMaterial extraction path: with Params.bReturnPhysicalMaterial = true the
		// engine query conversion (ChaosInterface::ConvertQueryHit -> FHitResult) resolves the
		// material of the hit shape (per-FaceIndex for multi-material shapes) into
		// Hit.PhysMaterial. CachePhysicalMaterial dereferences it exactly once, under a null
		// check, and stores only PODs (CurrentSurfaceFriction / RollingResistance) - this
		// physics thread never holds a UObject pointer.
		CachePhysicalMaterial(Hit.PhysMaterial.Get());
		// For sweeps FHitResult::Distance is the distance traveled by the shape center. Subtract
		// the extra sweep depth so the wheel center (and the tire mesh) ends up exactly
		// WheelRadiusCm above the contact: the footprint shape only models the tread band.
		SuspensionLengthCm = FMath::Clamp(Hit.Distance - ExtraSweepDepthCm, 0.f, Cfg.RestLengthCm);
	}
	else
	{
		bIsGrounded = false;
		bSweepHitCached = false;
		CachedImpactPoint = End;
		CachedImpactNormal = -DownWorld;
		// No surface this tick: reset to NEUTRAL PODs (mu = 1.0, RR = 1.0) through the single
		// caching path (covers surfaces whose blocking hit carried no UPhysicalMaterial too,
		// so stale ice / rock multipliers cannot leak into an airborne substep).
		CachePhysicalMaterial(nullptr);
		SuspensionLengthCm = Cfg.RestLengthCm; // full droop
	}

	Compression01 =
		FMath::Clamp((Cfg.RestLengthCm - SuspensionLengthCm) / FMath::Max(Cfg.TravelLengthCm, 1.f), 0.f, 1.f);

	// Diagnostics: log the very first sweep of this wheel - a permanently grounded=0 means the
	// trace channel misses the ground (change Sweep Channel in the BP or fix the ground collision).
	if (!bLoggedFirstSweep)
	{
		bLoggedFirstSweep = true;
		const UEnum* ChannelEnum = StaticEnum<ECollisionChannel>();
		const FString ChannelName = ChannelEnum
										? ChannelEnum->GetNameStringByValue(SweepChannel.GetValue())
										: FString::FromInt(SweepChannel.GetValue());
		UE_LOG(LogTemp, Warning, TEXT("[ROVER] %s async sweep: channel=%s grounded=%d length=%.1fcm"), *GetName(),
			   *ChannelName, bIsGrounded ? 1 : 0, SuspensionLengthCm);
	}
}

void UVehicleWheelComponent::ResetDamperDelta()
{
	// Previous compression := current compression: the next substep's damper velocity is zero.
	// SuspensionLengthCm at this point is the length from the last substep / game-thread sweep
	// (close to the freshly recomputed one); the one-shot freeze below guarantees exact zero
	// regardless, so a frame after a pause / Alt+Tab cannot inject a phantom damper impulse.
	LastSuspensionLengthCm = SuspensionLengthCm;
	LastCompressionVelocityCmPerS = 0.f;
	bFreezeDamperNextSubstep = true;
	// The stick anchors are position bookkeeping too: drop them so the next rest tick re-pins
	// at the fresh contact instead of snapping a phantom deflection into the brush springs
	// after a pause / Alt+Tab gap.
	bLateralStickAnchorValid = false;
	bHasLongitudinalAnchor = false;
}

// ---------------------------------------------------------------------------
// Physics tick (physics thread, called by AVehiclePawn::AsyncPhysicsTickActor)
// ---------------------------------------------------------------------------

void UVehicleWheelComponent::SimulateSuspension(float FixedDeltaTime,
												Chaos::FRigidBodyHandle_Internal* ChassisPTBody)
{
	const UVehicleWheelData& Cfg = GetEffectiveConfig();
	if (!ChassisPTBody || FixedDeltaTime <= KINDA_SMALL_NUMBER)
	{
		return;
	}

	// Pose-derived world vectors cached by UpdateSuspensionSweep() on this same thread / tick:
	// the suspension length was computed against the CURRENT chassis pose, no stale anchors.
	const FVector HardpointWorld = HardpointWorldThisTick;
	const FVector DownWorld = DownWorldThisTick;
	const FVector ForwardWorld = ForwardWorldThisTick;
	const FVector ContactPoint =
		bSweepHitCached ? CachedImpactPoint : (HardpointWorld + DownWorld * SuspensionLengthCm);

	// Solver state read straight from the physics-thread handle (same substep as the sweep):
	// velocity AT the contact patch (v + omega x r about the CoM) drives the tire friction
	// model, and the real chassis mass feeds the stability-clamp fallback.
	const FVector ContactVelocity = RoverPhysicsThread::GetVelocityAtPoint(ChassisPTBody, ContactPoint);
	const float ChassisMassKg = FMath::Max(RoverPhysicsThread::GetMassKg(ChassisPTBody, ChassisMassKgFallback), 1.f);

	// Compression & damper velocity (cm, cm/s). Compression is x = RestLength - Length, so the
	// compression velocity is the NEGATED length rate: positive while the suspension compresses.
	// The suspension length is FRESH every fixed async tick (the sweep above ran against the
	// current pose), so there are no stale-anchor damper spikes; the one-shot freeze
	// (ResetDamperDelta) still neutralizes the first tick after a teleport / recover event.
	const float SafeDt = FMath::Clamp(FixedDeltaTime, MinSafeSubstepDeltaTime, MaxSafeSubstepDeltaTime);
	const float CompressionCm = FMath::Max(0.f, Cfg.RestLengthCm - SuspensionLengthCm);
	const float CompressionVelocityCmPerS =
		bFreezeDamperNextSubstep
			? 0.f
			: FMath::Clamp((LastSuspensionLengthCm - SuspensionLengthCm) / SafeDt, -MaxDamperVelocityCmPerS,
						   MaxDamperVelocityCmPerS);
	bFreezeDamperNextSubstep = false;
	LastSuspensionLengthCm = SuspensionLengthCm;
	LastCompressionVelocityCmPerS = CompressionVelocityCmPerS;
	Compression01 = FMath::Clamp(CompressionCm / FMath::Max(Cfg.TravelLengthCm, 1.f), 0.f, 1.f);

	// ---------------------------------------------------------------
	// Numerical-stability clamps against the FIXED async step. The suspension is an explicit
	// spring-damper: semi-implicit Euler integration explodes once c * dt / m >= 2 (damper) or
	// w * dt >= 2 (spring, w = sqrt(k / m)). With the fixed 1/60 s step and the default tuning
	// the clamps are a NO-OP - they only guard against aggressive Blueprint tuning.
	// ---------------------------------------------------------------
	const float MassKg = (SprungMassKgPerWheel > KINDA_SMALL_NUMBER)
		? SprungMassKgPerWheel
		: ChassisMassKg / 8.0f; // fallback: the 8-wheel project layout
	const float DamperRateLimit = DamperStabilityMargin * 2.0f * MassKg / (100.0f * SafeDt);
	// Static-support floor for the total spring budget: the suspension must still hold its weight
	// share within the designed travel at extreme deltas, otherwise the chassis sags onto the
	// ground and the collision solver starts fighting the springs (rocking / flipping on
	// throttled frames). 2x weight share / travel ~ the ride sits at half travel at worst.
	const float SpringRateFloorNPerCm = (2.0f * MassKg * 9.81f) / FMath::Max(Cfg.TravelLengthCm, 1.0f);
	const float SpringRateLimitTotal = FMath::Max(
		MassKg * FMath::Square(SpringStabilityMargin * 2.0f / SafeDt) / 100.0f,
		SpringRateFloorNPerCm);
	const float DamperRateNPerCmPerS = FMath::Min(Cfg.DamperRateNPerCmPerS, DamperRateLimit);
	const float SpringRateNPerCm = FMath::Min(Cfg.SpringRateNPerCm, SpringRateLimitTotal);
	// The bump stop shares the total-rate budget: spring + bump stop stay under the limit.
	const float BumpStopRateNPerCm =
		FMath::Min(Cfg.BumpStopStiffnessNPerCm, FMath::Max(SpringRateLimitTotal - SpringRateNPerCm, 0.0f));

	// ---------------------------------------------------------------
	// Hooke spring + damper with bump/rebound limits (N).
	// F = k * compression + c * compression_velocity (pushes the chassis away from the ground);
	// the damper term must resist BOTH compression and rebound - a wrong sign pumps energy in.
	//
	// The storative (spring + bump stop) and dissipative (damper) components are capped
	// SEPARATELY. Capping the SUMMED force pinned the whole strut at the per-wheel ceiling
	// through the entire compression stroke: the damper's dissipation was thrown away exactly
	// when it had to act, the pinned constant-force wall gave every absorbed joule straight
	// back (a conservative trampoline), and with zero dissipation during the droop / free
	// flight phase a hard landing or spawn drop degenerated into a self-sustaining bounce
	// limit cycle on flat ground - telemetry showed NormalLoadN sitting at the 3.5 g ceiling
	// (12862 N at the 3000 kg default) on a STANDING rover.
	// ---------------------------------------------------------------
	const float OverTravelCm = CompressionCm - Cfg.TravelLengthCm;
	float EffectiveSpringNPerCm = SpringRateNPerCm;
	float SpringBumpForceN = SpringRateNPerCm * CompressionCm;
	if (OverTravelCm > 0.f)
	{
		// Bump stop: extra stiff spring beyond the designed travel.
		SpringBumpForceN += BumpStopRateNPerCm * OverTravelCm;
		EffectiveSpringNPerCm += BumpStopRateNPerCm;
	}
	// Implicit-denominator stability terms for the fixed async step: the semi-implicit Euler
	// correction divides each explicit component by
	//   1 + (c * dt + k * dt^2) / (m * 100)
	// (the x100 folds the kg -> native mass unit conversion). With the default tuning at dt =
	// 1/60 s the factor is ~1.0002 - negligible softening - but it hardens the math against
	// aggressive spring / damper rates without changing the static equilibrium.
	const float SpringDenominator = 1.0f + (EffectiveSpringNPerCm * SafeDt * SafeDt) / (MassKg * 100.0f);
	const float DamperDenominator = 1.0f + (DamperRateNPerCmPerS * SafeDt) / (MassKg * 100.0f);
	SpringBumpForceN /= SpringDenominator;
	const float DamperForceN = (DamperRateNPerCmPerS * CompressionVelocityCmPerS) / DamperDenominator;

	// Ceiling on the STORATIVE force only: a light rover must not be launched into orbit by a
	// stiff bump stop (MaxSuspensionForceN is set by the pawn from the chassis mass; 0 = uncapped).
	float CappedSpringBumpN = FMath::Max(0.f, SpringBumpForceN); // the spring can only push
	// The dissipative force is bounded by the same magnitude so a teleport-class velocity spike
	// still cannot inject an unbounded impulse - but INSIDE the bound it always passes, keeping
	// the compression / rebound damping active through the whole stroke (no trampoline).
	float CappedDamperN = DamperForceN;
	if (MaxSuspensionForceN > KINDA_SMALL_NUMBER)
	{
		CappedSpringBumpN = FMath::Min(CappedSpringBumpN, MaxSuspensionForceN);
		CappedDamperN = FMath::Clamp(CappedDamperN, -MaxSuspensionForceN, MaxSuspensionForceN);
	}
	float SuspensionForceN = FMath::Max(0.f, CappedSpringBumpN + CappedDamperN);
	NormalLoadN = SuspensionForceN;

	if (bIsGrounded && SuspensionForceN > KINDA_SMALL_NUMBER)
	{
		// Vertical strut force (spring + damper + bump stop) pushes the chassis away from the
		// ground along the suspension axis. It is applied AT THE STRUT HARDPOINT (top mount of
		// the shock to the chassis frame) instead of the contact patch, so the spring does not
		// generate the pitch / roll torque of the contact-patch lever arm. N -> native (* 100).
		const FVector SuspensionForceVector = -DownWorld * (SuspensionForceN * NewtonsToNative);
		// Accumulated straight into the solver body of THIS substep: linear term at the CoM +
		// torque term ((HardpointWorld - CoM) x F), native kg*cm/s^2 units. No game-thread
		// wrapper, no write lock, no phase lag.
		RoverPhysicsThread::AddForceAtPosition(ChassisPTBody, SuspensionForceVector, HardpointWorld);
	}

	// ---------------------------------------------------------------
	// Tire forces: longitudinal (drive, brake, rolling resistance) + lateral grip (N).
	// ---------------------------------------------------------------
	float AppliedForceN = 0.f;
	float LateralForceN = 0.f;
	float RollingOmega = WheelAngularVelocity;
	// Effective brake torque of this substep: ABS-capped service brake + uncapped handbrake /
	// auto-hold. Recomputed with the ABS cap below (grounded, loaded wheels only).
	float TotalBrakeTorqueNm = BrakeTorqueNm + HandbrakeTorqueNm;
	// Full-brake lock demand of this substep: set inside the ABS cap below when the RAW service
	// demand reaches / exceeds the ABS modulation capacity ("full braking" - ABS stops
	// modulating and the wheel locks instead of rolling with the ground). False while airborne /
	// unloaded: those substeps lock through the brake-reached-zero path (the raw torque is not
	// capped there).
	bool bFullBrakeLockDemand = false;
	float SpeedAlongRollCmS = 0.f; // hoisted: the standstill spin killer below reads it when airborne
	if (bIsGrounded && NormalLoadN > KINDA_SMALL_NUMBER)
	{
		SpeedAlongRollCmS = FVector::DotProduct(ContactVelocity, ForwardWorld);

		// Wheel lateral axis: the steered wheel rolls along ForwardWorld, slides along RightWorld.
		const FVector RightWorld = FVector::CrossProduct(ForwardWorld, DownWorld).GetSafeNormal();
		const float LateralSpeedCmS = FVector::DotProduct(ContactVelocity, RightWorld);

		const float WheelRadiusCm = FMath::Max(Cfg.WheelRadiusCm, 1.f);
		// Simple ABS: cap the SERVICE brake at a fraction of the friction torque capacity while
		// the wheel rolls on the ground, so the brake demand never saturates the contact patch
		// (stick regime: the tire keeps rolling with the ground instead of a visible lock-up).
		// The handbrake / auto-hold channel is added AFTER the cap: it locks by design.
		float EffectiveServiceBrakeNm = BrakeTorqueNm;
		if (Cfg.bServiceBrakeABS)
		{
			// Friction torque capacity, N*m: T = mu * LongitudinalGripScale * Load * R / 100,
			// where mu is the POD CurrentSurfaceFriction from the contact-patch
			// UPhysicalMaterial and LongitudinalGripScale is the UVehicleWheelData tire
			// multiplier: on ice (0.05) the ABS lets the brake saturate the patch much sooner,
			// on rock (1.15) much later.
			const float GripTorqueCapacityNm =
				CurrentSurfaceFriction * Cfg.LongitudinalGripScale * NormalLoadN * WheelRadiusCm *
				NewtonsPerCmToNewtonMeters;
			const float AbsModulationCapNm = Cfg.BrakeABSGripUsage * GripTorqueCapacityNm;
			// Full-brake lock demand: the RAW pedal torque at or above the ABS modulation
			// capacity means the driver asks for more braking than the patch can take without
			// saturation. ABS stops modulating and the wheel LOCKS (honest locked-wheel skid):
			// on ice (mu 0.05) the capacity is tiny, so any meaningful pedal is "full".
			bFullBrakeLockDemand = BrakeTorqueNm >= AbsModulationCapNm;
			EffectiveServiceBrakeNm = FMath::Min(EffectiveServiceBrakeNm, AbsModulationCapNm);
		}
		TotalBrakeTorqueNm = EffectiveServiceBrakeNm + HandbrakeTorqueNm;

		// Requested drive force: T[N*m] -> N at a radius in cm: F = T * 100 / R.
		float RequestedForceN = DriveTorqueNm * NewtonMetersPerCmToNewtons / WheelRadiusCm;
		// Brake opposes the ground speed (soft sign to avoid jitter around a standstill).
		const float BrakeDirection = FMath::Clamp(SpeedAlongRollCmS / BrakeSpeedDeadzoneCmPerS, -1.f, 1.f);
		RequestedForceN -= BrakeDirection * TotalBrakeTorqueNm * NewtonMetersPerCmToNewtons / WheelRadiusCm;
		// Rolling resistance always opposes the motion, scaled by the surface multiplier. The
		// direction fades in over the brake deadzone: a hard Sign() flips with the contact
		// velocity noise of a standing rover and saws the ground tick after tick.
		const float RollingDirection = FMath::Clamp(SpeedAlongRollCmS / BrakeSpeedDeadzoneCmPerS, -1.f, 1.f);
		RequestedForceN -=
			RollingDirection * Cfg.RollingResistanceCoeff * RollingResistance * NormalLoadN;

		// Friction circle: longitudinal and lateral demands share the available grip. The mu
		// of the circle is the POD CurrentSurfaceFriction extracted from the contact-patch
		// UPhysicalMaterial during UpdateSuspensionSweep (no UObject reads inside this physics
		// tick): ice (Friction 0.05) starves every budget below - the wheels spin up and the
		// rover slides sideways - while rock (1.15) raises the whole circle. The per-axis
		// UVehicleWheelData tire scales split the mu into independent budgets:
		// LongitudinalGripScale multiplies the drive / brake force ceiling, LateralGripScale -
		// the side force (lateral saturation below AND the static stick-anchor breakaway).
		// Without the lateral term nothing resists sideways slip and the rover drifts like on
		// ice: braking only fights the forward component of the velocity.
		const float LongitudinalGripN =
			FMath::Max(CurrentSurfaceFriction * Cfg.LongitudinalGripScale * NormalLoadN, 0.f);
		const float LateralGripN =
			FMath::Max(CurrentSurfaceFriction * Cfg.LateralGripScale * NormalLoadN, 0.f);
		const float TractionLimitN = FMath::Max(LongitudinalGripN, LateralGripN);

		// ---------------------------------------------------------------
		// Stick-zone ground reaction: inside the small-slip zone (|omega * R -
		// SpeedAlongRollCmS| < UVehicleWheelData::StickSlipThresholdCmPerS) the ground supplies
		// the EXACT longitudinal hold force that pins the wheel spin onto the rolling speed
		// (SpeedAlongRollCmS / WheelRadiusCm) within THIS substep - true 1-to-1 rolling with no
		// soapy launch overspin. The hold force is derived from the drive torque + spin error
		// (a constraint solve, not an explicit slip spring), so it is unconditionally stable at
		// the fixed async step and lands omega on the rolling speed in one tick no matter how
		// stiff the reaction is. Breakaway honesty: the hold clamps at the friction limit
		// MaxLongitudinalGripN (mu * LongitudinalGripScale * NormalLoadN) - traction demand
		// above that limit saturates the contact patch and the wheel breaks away into honest
		// wheelspin (stuck on a steep climb, mud burnout). Beyond the zone (deep slide) the
		// patch saturates into plain kinetic friction against the slip direction: a wheel whose
		// tread measurably slides over the surface (locked-diff axle dragging a loaded wheel at
		// chassis standstill) can never behave as sticking.
		// ---------------------------------------------------------------
		const float LongitudinalSlipCmS = WheelAngularVelocity * WheelRadiusCm - SpeedAlongRollCmS;
		const float StickZoneSlipCmPerS = FMath::Max(Cfg.StickSlipThresholdCmPerS, 1.f);
		// Kinematic rolling speed (cm/s -> rad/s through the radius in cm).
		RollingOmega = SpeedAlongRollCmS / WheelRadiusCm;
		// Brake-pinned wheel (omega here is the START-OF-STEP value, before any brake action of
		// this tick): a wheel held at ~zero spin cannot roll, so its contact patch is SLIDING by
		// definition - route it into the kinetic branch below even while the slip speed is still
		// inside the stick band. Without this override the stick hold would spin the pinned wheel
		// back up onto the rolling speed and cancel the brake force at the patch, and the rover
		// would creep on with frozen wheels instead of stopping.
		const bool bBrakePinnedWheel =
			(BrakeTorqueNm > BrakeHoldTorqueNm || HandbrakeTorqueNm > BrakeHoldTorqueNm) &&
			FMath::Abs(WheelAngularVelocity) <= KINDA_SMALL_NUMBER;
		const bool bInStickZone =
			!bBrakePinnedWheel && FMath::Abs(LongitudinalSlipCmS) < StickZoneSlipCmPerS;
		if (bInStickZone)
		{
			// Hold force that makes the wheel-side integration land omega exactly on
			// RollingOmega: NetTorque = Drive - Brake - Applied * R must equal
			// I * (Rolling - omega) / dt, hence Applied = demand + hold with
			// hold = (Drive - Brake - I * (Rolling - omega) / dt) * 100 / R - demand.
			// The brake torque enters the wheel-side balance OPPOSING the current spin
			// direction, so the ground must supply the matching backward force at the patch -
			// that force IS the braking force decelerating the chassis while the wheel keeps
			// rolling 1-to-1 with the ground (no locked-wheel ski slide). The chassis receives
			// the same force, so the pin is momentum-consistent (no kinematic snap, no invented
			// energy). Torque -> force at a radius in cm: F = T * 100 / R
			// (NewtonMetersPerCmToNewtons / WheelRadiusCm).
			const float WheelInertiaKgm2 = FMath::Max(Cfg.WheelInertia, 0.01f);
			const float BrakeTorqueSignedNm = (FMath::Abs(WheelAngularVelocity) > KINDA_SMALL_NUMBER)
												   ? FMath::Sign(WheelAngularVelocity) * TotalBrakeTorqueNm
												   : 0.f;
			const float HoldForceN =
				(DriveTorqueNm - BrakeTorqueSignedNm -
					WheelInertiaKgm2 * (RollingOmega - WheelAngularVelocity) / SafeDt) *
					NewtonMetersPerCmToNewtons / WheelRadiusCm -
				RequestedForceN;
			RequestedForceN += FMath::Clamp(HoldForceN, -LongitudinalGripN, LongitudinalGripN);
		}
		else
		{
			// Deep slide (rim slip beyond the stick band, or a brake-pinned wheel): saturated
			// kinetic friction, direction opposing the slip. For a pinned wheel the slip is
			// exactly -SpeedAlongRollCmS, so the patch force reads
			// -Sign(Speed) * mu * Load against the chassis motion - the honest locked-wheel
			// brake force that fades out smoothly around a standstill.
			RequestedForceN +=
				FMath::Clamp(LongitudinalSlipCmS / StickZoneSlipCmPerS, -1.f, 1.f) * LongitudinalGripN;
		}

		// ---------------------------------------------------------------
		// Lateral stick anchor (static tread grip, brush model): a viscous lateral damper alone
		// cannot produce a STATIC friction force - at zero slip speed its force vanishes, so a
		// rover parked across a slope (90 deg to the fall line) crept sideways at ~0.6 km/h.
		// While the wheel is grounded, loaded and nearly at rest, pin a virtual tread imprint
		// (LateralStickAnchorWorld) to the world and restore lateral deflection with a soft
		// spring-damper brush. The hold caps at the surface grip ceiling mu * NormalLoadN and
		// saturation drags the anchor along behind the wheel: honest breakaway - dry ground
		// stands rock solid, ice and over-steep grades slide smoothly.
		// ---------------------------------------------------------------
		const float TotalSpeedCmS = ContactVelocity.Size2D();
		const float StickRestSpeedCmS = FMath::Max(Cfg.LateralStickSpeedCmPerS, 1.f);
		const bool bStickRestMode = TotalSpeedCmS < StickRestSpeedCmS;

		// Anchor lifecycle (physics-thread state): pin on the FIRST rest tick after being
		// airborne / unloaded / after a hitch recovery (ResetDamperDelta drops the flag); while
		// out of rest mode, chase the contact point so re-entry into rest never starts from a
		// stale anchor (no phantom deflection spike, no jerk on a fresh stop).
		if (!bLateralStickAnchorValid)
		{
			LateralStickAnchorWorld = ContactPoint;
			bLateralStickAnchorValid = true;
		}
		else if (!bStickRestMode)
		{
			// Moving / steering: smooth reset - the anchor drags along behind the wheel. It is
			// only READ in rest mode, so the chase rate merely shapes the transition band.
			LateralStickAnchorWorld =
				FMath::VInterpTo(LateralStickAnchorWorld, ContactPoint, SafeDt, LateralStickAnchorChaseRate);
		}

		float StickDemandN = 0.f;
		// Blend weight: full stick inside the rest threshold, fading into the pure viscous
		// lateral model across the band above it - no force step at the mode boundary (no kick
		// when the rover crosses the threshold while creeping away or coming to a stop).
		const float StickBlend =
			FMath::Clamp((StickRestSpeedCmS - TotalSpeedCmS) / LateralStickBlendBandCmPerS, 0.f, 1.f);
		if (bStickRestMode)
		{
			// Lateral deflection of the contact patch away from the pinned anchor, along the
			// steered wheel right axis, cm.
			const float LateralDeflectionCm =
				FVector::DotProduct(ContactPoint - LateralStickAnchorWorld, RightWorld);
			// Same dt-aware stability clamps + implicit denominator as the suspension spring /
			// damper above: the brush is an explicit spring-damper on the solver body, so
			// aggressive Blueprint tuning must not vibrate a standing rover. With the defaults
			// at the fixed dt = 1/60 s both clamps are no-ops and the denominator ~1.00001:
			// omega * dt ~ 0.15 (per-wheel sprung mass ~375 kg) stays far inside the explicit
			// stability bound, so the anchor cannot oscillate a parked vehicle.
			const float StickStiffnessUsed = FMath::Min(Cfg.StickStiffnessNPerCm, SpringRateLimitTotal);
			const float StickDampingUsed = FMath::Min(Cfg.StickDampingNPerCmPerS, DamperRateLimit);
			const float StickDenominator =
				1.0f + (StickDampingUsed * SafeDt + StickStiffnessUsed * SafeDt * SafeDt) / (MassKg * 100.0f);
			StickDemandN = (-StickStiffnessUsed * LateralDeflectionCm - StickDampingUsed * LateralSpeedCmS) /
						   StickDenominator;

			// Coulomb breakaway: the tread can never pull harder than the surface grip allows.
			// MaxLateralGripN = mu * LateralGripScale * NormalLoadN, where mu =
			// CurrentSurfaceFriction (the POD taken from UPhysicalMaterial::Friction under the
			// contact patch by CachePhysicalMaterial during this tick's sweep) and
			// LateralGripScale is the UVehicleWheelData tire multiplier: ice breaks the static
			// anchor almost immediately, rock holds it far past the slope it used to. The
			// friction circle below still shares this budget with the longitudinal demand.
			const float MaxLateralGripN = LateralGripN;
			const float OverForceN = FMath::Max(FMath::Abs(StickDemandN) - MaxLateralGripN, 0.f);
			if (OverForceN > KINDA_SMALL_NUMBER)
			{
				// Saturated (ice, or a grade steeper than mu allows): drag the anchor along
				// behind the wheel by the excess force expressed in deflection cm - the tread
				// imprint creeps with the sliding tire, the hold degrades to the kinetic ceiling
				// and the rover starts sliding sideways smoothly instead of buzzing at the clamp.
				// Clamped to the current deflection so the anchor never overshoots PAST the
				// contact point (no deflection sign flip, no force chatter).
				const float DragCm = FMath::Min(OverForceN / FMath::Max(StickStiffnessUsed, KINDA_SMALL_NUMBER),
												FMath::Abs(LateralDeflectionCm));
				LateralStickAnchorWorld += RightWorld * (FMath::Sign(LateralDeflectionCm) * DragCm);
			}

			// Physics-thread diagnostics for the game-thread debug draw (POD writes, safe).
			bLateralStickEngaged = true;
			LateralStickDeflectionCm = LateralDeflectionCm;
		}
		else
		{
			bLateralStickEngaged = false;
			LateralStickDeflectionCm = 0.f;
		}

		// ---------------------------------------------------------------
		// Longitudinal stick anchor (static parking grip): the brake force and the kinetic
		// patch friction both fade with speed around a standstill (soft brake sign / slip
		// ratio), so on a grade they balanced gravity at a small NONZERO creep speed - a
		// braked rover crawled downhill at a constant few tenths of km/h. While the wheel is
		// grounded, loaded, nearly at rest along the rolling axis and a brake channel holds it
		// (the service brake, or the axle handbrake channel that merges the parking brake and
		// the automatic brake hold), pin a virtual tread imprint (LongitudinalAnchorWorld) to
		// the world and restore the longitudinal deflection with the same soft spring-damper
		// tread brush as the lateral anchor. Below the grip ceiling the hold exactly balances
		// the slope component of gravity: a braked rover stands absolutely still (0 cm/s, no
		// creep). Beyond the ceiling (ice, over-steep grade) the anchor is DROPPED - not
		// dragged like the lateral one - and the wheel honestly transitions into the kinetic
		// sliding regime of this substep.
		// ---------------------------------------------------------------
		const bool bServiceBrakeHoldsWheel = BrakeTorqueNm > LongitudinalAnchorBrakeTorqueNm;
		const bool bHandbrakeChannelHoldsWheel = HandbrakeTorqueNm > LongitudinalAnchorBrakeTorqueNm;
		const bool bAnyBrakeHoldsWheel = bServiceBrakeHoldsWheel || bHandbrakeChannelHoldsWheel;
		const bool bThrottleDemandsMotion = FMath::Abs(ThrottleCommand) > LongitudinalAnchorThrottleThreshold;
		const bool bLongitudinalRestBand = FMath::Abs(SpeedAlongRollCmS) < LongitudinalAnchorRestSpeedCmPerS;
		// Anchor lifecycle (physics-thread state): pin on the first braked rest tick; drop on a
		// throttle demand or released brakes - the wheel must roll freely the moment the driver
		// asks for torque or lets go of the brake. Saturation drops it in the hold branch below.
		if (bHasLongitudinalAnchor && (!bAnyBrakeHoldsWheel || bThrottleDemandsMotion))
		{
			bHasLongitudinalAnchor = false;
		}
		else if (!bHasLongitudinalAnchor && bLongitudinalRestBand && bAnyBrakeHoldsWheel &&
				 !bThrottleDemandsMotion)
		{
			LongitudinalAnchorWorld = ContactPoint;
			bHasLongitudinalAnchor = true;
		}

		bLongitudinalStickEngaged = false;
		LongitudinalStickDeflectionCm = 0.f;
		if (bHasLongitudinalAnchor)
		{
			// Longitudinal deflection of the contact patch away from the pinned anchor, along
			// the steered wheel forward axis, cm.
			const float LongitudinalDeflectionCm =
				FVector::DotProduct(ContactPoint - LongitudinalAnchorWorld, ForwardWorld);
			// Same dt-aware stability clamps + implicit denominator as the lateral stick brush
			// (both anchors share UVehicleWheelData::StickStiffnessNPerCm /
			// StickDampingNPerCmPerS): the brush is an explicit spring-damper on the solver
			// body, so aggressive Blueprint tuning must not vibrate a parked rover.
			const float StickStiffnessUsed = FMath::Min(Cfg.StickStiffnessNPerCm, SpringRateLimitTotal);
			const float StickDampingUsed = FMath::Min(Cfg.StickDampingNPerCmPerS, DamperRateLimit);
			const float StickDenominator =
				1.0f + (StickDampingUsed * SafeDt + StickStiffnessUsed * SafeDt * SafeDt) / (MassKg * 100.0f);
			// Spring on the parked deflection + damper on the residual creep speed along the
			// rolling axis (the brake force already faded to near zero here, so this hold is
			// the only remaining static-friction channel at the patch).
			const float LongitudinalStickDemandN =
				(-StickStiffnessUsed * LongitudinalDeflectionCm - StickDampingUsed * SpeedAlongRollCmS) /
				StickDenominator;

			// Coulomb breakaway: the tread can never pull harder than mu * LongitudinalGripScale
			// * NormalLoadN allows (mu = the POD CurrentSurfaceFriction from the contact-patch
			// UPhysicalMaterial; LongitudinalGripN IS that ceiling): ice breaks the hold almost
			// immediately, rock holds it far past the slope it used to.
			if (FMath::Abs(LongitudinalStickDemandN) > LongitudinalGripN)
			{
				// Saturated: drop the pin (honest breakaway into the kinetic regime of this
				// substep). The next braked rest tick re-pins at the drifted contact - the
				// honest stick-slip crawl of a locked wheel on ice.
				bHasLongitudinalAnchor = false;
			}
			else
			{
				// Static hold inside the grip ceiling: contribute the demand straight into the
				// longitudinal tire force (the friction circle below clamps and shares it with
				// the lateral brush). Its ground reaction torque lands on the wheel spin
				// integration below; the brake lock gates keep a held wheel pinned at rest.
				RequestedForceN += LongitudinalStickDemandN;
				bLongitudinalStickEngaged = true;
				LongitudinalStickDeflectionCm = LongitudinalDeflectionCm;
			}
		}

		// Contact regime of this substep for the spin integration below: the patch SLIDES when
		// the longitudinal demand (or the combined demand) exceeds the friction circle, or
		// when the rim-vs-ground slip itself broke the stick zone (kinetic friction regime
		// above) - a wheel cannot report stick while its tread measurably slides over the
		// surface. EXCEPTION - the longitudinal parking anchor: while it holds the wheel inside
		// the grip ceiling the patch is in true STATIC friction (the brake-pinned wheel sits at
		// zero slip speed too), so the regime reports stick instead of slide.
		bContactSliding = FMath::Abs(RequestedForceN) > LongitudinalGripN ||
						  (!bInStickZone && !bLongitudinalStickEngaged);
		AppliedForceN = FMath::Clamp(RequestedForceN, -LongitudinalGripN, LongitudinalGripN);
		const float LateralSaturationSpeed = FMath::Max(Cfg.LateralGripSpeedCmPerS, 1.f);
		// Viscous lateral tire model blended with the stick brush: at a standstill the anchor
		// spring supplies the STATIC friction force a pure damper cannot produce; above the
		// rest threshold the stick fades out and the viscous saturation model takes over. The
		// saturation slope and the clamp ride on the surface-friction lateral budget: on ice
		// (mu 0.05) the wheel slides sideways almost freely, on rock (mu 1.15) it holds hard.
		const float LateralDemandN =
			(-LateralSpeedCmS * (LateralGripN / LateralSaturationSpeed)) * (1.f - StickBlend) +
			StickDemandN * StickBlend;
		LateralForceN = FMath::Clamp(LateralDemandN, -LateralGripN, LateralGripN);
		const float CombinedAbsN = FMath::Sqrt(AppliedForceN * AppliedForceN + LateralForceN * LateralForceN);
		bContactSliding = bContactSliding || CombinedAbsN > TractionLimitN;
		if (CombinedAbsN > TractionLimitN)
		{
			// Combined slip exceeds the circle: scale both components down to the limit.
			const float GripScale = TractionLimitN / CombinedAbsN;
			AppliedForceN *= GripScale;
			LateralForceN *= GripScale;
		}

		// Horizontal tire friction forces (longitudinal + lateral, in the contact plane) stay at the
		// contact patch. N -> native (* 100.f).
		const FVector TireHorizontalForceVector = ForwardWorld * (AppliedForceN * NewtonsToNative) +
										  RightWorld * (LateralForceN * NewtonsToNative);
		// Accumulated straight into the solver body of THIS substep at the contact patch (world
		// force + torque about the CoM, native kg*cm/s^2 units).
		RoverPhysicsThread::AddForceAtPosition(ChassisPTBody, TireHorizontalForceVector, ContactPoint);

	}
	else
	{
		// Airborne or unloaded: the pinned stick anchors are stale - drop them so the first
		// braked rest tick on fresh ground re-pins at the new contact instead of snapping a
		// phantom deflection spike into the brush springs (no grip without a ground reaction
		// anyway; a hanging wheel must also spin up freely under throttle).
		bLateralStickAnchorValid = false;
		bLateralStickEngaged = false;
		LateralStickDeflectionCm = 0.f;
		bHasLongitudinalAnchor = false;
		bLongitudinalStickEngaged = false;
		LongitudinalStickDeflectionCm = 0.f;
	}

	// ---------------------------------------------------------------
	// Wheel spin integration: inertia kg*m^2, torques N*m.
	// ---------------------------------------------------------------
	// Ground reaction torque on the wheel: -F * R (N -> N*m: * R / 100).
	const float NetTorqueNm = DriveTorqueNm - AppliedForceN * Cfg.WheelRadiusCm * NewtonsPerCmToNewtonMeters;
	WheelAngularVelocity += (NetTorqueNm / FMath::Max(Cfg.WheelInertia, 0.01f)) * SafeDt;

	// Brake opposes the spin: integrate the deceleration but never let it flip the spin sign
	// within one substep. The sign() friction is rigid, and at large substep deltas (throttled /
	// unfocused-editor frames) it would buzz around zero instead of bringing the wheel to rest.
	const float BrakeDeltaOmega = TotalBrakeTorqueNm / FMath::Max(Cfg.WheelInertia, 0.01f) * SafeDt;
	const float BrakingDeltaOmega = FMath::Min(BrakeDeltaOmega, FMath::Abs(WheelAngularVelocity));
	WheelAngularVelocity -= FMath::Sign(WheelAngularVelocity) * BrakingDeltaOmega;

	// ---------------------------------------------------------------
	// Brake lock gate: the handbrake (uncapped by design) and a full-brake demand (raw pedal at
	// / above the ABS modulation capacity, see the cap above) must RIGIDLY hold the spin at
	// zero unless the drive torque overpowers the brake torque. "Brake reached zero" locks too:
	// once the brake torque has pulled the spin down to zero (any brake strength, airborne
	// included) the static friction of the locked brakes keeps holding it there.
	//
	// Near-standstill ONLY (SpeedAlongRollCmS stays 0 while airborne, so mid-air wheels still
	// qualify): on the move the pins stay OFF - the brake torque of this step plus the
	// brake-aware stick hold above decelerate the wheel AND the chassis together through the
	// contact patch, so braked wheels keep rolling with the ground instead of freezing into a
	// locked-wheel ski slide long before the rover has stopped.
	// ---------------------------------------------------------------
	const bool bThrottleOverpowersBrake =
		FMath::Abs(DriveTorqueNm) > TotalBrakeTorqueNm + KINDA_SMALL_NUMBER;
	const bool bBrakeReachedZero = TotalBrakeTorqueNm > KINDA_SMALL_NUMBER &&
		FMath::Abs(WheelAngularVelocity) <= KINDA_SMALL_NUMBER;
	// "Almost zero chassis speed" gate shared by both wheel-lock pins (this one and the
	// braking / parking dead lock at the very end of the substep).
	const bool bNearStandstillSpeed = FMath::Abs(SpeedAlongRollCmS) < StandstillSpinKillSpeedCmPerS;
	const bool bBrakeLocksWheel = bNearStandstillSpeed && !bThrottleOverpowersBrake &&
		(HandbrakeTorqueNm > KINDA_SMALL_NUMBER || bFullBrakeLockDemand || bBrakeReachedZero);

	// ---------------------------------------------------------------
	// Contact-patch coupling: LOCKED vs free spin. There is deliberately NO STICK branch here
	// anymore: the physical wheel spin is NEVER overwritten with the chassis travel speed
	// (SpeedAlongRollCmS / WheelRadiusCm). The stick-zone hold force / kinetic friction applied
	// at the patch above converges the spin onto the rolling speed on its own, and the visual
	// spin angle at the bottom of this function always integrates the true omega - so a wheel
	// that measurably slips spins visually too, locked-diff axles included (both wheels of one
	// axle keep spinning at the same rate instead of one frozen "sticking" sibling).
	// ---------------------------------------------------------------
	if (bBrakeLocksWheel)
	{
		// Locked brakes win the tug-of-war with the contact patch: pin the spin at zero and
		// SKIP the rolling-speed coupling below. Without this gate the SLIDE FInterpTo
		// re-spun a braked wheel back onto the chassis rolling speed every substep, so a
		// handbrake / full-brake slide on ice kept the tire mesh creeping around instead of
		// standing locked. A locked wheel slides on its contact patch (honest lock-up) and
		// VisualSpinAngleDeg - integrated from WheelAngularVelocity at the bottom of this
		// function - freezes with it while the chassis keeps sliding (locked-wheel skid).
		WheelAngularVelocity = 0.f;
	}
	else if (bIsGrounded && bContactSliding)
	{
		// SLIDE (saturated friction circle or rim slip beyond the stick band): kinetic
		// friction binds the spin to the rolling speed only loosely; the surplus slip
		// survives because the coupling is finite.
		WheelAngularVelocity = FMath::FInterpTo(WheelAngularVelocity, RollingOmega, SafeDt, RollingCouplingRate);
	}

	// Standstill spin killer: with zero throttle demand and a near-zero surface speed the spin
	// decays exponentially to rest instead of sawing against the contact-velocity noise of a
	// standing rover (the noise would keep stirring the slip-friction brush around zero).
	// ONLY a grounded, LOADED wheel with the throttle RELEASED qualifies (abs(Throttle) < 0.01):
	// airborne / unloaded wheels carry no surface speed (SpeedAlongRollCmS stays 0), so without
	// the contact gate the decay fired in mid-air and froze a hanging wheel while W was held.
	// Under throttle the free wheel keeps integrating DriveTorqueNm toward the airborne rev
	// limiter (MaxFreeSpinWheelRPM) instead.
	if (bIsGrounded && NormalLoadN > KINDA_SMALL_NUMBER &&
		FMath::Abs(ThrottleCommand) < StandstillSpinKillThrottleThreshold &&
		FMath::Abs(DriveTorqueNm) <= KINDA_SMALL_NUMBER &&
		FMath::Abs(SpeedAlongRollCmS) < StandstillSpinKillSpeedCmPerS)
	{
		WheelAngularVelocity *= FMath::Exp(-StandstillSpinKillRate * SafeDt);
	}

	// ---------------------------------------------------------------
	// Airborne spin governor: without a ground reaction torque the drive torque accelerates a
	// free wheel FOREVER - the powertrain clamps its RPM display at MaxRPM, but the wheel omega
	// itself grew unbounded while jumping / hanging over a grounded axle (thousands of rad/s in
	// telemetry, a violent slip transient on landing, and a locked inter-wheel diff dragging the
	// grounded sibling along). The cap pins the spin at the engine-redline equivalent through
	// the drivetrain, like a rev limiter; 0 in MaxFreeSpinWheelRPM disables the cap. Grounded
	// loaded wheels are untouched: their spin is owned by the STICK / SLIDE contact coupling.
	// ---------------------------------------------------------------
	const bool bFreeSpinning = !bIsGrounded || NormalLoadN <= KINDA_SMALL_NUMBER;
	const float MaxFreeSpinRadPerS = Cfg.MaxFreeSpinWheelRPM * WheelRPMToRadPerS;
	if (bFreeSpinning && MaxFreeSpinRadPerS > KINDA_SMALL_NUMBER &&
		FMath::Abs(WheelAngularVelocity) > MaxFreeSpinRadPerS)
	{
		WheelAngularVelocity = FMath::Sign(WheelAngularVelocity) * MaxFreeSpinRadPerS;
	}

	// ---------------------------------------------------------------
	// Braking / parking DEAD LOCK - the last word of the substep: with the throttle FULLY
	// released (|Throttle| < 0.01), ANY brake channel engaging this wheel (the service brake,
	// or the axle's handbrake channel that merges the parking handbrake and the automatic
	// brake hold) AND the chassis already brought down to a near-standstill
	// (|SpeedAlongRollCmS| < 20 cm/s), the spin is pinned at exactly zero, so braked and
	// parked wheels never windmill or creep on the spot. The pin NEVER fires on the move:
	// while the rover still rolls, the brakes stop the wheel AND the chassis together through
	// the contact patch (the brake-aware stick hold above). Pinning early zeroed omega before
	// the NEXT substep computed its tire forces, freezing the wheels into a locked-wheel ski
	// slide long before the chassis had stopped. The visual spin integration below reads this
	// state directly - the tire mesh freezes with the physics (honest lock-up at a standstill).
	// ---------------------------------------------------------------
	if (FMath::Abs(ThrottleCommand) < StandstillSpinKillThrottleThreshold &&
		FMath::Abs(SpeedAlongRollCmS) < StandstillSpinKillSpeedCmPerS &&
		(BrakeTorqueNm > BrakeHoldTorqueNm || HandbrakeTorqueNm > BrakeHoldTorqueNm))
	{
		WheelAngularVelocity = 0.f;
	}

	// Telemetry slip reference: rolling speed of the last grounded substep (0 when airborne).
	LastRollingOmegaRadPerS = bIsGrounded ? RollingOmega : 0.f;

	// Visual spin angle integrates on the PHYSICS thread (substep-accurate), ALWAYS from the
	// physical wheel angular velocity and from NOTHING else - there is no stick branch that
	// substitutes the chassis travel speed (SpeedAlongRollCmS / WheelRadiusCm) for the spin.
	// While the contact honestly sticks, the stick-zone hold force keeps omega on the rolling
	// speed so the angle tracks the ground travel 1-to-1; while the wheel slips, the mesh
	// spins with the true surplus slip; and when a brake / handbrake / auto-hold dead-locks
	// the wheel (pinned to 0 above), the mesh honestly freezes. UpdateVisualTransform reads it.
	VisualSpinAngleDeg =
		FMath::Fmod(VisualSpinAngleDeg + FMath::RadiansToDegrees(WheelAngularVelocity * SafeDt), 360.f);
}

// ---------------------------------------------------------------------------
// Visual refresh + debug telemetry (component tick, TG_PostUpdateWork)
// ---------------------------------------------------------------------------

void UVehicleWheelComponent::UpdateVisualTransform(float /*DeltaTime*/)
{
	const UVehicleWheelData& Cfg = GetEffectiveConfig();
	if (!TireMesh)
	{
		return;
	}

	// Safety net: apply the axle-driven tire override if it was not applied at BeginPlay yet
	// (game thread only - the async tick never touches render state).
	if (TireMeshOverride && TireMesh->GetStaticMesh() != TireMeshOverride)
	{
		TireMesh->SetStaticMesh(TireMeshOverride);
	}

	const float TravelCm = FMath::Max(Cfg.TravelLengthCm, 1.f);
	const float VisualCompression01 = FMath::Clamp((Cfg.RestLengthCm - SuspensionLengthCm) / TravelCm, 0.f, 1.f);

	// Virtual swing-arm arc: as the suspension compresses, the wheel base also travels
	// slightly along the arm tangent, which reads as a natural suspension arm. Geometry: the
	// excursion is the circle-chord shortening of the arc, normalized to the DESIGNED travel
	// (VisualCompression01, quadratic at low compression), so it saturates EXACTLY at full
	// travel - inside the bump-stop zone the arc cannot grow any further. The magnitude is
	// hard-bounded by |SwingArmArcMaxForwardCm|; the SIGN selects the hinge side per ArmLayout
	// (see UVehicleWheelData). 0 disables the arc entirely.
	const float ArcNorm01 =
		1.f - FMath::Sqrt(FMath::Max(0.f, 1.f - VisualCompression01 * VisualCompression01));
	const float ArcCm = FMath::Abs(Cfg.SwingArmArcMaxForwardCm) * ArcNorm01;
	const float ArcSign = FMath::Sign(Cfg.SwingArmArcMaxForwardCm);
	// Longitudinal layout: the arc runs along the chassis X (identical for both axle sides).
	// Transverse layout: the arc runs ACROSS the chassis and must mirror between the sides -
	// wheels sit at -Y (left) / +Y (right), so "inboard, toward the chassis centerline" is +Y
	// on the non-mirrored (left) wheel and -Y on the mirrored (right) wheel.
	float ArcOffsetX = 0.f;
	float ArcOffsetY = 0.f;
	if (Cfg.ArmLayout == EWheelArmLayout::Transverse)
	{
		ArcOffsetY = ArcCm * ArcSign * (bTireMeshMirrored ? -1.f : 1.f);
	}
	else
	{
		ArcOffsetX = ArcCm * ArcSign;
	}

	// Tire spin (about the wheel axle): VisualSpinAngleDeg integrates on the physics thread
	// inside SimulateSuspension (substep-accurate, always the physical wheel omega), so the
	// mesh rotation always matches the actual wheel movement. Steering yaw + camber below.
	// Camber must MIRROR between the axle sides (the same world-space tilt on both sides leans
	// one wheel outwards and the other inwards): the mirrored (right) wheels are the tuned
	// reference, so the plain (left) wheels get the inverted tilt angle.
	const float CamberSideSign = bTireMeshMirrored ? 1.f : -1.f;
	const float CamberDeg = CamberSideSign * Cfg.CamberAtFullTravelDeg * VisualCompression01;

	const FQuat SteerQuat(FVector::ZAxisVector, FMath::DegreesToRadians(SteerAngleDeg));
	const FQuat SpinQuat(FVector::YAxisVector, FMath::DegreesToRadians(VisualSpinAngleDeg));
	const FQuat CamberQuat(FVector::XAxisVector, FMath::DegreesToRadians(CamberDeg));

	// Mirrored side (right wheels of an axle): the shared tire asset is modeled with its outward
	// face to ONE side, so yaw it 180 deg around the vertical axis. The flip is the INNERMOST
	// factor (mesh-local, applied before spin / camber / steer): the rolling direction stays
	// identical to the non-mirrored side, only the face points the other way (the camber tilt
	// itself is mirrored above via CamberSideSign).
	const FQuat MirrorQuat = bTireMeshMirrored ? FQuat(FVector::ZAxisVector, PI) : FQuat::Identity;

	// Composition order (UE applies the RIGHTMOST factor to the mesh first):
	// Steer * Camber * Spin * Mirror. The spin MUST stay the innermost mesh-local rotation
	// (about the tire's own Y axle), with steer / camber tilting the whole spinning wheel
	// afterwards. The previous Steer * Spin * Camber order applied the spin AFTER the camber
	// tilt, i.e. about the PARENT Y axis instead of the cambered axle: the axle traced a cone of
	// half-angle = camber (Spin(s)*Camber(c)*Y = (sin c*sin s, cos c, sin c*cos s)), so the wheel
	// plane nutated once per revolution - a runout whose amplitude scaled with suspension
	// compression, because CamberDeg = CamberAtFullTravelDeg * Compression01. With the spin
	// innermost the axle stays fixed under rotation and the mesh only spins about it.
	TireMesh->SetRelativeLocation(FVector(ArcOffsetX, ArcOffsetY, -SuspensionLengthCm));
	TireMesh->SetRelativeRotation(SteerQuat * CamberQuat * SpinQuat * MirrorQuat);

	// Debug telemetry moved here from the sweep: DrawDebug* is render-thread work, so it must
	// run on the game thread (TG_PostUpdateWork tick), never inside the async physics tick.
	DrawDebugTelemetry();
}

void UVehicleWheelComponent::TickComponent(float DeltaTime, ELevelTick TickType,
										   FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	// TickComponent only runs when ticking is enabled, so no explicit TickType guard is needed.
	UpdateVisualTransform(DeltaTime);
}

// ---------------------------------------------------------------------------
// Debug telemetry (game thread, single pawn flag)
// ---------------------------------------------------------------------------

FVector UVehicleWheelComponent::GetVisualContactPointWorld() const
{
	// Rendered wheel center: the tire mesh transform is engine-interpolated (Tick Physics Async),
	// so its world location tracks the chassis pose the renderer actually shows this frame.
	const FVector WheelVisualWorld = TireMesh ? TireMesh->GetComponentLocation() : GetComponentLocation();
	const AVehiclePawn* RoverPawn = Cast<AVehiclePawn>(GetOwner());
	const FVector ChassisUp =
		(RoverPawn && RoverPawn->Chassis) ? RoverPawn->Chassis->GetUpVector() : FVector::UpVector;
	// Contact = rendered wheel center lowered by the rolling radius along the chassis vertical.
	const UVehicleWheelData& Cfg = GetEffectiveConfig();
	return WheelVisualWorld - ChassisUp * FMath::Max(Cfg.WheelRadiusCm, 1.f);
}

void UVehicleWheelComponent::DrawDebugTelemetry() const
{
	if (!bDrawTelemetry)
	{
		return;
	}
	const UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}

	// Anchor on the INTERPOLATED VISUAL chain: with Tick Physics Async the engine interpolates
	// scene-component transforms at the render rate, while the physics-thread sweep cache
	// (CachedImpactPoint) steps at the fixed 60 Hz tick - markers/text anchored on the raw
	// contact jumped at speed. UpdateVisualTransform applied the tire mesh transform earlier in
	// this same tick, so its world location IS the rendered wheel center.
	const FVector WheelCenter = TireMesh ? TireMesh->GetComponentLocation() : GetComponentLocation();
	const FVector Contact = GetVisualContactPointWorld();
	const FColor Color = bIsGrounded ? FColor::Green : FColor::Red;

	// Hardpoint / sweep axis come from this component's GT transform: interpolated, smooth.
	const FVector Hardpoint = GetComponentLocation();
	const FVector DownWorld = GetComponentQuat().RotateVector(FVector(0.f, 0.f, -1.f));

	// Foreground depth priority = depth test disabled: the telemetry stays visible through
	// the chassis, terrain and obstacles instead of being occluded by them.
	DrawDebugLine(World, Hardpoint, Contact, Color, false, -1.f, DebugDrawDepthPriority, 1.5f);
	DrawDebugSphere(World, Contact, 6.f, 8, Color, false, -1.f, DebugDrawDepthPriority, 1.5f);

	// Lateral stick anchor (static tread grip): visualize the deflection of the contact patch
	// away from the pinned world anchor while the hold is engaged (rest mode only) - the line
	// length IS the brush spring stretch, its growth means the ceiling mu * Load is near.
	if (bLateralStickEngaged)
	{
		DrawDebugLine(World, Contact, LateralStickAnchorWorld, FColor::Yellow, false, -1.f,
					  DebugDrawDepthPriority, 2.f);
		DrawDebugSphere(World, LateralStickAnchorWorld, 4.f, 8, FColor::Yellow, false, -1.f,
						DebugDrawDepthPriority, 1.f);
	}

	// Longitudinal stick anchor (static parking grip): visualize the deflection of the BRAKED
	// contact patch away from the pinned world anchor while the parking hold is engaged (a
	// braked rover standing on a grade) - the line length IS the tread shear, its growth means
	// the ceiling mu * Load is near (drop / honest slide next).
	if (bLongitudinalStickEngaged)
	{
		DrawDebugLine(World, Contact, LongitudinalAnchorWorld, FColor::Orange, false, -1.f,
					  DebugDrawDepthPriority, 2.f);
		DrawDebugSphere(World, LongitudinalAnchorWorld, 4.f, 8, FColor::Orange, false, -1.f,
						DebugDrawDepthPriority, 1.f);
	}

	// Sweep visualization (same no-depth-test priority): the full sweep axis (rest length plus the
	// wheel-radius surplus, matching UpdateSuspensionSweep), the tire footprint shape and the
	// actual rolling-radius tire circle at the current wheel center.
	const UVehicleWheelData& Cfg = GetEffectiveConfig();
	const float ExtraSweepDepthCm = FMath::Max(0.f, Cfg.WheelRadiusCm - FMath::Max(Cfg.SweepRadiusCm, 1.f));
	const FColor SweepAxisColor(64, 64, 64);
	DrawDebugLine(World, Hardpoint, Hardpoint + DownWorld * (Cfg.RestLengthCm + ExtraSweepDepthCm), SweepAxisColor,
				  false, -1.f, DebugDrawDepthPriority, 0.5f);

	// WheelCenter (declared above) is the rendered tire mesh center, so the rolling-radius
	// circle always matches the visual wheel exactly.
	const float ShapeRadiusCm = FMath::Max(Cfg.SweepRadiusCm, 1.f);
	// Rolling-radius silhouette: when this sphere touches the ground the visual tire mesh does too
	// (the center is kept exactly WheelRadiusCm above the contact).
	DrawDebugSphere(World, WheelCenter, FMath::Max(Cfg.WheelRadiusCm, 1.f), 12, Color, false, -1.f,
					DebugDrawDepthPriority, 0.5f);
	if (Cfg.SweepShape == EWheelSweepShape::Capsule)
	{
		// FCollisionShape capsules run along their local X; UpdateSuspensionSweep() rotates that
		// axis onto the wheel spin axis, so the cap centers sit at +-(HalfHeight - Radius) on it.
		const FQuat SteerQuat = GetComponentQuat() * FQuat(FVector::ZAxisVector, FMath::DegreesToRadians(SteerAngleDeg));
		const FQuat CapsuleQuat = SteerQuat * FQuat(FVector::ZAxisVector, HALF_PI);
		const FVector SpinAxisWorld = CapsuleQuat.RotateVector(FVector(1.f, 0.f, 0.f)).GetSafeNormal();
		const float CapOffsetCm = FMath::Max(FMath::Max(Cfg.CapsuleHalfHeightCm, 0.f) - ShapeRadiusCm, 0.f);
		const FVector CapA = WheelCenter + SpinAxisWorld * CapOffsetCm;
		const FVector CapB = WheelCenter - SpinAxisWorld * CapOffsetCm;
		DrawDebugLine(World, CapA, CapB, Color, false, -1.f, DebugDrawDepthPriority, 1.f);
		DrawDebugSphere(World, CapA, ShapeRadiusCm, 10, Color, false, -1.f, DebugDrawDepthPriority, 0.5f);
		DrawDebugSphere(World, CapB, ShapeRadiusCm, 10, Color, false, -1.f, DebugDrawDepthPriority, 0.5f);
	}
	else
	{
		DrawDebugSphere(World, WheelCenter, ShapeRadiusCm, 10, Color, false, -1.f, DebugDrawDepthPriority, 0.5f);
	}

	// TestBaseActor = nullptr + Duration 0.f: a non-null base actor would ADD its world location
	// to TextLocation (double offset -> jumps).
	// Contact regime suffix: stick / SLIDE plus the rest-mode anchor state (engagement + lateral
	// deflection cm) - the stick anchor is what keeps a parked rover from creeping sideways.
	FString RegimeText = bContactSliding ? TEXT("SLIDE") : TEXT("stick");
	if (bLateralStickEngaged)
	{
		RegimeText += FString::Printf(TEXT(" +anchor %.1fcm"), LateralStickDeflectionCm);
	}
	if (bLongitudinalStickEngaged)
	{
		RegimeText += FString::Printf(TEXT(" +park %.1fcm"), LongitudinalStickDeflectionCm);
	}
	DrawDebugString(World, Contact + FVector(0.f, 0.f, 15.f),
					FString::Printf(TEXT("Comp %d%%  Load %.0fN  mu %.2f  W %.1f  slip %.1f  %s"),
									FMath::RoundToInt(Compression01 * 100.f), NormalLoadN, CurrentSurfaceFriction,
									WheelAngularVelocity, WheelAngularVelocity - LastRollingOmegaRadPerS,
									*RegimeText),
					nullptr, FColor::White, 0.f, true);
}
