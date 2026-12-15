// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehicleWheelComponent.h"
#include "VehicleConfigData.h"

#include "Components/StaticMeshComponent.h"
#include "DrawDebugHelpers.h"
#include "Engine/Scene.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "PhysicsEngine/BodyInstance.h"
#include "UObject/Class.h"

namespace
{
// UE5 native unit conversions: 1 N = 100 kg*cm/s^2, 1 N*m = 10000 kg*cm^2/s^2.
constexpr float NewtonsToNative = 100.0f;
// Torque[N*m] -> force[N] at a radius in cm: F = T * 100 / R.
constexpr float NewtonMetersPerCmToNewtons = 100.0f;
// Force[N] -> torque[N*m] at a radius in cm: T = F * R / 100.
constexpr float NewtonsPerCmToNewtonMeters = 0.01f;
// Kinematic coupling binding the spin to the rolling speed while within the traction limit.
constexpr float RollingCouplingRate = 12.0f;
// Deadzone (cm/s) that smooths the brake direction sign around a standstill.
constexpr float BrakeSpeedDeadzoneCmPerS = 30.0f;
// Damper blow-off limit (cm/s): clamps the damper velocity so that spawn / teleport spikes
// cannot inject a destructive force spike; at such speeds the bump stop dominates anyway.
constexpr float MaxDamperVelocityCmPerS = 1000.0f;
// Compression-velocity guard window: the division for the damper velocity is clamped into
// ~4 ms .. ~33 ms (pathological frames are already neutralized by the one-shot damper freeze
// from AVehiclePawn::CustomPhysics / UVehicleAxleComponent::ResetDamperState). The dt-aware
// stability clamps below use the RAW solver delta instead - their limits depend on the REAL
// solver step, not on the clamped one.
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
	PrimaryComponentTick.TickGroup = TG_PostPhysics;
	SetTickGroup(TG_PostPhysics);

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

void UVehicleWheelComponent::SetAxleConfiguration(UVehicleWheelData* InWheelData, UStaticMesh* InTireMeshOverride)
{
	// Unconditional assignment (null allowed): the axle is the single source of truth, so a null
	// asset must reset BOTH wheels to the shared transient defaults and keep the pair symmetric.
	WheelConfig = InWheelData;
	TireMeshOverride = InTireMeshOverride;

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

void UVehicleWheelComponent::SetAngularVelocity(float RadiansPerSecond)
{
	WheelAngularVelocity = RadiansPerSecond;
}

void UVehicleWheelComponent::SetSprungMassPerWheelKg(float Kilograms)
{
	// Only consumed by the numerical-stability clamps; clamped to a sane non-negative value.
	SprungMassKgPerWheel = FMath::Max(Kilograms, 0.f);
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
	Telemetry.SteerAngleDeg = SteerAngleDeg;
	Telemetry.SurfaceFriction = SurfaceFriction;
	Telemetry.RollingResistance = RollingResistance;
	return Telemetry;
}

void UVehicleWheelComponent::SetTelemetryEnabled(bool bEnabled)
{
	bDrawTelemetry = bEnabled;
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
	CachedPhysMaterial = PhysMaterial;
	if (PhysMaterial)
	{
		// Surface friction from the physical material under the contact patch.
		SurfaceFriction = FMath::Max(PhysMaterial->Friction, 0.05f);
		const UVehicleWheelData& Cfg = GetEffectiveConfig();
		RollingResistance = Cfg.RollingResistanceCurve
								? FMath::Max(Cfg.RollingResistanceCurve->GetFloatValue(PhysMaterial->Friction), 0.f)
								: 1.f;
	}
	else
	{
		SurfaceFriction = 1.f;
		RollingResistance = 1.f;
	}
}

// ---------------------------------------------------------------------------
// Game thread: shape sweep (contact caching)
// ---------------------------------------------------------------------------

void UVehicleWheelComponent::UpdateSuspensionSweep()
{
	EnsureDefaultConfig();
	const UVehicleWheelData& Cfg = GetEffectiveConfig();

	// Safety net: apply the axle-driven tire override if it was not applied at BeginPlay yet.
	if (TireMesh && TireMeshOverride && TireMesh->GetStaticMesh() != TireMeshOverride)
	{
		TireMesh->SetStaticMesh(TireMeshOverride);
	}

	USceneComponent* Root = GetAttachmentRoot();
	UWorld* World = GetWorld();
	if (!Root || !World)
	{
		return;
	}

	const FTransform MyTM = GetComponentTransform();
	const FQuat ComponentQuat = MyTM.GetRotation();
	const FVector DownWorld = ComponentQuat.RotateVector(FVector(0.f, 0.f, -1.f));

	// Cache the chassis-relative geometry for the physics substep (SimulateSuspension):
	// it is re-applied to the CURRENT chassis body transform on the physics thread.
	const FTransform RootTM = Root->GetComponentTransform();
	HardpointOffsetFromChassis = RootTM.InverseTransformPosition(MyTM.GetLocation());
	SuspensionAxisChassisLocal = RootTM.InverseTransformVectorNoScale(DownWorld).GetSafeNormal();

	// Steering is a yaw about the suspension axis: it only rotates the wheel forward direction.
	const FQuat SteeredQuat = ComponentQuat * FQuat(FVector::ZAxisVector, FMath::DegreesToRadians(SteerAngleDeg));
	WheelForwardChassisLocal =
		RootTM.InverseTransformVectorNoScale(SteeredQuat.RotateVector(FVector::ForwardVector)).GetSafeNormal();

	// ---------------------------------------------------------------
	// Shape sweep: the shape represents the tire footprint, so curbs,
	// logs and rocks are rolled over smoothly instead of spiking a ray.
	// ---------------------------------------------------------------
	const FVector Start = MyTM.GetLocation();
	const FVector End = Start + DownWorld * Cfg.RestLengthCm;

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

	FCollisionQueryParams Params(TEXT("VehicleWheelSuspension"), bSweepComplex, GetOwner());

	FHitResult Hit;
	const bool bHit = World->SweepSingleByChannel(Hit, Start, End, SweepRotation, SweepChannel, Shape, Params);

	if (bHit && Hit.bBlockingHit)
	{
		bIsGrounded = true;
		bSweepHitCached = true;
		CachedImpactPoint = Hit.ImpactPoint;
		CachedImpactNormal = Hit.ImpactNormal.GetSafeNormal();
		CachePhysicalMaterial(Hit.PhysMaterial.Get());
		// For sweeps FHitResult::Distance is the distance traveled by the shape center,
		// which is exactly the suspension length (hardpoint -> wheel center).
		SuspensionLengthCm = FMath::Clamp(Hit.Distance, 0.f, Cfg.RestLengthCm);
	}
	else
	{
		bIsGrounded = false;
		bSweepHitCached = false;
		CachedImpactPoint = End;
		CachedImpactNormal = -DownWorld;
		CachedPhysMaterial = nullptr;
		SurfaceFriction = 1.f;
		RollingResistance = 1.f;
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
		UE_LOG(LogTemp, Warning, TEXT("[ROVER] %s sweep: channel=%s grounded=%d length=%.1fcm"), *GetName(),
			   *ChannelName, bIsGrounded ? 1 : 0, SuspensionLengthCm);
	}

	DrawDebugTelemetry(); // game thread only; internally checks the flag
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
}

// ---------------------------------------------------------------------------
// Physics substep (physics thread, called by AVehiclePawn::CustomPhysics)
// ---------------------------------------------------------------------------

void UVehicleWheelComponent::SimulateSuspension(float SolverDeltaTime, FBodyInstance* ChassisBody)
{
	const UVehicleWheelData& Cfg = GetEffectiveConfig();
	if (!ChassisBody || SolverDeltaTime <= KINDA_SMALL_NUMBER)
	{
		return;
	}
	const FTransform BodyTM = ChassisBody->GetUnrealWorldTransform();

	// Suspension axis & hardpoint from the CURRENT chassis body transform (thread-safe).
	const FVector HardpointWorld = BodyTM.TransformPosition(HardpointOffsetFromChassis);
	const FVector DownWorld = BodyTM.TransformVectorNoScale(SuspensionAxisChassisLocal).GetSafeNormal();
	const FVector ForwardWorld = BodyTM.TransformVectorNoScale(WheelForwardChassisLocal).GetSafeNormal();

	// Recompute the suspension length against the cached world contact point.
	float LengthCm = Cfg.RestLengthCm;
	if (bSweepHitCached)
	{
		const float ToContactCm = FVector::DotProduct(CachedImpactPoint - HardpointWorld, DownWorld);
		// Subtract the shape contact offset so flat ground reproduces the sweep length exactly;
		// on curb edges this term shrinks smoothly (the tire climbs the obstacle).
		const float ContactOffsetCm =
			Cfg.SweepRadiusCm * FMath::Max(0.f, -FVector::DotProduct(DownWorld, CachedImpactNormal));
		LengthCm = FMath::Clamp(ToContactCm - ContactOffsetCm, 0.f, Cfg.RestLengthCm);
	}
	SuspensionLengthCm = LengthCm;

	// Compression & damper velocity (cm, cm/s). Compression is x = RestLength - Length, so the
	// compression velocity is the NEGATED length rate: positive while the suspension compresses.
	// The velocity division uses the clamped SafeDt (guards against ~zero / huge frames); the
	// RAW solver delta is reserved for the stability clamps below. One-shot freeze after a
	// pathological frame (pause / Alt+Tab, see ResetDamperDelta): the damper sees zero velocity
	// for that substep, so it cannot fire a phantom impulse.
	const float SafeDt = FMath::Clamp(SolverDeltaTime, MinSafeSubstepDeltaTime, MaxSafeSubstepDeltaTime);
	const float CompressionCm = FMath::Max(0.f, Cfg.RestLengthCm - LengthCm);
	const float CompressionVelocityCmPerS =
		bFreezeDamperNextSubstep
			? 0.f
			: FMath::Clamp((LastSuspensionLengthCm - LengthCm) / SafeDt, -MaxDamperVelocityCmPerS,
						   MaxDamperVelocityCmPerS);
	bFreezeDamperNextSubstep = false;
	LastSuspensionLengthCm = LengthCm;
	LastCompressionVelocityCmPerS = CompressionVelocityCmPerS;
	Compression01 = FMath::Clamp(CompressionCm / FMath::Max(Cfg.TravelLengthCm, 1.f), 0.f, 1.f);

	// ---------------------------------------------------------------
	// Numerical-stability clamps against the REAL solver step. The suspension is an explicit
	// spring-damper: semi-implicit Euler integration explodes once c * dt / m >= 2 (damper) or
	// w * dt >= 2 (spring, w = sqrt(k / m)). Both thresholds sit just below MaxPhysicsDeltaTime
	// (1/30 s), which is exactly why a throttled / unfocused-editor frame shook the rover apart.
	// The clamps use the per-wheel sprung mass share (a conservative lower bound of the true
	// contact-point effective mass) and are a NO-OP for dt <= 1/60 s with the default tuning.
	// ---------------------------------------------------------------
	const float MassKg = (SprungMassKgPerWheel > KINDA_SMALL_NUMBER)
		? SprungMassKgPerWheel
		: ChassisBody->GetBodyMass() / 8.0f; // fallback: the 8-wheel project layout
	const float DamperRateLimit = DamperStabilityMargin * 2.0f * MassKg / (100.0f * SolverDeltaTime);
	// Static-support floor for the total spring budget: the suspension must still hold its weight
	// share within the designed travel at extreme deltas, otherwise the chassis sags onto the
	// ground and the collision solver starts fighting the springs (rocking / flipping on
	// throttled frames). 2x weight share / travel ~ the ride sits at half travel at worst.
	const float SpringRateFloorNPerCm = (2.0f * MassKg * 9.81f) / FMath::Max(Cfg.TravelLengthCm, 1.0f);
	const float SpringRateLimitTotal = FMath::Max(
		MassKg * FMath::Square(SpringStabilityMargin * 2.0f / SolverDeltaTime) / 100.0f,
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
	// ---------------------------------------------------------------
	float SuspensionForceN = SpringRateNPerCm * CompressionCm + DamperRateNPerCmPerS * CompressionVelocityCmPerS;
	const float OverTravelCm = CompressionCm - Cfg.TravelLengthCm;
	if (OverTravelCm > 0.f)
	{
		// Bump stop: extra stiff spring beyond the designed travel.
		SuspensionForceN += BumpStopRateNPerCm * OverTravelCm;
	}
	SuspensionForceN = FMath::Max(0.f, SuspensionForceN); // the suspension can only push
	// Mass-relative safety ceiling: a light rover must not be launched into orbit by the bump
	// stop (MaxSuspensionForceN is set by the pawn from the chassis mass; 0 = uncapped).
	if (MaxSuspensionForceN > KINDA_SMALL_NUMBER)
	{
		SuspensionForceN = FMath::Min(SuspensionForceN, MaxSuspensionForceN);
	}
	NormalLoadN = SuspensionForceN;

	const FVector ContactPoint = bSweepHitCached ? CachedImpactPoint : (HardpointWorld + DownWorld * LengthCm);
	if (bIsGrounded && SuspensionForceN > KINDA_SMALL_NUMBER)
	{
		// Force on the chassis pushes away from the ground. N -> native (* 100.f).
		ChassisBody->AddForceAtPosition(-DownWorld * (SuspensionForceN * NewtonsToNative), ContactPoint);
	}

	// ---------------------------------------------------------------
	// Tire forces: longitudinal (drive, brake, rolling resistance) + lateral grip (N).
	// ---------------------------------------------------------------
	float AppliedForceN = 0.f;
	float LateralForceN = 0.f;
	float RollingOmega = WheelAngularVelocity;
	if (bIsGrounded && NormalLoadN > KINDA_SMALL_NUMBER)
	{
		const FVector BodyVelocity = ChassisBody->GetUnrealWorldVelocity();
		const FVector BodyOmega = ChassisBody->GetUnrealWorldAngularVelocityInRadians();
		const FVector ContactVelocity =
			BodyVelocity + FVector::CrossProduct(BodyOmega, ContactPoint - ChassisBody->GetCOMPosition());
		const float SpeedAlongRollCmS = FVector::DotProduct(ContactVelocity, ForwardWorld);

		// Wheel lateral axis: the steered wheel rolls along ForwardWorld, slides along RightWorld.
		const FVector RightWorld = FVector::CrossProduct(ForwardWorld, DownWorld).GetSafeNormal();
		const float LateralSpeedCmS = FVector::DotProduct(ContactVelocity, RightWorld);

		const float WheelRadiusCm = FMath::Max(Cfg.WheelRadiusCm, 1.f);
		// Requested drive force: T[N*m] -> N at a radius in cm: F = T * 100 / R.
		float RequestedForceN = DriveTorqueNm * NewtonMetersPerCmToNewtons / WheelRadiusCm;
		// Brake opposes the ground speed (soft sign to avoid jitter around a standstill).
		const float BrakeDirection = FMath::Clamp(SpeedAlongRollCmS / BrakeSpeedDeadzoneCmPerS, -1.f, 1.f);
		RequestedForceN -= BrakeDirection * BrakeTorqueNm * NewtonMetersPerCmToNewtons / WheelRadiusCm;
		// Rolling resistance always opposes the motion, scaled by the surface multiplier.
		RequestedForceN -=
			FMath::Sign(SpeedAlongRollCmS) * Cfg.RollingResistanceCoeff * RollingResistance * NormalLoadN;

		// Friction circle: longitudinal and lateral demands share the available grip. Without the
		// lateral term nothing resists sideways slip and the rover drifts like on ice: braking
		// only fights the forward component of the velocity.
		const float TractionLimitN = FMath::Max(SurfaceFriction * NormalLoadN, 0.f);
		AppliedForceN = FMath::Clamp(RequestedForceN, -TractionLimitN, TractionLimitN);
		const float LateralSaturationSpeed = FMath::Max(Cfg.LateralGripSpeedCmPerS, 1.f);
		const float LateralDemandN = -LateralSpeedCmS * (TractionLimitN / LateralSaturationSpeed);
		LateralForceN = FMath::Clamp(LateralDemandN, -TractionLimitN, TractionLimitN);
		const float CombinedAbsN = FMath::Sqrt(AppliedForceN * AppliedForceN + LateralForceN * LateralForceN);
		if (CombinedAbsN > TractionLimitN)
		{
			// Combined slip exceeds the circle: scale both components down to the limit.
			const float GripScale = TractionLimitN / CombinedAbsN;
			AppliedForceN *= GripScale;
			LateralForceN *= GripScale;
		}

		// Force on the chassis at the contact patch. N -> native (* 100.f).
		const FVector TireForce = ForwardWorld * (AppliedForceN * NewtonsToNative) +
										  RightWorld * (LateralForceN * NewtonsToNative);
		ChassisBody->AddForceAtPosition(TireForce, ContactPoint);

		// Kinematic rolling speed (cm/s -> rad/s through the radius in cm).
		RollingOmega = SpeedAlongRollCmS / WheelRadiusCm;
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
	const float BrakeDeltaOmega = BrakeTorqueNm / FMath::Max(Cfg.WheelInertia, 0.01f) * SafeDt;
	const float BrakingDeltaOmega = FMath::Min(BrakeDeltaOmega, FMath::Abs(WheelAngularVelocity));
	WheelAngularVelocity -= FMath::Sign(WheelAngularVelocity) * BrakingDeltaOmega;

	if (bIsGrounded)
	{
		// Static friction binds the spin to the rolling speed while within the traction limit;
		// any surplus (wheelspin / lock-up) survives as slip because the coupling is finite.
		WheelAngularVelocity = FMath::FInterpTo(WheelAngularVelocity, RollingOmega, SafeDt, RollingCouplingRate);
	}
}

// ---------------------------------------------------------------------------
// Post-physics visuals (component tick, TG_PostPhysics)
// ---------------------------------------------------------------------------

void UVehicleWheelComponent::UpdateVisualTransform(float DeltaTime)
{
	const UVehicleWheelData& Cfg = GetEffectiveConfig();
	if (!TireMesh)
	{
		return;
	}

	const float TravelCm = FMath::Max(Cfg.TravelLengthCm, 1.f);
	const float VisualCompression01 = FMath::Clamp((Cfg.RestLengthCm - SuspensionLengthCm) / TravelCm, 0.f, 1.f);

	// Virtual swing-arm arc: as the suspension compresses, the wheel base also travels
	// slightly along the arm tangent, which reads as a natural suspension arc.
	const float DropCm = FMath::Max(0.f, Cfg.RestLengthCm - SuspensionLengthCm);
	const float ArmSin = FMath::Clamp(DropCm / FMath::Max(Cfg.SwingArmLengthCm, 1.f), -1.f, 1.f);
	const float ArmAngleRad = FMath::FastAsin(ArmSin);
	const float ArcOffsetCm = Cfg.SwingArmLengthCm * (1.f - FMath::Cos(ArmAngleRad));

	// Tire spin (about the wheel axle) + steering yaw + camber roll with compression.
	VisualSpinAngleDeg =
		FMath::Fmod(VisualSpinAngleDeg + FMath::RadiansToDegrees(WheelAngularVelocity) * DeltaTime, 360.f);
	const float CamberDeg = Cfg.CamberAtFullTravelDeg * VisualCompression01;

	const FQuat SteerQuat(FVector::ZAxisVector, FMath::DegreesToRadians(SteerAngleDeg));
	const FQuat SpinQuat(FVector::YAxisVector, FMath::DegreesToRadians(VisualSpinAngleDeg));
	const FQuat CamberQuat(FVector::XAxisVector, FMath::DegreesToRadians(CamberDeg));

	// Mirrored side (right wheels of an axle): the shared tire asset is modeled with its outward
	// face to ONE side, so yaw it 180 deg around the vertical axis. The flip is the INNERMOST
	// factor (mesh-local, applied before spin / camber / steer): the rolling direction and the
	// camber tilt stay identical to the non-mirrored side, only the face points the other way.
	const FQuat MirrorQuat = bTireMeshMirrored ? FQuat(FVector::ZAxisVector, PI) : FQuat::Identity;

	TireMesh->SetRelativeLocation(FVector(ArcOffsetCm, 0.f, -SuspensionLengthCm));
	TireMesh->SetRelativeRotation(SteerQuat * SpinQuat * CamberQuat * MirrorQuat);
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

	const FVector Hardpoint = GetComponentLocation();
	const FVector DownWorld = GetComponentQuat().RotateVector(FVector(0.f, 0.f, -1.f));
	const FVector Contact = bSweepHitCached ? CachedImpactPoint : (Hardpoint + DownWorld * SuspensionLengthCm);
	const FColor Color = bIsGrounded ? FColor::Green : FColor::Red;

	// Foreground depth priority = depth test disabled: the telemetry stays visible through
	// the chassis, terrain and obstacles instead of being occluded by them.
	DrawDebugLine(World, Hardpoint, Contact, Color, false, -1.f, DebugDrawDepthPriority, 1.5f);
	DrawDebugSphere(World, Contact, 6.f, 8, Color, false, -1.f, DebugDrawDepthPriority, 1.5f);

	// Sweep visualization (same no-depth-test priority): the full rest-length sweep axis plus
	// the tire footprint shape at the current wheel center.
	const UVehicleWheelData& Cfg = GetEffectiveConfig();
	const FColor SweepAxisColor(64, 64, 64);
	DrawDebugLine(World, Hardpoint, Hardpoint + DownWorld * Cfg.RestLengthCm, SweepAxisColor, false, -1.f,
				  DebugDrawDepthPriority, 0.5f);

	const FVector WheelCenter = Hardpoint + DownWorld * FMath::Clamp(SuspensionLengthCm, 0.f, Cfg.RestLengthCm);
	const float ShapeRadiusCm = FMath::Max(Cfg.SweepRadiusCm, 1.f);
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

	DrawDebugString(World, Contact + FVector(0.f, 0.f, 15.f),
					FString::Printf(TEXT("Comp %d%%  Load %.0fN  W %.1frad/s  Mu %.2f"),
									FMath::RoundToInt(Compression01 * 100.f), NormalLoadN, WheelAngularVelocity,
									SurfaceFriction),
					nullptr, FColor::White, 0.f, true);
}
