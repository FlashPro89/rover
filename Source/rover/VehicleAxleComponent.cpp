// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehicleAxleComponent.h"
#include "VehiclePawn.h"
#include "VehiclePhysicsThread.h"
#include "VehicleWheelComponent.h"

#include "DrawDebugHelpers.h"
#include "Engine/Scene.h"
#include "Engine/World.h"

namespace
{
constexpr float NewtonsToNative = 100.0f; // 1 N = 100 kg*cm/s^2
// Alt+Tab / hitch guard window for the substep delta: the spring-damper integration stays
// numerically stable only within ~4 ms .. ~33 ms. Wider deltas are clamped into the window;
// frames beyond 0.1 s (pause, window focus loss) or ~zero additionally zero the damper velocity.
constexpr float MinSafeSubstepDeltaTime = 1.0f / 240.0f;
constexpr float MaxSafeSubstepDeltaTime = 1.0f / 30.0f;
constexpr float PathologicalSubstepDeltaTime = 0.1f;
// Hard vertical-force ceiling per wheel: MaxWheelVerticalGForce g of the chassis weight share
// (GravityCmPerS2 = 980 cm/s^2 in UE units). Numerical-stability net for extreme impacts,
// independent of the Blueprint-tunable MaxSuspensionGForce.
constexpr float MaxWheelVerticalGForce = 3.5f;
constexpr float GravityCmPerS2 = 980.0f;
// Center-lock speed-sync weight floor per wheel, Newtons: an airborne / unloaded wheel keeps a
// small share of the coupling weight (~5% of a loaded wheel) so a hanging axle is still dragged
// to the common drivetrain omega by the rigid center-diff chain.
constexpr float CenterLockUnloadedWheelLoadFloorN = 200.0f;
// Debug geometry depth priority: SDPG_Foreground renders with the depth test disabled, so the
// axle telemetry line stays visible through the chassis and terrain.
constexpr uint8 DebugDrawDepthPriority = SDPG_Foreground;
} // namespace

UVehicleAxleComponent::UVehicleAxleComponent()
{
	// Fixed left/right pair; hardpoints are refreshed again in BeginPlay so that
	// Blueprint-edited TrackWidthCm values are honored.
	LeftWheel = CreateDefaultSubobject<UVehicleWheelComponent>(TEXT("LeftWheel"));
	LeftWheel->SetupAttachment(this);
	RightWheel = CreateDefaultSubobject<UVehicleWheelComponent>(TEXT("RightWheel"));
	RightWheel->SetupAttachment(this);
	PlaceWheels();
}

void UVehicleAxleComponent::BeginPlay()
{
	// Symmetric wheel configuration BEFORE Super::BeginPlay(): both wheels must already share
	// the same tuning asset / tire mesh before any engine or physics bootstrap touches them.
	ApplySharedWheelConfiguration();
	Super::BeginPlay();
	PlaceWheels();
	ComputeHardForceCap();
}

// ---------------------------------------------------------------------------
// Hard vertical-force ceiling (numerical stability)
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::ComputeHardForceCap()
{
	HardVerticalForceCapN = 0.f;
	const AVehiclePawn* OwnerPawn = Cast<AVehiclePawn>(GetOwner());
	if (!OwnerPawn)
	{
		return; // no pawn owner: the tuned cap from SetMaxSuspensionForceN stays in charge
	}
	// 3.5 g of the chassis weight share per wheel in native force units (kg*cm/s^2):
	// 3.5 * ChassisMassKg * 980 / TotalWheels, cached in Newtons (/ NewtonsToNative).
	TArray<UVehicleAxleComponent*> AllAxles;
	OwnerPawn->GetComponents<UVehicleAxleComponent>(AllAxles);
	const int32 TotalWheels = FMath::Max(AllAxles.Num() * 2, 1);
	HardVerticalForceCapN = MaxWheelVerticalGForce * OwnerPawn->ChassisMassKg * GravityCmPerS2 /
							static_cast<float>(TotalWheels) / NewtonsToNative;
}

// ---------------------------------------------------------------------------
// Shared wheel configuration
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::ApplySharedWheelConfiguration()
{
	// Both wheels receive the SAME pointers / sweep settings, so the pair stays perfectly
	// symmetric. Runtime only (BeginPlay): mutating the subobject properties inside
	// PostEditChangeProperty or OnRegister would trip ensure() / dirty the package straight
	// from the Details panel.
	if (LeftWheel)
	{
		LeftWheel->SetAxleConfiguration(WheelData, TireMeshOverride, SweepChannel, bSweepComplex);
		LeftWheel->SetTireMeshMirrored(false); // left = shared tire mesh as modeled
	}
	if (RightWheel)
	{
		RightWheel->SetAxleConfiguration(WheelData, TireMeshOverride, SweepChannel, bSweepComplex);
		// The shared tire mesh shows its molded face outwards on one side only: mirror the right
		// one (visual-only 180 deg yaw) so the pair never exposes the backface from outside.
		RightWheel->SetTireMeshMirrored(bMirrorRightTireMesh);
	}
}

#if WITH_EDITOR
void UVehicleAxleComponent::PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent)
{
	Super::PostEditChangeProperty(PropertyChangedEvent);
	if (PropertyChangedEvent.Property &&
		PropertyChangedEvent.Property->GetFName() == GET_MEMBER_NAME_CHECKED(UVehicleAxleComponent, TrackWidthCm))
	{
		PlaceWheels();
	}
}
#endif

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::PlaceWheels()
{
	const float HalfTrack = TrackWidthCm * 0.5f;
	if (LeftWheel)
	{
		LeftWheel->SetRelativeLocation(FVector(0.f, -HalfTrack, 0.f)); // left = -Y
	}
	if (RightWheel)
	{
		RightWheel->SetRelativeLocation(FVector(0.f, HalfTrack, 0.f)); // right = +Y
	}
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::SetSteerAngle(float Degrees, float WheelBaseCm)
{
	// Magnitude of the limit: the SIGN of MaxSteerAngleDeg is a phase flag (counter-phase axle),
	// not an asymmetric range - the absolute-degree API clamps to +/-|limit| either way.
	const float MaxSteer = FMath::Abs(MaxSteerAngleDeg);
	SteerAngleDeg = FMath::Clamp(Degrees, -MaxSteer, MaxSteer);

	float LeftAngleDeg = SteerAngleDeg;
	float RightAngleDeg = SteerAngleDeg;

	if (!FMath::IsNearlyZero(SteerAngleDeg) && LeftWheel && RightWheel)
	{
		// Perfect-Ackermann geometry (simplified bicycle model):
		//   tan(inner) = L / (L / tan(steer) - W/2)
		//   tan(outer) = L / (L / tan(steer) + W/2)
		const float Track = FMath::Max(TrackWidthCm, 1.f);
		const float WheelBase = FMath::Max(WheelBaseCm, 1.f);
		const float TanSteer = FMath::Tan(FMath::DegreesToRadians(SteerAngleDeg));

		// Signed distance from the turn center line to the axle center.
		float RadiusToCenter = WheelBase / TanSteer;
		const float MinRadius = Track; // keep the turn geometry outside the track width
		if (FMath::Abs(RadiusToCenter) < MinRadius)
		{
			RadiusToCenter = (RadiusToCenter >= 0.f) ? MinRadius : -MinRadius;
		}

		const float HalfTrack = Track * 0.5f;
		const float InnerAngleDeg = FMath::RadiansToDegrees(FMath::Atan(WheelBase / (RadiusToCenter - HalfTrack)));
		const float OuterAngleDeg = FMath::RadiansToDegrees(FMath::Atan(WheelBase / (RadiusToCenter + HalfTrack)));

		// AckermannFactor: 0 = parallel steering, 1 = perfect Ackermann.
		const bool bLeftIsInner = SteerAngleDeg > 0.f; // positive steer = left turn
		LeftAngleDeg = FMath::Lerp(SteerAngleDeg, bLeftIsInner ? InnerAngleDeg : OuterAngleDeg,
								   FMath::Clamp(AckermannFactor, 0.f, 1.f));
		RightAngleDeg = FMath::Lerp(SteerAngleDeg, bLeftIsInner ? OuterAngleDeg : InnerAngleDeg,
									FMath::Clamp(AckermannFactor, 0.f, 1.f));
	}

	if (LeftWheel)
	{
		LeftWheel->SetSteerAngle(LeftAngleDeg);
	}
	if (RightWheel)
	{
		RightWheel->SetSteerAngle(RightAngleDeg);
	}
}

void UVehicleAxleComponent::SetSteerAngleNormalized(float NormalizedCommand, float WheelBaseCm)
{
	// Synchronized multi-axle steering: scale the shared -1..1 command by THIS axle's own limit,
	// so every steerable axle starts, ramps and reaches full lock at the same input. The old
	// absolute-command distribution clamped each axle mid-ramp, which made axles with different
	// MaxSteerAngleDeg hit full lock at different times.
	// SIGNED multiply: a NEGATIVE MaxSteerAngleDeg mirrors the command (counter-phase rear
	// steering) while keeping the same synchronized ramp and the same |limit| at full lock. The
	// old FMath::Max(limit, 0) floored negative limits to 0 and silently made counter-steering
	// rear axles non-steerable.
	SetSteerAngle(FMath::Clamp(NormalizedCommand, -1.f, 1.f) * MaxSteerAngleDeg, WheelBaseCm);
}

void UVehicleAxleComponent::SetAxleDiffLocked(bool bLocked)
{
	if (bAxleDiffLocked == bLocked)
	{
		return;
	}
	bAxleDiffLocked = bLocked;
	// Rare toggle event, applied on the physics thread from the pawn's control snapshot (same
	// logging style as the gearbox / center-diff lines - fires once per key press).
	UE_LOG(LogTemp, Warning, TEXT("[ROVER] axle diff: %s"), bLocked ? TEXT("LOCKED") : TEXT("open"));
}

void UVehicleAxleComponent::SetDriveTorque(float TorquePerWheelNm)
{
	if (LeftWheel)
	{
		LeftWheel->SetDriveTorque(TorquePerWheelNm);
	}
	if (RightWheel)
	{
		RightWheel->SetDriveTorque(TorquePerWheelNm);
	}
}

void UVehicleAxleComponent::SetThrottleCommand(float SignedThrottle)
{
	if (LeftWheel)
	{
		LeftWheel->SetThrottleCommand(SignedThrottle);
	}
	if (RightWheel)
	{
		RightWheel->SetThrottleCommand(SignedThrottle);
	}
}

void UVehicleAxleComponent::SetBrakeTorque(float TorquePerWheelNm)
{
	if (LeftWheel)
	{
		LeftWheel->SetBrakeTorque(TorquePerWheelNm);
	}
	if (RightWheel)
	{
		RightWheel->SetBrakeTorque(TorquePerWheelNm);
	}
}

void UVehicleAxleComponent::SetHandbrakeTorque(float TorquePerWheelNm)
{
	if (LeftWheel)
	{
		LeftWheel->SetHandbrakeTorque(TorquePerWheelNm);
	}
	if (RightWheel)
	{
		RightWheel->SetHandbrakeTorque(TorquePerWheelNm);
	}
}

// ---------------------------------------------------------------------------
// Queries
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::SetMaxSuspensionForceN(float Newtons)
{
	// Stored, not pushed: SimulateAxle derives the effective per-wheel ceiling (tuned cap vs the
	// hard numerical cap) every substep before the wheel forces are applied.
	TunedMaxSuspensionForceN = Newtons;
}

void UVehicleAxleComponent::SetChassisPhysicsContext(const FPhysicsActorHandle& InChassisHandle,
													 float InChassisMassKgFallback)
{
	// Game thread (AVehiclePawn::BeginPlay): cache the chassis handle for the physics-thread
	// coupling forces and push the context into both wheels. CacheChassisLocalGeometry also
	// refreshes the static chassis-relative geometry and warms the transient wheel config so
	// the physics thread never runs the lazy NewObject path.
	ChassisPhysicsActorHandle = InChassisHandle;
	if (LeftWheel)
	{
		LeftWheel->SetChassisPhysicsContext(InChassisHandle, InChassisMassKgFallback);
		LeftWheel->CacheChassisLocalGeometry();
	}
	if (RightWheel)
	{
		RightWheel->SetChassisPhysicsContext(InChassisHandle, InChassisMassKgFallback);
		RightWheel->CacheChassisLocalGeometry();
	}
}

void UVehicleAxleComponent::ResetDamperState()
{
	// Previous compression := current compression on both wheels: the next suspension tick
	// computes zero damper velocity, so a pathological delta (pause / Alt+Tab on a setup without
	// the fixed async step) cannot inject a phantom impulse. Physics thread only (SimulateAxle).
	if (LeftWheel)
	{
		LeftWheel->ResetDamperDelta();
	}
	if (RightWheel)
	{
		RightWheel->ResetDamperDelta();
	}
}

void UVehicleAxleComponent::SetSprungMassPerWheelKg(float Kilograms)
{
	// Forwarded once (static data): both wheels use it for the dt-aware stability clamps.
	if (LeftWheel)
	{
		LeftWheel->SetSprungMassPerWheelKg(Kilograms);
	}
	if (RightWheel)
	{
		RightWheel->SetSprungMassPerWheelKg(Kilograms);
	}
}

float UVehicleAxleComponent::GetAverageAngularVelocity() const
{
	if (LeftWheel && RightWheel)
	{
		return (LeftWheel->GetAngularVelocity() + RightWheel->GetAngularVelocity()) * 0.5f;
	}
	if (LeftWheel)
	{
		return LeftWheel->GetAngularVelocity();
	}
	if (RightWheel)
	{
		return RightWheel->GetAngularVelocity();
	}
	return 0.f;
}

int32 UVehicleAxleComponent::GetGroundedWheelCount() const
{
	int32 Count = 0;
	if (LeftWheel && LeftWheel->IsGrounded())
	{
		++Count;
	}
	if (RightWheel && RightWheel->IsGrounded())
	{
		++Count;
	}
	return Count;
}

void UVehicleAxleComponent::SetTelemetryEnabled(bool bEnabled)
{
	bDrawTelemetry = bEnabled;
	if (LeftWheel)
	{
		LeftWheel->SetTelemetryEnabled(bEnabled);
	}
	if (RightWheel)
	{
		RightWheel->SetTelemetryEnabled(bEnabled);
	}
}

// ---------------------------------------------------------------------------
// Pipeline
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::UpdateSuspensionSweeps(Chaos::FRigidBodyHandle_Internal* ChassisPTBody)
{
	// PHYSICS THREAD: both wheels sweep against the physics scene (FPhysicsInterface::
	// GeomSweepSingle, chassis actor ignored) using the solver pose of THIS fixed async tick
	// (ChassisPTBody->X()/R(), passed down from the pawn). Debug drawing lives on the game
	// thread (AVehiclePawn::Tick -> DrawDebugTelemetry).
	if (LeftWheel)
	{
		LeftWheel->UpdateSuspensionSweep(ChassisPTBody);
	}
	if (RightWheel)
	{
		RightWheel->UpdateSuspensionSweep(ChassisPTBody);
	}
}

float UVehicleAxleComponent::ComputeEffectiveSuspensionCapN() const
{
	float CapN = TunedMaxSuspensionForceN; // 0 = uncapped (tuned side)
	if (HardVerticalForceCapN > KINDA_SMALL_NUMBER)
	{
		CapN =
			(CapN > KINDA_SMALL_NUMBER) ? FMath::Min(CapN, HardVerticalForceCapN) : HardVerticalForceCapN;
	}
	return CapN;
}

void UVehicleAxleComponent::SimulateAxle(float FixedDeltaTime, Chaos::FRigidBodyHandle_Internal* ChassisPTBody)
{
	if (!ChassisPTBody)
	{
		return; // no live solver body this tick (defense in depth: the wheels guard too)
	}
	// The async step is FIXED (1/60 s), so this guard is inert during normal runs - it stays as
	// defense in depth for exotic setups without the fixed step: on a pathological delta
	// (dt > 0.1 s or ~zero) zero the damper velocity so no phantom impulse is injected; SafeDt
	// below guards the compression-velocity / coupling math.
	const bool bPathologicalDeltaTime =
		FixedDeltaTime > PathologicalSubstepDeltaTime || FixedDeltaTime <= KINDA_SMALL_NUMBER;
	const float SafeDt = FMath::Clamp(FixedDeltaTime, MinSafeSubstepDeltaTime, MaxSafeSubstepDeltaTime);
	if (bPathologicalDeltaTime)
	{
		ResetDamperState();
	}

	// Numerical-stability ceiling: ONE wheel's total vertical force (spring + damper + bump stop)
	// never exceeds the effective cap, even on an extreme impact.
	const float EffectiveCapN = ComputeEffectiveSuspensionCapN();
	if (LeftWheel)
	{
		LeftWheel->MaxSuspensionForceN = EffectiveCapN;
	}
	if (RightWheel)
	{
		RightWheel->MaxSuspensionForceN = EffectiveCapN;
	}

	// 1) Fresh suspension sweeps against the CURRENT solver pose, then the spring / damper /
	//    bump-stop + tire forces of both wheels accumulated straight into the physics-thread
	//    solver body (pose / velocity / mass reads + AddForce / AddTorque, no GT wrappers).
	UpdateSuspensionSweeps(ChassisPTBody);
	if (LeftWheel)
	{
		LeftWheel->SimulateSuspension(FixedDeltaTime, ChassisPTBody);
	}
	if (RightWheel)
	{
		RightWheel->SimulateSuspension(FixedDeltaTime, ChassisPTBody);
	}
	// 2) AxleDependency force transfer (anti-roll bar / solid axle beam), capped like the
	//    suspension itself so an extreme articulation spike cannot bypass the ceiling.
	ApplyCouplingForces(EffectiveCapN, ChassisPTBody);
	// 3) Inter-wheel differential lock.
	CoupleWheelSpeeds(SafeDt);
}

// ---------------------------------------------------------------------------
// AxleDependency coupling (anti-roll bar / solid beam)
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::ApplyCouplingForces(float MaxForcePerWheelN,
												Chaos::FRigidBodyHandle_Internal* ChassisPTBody)
{
	if (!ChassisPTBody || !LeftWheel || !RightWheel)
	{
		return;
	}
	const float Dependency = FMath::Clamp(AxleDependency, 0.f, 1.f);
	if (Dependency <= KINDA_SMALL_NUMBER)
	{
		return; // 0.0 = fully independent suspension
	}

	// AxleDependency regimes:
	//   0.1 - 0.4 : anti-roll bar force transfer (fades in over 0.0-0.1, fades out 0.45-0.8)
	//   0.8 - 1.0 : solid axle beam (fades in over 0.5-0.9, doubled coupling stiffness)
	const float ArbWeight =
		FMath::SmoothStep(0.f, 0.1f, Dependency) * (1.f - FMath::SmoothStep(0.45f, 0.8f, Dependency));
	const float BeamWeight = FMath::SmoothStep(0.5f, 0.9f, Dependency);
	const float CouplingWeight = ArbWeight + 2.f * BeamWeight;
	if (CouplingWeight <= KINDA_SMALL_NUMBER)
	{
		return;
	}

	// Force proportional to the left/right compression difference: it loads the more
	// compressed wheel and unloads the other, resisting roll (net vertical force stays 0).
	// The +F / -F pair is applied together whenever EITHER wheel is grounded: one wheel leaving
	// the ground can no longer turn the coupling into a one-sided vertical lift (hidden pump).
	// Clamped to the same per-wheel vertical ceiling as the suspension itself: the hard cap
	// keeps an extreme articulation spike from bypassing the numerical-stability limit.
	const float DeltaCompressionCm = LeftWheel->GetCompressionCm() - RightWheel->GetCompressionCm();
	float TransferForceN = AntiRollBarStiffnessNPerCm * DeltaCompressionCm * CouplingWeight;
	if (MaxForcePerWheelN > KINDA_SMALL_NUMBER)
	{
		TransferForceN = FMath::Clamp(TransferForceN, -MaxForcePerWheelN, MaxForcePerWheelN);
	}
	if (FMath::IsNearlyZero(TransferForceN))
	{
		return;
	}

	// The Up vector comes from the CURRENT solver pose (physics-thread R()), and both transfer
	// forces (+F at the left contact, -F at the right contact) are accumulated straight into
	// the solver body of this tick: AddForce at the CoM + torque about the CoM per point
	// (native kg*cm/s^2). The +F / -F pair keeps the net vertical force at zero - only the
	// roll-resisting torque survives.
	const FVector UpWorld = RoverPhysicsThread::ToQuat(ChassisPTBody->R()).RotateVector(FVector::UpVector);
	if (LeftWheel->IsGrounded() || RightWheel->IsGrounded())
	{
		RoverPhysicsThread::AddForceAtPosition(ChassisPTBody, UpWorld * (TransferForceN * NewtonsToNative),
											   LeftWheel->GetContactPointWorld());
	}
	if (LeftWheel->IsGrounded() || RightWheel->IsGrounded())
	{
		RoverPhysicsThread::AddForceAtPosition(ChassisPTBody, -UpWorld * (TransferForceN * NewtonsToNative),
											   RightWheel->GetContactPointWorld());
	}
}

// ---------------------------------------------------------------------------
// Inter-wheel differential lock
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::CoupleWheelSpeeds(float /*DeltaTime*/)
{
	if (!bAxleDiffLocked || !LeftWheel || !RightWheel)
	{
		return; // open inter-wheel differential: the spins stay independent
	}

	// Locked inter-wheel differential: HARD spin equalization - both omegas are forced to the
	// exact average ((LeftOmega + RightOmega) * 0.5) with no interpolation lag. The old soft
	// blend (FInterpTo, rate 25) let a diagonally hung rover keep spinning the airborne wheel
	// against the loaded one for several ticks; the hard set makes the loaded wheel drag the
	// spinning one to the same speed within ONE physics tick, so it keeps rolling forward.
	// Drive torque needs no redistribution here: SetDriveTorque forwards the SAME N*m to both
	// wheels (equal 50/50 split), so the grounded wheel always keeps its half of the axle
	// torque - combined with the shared spin it finally converts into forward traction.
	const float AverageOmega = (LeftWheel->GetAngularVelocity() + RightWheel->GetAngularVelocity()) * 0.5f;
	LeftWheel->SetAngularVelocity(AverageOmega);
	RightWheel->SetAngularVelocity(AverageOmega);
}

// ---------------------------------------------------------------------------
// Center differential lock coupling (powertrain-driven rigid axle-pair sync)
// ---------------------------------------------------------------------------

float UVehicleAxleComponent::GetCenterLockSyncWeight() const
{
	// Load weighting: a grounded, loaded wheel is kinematically tied to the ground and dominates
	// the common drivetrain omega; an airborne / unloaded wheel keeps only the floor share so a
	// hanging axle is still dragged along by the rigid chain instead of being ignored.
	float Weight = 0.f;
	if (LeftWheel)
	{
		Weight += FMath::Max(LeftWheel->GetNormalLoad(), CenterLockUnloadedWheelLoadFloorN);
	}
	if (RightWheel)
	{
		Weight += FMath::Max(RightWheel->GetNormalLoad(), CenterLockUnloadedWheelLoadFloorN);
	}
	return Weight;
}

void UVehicleAxleComponent::SyncAxleSpeedToCommon(float CommonOmega)
{
	if (!LeftWheel && !RightWheel)
	{
		return;
	}

	if (bAxleDiffLocked)
	{
		// Both locks engaged: CoupleWheelSpeeds already collapsed the axle to a single spin at
		// the end of SimulateAxle, so chain it rigidly - both wheels are set EXACTLY to the
		// shared CommonWheelOmega (no shift arithmetic: all 8 wheels stay bit-identical).
		if (LeftWheel)
		{
			LeftWheel->SetAngularVelocity(CommonOmega);
		}
		if (RightWheel)
		{
			RightWheel->SetAngularVelocity(CommonOmega);
		}
		return;
	}

	// Open inter-wheel diff: shift both wheels by the SAME axle-average error, so the axle's
	// average lands exactly on the common omega while the left/right delta survives (an open
	// inter-wheel diff must still allow left/right speed differences while turning).
	const float Shift = GetAverageAngularVelocity() - CommonOmega;
	if (LeftWheel)
	{
		LeftWheel->SetAngularVelocity(LeftWheel->GetAngularVelocity() - Shift);
	}
	if (RightWheel)
	{
		RightWheel->SetAngularVelocity(RightWheel->GetAngularVelocity() - Shift);
	}
}

// ---------------------------------------------------------------------------
// Debug telemetry
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::DrawDebugTelemetry() const
{
	if (!bDrawTelemetry)
	{
		return;
	}
	const UWorld* World = GetWorld();
	if (!World || !LeftWheel || !RightWheel)
	{
		return;
	}

	// Anchor on the INTERPOLATED VISUAL chain: GetContactPointWorld() is the physics-thread sweep
	// cache (fixed 60 Hz step) - it steps at the physics rate while the rendered meshes glide,
	// which read as a jumping line + label. The visual contact anchors track the engine-
	// interpolated tire-mesh transforms instead; the label rides this component's GT transform
	// (a scene component in the interpolated chassis chain).
	const FVector LeftPoint = LeftWheel->GetVisualContactPointWorld();
	const FVector RightPoint = RightWheel->GetVisualContactPointWorld();
	const FVector AxleLocation = GetComponentLocation();
	const FColor Color = bAxleDiffLocked ? FColor::Yellow : FColor::Cyan;

	DrawDebugLine(World, LeftPoint, RightPoint, Color, false, -1.f, DebugDrawDepthPriority, 1.f);
	DrawDebugString(World, AxleLocation,
					FString::Printf(TEXT("Axle  steer %.1f deg  dependency %.2f  %s"), SteerAngleDeg, AxleDependency,
									bAxleDiffLocked ? TEXT("DIFF LOCKED") : TEXT("diff open")),
					nullptr, Color, 0.f, true);
}
