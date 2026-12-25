// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehicleBuoyancyComponent.h"

#include "VehicleAxleComponent.h"
#include "VehicleConfigData.h"
#include "VehiclePhysicsThread.h"
#include "VehicleWaterBody.h"
#include "VehicleWheelComponent.h"

#include "DrawDebugHelpers.h"

namespace
{
// Archimedes gravity (m/s^2) and the unit conversions: Chaos solves in kg*cm/s^2 (1 N = 100
// native) and kg*cm^2/s^2 (1 N*m = 10000 native). Water masses come from m^3 x kg/m^3.
constexpr float GravityMPerS2 = 9.81f;
constexpr float CmToM = 0.01f;
constexpr float NewtonToNative = 100.f;
constexpr float NewtonMeterToNative = 10000.f;
// Fallback chassis mass (kg) when the solver body reports none - mirrors the wheel-component
// and pawn ChassisMassKg defaults; feeds the lift ceiling / vertical drag mass ratio only.
constexpr float FallbackChassisMassKg = 3000.f;
} // namespace

UVehicleBuoyancyComponent::UVehicleBuoyancyComponent()
{
	// The simulation lives on the physics thread; the game-thread debug draw is called by the
	// pawn tick, so no component tick is needed.
	PrimaryComponentTick.bCanEverTick = false;
}

// ---------------------------------------------------------------------------
// Configuration (GC-safe fallbacks)
// ---------------------------------------------------------------------------

void UVehicleBuoyancyComponent::PrimeConfigs()
{
	// Game thread only (AVehiclePawn::BeginPlay): warm the transient fallback config so
	// SimulateBuoyancy never runs the lazy NewObject path on the physics thread.
	EnsureDefaultConfig();
}

void UVehicleBuoyancyComponent::EnsureDefaultConfig()
{
	if (!CachedBuoyancyDefaults)
	{
		// Cached in a UPROPERTY(Transient) field with Outer = this so the GC keeps it alive.
		CachedBuoyancyDefaults = NewObject<UVehicleBuoyancyData>(this, TEXT("CachedBuoyancyDefaults"), RF_Transient);
	}
}

const UVehicleBuoyancyData& UVehicleBuoyancyComponent::GetEffectiveConfig() const
{
	// The cached default is always created on the game thread (PrimeConfigs), so the physics
	// thread only ever reads it; the CDO is the last-resort read-only fallback.
	return BuoyancyConfig ? *BuoyancyConfig
						  : (CachedBuoyancyDefaults ? *CachedBuoyancyDefaults
													: *GetMutableDefault<UVehicleBuoyancyData>());
}

// ---------------------------------------------------------------------------
// Physics tick (physics thread, called by AVehiclePawn::AsyncPhysicsTickActor)
// ---------------------------------------------------------------------------

void UVehicleBuoyancyComponent::SimulateBuoyancy(float FixedDeltaTime,
												 Chaos::FRigidBodyHandle_Internal* ChassisPTBody,
												 const TArray<TObjectPtr<AVehicleWaterBody>>& WorldWaterBodies,
												 const TArray<TObjectPtr<UVehicleAxleComponent>>& Axles)
{
	// Reset the game-thread telemetry mirrors first: a dry rover must not show stale water data.
	bIsInWater = false;
	HullSubmergedPercent = 0.f;
	PontoonDebugCacheCount = 0;

	if (!ChassisPTBody || WorldWaterBodies.Num() == 0 || FixedDeltaTime <= KINDA_SMALL_NUMBER)
	{
		return;
	}
	if (!BuoyancyConfig && !CachedBuoyancyDefaults)
	{
		return; // PrimeConfigs has not run yet (BeginPlay not finished)
	}

	const UVehicleBuoyancyData& Cfg = GetEffectiveConfig();
	const TArray<FVector>& PontoonOffsets = Cfg.PontoonLocalOffsets;
	const int32 PontoonCount = PontoonOffsets.Num();
	if (PontoonCount <= 0)
	{
		return;
	}

	// Solver pose of THIS fixed step (pure math on the live body handle - no GT transforms).
	const FTransform BodyTM(RoverPhysicsThread::ToQuat(ChassisPTBody->R()),
							RoverPhysicsThread::ToVector(ChassisPTBody->X()));

	const float PontoonDiameterCm = 2.0f * Cfg.PontoonRadiusCm;
	const float VolumePerPontoonM3 = Cfg.TotalDisplacedVolumeM3 / static_cast<float>(PontoonCount);
	const float SafeDt = FMath::Max(FixedDeltaTime, 1.0e-3f);

	// Best-zone sampler: overlapping cascaded water sections -> the deepest submersion wins
	// (seamless junctions of river sections placed end to end). Zone queries go through the
	// snapshot-based SampleWaterAt: no UObject transforms are touched on this thread.
	auto SampleBestZone = [&WorldWaterBodies](const FVector& QueryPos, float& OutDepthCm,
											  FVector& OutSurfaceNormal, FVector& OutFlowVel,
											  float& OutDensity) -> bool {
		bool bFound = false;
		for (const TObjectPtr<AVehicleWaterBody>& WaterBody : WorldWaterBodies)
		{
			if (!WaterBody)
			{
				continue;
			}
			float DepthCm = 0.f;
			FVector SurfaceNormal = FVector::UpVector;
			FVector FlowVel = FVector::ZeroVector;
			float Density = 1000.f;
			if (WaterBody->SampleWaterAt(QueryPos, DepthCm, SurfaceNormal, FlowVel, Density) && DepthCm > OutDepthCm)
			{
				OutDepthCm = DepthCm;
				OutSurfaceNormal = SurfaceNormal;
				OutFlowVel = FlowVel;
				OutDensity = Density;
				bFound = true;
			}
		}
		return bFound;
	};

	// ------------------------------------------------------------------
	// 1) Hull pontoons: Archimedes lift along the surface normal + flow drag
	// ------------------------------------------------------------------
	const int32 DebugCount = FMath::Min(PontoonCount, MaxDebugPontoons);
	for (int32 Index = 0; Index < DebugCount; ++Index)
	{
		PontoonDebugCaches[Index].Submerged01 = 0.f;
		PontoonDebugCaches[Index].ForceDirNative = FVector::ZeroVector;
	}

	float SubmergedSum01 = 0.f;
	float DensitySum = 0.f;
	int32 SubmergedPontoonCount = 0;

	// Vehicle weight reference from the LIVE solver body (kg): the base of the lift ceiling.
	const float ChassisMassKg =
		FMath::Max(RoverPhysicsThread::GetMassKg(ChassisPTBody, FallbackChassisMassKg), 1.f);

	// PASS 1 - measure: sample every pontoon (best zone wins) and integrate the TOTAL Archimedes
	// lift BEFORE applying anything. The sum is then clamped to MaxBuoyancyLiftWeightFactor x
	// vehicle weight, so a deep dive-in from the shore can only rise back to the waterline with
	// a bounded net buoyancy - a gentle boat-like surfacing instead of a catapult launch.
	float TotalLiftN = 0.f;
	for (int32 PontoonIndex = 0; PontoonIndex < PontoonCount; ++PontoonIndex)
	{
		const FVector PontoonWorld = BodyTM.TransformPosition(PontoonOffsets[PontoonIndex]);

		float DepthCm = 0.f;
		FVector SurfaceNormal = FVector::UpVector;
		FVector FlowVel = FVector::ZeroVector;
		float Density = 1000.f;
		if (!SampleBestZone(PontoonWorld, DepthCm, SurfaceNormal, FlowVel, Density))
		{
			continue; // dry pontoon
		}

		const float Submerged01 = FMath::Clamp(DepthCm / PontoonDiameterCm, 0.f, 1.f);
		SubmergedSum01 += Submerged01;
		DensitySum += Density;
		++SubmergedPontoonCount;
		bIsInWater = true;
		TotalLiftN += Density * GravityMPerS2 * (VolumePerPontoonM3 * Submerged01);
	}

	const float MaxTotalLiftN = Cfg.MaxBuoyancyLiftWeightFactor * ChassisMassKg * GravityMPerS2;
	const float LiftClampScale =
		(TotalLiftN > MaxTotalLiftN && TotalLiftN > KINDA_SMALL_NUMBER) ? MaxTotalLiftN / TotalLiftN : 1.f;

	// Drag rates (1/s against the moved water mass): the in-plane term keeps the plain linear
	// model; the world-Z term is the WIDE FLAT BOTTOM resistance - the hull slams against the
	// water while submerging / surfacing - built from a deliberately WEAK per-pontoon base
	// (N per m/s of vertical slip; the old honey-thick damping killed every splash bounce)
	// scaled by WaterVerticalDampingScale, so a dive-in noses deep under and settles with
	// 1-2 heavy waterline oscillations instead of a dead plunge.
	const float InPlaneDragRate = Cfg.WaterLinearDrag;
	const float VerticalDampNPerMPerS = 1200.0f * Cfg.WaterVerticalDampingScale;

	// PASS 2 - apply: clamped Archimedes lift + hydrodynamic drag per pontoon.
	for (int32 PontoonIndex = 0; PontoonIndex < PontoonCount; ++PontoonIndex)
	{
		const FVector PontoonWorld = BodyTM.TransformPosition(PontoonOffsets[PontoonIndex]);

		float DepthCm = 0.f;
		FVector SurfaceNormal = FVector::UpVector;
		FVector FlowVel = FVector::ZeroVector;
		float Density = 1000.f;
		if (!SampleBestZone(PontoonWorld, DepthCm, SurfaceNormal, FlowVel, Density))
		{
			continue; // dry pontoon
		}
		const float Submerged01 = FMath::Clamp(DepthCm / PontoonDiameterCm, 0.f, 1.f);
		const float VolumeSubmergedM3 = VolumePerPontoonM3 * Submerged01;

		// Archimedes: F = rho * g * V_submerged (Newtons) -> native kg*cm/s^2 (x100), applied
		// along the surface normal AT the pontoon point (the lever arm -> AddTorque keeps the
		// hull level / righting). Scaled down by the global lift clamp from pass 1.
		const float LiftN = Density * GravityMPerS2 * VolumeSubmergedM3 * LiftClampScale;
		const FVector LiftNative = SurfaceNormal * (LiftN * NewtonToNative);
		RoverPhysicsThread::AddForceAtPosition(ChassisPTBody, LiftNative, PontoonWorld);

		// Hydrodynamic drag against the flow velocity: the river current honestly carries the
		// rover sideways / downstream (RelVel -> 0 means the hull drifts with the water).
		const float MovedWaterMassKg = VolumeSubmergedM3 * Density;
		if (MovedWaterMassKg > KINDA_SMALL_NUMBER &&
			(InPlaneDragRate > KINDA_SMALL_NUMBER || VerticalDampNPerMPerS > KINDA_SMALL_NUMBER))
		{
			const FVector PointVel = RoverPhysicsThread::GetVelocityAtPoint(ChassisPTBody, PontoonWorld);
			const FVector RelVel = PointVel - FlowVel; // cm/s
			FVector DragN = FVector::ZeroVector;

			// In-plane (X/Y) drag: the plain linear model, integrated IMPLICITLY:
			// F = -c * RelVel / (1 + c * dt / m_chassis) with c = rate * moved_water_mass.
			// The per-step velocity change v * m_chassis / (m_chassis + c * dt) mathematically
			// CANNOT cross zero - no explicit dt-cap is needed anymore (the old explicit
			// force + 0.4-cap allowed a 40% velocity reversal per step, so the first slam
			// into the water at speed shoved the rover backward out of the tunnel). Units:
			// RelVel stays cm/s and is converted to m/s exactly once (CmToM); the only x100
			// in the chain is the native-force conversion at the application below.
			FVector RelVelInPlane = RelVel;
			RelVelInPlane.Z = 0.f;
			const float InPlaneSpeedCmPerS = RelVelInPlane.Size();
			if (InPlaneDragRate > KINDA_SMALL_NUMBER && InPlaneSpeedCmPerS > KINDA_SMALL_NUMBER)
			{
				const float InPlaneDragCoeffKgPerS = InPlaneDragRate * MovedWaterMassKg;
				const float InPlaneImplicitDenominator =
					1.f + InPlaneDragCoeffKgPerS * SafeDt / ChassisMassKg;
				DragN += -RelVelInPlane * (InPlaneDragCoeffKgPerS * CmToM / InPlaneImplicitDenominator);
			}

			// Vertical (Z) flat-bottom damping: the anti-catapult water-entry term, faded in
			// with the pontoon's own Submerged01 (a barely-touched pontoon cannot fight the
			// dive-in, so the hull noses deep under before the damping bites). The base is a
			// PER-PONTOON coefficient (1200 * WaterVerticalDampingScale N per m/s, converted
			// by CmToM exactly once), expressed in the rate form c * Submerged01 / m_water so
			// the INTEGRATION stays IMPLICIT: the force is divided by
			// (1 + rate * m_water / m_hull * dt), the per-tick velocity change
			// v / (1 + ...) mathematically CANNOT reverse the vertical velocity within one
			// step, no matter how hard the hull slams into the water - while the weak base
			// leaves 1-2 heavy bounces on the waterline before the hull settles.
			const float VerticalDragRate = VerticalDampNPerMPerS * Submerged01 / MovedWaterMassKg;
			if (VerticalDragRate > KINDA_SMALL_NUMBER && !FMath::IsNearlyZero(RelVel.Z))
			{
				const float ImplicitDenominator =
					1.f + VerticalDragRate * (MovedWaterMassKg / ChassisMassKg) * SafeDt;
				DragN.Z += -RelVel.Z * (VerticalDragRate * MovedWaterMassKg * CmToM / ImplicitDenominator);
			}

			RoverPhysicsThread::AddForceAtPosition(ChassisPTBody, DragN * NewtonToNative, PontoonWorld);
		}

		// POD mirror for the game-thread debug draw (keyed by the pontoon index, so the draw
		// can map the cache straight onto PontoonLocalOffsets).
		if (PontoonIndex < MaxDebugPontoons)
		{
			PontoonDebugCaches[PontoonIndex].Submerged01 = Submerged01;
			PontoonDebugCaches[PontoonIndex].ForceDirNative = LiftNative;
		}
	}
	PontoonDebugCacheCount = DebugCount;

	// ------------------------------------------------------------------
	// 2) Global angular drag: damps hull rotation while floating
	// ------------------------------------------------------------------
	if (Cfg.WaterAngularDrag > KINDA_SMALL_NUMBER && SubmergedPontoonCount > 0)
	{
		const float SubmergedAvg01 = SubmergedSum01 / static_cast<float>(PontoonCount);
		const float DensityAvg = DensitySum / static_cast<float>(SubmergedPontoonCount);
		const float EntrainedWaterMassKg = Cfg.TotalDisplacedVolumeM3 * DensityAvg * SubmergedAvg01;

		// Entrained rotational inertia estimate: water mass x mean squared pontoon offset
		// (cm^2 -> m^2), a stable stand-in for the unknown chassis inertia tensor.
		float MeanSquaredOffsetCm2 = 0.f;
		for (const FVector& Offset : PontoonOffsets)
		{
			MeanSquaredOffsetCm2 += static_cast<float>(Offset.SizeSquared());
		}
		MeanSquaredOffsetCm2 /= static_cast<float>(PontoonCount);
		const float EntrainedInertiaKgM2 = EntrainedWaterMassKg * MeanSquaredOffsetCm2 * CmToM * CmToM;

		const FVector AngularVelocity = RoverPhysicsThread::ToVector(ChassisPTBody->W()); // rad/s
		// IMPLICIT angular drag: T = -c * omega / (1 + c * dt / I_entrained) with
		// c = WaterAngularDrag * I_entrained. The per-step spin change is
		// omega * I_entrained / (I_entrained + c * dt) - the damper mathematically cannot
		// reverse the hull rotation within one fixed step, so the explicit 0.9-cap is gone
		// (it snapped the hull backward on hard water entries). N*m -> native once below.
		if (EntrainedInertiaKgM2 > KINDA_SMALL_NUMBER)
		{
			const float AngularDragCoeffKgM2PerS = Cfg.WaterAngularDrag * EntrainedInertiaKgM2;
			const float AngularImplicitDenominator =
				1.f + AngularDragCoeffKgM2PerS * SafeDt / EntrainedInertiaKgM2;
			const FVector DragTorqueNm =
				-AngularVelocity * (AngularDragCoeffKgM2PerS / AngularImplicitDenominator);
			ChassisPTBody->AddTorque(RoverPhysicsThread::ToChaosVector(DragTorqueNm * NewtonMeterToNative));
		}
	}

	// ------------------------------------------------------------------
	// 3) Wheel paddle thrust: spinning wheels dipped into the water paddle the hull along
	// ------------------------------------------------------------------
	if (Cfg.WheelPaddleThrustScale > KINDA_SMALL_NUMBER)
	{
		for (const TObjectPtr<UVehicleAxleComponent>& Axle : Axles)
		{
			if (!Axle)
			{
				continue;
			}
			for (UVehicleWheelComponent* Wheel : {Axle->LeftWheel.Get(), Axle->RightWheel.Get()})
			{
				if (!Wheel)
				{
					continue;
				}
				const float WheelRadiusCm = Wheel->GetWheelRadiusCm();
				if (WheelRadiusCm <= KINDA_SMALL_NUMBER)
				{
					continue;
				}
				// Bottom edge of the tire: only a dipped rim produces paddle thrust. The
				// wheel center / forward axis come from THIS tick's sweep caches (fresh).
				const FVector WheelCenter = Wheel->GetWheelCenterWorldThisTick();
				const FVector WheelBottom = WheelCenter - FVector(0.f, 0.f, WheelRadiusCm);

				float DepthCm = 0.f;
				FVector SurfaceNormal = FVector::UpVector;
				FVector FlowVel = FVector::ZeroVector;
				float Density = 1000.f;
				if (!SampleBestZone(WheelBottom, DepthCm, SurfaceNormal, FlowVel, Density))
				{
					continue; // the tire is fully above the water surface
				}
				const float SubmergedWheel01 = FMath::Clamp(DepthCm / (2.0f * WheelRadiusCm), 0.f, 1.f);
				const float Omega = Wheel->GetAngularVelocity(); // rad/s
				if (SubmergedWheel01 <= KINDA_SMALL_NUMBER || FMath::IsNearlyZero(Omega))
				{
					continue;
				}
				bIsInWater = true;

				// Paddle direction: the steered wheel forward axis PROJECTED onto the water
				// surface plane (SurfaceNormal comes from the zone sample; for flat water
				// this is simply the horizontal projection with Z zeroed). The wheels paddle
				// the hull ACROSS the water - a pitched hull must not aim the thrust into
				// the sky and launch itself out of the river.
				const FVector WheelForward = Wheel->GetForwardWorldThisTick();
				FVector PaddleDir = WheelForward - SurfaceNormal * FVector::DotProduct(WheelForward, SurfaceNormal);
				PaddleDir = PaddleDir.GetSafeNormal();
				if (PaddleDir.IsNearlyZero())
				{
					continue; // steered straight into the water surface: no paddle leverage
				}

				// Rim-vs-water slip along the paddle direction (cm/s, signed): positive =
				// the rim pushes water backward = forward thrust.
				const FVector WheelVel = RoverPhysicsThread::GetVelocityAtPoint(ChassisPTBody, WheelCenter);
				const FVector RelWaterVel = WheelVel - FlowVel; // cm/s
				const float RelRimSpeedCmPerSec =
					Omega * WheelRadiusCm - FVector::DotProduct(RelWaterVel, PaddleDir);
				// cm/s -> m/s exactly ONCE (/100): the slip must stay metric here, the only
				// x100 in the whole chain is the native-force conversion at application.
				const float RelRimSpeedMps = RelRimSpeedCmPerSec / 100.f;

				// Viscous (slip-linear, self-stable) paddle: F = scale * swept_water_mass *
				// slip. The swept mass is the sphere of the wheel diameter filled with zone
				// water, scaled by the wheel submersion depth.
				const float WheelDiameterM = 2.0f * WheelRadiusCm * CmToM;
				const float SweptWaterMassKg =
					Density * (PI / 6.0f) * WheelDiameterM * WheelDiameterM * WheelDiameterM * SubmergedWheel01;
				float ThrustN = Cfg.WheelPaddleThrustScale * SweptWaterMassKg * RelRimSpeedMps;
				// Hard physical ceiling per wheel: 8 wheels x MaxPaddleForcePerWheelN (9.6 kN
				// at the 1200 N default) accelerates the ~3.2 t rover on water to a realistic
				// 10-14 km/h - full throttle afloat can no longer fire the vehicle out.
				ThrustN = FMath::Clamp(ThrustN, -Cfg.MaxPaddleForcePerWheelN, Cfg.MaxPaddleForcePerWheelN);
				if (FMath::Abs(ThrustN) <= KINDA_SMALL_NUMBER)
				{
					continue;
				}
				// Applied AT the wheel center ALONG the water-plane projection: the lever arm
				// dips the hull nose under throttle, the force itself never lifts the rover.
				RoverPhysicsThread::AddForceAtPosition(ChassisPTBody, PaddleDir * (ThrustN * NewtonToNative),
													   WheelCenter);
			}
		}
	}

	// Telemetry mirror for the HUD / debug draw (mean submerged fraction of all pontoons).
	HullSubmergedPercent = SubmergedSum01 / static_cast<float>(PontoonCount) * 100.f;
}

// ---------------------------------------------------------------------------
// Telemetry (game thread, AVehiclePawn::Tick)
// ---------------------------------------------------------------------------

void UVehicleBuoyancyComponent::SetTelemetryEnabled(bool bEnabled)
{
	bDrawTelemetry = bEnabled;
}

void UVehicleBuoyancyComponent::DrawDebugTelemetry(const FTransform& ChassisVisualTransform) const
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
	const UVehicleBuoyancyData& Cfg = GetEffectiveConfig();

	// One sphere per configured pontoon, anchored on the INTERPOLATED chassis visual transform
	// (never on the raw physics-thread caches - they step at the fixed 60 Hz tick): blue = dry,
	// cyan = submerged, green arrow = the Archimedes lift direction.
	for (int32 Index = 0; Index < PontoonDebugCacheCount; ++Index)
	{
		if (!Cfg.PontoonLocalOffsets.IsValidIndex(Index))
		{
			break;
		}
		const FVector Anchor = ChassisVisualTransform.TransformPosition(Cfg.PontoonLocalOffsets[Index]);
		const FPontoonDebugCache& Cache = PontoonDebugCaches[Index];
		const bool bSubmerged = Cache.Submerged01 > 0.01f;
		DrawDebugSphere(World, Anchor, Cfg.PontoonRadiusCm * 0.6f, 10, bSubmerged ? FColor::Cyan : FColor::Blue,
						false, -1.f, SDPG_Foreground, 1.f);
		if (bSubmerged && !Cache.ForceDirNative.IsNearlyZero())
		{
			const float LiftN = Cache.ForceDirNative.Size() / NewtonToNative;
			const float ArrowLengthCm = FMath::Clamp(LiftN * 0.01f, 20.f, 250.f);
			DrawDebugDirectionalArrow(World, Anchor, Anchor + Cache.ForceDirNative.GetSafeNormal() * ArrowLengthCm,
									  25.f, FColor::Green, false, -1.f, SDPG_Foreground, 1.5f);
		}
	}

	// Hull submersion percent above the rover (TestBaseActor = nullptr, Duration = 0: the
	// anti-jitter rules of the whole telemetry stack).
	const FString Text = FString::Printf(TEXT("BUOYANCY %s  hull %.0f%% submerged"),
										 bIsInWater ? TEXT("IN WATER") : TEXT("dry"), HullSubmergedPercent);
	DrawDebugString(World, ChassisVisualTransform.TransformPosition(FVector(0.f, 0.f, 90.f)), Text, nullptr,
					FColor::Cyan, 0.f, true);
}
