// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "VehicleBuoyancyComponent.generated.h"

class AVehicleWaterBody;
class UVehicleAxleComponent;
class UVehicleBuoyancyData;

namespace Chaos
{
class FRigidBodyHandle_Internal;
}

/**
 * Boat-hull buoyancy + wheel paddle thrust for the 8x8 rover (native async physics).
 *
 * SimulateBuoyancy() runs ON THE PHYSICS THREAD once per fixed async tick (called by
 * AVehiclePawn::AsyncPhysicsTickActor AFTER the axle loop and the center-diff sync, so the
 * paddle model reads the wheel centers / steer frames and the FINAL wheel spins of the SAME
 * step):
 *  - every keel pontoon samples every active AVehicleWaterBody (overlapping cascaded sections:
 *    the zone with the DEEPEST submersion wins, for a seamless junction);
 *  - a submerged pontoon applies Archimedes lift (rho * g * V_submerged) along the zone
 *    surface normal at the pontoon point, straight into the solver body (AddForce + AddTorque,
 *    native kg*cm/s^2 = Newtons * 100); the SUMMED lift is capped at a multiple of the vehicle
 *    weight (MaxBuoyancyLiftWeightFactor) so a deep dive-in surfaces gently, never catapults;
 *  - hydrodynamic drag acts against the FLOW velocity of the zone (RelVel = PointVel -
 *    FlowVel), so a river current honestly carries the rover sideways and downstream; ALL
 *    hydrodynamic terms (the in-plane linear drag, the vertical flat-bottom term at the
 *    WaterVerticalDampingScale-scaled per-pontoon base, and the global angular drag) integrate
 *    IMPLICITLY, F = -c * v / (1 + c * dt / m) - unconditionally stable, none of them can
 *    reverse the hull velocity / spin within one fixed step, so a fast water entry never
 *    kicks the rover backward;
 *  - every spinning wheel whose bottom edge dips below the water surface produces a paddle
 *    thrust along the WATER-SURFACE-PLANE projection of the steered wheel forward axis (the
 *    wheels paddle the hull across the water, never launch it upward), proportional to the
 *    wheel submersion and the rim-vs-water slip (omega * R - Dot(RelWaterVel, PaddleDir),
 *    cm/s -> m/s exactly once), hard-capped at MaxPaddleForcePerWheelN Newtons per wheel.
 *
 * Threading contract (same rules as the axles / wheels):
 *  - PrimeConfigs(): game thread (BeginPlay) - warm the GC-safe transient fallback config so
 *    the lazy NewObject path never runs on the physics thread.
 *  - SimulateBuoyancy(): physics thread - pure solver-body math + the water zones'
 *    snapshot-based SampleWaterAt (no UObject transforms, no DrawDebug, no FPhysicsCommand).
 *  - DrawDebugTelemetry(): game thread (AVehiclePawn::Tick) - DrawDebug* only, anchored on the
 *    interpolated chassis visual transform; it reads the POD caches written by the physics
 *    thread (the accepted cross-thread POD-mirror pattern of the wheel state properties).
 */
UCLASS(ClassGroup = (Vehicle), meta = (BlueprintSpawnableComponent))
class ROVER_API UVehicleBuoyancyComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UVehicleBuoyancyComponent();

	/** Water / hull tuning asset (null = GC-safe transient defaults, primed in PrimeConfigs). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vehicle|Buoyancy")
	TObjectPtr<UVehicleBuoyancyData> BuoyancyConfig = nullptr;

	/** True while at least one pontoon or wheel dipped below a water surface (physics-thread
	 *  state mirror, written by SimulateBuoyancy). */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Buoyancy|State")
	bool bIsInWater = false;

	/** Average hull submersion, 0..100% (mean submerged fraction of all pontoons). */
	UPROPERTY(Transient, BlueprintReadOnly, Category = "Vehicle|Buoyancy|State")
	float HullSubmergedPercent = 0.f;

	/** Game thread (BeginPlay): create the transient fallback config so the physics thread
	 *  never runs the lazy NewObject path. */
	void PrimeConfigs();

	/**
	 * PHYSICS THREAD (fixed async step): pontoon buoyancy + flow drag + wheel paddle thrust,
	 * accumulated straight into ChassisPTBody (AddForce / AddTorque, native kg*cm/s^2).
	 * WorldWaterBodies / Axles are the pawn's UPROPERTY arrays (raw TObjectPtr reads only).
	 */
	void SimulateBuoyancy(float FixedDeltaTime, Chaos::FRigidBodyHandle_Internal* ChassisPTBody,
						  const TArray<TObjectPtr<AVehicleWaterBody>>& WorldWaterBodies,
						  const TArray<TObjectPtr<UVehicleAxleComponent>>& Axles);

	void SetTelemetryEnabled(bool bEnabled);

	/** GAME THREAD (AVehiclePawn::Tick): pontoon spheres (blue dry / cyan submerged + green
	 *  buoyancy arrows) + hull submersion percent. Anchored on the interpolated chassis
	 *  visual transform (the anti-jitter rule of the whole telemetry stack). */
	void DrawDebugTelemetry(const FTransform& ChassisVisualTransform) const;

private:
	/** Effective config: BuoyancyConfig when set, otherwise the GC-safe cached transient default. */
	const UVehicleBuoyancyData& GetEffectiveConfig() const;

	/** Game thread: lazily create the transient fallback config (NewObject with Outer = this). */
	void EnsureDefaultConfig();

	/** GC-safe transient fallback config (Outer = this), held in a UPROPERTY so GC keeps it alive. */
	UPROPERTY(Transient)
	TObjectPtr<UVehicleBuoyancyData> CachedBuoyancyDefaults = nullptr;

	/** Debug-sphere cap: pontoons beyond this count still simulate, just not drawn. */
	static constexpr int32 MaxDebugPontoons = 32;

	/** POD per-pontoon mirror written by the physics thread, read by the game-thread debug draw. */
	struct FPontoonDebugCache
	{
		float Submerged01 = 0.f;
		FVector ForceDirNative = FVector::ZeroVector; // world-space lift direction (native units)
	};
	FPontoonDebugCache PontoonDebugCaches[MaxDebugPontoons];
	int32 PontoonDebugCacheCount = 0;

	bool bDrawTelemetry = false;
};
