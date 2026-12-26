// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "VehicleWaterBody.generated.h"

class UBoxComponent;
class UStaticMeshComponent;
struct FPropertyChangedEvent;

/**
 * A rectangular WATER ZONE (river section, lake patch, waterfall column) sampled by
 * UVehicleBuoyancyComponent from the native async physics tick.
 *
 *  - Root: UBoxComponent water volume, QUERY ONLY - it never physically blocks the rover
 *    (the buoyancy math samples the box analytically, no solver contact is ever generated).
 *  - UStaticMeshComponent water-surface visual, by default the stock flat /Engine/BasicShapes/Plane
 *    (100 x 100 x 1 cm quad), pinned to the TOP face of the volume in OnConstruction and
 *    stretched 1-to-1 over its X / Y footprint (no collision, purely cosmetic).
 *  - The TOP face of the box is the WATER SURFACE: rotating / tilting the actor tilts the
 *    surface and carries the local flow vector with it (river sections along a winding
 *    stream, riverbed slopes, a local -Z flow for waterfall columns).
 *
 * Threading contract: the game thread caches the zone transform / extent / density / flow
 * into a small POD snapshot under ZoneSnapshotCriticalSection (BeginPlay + every game tick +
 * editor hooks). SampleWaterAt() runs ON THE PHYSICS THREAD and reads ONLY that snapshot -
 * no UObject transforms or game-thread getters ever cross the thread boundary.
 */
UCLASS(Blueprintable, ClassGroup = (Vehicle))
class ROVER_API AVehicleWaterBody : public AActor
{
	GENERATED_BODY()

public:
	AVehicleWaterBody();

	/** Water volume box (query only, no physical blocking). Its TOP face is the water surface. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Water")
	TObjectPtr<UBoxComponent> WaterVolume = nullptr;

	/** Visual water surface mesh (defaults to the flat engine Plane, pinned to the TOP face of
	 *  the volume and auto-fitted 1-to-1 over its footprint in OnConstruction; no collision,
	 *  purely cosmetic). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Vehicle|Water")
	TObjectPtr<UStaticMeshComponent> WaterSurfaceMesh = nullptr;

	/** Water density, kg/m^3 (1000 = fresh water, ~1030 = sea). Feeds Archimedes lift and
	 *  the drag / paddle water masses. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Water",
			  meta = (ClampMin = "1", UIMin = "500", UIMax = "2000"))
	float WaterDensityKgPerM3 = 1000.f;

	/** Flow (current) velocity in the ACTOR LOCAL axes, cm/s: rotate the section along the
	 *  stream to steer the current, tilt it with the riverbed slope, point local -Z down a
	 *  waterfall. Rotated into world space with the cached zone transform (rotation ONLY -
	 *  the actor scale stretches the volume geometry, it never multiplies the flow speed). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Water", meta = (Units = "cm/s"))
	FVector LocalFlowVelocityCmPerSec = FVector(300.f, 0.f, 0.f);

	/** Master switch: a disabled zone reports no water at any sample point. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vehicle|Water")
	bool bWaterEnabled = true;

	/**
	 * PHYSICS THREAD water query at a world position (thread-safe, snapshot-based):
	 *  - the point is mapped into the UNSCALED component-relative space (InverseTransformPosition
	 *    divides the actor scale out) and tested against the UNSCALED 3D box bounds (X / Y
	 *    footprint + the vertical band between the floor and the surface),
	 *  - depth = distance below the (possibly tilted) top face along the surface axis, with the
	 *    Z actor scale applied exactly ONCE.
	 * Returns false (outputs zeroed) when the point is dry / outside the box / the zone is
	 * disabled.
	 */
	bool SampleWaterAt(const FVector& WorldPos, float& OutDepthCm, FVector& OutSurfaceNormal,
					   FVector& OutWorldFlowVel, float& OutDensity) const;

	/** GAME THREAD: re-cache the zone snapshot (BeginPlay, every game tick, editor hooks). */
	void RefreshWaterCache();

	virtual void Tick(float DeltaSeconds) override;

	/** Actor reconstruction hook (spawn + any editor change / move): keep the visual plane
	 *  pinned to the volume TOP face and immediately re-publish the physics-thread snapshot. */
	virtual void OnConstruction(const FTransform& Transform) override;

protected:
	virtual void BeginPlay() override;

#if WITH_EDITOR
	virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
	virtual void PostEditMove(bool bFinished) override;
#endif

private:
	/** POD snapshot of the zone state: the ONLY thing the physics thread reads. */
	struct FWaterZoneSnapshot
	{
		/** Full component transform (translation + rotation + ACTOR SCALE) captured from
		 *  WaterVolume->GetComponentTransform(). InverseTransformPosition() on it yields
		 *  UNSCALED component-relative coordinates, so bounds are tested against the unscaled
		 *  extent below and the scale is applied exactly once when computing the depth. */
		FTransform CachedComponentTransform = FTransform::Identity;
		/** UNSCALED (component-relative) half extent from WaterVolume->GetUnscaledBoxExtent().
		 *  NEVER cache GetScaledBoxExtent() here: the transform above already carries the
		 *  actor scale, mixing a scaled extent in would double-count it (the trigger region
		 *  would inflate to Scale^2 of the real box in world space). */
		FVector UnscaledBoxHalfExtentCm = FVector(500.f, 500.f, 100.f);
		FVector FlowVelocityLocalCmPerSec = FVector::ZeroVector;
		float DensityKgPerM3 = 1000.f;
		bool bEnabled = false;
	};

	/** Game thread writes, physics thread reads - both under ZoneSnapshotCriticalSection. */
	FWaterZoneSnapshot CachedZoneSnapshot;
	mutable FCriticalSection ZoneSnapshotCriticalSection;
};
