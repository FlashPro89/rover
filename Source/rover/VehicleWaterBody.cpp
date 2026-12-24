// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehicleWaterBody.h"

#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "UObject/ConstructorHelpers.h"

AVehicleWaterBody::AVehicleWaterBody()
{
	// Cheap per-frame snapshot refresh: attached / moved / rotated zones (river sections on
	// moving platforms, waterfall columns) stay in sync with the physics thread for free.
	PrimaryActorTick.bCanEverTick = true;

	WaterVolume = CreateDefaultSubobject<UBoxComponent>(TEXT("WaterVolume"));
	SetRootComponent(WaterVolume);
	WaterVolume->InitBoxExtent(FVector(500.f, 500.f, 100.f));
	// Query ONLY: the water zone must never physically block the rover - buoyancy is sampled
	// analytically by UVehicleBuoyancyComponent, no solver contact is ever generated here.
	WaterVolume->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
	WaterVolume->SetCollisionObjectType(ECC_WorldStatic);
	WaterVolume->SetCollisionResponseToAllChannels(ECR_Ignore);
	WaterVolume->SetGenerateOverlapEvents(false);

	WaterSurfaceMesh = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("WaterSurfaceMesh"));
	WaterSurfaceMesh->SetupAttachment(WaterVolume);
	// Default visual: the stock engine Cube primitive (100 x 100 x 100 cm). OnConstruction
	// stretches it 1-to-1 over the whole WaterVolume, so the mirror always matches the zone.
	static ConstructorHelpers::FObjectFinder<UStaticMesh> WaterCubeMeshFinder(TEXT("/Engine/BasicShapes/Cube"));
	if (WaterCubeMeshFinder.Succeeded())
	{
		WaterSurfaceMesh->SetStaticMesh(WaterCubeMeshFinder.Object);
	}
	WaterSurfaceMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	WaterSurfaceMesh->SetGenerateOverlapEvents(false);
}

void AVehicleWaterBody::OnConstruction(const FTransform& Transform)
{
	Super::OnConstruction(Transform);

	if (WaterSurfaceMesh)
	{
		WaterSurfaceMesh->SetRelativeLocation(FVector::ZeroVector);
		if (WaterVolume)
		{
			// The engine Cube primitive is 100 x 100 x 100 cm: scale it to cover the FULL
			// (unscaled) volume extent so the visual mirror matches the physics box exactly.
			const FVector Extent = WaterVolume->GetUnscaledBoxExtent();
			WaterSurfaceMesh->SetRelativeScale3D(FVector(Extent.X * 2.f / 100.f, Extent.Y * 2.f / 100.f,
				Extent.Z * 2.f / 100.f));
		}
	}

	// Immediately refresh the cached zone snapshot (fresh transform / extent for the physics
	// thread) - no need to wait for the first BeginPlay / Tick / editor hook.
	RefreshWaterCache();
}

void AVehicleWaterBody::BeginPlay()
{
	Super::BeginPlay();
	RefreshWaterCache();
}

void AVehicleWaterBody::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	// Keep the physics-thread snapshot in sync with a moved / rotated / attached zone.
	RefreshWaterCache();
}

void AVehicleWaterBody::RefreshWaterCache()
{
	// GAME THREAD only: compose the POD snapshot from the UObject transforms, then publish it
	// under the light critical section for the physics thread (SampleWaterAt).
	FWaterZoneSnapshot NewZone;
	NewZone.bEnabled = bWaterEnabled && (WaterVolume != nullptr);
	if (WaterVolume)
	{
		// Full component transform INCLUDING the actor scale: InverseTransformPosition() on it
		// returns UNSCALED component-relative coordinates. Refreshed from every entry point
		// (OnConstruction, BeginPlay, Tick and the editor hooks below), so moved / scaled /
		// attached zones stay in sync before the first physics sample.
		NewZone.CachedComponentTransform = WaterVolume->GetComponentTransform();
		// UNSCALED half extent: the transform above already carries the actor scale, so caching
		// GetScaledBoxExtent() here would count the scale twice (bounds would pass at Scale^2 of
		// the real box and the depth would inflate by the same factor).
		NewZone.UnscaledBoxHalfExtentCm = WaterVolume->GetUnscaledBoxExtent();
	}
	NewZone.FlowVelocityLocalCmPerSec = LocalFlowVelocityCmPerSec;
	NewZone.DensityKgPerM3 = FMath::Max(WaterDensityKgPerM3, 1.f);

	FScopeLock ZoneLock(&ZoneSnapshotCriticalSection);
	CachedZoneSnapshot = NewZone;
}

bool AVehicleWaterBody::SampleWaterAt(const FVector& WorldPos, float& OutDepthCm, FVector& OutSurfaceNormal,
									  FVector& OutWorldFlowVel, float& OutDensity) const
{
	OutDepthCm = 0.f;
	OutSurfaceNormal = FVector::UpVector;
	OutWorldFlowVel = FVector::ZeroVector;
	OutDensity = 1000.f;

	// Copy the snapshot under the light critical section: the game thread rewrites the POD on
	// every tick (moving / rotated zones), this thread only ever reads a consistent copy.
	FWaterZoneSnapshot Zone;
	{
		FScopeLock ZoneLock(&ZoneSnapshotCriticalSection);
		Zone = CachedZoneSnapshot;
	}
	if (!Zone.bEnabled)
	{
		return false;
	}

	// Map the world point into the UNSCALED component-relative space: InverseTransformPosition
	// divides the actor scale out, so the bounds below must be the UNSCALED ones (single scale
	// ownership: the cached transform carries the scale, the cached extent does not). Pure math
	// on the snapshot - no UObject access on the physics thread.
	const FVector LocalPos = Zone.CachedComponentTransform.InverseTransformPosition(WorldPos);
	const FVector UnscaledExtent = Zone.UnscaledBoxHalfExtentCm;
	if (FMath::Abs(LocalPos.X) > UnscaledExtent.X || FMath::Abs(LocalPos.Y) > UnscaledExtent.Y ||
		LocalPos.Z > UnscaledExtent.Z || LocalPos.Z < -UnscaledExtent.Z)
	{
		return false; // outside the X / Y footprint, above the surface or below the box floor
	}

	// Depth below the top face (the water surface), measured along the surface axis, with the
	// actor scale applied EXACTLY ONCE via the Z component of the cached transform scale. The
	// box may be tilted with the actor, so this honors riverbed slopes and waterfall columns.
	// The bounds check above already rejected everything above the surface, so this is >= 0.
	OutDepthCm = (UnscaledExtent.Z - LocalPos.Z) * Zone.CachedComponentTransform.GetScale3D().Z;

	// Surface normal = the tilted +Z axis of the volume (Archimedes lift pushes along it).
	OutSurfaceNormal = Zone.CachedComponentTransform.TransformVectorNoScale(FVector(0.f, 0.f, 1.f)).GetSafeNormal();
	// World flow = the local current ROTATED into world space WITHOUT the zone scale
	// (TransformVectorNoScale): the actor scale stretches the VOLUME GEOMETRY only. Scaling the
	// flow speed with it would turn a mild 300 cm/s stream into a hurricane inside any zone
	// sized up beyond the default 1000 x 1000 x 200 cm box.
	OutWorldFlowVel = Zone.CachedComponentTransform.TransformVectorNoScale(Zone.FlowVelocityLocalCmPerSec);
	OutDensity = Zone.DensityKgPerM3;
	return true;
}

#if WITH_EDITOR
void AVehicleWaterBody::PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent)
{
	Super::PostEditChangeProperty(PropertyChangedEvent);
	RefreshWaterCache();
}

void AVehicleWaterBody::PostEditMove(bool /*bFinished*/)
{
	RefreshWaterCache();
}
#endif
