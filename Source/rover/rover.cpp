// Copyright Epic Games, Inc. All Rights Reserved.
// Use of this file is governed by the Unreal Engine End User License Agreement in LICENSE.txt
// (https://www.unrealengine.com/eula), unless a custom license from Epic governs your use.

#include "rover.h"
#include "Modules/ModuleManager.h"
#include "PhysicsEngine/PhysicsSettings.h"

/**
 * rover game module.
 *
 * StartupModule() forces the physics solver substepping ON for this project. The suspension is an
 * explicit spring-damper system evaluated in AVehiclePawn::CustomPhysics, and its default rates
 * are only numerically stable for solver deltas below ~1/45 s (semi-implicit Euler needs
 * c * dt / m < 2 for the damper and w * dt < 2 for the spring). Without substepping, a throttled
 * frame (editor window focus loss, pause, hitches) steps the solver at MaxPhysicsDeltaTime
 * (1/30 s by default), which self-excites the dampers and shakes the rover apart. The settings
 * CDO is patched before any PIE world (and therefore any physics scene / solver) exists, so every
 * world created afterwards reads the substepping values. This mirrors
 * Project Settings -> Physics -> Solver Substepping, applied from code because the project rules
 * forbid editing Config/ files. The wheels additionally carry dt-aware spring / damper stability
 * clamps (UVehicleWheelComponent::SimulateSuspension) as defense in depth.
 */
class FROVERGameModule : public FDefaultGameModuleImpl
{

public:
	virtual void StartupModule() override
	{
		FDefaultGameModuleImpl::StartupModule();

		UPhysicsSettings* PhysicsSettings = GetMutableDefault<UPhysicsSettings>();
		if (!PhysicsSettings)
		{
			return;
		}

		// Substep delta cap: every solver step stays at or below 1/60 s, well inside the
		// numerically stable window of the suspension spring-damper.
		// NOTE: the property was renamed over the old MaxSubDeltaTime (UE 5.9 name below).
		PhysicsSettings->bSubstepping = true;
		PhysicsSettings->MaxSubstepDeltaTime = FMath::Min(PhysicsSettings->MaxSubstepDeltaTime, 1.0f / 60.0f);
		PhysicsSettings->MaxSubsteps = FMath::Max(PhysicsSettings->MaxSubsteps, 16);
		// Total physics delta per frame cap: without it a throttled / background frame advances the
		// solver by the FULL frame delta - the substeps (capped by MaxSubsteps) then grow past the
		// stability window, and the once-per-frame contact sweeps go stale by the same amount
		// (stale anchors + anti-roll bar = a positive-feedback rocking loop).
		PhysicsSettings->MaxPhysicsDeltaTime = FMath::Min(PhysicsSettings->MaxPhysicsDeltaTime, 1.0f / 30.0f);

		UE_LOG(LogTemp, Warning,
			   TEXT("[ROVER] StartupModule: solver substepping forced ON (MaxSubstepDeltaTime=%.4fs, MaxSubsteps=%d)"),
			   PhysicsSettings->MaxSubstepDeltaTime, PhysicsSettings->MaxSubsteps);
	}
};

IMPLEMENT_PRIMARY_GAME_MODULE(FROVERGameModule, rover, "rover");
