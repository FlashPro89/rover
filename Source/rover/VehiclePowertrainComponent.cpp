// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehiclePowertrainComponent.h"
#include "VehicleAxleComponent.h"
#include "VehicleConfigData.h"
#include "VehiclePawn.h"

#include "Curves/CurveFloat.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"

namespace
{
// Wheel speed below which the auto brake hold may engage during the R <-> D delay (wheel RPM;
// ~15 cm/s = 0.5 km/h at the default 62 cm rolling radius). The hold may only arm once the
// rover has ALREADY rolled down to a near-standstill - never on the move.
constexpr float AutoHoldWheelRPM = 2.3f;
// RAW throttle deadzone for the auto brake hold RELEASE: any press beyond it (either
// direction) kills the hold on the very first tick of the press.
constexpr float AutoHoldThrottleThreshold = 0.05f;
// SMOOTHED throttle gate for the auto brake hold ENGAGE (stricter than the release gate above,
// so the hold arms only with the pedal fully back at neutral).
constexpr float AutoHoldEngageThrottleThreshold = 0.01f;
// Launch slip throttle gate (throttle in the direction of the engaged gear): above this demand
// with slow wheels in gear 1 / R the clutch slips and the engine revs to the launch target.
constexpr float LaunchSlipThrottleThreshold = 0.05f;
// Open center differential torque split weights: an axle keeps the full share while at least one
// of its wheels is grounded; an axle hanging in the air keeps only the preload floor below. The
// floor is a CONTRACT, not a tuning knob: an open diff must never starve an unloaded axle down to
// zero torque - its wheels keep receiving base engine torque (spinning freely in the air under
// throttle, capped by the wheel's MaxFreeSpinWheelRPM rev limiter) instead of stalling like a
// real open diff fed through a zero-friction path.
constexpr float OpenDiffGroundedAxleTorqueWeight = 2.0f;
constexpr float OpenDiffAirborneAxleTorqueWeight = 0.25f;
// Same preload floor for the engine-RPM wheel averaging: airborne axles still count toward the
// derived engine speed, but axles with grounded wheels dominate the average.
constexpr float AirborneAxleRpmWeight = 0.25f;

/** Weighted average driven wheel speed (rad/s); grounded wheels dominate the weight. */
float ComputeAverageWheelOmega(const TArray<TObjectPtr<UVehicleAxleComponent>>& InAxles)
{
	float WeightedSum = 0.f;
	float WeightSum = 0.f;
	for (const TObjectPtr<UVehicleAxleComponent>& AxlePtr : InAxles)
	{
		const UVehicleAxleComponent* Axle = AxlePtr;
		if (!Axle)
		{
			continue;
		}
		const float Weight = (Axle->GetGroundedWheelCount() > 0) ? 1.f : AirborneAxleRpmWeight;
		WeightedSum += Axle->GetAverageAngularVelocity() * Weight;
		WeightSum += Weight;
	}
	return (WeightSum > KINDA_SMALL_NUMBER) ? (WeightedSum / WeightSum) : 0.f;
}

// rad/s -> RPM: omega * 60 / (2 * PI).
constexpr float RadiansPerSecondToRPM = 60.f / (2.f * PI);
} // namespace

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------

UVehiclePowertrainComponent::UVehiclePowertrainComponent()
{
	// No own game-thread tick: the pawn advances UpdatePowertrain() from its async physics tick
	// (physics thread, fixed 60 Hz step). Telemetry drawing stays on the game thread
	// (AVehiclePawn::Tick -> DrawDebugTelemetry).
	PrimaryComponentTick.bCanEverTick = false;
}

// ---------------------------------------------------------------------------
// GC-safe config accessors (transient defaults with Outer = this)
// ---------------------------------------------------------------------------

const UVehicleEngineData& UVehiclePowertrainComponent::GetEngineConfig() const
{
	if (EngineConfig)
	{
		return *EngineConfig;
	}
	if (!CachedEngineDefaults)
	{
		// This component is game-thread only, so the lazy creation below is safe.
		// The fallback is cached in a UPROPERTY(Transient) field with Outer = this,
		// which keeps it alive across garbage collection passes.
		UVehiclePowertrainComponent* MutableThis = const_cast<UVehiclePowertrainComponent*>(this);
		MutableThis->CachedEngineDefaults =
			NewObject<UVehicleEngineData>(MutableThis, TEXT("CachedEngineDefaults"), RF_Transient);
	}
	return *CachedEngineDefaults;
}

const UVehicleTransmissionData& UVehiclePowertrainComponent::GetTransmissionConfig() const
{
	if (TransmissionConfig)
	{
		return *TransmissionConfig;
	}
	if (!CachedTransmissionDefaults)
	{
		UVehiclePowertrainComponent* MutableThis = const_cast<UVehiclePowertrainComponent*>(this);
		MutableThis->CachedTransmissionDefaults =
			NewObject<UVehicleTransmissionData>(MutableThis, TEXT("CachedTransmissionDefaults"), RF_Transient);
	}
	return *CachedTransmissionDefaults;
}

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------

void UVehiclePowertrainComponent::PrimeConfigs()
{
	// Game thread only (AVehiclePawn::BeginPlay): resolve both effective configs so the lazy
	// NewObject fallback (GC-safe transient defaults) is created BEFORE the physics thread
	// starts reading them inside UpdatePowertrain. NewObject is not thread-safe.
	GetEngineConfig();
	GetTransmissionConfig();
}

void UVehiclePowertrainComponent::Initialize(const TArray<UVehicleAxleComponent*>& InDrivenAxles)
{
	DrivenAxles.Reset();
	for (UVehicleAxleComponent* Axle : InDrivenAxles)
	{
		if (Axle)
		{
			DrivenAxles.Add(Axle);
		}
	}
	CurrentGear = 1;
	ShiftCooldownTimer = 0.f;
	DirectionShiftTimer = 0.f;
	bAutoBrakeHold = false;
}

// ---------------------------------------------------------------------------
// Driver inputs
// ---------------------------------------------------------------------------

void UVehiclePowertrainComponent::SetThrottle(float Value)
{
	RawThrottle = FMath::Clamp(Value, -1.f, 1.f);
}

void UVehiclePowertrainComponent::SetLowRange(bool bEnabled)
{
	bLowRange = bEnabled;
}

void UVehiclePowertrainComponent::ToggleLowRange()
{
	SetLowRange(!bLowRange);
}

void UVehiclePowertrainComponent::SetCenterDiffLocked(bool bLocked)
{
	if (bCenterDiffLocked == bLocked)
	{
		return;
	}
	bCenterDiffLocked = bLocked;
	// Rare game-thread event: log it so the toggle is observable in PIE (same style as the
	// gearbox shift logs).
	UE_LOG(LogTemp, Warning, TEXT("[ROVER] center diff: %s"),
		   bLocked ? TEXT("LOCKED") : TEXT("open"));
}

void UVehiclePowertrainComponent::ToggleCenterDiffLock()
{
	SetCenterDiffLocked(!bCenterDiffLocked);
}

void UVehiclePowertrainComponent::SetNeutral(bool bNeutral)
{
	if (bNeutralGear == bNeutral)
	{
		return;
	}
	bNeutralGear = bNeutral;
	// Rare game-thread event (F-key exit / enter): logged like the other gearbox events so the
	// neutral latch is observable in PIE.
	UE_LOG(LogTemp, Warning, TEXT("[ROVER] gearbox: %s"),
		   bNeutral ? TEXT("NEUTRAL (no driver, parking brake on)") : TEXT("in gear (driver seated)"));
}

void UVehiclePowertrainComponent::SetTelemetryEnabled(bool bEnabled)
{
	bDrawTelemetry = bEnabled;
}

// ---------------------------------------------------------------------------
// Per-tick update (physics thread, fixed async tick)
// ---------------------------------------------------------------------------

void UVehiclePowertrainComponent::UpdatePowertrain(float DeltaTime)
{
	if (DeltaTime <= KINDA_SMALL_NUMBER)
	{
		return;
	}

	// Smooth the throttle input (negative values request reverse). Neutral (driver out) forces
	// a zero demand: the engine idles and no launch slip can appear no matter what stale input
	// state was left behind by the previous driver.
	const float TargetThrottle = bNeutralGear ? 0.f : FMath::Clamp(RawThrottle, -1.f, 1.f);
	CurrentThrottle =
		FMath::FInterpTo(CurrentThrottle, TargetThrottle, DeltaTime, GetEngineConfig().ThrottleResponseSpeed);

	UpdateGearing(DeltaTime);
	UpdateEngineRPM(DeltaTime);
	DistributeDriveTorque(DeltaTime);
	ShiftCooldownTimer = FMath::Max(0.f, ShiftCooldownTimer - DeltaTime);

	// NOTE: no DrawDebug* here - this runs on the physics thread. The pawn's game-thread Tick
	// calls DrawDebugTelemetry() when telemetry is enabled.
}

void UVehiclePowertrainComponent::UpdateEngineRPM(float DeltaTime)
{
	const UVehicleEngineData& Engine = GetEngineConfig();
	const UVehicleTransmissionData& Trans = GetTransmissionConfig();

	// Neutral (driver out): the engine is decoupled from the wheels - it just decays to idle,
	// no launch slip and no torque of any kind reaches the driveline.
	if (bNeutralGear)
	{
		bClutchSlipping = false;
		ClutchCoupling = ClutchCouplingMin;
		CurrentRPM = FMath::FInterpTo(CurrentRPM, Engine.IdleRPM, DeltaTime, Engine.RPMInterpolationSpeed);
		CurrentRPM = FMath::Clamp(CurrentRPM, Engine.IdleRPM, Engine.MaxRPM);
		CurrentEngineTorqueNm = 0.f;
		return;
	}

	// Torque production follows the throttle in the direction of the ENGAGED gear: forward gears
	// use positive throttle, reverse uses the magnitude of the negative throttle (the negative
	// reverse gear ratio inverts the direction downstream). Without the reverse branch, holding
	// S never produces reverse drive torque - the closed-throttle engine braking torque leaks
	// through R as a small FORWARD push instead of propelling the rover backwards.
	const bool bInReverseGear = (CurrentGear == 0);
	const float Throttle01 =
		bInReverseGear ? FMath::Max(0.f, -CurrentThrottle) : FMath::Max(0.f, CurrentThrottle);

	// Engine RPM = wheel omega * gear ratio * final drive * low range.
	float GearRatio = Trans.ReverseGearRatio;
	if (CurrentGear > 0)
	{
		const int32 GearIndex = CurrentGear - 1;
		GearRatio = Trans.GearRatios.IsValidIndex(GearIndex) ? Trans.GearRatios[GearIndex] : 1.f;
	}
	const float RangeMultiplier = bLowRange ? Trans.LowRangeMultiplier : 1.f;
	const float TotalRatio = GearRatio * Trans.FinalDriveRatio * RangeMultiplier;

	const float WheelOmega = ComputeAverageWheelOmega(DrivenAxles);
	const float WheelDrivenEngineRPM = FMath::Abs(WheelOmega * TotalRatio) * RadiansPerSecondToRPM;

	// ------------------------------------------------------------------
	// Launch under load (slipping clutch / torque converter): gear 1 / R + throttle in the
	// engaged gear + wheels still slow. Without this region a hill launch clamps CurrentRPM to
	// IdleRPM (the standing wheels derive 0 RPM), which parks the torque sample at the bottom
	// of the curve - the rover cannot develop its peak launch torque against the slope.
	// ------------------------------------------------------------------
	const bool bLaunchGear = bInReverseGear || (CurrentGear == 1);
	const float TargetLaunchRPM = FMath::Lerp(LaunchTargetRPMMin, LaunchTargetRPMMax, Throttle01);
	bClutchSlipping = bLaunchGear && Throttle01 > LaunchSlipThrottleThreshold &&
					  WheelDrivenEngineRPM < TargetLaunchRPM;

	// Slip mode: the engine free-revs toward the throttle-dependent launch target (1100..2600
	// RPM by default), lifting the torque sample into the peak band. Coupled mode: keep deriving
	// the engine speed from the wheels as before.
	const float RPMTarget = bClutchSlipping ? TargetLaunchRPM : WheelDrivenEngineRPM;
	const float RPMInterpSpeed = bClutchSlipping ? LaunchRevInterpSpeed : Engine.RPMInterpolationSpeed;
	CurrentRPM = FMath::FInterpTo(CurrentRPM, RPMTarget, DeltaTime, RPMInterpSpeed);
	CurrentRPM = FMath::Clamp(CurrentRPM, Engine.IdleRPM, Engine.MaxRPM);

	// Clutch coupling: floor at the stall point, linear ramp to a full lock across
	// ClutchCouplingSpanRPM. The torque converter multiplier fades from the stall value (x1.6)
	// to x1.0 as the coupling closes; outside the slip region the chain is rigid (multiplier 1).
	ClutchCoupling = FMath::Clamp((CurrentRPM - ClutchCouplingStartRPM) / FMath::Max(ClutchCouplingSpanRPM, 1.f),
								  ClutchCouplingMin, 1.f);
	const float TorqueConverterMult =
		bClutchSlipping ? FMath::Lerp(TorqueConverterStallMult, 1.f, ClutchCoupling) : 1.f;

	// Engine torque: designer curve (X = RPM, Y = N*m) with a safe linear fallback.
	float TorqueNm = 0.f;
	if (Engine.TorqueCurve)
	{
		TorqueNm = Engine.TorqueCurve->GetFloatValue(CurrentRPM);
	}
	else
	{
		// Fallback arc: 150 N*m at idle, ~300 N*m mid-range, tapering toward the redline.
		const float X =
			FMath::Clamp((CurrentRPM - Engine.IdleRPM) / FMath::Max(Engine.MaxRPM - Engine.IdleRPM, 1.f), 0.f, 1.f);
		TorqueNm = 150.f + 150.f * FMath::Sin(X * PI);
	}

	// Engine braking fades to zero at idle: a standing rover no longer spins the engine above
	// idle, and a constant idle-level braking torque through the gearbox would fight a full
	// stop and creep the chassis instead of holding zero speed.
	const float EngineBrakeFactor =
		FMath::Clamp((CurrentRPM - Engine.IdleRPM) / FMath::Max(Engine.MaxRPM - Engine.IdleRPM, 1.f), 0.f, 1.f);
	const float EngineBrakeNm = (1.f - Throttle01) * Engine.EngineBrakingTorqueNm * EngineBrakeFactor;

	// Torque converter multiplication applies ONLY inside the slip region: past the lock point
	// (coupling = 1) the multiplier is exactly 1 and this is the plain rigid-chain torque.
	const float EffectiveTorqueNm = TorqueNm * TorqueConverterMult;
	CurrentEngineTorqueNm = FMath::Clamp(EffectiveTorqueNm * Throttle01 - EngineBrakeNm,
										 -Engine.EngineBrakingTorqueNm, FMath::Max(EffectiveTorqueNm, 0.f));
}

void UVehiclePowertrainComponent::UpdateGearing(float DeltaTime)
{
	// Neutral (driver out): freeze the gearbox state - no direction changes, no up/down shifts,
	// no auto brake hold updates; the parking brake owns the rover until a driver takes a seat.
	if (bNeutralGear)
	{
		return;
	}

	const UVehicleTransmissionData& Trans = GetTransmissionConfig();
	if (!Trans.bAutoGearbox || Trans.GearRatios.Num() == 0)
	{
		return;
	}

	// Reverse / forward selection: only around a standstill to avoid grinding gears, and the
	// R <-> D direction change runs through DirectionShiftDelay like a real automatic gearbox.
	const float WheelOmega = ComputeAverageWheelOmega(DrivenAxles);
	const float WheelRPM = FMath::Abs(WheelOmega) * RadiansPerSecondToRPM;
	const bool bReverseIntent = CurrentThrottle < -AutoHoldThrottleThreshold;
	const bool bDirectionRequested = (bReverseIntent && CurrentGear != 0) || (!bReverseIntent && CurrentGear == 0);

	// ANY raw throttle press beyond the deadzone (forward OR reverse, |RawThrottle| > 0.05)
	// releases the auto brake hold instantly. Keyed on the RAW input rather than the smoothed
	// one: the smoothed value needs several async ticks to climb past the deadzone, during
	// which the auto-hold brake would fight the launch - the raw press must win on the very
	// first tick of the pedal press, in either direction.
	const bool bRawThrottlePressed = FMath::Abs(RawThrottle) > AutoHoldThrottleThreshold;
	if (bAutoBrakeHold && bRawThrottlePressed)
	{
		bAutoBrakeHold = false;
	}

	// Arm the R <-> D delay when a new direction is requested around a standstill.
	if (bDirectionRequested && WheelRPM < 60.f && DirectionShiftTimer <= 0.f)
	{
		DirectionShiftTimer = DirectionShiftDelay;
	}

	if (DirectionShiftTimer > 0.f)
	{
		DirectionShiftTimer = FMath::Max(0.f, DirectionShiftTimer - DeltaTime);

		// Auto brake hold: throttle FULLY released (smoothed |Throttle| < 0.01, stricter than
		// the release gate above) while the rover has ALREADY rolled down under the near-stop
		// wheel speed (AutoHoldWheelRPM ~ 15 cm/s) engages the hold during the R <-> D delay;
		// it stays latched until a raw throttle press in either direction (release above). The
		// raw gate guards THIS branch too, so a fresh gas press cannot re-latch the hold while
		// its smoothed value is still inside the deadzone.
		if (!bAutoBrakeHold && !bRawThrottlePressed && WheelRPM < AutoHoldWheelRPM &&
			FMath::Abs(CurrentThrottle) < AutoHoldEngageThrottleThreshold)
		{
			bAutoBrakeHold = true;
		}

		if (DirectionShiftTimer <= 0.f)
		{
			// Delay expired: engage the gear matching the CURRENT throttle intent.
			CurrentGear = bReverseIntent ? 0 : 1;
			ShiftCooldownTimer = Trans.ShiftCooldown;
			// Rare event (rate-limited by the direction delay + shift cooldown): safe to log from
			// the physics thread, makes the otherwise invisible automatic shifts observable in PIE.
			UE_LOG(LogTemp, Warning, TEXT("[ROVER] gearbox: direction -> %s @ wheel %.0f RPM"),
				   (CurrentGear == 0) ? TEXT("R") : TEXT("D"), WheelRPM);
		}
		return; // forward gear spreading waits until the direction shift is done
	}

	if (CurrentGear <= 0 || ShiftCooldownTimer > 0.f)
	{
		return; // reverse has a single ratio; respect the shift cooldown otherwise
	}

	// Upshift above the configured RPM, downshift below it. Because RPM is derived from wheel
	// speed, both thresholds map to a fixed speed per gear; ShiftCooldown rate-limits the
	// shift log lines.
	if (CurrentRPM >= Trans.ShiftUpRPM && CurrentGear < Trans.GearRatios.Num())
	{
		++CurrentGear;
		ShiftCooldownTimer = Trans.ShiftCooldown;
		UE_LOG(LogTemp, Warning, TEXT("[ROVER] gearbox: upshift -> gear %d @ %.0f engine RPM"), CurrentGear,
			   CurrentRPM);
	}
	else if (CurrentRPM <= Trans.ShiftDownRPM && CurrentGear > 1)
	{
		--CurrentGear;
		ShiftCooldownTimer = Trans.ShiftCooldown;
		UE_LOG(LogTemp, Warning, TEXT("[ROVER] gearbox: downshift -> gear %d @ %.0f engine RPM"), CurrentGear,
			   CurrentRPM);
	}
}

void UVehiclePowertrainComponent::DistributeDriveTorque(float /*DeltaTime*/)
{
	const UVehicleTransmissionData& Trans = GetTransmissionConfig();
	const int32 AxleCount = DrivenAxles.Num();
	if (AxleCount == 0)
	{
		return;
	}

	// Neutral (driver out): zero drive torque on every driven axle.
	if (bNeutralGear)
	{
		for (UVehicleAxleComponent* Axle : DrivenAxles)
		{
			if (Axle)
			{
				Axle->SetDriveTorque(0.f);
			}
		}
		return;
	}

	// Torque at the wheels after gearbox * final drive * low range * efficiency (N*m, total).
	float GearRatio = -Trans.ReverseGearRatio; // negative ratio = reverse direction
	if (CurrentGear > 0)
	{
		const int32 GearIndex = CurrentGear - 1;
		GearRatio = Trans.GearRatios.IsValidIndex(GearIndex) ? Trans.GearRatios[GearIndex] : 1.f;
	}
	const float RangeMultiplier = bLowRange ? Trans.LowRangeMultiplier : 1.f;
	const float TotalWheelTorqueNm =
		CurrentEngineTorqueNm * GearRatio * Trans.FinalDriveRatio * RangeMultiplier * Trans.DrivetrainEfficiency;

	if (bCenterDiffLocked)
	{
		// Locked center differential: equal torque share for every driven axle.
		const float PerAxleTorqueNm = TotalWheelTorqueNm / static_cast<float>(AxleCount);
		for (UVehicleAxleComponent* Axle : DrivenAxles)
		{
			if (Axle)
			{
				Axle->SetDriveTorque(PerAxleTorqueNm);
			}
		}
		return;
	}

	// Open center differential: weight the split by grounded wheels (torque follows grip) with
	// the airborne-axle preload floor: a hanging axle keeps receiving base engine torque (NEVER
	// zero), so its wheels keep spinning in the air under throttle until they touch down again.
	float WeightSum = 0.f;
	TArray<float> Weights;
	Weights.Init(0.f, AxleCount);
	for (int32 Index = 0; Index < AxleCount; ++Index)
	{
		const UVehicleAxleComponent* Axle = DrivenAxles[Index];
		const float Weight = (Axle && Axle->GetGroundedWheelCount() > 0)
								 ? OpenDiffGroundedAxleTorqueWeight
								 : OpenDiffAirborneAxleTorqueWeight;
		Weights[Index] = Weight;
		WeightSum += Weight;
	}
	if (WeightSum <= KINDA_SMALL_NUMBER)
	{
		WeightSum = static_cast<float>(AxleCount);
		Weights.Init(1.f, AxleCount);
	}
	for (int32 Index = 0; Index < AxleCount; ++Index)
	{
		if (UVehicleAxleComponent* Axle = DrivenAxles[Index])
		{
			Axle->SetDriveTorque(TotalWheelTorqueNm * Weights[Index] / WeightSum);
		}
	}
}

// ---------------------------------------------------------------------------
// Center differential lock (rigid axle-pair coupling, physics thread)
// ---------------------------------------------------------------------------

void UVehiclePowertrainComponent::ApplyCenterDiffLockCoupling()
{
	// PHYSICS THREAD: called by AVehiclePawn::AsyncPhysicsTickActor AFTER the axle loop of this
	// fixed step, so the sync reads the freshly integrated wheel spins and lands ON TOP of the
	// per-axle inter-wheel coupling (CoupleWheelSpeeds). No DrawDebug* / UObject getters here.
	CommonAxleOmega = 0.f;
	if (!bCenterDiffLocked || DrivenAxles.Num() < 2)
	{
		return; // open center differential: the axle pairs stay speed-independent
	}

	// Load-weighted (inertia-equivalent) average of the driven axle spins: every wheel
	// contributes its normal load with an unloaded floor, so grounded axles dominate the common
	// drivetrain speed while a hanging axle is still dragged along by the rigid chain.
	float WeightedSum = 0.f;
	float WeightSum = 0.f;
	for (const TObjectPtr<UVehicleAxleComponent>& AxlePtr : DrivenAxles)
	{
		const UVehicleAxleComponent* Axle = AxlePtr;
		if (!Axle)
		{
			continue;
		}
		const float Weight = Axle->GetCenterLockSyncWeight();
		WeightedSum += Axle->GetAverageAngularVelocity() * Weight;
		WeightSum += Weight;
	}
	if (WeightSum <= KINDA_SMALL_NUMBER)
	{
		return; // no weightable axle: keep the current speeds this tick
	}

	// Rigid dog-clutch chain (center node + axle pairs 1-2 / 3-4): every driven axle's average
	// spin is FORCED to the same CommonAxleOmega within one physics tick - no axle pair can keep
	// spinning faster than another under load. With the inter-wheel locks (J) engaged as well,
	// SyncAxleSpeedToCommon writes that exact omega into all 8 wheels (CommonWheelOmega).
	const float CommonOmega = WeightedSum / WeightSum;
	CommonAxleOmega = CommonOmega;
	for (UVehicleAxleComponent* Axle : DrivenAxles)
	{
		if (Axle)
		{
			Axle->SyncAxleSpeedToCommon(CommonOmega);
		}
	}
}

// ---------------------------------------------------------------------------
// Debug telemetry
// ---------------------------------------------------------------------------

void UVehiclePowertrainComponent::DrawDebugTelemetry() const
{
	const UWorld* World = GetWorld();
	const AVehiclePawn* RoverPawn = Cast<AVehiclePawn>(GetOwner());
	if (!World || !RoverPawn)
	{
		return;
	}

	const FString GearText = bNeutralGear ? TEXT("N")
										  : ((CurrentGear == 0) ? TEXT("R") : FString::FromInt(CurrentGear));
	// Anchor on the INTERPOLATED chassis component transform (the engine interpolates it at the
	// render rate under Tick Physics Async) - never on the solver body or physics-thread caches,
	// which step at the fixed 60 Hz tick and made the label jump at speed. TestBaseActor stays
	// nullptr: a non-null base actor would ADD its location to TextLocation (double offset).
	const FVector TextLocation = RoverPawn->Chassis
		? RoverPawn->Chassis->GetComponentTransform().TransformPosition(FVector(0.f, 0.f, 120.f))
		: RoverPawn->GetActorLocation() + FVector(0.f, 0.f, 120.f);
	// Locked center diff: the label also shows the rigid coupling's common drivetrain omega.
	// Launch slip indicator: active slip region + the live torque converter multiplier.
	const FString LaunchText = bClutchSlipping
		? FString::Printf(TEXT("  LAUNCH x%.2f"), FMath::Lerp(TorqueConverterStallMult, 1.f, ClutchCoupling))
		: TEXT("");
	const FString CenterDiffText = bCenterDiffLocked
									   ? FString::Printf(TEXT("LOCKED @%.1f rad/s"), CommonAxleOmega)
									   : TEXT("open");
	DrawDebugString(World, TextLocation,
					FString::Printf(TEXT("RPM %.0f  Gear %s  Range %s  CenterDiff %s%s"), CurrentRPM, *GearText,
									bLowRange ? TEXT("LOW") : TEXT("HIGH"), *CenterDiffText, *LaunchText),
					nullptr, FColor::Yellow, 0.f, true);
}
