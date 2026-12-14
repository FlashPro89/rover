// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehiclePowertrainComponent.h"
#include "VehicleAxleComponent.h"
#include "VehicleConfigData.h"

#include "Curves/CurveFloat.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"

namespace
{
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
		const float Weight = (Axle->GetGroundedWheelCount() > 0) ? 1.f : 0.25f;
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
	// Game-thread only: the pawn drives UpdatePowertrain() from its Tick,
	// so this component never needs its own tick function.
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
	bCenterDiffLocked = bLocked;
}

void UVehiclePowertrainComponent::ToggleCenterDiffLock()
{
	SetCenterDiffLocked(!bCenterDiffLocked);
}

void UVehiclePowertrainComponent::SetTelemetryEnabled(bool bEnabled)
{
	bDrawTelemetry = bEnabled;
}

// ---------------------------------------------------------------------------
// Per-frame update (game thread)
// ---------------------------------------------------------------------------

void UVehiclePowertrainComponent::UpdatePowertrain(float DeltaTime)
{
	if (DeltaTime <= KINDA_SMALL_NUMBER)
	{
		return;
	}

	// Smooth the throttle input (negative values request reverse).
	const float TargetThrottle = FMath::Clamp(RawThrottle, -1.f, 1.f);
	CurrentThrottle =
		FMath::FInterpTo(CurrentThrottle, TargetThrottle, DeltaTime, GetEngineConfig().ThrottleResponseSpeed);

	UpdateGearing(DeltaTime);
	UpdateEngineRPM(DeltaTime);
	DistributeDriveTorque(DeltaTime);
	ShiftCooldownTimer = FMath::Max(0.f, ShiftCooldownTimer - DeltaTime);

	if (bDrawTelemetry)
	{
		DrawDebugTelemetry();
	}
}

void UVehiclePowertrainComponent::UpdateEngineRPM(float DeltaTime)
{
	const UVehicleEngineData& Engine = GetEngineConfig();
	const UVehicleTransmissionData& Trans = GetTransmissionConfig();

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
	const float TargetRPM = FMath::Abs(WheelOmega * TotalRatio) * RadiansPerSecondToRPM;

	// Smooth toward the derived engine speed, clamped to the working range.
	CurrentRPM = FMath::FInterpTo(CurrentRPM, TargetRPM, DeltaTime, Engine.RPMInterpolationSpeed);
	CurrentRPM = FMath::Clamp(CurrentRPM, Engine.IdleRPM, Engine.MaxRPM);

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

	// Closed throttle scales the torque down and adds engine braking at speed.
	const float Throttle01 = FMath::Max(0.f, CurrentThrottle);
	const float EngineBrakeNm =
		(1.f - Throttle01) * Engine.EngineBrakingTorqueNm * (CurrentRPM / FMath::Max(Engine.MaxRPM, 1.f));

	CurrentEngineTorqueNm =
		FMath::Clamp(TorqueNm * Throttle01 - EngineBrakeNm, -Engine.EngineBrakingTorqueNm, FMath::Max(TorqueNm, 0.f));
}

void UVehiclePowertrainComponent::UpdateGearing(float /*DeltaTime*/)
{
	const UVehicleTransmissionData& Trans = GetTransmissionConfig();
	if (!Trans.bAutoGearbox || Trans.GearRatios.Num() == 0)
	{
		return;
	}

	// Reverse / forward selection: only around a standstill to avoid grinding gears.
	const float WheelOmega = ComputeAverageWheelOmega(DrivenAxles);
	const float WheelRPM = FMath::Abs(WheelOmega) * RadiansPerSecondToRPM;
	const bool bReverseIntent = CurrentThrottle < -0.05f;

	if (bReverseIntent && CurrentGear != 0 && WheelRPM < 60.f)
	{
		CurrentGear = 0;
		ShiftCooldownTimer = Trans.ShiftCooldown;
		return;
	}
	if (!bReverseIntent && CurrentGear == 0 && WheelRPM < 60.f)
	{
		CurrentGear = 1;
		ShiftCooldownTimer = Trans.ShiftCooldown;
		return;
	}

	if (CurrentGear <= 0 || ShiftCooldownTimer > 0.f)
	{
		return; // reverse has a single ratio; respect the shift cooldown otherwise
	}

	// Upshift near the redline, downshift below the threshold.
	if (CurrentRPM >= Trans.ShiftUpRPM && CurrentGear < Trans.GearRatios.Num())
	{
		++CurrentGear;
		ShiftCooldownTimer = Trans.ShiftCooldown;
	}
	else if (CurrentRPM <= Trans.ShiftDownRPM && CurrentGear > 1)
	{
		--CurrentGear;
		ShiftCooldownTimer = Trans.ShiftCooldown;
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

	// Open center differential: weight the split by grounded wheels (torque follows grip).
	float WeightSum = 0.f;
	TArray<float> Weights;
	Weights.Init(0.f, AxleCount);
	for (int32 Index = 0; Index < AxleCount; ++Index)
	{
		const UVehicleAxleComponent* Axle = DrivenAxles[Index];
		const float Weight = (Axle && Axle->GetGroundedWheelCount() > 0) ? 2.f : 0.25f;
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
// Debug telemetry
// ---------------------------------------------------------------------------

void UVehiclePowertrainComponent::DrawDebugTelemetry() const
{
	const UWorld* World = GetWorld();
	const APawn* OwnerPawn = Cast<APawn>(GetOwner());
	if (!World || !OwnerPawn)
	{
		return;
	}

	const FString GearText = (CurrentGear == 0) ? TEXT("R") : FString::FromInt(CurrentGear);
	DrawDebugString(World, OwnerPawn->GetActorLocation() + FVector(0.f, 0.f, 120.f),
					FString::Printf(TEXT("RPM %.0f  Gear %s  Range %s  CenterDiff %s"), CurrentRPM, *GearText,
									bLowRange ? TEXT("LOW") : TEXT("HIGH"),
									bCenterDiffLocked ? TEXT("LOCKED") : TEXT("open")),
					nullptr, FColor::Yellow, 0.f, true);
}
