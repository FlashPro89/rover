// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehicleAxleComponent.h"
#include "VehicleWheelComponent.h"

#include "DrawDebugHelpers.h"
#include "Engine/World.h"
#include "PhysicsEngine/BodyInstance.h"

namespace
{
constexpr float NewtonsToNative = 100.0f; // 1 N = 100 kg*cm/s^2
// Rate at which a locked differential blends the two wheel spins together.
constexpr float DiffLockCouplingRate = 25.0f;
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
	Super::BeginPlay();
	PlaceWheels();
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
	const float MaxSteer = FMath::Max(MaxSteerAngleDeg, 0.f);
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

// ---------------------------------------------------------------------------
// Queries
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::SetMaxSuspensionForceN(float Newtons)
{
	if (LeftWheel)
	{
		LeftWheel->MaxSuspensionForceN = Newtons;
	}
	if (RightWheel)
	{
		RightWheel->MaxSuspensionForceN = Newtons;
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

void UVehicleAxleComponent::UpdateSuspensionSweeps()
{
	if (LeftWheel)
	{
		LeftWheel->UpdateSuspensionSweep();
	}
	if (RightWheel)
	{
		RightWheel->UpdateSuspensionSweep();
	}
	DrawDebugTelemetry();
}

void UVehicleAxleComponent::SimulateAxle(float DeltaTime, FBodyInstance* ChassisBody)
{
	// 1) Spring / damper / tire forces of both wheels inside the chassis substep.
	if (LeftWheel)
	{
		LeftWheel->SimulateSuspension(DeltaTime, ChassisBody);
	}
	if (RightWheel)
	{
		RightWheel->SimulateSuspension(DeltaTime, ChassisBody);
	}
	// 2) AxleDependency force transfer (anti-roll bar / solid axle beam).
	ApplyCouplingForces(ChassisBody);
	// 3) Inter-wheel differential lock.
	CoupleWheelSpeeds(DeltaTime);
}

// ---------------------------------------------------------------------------
// AxleDependency coupling (anti-roll bar / solid beam)
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::ApplyCouplingForces(FBodyInstance* ChassisBody)
{
	if (!ChassisBody || !LeftWheel || !RightWheel)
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
	const float DeltaCompressionCm = LeftWheel->GetCompressionCm() - RightWheel->GetCompressionCm();
	const float TransferForceN = AntiRollBarStiffnessNPerCm * DeltaCompressionCm * CouplingWeight;
	if (FMath::IsNearlyZero(TransferForceN))
	{
		return;
	}

	const FVector UpWorld = ChassisBody->GetUnrealWorldTransform().TransformVectorNoScale(FVector::UpVector);
	if (LeftWheel->IsGrounded())
	{
		ChassisBody->AddForceAtPosition(UpWorld * (TransferForceN * NewtonsToNative),
										LeftWheel->GetContactPointWorld());
	}
	if (RightWheel->IsGrounded())
	{
		ChassisBody->AddForceAtPosition(-UpWorld * (TransferForceN * NewtonsToNative),
										RightWheel->GetContactPointWorld());
	}
}

// ---------------------------------------------------------------------------
// Inter-wheel differential lock
// ---------------------------------------------------------------------------

void UVehicleAxleComponent::CoupleWheelSpeeds(float DeltaTime)
{
	if (!bAxleDiffLocked || !LeftWheel || !RightWheel)
	{
		return; // open inter-wheel differential: the spins stay independent
	}

	// Locked differential: blend both spins toward their average.
	const float AverageOmega = (LeftWheel->GetAngularVelocity() + RightWheel->GetAngularVelocity()) * 0.5f;
	LeftWheel->SetAngularVelocity(
		FMath::FInterpTo(LeftWheel->GetAngularVelocity(), AverageOmega, DeltaTime, DiffLockCouplingRate));
	RightWheel->SetAngularVelocity(
		FMath::FInterpTo(RightWheel->GetAngularVelocity(), AverageOmega, DeltaTime, DiffLockCouplingRate));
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

	const FVector LeftPoint = LeftWheel->GetContactPointWorld();
	const FVector RightPoint = RightWheel->GetContactPointWorld();
	const FColor Color = bAxleDiffLocked ? FColor::Yellow : FColor::Cyan;

	DrawDebugLine(World, LeftPoint, RightPoint, Color, false, -1.f, 0, 1.f);
	DrawDebugString(World, GetComponentLocation(),
					FString::Printf(TEXT("Axle  steer %.1f deg  dependency %.2f  %s"), SteerAngleDeg, AxleDependency,
									bAxleDiffLocked ? TEXT("DIFF LOCKED") : TEXT("diff open")),
					nullptr, Color, 0.f, true);
}
