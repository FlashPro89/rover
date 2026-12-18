// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Chaos/ParticleHandle.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

/**
 * Physics-thread access helpers for the rover chassis body (8x8 rover, native async physics).
 *
 * The whole vehicle simulation runs inside AVehiclePawn::AsyncPhysicsTickActor on the physics
 * thread. The pawn resolves the chassis solver body ONCE per tick via
 * FSingleParticlePhysicsProxy::GetPhysicsThreadAPI() - the only accessor that returns the LIVE
 * Chaos::FRigidBodyHandle_Internal (current X / R / V / W / M solver state, force accumulators
 * consumed by the substep being integrated). The old FPhysicsCommand::ExecuteRead / ExecuteWrite
 * wrappers route through the game-thread API (FRigidBodyHandle_External), whose VerifyContext()
 * fires "Ensure condition failed: IsInGameThreadContext()" off the game thread and reads back
 * the STALE game-thread pose (a 1-2 tick phase lag that pumped energy into the springs).
 * These helpers replace them completely.
 *
 * Units: Chaos solves in kg * cm / s^2 (1 N = 100 native) and kg * cm^2 / s^2 (1 N*m = 10000).
 * Callers pass world-space force vectors in NATIVE units (already *100 from Newtons).
 */
namespace RoverPhysicsThread
{
	// Chaos math -> UE double math, component-wise so this compiles for the default double and
	// the opt-in float Chaos precision configurations alike.
	FORCEINLINE FVector ToVector(const Chaos::FVec3& V)
	{
		return FVector(static_cast<double>(V.X), static_cast<double>(V.Y), static_cast<double>(V.Z));
	}

	FORCEINLINE FQuat ToQuat(const Chaos::FRotation3& Q)
	{
		return FQuat(static_cast<double>(Q.X), static_cast<double>(Q.Y), static_cast<double>(Q.Z),
					 static_cast<double>(Q.W));
	}

	// UE math -> Chaos math (solver body state).
	FORCEINLINE Chaos::FVec3 ToChaosVector(const FVector& V)
	{
		return Chaos::FVec3(V.X, V.Y, V.Z);
	}

	/**
	 * World-space center of mass of the solver body: X() is the particle (chassis component
	 * origin) frame and CenterOfMass() is the body-local offset from that origin to the CoM -
	 * identical to Chaos::FParticleUtilitiesGT::GetCoMWorldPosition for UE-created bodies
	 * (RotationOfMass is always identity for FBodyInstance-owned shapes).
	 */
	FORCEINLINE FVector GetCoMWorldPosition(const Chaos::FRigidBodyHandle_Internal* Body)
	{
		const FQuat Rotation = ToQuat(Body->R());
		return ToVector(Body->X()) + Rotation.RotateVector(ToVector(Body->CenterOfMass()));
	}

	/** World-space velocity of the body AT a point: v(CoM) + omega x (Point - CoM). */
	FORCEINLINE FVector GetVelocityAtPoint(const Chaos::FRigidBodyHandle_Internal* Body, const FVector& PointWorld)
	{
		const FVector Velocity = ToVector(Body->V());
		const FVector AngularVelocity = ToVector(Body->W());
		return Velocity + FVector::CrossProduct(AngularVelocity, PointWorld - GetCoMWorldPosition(Body));
	}

	/** Solver body mass in kg, with a fallback for the zero-mass edge case. */
	FORCEINLINE float GetMassKg(const Chaos::FRigidBodyHandle_Internal* Body, float FallbackKg)
	{
		const Chaos::FReal Mass = Body->M();
		return (Mass > KINDA_SMALL_NUMBER) ? static_cast<float>(Mass) : FallbackKg;
	}

	/**
	 * Accumulate a world-space force (NATIVE kg*cm/s^2, i.e. Newtons * 100) applied at a
	 * world-space point into the solver body: the linear term goes to AddForce (acts at the
	 * CoM) and the lever-arm term to AddTorque ((Point - CoM) x F). The solver consumes both
	 * accumulators for the substep this async tick belongs to. Physics thread only.
	 */
	FORCEINLINE void AddForceAtPosition(Chaos::FRigidBodyHandle_Internal* Body, const FVector& ForceNative,
										const FVector& PointWorld)
	{
		Body->AddForce(ToChaosVector(ForceNative));
		const Chaos::FVec3 TorqueNative =
			ToChaosVector(FVector::CrossProduct(PointWorld - GetCoMWorldPosition(Body), ForceNative));
		Body->AddTorque(TorqueNative);
	}
}
