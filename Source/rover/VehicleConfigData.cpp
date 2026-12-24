// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehicleConfigData.h"

UVehicleTransmissionData::UVehicleTransmissionData()
{
	// Sensible five-speed default spread; override in derived assets.
	GearRatios = {3.8f, 2.4f, 1.6f, 1.15f, 0.9f};
}

UVehicleBuoyancyData::UVehicleBuoyancyData()
{
	// Eight keel pontoons around the hull footprint: X = +/-240, +/-80; Y = +/-110; Z = -35.
	// The buoyancy component splits TotalDisplacedVolumeM3 evenly between these sampling
	// points, so the hull settles level and reacts to pitch / roll through the pontoon shares.
	PontoonLocalOffsets.Reset(8);
	for (const float OffsetY : {-110.f, 110.f})
	{
		for (const float OffsetX : {240.f, 80.f, -80.f, -240.f})
		{
			PontoonLocalOffsets.Add(FVector(OffsetX, OffsetY, -35.f));
		}
	}
}
