// Copyright Epic Games, Inc. All Rights Reserved.

#include "VehicleConfigData.h"

UVehicleTransmissionData::UVehicleTransmissionData()
{
	// Sensible five-speed default spread; override in derived assets.
	GearRatios = { 3.8f, 2.4f, 1.6f, 1.15f, 0.9f };
}
