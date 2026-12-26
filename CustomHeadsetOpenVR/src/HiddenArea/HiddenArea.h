// Modified by hemiize, December 2026. What changed and why is in README.md.
#pragma once

#include "openvr_driver.h"
#include <vector>

struct HiddenAreaMeshConfig;

namespace HiddenArea {
	// The image of one eye as tangents of the angles from the center of the lens, and how far that center may be off to the side.
	struct View {
		float left = 0;
		float right = 0;
		float bottom = 0;
		float top = 0;
		float uncertainty = 0;
	};

	std::vector<vr::HmdVector2_t> CreateHiddenAreaMesh(const vr::EVREye eye, const vr::EHiddenAreaMeshType type, const HiddenAreaMeshConfig& config, const View& view = {});
};
