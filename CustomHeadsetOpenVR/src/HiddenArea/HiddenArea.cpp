// Modified by hemiize, December 2026. What changed and why is in README.md.
#include "HiddenArea.h"
#include "../Config/Config.h"
#include "../Driver/DriverLog.h"

#include <algorithm>
#include <array>
#include <cmath>

constexpr double kPi { 3.141592653589793 };

static constexpr vr::HmdVector2_t makeHmdVec2(double x, double y) {
	return { static_cast<float>(x), static_cast<float>(y) };
}

// The outline of what stays visible with a round lens: inside of the circle and of the rounded corners.
static std::vector<vr::HmdVector2_t> LensOutline(const HiddenArea::View& view, double lensAngle, const std::array<std::array<double, 3>, 4>& corners,
	std::vector<vr::HmdVector2_t>& border)
{
	const double width = view.right - view.left;
	const double height = std::abs(view.top - view.bottom);
	const double bottom = std::min(view.top, view.bottom);
	const double radius = std::tan(std::clamp(lensAngle, 30.0, 80.0) * kPi / 180.0);

	const auto isVisible = [&](double u, double v) {
		for (const auto& corner : corners) {
			const double du = u - corner[0];
			const double dv = v - corner[1];
			// only between the center of the rounding and the corner of the image
			if (du * (corner[0] - 0.5) > 0 && dv * (corner[1] - 0.5) > 0 && du * du + dv * dv > corner[2] * corner[2]) {
				return false;
			}
		}
		// The upper and lower half are not equally high. Leave visible what is inside either way up, and with the lens
		// center on either side.
		for (const double y : { bottom + v * height, bottom + (1 - v) * height }) {
			for (const double shift : { -view.uncertainty, view.uncertainty }) {
				if (std::hypot(view.left + u * width + shift, y) <= radius) {
					return true;
				}
			}
		}
		return false;
	};

	// Walk around the center once, also exactly through the corners of the image.
	std::vector<double> angles;
	for (int i = 0; i < 96; i++) {
		angles.push_back(-kPi + 2 * kPi * i / 96);
	}
	for (const double x : { -0.5, 0.5 }) {
		for (const double y : { -0.5, 0.5 }) {
			angles.push_back(std::atan2(y, x));
		}
	}
	std::sort(angles.begin(), angles.end());

	std::vector<vr::HmdVector2_t> outline;
	for (const double angle : angles) {
		const double x = std::cos(angle);
		const double y = std::sin(angle);
		const double edge = 0.5 / std::max(std::abs(x), std::abs(y));
		double inside = 0;
		double outside = edge;
		if (isVisible(0.5 + x * edge * 0.9999, 0.5 + y * edge * 0.9999)) {
			inside = edge;
		} else {
			for (int i = 0; i < 30; i++) {
				const double middle = (inside + outside) / 2;
				(isVisible(0.5 + x * middle, 0.5 + y * middle) ? inside : outside) = middle;
			}
		}
		outline.push_back(makeHmdVec2(0.5 + x * inside, 0.5 + y * inside));
		border.push_back(makeHmdVec2(0.5 + x * edge, 0.5 + y * edge));
	}
	return outline;
}

std::vector<vr::HmdVector2_t> HiddenArea::CreateHiddenAreaMesh(const vr::EVREye eye, const vr::EHiddenAreaMeshType meshType, const HiddenAreaMeshConfig& config,
	const View& view)
{
	if (meshType != vr::k_eHiddenAreaMesh_Standard && meshType != vr::k_eHiddenAreaMesh_Inverse && meshType != vr::k_eHiddenAreaMesh_LineLoop) {
		DriverLog("CreateHiddenAreaMesh: Invalid hidden area mesh type %d", static_cast<int>(meshType));
		return {};
	}

	// Helper struct
	struct AreaCorner{
		double x = 0.0;
		double y = 0.0;
		double radius = 0.0;
		double centerX = 0.0;
		double centerY = 0.0;

		AreaCorner() = delete;
		AreaCorner(double x_, double y_, double radius_)
			: x{x_}, y{y_}, radius(std::clamp(radius_, 0.001, 0.499)) // Not exactly 0.0 or 0.5 to avoid degenerate edges
		{
			centerX = x + std::copysign(radius, 0.5 - x);
			centerY = y + std::copysign(radius, 0.5 - y);
		}
	};

	const bool isRight = (eye == vr::Eye_Right);
	const bool isTestMode = config.testMode;
	const bool isLineLoop = (meshType == vr::k_eHiddenAreaMesh_LineLoop); // NB: I'm not 100% confident that the "Inverse" mesh isn't a line loop.
	const bool isCornerMesh = (meshType == vr::k_eHiddenAreaMesh_Standard && !isTestMode) || (meshType == vr::k_eHiddenAreaMesh_Inverse && isTestMode);
	const int segments = 2 + std::clamp(config.detailLevel, 1, 32);

	// Coordinates are a bit unusual since the display is rotated.
	const std::array<const AreaCorner, 4> corners {
		AreaCorner{ 1.0, 1.0, (isRight ? config.radiusTopOuter : config.radiusTopInner) },       // (1,1): NE Top Right
		AreaCorner{ 0.0, 1.0, (isRight ? config.radiusTopInner : config.radiusTopOuter) },       // (0,1): NW Top Left
		AreaCorner{ 0.0, 0.0, (isRight ? config.radiusBottomInner : config.radiusBottomOuter) }, // (0,0): SW Bottom Left
		AreaCorner{ 1.0, 0.0, (isRight ? config.radiusBottomOuter : config.radiusBottomInner) }  // (1,0): SE Bottom Right
	};

	// Create the mesh
	std::vector<vr::HmdVector2_t> mesh;

	if (config.lensAngle > 0 && view.right > view.left && view.top != view.bottom && !isLineLoop) {
		std::array<std::array<double, 3>, 4> roundings;
		for (size_t i = 0; i < corners.size(); i++) {
			roundings[i] = { corners[i].centerX, corners[i].centerY, corners[i].radius };
		}
		std::vector<vr::HmdVector2_t> border;
		const std::vector<vr::HmdVector2_t> outline = LensOutline(view, config.lensAngle, roundings, border);
		for (size_t i = 0; i < outline.size(); i++) {
			const size_t next = (i + 1) % outline.size();
			if (!isCornerMesh) {
				mesh.insert(mesh.end(), { { 0.5f, 0.5f }, outline[i], outline[next] });
				continue;
			}
			const auto isAtBorder = [&](size_t j) {
				return outline[j].v[0] == border[j].v[0] && outline[j].v[1] == border[j].v[1];
			};
			if (!isAtBorder(i) || !isAtBorder(next)) {
				mesh.insert(mesh.end(), { outline[i], border[i], border[next] });
				mesh.insert(mesh.end(), { outline[i], border[next], outline[next] });
			}
		}
		return mesh;
	}

	double baseAngle = 0.f;
	const double angleIncr = kPi/(2.0 * (segments - 1));
	for (const AreaCorner& corner : corners) {
		for (int i = (isLineLoop ? 0 : 1); i < segments; ++i) {
			const double angle = baseAngle + (angleIncr * i);

			mesh.push_back(makeHmdVec2(
				corner.centerX + corner.radius * std::cos(angle),
				corner.centerY + corner.radius * std::sin(angle)
			));

			if (!isLineLoop) { // Complete a triangle
				const double prevAngle = baseAngle + (angleIncr * (i - 1));
				mesh.push_back(makeHmdVec2(
					corner.centerX + corner.radius * std::cos(prevAngle),
					corner.centerY + corner.radius * std::sin(prevAngle)
				));

				if (isCornerMesh) {
					mesh.push_back(makeHmdVec2(corner.x, corner.y));
				} else {
					mesh.push_back({ 0.5f, 0.5f });
				}
			}
		}
		baseAngle += (0.5 * kPi);
	}

	if (!isLineLoop && !isCornerMesh) {
		// Fill in the area between corner sections
		for (size_t cInd = 0; cInd < 4; ++cInd) {
			const auto& c1 = corners.at(cInd);
			const auto& c2 = corners.at((cInd + 1) % 4);

			mesh.push_back({ 0.5f, 0.5f });
			if (c1.x == c2.x) {
				mesh.push_back(makeHmdVec2(c1.x, c1.centerY));
				mesh.push_back(makeHmdVec2(c2.x, c2.centerY));
			} else {
				mesh.push_back(makeHmdVec2(c1.centerX, c1.y));
				mesh.push_back(makeHmdVec2(c2.centerX, c2.y));
			}
		}
	} else if (isLineLoop && isTestMode) {
		// Loop the mesh around the outside corners to invert the mesh (only the hidden area will be visible).
		// This is a bit hacky and doesn't show up properly in the SteamVR VR view, but it does show in the HMD.
		mesh.push_back({ 1.f, 0.f });
		mesh.push_back({ 0.f, 0.f });
		mesh.push_back({ 0.f, 1.f });
		mesh.push_back({ 1.f, 1.f });
	}

	return mesh;
}
