#include "enigma/board_spec.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>

namespace enigma::hw {

namespace {

constexpr ColorRGB kIcBlack{0.085f, 0.088f, 0.098f};
constexpr ColorRGB kIcBevel{0.115f, 0.118f, 0.130f};
constexpr ColorRGB kSilver{0.85f, 0.87f, 0.90f};
constexpr ColorRGB kSolder{0.78f, 0.80f, 0.83f};
constexpr ColorRGB kGold{0.93f, 0.74f, 0.24f};
constexpr ColorRGB kShieldTin{0.78f, 0.80f, 0.83f};
constexpr ColorRGB kTermGreen{0.07f, 0.44f, 0.20f};
constexpr ColorRGB kWhitePlastic{0.93f, 0.92f, 0.88f};
constexpr ColorRGB kCeramicBrown{0.56f, 0.36f, 0.20f};
constexpr ColorRGB kFerriteGray{0.22f, 0.23f, 0.25f};
constexpr ColorRGB kLaserMark{0.62f, 0.63f, 0.66f};

void add_lqfp64_geometry(Component& c) {
    // Lower & upper beveled molded epoxy body (10.0 x 10.0 x 1.40 mm)
    c.solids.push_back({0.0f, 0.0f, 0.48f, 10.0f, 10.0f, 0.76f, kIcBlack, 0.04f, 0.52f, false});
    c.solids.push_back({0.0f, 0.0f, 1.12f, 9.55f, 9.55f, 0.52f, kIcBevel, 0.04f, 0.48f, false});
    // Recessed laser-etched Pin-1 dimple + ST logo bar
    c.cylinders.push_back({-3.65f, 3.65f, 1.38f, 1.41f, 0.42f, kLaserMark, 0.0f, 0.75f, false});
    c.solids.push_back({0.0f, 1.2f, 1.39f, 5.2f, 0.45f, 0.02f, kLaserMark, 0.0f, 0.75f, false});
    c.solids.push_back({0.0f, 0.1f, 1.39f, 4.4f, 0.35f, 0.02f, kLaserMark, 0.0f, 0.75f, false});
    c.solids.push_back({0.0f, -1.0f, 1.39f, 3.6f, 0.30f, 0.02f, kLaserMark, 0.0f, 0.75f, false});

    constexpr int pins_per_side = 16;
    constexpr float pitch = 0.5f;
    constexpr float start = -((pins_per_side - 1) * pitch) * 0.5f;
    int pin_idx = 1;

    auto add_lead = [&](float px, float py, bool horizontal, float sign) {
        // Horizontal shoulder exiting epoxy at z=0.65mm, vertical drop, foot + solder fillet on pad
        if (horizontal) {
            c.solids.push_back({px + sign * 0.25f, py, 0.65f, 0.52f, 0.20f, 0.14f, kSilver, 0.94f, 0.20f, false});
            c.solids.push_back({px + sign * 0.48f, py, 0.36f, 0.16f, 0.20f, 0.62f, kSilver, 0.94f, 0.20f, false});
            c.solids.push_back({px + sign * 0.76f, py, 0.12f, 0.55f, 0.22f, 0.16f, kSolder, 0.92f, 0.18f, false});
            c.pads.push_back({std::to_string(pin_idx++), "UNCONNECTED", px + sign * 0.78f, py, 1.18f, 0.28f, 0.0f});
        } else {
            c.solids.push_back({px, py + sign * 0.25f, 0.65f, 0.20f, 0.52f, 0.14f, kSilver, 0.94f, 0.20f, false});
            c.solids.push_back({px, py + sign * 0.48f, 0.36f, 0.20f, 0.16f, 0.62f, kSilver, 0.94f, 0.20f, false});
            c.solids.push_back({px, py + sign * 0.76f, 0.12f, 0.22f, 0.55f, 0.16f, kSolder, 0.92f, 0.18f, false});
            c.pads.push_back({std::to_string(pin_idx++), "UNCONNECTED", px, py + sign * 0.78f, 0.28f, 1.18f, 0.0f});
        }
    };

    for (int i = 0; i < pins_per_side; ++i) add_lead(-5.0f, -start - i * pitch, true, -1.0f);
    for (int i = 0; i < pins_per_side; ++i) add_lead(start + i * pitch, -5.0f, false, -1.0f);
    for (int i = 0; i < pins_per_side; ++i) add_lead(5.0f, start + i * pitch, true, 1.0f);
    for (int i = 0; i < pins_per_side; ++i) add_lead(-start - i * pitch, 5.0f, false, 1.0f);
}

void add_qfn_geometry(Component& c, int pins_per_side, float pitch) {
    c.solids.push_back({0.0f, 0.0f, c.height_mm * 0.5f, c.body_w_mm, c.body_h_mm, c.height_mm, kIcBlack, 0.05f, 0.50f, false});
    c.cylinders.push_back({-c.body_w_mm * 0.32f, c.body_h_mm * 0.32f, c.height_mm, c.height_mm + 0.02f, 0.22f, kLaserMark, 0.0f, 0.8f, false});
    c.solids.push_back({0.0f, 0.0f, c.height_mm + 0.015f, c.body_w_mm * 0.55f, 0.28f, 0.02f, kLaserMark, 0.0f, 0.75f, false});

    float start = -((pins_per_side - 1) * pitch) * 0.5f;
    float edge = c.body_w_mm * 0.5f;
    int p = 1;
    for (int i = 0; i < pins_per_side; ++i) {
        float pos = start + i * pitch;
        c.pads.push_back({std::to_string(p++), "UNCONNECTED", -edge, -pos, 0.55f, 0.24f, 0.0f});
        c.solids.push_back({-edge - 0.04f, -pos, 0.12f, 0.22f, 0.22f, 0.20f, kSolder, 0.94f, 0.18f, false});
    }
    for (int i = 0; i < pins_per_side; ++i) {
        float pos = start + i * pitch;
        c.pads.push_back({std::to_string(p++), "UNCONNECTED", pos, -edge, 0.24f, 0.55f, 0.0f});
        c.solids.push_back({pos, -edge - 0.04f, 0.12f, 0.22f, 0.22f, 0.20f, kSolder, 0.94f, 0.18f, false});
    }
    for (int i = 0; i < pins_per_side; ++i) {
        float pos = start + i * pitch;
        c.pads.push_back({std::to_string(p++), "UNCONNECTED", edge, pos, 0.55f, 0.24f, 0.0f});
        c.solids.push_back({edge + 0.04f, pos, 0.12f, 0.22f, 0.22f, 0.20f, kSolder, 0.94f, 0.18f, false});
    }
    for (int i = 0; i < pins_per_side; ++i) {
        float pos = start + i * pitch;
        c.pads.push_back({std::to_string(p++), "UNCONNECTED", -pos, edge, 0.24f, 0.55f, 0.0f});
        c.solids.push_back({-pos, edge + 0.04f, 0.12f, 0.22f, 0.22f, 0.20f, kSolder, 0.94f, 0.18f, false});
    }
    c.pads.push_back({std::to_string(p), "GND", 0.0f, 0.0f, c.body_w_mm * 0.55f, c.body_h_mm * 0.55f, 0.0f});
}

void add_lga_geometry(Component& c, bool metal_baro_cap) {
    if (metal_baro_cap) {
        // MS5611-01BA03: white ceramic base + brushed stainless cap + circular baro vent port
        c.solids.push_back({0.0f, 0.0f, 0.18f, c.body_w_mm, c.body_h_mm, 0.36f, kWhitePlastic, 0.06f, 0.42f, false});
        c.solids.push_back({0.0f, 0.0f, 0.68f, c.body_w_mm - 0.28f, c.body_h_mm - 0.28f, 0.64f, kShieldTin, 0.95f, 0.18f, false});
        c.cylinders.push_back({0.0f, 0.0f, 0.98f, 1.03f, 0.52f, {0.03f, 0.03f, 0.04f}, 0.1f, 0.90f, false});
        c.cylinders.push_back({-1.5f, 0.0f, 0.99f, 1.02f, 0.22f, kGold, 0.95f, 0.20f, false});
    } else {
        c.solids.push_back({0.0f, 0.0f, c.height_mm * 0.5f, c.body_w_mm, c.body_h_mm, c.height_mm, kIcBlack, 0.06f, 0.48f, false});
        c.cylinders.push_back({-c.body_w_mm * 0.28f, c.body_h_mm * 0.32f, c.height_mm, c.height_mm + 0.02f, 0.20f, kLaserMark, 0.0f, 0.8f, false});
        c.solids.push_back({0.0f, 0.0f, c.height_mm + 0.015f, c.body_w_mm * 0.62f, 0.32f, 0.02f, kLaserMark, 0.0f, 0.75f, false});
    }
    for (int i = 0; i < 4; ++i) {
        float py = -c.body_h_mm * 0.35f + i * (c.body_h_mm * 0.7f / 3.0f);
        c.pads.push_back({std::to_string(i + 1), "UNCONNECTED", -c.body_w_mm * 0.44f, py, 0.6f, 0.35f, 0.0f});
        c.pads.push_back({std::to_string(i + 5), "UNCONNECTED", c.body_w_mm * 0.44f, py, 0.6f, 0.35f, 0.0f});
    }
}

void add_soic8_geometry(Component& c) {
    c.solids.push_back({0.0f, 0.0f, 0.90f, 3.9f, 4.9f, 1.48f, kIcBlack, 0.05f, 0.50f, false});
    c.cylinders.push_back({-1.15f, 1.75f, 1.64f, 1.67f, 0.30f, kLaserMark, 0.0f, 0.8f, false});
    c.solids.push_back({0.0f, 0.0f, 1.65f, 2.2f, 0.35f, 0.02f, kLaserMark, 0.0f, 0.75f, false});
    for (int i = 0; i < 4; ++i) {
        float y = 1.905f - i * 1.27f;
        for (float s : {-1.0f, 1.0f}) {
            c.solids.push_back({s * 2.20f, y, 0.72f, 0.55f, 0.42f, 0.20f, kSilver, 0.94f, 0.20f, false});
            c.solids.push_back({s * 2.48f, y, 0.40f, 0.20f, 0.42f, 0.68f, kSilver, 0.94f, 0.20f, false});
            c.solids.push_back({s * 2.75f, y, 0.14f, 0.62f, 0.45f, 0.20f, kSolder, 0.92f, 0.18f, false});
        }
        c.pads.push_back({std::to_string(i + 1), "UNCONNECTED", -2.75f, y, 1.45f, 0.60f, 0.0f});
        c.pads.push_back({std::to_string(8 - i), "UNCONNECTED", 2.75f, y, 1.45f, 0.60f, 0.0f});
    }
}

void add_sot23_geometry(Component& c, int pins) {
    c.solids.push_back({0.0f, 0.0f, 0.58f, 2.9f, 1.6f, 0.95f, kIcBlack, 0.05f, 0.52f, false});
    if (pins == 3) {
        c.solids.push_back({-0.95f, -1.1f, 0.16f, 0.45f, 0.68f, 0.22f, kSolder, 0.93f, 0.20f, false});
        c.solids.push_back({0.95f, -1.1f, 0.16f, 0.45f, 0.68f, 0.22f, kSolder, 0.93f, 0.20f, false});
        c.solids.push_back({0.0f, 1.1f, 0.16f, 0.45f, 0.68f, 0.22f, kSolder, 0.93f, 0.20f, false});
        c.pads.push_back({"1", "UNCONNECTED", -0.95f, -1.15f, 0.6f, 0.8f, 0.0f});
        c.pads.push_back({"2", "UNCONNECTED", 0.95f, -1.15f, 0.6f, 0.8f, 0.0f});
        c.pads.push_back({"3", "UNCONNECTED", 0.0f, 1.15f, 0.6f, 0.8f, 0.0f});
    } else {
        for (int i = -1; i <= 1; ++i) {
            c.solids.push_back({i * 0.95f, -1.1f, 0.16f, 0.42f, 0.68f, 0.22f, kSolder, 0.93f, 0.20f, false});
            c.pads.push_back({std::to_string(i + 2), "UNCONNECTED", i * 0.95f, -1.15f, 0.6f, 0.8f, 0.0f});
        }
        c.solids.push_back({-0.95f, 1.1f, 0.16f, 0.42f, 0.68f, 0.22f, kSolder, 0.93f, 0.20f, false});
        c.solids.push_back({0.95f, 1.1f, 0.16f, 0.42f, 0.68f, 0.22f, kSolder, 0.93f, 0.20f, false});
        c.pads.push_back({"4", "UNCONNECTED", 0.95f, 1.15f, 0.6f, 0.8f, 0.0f});
        c.pads.push_back({"5", "UNCONNECTED", -0.95f, 1.15f, 0.6f, 0.8f, 0.0f});
    }
}

void add_gnss_geometry(Component& c) {
    // u-blox MAX-M10S: green micro-PCB carrier + brushed nickel-silver RF shield can + laser markings
    c.solids.push_back({0.0f, 0.0f, 0.30f, 10.1f, 9.7f, 0.60f, {0.05f, 0.30f, 0.16f}, 0.08f, 0.45f, false});
    c.solids.push_back({0.0f, 0.0f, 1.55f, 9.4f, 9.0f, 1.90f, kShieldTin, 0.90f, 0.24f, false});
    // Subtle dark laser-etched u-blox branding bars on shield can
    c.solids.push_back({0.0f, 2.2f, 2.51f, 5.6f, 0.65f, 0.02f, {0.32f, 0.34f, 0.36f}, 0.2f, 0.6f, false});
    c.solids.push_back({0.0f, 0.8f, 2.51f, 4.8f, 0.42f, 0.02f, {0.32f, 0.34f, 0.36f}, 0.2f, 0.6f, false});
    // QR / DataMatrix square on shield
    c.solids.push_back({-2.5f, -2.0f, 2.51f, 2.4f, 2.4f, 0.02f, {0.26f, 0.28f, 0.30f}, 0.2f, 0.7f, false});
    for (int i = 0; i < 9; ++i) {
        float y = -4.0f + i * 1.0f;
        c.pads.push_back({std::to_string(i + 1), "UNCONNECTED", -4.85f, y, 0.9f, 0.55f, 0.0f});
        c.pads.push_back({std::to_string(18 - i), "UNCONNECTED", 4.85f, y, 0.9f, 0.55f, 0.0f});
        c.solids.push_back({-5.05f, y, 0.16f, 0.25f, 0.45f, 0.26f, kSolder, 0.92f, 0.20f, false});
        c.solids.push_back({5.05f, y, 0.16f, 0.25f, 0.45f, 0.26f, kSolder, 0.92f, 0.20f, false});
    }
}

void add_ufl_geometry(Component& c) {
    // True cylindrical Hirose U.FL coaxial jack: LCP base + gold barrel + PTFE insulator + gold center pin
    c.solids.push_back({0.0f, 0.0f, 0.24f, 2.6f, 2.6f, 0.48f, kWhitePlastic, 0.04f, 0.42f, false});
    c.cylinders.push_back({0.0f, 0.0f, 0.48f, 1.25f, 1.00f, kGold, 0.96f, 0.16f, false});
    c.cylinders.push_back({0.0f, 0.0f, 0.52f, 1.27f, 0.74f, kWhitePlastic, 0.02f, 0.35f, false});
    c.cylinders.push_back({0.0f, 0.0f, 0.52f, 1.32f, 0.24f, kGold, 0.98f, 0.12f, false});
    c.pads.push_back({"1", "RF", -1.4f, 0.0f, 0.8f, 1.0f, 0.0f});
    c.pads.push_back({"2", "GND", 0.0f, 1.4f, 1.8f, 0.8f, 0.0f});
    c.pads.push_back({"3", "GND", 0.0f, -1.4f, 1.8f, 0.8f, 0.0f});
}

void add_screw_terminal_4p(Component& c) {
    // 4 modular 3.5mm-pitch Phoenix-style green polyamide poles with seam grooves, beveled shoulders,
    // deep screw wells, slotted stainless screws & visible brass clamping cages
    c.solids.push_back({0.0f, 0.0f, 1.0f, 13.9f, 6.9f, 2.0f, {0.05f, 0.36f, 0.16f}, 0.04f, 0.48f, false});
    for (int i = 0; i < 4; ++i) {
        float x = -5.25f + i * 3.5f;
        // Individual modular pole body (3.32 mm wide -> 0.18 mm crisp dark groove between poles)
        c.solids.push_back({x, 0.0f, 5.2f, 3.32f, 6.9f, 6.8f, kTermGreen, 0.04f, 0.42f, false});
        // Chamfered top rim per pole
        c.solids.push_back({x, 0.0f, 8.85f, 3.10f, 6.4f, 0.50f, {0.09f, 0.48f, 0.23f}, 0.04f, 0.38f, false});
        // Dark recessed circular screw well
        c.cylinders.push_back({x, 0.0f, 8.95f, 9.16f, 1.38f, {0.03f, 0.12f, 0.06f}, 0.05f, 0.70f, false});
        // Stainless slotted screw head seated inside well
        c.cylinders.push_back({x, 0.0f, 8.95f, 9.22f, 1.12f, kSilver, 0.95f, 0.18f, false});
        c.solids.push_back({x, 0.0f, 9.23f, 1.85f, 0.30f, 0.07f, {0.04f, 0.05f, 0.06f}, 0.2f, 0.85f, false});
        // Front wire-entry aperture + visible brass clamping cage
        c.solids.push_back({x, 3.48f, 3.6f, 2.35f, 0.18f, 3.0f, {0.025f, 0.03f, 0.035f}, 0.1f, 0.92f, false});
        c.solids.push_back({x, 3.38f, 2.7f, 1.95f, 0.26f, 0.65f, kGold, 0.94f, 0.20f, false});
        c.pads.push_back({std::to_string(i + 1), "PYRO", x, 0.0f, 2.2f, 2.2f, 1.2f});
    }
}

void add_usbc_geometry(Component& c) {
    // Chamfered 16-pin USB-C stainless shell + stamped top spring cutouts + dark recess + gold contacts
    c.solids.push_back({0.0f, 0.0f, 1.58f, 8.94f, 7.30f, 2.60f, kShieldTin, 0.96f, 0.18f, false});
    c.solids.push_back({0.0f, 0.0f, 1.58f, 8.30f, 7.30f, 3.16f, kShieldTin, 0.96f, 0.18f, false});
    // Stamped top retention spring slots
    c.solids.push_back({-2.0f, 0.6f, 3.17f, 1.6f, 2.4f, 0.03f, {0.16f, 0.17f, 0.19f}, 0.3f, 0.6f, false});
    c.solids.push_back({ 2.0f, 0.6f, 3.17f, 1.6f, 2.4f, 0.03f, {0.16f, 0.17f, 0.19f}, 0.3f, 0.6f, false});
    // Dark inner cavity + tongue + 7 gold contacts
    c.solids.push_back({0.0f, -3.66f, 1.58f, 7.8f, 0.14f, 2.10f, {0.02f, 0.02f, 0.03f}, 0.05f, 0.92f, false});
    c.solids.push_back({0.0f, -3.48f, 1.58f, 6.2f, 0.9f, 0.45f, kIcBlack, 0.05f, 0.55f, false});
    for (int i = -3; i <= 3; ++i) {
        c.solids.push_back({i * 0.72f, -3.50f, 1.82f, 0.30f, 0.70f, 0.08f, kGold, 0.96f, 0.16f, false});
    }
    c.pads.push_back({"VBUS", "VBUS", -2.4f, 3.2f, 0.6f, 1.2f, 0.0f});
    c.pads.push_back({"DP", "USB_DP", -0.5f, 3.2f, 0.35f, 1.2f, 0.0f});
    c.pads.push_back({"DM", "USB_DM", 0.5f, 3.2f, 0.35f, 1.2f, 0.0f});
    c.pads.push_back({"GND", "GND", 2.4f, 3.2f, 0.6f, 1.2f, 0.0f});
}

void add_jst_xh_2p(Component& c) {
    // Hollow shrouded white nylon JST-XH housing + 2 bright gold square pins
    c.solids.push_back({0.0f, 0.0f, 1.2f, 5.75f, 7.5f, 2.4f, kWhitePlastic, 0.02f, 0.38f, false});
    c.solids.push_back({0.0f, -3.35f, 4.7f, 5.75f, 0.80f, 4.6f, kWhitePlastic, 0.02f, 0.38f, false});
    c.solids.push_back({0.0f, 3.35f, 4.7f, 5.75f, 0.80f, 4.6f, kWhitePlastic, 0.02f, 0.38f, false});
    c.solids.push_back({-2.48f, 0.0f, 4.7f, 0.80f, 7.5f, 4.6f, kWhitePlastic, 0.02f, 0.38f, false});
    c.solids.push_back({2.48f, 0.0f, 4.7f, 0.80f, 7.5f, 4.6f, kWhitePlastic, 0.02f, 0.38f, false});
    c.solids.push_back({-1.25f, 0.0f, 3.6f, 0.64f, 0.64f, 5.6f, kGold, 0.96f, 0.16f, false});
    c.solids.push_back({1.25f, 0.0f, 3.6f, 0.64f, 0.64f, 5.6f, kGold, 0.96f, 0.16f, false});
    c.pads.push_back({"1", "VBAT", -1.25f, 0.0f, 1.8f, 1.8f, 0.95f});
    c.pads.push_back({"2", "GND", 1.25f, 0.0f, 1.8f, 1.8f, 0.95f});
}

void add_microsd_slot(Component& c) {
    // Molex 503398-1892 brushed stainless push-push shell with stamped spring cutouts
    c.solids.push_back({0.0f, 0.0f, 0.71f, 11.95f, 11.40f, 1.42f, kShieldTin, 0.93f, 0.22f, false});
    c.solids.push_back({-2.2f, -1.0f, 1.43f, 3.6f, 4.2f, 0.03f, {0.14f, 0.15f, 0.17f}, 0.2f, 0.7f, false});
    c.solids.push_back({2.4f, 0.8f, 1.43f, 2.8f, 3.4f, 0.03f, {0.14f, 0.15f, 0.17f}, 0.2f, 0.7f, false});
    for (int i = 0; i < 8; ++i) {
        float px = -3.85f + i * 1.1f;
        c.pads.push_back({std::to_string(i + 1), "SDIO", px, 5.4f, 0.7f, 1.1f, 0.0f});
        c.solids.push_back({px, 5.65f, 0.18f, 0.45f, 0.65f, 0.25f, kSolder, 0.93f, 0.18f, false});
    }
}

void add_smd_passive(Component& c, ColorRGB body_color, bool is_led = false) {
    float cap_w = c.body_w_mm * 0.26f;
    c.solids.push_back({0.0f, 0.0f, c.height_mm * 0.5f, c.body_w_mm - 2.0f * cap_w, c.body_h_mm, c.height_mm,
                        body_color, is_led ? 0.05f : 0.08f, is_led ? 0.22f : 0.40f, is_led});
    c.solids.push_back({-(c.body_w_mm - cap_w) * 0.5f, 0.0f, c.height_mm * 0.5f, cap_w, c.body_h_mm * 1.03f, c.height_mm * 1.04f,
                        kSolder, 0.94f, 0.18f, false});
    c.solids.push_back({(c.body_w_mm - cap_w) * 0.5f, 0.0f, c.height_mm * 0.5f, cap_w, c.body_h_mm * 1.03f, c.height_mm * 1.04f,
                        kSolder, 0.94f, 0.18f, false});
    c.pads.push_back({"1", "UNCONNECTED", -c.body_w_mm * 0.45f, 0.0f, c.body_w_mm * 0.45f, c.body_h_mm * 1.1f, 0.0f});
    c.pads.push_back({"2", "UNCONNECTED", c.body_w_mm * 0.45f, 0.0f, c.body_w_mm * 0.45f, c.body_h_mm * 1.1f, 0.0f});
}

void add_pin_header(Component& c, int cols, int rows, float pitch) {
    c.solids.push_back({0.0f, 0.0f, 1.25f, c.body_w_mm, c.body_h_mm, 2.5f, kIcBlack, 0.04f, 0.55f, false});
    float sx = -((cols - 1) * pitch) * 0.5f;
    float sy = -((rows - 1) * pitch) * 0.5f;
    int idx = 1;
    for (int r = 0; r < rows; ++r) {
        for (int col = 0; col < cols; ++col) {
            float px = sx + col * pitch;
            float py = sy + r * pitch;
            c.solids.push_back({px, py, c.height_mm * 0.5f, 0.45f, 0.45f, c.height_mm, kGold, 0.96f, 0.16f, false});
            c.pads.push_back({std::to_string(idx++), "UNCONNECTED", px, py, pitch * 0.65f, pitch * 0.65f, pitch * 0.35f});
        }
    }
}

void add_crystal(Component& c) {
    c.solids.push_back({0.0f, 0.0f, 0.18f, c.body_w_mm, c.body_h_mm, 0.36f, kCeramicBrown, 0.1f, 0.45f, false});
    c.solids.push_back({0.0f, 0.0f, 0.53f, c.body_w_mm * 0.92f, c.body_h_mm * 0.92f, 0.34f, kGold, 0.94f, 0.18f, false});
    c.pads.push_back({"1", "XTAL1", -c.body_w_mm * 0.35f, -c.body_h_mm * 0.32f, 0.8f, 0.7f, 0.0f});
    c.pads.push_back({"2", "GND", c.body_w_mm * 0.35f, -c.body_h_mm * 0.32f, 0.8f, 0.7f, 0.0f});
    c.pads.push_back({"3", "XTAL2", c.body_w_mm * 0.35f, c.body_h_mm * 0.32f, 0.8f, 0.7f, 0.0f});
    c.pads.push_back({"4", "GND", -c.body_w_mm * 0.35f, c.body_h_mm * 0.32f, 0.8f, 0.7f, 0.0f});
}

void add_inductor(Component& c) {
    c.solids.push_back({0.0f, 0.0f, c.height_mm * 0.5f, c.body_w_mm, c.body_h_mm, c.height_mm, kFerriteGray, 0.30f, 0.52f, false});
    c.solids.push_back({0.0f, 0.0f, c.height_mm + 0.015f, 2.2f, 0.42f, 0.02f, kLaserMark, 0.0f, 0.75f, false});
    c.pads.push_back({"1", "SW", -c.body_w_mm * 0.4f, 0.0f, 1.2f, 3.6f, 0.0f});
    c.pads.push_back({"2", "3V3", c.body_w_mm * 0.4f, 0.0f, 1.2f, 3.6f, 0.0f});
}

void add_buzzer(Component& c) {
    c.solids.push_back({0.0f, 0.0f, c.height_mm * 0.5f, c.body_w_mm, c.body_h_mm, c.height_mm, kIcBlack, 0.06f, 0.45f, false});
    // Cylindrical acoustic resonator ring + brass diaphragm inside
    c.cylinders.push_back({0.0f, 0.0f, c.height_mm, c.height_mm + 0.08f, 1.55f, {0.16f, 0.17f, 0.19f}, 0.2f, 0.45f, false});
    c.cylinders.push_back({0.0f, 0.0f, c.height_mm + 0.04f, c.height_mm + 0.10f, 1.15f, kGold, 0.92f, 0.22f, false});
    c.pads.push_back({"1", "BUZZ_PWM", -2.5f, 0.0f, 1.8f, 1.8f, 0.0f});
    c.pads.push_back({"2", "GND", 2.5f, 0.0f, 1.8f, 1.8f, 0.0f});
}

} // namespace

BoardSpec build_enigma01_board() {
    BoardSpec b;
    b.name = "Enigma-01";
    b.revision = "Rev 1.0 (38mm Bay, 868 MHz EU)";
    b.width_mm = 28.0f;
    b.height_mm = 85.0f;
    b.thickness_mm = 1.6f;
    b.corner_radius_mm = 1.5f;
    b.layer_count = 4;

    b.nets = {
        "GND", "VBAT", "VBAT_PYRO", "VBUS", "3V3", "3V3_ANA",
        "SPI1_SCK", "SPI1_MISO", "SPI1_MOSI", "CS_BMI_ACC", "CS_BMI_GYRO", "CS_ADXL375", "CS_MS5611",
        "SPI2_SCK", "SPI2_MISO", "SPI2_MOSI", "CS_SX1262", "CS_W25Q128",
        "UART1_TX", "UART1_RX", "GNSS_PPS", "RF_GNSS_50R", "RF_LORA_868M",
        "PYRO_FIRE_1", "PYRO_FIRE_2", "PYRO_FIRE_3", "PYRO_FIRE_4",
        "PYRO_CONT_1", "PYRO_CONT_2", "PYRO_CONT_3", "PYRO_CONT_4",
        "SWDIO", "SWCLK", "NRST", "USB_DP", "USB_DM", "BUZZ_PWM",
        "LED_PWR", "LED_ARM", "LED_GPS", "LED_TX"
    };

    // 4x M2.5 mounting holes for 38 mm avionics bay sled
    b.mounting_holes = {
        {3.0f, 3.0f, 2.7f, 5.0f},
        {25.0f, 3.0f, 2.7f, 5.0f},
        {3.0f, 82.0f, 2.7f, 5.0f},
        {25.0f, 82.0f, 2.7f, 5.0f}
    };

    auto add_comp = [&](Component c, auto&& builder) {
        builder(c);
        b.components.push_back(std::move(c));
    };

    // --- Top Edge: Pyro Terminals (J8 Drogue/Main, J9 Aux1/Aux2) ---
    add_comp({"J8", "Pyro_Ch1_Ch2", "WJ350V-3.5-4P", "TerminalBlock_3.5mm_1x04",
              "4-Pin 3.5mm Screw Terminal (Drogue + Main)", PackageStyle::ScrewTerminal_4P, Side::Top,
              14.0f, 80.5f, 0.0f, 14.0f, 7.0f, 9.2f, {}, {}, {}}, add_screw_terminal_4p);

    add_comp({"J9", "Pyro_Ch3_Ch4", "WJ350V-3.5-4P", "TerminalBlock_3.5mm_1x04",
              "4-Pin 3.5mm Screw Terminal (Aux1 + Aux2)", PackageStyle::ScrewTerminal_4P, Side::Top,
              14.0f, 72.5f, 0.0f, 14.0f, 7.0f, 9.2f, {}, {}, {}}, add_screw_terminal_4p);

    // --- 4x Pyro MOSFETs (Q1..Q4) & 0.1 Ohm 1206 Sense Resistors (R1..R4) ---
    add_comp({"Q1", "IRLML6344", "IRLML6344TRPBF", "SOT-23", "Pyro Ch1 Drogue N-MOSFET",
              PackageStyle::SOT23_3, Side::Top, 3.5f, 75.0f, 0.0f, 2.9f, 2.4f, 1.1f, {}, {}, {}},
             [](Component& c) { add_sot23_geometry(c, 3); });
    add_comp({"Q2", "IRLML6344", "IRLML6344TRPBF", "SOT-23", "Pyro Ch2 Main N-MOSFET",
              PackageStyle::SOT23_3, Side::Top, 3.5f, 71.0f, 0.0f, 2.9f, 2.4f, 1.1f, {}, {}, {}},
             [](Component& c) { add_sot23_geometry(c, 3); });
    add_comp({"Q3", "IRLML6344", "IRLML6344TRPBF", "SOT-23", "Pyro Ch3 Aux1 N-MOSFET",
              PackageStyle::SOT23_3, Side::Top, 24.5f, 75.0f, 0.0f, 2.9f, 2.4f, 1.1f, {}, {}, {}},
             [](Component& c) { add_sot23_geometry(c, 3); });
    add_comp({"Q4", "IRLML6344", "IRLML6344TRPBF", "SOT-23", "Pyro Ch4 Aux2 N-MOSFET",
              PackageStyle::SOT23_3, Side::Top, 24.5f, 71.0f, 0.0f, 2.9f, 2.4f, 1.1f, {}, {}, {}},
             [](Component& c) { add_sot23_geometry(c, 3); });

    const float r_x[4] = {3.5f, 8.2f, 19.8f, 24.5f};
    for (int i = 0; i < 4; ++i) {
        add_comp({"R" + std::to_string(i + 1), "0.1R_1%", "ERJ-8BWFR100V", "R_1206_3216Metric",
                  "Pyro Current Sense Resistor", PackageStyle::SMD_1206, Side::Top,
                  r_x[i], 66.5f, 0.0f, 3.2f, 1.6f, 0.55f, {}, {}, {}},
                 [](Component& c) { add_smd_passive(c, kIcBlack); });
    }

    // --- Hardware Pyro Arming Screw-Switch Header (J7) ---
    add_comp({"J7", "PYRO_ARM_SW", "PinHeader_1x02_P2.54mm", "PinHeader_1x02_P2.54mm_Vertical",
              "Hardware Pyro Arming Switch Header", PackageStyle::PinHeader_1x2_254, Side::Top,
              14.0f, 66.0f, 0.0f, 5.08f, 2.54f, 8.5f, {}, {}, {}},
             [](Component& c) { add_pin_header(c, 2, 1, 2.54f); });

    // --- RF & Navigation Zone (868 MHz LoRa + u-blox MAX-M10S + Dual u.FL) ---
    add_comp({"U5", "MAX-M10S", "MAX-M10S-00B", "u-blox_MAX-M10S_LCC18",
              "u-blox M10 GNSS Receiver", PackageStyle::LCC18_GNSS, Side::Top,
              9.5f, 56.0f, 0.0f, 10.1f, 9.7f, 2.5f, {}, {}, {}}, add_gnss_geometry);

    add_comp({"J2", "uFL_GNSS", "U.FL-R-SMT-1", "Hirose_U.FL-R-SMT-1",
              "GNSS 50 Ohm u.FL Coaxial Connector", PackageStyle::UFL_Coax, Side::Top,
              2.2f, 56.0f, 0.0f, 2.6f, 2.6f, 1.25f, {}, {}, {}}, add_ufl_geometry);

    add_comp({"U6", "SX1262", "SX1262IMLTRT", "QFN-24-1EP_4x4mm_P0.5mm",
              "Semtech SX1262 868 MHz LoRa Transceiver", PackageStyle::QFN24, Side::Top,
              19.5f, 56.0f, 0.0f, 4.0f, 4.0f, 0.9f, {}, {}, {}},
             [](Component& c) { add_qfn_geometry(c, 6, 0.5f); });

    add_comp({"Y3", "32MHz_TCXO", "TG2016SMN_32M", "Oscillator_SMD_2016",
              "32 MHz 0.5 ppm TCXO for SX1262", PackageStyle::Crystal_SMD, Side::Top,
              19.5f, 60.0f, 0.0f, 2.0f, 1.6f, 0.8f, {}, {}, {}}, add_crystal);

    add_comp({"J3", "uFL_LoRa868", "U.FL-R-SMT-1", "Hirose_U.FL-R-SMT-1",
              "868 MHz LoRa 50 Ohm u.FL Coaxial Connector", PackageStyle::UFL_Coax, Side::Top,
              25.8f, 56.0f, 0.0f, 2.6f, 2.6f, 1.25f, {}, {}, {}}, add_ufl_geometry);

    // 868 MHz pi-matching network (L2, C10, C11)
    add_comp({"L2", "12nH_868M", "LQW15AN12NG00D", "L_0402_1005Metric",
              "868 MHz RF Matching Inductor", PackageStyle::SMD_0402, Side::Top,
              23.0f, 56.0f, 0.0f, 1.0f, 0.5f, 0.5f, {}, {}, {}},
             [](Component& c) { add_smd_passive(c, {0.12f, 0.36f, 0.72f}); });
    add_comp({"C10", "3.3pF_868M", "GRM1555C1H3R3BA01", "C_0402_1005Metric",
              "868 MHz RF Shunt Cap 1", PackageStyle::SMD_0402, Side::Top,
              23.0f, 54.6f, 0.0f, 1.0f, 0.5f, 0.5f, {}, {}, {}},
             [](Component& c) { add_smd_passive(c, kCeramicBrown); });
    add_comp({"C11", "2.7pF_868M", "GRM1555C1H2R7BA01", "C_0402_1005Metric",
              "868 MHz RF Shunt Cap 2", PackageStyle::SMD_0402, Side::Top,
              23.0f, 57.4f, 0.0f, 1.0f, 0.5f, 0.5f, {}, {}, {}},
             [](Component& c) { add_smd_passive(c, kCeramicBrown); });

    // --- Core MCU Zone (STM32F405RGT6 LQFP-64 + Crystals + SWD + W25Q128 + LEDs) ---
    add_comp({"U1", "STM32F405RGT6", "STM32F405RGT6", "LQFP-64_10x10mm_P0.5mm",
              "ARM Cortex-M4F 168 MHz Flight MCU", PackageStyle::LQFP64, Side::Top,
              14.0f, 41.0f, 0.0f, 12.0f, 12.0f, 1.4f, {}, {}, {}}, add_lqfp64_geometry);

    add_comp({"Y1", "8MHz_HSE", "ABM8G-8.000MHZ", "Crystal_SMD_3225-4Pin",
              "8 MHz HSE Crystal", PackageStyle::Crystal_SMD, Side::Top,
              4.2f, 45.0f, 0.0f, 3.2f, 2.5f, 0.7f, {}, {}, {}}, add_crystal);

    add_comp({"Y2", "32.768kHz", "ABS07-32.768KHZ", "Crystal_SMD_3215-2Pin",
              "32.768 kHz RTC Crystal", PackageStyle::Crystal_SMD, Side::Top,
              4.2f, 41.0f, 0.0f, 3.2f, 1.5f, 0.7f, {}, {}, {}}, add_crystal);

    add_comp({"J1", "SWD_10P", "FTSH-105-01-L-DV", "PinHeader_2x05_P1.27mm_Vertical",
              "ARM Cortex 10-Pin SWD Debug Header", PackageStyle::PinHeader_2x5_127, Side::Top,
              4.2f, 36.0f, 0.0f, 6.35f, 2.8f, 5.0f, {}, {}, {}},
             [](Component& c) { add_pin_header(c, 5, 2, 1.27f); });

    add_comp({"U7", "W25Q128JV", "W25Q128JVSIQ", "SOIC-8_3.9x4.9mm_P1.27mm",
              "16 MB NOR Flash Black-Box Logger", PackageStyle::SOIC8, Side::Top,
              24.0f, 43.0f, 0.0f, 5.8f, 5.0f, 1.75f, {}, {}, {}}, add_soic8_geometry);

    // 4x 0603 Status LEDs (PWR green, ARM red, GPS blue, TX amber)
    add_comp({"D1", "LED_PWR", "LTST-C190GKT", "LED_0603_1608Metric", "Power Green LED",
              PackageStyle::LED_0603, Side::Top, 24.0f, 38.2f, 0.0f, 1.6f, 0.8f, 0.6f, {}, {}, {}},
             [](Component& c) { add_smd_passive(c, {0.10f, 0.96f, 0.28f}, true); });
    add_comp({"D2", "LED_ARM", "LTST-C190KRKT", "LED_0603_1608Metric", "Pyro Armed Red LED",
              PackageStyle::LED_0603, Side::Top, 24.0f, 36.4f, 0.0f, 1.6f, 0.8f, 0.6f, {}, {}, {}},
             [](Component& c) { add_smd_passive(c, {1.00f, 0.14f, 0.12f}, true); });
    add_comp({"D3", "LED_GPS", "LTST-C190TBKT", "LED_0603_1608Metric", "GNSS Fix Blue LED",
              PackageStyle::LED_0603, Side::Top, 24.0f, 34.6f, 0.0f, 1.6f, 0.8f, 0.6f, {}, {}, {}},
             [](Component& c) { add_smd_passive(c, {0.14f, 0.52f, 1.00f}, true); });
    add_comp({"D4", "LED_TX", "LTST-C190KFKT", "LED_0603_1608Metric", "LoRa 868MHz TX Amber LED",
              PackageStyle::LED_0603, Side::Top, 24.0f, 32.8f, 0.0f, 1.6f, 0.8f, 0.6f, {}, {}, {}},
             [](Component& c) { add_smd_passive(c, {1.00f, 0.68f, 0.08f}, true); });

    // --- Precision Inertial & Baro Sensor Island (near CG) ---
    add_comp({"U9", "TPS7A2033", "TPS7A2033PDBVR", "SOT-23-5", "3.3V Low-Noise Analog LDO",
              PackageStyle::SOT23_5, Side::Top, 3.6f, 27.5f, 0.0f, 2.9f, 2.8f, 1.1f, {}, {}, {}},
             [](Component& c) { add_sot23_geometry(c, 5); });

    add_comp({"U2", "BMI088", "BMI088", "Bosch_LGA-16_3x4.5mm_P0.5mm",
              "Bosch BMI088 6-Axis High-Vibration IMU", PackageStyle::LGA16, Side::Top,
              9.2f, 27.5f, 0.0f, 3.0f, 4.5f, 0.95f, {}, {}, {}},
             [](Component& c) { add_lga_geometry(c, false); });

    add_comp({"U3", "ADXL375", "ADXL375BCCZ", "Analog_LGA-14_3x5mm_P0.8mm",
              "ADXL375 +-200g High-G Accelerometer", PackageStyle::LGA14, Side::Top,
              14.8f, 27.5f, 0.0f, 3.0f, 5.0f, 1.0f, {}, {}, {}},
             [](Component& c) { add_lga_geometry(c, false); });

    add_comp({"U4", "MS5611", "MS5611-01BA03", "TE_MS5611_LGA-8_5x3mm",
              "MS5611 24-Bit Barometric Altimeter", PackageStyle::LGA8_BaroCap, Side::Top,
              21.5f, 27.5f, 0.0f, 5.0f, 3.0f, 1.0f, {}, {}, {}},
             [](Component& c) { add_lga_geometry(c, true); });

    // --- Power Supply, Buzzer & Bottom Edge Connectors ---
    add_comp({"Q5", "DMG4407", "SI2301CDS-T1-GE3", "SOT-23", "Reverse-Polarity P-MOSFET",
              PackageStyle::SOT23_3, Side::Top, 7.5f, 19.5f, 0.0f, 2.9f, 2.4f, 1.1f, {}, {}, {}},
             [](Component& c) { add_sot23_geometry(c, 3); });

    add_comp({"U8", "TPS62130", "TPS62130RGTR", "VQFN-16-1EP_3x3mm_P0.5mm",
              "TI 3.3V 3A Synchronous Buck Converter", PackageStyle::QFN16, Side::Top,
              13.5f, 19.5f, 0.0f, 3.0f, 3.0f, 0.9f, {}, {}, {}},
             [](Component& c) { add_qfn_geometry(c, 4, 0.5f); });

    add_comp({"L1", "2.2uH_4A", "XAL4020-222ME", "Inductor_SMD_4040",
              "2.2 uH Shielded Power Inductor", PackageStyle::Inductor_Shielded, Side::Top,
              19.5f, 19.5f, 0.0f, 4.0f, 4.0f, 2.0f, {}, {}, {}}, add_inductor);

    add_comp({"J5", "VBAT_2S", "B2B-XH-A", "JST_XH_B2B-XH-A_1x02_P2.50mm",
              "2S LiPo (7.4V) JST-XH Input", PackageStyle::JST_XH_2P, Side::Top,
              5.2f, 11.0f, 0.0f, 5.75f, 7.5f, 7.0f, {}, {}, {}}, add_jst_xh_2p);

    add_comp({"BZ1", "BUZZER_4K", "PKMCS0909E4000-R1", "Buzzer_SMD_7.5x7.5mm",
              "Piezo Continuity & Recovery Buzzer", PackageStyle::Buzzer_Piezo, Side::Top,
              22.6f, 11.8f, 0.0f, 7.5f, 7.5f, 2.5f, {}, {}, {}}, add_buzzer);

    add_comp({"J6", "USB_C", "USB4105-GF-A", "USB_C_Receptacle_GCT_USB4105",
              "USB Type-C 16-Pin Telemetry & Config Port", PackageStyle::USB_C_16P, Side::Top,
              14.0f, 4.0f, 0.0f, 8.94f, 7.30f, 3.16f, {}, {}, {}}, add_usbc_geometry);

    // Decoupling capacitors (0402) & 5.1k USB-C CC / LED resistors
    const std::pair<float, float> cap_pos[] = {
        {10.5f, 48.5f}, {14.0f, 48.5f}, {17.5f, 48.5f},
        {10.5f, 33.0f}, {14.0f, 33.0f}, {17.5f, 33.0f},
        {13.5f, 16.0f}, {16.2f, 16.0f}, {9.2f, 23.5f},
        {14.8f, 23.5f}, {21.5f, 23.5f}, {19.5f, 52.2f}
    };
    for (int i = 0; i < 12; ++i) {
        add_comp({"C" + std::to_string(i + 1), "100nF_16V", "GRM155R71C104KA88D", "C_0402_1005Metric",
                  "Decoupling Capacitor", PackageStyle::SMD_0402, Side::Top,
                  cap_pos[i].first, cap_pos[i].second, 0.0f, 1.0f, 0.5f, 0.5f, {}, {}, {}},
                 [](Component& c) { add_smd_passive(c, kCeramicBrown); });
    }

    const std::pair<float, float> res_pos[] = {
        {11.5f, 9.5f}, {16.5f, 9.5f}, {21.5f, 38.2f}, {21.5f, 36.4f}, {21.5f, 34.6f}, {21.5f, 32.8f}
    };
    for (int i = 0; i < 6; ++i) {
        add_comp({"R" + std::to_string(i + 5), i < 2 ? "5.1k_CC" : "470R_LED", "RC0402FR-07", "R_0402_1005Metric",
                  i < 2 ? "USB-C CC Pull-Down" : "LED Current Limiter", PackageStyle::SMD_0402, Side::Top,
                  res_pos[i].first, res_pos[i].second, 0.0f, 1.0f, 0.5f, 0.45f, {}, {}, {}},
                 [](Component& c) { add_smd_passive(c, kIcBlack); });
    }

    // --- Bottom Side (B.Cu): microSD Push-Push Slot + Bulk Decoupling ---
    add_comp({"J4", "MICRO_SD", "503398-1892", "Molex_503398-1892_microSD",
              "Molex microSD Push-Push Slot (SDIO 4-Bit)", PackageStyle::MicroSD_Slot, Side::Bottom,
              14.0f, 41.0f, 0.0f, 11.95f, 11.40f, 1.42f, {}, {}, {}}, add_microsd_slot);

    // --- Routed Copper Traces (F.Cu, In2.Cu power, B.Cu) ---
    // 50-Ohm RF Microstrips
    b.tracks.push_back({"RF_GNSS_50R", Layer::F_Cu, 2.2f, 56.0f, 4.6f, 56.0f, 0.38f});
    b.tracks.push_back({"RF_LORA_868M", Layer::F_Cu, 21.5f, 56.0f, 23.0f, 56.0f, 0.38f});
    b.tracks.push_back({"RF_LORA_868M", Layer::F_Cu, 23.0f, 56.0f, 25.8f, 56.0f, 0.38f});

    // SPI1 bus (MCU -> BMI088, ADXL375, MS5611)
    b.tracks.push_back({"SPI1_SCK", Layer::F_Cu, 11.5f, 35.2f, 9.2f, 29.8f, 0.18f});
    b.tracks.push_back({"SPI1_MOSI", Layer::F_Cu, 13.0f, 35.2f, 14.8f, 29.8f, 0.18f});
    b.tracks.push_back({"SPI1_MISO", Layer::F_Cu, 15.0f, 35.2f, 21.5f, 29.0f, 0.18f});
    b.tracks.push_back({"CS_BMI_ACC", Layer::F_Cu, 10.5f, 35.2f, 8.2f, 29.8f, 0.16f});
    b.tracks.push_back({"CS_ADXL375", Layer::F_Cu, 14.0f, 35.2f, 14.0f, 29.8f, 0.16f});
    b.tracks.push_back({"CS_MS5611", Layer::F_Cu, 16.5f, 35.2f, 20.5f, 29.0f, 0.16f});

    // SPI2 bus (MCU -> SX1262 & W25Q128JV)
    b.tracks.push_back({"SPI2_SCK", Layer::F_Cu, 19.6f, 43.0f, 21.3f, 43.0f, 0.18f});
    b.tracks.push_back({"SPI2_MOSI", Layer::F_Cu, 19.5f, 46.5f, 19.5f, 54.0f, 0.18f});
    b.tracks.push_back({"SPI2_MISO", Layer::B_Cu, 18.5f, 46.5f, 18.5f, 54.0f, 0.18f});
    b.tracks.push_back({"CS_SX1262", Layer::F_Cu, 18.5f, 46.5f, 18.5f, 54.0f, 0.16f});

    // UART1 (MCU -> MAX-M10S)
    b.tracks.push_back({"UART1_TX", Layer::F_Cu, 11.0f, 46.5f, 11.0f, 51.2f, 0.18f});
    b.tracks.push_back({"UART1_RX", Layer::F_Cu, 10.0f, 46.5f, 10.0f, 51.2f, 0.18f});
    b.tracks.push_back({"GNSS_PPS", Layer::F_Cu, 12.0f, 46.5f, 12.0f, 51.2f, 0.16f});

    // High-current Pyro & Power buses
    b.tracks.push_back({"VBAT", Layer::In2_Cu, 5.2f, 11.0f, 7.5f, 19.5f, 1.20f});
    b.tracks.push_back({"VBAT", Layer::In2_Cu, 7.5f, 19.5f, 13.5f, 19.5f, 1.20f});
    b.tracks.push_back({"VBAT_PYRO", Layer::In2_Cu, 5.2f, 11.0f, 14.0f, 66.0f, 1.20f});
    b.tracks.push_back({"VBAT_PYRO", Layer::In2_Cu, 14.0f, 66.0f, 14.0f, 80.5f, 1.20f});
    b.tracks.push_back({"3V3", Layer::In2_Cu, 19.5f, 19.5f, 14.0f, 41.0f, 0.80f});
    b.tracks.push_back({"3V3_ANA", Layer::B_Cu, 3.6f, 27.5f, 21.5f, 27.5f, 0.50f});

    // Pyro MOSFET gate & drain runs
    b.tracks.push_back({"PYRO_FIRE_1", Layer::B_Cu, 9.0f, 46.5f, 3.5f, 75.0f, 0.25f});
    b.tracks.push_back({"PYRO_FIRE_2", Layer::B_Cu, 9.8f, 46.5f, 3.5f, 71.0f, 0.25f});
    b.tracks.push_back({"PYRO_FIRE_3", Layer::B_Cu, 18.2f, 46.5f, 24.5f, 75.0f, 0.25f});
    b.tracks.push_back({"PYRO_FIRE_4", Layer::B_Cu, 19.0f, 46.5f, 24.5f, 71.0f, 0.25f});

    // USB-C 90-Ohm differential pair
    b.tracks.push_back({"USB_DP", Layer::B_Cu, 13.6f, 7.2f, 13.6f, 35.5f, 0.20f});
    b.tracks.push_back({"USB_DM", Layer::B_Cu, 14.4f, 7.2f, 14.4f, 35.5f, 0.20f});

    // Ground stitching vias + RF coplanar waveguide via fences
    const std::pair<float, float> via_xy[] = {
        {1.8f, 54.0f}, {3.0f, 54.0f}, {4.2f, 54.0f},
        {1.8f, 58.0f}, {3.0f, 58.0f}, {4.2f, 58.0f},
        {22.2f, 53.8f}, {23.8f, 53.8f}, {25.4f, 53.8f},
        {22.2f, 58.2f}, {23.8f, 58.2f}, {25.4f, 58.2f},
        {14.0f, 41.0f}, {19.5f, 56.0f}, {13.5f, 19.5f},
        {7.0f, 77.0f}, {21.0f, 77.0f}, {14.0f, 27.5f},
        {9.0f, 14.0f}, {17.2f, 14.0f}, {2.0f, 32.0f}, {26.0f, 49.0f}
    };
    for (const auto& [vx, vy] : via_xy) {
        b.vias.push_back({"GND", vx, vy, 0.6f, 0.3f});
    }

    // Crisp white silkscreen: board perimeter + component courtyards + section dividers
    auto add_rect_silk = [&](Side s, float x0, float y0, float x1, float y1, float w = 0.14f) {
        b.silkscreen.push_back({s, x0, y0, x1, y0, w});
        b.silkscreen.push_back({s, x1, y0, x1, y1, w});
        b.silkscreen.push_back({s, x1, y1, x0, y1, w});
        b.silkscreen.push_back({s, x0, y1, x0, y0, w});
    };
    add_rect_silk(Side::Top, 0.6f, 0.6f, 27.4f, 84.4f, 0.16f);
    add_rect_silk(Side::Bottom, 0.6f, 0.6f, 27.4f, 84.4f, 0.16f);

    // Functional zone divider lines on F.SilkS
    b.silkscreen.push_back({Side::Top, 1.2f, 62.6f, 26.8f, 62.6f, 0.14f}); // Pyro / RF divider
    b.silkscreen.push_back({Side::Top, 1.2f, 49.8f, 26.8f, 49.8f, 0.14f}); // RF / MCU divider
    b.silkscreen.push_back({Side::Top, 1.2f, 31.4f, 26.8f, 31.4f, 0.14f}); // MCU / Sensor Island
    b.silkscreen.push_back({Side::Top, 1.2f, 22.2f, 26.8f, 22.2f, 0.14f}); // Sensor / Power divider

    // Component silkscreen courtyards for major ICs
    for (const auto& c : b.components) {
        if (c.body_w_mm >= 2.8f) {
            float m = 0.25f;
            add_rect_silk(c.side, c.x_mm - c.body_w_mm * 0.5f - m, c.y_mm - c.body_h_mm * 0.5f - m,
                          c.x_mm + c.body_w_mm * 0.5f + m, c.y_mm + c.body_h_mm * 0.5f + m, 0.12f);
        }
    }

    // Dense 45-degree MCU fanout traces & ENIG test vias for authentic 4-layer board density
    for (int i = 0; i < 8; ++i) {
        float x = 10.5f + static_cast<float>(i) * 1.0f;
        b.tracks.push_back({"SPI1_SCK", Layer::F_Cu, x, 35.2f, x, 33.8f, 0.14f});
        b.tracks.push_back({"SPI1_SCK", Layer::F_Cu, x, 33.8f, x + (i < 4 ? -0.6f : 0.6f), 33.2f, 0.14f});
        b.tracks.push_back({"UART1_TX", Layer::F_Cu, x, 46.8f, x, 48.0f, 0.14f});
        b.tracks.push_back({"UART1_TX", Layer::F_Cu, x, 48.0f, x + (i < 4 ? -0.6f : 0.6f), 48.6f, 0.14f});
    }
    for (int i = 0; i < 6; ++i) {
        float y = 38.0f + static_cast<float>(i) * 1.2f;
        b.tracks.push_back({"SPI2_SCK", Layer::F_Cu, 19.6f, y, 20.6f, y, 0.14f});
        b.tracks.push_back({"SWDIO", Layer::F_Cu, 8.4f, y, 7.2f, y, 0.14f});
    }

    // Crisp vector-stroke silkscreen typography ("ENIGMA-01", "868MHZ", "PYRO", "GNSS")
    auto add_glyph = [&](Side s, char ch, float ox, float oy, float sz) {
        auto seg = [&](float x0, float y0, float x1, float y1) {
            b.silkscreen.push_back({s, ox + x0 * sz, oy + y0 * sz, ox + x1 * sz, oy + y1 * sz, 0.13f});
        };
        switch (ch) {
            case 'E': seg(0,0,0,1); seg(0,1,0.7f,1); seg(0,0.5f,0.6f,0.5f); seg(0,0,0.7f,0); break;
            case 'N': seg(0,0,0,1); seg(0,1,0.7f,0); seg(0.7f,0,0.7f,1); break;
            case 'I': seg(0.35f,0,0.35f,1); seg(0.1f,1,0.6f,1); seg(0.1f,0,0.6f,0); break;
            case 'G': seg(0.7f,0.85f,0.1f,1); seg(0.1f,1,0,0.5f); seg(0,0.5f,0.1f,0); seg(0.1f,0,0.7f,0); seg(0.7f,0,0.7f,0.5f); seg(0.4f,0.5f,0.7f,0.5f); break;
            case 'M': seg(0,0,0,1); seg(0,1,0.35f,0.4f); seg(0.35f,0.4f,0.7f,1); seg(0.7f,1,0.7f,0); break;
            case 'A': seg(0,0,0.35f,1); seg(0.35f,1,0.7f,0); seg(0.15f,0.38f,0.55f,0.38f); break;
            case '-': seg(0.1f,0.5f,0.6f,0.5f); break;
            case '0': seg(0,0,0,1); seg(0,1,0.7f,1); seg(0.7f,1,0.7f,0); seg(0.7f,0,0,0); break;
            case '1': seg(0.35f,0,0.35f,1); seg(0.15f,0.8f,0.35f,1); seg(0.1f,0,0.6f,0); break;
            case '8': seg(0,0,0,1); seg(0,1,0.7f,1); seg(0.7f,1,0.7f,0); seg(0.7f,0,0,0); seg(0,0.5f,0.7f,0.5f); break;
            case '6': seg(0.7f,1,0,1); seg(0,1,0,0); seg(0,0,0.7f,0); seg(0.7f,0,0.7f,0.5f); seg(0.7f,0.5f,0,0.5f); break;
            case 'H': seg(0,0,0,1); seg(0.7f,0,0.7f,1); seg(0,0.5f,0.7f,0.5f); break;
            case 'Z': seg(0,1,0.7f,1); seg(0.7f,1,0,0); seg(0,0,0.7f,0); break;
            case 'S': seg(0.7f,1,0,1); seg(0,1,0,0.5f); seg(0,0.5f,0.7f,0.5f); seg(0.7f,0.5f,0.7f,0); seg(0.7f,0,0,0); break;
            case 'R': seg(0,0,0,1); seg(0,1,0.65f,1); seg(0.65f,1,0.65f,0.55f); seg(0.65f,0.55f,0,0.55f); seg(0.3f,0.55f,0.7f,0); break;
            case 'V': seg(0,1,0.35f,0); seg(0.35f,0,0.7f,1); break;
            case 'P': seg(0,0,0,1); seg(0,1,0.65f,1); seg(0.65f,1,0.65f,0.5f); seg(0.65f,0.5f,0,0.5f); break;
            case 'Y': seg(0,1,0.35f,0.5f); seg(0.7f,1,0.35f,0.5f); seg(0.35f,0.5f,0.35f,0); break;
            case 'O': seg(0,0,0,1); seg(0,1,0.7f,1); seg(0.7f,1,0.7f,0); seg(0.7f,0,0,0); break;
            default: break;
        }
    };
    auto add_text = [&](Side s, const std::string& txt, float x, float y, float sz) {
        for (size_t i = 0; i < txt.size(); ++i) {
            add_glyph(s, txt[i], x + static_cast<float>(i) * (sz * 1.05f), y, sz);
        }
    };
    add_text(Side::Top, "ENIGMA-01", 8.2f, 31.7f, 1.15f);
    add_text(Side::Top, "868MHZ", 19.6f, 50.1f, 0.90f);
    add_text(Side::Top, "GNSS", 7.2f, 50.1f, 0.90f);
    add_text(Side::Top, "PYRO", 11.4f, 63.2f, 1.10f);
    add_text(Side::Bottom, "ENIGMA-01 REV1", 6.5f, 52.0f, 1.35f);

    return b;
}

DrcResult run_board_drc(const BoardSpec& board) {
    DrcResult res;
    constexpr float kEdgeMargin = 0.25f;

    auto bounds = [](const Component& c) {
        float hw = c.body_w_mm * 0.5f;
        float hh = c.body_h_mm * 0.5f;
        return std::array<float, 4>{c.x_mm - hw, c.y_mm - hh, c.x_mm + hw, c.y_mm + hh};
    };

    for (size_t i = 0; i < board.components.size(); ++i) {
        const auto& c = board.components[i];
        auto [x0, y0, x1, y1] = bounds(c);

        if (x0 < kEdgeMargin || y0 < kEdgeMargin ||
            x1 > board.width_mm - kEdgeMargin || y1 > board.height_mm - kEdgeMargin) {
            res.passed = false;
            std::ostringstream oss;
            oss << "KEEP-IN VIOLATION: " << c.ref << " bounds [" << x0 << "," << y0
                << "]..[" << x1 << "," << y1 << "] outside " << board.width_mm << "x" << board.height_mm;
            res.errors.push_back(oss.str());
        }

        for (const auto& mh : board.mounting_holes) {
            float r = mh.keepout_diameter_mm * 0.5f;
            float cx = std::clamp(mh.x_mm, x0, x1);
            float cy = std::clamp(mh.y_mm, y0, y1);
            float dx = mh.x_mm - cx;
            float dy = mh.y_mm - cy;
            if (dx * dx + dy * dy < r * r) {
                res.passed = false;
                std::ostringstream oss;
                oss << "MOUNTING HOLE COLLISION: " << c.ref << " encroaches on M2.5 hole at ("
                    << mh.x_mm << "," << mh.y_mm << ")";
                res.errors.push_back(oss.str());
            }
        }

        for (size_t j = i + 1; j < board.components.size(); ++j) {
            const auto& o = board.components[j];
            if (c.side != o.side) continue;
            auto [ox0, oy0, ox1, oy1] = bounds(o);
            if (x0 < ox1 && x1 > ox0 && y0 < oy1 && y1 > oy0) {
                res.passed = false;
                std::ostringstream oss;
                oss << "COMPONENT COLLISION: " << c.ref << " overlaps " << o.ref;
                res.errors.push_back(oss.str());
            }
        }
    }

    return res;
}

} // namespace enigma::hw
