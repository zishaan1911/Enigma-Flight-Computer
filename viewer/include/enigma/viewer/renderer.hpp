#pragma once

#include "enigma/board_spec.hpp"
#include "enigma/flight_computer.hpp"
#include <array>

namespace enigma::viewer {

struct CameraState {
    float yaw_deg{-35.0f};
    float pitch_deg{32.0f};
    float distance_mm{125.0f};
    float pan_x_mm{0.0f};
    float pan_y_mm{0.0f};
};

struct RenderOptions {
    bool xray_pcb{false};
    bool show_top_copper{true};
    bool show_inner_planes{false};
    bool show_bottom_copper{true};
    bool animate_flight_attitude{false};
};

class PcbRenderer {
public:
    explicit PcbRenderer(const hw::BoardSpec& board) : board_(board) {}

    void render(int fb_w, int fb_h, const CameraState& cam, const RenderOptions& opt,
                const FlightSnapshot& snap, const std::array<bool, 4>& leds,
                const std::array<bool, 4>& pyro_firing);

private:
    const hw::BoardSpec& board_;
    void draw_box(float cx, float cy, float cz, float sx, float sy, float sz,
                  float r, float g, float b, float a = 1.0f, bool emissive = false) const;
    void draw_cylinder_z(float cx, float cy, float z0, float z1, float radius,
                         int segments, float r, float g, float b) const;
};

} // namespace enigma::viewer
