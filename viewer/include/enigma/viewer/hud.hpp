#pragma once

#include "enigma/flight_computer.hpp"
#include <vector>

namespace enigma::viewer {

class TelemetryHud {
public:
    void push_altitude(float alt_m);
    void clear_history() { alt_history_.clear(); }
    void render(int fb_w, int fb_h, const FlightSnapshot& snap, bool xray_mode);

private:
    std::vector<float> alt_history_;
    void draw_rect(float x, float y, float w, float h, float r, float g, float b, float a) const;
};

} // namespace enigma::viewer
