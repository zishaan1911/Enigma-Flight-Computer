#include "enigma/viewer/hud.hpp"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif
#include <GL/gl.h>

#include <algorithm>

namespace enigma::viewer {

void TelemetryHud::push_altitude(float alt_m) {
    alt_history_.push_back(alt_m);
    if (alt_history_.size() > 360) {
        alt_history_.erase(alt_history_.begin());
    }
}

void TelemetryHud::draw_rect(float x, float y, float w, float h, float r, float g, float b, float a) const {
    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
    glVertex2f(x, y);
    glVertex2f(x + w, y);
    glVertex2f(x + w, y + h);
    glVertex2f(x, y + h);
    glEnd();
}

void TelemetryHud::render(int fb_w, int fb_h, const FlightSnapshot& snap, bool /*xray_mode*/) {
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);

    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0.0, static_cast<double>(fb_w), static_cast<double>(fb_h), 0.0, -1.0, 1.0);

    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();

    // Bottom-left altitude sparkline panel
    float px = 18.0f, py = static_cast<float>(fb_h) - 138.0f, pw = 320.0f, ph = 120.0f;
    draw_rect(px, py, pw, ph, 0.04f, 0.06f, 0.09f, 0.78f);

    if (alt_history_.size() >= 2) {
        float max_a = 100.0f;
        for (float a : alt_history_) max_a = std::max(max_a, a);

        glColor4f(0.18f, 0.85f, 0.62f, 0.95f);
        glLineWidth(2.0f);
        glBegin(GL_LINE_STRIP);
        for (size_t i = 0; i < alt_history_.size(); ++i) {
            float tx = px + 10.0f + (pw - 20.0f) * (static_cast<float>(i) / static_cast<float>(alt_history_.size() - 1));
            float ty = py + ph - 10.0f - (ph - 24.0f) * std::clamp(alt_history_[i] / max_a, 0.0f, 1.0f);
            glVertex2f(tx, ty);
        }
        glEnd();
    }

    // Bottom-right 4x Pyro channel status bars (green = continuity, red = firing, amber = fired)
    float bx = static_cast<float>(fb_w) - 180.0f;
    float by = static_cast<float>(fb_h) - 54.0f;
    draw_rect(bx - 10.0f, by - 10.0f, 172.0f, 46.0f, 0.04f, 0.06f, 0.09f, 0.78f);
    for (int i = 0; i < 4; ++i) {
        float r = 0.25f, g = 0.28f, b = 0.32f;
        if (snap.pyro[i].firing)             { r = 1.0f; g = 0.25f; b = 0.12f; }
        else if (snap.pyro[i].fired_once)    { r = 0.95f; g = 0.68f; b = 0.12f; }
        else if (snap.pyro[i].continuity_ok) { r = 0.12f; g = 0.86f; b = 0.38f; }
        draw_rect(bx + static_cast<float>(i) * 40.0f, by, 30.0f, 26.0f, r, g, b, 0.95f);
    }

    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
}

} // namespace enigma::viewer
