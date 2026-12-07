#include "enigma/viewer/renderer.hpp"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif
#include <GL/gl.h>

#include <algorithm>
#include <cmath>

namespace enigma::viewer {

namespace {
constexpr float kPi = 3.14159265358979323846f;

void set_perspective(float fov_y_deg, float aspect, float znear, float zfar) {
    float f = 1.0f / std::tan(fov_y_deg * 0.5f * kPi / 180.0f);
    float m[16]{};
    m[0] = f / aspect;
    m[5] = f;
    m[10] = (zfar + znear) / (znear - zfar);
    m[11] = -1.0f;
    m[14] = (2.0f * zfar * znear) / (znear - zfar);
    glMultMatrixf(m);
}
} // namespace

void PcbRenderer::draw_box(float cx, float cy, float cz, float sx, float sy, float sz,
                           float r, float g, float b, float a, bool emissive) const {
    float x0 = cx - sx * 0.5f, x1 = cx + sx * 0.5f;
    float y0 = cy - sy * 0.5f, y1 = cy + sy * 0.5f;
    float z0 = cz - sz * 0.5f, z1 = cz + sz * 0.5f;

    if (emissive) {
        float em[4]{r * 0.85f, g * 0.85f, b * 0.85f, 1.0f};
        glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, em);
    } else {
        float em[4]{0.0f, 0.0f, 0.0f, 1.0f};
        glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, em);
    }

    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
    // +Z
    glNormal3f(0, 0, 1);
    glVertex3f(x0, y0, z1); glVertex3f(x1, y0, z1); glVertex3f(x1, y1, z1); glVertex3f(x0, y1, z1);
    // -Z
    glNormal3f(0, 0, -1);
    glVertex3f(x0, y1, z0); glVertex3f(x1, y1, z0); glVertex3f(x1, y0, z0); glVertex3f(x0, y0, z0);
    // +Y
    glNormal3f(0, 1, 0);
    glVertex3f(x0, y1, z0); glVertex3f(x0, y1, z1); glVertex3f(x1, y1, z1); glVertex3f(x1, y1, z0);
    // -Y
    glNormal3f(0, -1, 0);
    glVertex3f(x0, y0, z1); glVertex3f(x0, y0, z0); glVertex3f(x1, y0, z0); glVertex3f(x1, y0, z1);
    // +X
    glNormal3f(1, 0, 0);
    glVertex3f(x1, y0, z0); glVertex3f(x1, y1, z0); glVertex3f(x1, y1, z1); glVertex3f(x1, y0, z1);
    // -X
    glNormal3f(-1, 0, 0);
    glVertex3f(x0, y0, z1); glVertex3f(x0, y1, z1); glVertex3f(x0, y1, z0); glVertex3f(x0, y0, z0);
    glEnd();
}

void PcbRenderer::draw_cylinder_z(float cx, float cy, float z0, float z1, float radius,
                                  int segments, float r, float g, float b) const {
    float em[4]{0.0f, 0.0f, 0.0f, 1.0f};
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, em);
    glColor4f(r, g, b, 1.0f);
    glBegin(GL_QUAD_STRIP);
    for (int i = 0; i <= segments; ++i) {
        float ang = (2.0f * kPi * static_cast<float>(i)) / static_cast<float>(segments);
        float nx = std::cos(ang), ny = std::sin(ang);
        glNormal3f(nx, ny, 0.0f);
        glVertex3f(cx + radius * nx, cy + radius * ny, z0);
        glVertex3f(cx + radius * nx, cy + radius * ny, z1);
    }
    glEnd();
}

void PcbRenderer::render(int fb_w, int fb_h, const CameraState& cam, const RenderOptions& opt,
                         const FlightSnapshot& snap, const std::array<bool, 4>& leds,
                         const std::array<bool, 4>& pyro_firing) {
    glViewport(0, 0, fb_w, fb_h);
    glClearColor(0.055f, 0.068f, 0.095f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_LIGHT1);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);

    float light0_pos[4]{45.0f, -60.0f, 90.0f, 0.0f};
    float light0_diff[4]{0.95f, 0.95f, 0.98f, 1.0f};
    float light0_spec[4]{0.65f, 0.65f, 0.70f, 1.0f};
    glLightfv(GL_LIGHT0, GL_POSITION, light0_pos);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, light0_diff);
    glLightfv(GL_LIGHT0, GL_SPECULAR, light0_spec);

    float light1_pos[4]{-50.0f, 70.0f, -60.0f, 0.0f};
    float light1_diff[4]{0.35f, 0.45f, 0.60f, 1.0f};
    glLightfv(GL_LIGHT1, GL_POSITION, light1_pos);
    glLightfv(GL_LIGHT1, GL_DIFFUSE, light1_diff);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    float aspect = (fb_h > 0) ? (static_cast<float>(fb_w) / static_cast<float>(fb_h)) : 1.6f;
    set_perspective(42.0f, aspect, 1.0f, 600.0f);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glTranslatef(cam.pan_x_mm, cam.pan_y_mm, -cam.distance_mm);
    glRotatef(-cam.pitch_deg, 1.0f, 0.0f, 0.0f);
    glRotatef(cam.yaw_deg, 0.0f, 0.0f, 1.0f);

    // Optional live flight attitude rotation from Mahony AHRS quaternion
    if (opt.animate_flight_attitude) {
        const auto& q = snap.quat;
        float r00 = 1 - 2 * (q.y * q.y + q.z * q.z);
        float r01 = 2 * (q.x * q.y - q.w * q.z);
        float r02 = 2 * (q.x * q.z + q.w * q.y);
        float r10 = 2 * (q.x * q.y + q.w * q.z);
        float r11 = 1 - 2 * (q.x * q.x + q.z * q.z);
        float r12 = 2 * (q.y * q.z - q.w * q.x);
        float r20 = 2 * (q.x * q.z - q.w * q.y);
        float r21 = 2 * (q.y * q.z + q.w * q.x);
        float r22 = 1 - 2 * (q.x * q.x + q.y * q.y);
        float rm[16]{
            r00, r10, r20, 0,
            r01, r11, r21, 0,
            r02, r12, r22, 0,
            0,   0,   0,   1
        };
        glMultMatrixf(rm);
    }

    // Center the 28x85 mm PCB at world origin
    glTranslatef(-board_.width_mm * 0.5f, -board_.height_mm * 0.5f, 0.0f);

    const float half_t = board_.thickness_mm * 0.5f;

    // 1. Copper inner planes (In1.Cu solid GND & In2.Cu power) when X-Ray or inner layers active
    if (opt.xray_pcb || opt.show_inner_planes) {
        draw_box(board_.width_mm * 0.5f, board_.height_mm * 0.5f, 0.25f,
                 board_.width_mm - 0.8f, board_.height_mm - 0.8f, 0.04f,
                 0.18f, 0.52f, 0.72f, 0.45f, false);
        draw_box(board_.width_mm * 0.5f, board_.height_mm * 0.5f, -0.25f,
                 board_.width_mm - 0.8f, board_.height_mm - 0.8f, 0.04f,
                 0.78f, 0.36f, 0.14f, 0.45f, false);
    }

    // 2. Routed Copper Tracks
    for (const auto& tr : board_.tracks) {
        if (tr.layer == hw::Layer::F_Cu && !opt.show_top_copper) continue;
        if (tr.layer == hw::Layer::B_Cu && !opt.show_bottom_copper) continue;
        if ((tr.layer == hw::Layer::In1_Cu || tr.layer == hw::Layer::In2_Cu) && !opt.xray_pcb && !opt.show_inner_planes) continue;

        float z = half_t + 0.025f;
        float cr = 0.84f, cg = 0.62f, cb = 0.24f;
        if (tr.layer == hw::Layer::B_Cu) { z = -half_t - 0.025f; cr = 0.25f; cg = 0.65f; cb = 0.90f; }
        else if (tr.layer == hw::Layer::In2_Cu) { z = -0.25f; cr = 0.92f; cg = 0.42f; cb = 0.15f; }

        float dx = tr.x2_mm - tr.x1_mm;
        float dy = tr.y2_mm - tr.y1_mm;
        float len = std::sqrt(dx * dx + dy * dy);
        float ang = std::atan2(dy, dx) * 180.0f / kPi;
        glPushMatrix();
        glTranslatef(0.5f * (tr.x1_mm + tr.x2_mm), 0.5f * (tr.y1_mm + tr.y2_mm), z);
        glRotatef(ang, 0.0f, 0.0f, 1.0f);
        draw_box(0.0f, 0.0f, 0.0f, len, tr.width_mm, 0.04f, cr, cg, cb, 1.0f, false);
        glPopMatrix();
    }

    // 3. Mounting Holes (ENIG gold annular rings) & Stitching Vias
    for (const auto& mh : board_.mounting_holes) {
        draw_cylinder_z(mh.x_mm, mh.y_mm, -half_t - 0.04f, half_t + 0.04f, mh.keepout_diameter_mm * 0.5f, 20, 0.88f, 0.72f, 0.25f);
        draw_cylinder_z(mh.x_mm, mh.y_mm, -half_t - 0.06f, half_t + 0.06f, mh.drill_mm * 0.5f, 20, 0.05f, 0.06f, 0.08f);
    }
    for (const auto& v : board_.vias) {
        draw_cylinder_z(v.x_mm, v.y_mm, -half_t - 0.03f, half_t + 0.03f, v.diameter_mm * 0.5f, 10, 0.88f, 0.72f, 0.25f);
    }

    // 4. All Real 1:1 Electronic Components (ENIG pads + 3D bodies, pins, shields, cylinders, connectors)
    for (const auto& c : board_.components) {
        const float z_sign = (c.side == hw::Side::Top) ? 1.0f : -1.0f;
        const float base_z = z_sign * half_t;

        // Live LED glow state for D1..D4
        bool led_on = false;
        if (c.ref == "D1") led_on = leds[0];
        else if (c.ref == "D2") led_on = leds[1];
        else if (c.ref == "D3") led_on = leds[2];
        else if (c.ref == "D4") led_on = leds[3];

        // ENIG Gold Pads
        for (const auto& p : c.pads) {
            draw_box(c.x_mm + p.x_mm, c.y_mm + p.y_mm, base_z + z_sign * 0.02f,
                     p.width_mm, p.height_mm, 0.035f, 0.92f, 0.74f, 0.24f, 1.0f, false);
        }

        // 3D Solid Box Primitives
        for (const auto& s : c.solids) {
            bool em = s.emissive && led_on;
            float cr = s.color.r, cg = s.color.g, cb = s.color.b;
            if (s.emissive && !led_on) {
                cr *= 0.22f; cg *= 0.22f; cb *= 0.22f;
            }
            draw_box(c.x_mm + s.cx, c.y_mm + s.cy, base_z + z_sign * s.cz,
                     s.sx, s.sy, s.sz, cr, cg, cb, 1.0f, em);
        }

        // 3D Cylindrical Primitives (u.FL coaxial barrels, stainless screw heads, vent ports, buzzer)
        for (const auto& cyl : c.cylinders) {
            float z0 = base_z + z_sign * cyl.z0;
            float z1 = base_z + z_sign * cyl.z1;
            draw_cylinder_z(c.x_mm + cyl.cx, c.y_mm + cyl.cy,
                            std::min(z0, z1), std::max(z0, z1),
                            cyl.radius, 18, cyl.color.r, cyl.color.g, cyl.color.b);
        }
    }

    // 4b. Crisp white Silkscreen lines & component courtyards
    for (const auto& sl : board_.silkscreen) {
        float z = (sl.side == hw::Side::Top) ? (half_t + 0.032f) : (-half_t - 0.032f);
        float dx = sl.x2_mm - sl.x1_mm;
        float dy = sl.y2_mm - sl.y1_mm;
        float len = std::sqrt(dx * dx + dy * dy);
        float ang = std::atan2(dy, dx) * 180.0f / kPi;
        glPushMatrix();
        glTranslatef(0.5f * (sl.x1_mm + sl.x2_mm), 0.5f * (sl.y1_mm + sl.y2_mm), z);
        glRotatef(ang, 0.0f, 0.0f, 1.0f);
        draw_box(0.0f, 0.0f, 0.0f, len, sl.width_mm, 0.02f, 0.88f, 0.89f, 0.90f, 0.92f, false);
        glPopMatrix();
    }

    // 5. Live Pyro Ignition Arc Flashes above J8/J9 screw terminals when firing
    const float pyro_x[4] = {10.5f, 17.5f, 10.5f, 17.5f};
    const float pyro_y[4] = {80.5f, 80.5f, 72.5f, 72.5f};
    for (int i = 0; i < 4; ++i) {
        if (pyro_firing[i]) {
            draw_box(pyro_x[i], pyro_y[i], half_t + 11.2f, 3.2f, 3.2f, 3.2f, 1.0f, 0.55f, 0.08f, 0.92f, true);
        }
    }

    // 6. 4-Layer Matte Black FR-4 PCB Substrate (drawn last if X-Ray transparent)
    float pcb_alpha = opt.xray_pcb ? 0.28f : 1.0f;
    draw_box(board_.width_mm * 0.5f, board_.height_mm * 0.5f, 0.0f,
             board_.width_mm, board_.height_mm, board_.thickness_mm,
             0.075f, 0.085f, 0.095f, pcb_alpha, false);
}

} // namespace enigma::viewer
