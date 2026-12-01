#include "enigma/board_spec.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace fs = std::filesystem;

namespace enigma::hw {

namespace {

struct WorldBox {
    std::string label;
    float cx, cy, cz;
    float sx, sy, sz;
    ColorRGB color;
};

std::vector<WorldBox> collect_world_boxes(const BoardSpec& board) {
    std::vector<WorldBox> boxes;

    // 4-Layer FR-4 PCB Substrate (matte black soldermask, exact 28.0 x 85.0 x 1.6 mm)
    boxes.push_back({
        "PCB_FR4_4LAYER",
        board.width_mm * 0.5f, board.height_mm * 0.5f, 0.0f,
        board.width_mm, board.height_mm, board.thickness_mm,
        {0.07f, 0.08f, 0.09f}
    });

    // Copper traces on F.Cu and B.Cu
    for (size_t i = 0; i < board.tracks.size(); ++i) {
        const auto& tr = board.tracks[i];
        if (tr.layer != Layer::F_Cu && tr.layer != Layer::B_Cu) continue;
        float mx = 0.5f * (tr.x1_mm + tr.x2_mm);
        float my = 0.5f * (tr.y1_mm + tr.y2_mm);
        float dx = std::abs(tr.x2_mm - tr.x1_mm);
        float dy = std::abs(tr.y2_mm - tr.y1_mm);
        float z = (tr.layer == Layer::F_Cu) ? (board.thickness_mm * 0.5f + 0.02f)
                                            : (-board.thickness_mm * 0.5f - 0.02f);
        boxes.push_back({
            "TRACK_" + tr.net + "_" + std::to_string(i),
            mx, my, z,
            std::max(dx, tr.width_mm), std::max(dy, tr.width_mm), 0.035f,
            {0.76f, 0.54f, 0.22f}
        });
    }

    // All 1:1 3D component solids + ENIG gold pads
    const float half_t = board.thickness_mm * 0.5f;
    for (const auto& c : board.components) {
        const float z_sign = (c.side == Side::Top) ? 1.0f : -1.0f;
        const float base_z = z_sign * half_t;

        for (size_t p = 0; p < c.pads.size(); ++p) {
            const auto& pad = c.pads[p];
            boxes.push_back({
                c.ref + "_PAD_" + pad.number,
                c.x_mm + pad.x_mm, c.y_mm + pad.y_mm, base_z + z_sign * 0.018f,
                pad.width_mm, pad.height_mm, 0.035f,
                {0.88f, 0.72f, 0.25f}
            });
        }

        for (size_t s = 0; s < c.solids.size(); ++s) {
            const auto& sol = c.solids[s];
            boxes.push_back({
                c.ref + "_BODY_" + std::to_string(s),
                c.x_mm + sol.cx, c.y_mm + sol.cy, base_z + z_sign * sol.cz,
                sol.sx, sol.sy, sol.sz,
                sol.color
            });
        }
    }
    return boxes;
}

void write_obj_box(std::ofstream& obj, int& v_offset, const WorldBox& b, const std::string& mat) {
    float x0 = b.cx - b.sx * 0.5f, x1 = b.cx + b.sx * 0.5f;
    float y0 = b.cy - b.sy * 0.5f, y1 = b.cy + b.sy * 0.5f;
    float z0 = b.cz - b.sz * 0.5f, z1 = b.cz + b.sz * 0.5f;

    obj << "o " << b.label << "\nusemtl " << mat << "\n";
    obj << "v " << x0 << " " << y0 << " " << z0 << "\n"
        << "v " << x1 << " " << y0 << " " << z0 << "\n"
        << "v " << x1 << " " << y1 << " " << z0 << "\n"
        << "v " << x0 << " " << y1 << " " << z0 << "\n"
        << "v " << x0 << " " << y0 << " " << z1 << "\n"
        << "v " << x1 << " " << y0 << " " << z1 << "\n"
        << "v " << x1 << " " << y1 << " " << z1 << "\n"
        << "v " << x0 << " " << y1 << " " << z1 << "\n";

    int o = v_offset;
    // 12 triangles (6 faces)
    obj << "f " << o+1 << " " << o+3 << " " << o+2 << "\n"
        << "f " << o+1 << " " << o+4 << " " << o+3 << "\n"
        << "f " << o+5 << " " << o+6 << " " << o+7 << "\n"
        << "f " << o+5 << " " << o+7 << " " << o+8 << "\n"
        << "f " << o+1 << " " << o+2 << " " << o+6 << "\n"
        << "f " << o+1 << " " << o+6 << " " << o+5 << "\n"
        << "f " << o+2 << " " << o+3 << " " << o+7 << "\n"
        << "f " << o+2 << " " << o+7 << " " << o+6 << "\n"
        << "f " << o+3 << " " << o+4 << " " << o+8 << "\n"
        << "f " << o+3 << " " << o+8 << " " << o+7 << "\n"
        << "f " << o+4 << " " << o+1 << " " << o+5 << "\n"
        << "f " << o+4 << " " << o+5 << " " << o+8 << "\n";
    v_offset += 8;
}

bool write_step_ap214(const std::vector<WorldBox>& boxes, const fs::path& step_path, std::string& err) {
    std::ofstream f(step_path);
    if (!f) { err = "Failed to write STEP file"; return false; }

    f << std::fixed << std::setprecision(4);
    f << "ISO-10303-21;\n"
      << "HEADER;\n"
      << "FILE_DESCRIPTION(('Enigma-01 38mm Rocket Flight Computer 1:1 3D PCB Assembly'),'2;1');\n"
      << "FILE_NAME('enigma01_assembly.step','2026-12-08T00:00:00',('Enigma-01'),('Enigma-01'),'enigma_pcb_gen','enigma_pcb_gen','');\n"
      << "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\n"
      << "ENDSEC;\n"
      << "DATA;\n"
      << "#1=APPLICATION_CONTEXT('automotive design');\n"
      << "#2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);\n"
      << "#3=PRODUCT_CONTEXT('',#1,'mechanical');\n"
      << "#4=PRODUCT('Enigma-01','Enigma-01 38mm Flight Computer 1:1 PCB','4-layer 28x85mm',(#3));\n"
      << "#5=PRODUCT_DEFINITION_FORMATION('1.0','',#4);\n"
      << "#6=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');\n"
      << "#7=PRODUCT_DEFINITION('design','',#5,#6);\n"
      << "#8=PRODUCT_DEFINITION_SHAPE('','',#7);\n"
      << "#9=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n"
      << "#10=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));\n"
      << "#11=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());\n"
      << "#12=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.001),#9,'distance_accuracy_value','1:1 mm');\n"
      << "#13=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#12))"
      << "GLOBAL_UNIT_ASSIGNED_CONTEXT((#9,#10,#11))REPRESENTATION_CONTEXT('Enigma-01','3D'));\n"
      << "#14=CARTESIAN_POINT('Origin',(0.0,0.0,0.0));\n"
      << "#15=DIRECTION('Z',(0.0,0.0,1.0));\n"
      << "#16=DIRECTION('X',(1.0,0.0,0.0));\n"
      << "#17=AXIS2_PLACEMENT_3D('',#14,#15,#16);\n";

    int id = 20;
    std::vector<int> block_ids;
    block_ids.reserve(boxes.size());

    for (const auto& b : boxes) {
        int pt = id++;
        int ax = id++;
        int blk = id++;
        float x0 = b.cx - b.sx * 0.5f;
        float y0 = b.cy - b.sy * 0.5f;
        float z0 = b.cz - b.sz * 0.5f;
        f << "#" << pt << "=CARTESIAN_POINT('',(" << x0 << "," << y0 << "," << z0 << "));\n"
          << "#" << ax << "=AXIS2_PLACEMENT_3D('',#" << pt << ",#15,#16);\n"
          << "#" << blk << "=BLOCK('" << b.label << "',#" << ax << "," << b.sx << "," << b.sy << "," << b.sz << ");\n";
        block_ids.push_back(blk);
    }

    int rep = id++;
    f << "#" << rep << "=CSG_SHAPE_REPRESENTATION('Enigma-01',(#17";
    for (int bid : block_ids) f << ",#" << bid;
    f << "),#13);\n"
      << "#" << id << "=SHAPE_DEFINITION_REPRESENTATION(#8,#" << rep << ");\n"
      << "ENDSEC;\n"
      << "END-ISO-10303-21;\n";

    return true;
}

bool write_vrml_parts(const BoardSpec& board, const fs::path& parts_dir, std::string& err) {
    fs::create_directories(parts_dir);
    // KiCad VRML 2.0 expects units in 0.1 inch = 2.54 mm
    constexpr float kMmToKicadVrml = 1.0f / 2.54f;

    for (const auto& c : board.components) {
        std::ofstream f(parts_dir / (c.ref + ".wrl"));
        if (!f) { err = "Failed to write VRML for " + c.ref; return false; }
        f << "#VRML V2.0 utf8\n"
          << "# Enigma-01 1:1 3D Part: " << c.ref << " (" << c.mpn << ")\n"
          << std::fixed << std::setprecision(4);

        for (const auto& s : c.solids) {
            f << "Transform {\n"
              << "  translation " << (s.cx * kMmToKicadVrml) << " " << (s.cy * kMmToKicadVrml) << " " << (s.cz * kMmToKicadVrml) << "\n"
              << "  children [ Shape {\n"
              << "    appearance Appearance { material Material { diffuseColor "
              << s.color.r << " " << s.color.g << " " << s.color.b << " shininess "
              << (1.0f - s.roughness) << " } }\n"
              << "    geometry Box { size "
              << (s.sx * kMmToKicadVrml) << " " << (s.sy * kMmToKicadVrml) << " " << (s.sz * kMmToKicadVrml) << " }\n"
              << "  } ]\n"
              << "}\n";
        }
    }
    return true;
}

} // namespace

bool export_cad_models(const BoardSpec& board, const std::string& out_dir, std::string& err) {
    try {
        fs::path cad_dir = fs::path(out_dir) / "3d";
        fs::create_directories(cad_dir);

        auto boxes = collect_world_boxes(board);

        // 1. ISO 10303-21 STEP AP214
        if (!write_step_ap214(boxes, cad_dir / "enigma01_assembly.step", err)) {
            return false;
        }

        // 2. Per-part KiCad VRML 2.0 (.wrl)
        if (!write_vrml_parts(board, cad_dir / "parts", err)) {
            return false;
        }

        // 3. Wavefront OBJ + MTL (exact 1:1 mm)
        std::ofstream mtl(cad_dir / "enigma01_assembly.mtl");
        std::ofstream obj(cad_dir / "enigma01_assembly.obj");
        if (!mtl || !obj) { err = "Failed to write OBJ/MTL"; return false; }

        obj << "# Enigma-01 38mm Rocket Flight Computer 1:1 3D PCB Assembly (units: mm)\n"
            << "mtllib enigma01_assembly.mtl\n"
            << std::fixed << std::setprecision(4);
        mtl << "# Enigma-01 Materials\n" << std::fixed << std::setprecision(4);

        int v_offset = 0;
        for (size_t i = 0; i < boxes.size(); ++i) {
            std::string mname = "mat_" + std::to_string(i);
            mtl << "newmtl " << mname << "\n"
                << "Kd " << boxes[i].color.r << " " << boxes[i].color.g << " " << boxes[i].color.b << "\n"
                << "Ks 0.4 0.4 0.4\nNs 64.0\n\n";
            write_obj_box(obj, v_offset, boxes[i], mname);
        }
    } catch (const std::exception& ex) {
        err = ex.what();
        return false;
    }
    return true;
}

} // namespace enigma::hw
