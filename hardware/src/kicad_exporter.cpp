#include "enigma/board_spec.hpp"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace fs = std::filesystem;

namespace enigma::hw {

namespace {

std::string layer_to_kicad(Layer l) {
    switch (l) {
        case Layer::F_Cu:   return "F.Cu";
        case Layer::In1_Cu: return "In1.Cu";
        case Layer::In2_Cu: return "In2.Cu";
        case Layer::B_Cu:   return "B.Cu";
    }
    return "F.Cu";
}

int net_index(const BoardSpec& board, const std::string& net_name) {
    for (size_t i = 0; i < board.nets.size(); ++i) {
        if (board.nets[i] == net_name) return static_cast<int>(i) + 1;
    }
    return 0;
}

std::string deterministic_uuid(uint32_t seed) {
    std::ostringstream oss;
    oss << std::hex << std::setfill('0')
        << std::setw(8) << (0xE0100000u + seed) << "-"
        << std::setw(4) << (0x4000u + (seed & 0x0FFFu)) << "-"
        << std::setw(4) << (0x8000u + ((seed * 31u) & 0x0FFFu)) << "-"
        << std::setw(4) << (0xA000u + ((seed * 97u) & 0x0FFFu)) << "-"
        << std::setw(12) << (0x0000E0100000ULL + seed * 131ULL);
    return oss.str();
}

} // namespace

bool export_kicad_project(const BoardSpec& board, const std::string& out_dir, std::string& err) {
    try {
        fs::path kicad_dir = fs::path(out_dir) / "kicad";
        fs::path fab_dir = fs::path(out_dir) / "fab";
        fs::create_directories(kicad_dir);
        fs::create_directories(fab_dir);

        // 1. enigma01.kicad_pro
        {
            std::ofstream f(kicad_dir / "enigma01.kicad_pro");
            if (!f) { err = "Failed to write enigma01.kicad_pro"; return false; }
            f << R"({
  "board": {
    "design_settings": {
      "rules": {
        "min_copper_edge_clearance": 0.25,
        "min_track_width": 0.127,
        "min_via_annular_width": 0.125,
        "min_via_diameter": 0.5
      }
    }
  },
  "meta": {
    "filename": "enigma01.kicad_pro",
    "version": 1
  },
  "schematic": {
    "meta": { "version": 1 }
  }
}
)";
        }

        // 2. enigma01.kicad_sch (KiCad 8 schematic with all components & metadata)
        {
            std::ofstream f(kicad_dir / "enigma01.kicad_sch");
            if (!f) { err = "Failed to write enigma01.kicad_sch"; return false; }
            f << "(kicad_sch\n"
              << "  (version 20231120)\n"
              << "  (generator \"enigma_pcb_gen\")\n"
              << "  (uuid \"" << deterministic_uuid(1) << "\")\n"
              << "  (paper \"A3\")\n"
              << "  (title_block\n"
              << "    (title \"" << board.name << " 38mm Rocket Flight Computer\")\n"
              << "    (rev \"" << board.revision << "\")\n"
              << "    (comment 1 \"STM32F405RGT6 + BMI088 + ADXL375 + MS5611 + MAX-M10S + SX1262 868MHz\")\n"
              << "    (comment 2 \"4-Layer 28x85mm ENIG | Shared 2S LiPo | 4x Pyro Channels | Dual u.FL\")\n"
              << "  )\n";

            uint32_t uid = 100;
            for (size_t i = 0; i < board.components.size(); ++i) {
                const auto& c = board.components[i];
                double sx = 30.0 + (i % 6) * 58.0;
                double sy = 30.0 + (i / 6) * 32.0;
                f << "  (text \"" << c.ref << " | " << c.value << " (" << c.mpn << ")\\n"
                  << c.description << "\" (at " << std::fixed << std::setprecision(2)
                  << sx << " " << sy << " 0)\n"
                  << "    (effects (font (size 1.5 1.5)) (justify left top))\n"
                  << "    (uuid \"" << deterministic_uuid(uid++) << "\")\n"
                  << "  )\n";
            }
            f << ")\n";
        }

        // 3. enigma01.kicad_pcb (KiCad 8 4-layer routed PCB + 1:1 3D VRML links)
        {
            std::ofstream f(kicad_dir / "enigma01.kicad_pcb");
            if (!f) { err = "Failed to write enigma01.kicad_pcb"; return false; }
            f << std::fixed << std::setprecision(3);
            f << "(kicad_pcb\n"
              << "  (version 20240108)\n"
              << "  (generator \"enigma_pcb_gen\")\n"
              << "  (general (thickness " << board.thickness_mm << "))\n"
              << "  (paper \"A4\")\n"
              << "  (layers\n"
              << "    (0 \"F.Cu\" signal)\n"
              << "    (1 \"In1.Cu\" power \"GND\")\n"
              << "    (2 \"In2.Cu\" power \"3V3_PWR\")\n"
              << "    (31 \"B.Cu\" signal)\n"
              << "    (36 \"B.SilkS\" user \"B.Silkscreen\")\n"
              << "    (37 \"F.SilkS\" user \"F.Silkscreen\")\n"
              << "    (38 \"B.Mask\" user)\n"
              << "    (39 \"F.Mask\" user)\n"
              << "    (44 \"Edge.Cuts\" user)\n"
              << "  )\n"
              << "  (setup\n"
              << "    (stackup\n"
              << "      (layer \"F.Cu\" (type \"copper\") (thickness 0.035))\n"
              << "      (layer \"dielectric 1\" (type \"prepreg\") (thickness 0.21) (material \"FR4\") (epsilon_r 4.4))\n"
              << "      (layer \"In1.Cu\" (type \"copper\") (thickness 0.0152))\n"
              << "      (layer \"dielectric 2\" (type \"core\") (thickness 1.065) (material \"FR4\") (epsilon_r 4.6))\n"
              << "      (layer \"In2.Cu\" (type \"copper\") (thickness 0.0152))\n"
              << "      (layer \"dielectric 3\" (type \"prepreg\") (thickness 0.21) (material \"FR4\") (epsilon_r 4.4))\n"
              << "      (layer \"B.Cu\" (type \"copper\") (thickness 0.035))\n"
              << "      (copper_finish \"ENIG\")\n"
              << "    )\n"
              << "  )\n"
              << "  (net 0 \"\")\n";

            for (size_t i = 0; i < board.nets.size(); ++i) {
                f << "  (net " << (i + 1) << " \"" << board.nets[i] << "\")\n";
            }

            // Board outline on Edge.Cuts (KiCad Y grows downward, so map y -> board.height_mm - y)
            auto ky = [&](float y) { return board.height_mm - y; };
            uint32_t uid = 1000;
            f << "  (gr_rect (start 0.000 0.000) (end " << board.width_mm << " " << board.height_mm << ")"
              << " (stroke (width 0.15) (type solid)) (layer \"Edge.Cuts\") (uuid \"" << deterministic_uuid(uid++) << "\"))\n";

            // Silkscreen title
            f << "  (gr_text \"ENIGMA-01 REV1.0\\n868MHz 38mm FC\" (at 14.000 " << ky(23.5f) << " 0)"
              << " (layer \"F.SilkS\") (effects (font (size 1.0 1.0) (thickness 0.15)))"
              << " (uuid \"" << deterministic_uuid(uid++) << "\"))\n";

            // Mounting holes (M2.5)
            for (const auto& mh : board.mounting_holes) {
                f << "  (footprint \"MountingHole:MountingHole_2.7mm_M2.5_Pad\" (layer \"F.Cu\")\n"
                  << "    (at " << mh.x_mm << " " << ky(mh.y_mm) << ")\n"
                  << "    (pad \"1\" thru_hole circle (at 0 0) (size " << mh.keepout_diameter_mm << " " << mh.keepout_diameter_mm
                  << ") (drill " << mh.drill_mm << ") (layers \"*.Cu\" \"*.Mask\") (net 1 \"GND\"))\n"
                  << "  )\n";
            }

            // Footprints + exact pads + 1:1 VRML 3D model references
            for (const auto& c : board.components) {
                const char* side_layer = (c.side == Side::Top) ? "F.Cu" : "B.Cu";
                const char* silk_layer = (c.side == Side::Top) ? "F.SilkS" : "B.SilkS";
                const char* mask_layer = (c.side == Side::Top) ? "F.Mask" : "B.Mask";
                const char* paste_layer = (c.side == Side::Top) ? "F.Paste" : "B.Paste";
                f << "  (footprint \"Enigma01:" << c.footprint << "\" (layer \"" << side_layer << "\")\n"
                  << "    (uuid \"" << deterministic_uuid(uid++) << "\")\n"
                  << "    (at " << c.x_mm << " " << ky(c.y_mm) << " " << c.rotation_deg << ")\n"
                  << "    (property \"Reference\" \"" << c.ref << "\" (at 0 " << (-c.body_h_mm * 0.5f - 0.8f)
                  << " 0) (layer \"" << silk_layer << "\") (effects (font (size 0.8 0.8) (thickness 0.12))))\n"
                  << "    (property \"Value\" \"" << c.value << "\" (at 0 " << (c.body_h_mm * 0.5f + 0.8f)
                  << " 0) (layer \"F.Fab\") (effects (font (size 0.8 0.8) (thickness 0.12))))\n";

                // Courtyard rectangle
                float hw = c.body_w_mm * 0.5f;
                float hh = c.body_h_mm * 0.5f;
                f << "    (fp_rect (start " << -hw << " " << -hh << ") (end " << hw << " " << hh << ")"
                  << " (stroke (width 0.12) (type solid)) (layer \"" << silk_layer << "\"))\n";

                // Pads
                for (const auto& p : c.pads) {
                    int nidx = net_index(board, p.net);
                    if (p.drill_mm > 0.0f) {
                        f << "    (pad \"" << p.number << "\" thru_hole circle (at " << p.x_mm << " " << -p.y_mm
                          << ") (size " << p.width_mm << " " << p.height_mm << ") (drill " << p.drill_mm
                          << ") (layers \"*.Cu\" \"*.Mask\")";
                    } else {
                        f << "    (pad \"" << p.number << "\" smd rect (at " << p.x_mm << " " << -p.y_mm
                          << ") (size " << p.width_mm << " " << p.height_mm
                          << ") (layers \"" << side_layer << "\" \"" << paste_layer << "\" \"" << mask_layer << "\")";
                    }
                    if (nidx > 0) {
                        f << " (net " << nidx << " \"" << p.net << "\")";
                    }
                    f << ")\n";
                }

                // Link to generated 1:1 3D VRML model
                f << "    (model \"${KIPRJMOD}/../3d/parts/" << c.ref << ".wrl\"\n"
                  << "      (offset (xyz 0 0 0)) (scale (xyz 1 1 1)) (rotate (xyz 0 0 0))\n"
                  << "    )\n"
                  << "  )\n";
            }

            // Routed copper tracks
            for (const auto& tr : board.tracks) {
                int nidx = net_index(board, tr.net);
                f << "  (segment (start " << tr.x1_mm << " " << ky(tr.y1_mm) << ") (end "
                  << tr.x2_mm << " " << ky(tr.y2_mm) << ") (width " << tr.width_mm
                  << ") (layer \"" << layer_to_kicad(tr.layer) << "\") (net " << nidx
                  << ") (uuid \"" << deterministic_uuid(uid++) << "\"))\n";
            }

            // Stitching & signal vias
            for (const auto& v : board.vias) {
                int nidx = net_index(board, v.net);
                f << "  (via (at " << v.x_mm << " " << ky(v.y_mm) << ") (size " << v.diameter_mm
                  << ") (drill " << v.drill_mm << ") (layers \"F.Cu\" \"B.Cu\") (net " << nidx
                  << ") (uuid \"" << deterministic_uuid(uid++) << "\"))\n";
            }

            // Solid In1.Cu GND copper pour zone
            f << "  (zone (net 1) (net_name \"GND\") (layer \"In1.Cu\") (uuid \"" << deterministic_uuid(uid++) << "\")\n"
              << "    (connect_pads (clearance 0.25))\n"
              << "    (polygon (pts (xy 0.3 0.3) (xy " << (board.width_mm - 0.3f) << " 0.3) (xy "
              << (board.width_mm - 0.3f) << " " << (board.height_mm - 0.3f) << ") (xy 0.3 "
              << (board.height_mm - 0.3f) << ")))\n"
              << "  )\n";

            f << ")\n";
        }

        // 4. JLCPCB BOM CSV
        {
            std::ofstream f(fab_dir / "enigma01_bom.csv");
            if (!f) { err = "Failed to write enigma01_bom.csv"; return false; }
            f << "Designator,Value,MPN,Footprint,Side,Description\n";
            for (const auto& c : board.components) {
                f << c.ref << "," << c.value << "," << c.mpn << "," << c.footprint << ","
                  << (c.side == Side::Top ? "Top" : "Bottom") << ",\"" << c.description << "\"\n";
            }
        }

        // 5. JLCPCB CPL (Pick-and-Place Centroid) CSV
        {
            std::ofstream f(fab_dir / "enigma01_cpl.csv");
            if (!f) { err = "Failed to write enigma01_cpl.csv"; return false; }
            f << std::fixed << std::setprecision(3);
            f << "Designator,Mid X(mm),Mid Y(mm),Layer,Rotation\n";
            for (const auto& c : board.components) {
                f << c.ref << "," << c.x_mm << "," << c.y_mm << ","
                  << (c.side == Side::Top ? "Top" : "Bottom") << "," << c.rotation_deg << "\n";
            }
        }
    } catch (const std::exception& ex) {
        err = ex.what();
        return false;
    }
    return true;
}

} // namespace enigma::hw
