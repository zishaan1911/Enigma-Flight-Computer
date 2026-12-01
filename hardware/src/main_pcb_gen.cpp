#include "enigma/board_spec.hpp"

#include <iostream>
#include <string>

int main(int argc, char** argv) {
    std::string out_dir = (argc > 1) ? argv[1] : "hardware/out";

    auto board = enigma::hw::build_enigma01_board();
    auto drc = enigma::hw::run_board_drc(board);
    if (!drc.passed) {
        std::cerr << "[DRC FAILED] " << drc.errors.size() << " violation(s):\n";
        for (const auto& e : drc.errors) {
            std::cerr << "  - " << e << "\n";
        }
        return 1;
    }

    std::string err;
    if (!enigma::hw::export_kicad_project(board, out_dir, err)) {
        std::cerr << "[KiCad Export Error] " << err << "\n";
        return 2;
    }
    if (!enigma::hw::export_cad_models(board, out_dir, err)) {
        std::cerr << "[3D CAD Export Error] " << err << "\n";
        return 3;
    }

    std::cout << "[Enigma-01 PCB Gen] DRC PASSED (" << board.components.size()
              << " components, " << board.tracks.size() << " tracks, "
              << board.vias.size() << " vias, " << board.width_mm << "x"
              << board.height_mm << "x" << board.thickness_mm << " mm 4-layer)\n"
              << "  -> KiCad 8/9 project: " << out_dir << "/kicad/enigma01.kicad_pcb\n"
              << "  -> 1:1 STEP assembly: " << out_dir << "/3d/enigma01_assembly.step\n"
              << "  -> 1:1 OBJ/VRML:      " << out_dir << "/3d/enigma01_assembly.obj\n"
              << "  -> JLCPCB BOM/CPL:    " << out_dir << "/fab/enigma01_bom.csv\n";
    return 0;
}
