#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace enigma::hw {

enum class Layer : uint8_t {
    F_Cu = 0,
    In1_Cu = 1, // Solid GND plane
    In2_Cu = 2, // 3V3 + VBAT_PYRO power planes
    B_Cu = 3
};

enum class Side : uint8_t {
    Top = 0,
    Bottom = 1
};

enum class PackageStyle : uint8_t {
    LQFP64,
    QFN24,
    QFN16,
    LGA16,
    LGA14,
    LGA8_BaroCap,
    LCC18_GNSS,
    SOIC8,
    SOT23_5,
    SOT23_3,
    MicroSD_Slot,
    USB_C_16P,
    JST_XH_2P,
    ScrewTerminal_4P,
    PinHeader_2x5_127,
    PinHeader_1x2_254,
    UFL_Coax,
    Inductor_Shielded,
    Buzzer_Piezo,
    Crystal_SMD,
    SMD_0402,
    SMD_0603,
    SMD_1206,
    LED_0603
};

struct Vec3 {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
};

struct ColorRGB {
    float r{0.5f};
    float g{0.5f};
    float b{0.5f};
};

struct PadDef {
    std::string number;
    std::string net;
    float x_mm{0.0f};      // Local to component center
    float y_mm{0.0f};
    float width_mm{0.5f};
    float height_mm{0.5f};
    float drill_mm{0.0f};  // 0 for SMD, >0 for THT
};

struct Box3D {
    float cx{0.0f}, cy{0.0f}, cz{0.0f}; // Relative to component origin on board surface
    float sx{1.0f}, sy{1.0f}, sz{1.0f};
    ColorRGB color;
    float metallic{0.0f};
    float roughness{0.5f};
    bool emissive{false};
};

struct Cylinder3D {
    float cx{0.0f}, cy{0.0f};
    float z0{0.0f}, z1{1.0f}; // Relative to board surface (along +Z for Top, -Z for Bottom)
    float radius{0.5f};
    ColorRGB color;
    float metallic{0.0f};
    float roughness{0.4f};
    bool emissive{false};
};

struct SilkLine {
    Side side{Side::Top};
    float x1_mm{0.0f}, y1_mm{0.0f};
    float x2_mm{0.0f}, y2_mm{0.0f};
    float width_mm{0.14f};
};

struct Component {
    std::string ref;
    std::string value;
    std::string mpn;
    std::string footprint;
    std::string description;
    PackageStyle style{PackageStyle::SMD_0402};
    Side side{Side::Top};

    // Board placement (mm, origin = bottom-left corner of 28x85 mm PCB)
    float x_mm{0.0f};
    float y_mm{0.0f};
    float rotation_deg{0.0f};

    // Exact 1:1 physical envelope (mm)
    float body_w_mm{1.0f};
    float body_h_mm{1.0f};
    float height_mm{0.5f};

    std::vector<PadDef> pads;
    std::vector<Box3D> solids;         // 1:1 3D box primitives (body, leads, shields, solder fillets)
    std::vector<Cylinder3D> cylinders; // 1:1 3D cylindrical primitives (coax barrels, screws, ports, pins)
};

struct TrackSegment {
    std::string net;
    Layer layer{Layer::F_Cu};
    float x1_mm{0.0f}, y1_mm{0.0f};
    float x2_mm{0.0f}, y2_mm{0.0f};
    float width_mm{0.2f};
};

struct ViaDef {
    std::string net;
    float x_mm{0.0f}, y_mm{0.0f};
    float diameter_mm{0.6f};
    float drill_mm{0.3f};
};

struct MountingHole {
    float x_mm{0.0f};
    float y_mm{0.0f};
    float drill_mm{2.7f};
    float keepout_diameter_mm{5.0f};
};

struct DrcResult {
    bool passed{true};
    std::vector<std::string> errors;
};

struct BoardSpec {
    std::string name{"Enigma-01"};
    std::string revision{"Rev 1.0"};
    float width_mm{28.0f};
    float height_mm{85.0f};
    float thickness_mm{1.6f};
    float corner_radius_mm{1.5f};
    int layer_count{4};

    std::vector<MountingHole> mounting_holes;
    std::vector<Component> components;
    std::vector<TrackSegment> tracks;
    std::vector<ViaDef> vias;
    std::vector<SilkLine> silkscreen;
    std::vector<std::string> nets;
};

// Build the complete 1:1 Enigma-01 flight computer board model
BoardSpec build_enigma01_board();

// Verify 1:1 keep-in, mounting-hole clearance, and zero component-to-component 3D collisions
DrcResult run_board_drc(const BoardSpec& board);

// Export KiCad 8/9 project (.kicad_pro, .kicad_sch, .kicad_pcb) + JLCPCB BOM & CPL
bool export_kicad_project(const BoardSpec& board, const std::string& out_dir, std::string& err);

// Export 1:1 3D CAD assemblies: ISO 10303-21 STEP, KiCad VRML 2.0 (.wrl), Wavefront OBJ/MTL
bool export_cad_models(const BoardSpec& board, const std::string& out_dir, std::string& err);

} // namespace enigma::hw
