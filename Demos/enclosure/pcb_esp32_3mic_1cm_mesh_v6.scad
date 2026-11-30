// 1.0 cm (10.0 mm) Total Height + 1.0 mm Base Floor Mesh Enclosure (v6)
// Base: 8.5 mm (1.0 mm floor + 7.5 mm walls) + Mesh Lid: 1.5 mm = 10.0 mm (1.0 cm)
// Cutouts in Mesh Lid: 3x INMP441 (13x13 mm) + Central ESP32 DevKit (56x30 mm)
// Units: millimeters (mm)

$fn = 32;

inner_x = 160.0;
inner_y = 100.0;
floor_t = 1.0;     // 1.0 mm base floor
base_z  = 8.5;      // 8.5 mm base height
lid_t   = 1.5;       // 1.5 mm mesh lid -> 10.0 mm (1.0 cm) total height
wall    = 2.4;

outer_x = inner_x + 2 * wall; // 164.8 mm
outer_y = inner_y + 2 * wall; // 104.8 mm

// 1.3 cm x 1.3 cm (13 x 13 mm) Square Cutouts for INMP441 Microphones
mics = [
    [14.15, 92.90],
    [150.65, 92.90],
    [150.65, 11.90]
];
mic_square_size = 13.0;

// Central ESP32 DevKit Cutout (56 x 30 mm)
esp_len_x = 56.0;
esp_wid_y = 30.0;
solid_border = 2.4;

// Ventilation Mesh Parameters
mesh_hole = 2.2;
mesh_rib = 1.4;
mesh_pitch = mesh_hole + mesh_rib;

module base_enclosure() {
    difference() {
        cube([outer_x, outer_y, base_z]);
        translate([wall, wall, floor_t])
            cube([inner_x, inner_y, base_z]);
        // Open-top USB-C U-notch on Mic-1 end wall (-X) down to Z = 5.5 mm
        translate([-1, outer_y/2 - 8.0, 5.5])
            cube([wall + 2, 16.0, base_z]);
    }
    // Mid-edge PCB support ledges (2.0 mm tall -> PCB top at Z = 4.6 mm)
    translate([outer_x/2 - 35, wall, floor_t])
        cube([70, 12.5, 2.0]);
    translate([outer_x/2 - 35, outer_y - wall - 12.5, floor_t])
        cube([70, 12.5, 2.0]);
    // Support pad under empty 4th corner
    translate([outer_x/2 - 75, outer_y/2 - 40, floor_t])
        cube([12, 12, 2.0]);
    // End centering stops (Z = 1.0 to 5.2 mm)
    translate([wall, outer_y/2 - 22, floor_t])
        cube([4.7, 12, 4.2]);
    translate([wall, outer_y/2 + 10, floor_t])
        cube([4.7, 12, 4.2]);
    translate([outer_x - wall - 4.7, outer_y/2 - 15, floor_t])
        cube([4.7, 30, 4.2]);
}

module mesh_top_lid() {
    difference() {
        union() {
            cube([outer_x, outer_y, lid_t]);
            // Press-fit inner alignment lip (1.6 mm tall, notched around mics & USB)
            translate([wall + 0.35, wall + 0.35, lid_t])
                cube([141.5 - (wall + 0.35), 1.5, 1.6]);
            translate([23.5, outer_y - wall - 0.35 - 1.5, lid_t])
                cube([141.5 - 23.5, 1.5, 1.6]);
            translate([wall + 0.35, wall + 0.35 + 1.5, lid_t])
                cube([1.5, (outer_y/2 - 8.5) - (wall + 0.35 + 1.5), 1.6]);
            translate([wall + 0.35, outer_y/2 + 8.5, lid_t])
                cube([1.5, 83.5 - (outer_y/2 + 8.5), 1.6]);
            translate([outer_x - wall - 0.35 - 1.5, 20.5, lid_t])
                cube([1.5, 83.5 - 20.5, 1.6]);
        }

        // 1) Three 1.3 cm x 1.3 cm square cutouts for INMP441 mics
        for (m = mics) {
            translate([m[0] - mic_square_size/2, m[1] - mic_square_size/2, -1])
                cube([mic_square_size, mic_square_size, lid_t + 5]);
        }

        // 2) Central ESP32 DevKit cutout (56 x 30 mm)
        translate([outer_x/2 - esp_len_x/2, outer_y/2 - esp_wid_y/2, -1])
            cube([esp_len_x, esp_wid_y, lid_t + 5]);

        // 3) Ventilated mesh grid across remaining lid area
        difference() {
            for (x = [6.0 : mesh_pitch : outer_x - 8.0]) {
                for (y = [6.0 : mesh_pitch : outer_y - 8.0]) {
                    translate([x, y, -1])
                        cube([mesh_hole, mesh_hole, lid_t + 5]);
                }
            }
            // Solid protective borders around all 3 mic cutouts
            for (m = mics) {
                s = mic_square_size + 2 * solid_border;
                translate([m[0] - s/2, m[1] - s/2, -2])
                    cube([s, s, lid_t + 7]);
            }
            // Solid protective border around central ESP32 cutout
            translate([outer_x/2 - esp_len_x/2 - solid_border, outer_y/2 - esp_wid_y/2 - solid_border, -2])
                cube([esp_len_x + 2*solid_border, esp_wid_y + 2*solid_border, lid_t + 7]);
        }
    }
}

base_enclosure();
translate([0, outer_y + 10, 0]) mesh_top_lid();
