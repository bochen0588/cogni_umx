//--------------------------------
// IMPORTS
//--------------------------------
include <BOSL2/std.scad>

//--------------------------------
// PARAMETERS
//--------------------------------
$fn=16;

part = "assembly";
// wing mold parts: "wing_mold" (exploded view), "wing_mold_top" and
// "wing_mold_bottom" (printable halves), "wing_core" (the molded wing),
// "assembly_wing" (airframe with the wing overlaid); settings under WING MOLD

// wing section for the ribs, the wing mold and the wing core:
// "naca" (NACA 4-digit numbers) or "custom" (a list of vertices); see AIRFOIL SECTION
airfoil_type = "custom";

do_echo = true;

VER_MAJOR = 0;
VER_MINOR = 1;

di_08mm = 1.0;
eps = 0.01; // small number below printing tolerance

fuse_z = 50;  // fuselage height
theta = 6; // dihedral angle, deg (per wing, total is *2)
lambda = 1; // taper ratio
wing_loading = 2.77; // g/dm^2
m = 28.3; // flying mass, g,  with additional mocap payload
AR = 2.5; // aspect ratio, fune tuning to make longest arm be 300 mm
h_joint = 7; // joint length
wall = 0.6; // wall thickness
lg_theta = 45; // landing gear angle
deck_angle = 12; // tail dragger deck angle
lh = 290; // horizontal tail moment arm usually 2-3x cbar; sets the length of the
          // square boom (front joint to the boom socket of joint_gear_elevator, in x)
boom_front_ext = 10; // square boom overhang ahead of the bottom front joint, mm
lv = lh; // vertical tail moment arm (similar to lh)
aoi = 5; // angle of incidence with thrust axis

ARh = 3; // trainer 2-4, sport 3-5
ARv = 1;  // trainer 1-2, sport 1.5-2.5

Vh = 0.3; // horizontal tail volume coeff. (0.4-0.6 trainer), (0.3-0.5 sport)
Vv = 0.05; // vertical tail volume coeff. (0.03 - 0.05 trainer), (0.02-0.035 sport)

max_elev_deflect = 25; // elevator deflection (deg)

// strut and spar angles (down_angle, rear_strut_*, rear_spar_elev) are
// calculated from the wing geometry under CALCULATED VALUES
rudder_ratio = 0.5; // ratio of rudder to vertical tail area, trainer (0.25-0.4), sport (0.3-0.5)
elevator_ratio = 0.49; // ratio of elevator to horizontal tail area, trainer (0.25-0.4), sport (0.3-0.5)

fix = -lh - wall - .83 - di_08mm;

//--------------------------------
// CALCULATED VALUES
//--------------------------------

S = m/(wing_loading/1e4);  // wing area, g/dm^2
b = sqrt(AR*S); // wing span, mm (projected)
bp = b/cos(theta); // actual length of wing

c_root = 2*S/(b*(1 + lambda)); // chord at root, mm
c_tip = lambda*c_root; // chord at tip, mm
cbar = (c_root + c_tip)/2;
title = str("COGNI_UMX v", VER_MAJOR, ".", VER_MINOR);
alpha = atan2(c_root - c_tip, b/2);   // rear spar sweep seen from above (airframe frame)
alpha_w = atan2(c_root - c_tip, bp/2); // rear spar sweep in the plane of the wing (dihedral frame)
c_mid = (c_root + c_tip)/2;  // chord at the mid-span joints (bp/4 from the root)
Sh = Vh * S * cbar / lh; // horizontal tail area
Sv = Vv * S * b / lv;  // vertical tail area

hv = sqrt(ARv * Sv);  // height of vertical tail
bh = sqrt(ARh * Sh);  // span of horizontal tail

Sr = Sv * rudder_ratio; // area of rudder
Se = Sh * elevator_ratio; // area of elevator
ce = Se / bh; // chord of elevator
ch = 2 * Sh * (1 - elevator_ratio) / bh;  // root chord of horizontal tail (triangular)
cr = Sr / hv; // chord of a rectangular rudder of the same area
cv = 2 * Sv * (1 - rudder_ratio)/ hv;  // root chord of vertical tail (triangular)
// The rudder's lower rear corner is cut at max_elev_deflect so it clears the
// raised elevator; the cut needs cr <= hv / (2*tan(max_elev_deflect)).
assert(2*cr*tan(max_elev_deflect) <= hv,
       str("rudder too large for its height: rudder_ratio/ARv must be <= ",
           1/(2*tan(max_elev_deflect)), " (now ", rudder_ratio/ARv, ")"));
//cr_tip = cr; // * hv / (hv - cr_tip*tan(max_elev_deflect)/2); 
// accounting for the triangluar shape at the bottom of the rudder
// Sr = cr_tip*hv - cr_tip^2*tan(max_elev_deflect)/2 and cr_tip is the smaller root
cr_tip = (hv - sqrt(hv^2 - 2*hv*cr*tan(max_elev_deflect))) / tan(max_elev_deflect);

assert(abs(ch*bh/2 + ce*bh - Sh) < 1e-6*Sh, "horizontal tail area wrong");

// square boom: from boom_front_ext ahead of the bottom front joint, along the
// thrust line (tilted aoi), to the bottom of the boom socket at x = -lh
boom_len = boom_front_ext + lh/cos(aoi);

back_top_main_wing = sqrt((bp/2)^2 + (c_root - c_tip)^2);
front_top_main_wing = bp/2;
back_middle_main_wing = fuse_z - c_root*tan(aoi);
front_middle_main_wing = fuse_z;
// Front diagonal struts: from the bottom front joint at [0, 0, -fuse_z] to the
// front mid-span wing joints, which sit at rotate([-+theta, 0, 0]) [0, -+bp/4, 0]
// = [0, -+bp/4*cos(theta), bp/4*sin(theta)].
front_strut_dy = bp/4*cos(theta);           // spanwise run, mm
front_strut_dz = fuse_z + bp/4*sin(theta);  // vertical rise, mm
front_strut_elev = atan2(front_strut_dz, front_strut_dy);  // strut elevation above horizontal, deg
// socket angle in the mid-span joint, measured below the dihedral line
down_angle = front_strut_elev - theta;
front_main_wing_support = norm([front_strut_dy, front_strut_dz]);  // joint centre to joint centre

// Each half-wing lies flat in its own dihedral frame, rotate([-+theta, 0, 0]):
// LE spar along y, rear spar from [-c_root, 0, 0] to [-c_tip, -+bp/2, 0], and
// the mid-span joints at [0, -+bp/4, 0] (front) and [-c_mid, -+bp/4, 0] (rear).

// Rear spars, root rear joint -> tip rear joint (left side, airframe frame)
rear_spar_v = [c_root - c_tip, bp/2*cos(theta), bp/2*sin(theta)];
rear_spar_elev = atan2(rear_spar_v[2], norm([rear_spar_v[0], rear_spar_v[1]]));

// Rear diagonal struts: from the bottom rear joint at
// [-c_root, 0, -fuse_z + c_root*tan(aoi)] to the rear mid-span joints
// (left side, airframe frame)
rear_strut_v = [c_root - c_mid, bp/4*cos(theta), back_middle_main_wing + bp/4*sin(theta)];
rear_strut_azim = atan2(rear_strut_v[1], rear_strut_v[0]);  // = 90 - alpha
rear_strut_elev = atan2(rear_strut_v[2], norm([rear_strut_v[0], rear_strut_v[1]]));
back_main_wing_support = norm(rear_strut_v);  // joint centre to joint centre

// Direction of a strut, seen from the right mid-span joint in its dihedral
// frame, pointing from the joint down to the strut's lower end. v is the left
// strut from its lower end up to the joint, in the airframe frame.
function strut_in_wing_frame(v) =
    [-v[0], v[1]*cos(theta) + v[2]*sin(theta), v[1]*sin(theta) - v[2]*cos(theta)];
rear_strut_w = strut_in_wing_frame(rear_strut_v);
rear_strut_joint_azim = atan2(rear_strut_w[1], rear_strut_w[0]);
rear_strut_joint_elev = atan2(rear_strut_w[2], norm([rear_strut_w[0], rear_strut_w[1]]));

if (do_echo) {
    echo(title);
    echo("wing area", S*1e-4, "dm^2");
    echo("wing span", b, "mm");
    echo("chord root", c_root, "mm");
    echo("chord tip", c_tip, "mm");
    echo("tail arm ratio", lh / cbar);
    echo("horizontal tail area", Sh*1e-4, "dm^2");
    echo("chord h orz tail", ch, "mm");
    echo("check horz tail area", (ch*bh/2 + ce*bh)*1e-4, "dm^2");
    echo("chord vert tail", cv, "mm");
    echo("elevator", bh, "x", ce, "mm, area", ce*bh*1e-4, "dm^2");
    echo("rudder height", hv, "mm, chord", cr_tip, "mm, area",
         (cr_tip*hv - cr_tip^2*tan(max_elev_deflect)/2)*1e-4, "dm^2");
    echo("square boom", boom_len, "mm");
	echo("front top main wing", front_top_main_wing, "mm");
	echo("back top main wing", back_top_main_wing, "mm");
	echo("front middle main wing", front_middle_main_wing, "mm");
	echo("back middle main wing", back_middle_main_wing, "mm");
	echo("front main wing support", front_main_wing_support, "mm");
	echo("back main wing support", back_main_wing_support, "mm");
	echo("front strut elevation", front_strut_elev, "deg, down angle", down_angle, "deg");
	echo("rear strut elevation", rear_strut_elev, "deg, in mid-span joint", rear_strut_joint_elev, "deg");
	echo("rear spar elevation", rear_spar_elev, "deg, mid-span chord", c_mid, "mm");
}

//--------------------------------
// AIRFOIL SECTION
//--------------------------------
// Every module that needs the wing section (airfoil_profile, airfoil_rib and
// the wing mold) reads one list of vertices, airfoil_pts, picked by
// airfoil_type in PARAMETERS:
//   "naca"   - generated from the NACA 4-digit numbers below
//   "custom" - the vertices in airfoil_custom_pts
// An airfoil is one closed outline at unit chord:
//   - [x, y] vertices, chord line on y = 0, LE at x = 0, TE at x = 1
//   - counter-clockwise: start at the trailing edge, run over the upper
//     surface to the leading edge, then back along the lower surface (the
//     order of a Selig-format .dat file)
//   - a blunt (square-cut) edge is two vertices, one on each surface
// A list that repeats its first vertex at the end, or that runs clockwise, is
// put right by airfoil_clean().

// "naca": NACA 4-digit section
naca_m = 0.02;  // max camber / chord             (NACA 2412 -> 2)
naca_p = 0.4;   // position of max camber / chord (NACA 2412 -> 4)
naca_t = 0.12;  // thickness / chord              (NACA 2412 -> 12)

// "custom": any outline in the format above (placeholder, paste your own)
airfoil_custom_pts = [[1.00000,0.00000], [0.97553,0.01153], [0.90451,0.04113], [0.79389,0.07662], [0.65451,0.10452], [0.50000,0.11500], [0.34549,0.10452], [0.20611,0.07662], [0.09549,0.04113], [0.02447,0.01153], [0.00000,0.00000], [0.02447,0.00630], [0.09549,0.02271], [0.20611,0.04279], [0.34549,0.05889], [0.50000,0.06500], [0.65451,0.05889], [0.79389,0.04279], [0.90451,0.02271], [0.97553,0.00630], [1.00000,0.00000]];

// One surface point of the NACA 4-digit section at chordwise station x (0..1).
// s = +1 for the upper surface, -1 for the lower surface.
function naca4_pt(x, s, m = 0.02, p = 0.4, t = 0.12) =
    let (
        yt = 5 * t * (0.2969*sqrt(x) - 0.1260*x - 0.3516*x*x + 0.2843*x*x*x - 0.1015*x*x*x*x),
        yc = (x < p) ? (m/p/p*(2*p*x - x*x)) : (m/(1-p)/(1-p)*((1 - 2*p) + 2*p*x - x*x)),
        dyc_dx = (x < p) ? (2*m/p/p*(p - x)) : (2*m/(1-p)/(1-p)*(p - x)),
        th = atan(dyc_dx)
    )
    [x - s*yt*sin(th), yc + s*yt*cos(th)];

// Closed NACA 4-digit outline at unit chord (the defaults give NACA 2412).
function naca4_pts(m = 0.02, p = 0.4, t = 0.12, n = 50) = [
    for (i = [n:-1:0]) naca4_pt(i/n,  1, m, p, t),
    for (i = [1:n])    naca4_pt(i/n, -1, m, p, t)
];

// Signed area of a closed outline, positive when counter-clockwise.
function airfoil_area(pts) =
    let (
        n = len(pts),
        a = [for (i = [0:n-1]) pts[i][0]*pts[(i+1)%n][1] - pts[(i+1)%n][0]*pts[i][1]]
    )
    a * [for (i = a) 1] / 2;

// Outline ready for use: drops a last vertex that repeats the first one, turns
// a clockwise list counter-clockwise and starts the list at the trailing edge
// (the vertex with the largest x; the upper one when two share it).
function airfoil_clean(pts) =
    assert(is_list(pts) && len(pts) >= 3, "airfoil: need a list of at least 3 [x, y] vertices")
    let (
        n = len(pts),
        ring = norm(pts[n-1] - pts[0]) < 1e-9 ? [for (i = [0:n-2]) pts[i]] : pts,
        k = len(ring),
        area = airfoil_area(ring)
    )
    assert(k >= 3 && abs(area) > 1e-9, "airfoil: the outline encloses no area (a camber line alone is not a section, give it thickness)")
    let (
        ccw = area > 0 ? ring : [for (i = [0:k-1]) ring[(k - i) % k]],
        x1 = max([for (q = ccw) q[0]]),
        te = [for (i = [0:k-1]) if (ccw[i][0] >= x1 - 1e-9 && ccw[(i+1)%k][0] < x1 - 1e-9) i]
    )
    [for (i = [0:k-1]) ccw[(te[0] + i) % k]];

assert(airfoil_type == "naca" || airfoil_type == "custom",
       str("unknown airfoil_type: ", airfoil_type));

// the section every other module uses
airfoil_pts = airfoil_clean(
    airfoil_type == "naca" ? naca4_pts(naca_m, naca_p, naca_t) : airfoil_custom_pts);

if (do_echo) echo("airfoil", airfoil_type, "vertices", len(airfoil_pts),
    "x range", [min([for (q = airfoil_pts) q[0]]), max([for (q = airfoil_pts) q[0]])],
    "y range", [min([for (q = airfoil_pts) q[1]]), max([for (q = airfoil_pts) q[1]])]);

// 2D airfoil outline scaled to chord. pts is any list of vertices in the
// format above; it defaults to the selected section. For a one-off NACA
// section pass naca4_pts(m, p, t).
module airfoil_profile(chord, pts = airfoil_pts) {
    polygon(points = chord * airfoil_clean(pts));
}

// Split of a cleaned outline into its upper run (TE -> LE) and lower run
// (LE -> TE). The runs part at the leading edge (the vertex with the smallest
// x; a square-cut leading edge has two, one on each surface) and both reach
// the trailing edge: a sharp trailing edge is the last vertex of the lower
// run as well as the first of the upper run.
function airfoil_le_indices(pts) =
    let (x0 = min([for (q = pts) q[0]]))
    [for (i = [0:len(pts)-1]) if (pts[i][0] <= x0 + 1e-9) i];
function airfoil_upper(pts = airfoil_pts) = [for (i = [0:min(airfoil_le_indices(pts))]) pts[i]];
function airfoil_lower(pts = airfoil_pts) =
    let (n = len(pts))
    concat([for (i = [max(airfoil_le_indices(pts)):n-1]) pts[i]],
           pts[n-1][0] < pts[0][0] - 1e-9 ? [pts[0]] : []);

//--------------------------------
// AIRFOIL RIB MODULE
//--------------------------------
module airfoil_rib(chord, thickness = wall, pts = airfoil_pts) {
    // Rib with a 2 mm rim that follows the outline (no diamond or lightening
    // holes); where the section is thinner than 4 mm the rib comes out solid
    translate([0,0,-thickness/0.8]) linear_extrude(thickness*2.5)
		difference(){
			airfoil_profile(chord, pts);
			offset(delta = -2)
				airfoil_profile(chord, pts);
		}
}

//--------------------------------
// MODULES
//--------------------------------

function deg2rad(d) = d * PI / 180;

function rotate_z(p, a) = [
    p[0]*cos(a) - p[1]*sin(a),
    p[0]*sin(a) + p[1]*cos(a),
    p[2]
];

function rotate_y(p, a) = [
    p[0]*cos(a) + p[2]*sin(a),
    p[1],
   -p[0]*sin(a) + p[2]*cos(a)
];

function rotate_x(p, a) = [
    p[0],
    p[1]*cos(a) - p[2]*sin(a),
    p[1]*sin(a) + p[2]*cos(a)
];

function rotate_euler_zyx(p, rot) = 
    rotate_z(
        rotate_y(
            rotate_x(p, rot[0]),  // X first
        rot[1]),                 // Y second
    rot[2]);                     // Z last

module multi_joint(h, azim, elev, d, through, wall, rounded, webbing) {
    // Creates a joint to connection multiple carbon fiber rods
    
    // given lists of equal length (h, azim, elev, d, through, wall)
    // h: length of each joint
    // azim: azimuth angles for each joint
    // elev: elevation angles of each joint
    // d: inner diameter for carbon fiber rods, if given list of 2, cuts a square
    // through: (whether or not hole goes all the way through)
    // wall: wall thickness
    // rounded: whether to use round or square joint, square better for printing
    // webbing [ [side1 , side2, x1, x2, len] , [...], ... ]  list of webbing triangles
    //     x1 and x2 define the offset distance from 0
    //     to define the thickness of the web
    difference() {
        multi_joint_solid(h, azim, elev, d, through, wall, rounded, webbing);
        multi_joint_drill_holes(h, azim, elev, d, through, wall, rounded);
    };
}

module multi_joint_solid(h, azim, elev, d, through, wall, rounded, webbing) {
    for (i = [0:len(h)-1]) {
        hi = h[i];
        r = eps;
        azimi = azim[i];
        elevi = elev[i];
        di = is_list(d[i]) ? max(d[i]) : d[i];
        walli = wall[i];
        roundedi = rounded[i];
        ro = walli + di/2;
        difference() {
            minkowski() {
                    rotate([0, 90 - elevi, azimi]) cylinder(h=hi, r=.0001);
                if (roundedi) {
                    sphere(r=ro);
                } else {
                    rotate([0, 90 - elevi, azimi]) cube(size=2*ro, center=true);
                }
            }
            // cut off end
            rotate([0, 90 - elevi, azimi])
            translate([0, 0, hi + ro])
            cube([4*ro, 4*ro, eps+2*ro], center=true);
        }
    }
    for (web = webbing) {
        j0 = web[0];
        j1 = web[1];
        x1 = web[2];
        x2 = web[3];
        h = web[4];

        p0 = rotate_euler_zyx([1.0, 0, 0], [0, -elev[j0], azim[j0]]);
        p1 = rotate_euler_zyx([1.0, 0, 0], [0, -elev[j1], azim[j1]]);
        cvect = cross(p0, p1);
        cuvect = cvect / norm(cvect);
        verts = [ for (j = [j0, j1])
            rotate_euler_zyx([h, 0, 0], [0, -elev[j], azim[j]]) + x1*cuvect
        ];
        verts2 = [ for (j = [j0, j1])
            rotate_euler_zyx([h, 0, 0], [0, -elev[j], azim[j]]) + x2*cuvect
        ];
        points = concat([x1*cuvect], verts, [x2*cuvect], verts2);
        A = 0;  // bottom center
        B = 1;
        C = 2;
        D = 3;  // top center
        E = 4;
        F = 5;
        faces = [
            [A, B, C],  // bottom triangle
            [D, F, E],  // top triangle (reversed winding for outward normal)

            // side faces (quads split into triangles)
            [A, D, E], [A, E, B],  // side 1
            [B, E, F], [B, F, C],  // side 2
            [C, F, D], [C, D, A]   // side 3
        ];
        polyhedron(points=points, faces=faces);
    }
}


module multi_joint_drill_holes(h, azim, elev, d, through, wall, rounded) {
    for (i = [0:len(h)-1]) { // cylinderical hole for each joint
        hi = h[i];
        r = 0.001;
        azimi = azim[i];
        elevi = elev[i];
        di = is_list(d[i]) ? max(d[i]) : d[i];
        walli = wall[i];
        throughi = through[i];
        roundedi = rounded[i];
        ro = walli + di/2;
        rotate([0, 90 - elevi, azimi]) union() {
            if (is_list(d[i])) {
                if (through[i]) {
                    translate([0, 0, 0]) cube([d[i][0],  d[i][1], 10*hi], center=true);
                } else {
                    translate([0, 0, 5*hi]) cube([d[i][0],  d[i][1], 10*hi], center=true);
                }
            } else {
                if (through[i]) {
                    translate([0, 0, -5*hi]) cylinder(h=10*hi, d=di); // cut tube for rod
                } else {
                    cylinder(h=10*hi, d=di); // cut tube for rod
                }
            }
        }
    }
}

module joint_wing_top_front() {
    multi_joint(
        h=[h_joint, h_joint, h_joint, h_joint],
        azim=[90, -90, 0, 0],
        elev=[theta, theta, -90, 0],
        d=[di_08mm, di_08mm, di_08mm, di_08mm],
        through=[false, false, false, false],
        wall=[wall, wall, wall, wall],
        rounded=[true, true, true, true],
        webbing=[
            [0, 2, di_08mm/2, di_08mm/2 + wall, h_joint],
            [0, 3, -wall/2, wall/2, h_joint],
            [3, 1, -wall/2, wall/2, h_joint],
            [3, 2, -wall/2, wall/2, h_joint],
            [2, 1, di_08mm/2, di_08mm/2 + wall, h_joint]
        ]);

	rotate([90,0, 0])
		airfoil_rib(c_root, wall);
}

module joint_wing_top_rear() {      
    multi_joint(
        h=[h_joint, h_joint, h_joint, h_joint],
		azim=[90 - alpha, -90 + alpha, 0, 0],
		elev=[rear_spar_elev, rear_spar_elev, -90, 0],
		d=[di_08mm, di_08mm, di_08mm, di_08mm],
		through=[false, false, false, false],
		wall=[wall, wall, wall*1.2, wall],
		rounded=[true, true, true, true],
		webbing=[
		[0, 2, di_08mm/2, di_08mm/2 + wall, h_joint],
		[0, 3, -wall/2, wall/2, h_joint],
		[3, 1, -wall/2, wall/2, h_joint],
		[3, 2, -wall/2, wall/2, h_joint],
		[2, 1, di_08mm/2, di_08mm/2 + wall, h_joint]
		]);
}

module joint_wing_bottom_front() {
    multi_joint(
        h=[h_joint, h_joint, h_joint, h_joint, h_joint, h_joint],
        azim=[90, -90, 0, 0, 90, -90],
        elev=[front_strut_elev, front_strut_elev, 90, aoi, -lg_theta, -lg_theta],
        d=[di_08mm, di_08mm, di_08mm, [1.5, 1.5], di_08mm, di_08mm],
        through=[false, false, false, true, false, false],
        wall=[wall, wall, wall, wall, wall, wall],
        rounded=[true, true, true, false, true, true],
        webbing = [
            [1, 2, di_08mm/2, 1.5, h_joint],
            [3, 2, -wall/2, wall/2, h_joint],
            [3, 4, -wall/2, wall/2, h_joint],
            [3, 5, -wall/2, wall/2, h_joint],
            [4, 5, di_08mm/2, 1.5, h_joint],
            [5, 1, di_08mm/2, 1.5, h_joint],
            [2, 0, di_08mm/2, 1.5, h_joint],
            [0, 4, di_08mm/2, 1.5, h_joint]
        ]);
}

module joint_wing_bottom_rear() {
    multi_joint(
        h=[h_joint, h_joint, h_joint, h_joint],
        azim=[rear_strut_azim, -rear_strut_azim, 0, 0],
        elev=[rear_strut_elev, rear_strut_elev, 90, -aoi],
        d=[di_08mm, di_08mm, di_08mm, [1.5, 1.5]],
        through=[false, false, false, true],
        wall=[wall, wall, 1.2*wall, wall],
        rounded=[true, true, true, false],
        webbing=[
            [2, 0, di_08mm/2, di_08mm/2 + wall, h_joint],
            [0, 3, -wall/2, wall/2, h_joint],
            [3, 1, -wall/2, wall/2, h_joint],
            [3, 2, -wall/2, wall/2, h_joint],
            [1, 2, di_08mm/2, di_08mm/2 + wall, h_joint],
        ]
    );
}

module joint_wing_top_front_right() {
    multi_joint(
        h=[h_joint, h_joint, h_joint],
        azim=[90, 90, 180],
        elev=[-down_angle, 0, 0],
        d=[di_08mm, di_08mm, di_08mm],
        through=[false, true, false],
        wall=[wall, wall, wall],
        rounded=[true, true, true],
        webbing = [
            [1, 2, di_08mm/2, di_08mm/2 + wall, h_joint],
            [0, 1, di_08mm/2, di_08mm/2 + wall, h_joint],
        ]
    );
	// Add airfoil ribs into this joint
	rotate([-90,180, 0])
		airfoil_rib(cbar, wall);	
}

module joint_wing_top_rear_right() {
	// sockets: 0 = rear strut, 1 = rear spar (passes through), 2 = chord rod forward
	multi_joint(
		h=[h_joint, h_joint, h_joint],
		azim=[rear_strut_joint_azim, 90 + alpha_w, 0],
		elev=[rear_strut_joint_elev, 0, 0],
		d=[di_08mm, di_08mm, di_08mm],
		through=[false, true, false],
		wall=[wall, wall, wall],
		rounded=[true, true, true],
		webbing = [
		[2, 1, di_08mm/2, di_08mm/2 + wall, h_joint],
		[1, 0, di_08mm/2, di_08mm/2 + wall, h_joint],
	]);
}

module joint_wing_top_front_left() {
    mirror([0, 1, 0]) joint_wing_top_front_right();
}

module joint_wing_top_rear_left() {
    mirror([0, 1, 0]) joint_wing_top_rear_right();
}

module joint_wing_top_front_right_tip() {
    multi_joint(
        h=[h_joint, h_joint],
        azim=[90, 180],
        elev=[0, 0],
        d=[di_08mm, di_08mm],
        through=[false, false],
        wall=[wall, wall],
        rounded=[true, true, true],
        webbing = [
            [0, 1, di_08mm/2, di_08mm/2 + wall, h_joint]
        ]);
	// Add airfoil ribs into this joint
	rotate([-90,180, 0])
		airfoil_rib(c_tip, wall);
}

module joint_wing_top_rear_right_tip() {
	multi_joint(
		h=[h_joint, h_joint],
		azim=[0, 90 + alpha_w],
		elev=[0, 0],
		d=[di_08mm, di_08mm],
		through=[false, false],
		wall=[wall, wall],
		rounded=[true, true, true],
		webbing = [
			[0, 1, di_08mm/2, di_08mm/2 + wall, h_joint]
	]);
}

module joint_wing_top_front_left_tip() {
    mirror([0, 1, 0]) joint_wing_top_front_right_tip();
}

module joint_wing_top_rear_left_tip() {
    mirror([0, 1, 0]) joint_wing_top_rear_right_tip();
}

// x positions, measured from the boom socket of joint_gear_elevator, of the
// elevator hinge tube (gear_x2) and the rudder post (gear_x3)
gear_x1 = -wall - 1.5/2;
gear_x2 = gear_x1 - di_08mm/2;
gear_x3 = gear_x2 - 1.5*di_08mm - wall/2;
// In Tail() the rudder post is at x = 0 and joint_gear_elevator sits at
// x = -gear_x3, so its elevator hinge tube is at:
tail_hinge_x = gear_x2 - gear_x3;

module joint_gear_elevator() {
    delta = (1.5 - di_08mm)/2;

    difference() {
        union() {
            translate([1, 0, 0]) cube([h_joint*1.8, 3, 3], true);
            multi_joint_solid(
                h=[h_joint],
                azim=[0],
                elev=[0],
                d=[[1.5, 1.5]],
                through=[false],
                wall=[wall],
                rounded=[false]);
            translate([0, 0.25, 1.5/2 + eps]) rotate([90, 0, 0]) linear_extrude(0.5)
                polygon([[gear_x3 + di_08mm/2 + wall,0],[h_joint,0],[gear_x3 + di_08mm/2,h_joint*0.7]]);

            translate([gear_x2, 0, 0]) multi_joint_solid(
                h=[h_joint/2, h_joint/2],
                azim=[90, -90],
                elev=[0, 0],
                d=[di_08mm, di_08mm],
                through=[true],
                wall=[wall+delta, wall+delta],
                rounded=[true, true]);

            translate([gear_x3, 0, -delta- eps]) multi_joint_solid(
                h=[h_joint],
                azim=[0],
                elev=[90],
                d=[di_08mm],
                through=[true],
                wall=[wall],
                rounded=[true]);
        }
        multi_joint_drill_holes(
            h=[h_joint],
            azim=[0],
            elev=[0],
            d=[[1.5, 1.5]],
            through=[false],
            wall=[wall],
            rounded=[false]);
        translate([gear_x2, 0, 0]) multi_joint_drill_holes(
            h=[h_joint/2, h_joint/2],
            azim=[90, -90],
            elev=[0, 0],
            d=[di_08mm, di_08mm],
            through=[true],
            wall=[wall+delta, wall+delta],
            rounded=[true, true]);
        translate([gear_x3, 0, -delta- eps]) multi_joint_drill_holes(
            h=[h_joint],
            azim=[0],
            elev=[90],
            d=[di_08mm],
            through=[true],
            wall=[wall],
            rounded=[true]);
    }
}


module cf_rod(rod) {
    rotate([0, 90, 0]) color("black") cylinder(h=rod[0], d=rod[1]);
}

module cf_square_rod(rod) {
    translate([-rod[0]/2, 0, 0]) rotate([0, 90, 0]) color("black")
    cube([rod[1][0], rod[1][1], rod[0]], center=true);
}

module steel_rod(rod) {
    rotate([0, 90, 0]) color("grey") cylinder(h=rod[0], d=rod[1]);
}

module wheel(d, spokes=8, thick=1, d_axle_cut=di_08mm) {
    rotate([90, 0, 0]) union() {
        rotate_extrude(convexity = 20, $fn=100)
            translate([d/2, 0, 0])
                square(size = thick, center=true);
        rotate([0, -90, 0]) translate([wall, 0, 0]) multi_joint(
            h=[h_joint],
            azim=[0],
            elev=[0],
            d=[d_axle_cut],
            through = [true],
            wall=[wall],
            rounded = [true]);
        difference() {
            for (i = [0:spokes-1]) {
                rotate([360*i/spokes, 90, 0]) translate([0, 0, d/4]) cube([thick, thick, d/2], center=true);
            }
            cylinder(h=h_joint, d=d_axle_cut, center=true);
        }
    }
}



module joint_right_ang() {
    multi_joint(
        h=[h_joint, h_joint],
        azim=[90, 180],
        elev=[0, 0],
        d=[di_08mm, di_08mm],
        through=[false, false],
        wall=[wall, wall],
        rounded=[true, true, true],
        webbing = [
            [1, 0, di_08mm/2, di_08mm/2 + wall, h_joint]
        ]);
}

module joint_front_rudder() {
    multi_joint(
        h=[h_joint, h_joint, h_joint],
        azim=[90, 180-max_elev_deflect, 270],
        elev=[0, 0, 0],
        d=[di_08mm, di_08mm, di_08mm],
        through=[false, false, true],
        wall=[wall, wall, wall],
        rounded=[true, true, true],
        webbing = [
            [2, 1, di_08mm/2, di_08mm/2 + wall, h_joint],
            [1, 0, di_08mm/2, di_08mm/2 + wall, h_joint],
        ]);
}

module joint_back_rudder() {
    multi_joint(
        h=[h_joint, h_joint],
        azim=[90, 180+max_elev_deflect],
        elev=[0, 0],
        d=[di_08mm, di_08mm],
        through=[false, false],
        wall=[wall, wall],
        rounded=[true, true],
        webbing = [
            [1, 0, di_08mm/2, di_08mm/2 + wall, h_joint],
        ]);
}

module joint_T() {
    multi_joint(
    h = [h_joint, h_joint, h_joint],
    azim = [0, 90, 180],
    elev = [0, 0, 0],
    d = [di_08mm, di_08mm, di_08mm],
    through = [true, false, false],
    wall = [wall, wall, wall],
    rounded = [true, true, true],
    webbing = [
            [1, 0, di_08mm/2, di_08mm/2 + wall, h_joint],
            [2, 1, di_08mm/2, di_08mm/2 + wall, h_joint]
    ]);
}

// Circle that closes the tip of the tapered servo arm: it passes through the
// two top corners (+-Wt/2 at height h) and is tangent to both flanks.
// Returns [centre, radius].
function servo_arm_tip_circle(Wb, Wt, h) =
    let(
        dx = abs(Wb-Wt)/2,
        t  = [dx,h]/norm([dx,h]),               // unit tangent
        n  = [ t[1], -t[0] ],                   // outward normal
        P1 = [-Wt/2, h],
        P2 = [ Wt/2, h],
        b  = [P2[0]-P1[0], P2[1]-P1[1]],
        n2 = [-n[0], n[1]],
        det = n[0]*(-n2[1]) - (-n2[0])*n[1],
        s   = det==0 ? 0 :
              ( b[0]*(-n2[1]) - b[1]*(-n2[0]) )/det,
        C   = [P1[0] + s*n[0], P1[1] + s*n[1]]    // center
    ) [C, norm([C[0]-P1[0], C[1]-P1[1]])];

module servo_arm(  
    Wb = di_08mm + 2*wall,
    Wt = 4,
    L = 20,
    thickness = 2,
    segments = 10,
    hole_count = 3,
    hole_diameter = 1,
    hole_spacing = 3,
    hole_base_offset = 12,
    base_cyl_diameter = di_08mm + 2*wall,
    base_cyl_length = h_joint,
    base_cyl_hole_diameter = di_08mm)
{
    // find height where arc begins by sampling
    steps = 200;
    candidates = [for(i=[0:steps]) i*L/steps];
    errors = [
        for(h=candidates)
            let(c = servo_arm_tip_circle(Wb, Wt, h)) abs(c[0][1] + c[1] - L)   // arc apex y vs L
    ];
    H = candidates[search(min(errors), errors)[0]];

    // circle data for the chosen H
    tip = servo_arm_tip_circle(Wb, Wt, H);
    C   = tip[0];
    R   = tip[1];
    P1 = [-Wt/2, H];
    P2 = [ Wt/2, H];

    // arc point list
    theta1 = atan2(P1[1]-C[1], P1[0]-C[0]);
    theta2 = atan2(P2[1]-C[1], P2[0]-C[0]);
    angles = [for(i=[0:segments]) theta1 + (theta2-theta1)*i/segments];
    arcpts = [for(a=angles) [C[0]+R*cos(a), C[1]+R*sin(a)]];

    // outline polygon
    shape = concat([[-Wb/2,0],[Wb/2,0],P2], arcpts, [P1]);

    // vertical‑hole coordinates
    vholes = [for(i=[0:hole_count-1]) [0, hole_base_offset + i*hole_spacing]];

    // 3‑D construction
    difference() {
        union() {
            // body 
            linear_extrude(height=thickness)
                polygon(points=shape);

            // optional base cylinder 
            if(base_cyl_diameter>0)
                translate([0,0,base_cyl_length/2 + thickness/2])
                    rotate([0,0,90])
                        cylinder(h=abs(base_cyl_length) + thickness,d=       base_cyl_diameter,center=true,$fn=60);
            // webbing
            translate([-0.25, 0, thickness]) rotate([90, 0, 90]) linear_extrude(0.5)
                polygon([[0,0],[h_joint,0],[1,0.85*h_joint]]);
        }

        // vertical holes 
        for(p=vholes)
            translate([p[0],p[1],-1])
                cylinder(h=thickness+2,d=hole_diameter,$fn=30);

        // coaxial hole through connecting cylinder and base 
        if(base_cyl_diameter>0 && base_cyl_hole_diameter>0)
            translate([0,0,base_cyl_length/2 + thickness/2])
                rotate([0,0,90])
                    cylinder(h=abs(base_cyl_length)+thickness+10,
                             d=base_cyl_hole_diameter,
                             center=true,$fn=30);
    }
}


//--------------------------------
// TAIL
//--------------------------------
module Tail() {
    // rudder
    translate([-gear_x3, 0, 0]) joint_gear_elevator();
    translate([0, 0, 2*h_joint]) rotate([90, 0, 0]) joint_front_rudder();
    translate([0, 0, hv+2*h_joint]) rotate([-90, 0, 0]) joint_right_ang();
    translate([-cr_tip, 0, hv+2*h_joint]) rotate([-90, 0, 180]) joint_right_ang();
    translate([-cr_tip, 0, 2*h_joint + cr_tip*tan(max_elev_deflect)]) rotate([90, 0, 180]) joint_back_rudder();
    translate([0, 0, -1.3*h_joint]) rotate([90, 0, 90]) joint_T();

    translate([0,0,hv + 2*h_joint]) rotate([0,90,0]) cf_rod(cf_rods[13]);
    translate([-cr_tip,0,hv + 2*h_joint]) rotate([0,90,0]) cf_rod(cf_rods[14]);
    translate([-cr_tip,0,hv + 2*h_joint]) cf_rod(cf_rods[15]);
    translate([-cr_tip,0,2*h_joint + cr_tip*tan(max_elev_deflect)]) rotate([180,max_elev_deflect,0]) cf_rod(cf_rods[16]);

    translate([0,0,3*h_joint]) rotate([180,180,0]) servo_arm();


    // elevator
    // elevator: rectangular frame, span bh and chord ce, hinged on the
    // hinge tube of joint_gear_elevator (x = tail_hinge_x)
    translate([tail_hinge_x, bh / 2, 0]) rotate([180, 0, 0]) joint_right_ang();
    translate([tail_hinge_x, -bh / 2, 0]) joint_right_ang();
    translate([tail_hinge_x - ce, bh / 2, 0]) rotate([180, 180, 0]) joint_right_ang();
    translate([tail_hinge_x - ce, -bh / 2, 0]) rotate([0, 0, 270]) joint_right_ang();

    translate([tail_hinge_x,-bh / 2,0]) rotate([0,0,90]) cf_rod(cf_rods[17]);
    translate([tail_hinge_x - ce,-bh / 2,0]) rotate([0,0,90]) cf_rod(cf_rods[18]);
    translate([tail_hinge_x - ce,-bh / 2,0]) cf_rod(cf_rods[19]);
    translate([tail_hinge_x - ce, bh / 2,0]) cf_rod(cf_rods[20]);

    translate([tail_hinge_x, 4, 0]) rotate([270,180,0]) servo_arm();
}


//--------------------------------
// RODS
//--------------------------------
cf_rods = [
    // length, diameter (mm)
    [c_root, 0.8], // 0
    [back_top_main_wing, 0.8], // 1
    [back_top_main_wing, 0.8], // 2
    [front_top_main_wing, 0.8], // 3
    [front_top_main_wing, 0.8], // 4
    [back_middle_main_wing, 0.8], // 5
    [front_middle_main_wing, 0.8], // 6
    [front_main_wing_support, 0.8], // 7
    [front_main_wing_support, 0.8], // 8
    [c_mid, 0.8], //9
    [c_mid, 0.8], //10
    [c_tip, 0.8], //11
    [c_tip, 0.8], //12

    // Tail
    [hv + 3.3*h_joint, 0.8], // 13
    [hv - cr_tip*tan(max_elev_deflect), 0.8], // 14
    [cr_tip, 0.8], //15
    [cr_tip / cos(max_elev_deflect) , 0.8], //16
    [bh, 0.8], //17
    [bh, 0.8], //18
    [ce, 0.8], //19  elevator chord
    [ce, 0.8], //20

    // rear wing support struts
    [back_main_wing_support, 0.8], //21
    [back_main_wing_support, 0.8], //22
];


steel_rods = [
    // length, diameter (mm)
    [70, 1],
    [70, 1],
];

cf_square_rods = [
    // length, [width, height]
    [boom_len, [1.5, 1.5]],  // main boom, follows lh
];


module rods() {
    translate([-c_root, 0, 0]) rotate([0, -rear_spar_elev, 90-alpha]) cf_rod(cf_rods[1]);//Left back wing
    translate([-c_root, 0, 0]) rotate([0, -rear_spar_elev, -90+alpha]) cf_rod(cf_rods[2]);//Right back wing
    translate([0, 0, 0]) rotate([0, -theta, 90]) cf_rod(cf_rods[3]);//Left Front wing
    translate([0, 0, 0]) rotate([0, -theta, -90]) cf_rod(cf_rods[4]);//Right front wing
    translate([-c_root, 0, -fuse_z + c_root*tan(aoi)]) rotate([0, -90, 0]) cf_rod(cf_rods[5]);//Back middle wing
    translate([0, 0, -fuse_z]) rotate([0, -90, 0]) cf_rod(cf_rods[6]);//Front middle Wing

    translate([0,  0, -fuse_z]) rotate([0, lg_theta, 90])  steel_rod(steel_rods[0]);
    translate([0,  0, -fuse_z]) rotate([0, lg_theta, -90])  steel_rod(steel_rods[1]);

    // main boom: through the bottom front joint at [0, 0, -fuse_z], tilted aoi,
    // ending at the bottom of the boom socket of joint_gear_elevator
    translate([0, 0, -fuse_z]) rotate([0, aoi, 0]) translate([boom_front_ext, 0, 0])
        cf_square_rod(cf_square_rods[0]);

    translate([0, 50, -fuse_z-50]) rotate([0, 0, 180]) wheel(d=40);
    translate([0, -50, -fuse_z-50]) wheel(d=40);
  
    translate([-lh, 0, -fuse_z]) wheel(d=30);

    // front struts: bottom front joint -> front mid-span wing joints
    translate([0, 0, -fuse_z]) rotate([0, -front_strut_elev, 90]) cf_rod(cf_rods[7]);//Left Front Support Wing
    translate([0, 0, -fuse_z]) rotate([0, -front_strut_elev, -90]) cf_rod(cf_rods[8]);//Right Front Support Wing

    // rear struts: bottom rear joint -> rear mid-span wing joints
    translate([-c_root, 0, -fuse_z + c_root*tan(aoi)]) rotate([0, -rear_strut_elev, rear_strut_azim]) cf_rod(cf_rods[21]);//Left Back Support Wing
    translate([-c_root, 0, -fuse_z + c_root*tan(aoi)]) rotate([0, -rear_strut_elev, -rear_strut_azim]) cf_rod(cf_rods[22]);//Right Back Support Wing
 
    rotate([theta, 0, 180]) translate([0, bp/4, 0]) cf_rod(cf_rods[9]);
    rotate([-theta, 0, 180]) translate([0, -bp/4, 0]) cf_rod(cf_rods[10]);
    
    rotate([theta, 0, 180]) translate([0, bp/2, 0]) cf_rod(cf_rods[11]);
    rotate([-theta, 0, 180]) translate([0, -bp/2, 0]) cf_rod(cf_rods[12]);
}

module joints() {
    translate([0, 0, 0]) rotate([0, 0, 180]) joint_wing_top_front();
    translate([-c_root, 0, 0]) joint_wing_top_rear();
    
    rotate([0, 0, 180]) translate([0, 0, -fuse_z]) joint_wing_bottom_front();
    translate([-c_root, 0, -fuse_z + c_root*tan(aoi)]) joint_wing_bottom_rear();
    
    rotate([-theta, 0, 0]) translate([0, -bp/4, 0]) joint_wing_top_front_right();
    rotate([-theta, 0, 0]) translate([-c_mid, -bp/4, 0]) joint_wing_top_rear_right();

    rotate([theta, 0, 0]) translate([0, bp/4, 0]) joint_wing_top_front_left();
    rotate([theta, 0, 0]) translate([-c_mid, bp/4, 0]) joint_wing_top_rear_left();

    rotate([-theta, 0, 0]) translate([0, -bp/2, 0]) joint_wing_top_front_right_tip();
    rotate([-theta, 0, 0]) translate([-c_tip, -bp/2, 0]) joint_wing_top_rear_right_tip();

    rotate([theta, 0, 0]) translate([0, bp/2, 0]) joint_wing_top_front_left_tip();
    rotate([theta, 0, 0]) translate([-c_tip, bp/2, 0]) joint_wing_top_rear_left_tip();
 
    translate([-c_root, 0, -fuse_z + 2*c_root*tan(aoi)]) rotate([0, 0, 0]) eyelet();
    
    // tail: boom socket of joint_gear_elevator on the boom line at x = -lh
    translate([-lh, 0, -fuse_z + lh*tan(aoi)]) rotate([0, aoi, 0]) translate([gear_x3, 0, 0]) Tail();
}

module connector() {
	difference() {
        union() {
            translate([1, 0, 0]) cube([h_joint*2.5, 3, 3], true);
            multi_joint_solid(
                h=[h_joint],
                azim=[0],
                elev=[0],
                d=[[1.6, 1.6]],
                through=[true],
                wall=[wall],
                rounded=[false]);
        }
        multi_joint_drill_holes(
            h=[h_joint],
            azim=[0],
            elev=[0],
            d=[[1.5, 1.5]],
            through=[true],
            wall=[wall],
            rounded=[false]);
        
        
    }
}
module eyelet(
    wall = wall,
    di = di_08mm +.2,
    rod_clearance = 0.25,      // friction-fit tolerance
    h = h_joint,               // height matches other joints
    offset_extra = 1.0         // additional distance prevents intrusion of horizontal rod holes into vertical hole
) {

    // Vertical rod hole is same diameter as di_08mm
    rod_d = di;

    // Cylinder sizes
    vertical_outer = rod_d + 2*wall;
    side_outer = rod_d + 2*wall;

    // Compute offset needed to avoid intrusion
    // Ensures horizontal cylinders do not cut into vertical hole.
    offset = (vertical_outer/6) + (side_outer/6) + offset_extra;

    difference() {
        union() {

            // -------------------------------
            // Main vertical friction-fit tube
            // -------------------------------
            cylinder(h = h, d = vertical_outer, center = true);

            // -------------------------------
            // FRONT horizontal cylinder
            // -------------------------------
            translate([0, offset, 0])
                rotate([0,90,0])    // horizontal (X-axis)
                    cylinder(h = side_outer*1.2, d = side_outer, center = true);

            // -------------------------------
            // BACK horizontal cylinder
            // -------------------------------
            translate([0, -offset, 0])
                rotate([0,90,0])    // horizontal (X-axis)
                    cylinder(h = side_outer*1.2, d = side_outer, center = true);
        }

        // -------------------------------
        // Drill vertical rod hole
        // -------------------------------
        cylinder(h = h+1, d = di, center = true);

        // -------------------------------
        // Drill horizontal holes (same diameter!)
        // -------------------------------
        translate([0, offset, 0])
            rotate([0,90,0])
                cylinder(h = side_outer*1.4, d = di, center = true);

        translate([0, -offset, 0])
            rotate([0,90,0])
                cylinder(h = side_outer*1.4, d = di, center = true);
    }
}



module assembly() {
    rods();
    joints();
}


// Rods sorted by length, shortest first (stable quicksort on r[0]).
function rods_by_length(v) =
    len(v) <= 1 ? v :
    let (p = v[floor(len(v)/2)][0])
    concat(rods_by_length([for (r = v) if (r[0] < p) r]),
           [for (r = v) if (r[0] == p) r],
           rods_by_length([for (r = v) if (r[0] > p) r]));

module rod_template() {
    // This module creates a printable rod template and also echos rod lengths.
    // Each rod gets a slot of its own length that ends against the plate (the
    // stop to measure from) and a label; rows run shortest to longest, and each
    // row of the plate is only as long as its rod (or its label), so the plate
    // steps out to the longest rod, whatever the sizes.
    thick = 3;
    space = 10;
    stop = 5;  // plate material past the end of each slot

    // [length, slot width, slot depth, label]
    all_rods = concat(
        [for (i = [0:len(steel_rods)-1]) let (r = steel_rods[i])
            [r[0], r[1], r[1], str("steel", i, " l:", round(r[0]), " r:", r[1])]],
        [for (j = [0:len(cf_rods)-1]) let (r = cf_rods[j])
            [r[0], r[1], r[1], str("cf", j, " l:", round(r[0]), " r:", r[1])]],
        [for (i = [0:len(cf_square_rods)-1]) let (r = cf_square_rods[i])
            [r[0], r[1][0], r[1][1], str("cf_sq", i, " l:", round(r[0]), " d:", r[1])]]);
    rows = rods_by_length(all_rods);
    n = len(rows);
    row_w = [for (r = rows) max(r[0] + stop, 10 + 3.6*len(r[3]))];
    if (do_echo) echo("rod template", max(row_w) + 20, "x", (n+1)*space, "mm");

    difference() {
        union() {
            // row i carries its label (band i) and its slot (bottom of band i+1)
            for (i = [0:n-1]) translate([0, space*i, 0])
                linear_extrude(thick) square([row_w[i], 2*space]);
            translate([-20, 0, 0]) linear_extrude(thick - 1) square([20, (n+1)*space]); //lip for sawing
        }
        translate([5, n*space + 3, thick + eps - 1])
                linear_extrude(1) text(title, size=5);
        for (i = [0:n-1]) {
            rod = rows[i];
            translate([-eps, space*i + 10, thick + eps - rod[2]])
                linear_extrude(rod[2]) square([rod[0], rod[1]]);
            echo(rod[3]);
            translate([5, space*i + 3, thick + eps - 1])
                linear_extrude(1) text(rod[3], size=5);
        }
    }
}

//--------------------------------
// WING MOLD
//--------------------------------
// Two-part clamshell mold for the main wing: the section selected by
// airfoil_type (airfoil_pts), straight leading edge, linear taper
// c_root -> c_tip over the semi-span bp/2, and dihedral theta per side -- the
// same geometry the rods, joints and ribs above use.
//
// Each half-wing is built in a local frame:
//   x = chordwise (LE at 0, TE at +chord)
//   y = along the semi-span, following the dihedral (root 0 -> tip bp/2)
//   z = normal to the chord plane
// Outside the planform the two halves meet on the chord plane. Inside it the
// top half ends at the upper surface and the bottom half at the lower surface.
// For a section that straddles the chord line (NACA 2412) that is a plain
// flat split. For a cambered section whose underside sits above the chord
// line (a circular-arc plate, however deep the camber) the bottom half
// carries a raised plug that fills the hollow under the wing and forms the
// underside. Either way both halves keep a flat back and pull straight apart
// along z. The root face is cut on the aircraft symmetry plane (tilted
// by theta in this frame), so a right mold and a left (mirrored) mold dowel
// together into one cavity with the full dihedral.
// Each side is split spanwise into segments that fit on the print bed.

mold_side         = "both";  // "right", "left" or "both"
mold_seg          = -1;      // segment to output for printing, -1 = all (0 = root)
mold_max_seg      = 200;     // max spanwise length of one printed segment, mm
mold_margin       = 12;      // flange around the planform (LE, TE and tip), mm
mold_back         = 6;       // material behind the deepest point of the cavity, mm
mold_tip_ext      = 1;       // cavity clearance past the tip for the tip rib/joint, mm
mold_n_span       = 24;      // spanwise sections in the lofted cavity
mold_rod_channels = true;    // grooves to co-mold the LE and TE carbon rods
mold_bolt_d       = 3.4;     // clamp bolt clearance (M3)
mold_bolt_pitch   = 40;      // max spacing between clamp bolts, mm
mold_key_d        = 5;       // registration cone base diameter
mold_key_h        = 2.5;     // registration cone height
mold_key_clear    = 0.2;     // socket clearance for the cones
mold_dowel_d      = 3.2;     // segment-joining dowel hole (3 mm pins)
mold_dowel_depth  = 8;       // dowel hole depth into each face
mold_explode      = 25;      // gap between halves in the "wing_mold" view
mold_explode_seg  = 6;       // gap between segments in the "wing_mold" view

// derived
mold_L        = bp/2;  // semi-span along the dihedral line
mold_up       = c_root * max(0, max([for (q = airfoil_pts) q[1]]));   // wing height above the chord plane (root)
mold_dn       = c_root * max(0, -min([for (q = airfoil_pts) q[1]]));  // wing depth below the chord plane (root)
mold_zt       = mold_up + mold_back;  // top half thickness
mold_zb       = mold_dn + mold_back;  // bottom half thickness
mold_root_ext = max(mold_zt, mold_zb) * tan(theta) + 1;  // overshoot past the slanted root cut
mold_y_end    = mold_L + mold_tip_ext + mold_margin;      // outer end of the block at the tip
mold_nseg     = ceil(mold_y_end / mold_max_seg);
mold_edge_keep = mold_dowel_depth + mold_bolt_d;  // keep bolts/keys clear of segment faces
mold_B        = 4 * (mold_y_end + c_root + 50);  // "big" size for half-space cutters

// Parting runs of the section at unit chord (see mold_half). Both runs span
// the whole chord and between them they carry every edge of the outline. The
// top half is cut away at and below the upper run, the bottom half at and
// above the lower run, each by a cutter that runs from one end of the chord to
// the other; what is left between the two halves is exactly the wing.
mold_upper = airfoil_upper();                    // upper surface, TE -> LE
mold_lower = airfoil_lower();                    // lower surface, LE -> TE
mold_x0    = min([for (q = airfoil_pts) q[0]]);  // chordwise ends of the section (unit chord)
mold_x1    = max([for (q = airfoil_pts) q[0]]);
mold_cut   = mold_zt + mold_zb + 2;              // reach of the cutters past the chord plane, mm
mold_top_tail = [[mold_x0, -mold_cut], [mold_x1, -mold_cut]];
mold_bot_tail = [[mold_x1,  mold_cut], [mold_x0,  mold_cut]];

// Where the lower run rises above the chord plane (a cambered plate, an
// undercambered section) the bottom half needs a plug that fills the hollow
// under the wing; where the upper run dips below the chord plane the top half
// needs one the other way up. A plug starts as a strip under the whole chord,
// rooted in its own block and taller than the wing, and the cutter of its half
// then carves it to the wing surface, so the two halves can neither collide
// nor leave a gap, however deep the camber.
// mold_run_over() is the chordwise length (mm at the root) over which a run
// lies on the far side of the chord plane (s = +1: above it, s = -1: below
// it), so that a trailing-edge face leaning by a few hundredths of a mm does
// not raise a sliver of a plug.
mold_plug_min = 0.1;  // shortest stretch worth a plug, mm
function mold_run_over(run, s) =
    let (
        h = 0.01 / c_root,
        w = [for (i = [1:len(run)-1])
            let (a = s*run[i-1][1] - h, b = s*run[i][1] - h, dx = abs(run[i][0] - run[i-1][0]))
            max(a, b) <= 0 ? 0 : min(a, b) >= 0 ? dx : dx * max(a, b) / (max(a, b) - min(a, b))]
    )
    c_root * (w * [for (i = w) 1]);
mold_has_plug     = mold_run_over(mold_lower,  1) > mold_plug_min;  // plug on the bottom half
mold_has_top_plug = mold_run_over(mold_upper, -1) > mold_plug_min;  // plug on the top half
mold_plug_ring     = [[mold_x0, -mold_dn - mold_back/2], [mold_x1, -mold_dn - mold_back/2],
                      [mold_x1, mold_up + 1],            [mold_x0, mold_up + 1]];
mold_top_plug_ring = [[mold_x0, -mold_dn - 1],           [mold_x1, -mold_dn - 1],
                      [mold_x1, mold_up + mold_back/2],  [mold_x0, mold_up + mold_back/2]];

// span stations of the lofted cavity, root overshoot to tip clearance
mold_ys = concat([-mold_root_ext], [for (i = [0:mold_n_span]) mold_L * i / mold_n_span], [mold_L + mold_tip_ext]);

// A section can be molded with a straight pull when neither surface doubles
// back in x (no undercut).
function mold_run_ok(run, dir) =
    len(run) < 2 ? true :
    min([for (i = [1:len(run)-1]) dir * (run[i][0] - run[i-1][0])]) >= -1e-9;
mold_parting_ok = mold_run_ok(mold_upper, -1) && mold_run_ok(mold_lower, 1);

if (do_echo) {
    echo("wing mold: semi-span", mold_L, "mm, segments per side", mold_nseg);
    echo("wing mold: segment length", mold_y_end / mold_nseg, "mm, root width", c_root + 2*mold_margin, "mm");
    echo("wing mold: top half thickness", mold_zt, "mm, bottom half thickness", mold_zb, "mm");
}

// chord at local span position y (LE straight, linear taper)
function mold_chord(y) =
    y <= 0 ? c_root :
    y >= mold_L ? c_tip :
    c_root - (c_root - c_tip) * y / mold_L;

// spanwise segment boundaries; segment k spans [mold_seg_y(k), mold_seg_y(k+1)]
function mold_seg_y(k) =
    k <= 0 ? -mold_root_ext - 1 :
    k >= mold_nseg ? mold_y_end :
    mold_y_end * k / mold_nseg;

// bolt (mid = false) or registration key (mid = true) stations in segment k
function mold_row_ys(k, mid = false) =
    let (
        a = (k == 0 ? mold_root_ext : mold_seg_y(k)) + mold_edge_keep,
        b = mold_seg_y(k + 1) - mold_edge_keep,
        n = max(1, ceil((b - a) / mold_bolt_pitch))
    )
    mid ? [for (i = [0:n-1]) a + (b - a) * (i + 0.5) / n]
        : [for (i = [0:n])   a + (b - a) * i / n];

function mold_x_le() = -mold_margin / 2;
function mold_x_te(y) = mold_chord(y) + mold_margin / 2;

// Lofted solid through the span stations ys (local frame). The ring at each
// station is the unit-chord outline sec scaled by the local chord, followed by
// the vertices in tail, whose x scales with the chord and whose z is an
// absolute height in mm (the parting cutters use tail to close their ring far
// above or below the wing). Rings must be counter-clockwise in (x, z).
module wing_loft(ys, sec = airfoil_pts, tail = []) {
    np = len(sec) + len(tail);
    ns = len(ys) - 1;
    pts = [for (y = ys) let (c = mold_chord(y)) each concat(
        [for (q = sec)  [c * q[0], y, c * q[1]]],
        [for (q = tail) [c * q[0], y, q[1]]])];
    faces = concat(
        [[for (j = [np-1:-1:0]) j]],          // root cap
        [[for (j = [0:np-1]) ns*np + j]],     // tip cap
        [for (i = [0:ns-1]) for (j = [0:np-1])
            let (a = i*np + j, b = i*np + (j+1)%np, c = (i+1)*np + (j+1)%np, d = (i+1)*np + j)
            each [[a, b, c], [a, c, d]]]
    );
    polyhedron(points = pts, faces = faces, convexity = 4);
}

// wing side of the aircraft symmetry plane, in the local frame: y >= z*tan(theta)
module mold_root_keep() {
    rotate([-theta, 0, 0]) translate([-mold_B/2, 0, -mold_B/2]) cube(mold_B);
}

// one finished half-wing (local frame), trimmed at the symmetry plane
module wing_half_core() {
    intersection() {
        wing_loft(concat([-mold_root_ext], [for (i = [0:mold_n_span]) mold_L * i / mold_n_span]));
        mold_root_keep();
    }
}

// LE and TE rod grooves (rods at the LE point and along the TE, in the chord plane)
module mold_rod_grooves() {
    d = di_08mm;
    y0 = -mold_root_ext;
    y1 = mold_L + mold_tip_ext;
    translate([0, y0, 0]) rotate([-90, 0, 0]) cylinder(d = d, h = y1 - y0, $fn = 12);
    hull() { translate([c_root, y0, 0]) sphere(d = d, $fn = 12); translate([c_root, 0, 0]) sphere(d = d, $fn = 12); }
    hull() { translate([c_root, 0, 0]) sphere(d = d, $fn = 12); translate([c_tip, mold_L, 0]) sphere(d = d, $fn = 12); }
    hull() { translate([c_tip, mold_L, 0]) sphere(d = d, $fn = 12); translate([c_tip, y1, 0]) sphere(d = d, $fn = 12); }
}

// Solid body of a mold half before any cutting: the flange block on its side
// of the chord plane and, where the section crosses to this half's side of
// the chord plane, the uncut plug strip (see mold_has_plug).
module mold_body(top) {
    B = mold_B;
    intersection() {
        mold_block_half();
        if (top) translate([-B/2, -B/2, 0]) cube(B);
        else     translate([-B/2, -B/2, -B]) cube(B);
    }
    if (top && mold_has_top_plug) wing_loft(mold_ys, [], mold_top_plug_ring);
    if (!top && mold_has_plug)    wing_loft(mold_ys, [], mold_plug_ring);
}

// Everything on the far side of the wing surface from a mold half: at and
// below the upper surface for the top half, at and above the lower surface for
// the bottom half. What is left between the two halves is the wing.
module mold_parting_cut(top) {
    if (top) wing_loft(mold_ys, mold_upper, mold_top_tail);
    else     wing_loft(mold_ys, mold_lower, mold_bot_tail);
}

// outer block: planform plus margin, flat backs parallel to the chord plane
module mold_block_half() {
    m = mold_margin;
    translate([0, 0, -mold_zb]) linear_extrude(mold_zb + mold_zt)
        polygon([
            [-m, -mold_root_ext],
            [c_root + m, -mold_root_ext],
            [c_root + m, 0],
            [c_tip + m, mold_L],
            [c_tip + m, mold_y_end],
            [-m, mold_y_end]
        ]);
}

module mold_bolt_holes() {
    for (k = [0:mold_nseg-1])
        for (y = mold_row_ys(k))
            for (x = [mold_x_le(), mold_x_te(y)])
                translate([x, y, -mold_zb - 1])
                    cylinder(d = mold_bolt_d, h = mold_zb + mold_zt + 2, $fn = 20);
}

// registration cones on the parting face (cl > 0 gives the matching sockets)
module mold_keys(cl = 0) {
    for (k = [0:mold_nseg-1])
        for (y = mold_row_ys(k, true))
            for (x = [mold_x_le(), mold_x_te(y)])
                translate([x, y, -eps])
                    cylinder(h = mold_key_h + cl + eps,
                             d1 = mold_key_d + 2*cl,
                             d2 = 0.4*mold_key_d + 2*cl, $fn = 24);
}

// full-length top (top = true) or bottom mold half, local frame
module mold_half(top) {
    assert(mold_parting_ok, "wing mold: this airfoil cannot be molded with a straight pull (the upper or the lower surface doubles back in x)");
    difference() {
        intersection() {
            mold_body(top);
            mold_root_keep();
        }
        mold_parting_cut(top);
        if (mold_rod_channels) mold_rod_grooves();
        mold_bolt_holes();
        if (top) mold_keys(mold_key_clear);
    }
    if (!top) mold_keys(0);
}

// spanwise segment k of a mold half, with dowel holes in its joining faces
module mold_piece(k, top) {
    ya = mold_seg_y(k);
    yb = mold_seg_y(k + 1);
    zd = top ? mold_zt/2 : -mold_zb/2;
    B = mold_B;
    difference() {
        intersection() {
            mold_half(top);
            translate([-B/2, ya, -B/2]) cube([B, yb - ya, B]);
        }
        // faces shared with the neighbouring segment
        for (y = [ya, yb]) if (y > 0 && y < mold_y_end - eps)
            for (x = [mold_x_le(), mold_x_te(y)])
                translate([x, y, zd]) rotate([-90, 0, 0])
                    cylinder(d = mold_dowel_d, h = 2*mold_dowel_depth, center = true, $fn = 20);
        // slanted root face shared with the other side's mold
        if (k == 0)
            for (x = [mold_x_le(), mold_x_te(0)])
                translate([x, zd*tan(theta), zd]) rotate([-theta, 0, 0]) rotate([-90, 0, 0])
                    cylinder(d = mold_dowel_d, h = 2*mold_dowel_depth, center = true, $fn = 20);
    }
}

// local half-wing frame -> mold frame with dihedral (right = +y, left = -y)
module mold_side_place(side) {
    if (side == "left") mirror([0, 1, 0]) rotate([theta, 0, 0]) children();
    else rotate([theta, 0, 0]) children();
}

function mold_sides() = mold_side == "both" ? ["right", "left"] : [mold_side];

// both finished wing halves with dihedral, mold frame
module wing_core() {
    for (s = mold_sides()) mold_side_place(s) wing_half_core();
}

// same wing in the airframe frame used by assembly() (LE at x = 0, TE toward -x)
module wing_core_airframe() {
    rotate([0, 0, 180]) for (s = ["right", "left"]) mold_side_place(s) wing_half_core();
}

// exploded view of the mold around the wing
module wing_mold_view() {
    for (s = mold_sides()) mold_side_place(s) {
        for (k = [0:mold_nseg-1]) translate([0, k*mold_explode_seg, 0]) {
            color("SteelBlue", 0.85) translate([0, 0,  mold_explode]) mold_piece(k, true);
            color("Peru", 0.85)      translate([0, 0, -mold_explode]) mold_piece(k, false);
        }
        color("LightGrey") wing_half_core();
    }
}

// one piece, flat back on the bed and cavity facing up, starting at y = 0
module mold_print_piece(side, k, top) {
    ya = k == 0 ? 0 : mold_seg_y(k);
    yb = mold_seg_y(k + 1);
    if (side == "left") translate([0, yb, 0]) mirror([0, 1, 0]) mold_print_orient(top) mold_piece(k, top);
    else translate([0, -ya, 0]) mold_print_orient(top) mold_piece(k, top);
}

// top half flipped onto its back (same x footprint), bottom half lifted to z = 0
module mold_print_orient(top) {
    if (top) translate([c_root, 0, mold_zt]) rotate([0, 180, 0]) children();
    else     translate([0, 0, mold_zb]) children();
}

module wing_mold_print(top) {
    sides = mold_sides();
    segs = mold_seg < 0 ? [for (k = [0:mold_nseg-1]) k] : [mold_seg];
    pitch = c_root + 2*mold_margin + 10;
    for (si = [0:len(sides)-1]) for (ki = [0:len(segs)-1])
        translate([(si*len(segs) + ki) * pitch, 0, 0])
            mold_print_piece(sides[si], segs[ki], top);
}

//--------------------------------
// Parts Print Layout
//--------------------------------
module parts_print() {
    
    x = di_08mm / 2 + wall;
    
    translate([15, 5, 1.5]) rotate([0, 0, 0]) joint_gear_elevator();
    translate([15, 20, x]) rotate([0, 0, 0]) joint_T();
    translate([15, 35, x]) rotate([0, 0, 0]) joint_right_ang();
    translate([15, 55, x]) rotate([0, 0, 0]) joint_back_rudder();
    
    translate([15, 70, x]) rotate([180, 0, 0]) joint_wing_top_rear_left();
    
    translate([35, 5, x]) rotate([0, 0, 0]) joint_right_ang();
    translate([35, 20, x]) rotate([0, 0, 0]) joint_right_ang(); 
    translate([35, 35, x]) rotate([0, 0, 0]) joint_right_ang();
    
    translate([35, 55, x]) rotate([0, 270, 0]) joint_wing_top_front();
    translate([35, 75, x]) rotate([180, 0, 0]) joint_wing_top_rear_right();
    
    translate([55, 5, x]) rotate([0, 0, 0]) joint_right_ang();
    translate([55, 20, x]) rotate([0, 0, 0]) joint_right_ang();
    translate([55, 35, x]) rotate([0, 0, 0]) joint_right_ang();
    translate([55, 55, x]) rotate([0, 270, 0]) joint_wing_top_rear();
    translate([55, 70, x]) rotate([180, 0, 0]) joint_wing_top_rear_left_tip();
    translate([55, 85, x]) rotate([180, 0, 0]) joint_wing_top_rear_right_tip();
    
    translate([75, 5, x]) rotate([180, 0, 0]) joint_wing_top_front_left();
    translate([75, 25, x]) rotate([180, 0, 0]) joint_wing_top_front_right();
    translate([75, 35, x]) rotate([180, 0, 0]) joint_wing_top_front_left_tip();
    translate([75, 55, x]) rotate([180, 0, 0]) joint_wing_top_front_right_tip();
    
    translate([95, 10, x+wall]) rotate([0, 270, 0]) joint_wing_bottom_front();
    translate([95, 20, x]) rotate([0, 270, 270]) joint_wing_bottom_rear();
    translate([95, 35, 0]) rotate([0, 0, 270]) servo_arm();
    translate([95, 50, 0]) rotate([0, 0, 270]) servo_arm();
    translate([25, 110, 0.5]) rotate([270, 0, 0]) wheel(d = 30);
    translate([75, 110, 0.5]) rotate([270, 0, 0]) wheel(d = 40);
    translate([125, 110, 0.5]) rotate([270, 0, 0]) wheel(d = 40);     
}

//--------------------------------
// PART OUTPUT
//--------------------------------
if (part == "joint_wing_top_front") {
    joint_wing_top_front();
} else if (part == "joint_wing_top_rear") {
    joint_wing_top_rear();
} else if (part == "joint_wing_top_front_left") {
    joint_wing_top_front_left();
} else if (part == "joint_wing_top_front_right") {
    joint_wing_top_front_right();
} else if (part == "joint_wing_top_front_left_tip") {
    joint_wing_top_front_left_tip();
} else if (part == "joint_wing_top_front_right_tip") {
    joint_wing_top_front_right_tip();
} else if (part == "joint_wing_top_rear_left") {
    joint_wing_top_rear_left();
} else if (part == "joint_wing_top_rear_right") {
    joint_wing_top_rear_right();
} else if (part == "joint_wing_top_rear_left_tip") {
    joint_wing_top_rear_left_tip();
} else if (part == "joint_wing_top_rear_right_tip") {
    joint_wing_top_rear_right_tip();
} else if (part == "joint_wing_bottom_front") {
    joint_wing_bottom_front();
} else if (part == "joint_wing_bottom_rear") {
    joint_wing_bottom_rear();
} else if (part == "joint_gear_elevator") {
    joint_gear_elevator();
} else if (part == "joint_right_ang") {
  joint_right_ang();  
} else if (part == "rod_template") {
    rod_template();
} else if (part == "tail") {
    rotate([0, 0, 0]) Tail();
} else if (part == "parts_print") {
    rotate([0, 0, 0]) parts_print();
} else if (part == "servo") {
    rotate([0, 0, 0]) servo_arm();
} else if (part == "assembly") {
    rotate([0, -aoi, 0]) assembly();
} else if (part == "airfoils") {
	joint_wing_top_front();
	translate([0,50,0]) rotate([180,180,0]) joint_wing_top_front_right();
	translate([0,-50,0]) rotate([180,180,0]) joint_wing_top_front_left();
	translate([0,100,0]) rotate([180,180,0]) joint_wing_top_front_right_tip();
	translate([0,-100,0]) rotate([180,180,0]) joint_wing_top_front_left_tip();
} else if(part == "front joint") {
	rotate([0, 270, 0]) joint_wing_bottom_front();	
} else if (part == "eyelet"){
      eyelet();
} else if (part == "connector") {
	connector();
} else if (part == "airfoil left"){
	translate([0,-50,0]) rotate([180,180,0]) joint_wing_top_front_left();
} else if (part == "wing_mold") {
	wing_mold_view();                 // exploded mold around the wing
} else if (part == "wing_mold_top") {
	wing_mold_print(true);            // printable top halves (mold_side, mold_seg)
} else if (part == "wing_mold_bottom") {
	wing_mold_print(false);           // printable bottom halves (mold_side, mold_seg)
} else if (part == "wing_core") {
	wing_core();                      // the molded wing itself
} else if (part == "assembly_wing") {
	rotate([0, -aoi, 0]) {            // airframe with the wing overlaid, to check fit
		assembly();
		color("LightSkyBlue", 0.35) wing_core_airframe();
	}
} else {
    assert(false, str("unknown part: ", part));
}