"""Generate the simple TikZ schematic (bravo7_schematic.tex) of the Bravo 7 at q = 0: joints J1 (base) to J6 (wrist
rotation), joint angles theta_i, DH lengths a_i, d_i and the classic DH frames.
Run: python3 make_bravo7_schematic.py && pdflatex bravo7_schematic.tex

Original note: Generate a TikZ schematic of the Bravo 7 with its classic DH frames (style of the course slides).

Arm drawn at q = 0 (stretched up), not to scale. 3D drawing coordinates (x, y, z) follow base_link;
oblique projection: x -> right, y -> into the page (up-right), z -> up.
"""
import numpy as np

PX, PY, PZ = np.array([1.0, 0.0]), np.array([0.60, 0.30]), np.array([0.0, 1.0])
VIEW = np.array([0.60, -1.0, 0.30])          # towards the viewer (P @ VIEW = 0 direction, flipped)

def proj(p):
    return p[0] * PX + p[1] * PY + p[2] * PZ

def pt(p):
    return f"({p[0]:.3f},{p[1]:.3f},{p[2]:.3f})"

def basis(u):
    u = np.asarray(u, float) / np.linalg.norm(u)
    a = np.array([1.0, 0, 0]) if abs(u[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(u, a); e1 /= np.linalg.norm(e1)
    e2 = np.cross(u, e1)
    return u, e1, e2                          # e1 x e2 = u (right-handed: increasing t = positive rotation)

def circle_pts(c, u, r, ts):
    u, e1, e2 = basis(u)
    return [c + r * (np.cos(t) * e1 + np.sin(t) * e2) for t in ts]

def cylinder(c, u, r=0.28, L=0.6):
    """Filled white cylinder with black outline, axis u through centre c."""
    c = np.asarray(c, float)
    u, e1, e2 = basis(u)
    s = 1.0 if u @ VIEW > 0 else -1.0
    near, far = c + s * u * L / 2, c - s * u * L / 2
    A = proj(s * u)                               # paper direction from the far cap to the near cap
    ts = np.linspace(0, 2 * np.pi, 361)
    # silhouette: paper tangent of the cap circle parallel to A
    tang = [proj(-np.sin(t) * e1 + np.cos(t) * e2) for t in ts]
    cross = np.array([tv[0] * A[1] - tv[1] * A[0] for tv in tang])
    idx = np.where(np.sign(cross[:-1]) != np.sign(cross[1:]))[0]
    t1, t2 = ts[idx[0]], ts[idx[1]]
    def arc(center, ta, tb, outward):
        cand1 = np.linspace(ta, tb, 60)
        cand2 = np.linspace(tb, ta + 2 * np.pi, 60)
        mid1 = proj(center + 0 * u) + 0
        m1 = proj(circle_pts(center, u, r, [cand1[30]])[0]) - proj(center)
        if (m1 @ A) * outward > 0:
            return cand1
        return cand2[::-1] if outward else cand2[::-1]
    far_ts = arc(far, t1, t2, -1)                  # half of the far cap pointing away from the near cap
    near_ts = arc(near, t1, t2, +1)
    far_p = circle_pts(far, u, r, far_ts)
    near_p = circle_pts(near, u, r, near_ts)
    # far arc goes ta->tb ; near arc must start at the same end (tb) and go back to ta
    if np.linalg.norm(far_p[-1] - far - (near_p[0] - near)) > 1e-6:
        near_p = near_p[::-1]
    outline = far_p + near_p
    full_near = circle_pts(near, u, r, np.linspace(0, 2 * np.pi, 73))
    out = "\\filldraw[fill=white, draw=black, line width=0.6pt] " + " -- ".join(pt(p) for p in outline) + " -- cycle;\n"
    out += "\\filldraw[fill=gray!15, draw=black, line width=0.6pt] " + " -- ".join(pt(p) for p in full_near) + " -- cycle;\n"
    return out

def rot_arrow(c, u, r, label, label_pos, span=260):
    """Dashed purple arc about axis u (positive sense by the right-hand rule) with a label."""
    c = np.asarray(c, float)
    u, e1, e2 = basis(u)
    ts = np.linspace(0, 2 * np.pi, 361)
    pts = circle_pts(c, u, r, ts)
    t_front = ts[int(np.argmax([(p - c) @ VIEW for p in pts]))]
    half = np.radians(span) / 2
    arc = circle_pts(c, u, r, np.linspace(t_front - half, t_front + half, 80))
    out = "\\draw[thetacol, dashed, line width=0.7pt, -{Stealth[length=2mm]}] " + " -- ".join(pt(p) for p in arc) + ";\n"
    out += f"\\node[thetacol] at {pt(label_pos)} {{${label}$}};\n"
    return out

def arrow(o, d, L, color, label, anchor):
    o, d = np.asarray(o, float), np.asarray(d, float) / np.linalg.norm(d)
    return (f"\\draw[{color}, line width=1.1pt, -{{Stealth[length=2.4mm]}}] {pt(o)} -- {pt(o + L * d)} "
            f"node[anchor={anchor}, inner sep=1.5pt, {color}] {{$\\boldsymbol{{{label}}}$}};\n")

def dim(p1, p2, label, side_anchor, ext_from=None):
    """Dimension line between p1 and p2; optional extension lines from the measured points."""
    p1, p2 = np.asarray(p1, float), np.asarray(p2, float)
    out = ""
    if ext_from is not None:
        for a, b in zip(ext_from, (p1, p2)):
            out += f"\\draw[gray, thin, dotted] {pt(a)} -- {pt(b)};\n"
    m = (p1 + p2) / 2
    out += (f"\\draw[dimcol, line width=0.5pt, {{Stealth[length=1.6mm]}}-{{Stealth[length=1.6mm]}}] {pt(p1)} -- {pt(p2)};\n"
            f"\\node[dimcol, anchor={side_anchor}, inner sep=2pt] at {pt(m)} {{${label}$}};\n")
    return out

def red(p, text, anchor="west"):
    return f"\\node[jointcol, anchor={anchor}, font=\\footnotesize] at {pt(p)} {{{text}}};\n"


def link_plate(c, u, d, n, r, L=0.75, w=0.85):
    """Rectangular link plate tangent to a horizontal joint's cylinder (as in the course schematics).

    One long edge lies on the cylinder surface (offset r from the axis along n), parallel to the axis u;
    the plate extends from there along the link direction d.
    """
    c, u, d, n = (np.asarray(v, float) for v in (c, u, d, n))
    u, d, n = u / np.linalg.norm(u), d / np.linalg.norm(d), n / np.linalg.norm(n)
    e = c + n * r
    q = [e - u * L / 2, e + u * L / 2, e + u * L / 2 + d * w, e - u * L / 2 + d * w]
    return "\\filldraw[fill=white, draw=black, line width=0.6pt] " + " -- ".join(pt(p) for p in q) + " -- cycle;\n"

# ---------------- geometry (drawing units) ----------------
Y1, Y2 = 2.1, 1.9                       # 46 mm and 40.8 mm offsets (exaggerated)
Z1, Z2, Z4, Z6 = 1.5, 4.6, 7.6, 11.4    # heights of o1, o2/o3, o4/o5, o6 (TCP)
ZP = 10.1                               # gripper base (finger pivots)
X, Yv, Zv = np.eye(3)
O = {0: (0, 0, 0), 1: (0, Y1, Z1), 2: (0, Y2, Z2), 3: (0, 0, Z2), 4: (0, Y2, Z4), 5: (0, 0, Z4), 6: (0, 0, Z6)}
O = {k: np.array(v, float) for k, v in O.items()}
J7, J4, J2 = np.array([0, 0, 0.6]), np.array([0, 0, 6.35]), np.array([0, 0, 9.15])
XG = 1.0                                  # x of the dimension lines on the right
XL = -1.55                                # x of the vertical dimension lines on the left

tex = []
tex.append(r"""\documentclass[tikz, border=4pt]{standalone}
\usepackage{amsmath, bm}
\usetikzlibrary{arrows.meta}
\definecolor{linkcol}{RGB}{0,160,220}
\definecolor{zcol}{RGB}{0,150,60}
\definecolor{xcol}{RGB}{110,130,30}
\definecolor{ycol}{RGB}{110,130,30}
\definecolor{thetacol}{RGB}{120,50,160}
\definecolor{dimcol}{RGB}{0,0,0}
\definecolor{jointcol}{RGB}{200,0,0}
\begin{document}
\begin{tikzpicture}[x={(1cm,0cm)}, y={(0.60cm,0.30cm)}, z={(0cm,1cm)}, font=\small]
""")
# base plate
plate = [(-1.1, -0.9, 0), (1.1, -0.9, 0), (1.1, 2.6, 0), (-1.1, 2.6, 0)]
tex.append("\\filldraw[fill=gray!10, draw=black, line width=0.6pt] " + " -- ".join(pt(p) for p in plate) + " -- cycle;\n")
tex.append("\\filldraw[fill=gray!10, draw=black, line width=0.6pt] (-1.1,-0.9,0) -- (1.1,-0.9,0) -- (1.1,-0.9,-0.12) -- (-1.1,-0.9,-0.12) -- cycle;\n")
tex.append("\\filldraw[fill=gray!25, draw=black, line width=0.6pt] (1.1,-0.9,0) -- (1.1,2.6,0) -- (1.1,2.6,-0.12) -- (1.1,-0.9,-0.12) -- cycle;\n")

# joint axes (thin dotted lines)
axis_lines = [((0, 0, -0.2), (0, 0, 1.2)), ((-0.9, Y1, Z1), (0.6, Y1, Z1)), ((-0.9, Y2, Z2), (0.6, Y2, Z2)),
              ((0, 0, 4.2), (0, 0, 12.0)), ((-0.9, Y2, Z4), (0.6, Y2, Z4))]
for a, b in axis_lines:
    tex.append(f"\\draw[gray, thin, dash dot] {pt(a)} -- {pt(b)};\n")

# links
links = [[(0, 0, 0), (0, 0, Z1), (0, Y1, Z1)],
         [(0, Y1, Z1), (0, Y2, Z2), (0, 0, Z2), (0, 0, 7.15), (0, Y2, 7.15), (0, Y2, Z4)],
         [(0, Y2, Z4), (0, Y2, 8.05), (0, 0, 8.05), (0, 0, ZP)]]
for chain in links:
    tex.append("\\draw[linkcol, line width=1.4pt, line join=round] " + " -- ".join(pt(p) for p in chain) + ";\n")

# gripper (fingers open along base x)
tex.append(f"\\draw[linkcol, line width=1.4pt, line join=round] {pt((-0.7,0,Z6))} -- {pt((-0.3,0,ZP))} -- {pt((0.3,0,ZP))} -- {pt((0.7,0,Z6))};\n")

# link labels (link i goes from joint J_i to joint J_{i+1}; link 0 is the base, link 6 the gripper)
LINK_LABELS = {0: ((1.1, -0.9, -0.12), "north east"), 1: ((0.12, 0, 1.15), "west"),
               2: ((-0.12, 2.0, 3.1), "east"), 3: ((-0.15, 0, 5.9), "east"),
               4: ((0.12, 0, 6.95), "west"), 5: ((-0.15, 0, 8.72), "east"),
               6: ((0.55, 0, 10.7), "west")}
for k, (p, anchor) in LINK_LABELS.items():
    tex.append(f"\\node[linkcol, anchor={anchor}, inner sep=1pt, font=\\scriptsize\\bfseries] at {pt(p)} {{Link {k}}};\n")


# joints
tex.append(cylinder(J7, Zv, r=0.3, L=0.7))
tex.append(cylinder(O[1], -X, r=0.3, L=0.75))
tex.append(cylinder(O[2], -X, r=0.3, L=0.75))
tex.append(cylinder(J4, Zv, r=0.26, L=0.55))
tex.append(cylinder(O[4], -X, r=0.26, L=0.7))
tex.append(cylinder(J2, Zv, r=0.26, L=0.55))

# rotation arrows (positive sense of theta_i about z_{i-1})
tex.append(rot_arrow(J7, Zv, 0.55, r"\textcolor{jointcol}{J_1}\ \theta_1", (-1.0, 0, 0.75)))
tex.append(rot_arrow(O[1] + np.array([-0.55, 0, 0]), -X, 0.4, r"\textcolor{jointcol}{J_2}\ \theta_2", (-0.68, Y1, Z1 + 0.62)))
tex.append(rot_arrow(O[2] + np.array([-0.55, 0, 0]), -X, 0.4, r"\textcolor{jointcol}{J_3}\ \theta_3", (-0.58, Y2, Z2 + 0.66)))
tex.append(rot_arrow(J4, Zv, 0.5, r"\textcolor{jointcol}{J_4}\ \theta_4", (-1.0, 0, 6.6)))
tex.append(rot_arrow(O[4] + np.array([-0.55, 0, 0]), -X, 0.4, r"\textcolor{jointcol}{J_5}\ \theta_5", (-0.58, Y2, Z4 + 0.66)))
tex.append(rot_arrow(J2, Zv, 0.5, r"\textcolor{jointcol}{J_6}\ \theta_6", (-1.0, 0, 9.4)))

# DH frames
L = 0.85
tex.append(arrow(O[0], Zv, 1.0, "zcol", "z_0", "south east"))
tex.append(arrow(O[0], X, 1.3, "xcol", "x_0", "north"))
tex.append(arrow(O[0], -Yv, 1.0, "ycol", "y_0", "north east") if False else arrow(O[0], Yv, 1.6, "ycol", "y_0", "west"))
tex.append(arrow(O[1], -X, L, "zcol", "z_1", "south"))
tex.append(arrow(O[1], Yv, 0.9, "xcol", "x_1", "west"))
tex.append(arrow(O[2], -X, L, "zcol", "z_2", "south"))
tex.append(arrow(O[2], np.array([0, -0.018, 1]), 0.75, "xcol", "x_2", "south west"))
tex.append(arrow(O[3], Zv, 0.75, "zcol", "z_3", "east"))
tex.append(arrow(O[3], -Yv, 0.9, "xcol", "x_3", "north east"))
tex.append(arrow(O[4], -X, L, "zcol", "z_4", "south"))
tex.append(arrow(O[4], Yv, 0.9, "xcol", "x_4", "west"))
tex.append(arrow(O[5], Zv, 0.75, "zcol", "z_5", "east"))
tex.append(arrow(O[5], -Yv, 0.9, "xcol", "x_5", "north east"))
tex.append(arrow(O[6], Zv, 0.8, "zcol", "z_6", "south"))
tex.append(arrow(O[6], -Yv, 0.9, "xcol", "x_6", "north east"))
tex.append(arrow(O[6], X, 0.8, "ycol", "y_6", "west"))
for k in range(7):
    tex.append(f"\\fill {pt(O[k])} circle (1.3pt);\n")
tex.append(f"\\node[anchor=south west, inner sep=1pt, font=\\scriptsize] at {pt(O[6] + np.array([0.05,0,0.05]))} {{TCP}};\n")

# dimensions
tex.append(dim((XL, 0, 0), (XL, 0, Z1), "d_1", "east", ext_from=[(-0.2, 0, 0), (-0.2, 0, Z1)]))
tex.append(dim((XL, 0, Z2), (XL, 0, Z4), "d_4", "east", ext_from=[(-0.2, 0, Z2), (-0.2, 0, Z4)]))
tex.append(dim((XL, 0, Z4), (XL, 0, J2[2]), "d_{6,1}", "east", ext_from=[(-0.2, 0, Z4), (-0.3, 0, J2[2])]))
tex.append(dim((XL, 0, J2[2]), (XL, 0, ZP), "d_{6,2}", "east", ext_from=[(-0.3, 0, J2[2]), (-0.35, 0, ZP)]))
tex.append(dim((XL - 1.0, 0, Z4), (XL - 1.0, 0, Z6), "d_6", "east", ext_from=[(XL - 0.1, 0, Z4), (XL - 0.1, 0, Z6)]))
tex.append(dim((XL, 0, ZP), (XL, 0, Z6), "d_{6,3}", "east", ext_from=[(-0.35, 0, ZP), (-0.7, 0, Z6)]))
tex.append(dim((XG, 0, Z1), (XG, Y1, Z1), "a_1", "north west", ext_from=[(0.1, 0, Z1), (0.45, Y1, Z1)]))
tex.append(dim((XG, Y1, Z1), (XG, Y2, Z2), "a_2", "west", ext_from=[(0.45, Y1, Z1), (0.45, Y2, Z2)]))
tex.append(dim((XG, Y2, Z2), (XG, 0, Z2), "a_3", "north west", ext_from=[(0.45, Y2, Z2), (0.1, 0, Z2)]))
tex.append(dim((XG, 0, Z4), (XG, Y2, Z4), r"a_4,\ a_5", "north west", ext_from=[(0.1, 0, Z4), (0.45, Y2, Z4)]))

tex.append(r"""\end{tikzpicture}
\end{document}
""")
import os
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "bravo7_schematic.tex"), "w").write("".join(tex))
print("written")
