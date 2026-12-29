"""G1 circular basin. Dimensions in metres, ENU, waterline z=0.
Static scenery is batched by colour. Physics only sees the perimeter and
navigable obstacles. The generated meshes live as long as the Gazebo launch.
"""
from collections import defaultdict
from contextlib import contextmanager
from math import atan2, cos, sin, pi, tau, hypot, sqrt
from random import Random
import xml.etree.ElementTree as ET


RADIUS = 16.0
GROUND = .48
STONE, TRIM, INK = '87999e', 'f1e9d6', '233d4b'
WOOD, RED, GOLD = 'c78c59', 'd64b36', 'f2ae36'


def numbers(values):
    return ' '.join(f'{v:.6f}' for v in values)


class Landscape:
    def __init__(self, world, name="basin", visibility_flags=None):
        self.name = name
        self.visibility_flags = visibility_flags
        model = ET.SubElement(world, 'model', name=name)
        ET.SubElement(model, 'static').text = 'true'
        self.link = ET.SubElement(model, 'link', name='shore')
        self.faces = defaultdict(list)

    def obstacle(self, x, y, z, size, angle=0):
        col = ET.SubElement(self.link, 'collision', name=f'solid_{len(self.link)}')
        ET.SubElement(col, 'pose').text = numbers((x, y, z, 0, 0, angle))
        geom = ET.SubElement(col, 'geometry')
        if len(size) == 2:
            cylinder = ET.SubElement(geom, 'cylinder')
            ET.SubElement(cylinder, 'radius').text = str(size[0])
            ET.SubElement(cylinder, 'length').text = str(size[1])
        else:
            ET.SubElement(ET.SubElement(geom, 'box'), 'size').text = numbers(size)

    def join(self, bottom, top, color):
        for i in range(len(top)):
            self.faces[color].append((bottom[i-1], bottom[i], top[i], top[i-1]))

    def box(self, x, y, z, l, w, h, color, angle=0, slope=0, radius=None):
        # Rounded plan corners and a narrow bevel at the top, visual only.
        if radius is None:
            radius = min(.085, .13*min(l, w)) if min(l, w) > .24 else 0
        bevel = min(radius*.35, h*.28)

        def layer(dz, inset=0):
            loop = []
            for k, (sx, sy) in enumerate([(-1, -1), (1, -1), (1, 1), (-1, 1)]):
                for i in range(4 if radius else 1):
                    a = pi + (k+i/3)*pi/2
                    u = sx*(l/2-radius)+(radius-inset)*cos(a)
                    v = sy*(w/2-radius)+(radius-inset)*sin(a)
                    loop.append((x+u*cos(angle)-v*sin(angle), y+u*sin(angle)+v*cos(angle),
                                 z+dz+v*slope))
            return loop

        lo, hi = layer(-h/2), layer(h/2-bevel)
        self.join(lo, hi, color)
        if bevel:
            top = layer(h/2, bevel)
            self.join(hi, top, color)
            hi = top
        self.faces[color].extend((lo[::-1], hi))

    def lathe(self, x, y, levels, color, n=12, cap=True):
        last = None
        for z, r in levels:
            loop = [(x+r*cos(tau*i/n), y+r*sin(tau*i/n), z) for i in range(n)]
            if last:
                self.join(last, loop, color)
            last = loop
        if cap:
            self.faces[color].append(last)

    @contextmanager
    def scale_scenery(self, x, y, factor):
        """Scale only newly batched decorative faces around their ground anchor."""
        first = {color: len(faces) for color, faces in self.faces.items()}
        yield
        for color, faces in self.faces.items():
            for i in range(first.get(color, 0), len(faces)):
                faces[i] = [(x + factor*(u-x), y + factor*(v-y), GROUND + factor*(z-GROUND))
                            for u, v, z in faces[i]]

    def save(self, folder):
        for color, faces in self.faces.items():
            path = folder / f'{self.name}_{color}.obj'
            rgb = [(int(color[i:i+2], 16)/255)**2.2 for i in (0, 2, 4)]
            paint = numbers(rgb)
            path.with_suffix('.mtl').write_text(
                f'newmtl finish_{color}\nKa {paint}\nKd {paint}\nKs 0.03 0.03 0.03\n')
            with path.open('w') as out:
                out.write(f'mtllib {path.stem}.mtl\nusemtl finish_{color}\n')
                idx = 1
                for num, face in enumerate(faces, 1):
                    u, v = [[b-a for a, b in zip(face[0], pt)] for pt in face[1:3]]
                    normal = [u[i-2]*v[i-1]-u[i-1]*v[i-2] for i in range(3)]
                    length = hypot(*normal)
                    out.write('vn ' + numbers(c/length for c in normal) + '\n')
                    for vertex in face:
                        out.write('v ' + numbers(vertex) + '\n')
                    for j in range(1, len(face)-1):
                        out.write(f'f {idx}//{num} {idx+j}//{num} {idx+j+1}//{num}\n')
                    idx += len(face)
            visual = ET.SubElement(self.link, 'visual', name='finish_' + color)
            mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
            ET.SubElement(mesh, 'uri').text = path.as_uri()
            mat = ET.SubElement(visual, 'material')
            for key in ['ambient', 'diffuse']:
                ET.SubElement(mat, key).text = numbers(rgb + [1])
            ET.SubElement(mat, 'specular').text = '.035 .035 .035 1'
            if self.visibility_flags is not None:
                ET.SubElement(visual, 'visibility_flags').text = str(self.visibility_flags)


def seabed_z(x, y):
    """Smooth irregular bowl seabed from z=-2.35 m at center to -0.50 m at the rim."""
    u = min(1.0, hypot(x, y) / RADIUS)
    base = -2.35 + 1.85 * (u ** 1.65)
    ripple = (1.0 - u * u) * (
        0.14 * sin(0.32 * x + 0.21 * y) * cos(0.27 * y - 0.19 * x)
        + 0.08 * sin(0.65 * x - 0.48 * y + 1.1)
    )
    return base + ripple


def seabed(world, folder):
    """Visual-only bowl seabed hidden from gpu_lidar (visibility_flags=2)."""
    sb = Landscape(world, 'seabed', visibility_flags=2)
    radii = [0.0, 2.2, 4.4, 6.6, 8.8, 11.0, 13.0, 14.6, 15.6, 16.15]
    n = 72
    center = (0.0, 0.0, seabed_z(0.0, 0.0))

    def ring_color(r_outer):
        if r_outer <= 6.6:
            return '2d4b54'
        if r_outer <= 11.0:
            return '536e6b'
        if r_outer <= 14.6:
            return '868978'
        return 'b0a084'

    prev = None
    for r in radii[1:]:
        cur = [(r * cos(tau * i / n), r * sin(tau * i / n), seabed_z(r * cos(tau * i / n), r * sin(tau * i / n)))
               for i in range(n)]
        color = ring_color(r)
        if prev is None:
            for i in range(n):
                j = (i + 1) % n
                sb.faces[color].append((center, cur[i], cur[j]))
        else:
            for i in range(n):
                j = (i + 1) % n
                sb.faces[color].append((prev[i], cur[i], cur[j], prev[j]))
        prev = cur
    sb.save(folder)


def underwater_rocks(world, rng):
    """Evenly and randomly scatter 16 small-to-medium grey seabed rocks."""
    rock_heights = {1: 0.899, 3: 1.111}
    model = ET.SubElement(world, 'model', name='seabed_rocks')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='rocks')

    target_count = 16
    r_min, r_max = 1.4, 14.8
    r_min_frac_sq = (r_min / r_max) ** 2
    placed = []
    min_dist = 4.0

    for _round in range(6):
        if len(placed) >= target_count:
            break
        for _attempt in range(300):
            if len(placed) >= target_count:
                break
            a = rng.uniform(0.0, tau)
            r = sqrt(rng.uniform(r_min_frac_sq, 1.0)) * r_max
            x, y = r * cos(a), r * sin(a)
            if y < -11.8 and abs(x) < 6.0:
                continue
            if hypot(x - 9.3, y - 6.6) < 2.35:
                continue
            if any(hypot(x - px, y - py) < min_dist for px, py in placed):
                continue
            placed.append((x, y))
        min_dist *= 0.88

    for idx, (x, y) in enumerate(placed):
        kind = rng.choice((1, 3))
        h = rock_heights[kind]
        zb = seabed_z(x, y)
        desired = rng.uniform(0.24, 0.50)
        scale = min(desired, (-0.38 - zb) / max(0.3, h - 0.08))
        if scale < 0.14:
            continue
        z = zb - 0.08 * scale
        roll = pi / 2 + rng.uniform(-0.14, 0.14)
        pitch = rng.uniform(-0.14, 0.14)
        yaw = rng.uniform(0.0, tau)
        vis = ET.SubElement(link, 'visual', name=f'rock_{idx}')
        ET.SubElement(vis, 'pose').text = numbers((x, y, z, roll, pitch, yaw))
        mesh = ET.SubElement(ET.SubElement(vis, 'geometry'), 'mesh')
        ET.SubElement(mesh, 'uri').text = f'model://forest_rock_0{kind}/meshes/forest_rock_0{kind}.glb'
        ET.SubElement(mesh, 'scale').text = numbers((scale, scale, scale))
        ET.SubElement(vis, 'cast_shadows').text = 'false'
        ET.SubElement(vis, 'visibility_flags').text = '2'


def shore(p):
    # Outer skirt has no flat bottom cap so it does not intersect the bowl seabed.
    p.lathe(0, 0, [(-1.3, 23.3), (-1.1, 23.55), (-.55, 23.55)], INK, 128, False)
    p.lathe(0, 0, [(-.55, 23.55), (.35, 23.55), (.48, 23.42)], 'a99270', 128, False)
    for r, end, color in [(16, 16.23, TRIM), (16.23, 17.9, 'c3bdb0'),
                          (17.9, 18.04, TRIM), (18.04, 23.42, '84ad72')]:
        p.lathe(0, 0, [(GROUND, end), (GROUND, r)], color, 128, False)
    # Inside faces must point towards the basin and extend below the seabed rim.
    p.lathe(0, 0, [(.48, RADIUS), (.38, RADIUS)], TRIM, 128, False)
    p.lathe(0, 0, [(.38, 16), (-1.05, 16)], STONE, 128, False)
    for i in range(64):
        a = tau*i/64
        p.obstacle(16.18*cos(a), 16.18*sin(a), .04, (.36, 1.62, .88), a)
        p.box(17.06*cos(a), 17.06*sin(a), .484, 1.62, .022, .006, '958e83', a)
        if i % 4 == 0 and i != 48:
            p.box(16.11*cos(a), 16.11*sin(a), .503, .22, .62, .045, GOLD, a)


def pine(p, x, y, scale, shade):
    p.lathe(x, y, [(.47, .095*scale), (.48+scale, .075*scale)], '785840', 7)
    for z, r, h in [(.49, .72, 1.26), (1.04, .59, 1.11), (1.56, .415, .99)]:
        p.lathe(x, y, [(.48+scale*z, r*scale), (.48+scale*(z+h), .018)], shade, 8)


def pier(p):
    # Flush, continuous planking on an offset T. Rise only on the shore leg.
    for head, x, y, length, width, angle in [
            (True, -2.55, 10.25, 7.6, 1.5, 0),
            (False, -3.4, 13.38, 4.76, 1.42, pi/2)]:
        def offset(u, v):
            return x+u*cos(angle)-v*sin(angle), y+u*sin(angle)+v*cos(angle)
        p.obstacle(x, y, .09, (length, width, .60), angle)
        p.box(x, y, .04, length, width-.08, .56, '443329', angle)
        count = round(length/.21)
        for i in range(count):
            u = length*((i+.5)/count-.5)
            rise = 0 if head else .09*(i+.5)/count
            p.box(*offset(u, 0), .353+rise, length/count-.009, width, .074,
                  ['88502c', '975d37', '905732'][i%3], angle, radius=.016)
        for side in (-1, 1):
            for u in ([-3.62, -1.96, 1.06, 3.62] if head else [-1.38, 1.38]):
                a, b = offset(u, side*(width/2-.11))
                p.lathe(a, b, [(seabed_z(a, b) - .15, .083), (.665, .083), (.69, .069)], '59341e')
                p.lathe(a, b, [(.63, .086), (.665, .086)], TRIM)


def station(p):
    x, y = .45, 18.55
    p.box(x, y, .53, 6.9, 3.95, .10, STONE)
    p.box(x, y, 1.59, 5.8, 3, 2.05, TRIM)
    p.box(x, y, .71, 5.91, 3.07, .28, INK)
    for side in [-1, 1]:
        p.box(x, y+side*.89, 3.02, 6.36, 1.79, .14, '315464', slope=-side*.49)
        for k in range(-6, 7):
            p.box(x+.49*k, y+side*.89, 3.10, .034, 1.79, .046, INK, slope=-side*.49)
        for a in range(3):
            p.box(x+side*(1.02+.61*a), y-1.512, 1.83, .55, .066, .94, '346579')
        p.box(x+side*2.75, y-1.79, 1.59, .115, .115, 2.09, WOOD)
        p.box(x+side*2.907, y, 1.85, .055, 1.78, .85, '346579')
        p.faces[TRIM].append([(x+2.9*side, y-1.5*side, 2.6),
                              (x+2.9*side, y+1.5*side, 2.6), (x+2.9*side, y, 3.4)])
    p.box(x, y-1.525, 1.47, 1.19, .10, 1.79, 'b74e32')
    p.box(x, y-1.594, 1.86, .85, .05, .61, INK)
    p.box(x, y-1.82, 2.54, 5.85, .18, .14, WOOD)


def patrol(world, name, asset, scale, length, beam, center, a, b, period, shuttle=False):
    # The two scenery vessels follow prescribed tracks independent of Nav2.
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'pose').text = numbers(center)
    model.append(ET.fromstring(f"""<link name="hull">
      <gravity>false</gravity>
      <inertial><mass>40</mass><inertia><ixx>3</ixx><iyy>8</iyy><izz>9</izz></inertia></inertial>
      <visual name="craft"><pose>0 0 0 1.57079633 0 1.57079633</pose>
        <geometry><mesh><uri>model://port_watercraft/meshes/{asset}.obj</uri>
          <scale>{scale} {scale} {scale}</scale></mesh></geometry></visual>
      <collision name="body"><pose>0 0 .18 0 0 0</pose>
        <geometry><box><size>{length} {beam} .54</size></box></geometry></collision>
    </link>"""))
    if shuttle:
        model.find('link/collision/pose').text = '0 0 .22 0 0 0'
        model.find('link/collision/geometry/box/size').text = numbers((length, beam, .62))
    plugin = ET.SubElement(model, 'plugin', filename='libusv_patrol.so', name='usv::Patrol')
    for key, value in [('center', numbers(center)), ('a', a), ('b', b), ('period', period),
                       ('phase', 0), ('shuttle', str(shuttle).lower())]:
        ET.SubElement(plugin, key).text = str(value)
    # Start on the route, not at the ellipse centre during physics initialisation.
    x, y, z, _, _, yaw = center
    u, v, heading = (0, 0, -pi/2) if shuttle else (a, 0, pi/2)
    model.find('pose').text = numbers((x+u*cos(yaw)-v*sin(yaw),
                                       y+u*sin(yaw)+v*cos(yaw), z, 0, 0, yaw+heading))


def port(world, p):
    item = ET.SubElement(world, 'include')
    ET.SubElement(item, 'uri').text = 'model://port_watercraft'
    ET.SubElement(item, 'pose').text = numbers((0, 0, 0, 0, 0, pi/2))
    pier(p)
    # Tug moored on the inside of the long arm of the T.
    tug = ET.SubElement(world, 'model', name='moored_tug')
    ET.SubElement(tug, 'static').text = 'true'
    ET.SubElement(tug, 'pose').text = '-.78 11.62 -.085 0 0 0'
    tug.append(ET.fromstring("""<link name="body">
        <visual name="tug"><pose>0 0 0 1.57079633 0 1.57079633</pose>
          <geometry><mesh><uri>model://port_watercraft/meshes/boat-tug-a.obj</uri>
            <scale>.50 .50 .50</scale></mesh></geometry></visual>
        <collision name="hull"><pose>0 0 .18 0 0 0</pose>
          <geometry><box><size>1.74 .90 .54</size></box></geometry></collision>
    </link>"""))
    patrol(world, 'patrol_speedboat', 'boat-speed-b', .56, 1.85, 1.0,
           (-1.9, 0, -.06, 0, 0, 0), 10.45, 7.65, 72)
    # Same clock as the speedboat. From the outer face of the T to the
    # free berth west of the freighter, with a lane change between buoys.
    patrol(world, 'shuttle_cabin', 'boat-house-b', .51, 2.84, 1.37,
           (-3.18, 7.73, -.09, 0, 0, 0), 1.00, 19.04, 72, shuttle=True)


def freight(world, folder):
    # Keep the quay and its moored craft in the same local coordinates.
    p = Landscape(world, 'south_quay')
    ET.SubElement(world.find("model[@name='south_quay']"), 'pose').text = numbers(
        (0, 0, 0, 0, 0, pi/2))
    # The inland edge follows the same 128-sided curve as the promenade.
    # Taper the two shoulders into the bank instead of overlapping the walkway.
    sections = []
    for i in range(-8, 9):
        theta = i*tau/128
        y = 16.23*sin(theta)
        shore_x = -16.23*cos(theta)
        t = max(0, (abs(i)-5)/3)
        ease = t*t*(3-2*t)
        end = -13.07 + ease*(-16*cos(theta)+13.07)
        sections.append((y, shore_x, end))
    for (y0, x0, e0), (y1, x1, e1) in zip(sections, sections[1:]):
        p.faces['b8b8ae'].append([(x0, y0, .481), (e0, y0, .481),
                                  (e1, y1, .481), (x1, y1, .481)])
        p.faces[STONE].append([(e0, y0, -1.25), (e1, y1, -1.25),
                               (e1, y1, .481), (e0, y0, .481)])
        for j in range(4):
            t = (j+.5)/4
            front = e0+(e1-e0)*t
            p.obstacle((front-16.1)/2, y0+(y1-y0)*t, .08,
                       (front+16.1, (y1-y0)/4+.005, .8))
    p.box(-13.16, 0, .484, .12, 7.65, .009, GOLD)
    for i in range(9):
        y = -3.6+.9*i
        p.box(-13.03, y, .16, .14, .36, .6, INK)
        p.lathe(-13.34, y, [(.48, .08), (.69, .08), (.7, .11), (.74, .11)], INK)
    # Fixed dockside crane with a short counterweight and unloaded hook.
    p.lathe(-14.32, 2.84, [(.48, .61), (.78, .61), (.82, .44)], INK)
    p.lathe(-14.32, 2.84, [(.82, .36), (3.34, .26)], GOLD)
    p.box(-14.32, 2.84, 3.39, 1.04, 1.06, .27, INK)
    p.box(-14.32, 2.84, 3.89, .84, .85, .74, GOLD)
    p.box(-14.30, 2.84, 3.96, .87, .87, .37, '315464')
    p.box(-13.68, 2.84, 4.37, 3.95, .36, .26, GOLD)
    p.box(-15.33, 2.84, 4.18, .69, .67, .48, INK)
    p.lathe(-11.84, 2.84, [(2.53, .022), (4.29, .022)], INK, 6)
    p.box(-11.84, 2.84, 2.51, .16, .15, .21, GOLD)
    p.save(folder)


def lighthouse(p, rng):
    x, y = 9.3, 6.6
    p.obstacle(x, y, .15, (2.02, 1.1))
    p.lathe(x, y, [(-1.85, 2.35), (-.44, 1.98), (.62, 1.81), (.73, 1.64)], '82938f', 24)
    for i in range(22):
        a = tau*i/22
        r = rng.uniform(.22, .405)
        p.lathe(x+1.62*cos(a), y+1.62*sin(a), [(-.06, r), (.23, r), (.47+r*.6, r*.55)],
                ['62767a', '788985', '9ca69b'][i%3], 6)
    p.lathe(x, y, [(.73, 1.47), (.84, 1.47)], TRIM, 32)
    for z, r, end, radius, color in [
            (.84, .99, 1.14, .99, INK), (1.14, .88, 2.33, .775, TRIM),
            (2.33, .775, 3.45, .68, RED), (3.45, .68, 4.36, .59, TRIM),
            (4.36, .62, 4.58, .92, INK), (4.58, .92, 4.7, .92, INK),
            (4.7, .49, 5.56, .49, 'ffce64'), (5.56, .64, 5.66, .64, INK),
            (5.66, .65, 6.09, .09, RED), (6.09, .08, 6.4, .04, INK)]:
        p.lathe(x, y, [(z, r), (end, radius)], color, 24)
    p.box(x, y-.842, 1.59, .46, .09, .91, RED)
    p.box(x, y-.641, 3.89, .23, .09, .36, INK)
    for i in range(12):
        a = tau*i/12
        for radius, h in [(.84, .47), (.49, .87)]:
            p.lathe(x+radius*cos(a), y+radius*sin(a), [(4.7, .024), (4.7+h, .024)], INK, 6)
        p.box(x+.812*cos(a), y+.812*sin(a), 5.17, .041, .443, .045, INK, a)
    causeway(p, x, y)


def causeway(p, x, y):
    # Radial approach. Flare out at the landings and follow each circular edge.
    d = hypot(x, y)
    angle = atan2(y, x)
    start = d + 1.47
    span = RADIUS - start
    p.obstacle((start+span/2)*cos(angle), (start+span/2)*sin(angle),
               .18, (span, 1.12, 1.25), angle)
    last = None
    for i in range(17):
        t = i/16
        u = t*t*(3-2*t)
        width = .56 + .29*(2*t-1)**4
        z = .841 + (.481-.841)*u
        row = []
        for j in range(-6, 7):
            v = width*j/6
            inner = d + sqrt(1.45**2-v*v)
            outer = sqrt((RADIUS+.04)**2-v*v)
            r = start + span*t + (inner-start)*(1-t)**4 + (outer-RADIUS)*t**4
            row.append((r*cos(angle)-v*sin(angle), r*sin(angle)+v*cos(angle), z))
        if last:
            for j in range(12):
                p.faces[TRIM].append((last[j], row[j], row[j+1], last[j+1]))
            for a, b in [(last[0], row[0]), (row[-1], last[-1])]:
                for upper, lower, paint in [(0, .095, TRIM), (.095, 2.0, STONE)]:
                    p.faces[paint].append([(q[0], q[1], q[2]-depth)
                                           for q, depth in [(a, lower), (b, lower),
                                                            (b, upper), (a, upper)]])
        last = row


def buoy(p, x, y, paint):
    p.obstacle(x, y, .22, (.22, .78))
    p.lathe(x, y, [(-.14, .17), (.07, .22), (.13, .22)], INK)
    p.lathe(x, y, [(.13, .21), (.22, .195), (.28, .11)], paint)
    p.lathe(x, y, [(.28, .11), (.43, .11)], TRIM)
    p.lathe(x, y, [(.43, .115), (.64, .105)], paint)
    p.lathe(x, y, [(.64, .058), (.71, .058)], 'ffce64')


def bench(p, angle):
    a = angle*pi/180
    def at(r, u):
        return r*cos(a)-u*sin(a), r*sin(a)+u*cos(a)
    for u in [-.74, .74]:
        p.box(*at(18.6, u), .68, .44, .085, .4, INK, a)
        p.box(*at(18.84, u), 1, .065, .085, .69, INK, a)
    for r in [18.39, 18.56, 18.73]:
        p.box(*at(r, 0), .91, .15, 1.96, .07, WOOD, a)
    for z in [1.14, 1.33]:
        p.box(*at(18.82, 0), z, .077, 1.96, .16, WOOD, a)


def populate(world, share, folder):
    water = world.find("model[@name='Water']/link/visual")
    water.find('geometry/plane/size').text = '32.2 32.2'
    water.find('transparency').text = '0.25'
    if water.find('cast_shadows') is None:
        ET.SubElement(water, 'cast_shadows').text = 'false'
    else:
        water.find('cast_shadows').text = 'false'
    if water.find('visibility_flags') is None:
        ET.SubElement(water, 'visibility_flags').text = '2'
    else:
        water.find('visibility_flags').text = '2'
    mat = water.find('material')
    mat.find('ambient').text = mat.find('diffuse').text = '0.92 0.98 1.0 1'
    mat.find('specular').text = '0.35 0.42 0.45 1'
    metal = ET.SubElement(ET.SubElement(mat, 'pbr'), 'metal')
    ET.SubElement(metal, 'albedo_map').text = (share/'worlds/textures/harbor_water.png').as_uri()
    ET.SubElement(metal, 'normal_map').text = (share/'worlds/textures/harbor_water_normal.png').as_uri()
    ET.SubElement(metal, 'metalness').text = '0.06'
    ET.SubElement(metal, 'roughness').text = '0.16'
    ET.SubElement(world.find('scene'), 'origin_visual').text = 'false'
    world.find('scene/ambient').text = '.67 .72 .78 1'
    world.find('scene/background').text = '.77 .86 .91 1'
    world.find('light/direction').text = '-.42 .38 -1'
    p = Landscape(world)
    rng = Random(72)
    shore(p)
    seabed(world, folder)
    underwater_rocks(world, rng)
    with p.scale_scenery(.45, 18.55, .60):
        station(p)
    port(world, p)
    freight(world, folder)
    lighthouse(p, rng)
    for a in [28, 140, 237, 268, 306]:
        angle = a*pi/180
        with p.scale_scenery(18.6*cos(angle), 18.6*sin(angle), .45):
            bench(p, a)
    for direction in [12, 41, 64, 121, 152, 187, 215, 289, 322]:
        for i in range(4):
            a = direction*pi/180 + (i-1.5)*.079
            r = rng.uniform(19.3, 21.9)
            pine(p, r*cos(a), r*sin(a), rng.uniform(.56, 1.27),
                 ['316852', '52885a', '467768'][i%3])
        for i in range(3):
            a = direction*pi/180 + (i-1)*.049
            r = 19.1 + rng.random()
            size = rng.uniform(.29, .63)
            p.lathe(r*cos(a), r*sin(a), [(.46, size), (.51+size*.78, size*.8),
                      (.54+size, size*.34)], ['659550', '708778', '5a8e55'][i], 7)
    # Pairs step along a gentle bend. Yellow marks trace the southern approach.
    for x, y, heading in [(-5.45, -.45, .17), (4.65, .52, -.09)]:
        for side, paint in [(1, 'fb382d'), (-1, '08ce7c')]:
            buoy(p, x-side*3.72*sin(heading), y+side*3.72*cos(heading), paint)
    for x, y in [(-7.45, -8.15), (-2.65, -9.33), (2.45, -9.02)]:
        buoy(p, x, y, GOLD)
    p.save(folder)
