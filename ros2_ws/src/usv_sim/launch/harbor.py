"""Offline harbor for 750 mm USVs. ENU metres, +x along the gates.
VRX navigation-channel concept: https://github.com/osrf/vrx/wiki/vrx_2019-task_tutorials
All geometry is constructed here from Gazebo primitives.
"""
import xml.etree.ElementTree as ET


def rgb(hexcode):
    return ' '.join(f'{(int(hexcode[i:i+2], 16)/255)**2.2:.5f}' for i in (0, 2, 4))+' 1'


class Parts:
    def __init__(self, world, name, fixed=True):
        self.model = ET.SubElement(world, 'model', name=name)
        ET.SubElement(self.model, 'static').text = str(fixed).lower()
        self.link = ET.SubElement(self.model, 'link', name='body')

    def add(self, xyz, size, color, solid=False, yaw=0., roll=0.):
        pose = ' '.join(map(str, (*xyz, roll, 0, yaw)))
        if len(size) == 3:
            shape = '<box><size>'+' '.join(map(str, size))+'</size></box>'
        else:
            shape = f'<cylinder><radius>{size[0]}</radius><length>{size[1]}</length></cylinder>'
        for kind in (['visual'] if color else []) + (['collision'] if solid else []):
            part = ET.SubElement(self.link, kind, name=kind+str(len(self.link)))
            ET.SubElement(part, 'pose').text = pose
            ET.SubElement(part, 'geometry').append(ET.fromstring(shape))
            if kind == 'visual':
                mat = ET.SubElement(part, 'material')
                for key in ('ambient', 'diffuse'):
                    ET.SubElement(mat, key).text = rgb(color)
                ET.SubElement(mat, 'specular').text = '.05 .05 .05 1'


def jetty(p, x, y, length, width):
    p.add((x,y,.085), (length,width,.39), '384957', True)
    p.add((x,y,.295), (length+.02,width+.02,.045), 'cd9a65')
    for i in range(1, round(length/.17)):
        p.add((x-length/2+i*.17,y,.319), (.009,width,.004), '936842')
    for side in (-1,1):
        for end in (-1,1):
            a, b = x+end*(length/2-.11), y+side*(width/2-.065)
            p.add((a,b,.36), (.043,.09), '283a46')
            p.add((a,b,.41), (.055,.014), 'f1d5a0')
        for offset in (-.31,0,.31):
            p.add((x+offset*length,y+side*width/2,.18), (.081,.27), '202e39', True)


def gate(p, x, side):
    y = side*1.42
    paint = 'ed3833' if side == 1 else '17c582'
    p.add((x,y,.085), (.145,.26), paint, True)
    p.add((x,y,.125), (.155,.036), '263946')
    p.add((x,y,.292), (.081,.19), 'fff6dc', True)
    p.add((x,y,.399), (.086,.102), paint)
    p.add((x,y,.47), (.041,.05), 'fff9d0')


def ferry(world):
    # One passive slider. Equilibrium y=0, period 12 s. No propulsion or extra controller.
    f = Parts(world, 'crossing', False)
    ET.SubElement(f.model,'pose').text='2.46 -1.25 0 0 0 0'
    f.link.append(ET.fromstring("""<inertial><mass>4</mass><inertia>
        <ixx>.15</ixx><iyy>.08</iyy><izz>.18</izz></inertia></inertial>"""))
    f.add((0,0,.045), (.34,.74,.22), '243c50', True)
    f.add((0,0,.169), (.35,.72,.044), 'efaa2f')
    f.add((0,0,.273), (.266,.41,.17), 'ffe19a', True)
    f.add((0,0,.321), (.272,.42,.085), '204254')
    f.add((0,0,.376), (.316,.47,.03), 'ffb428')
    for y in (-.12, .12):
        f.add((0,y,.32), (.278,.018,.09), 'ffe8b9')
    f.add((0,0,.421), (.032,.068), 'f16627')
    f.model.append(ET.fromstring("""<joint name="shuttle" type="prismatic">
        <parent>world</parent><child>body</child><axis><xyz>0 1 0</xyz>
        <limit><lower>-.1</lower><upper>2.6</upper></limit>
        <dynamics><spring_reference>1.25</spring_reference>
        <spring_stiffness>1.0966</spring_stiffness></dynamics></axis></joint>"""))
    f.model.append(ET.fromstring("""<plugin filename="gz-sim-odometry-publisher-system"
        name="gz::sim::systems::OdometryPublisher"><dimensions>3</dimensions>
        <odom_publish_frequency>20</odom_publish_frequency><odom_frame>odom</odom_frame>
        <robot_base_frame>crossing/body</robot_base_frame>
        <odom_topic>/crossing/odom</odom_topic></plugin>"""))


def populate(world, share):
    water = world.find("model[@name='Water']/link/visual")
    water.find('geometry/plane/size').text = '17 14'
    water.find('transparency').text = '0'
    mat = water.find('material')
    mat.find('ambient').text = mat.find('diffuse').text = '1 1 1 1'
    metal = ET.SubElement(ET.SubElement(mat,'pbr'),'metal')
    ET.SubElement(metal,'albedo_map').text = (share/'worlds/textures/harbor_water.png').as_uri()
    ET.SubElement(metal,'metalness').text = '0'
    ET.SubElement(metal,'roughness').text = '.72'
    ET.SubElement(world.find('scene'),'origin_visual').text = 'false'
    world.find('scene/ambient').text = '.68 .73 .79 1'
    world.find('light/direction').text = '-.39 .32 -1'
    p = Parts(world, 'harbor')
    for side in (-1,1):
        # Continue the ground past the camera frustum without extra collisions.
        p.add((0,side*13.4,.16), (36,14,.50), '76a672')
        p.add((side*11.9,0,.16), (10.,13.,.50), '76a672')
        # Quay walls and the low grass bank beyond each paved apron.
        p.add((0,side*4.15,.12), (14,1.2,.59), '829397', True)
        p.add((0,side*3.63,.435), (14,.19,.044), 'd9dbcf')
        p.add((0,side*5.8,.14), (14,2.1,.59), '76a672', True)
        p.add((.4+side*5,0,.12), (.84,7.1,.59), '84949c', True)
        p.add((.4+side*4.66,0,.43), (.18,7.1,.05), 'd9dbcf')
        p.add((.4+side*6.25,0,.12), (1.65,7.1,.63), '77aa75', True)
        for x in (-1.35,1.58):
            gate(p,x,side)
        # Concrete bridge piers with rubber collars and reflective bands.
        y = 1.18*side
        p.add((3.63,y,.32), (.246,.95), 'adb6b4', True)
        p.add((3.63,y,.16), (.27,.125), '2a3c46', True)
        p.add((3.63,y,.615), (.25,.095), 'fac345')
        p.add((3.63,y,.819), (.29,.07), 'dee1d6')
        for x in (-3.25, -2.52, 2.25, 2.98, 3.71):
            p.add((x,side*3.8,.48), (.069,.15), '223742')
            p.add((x,side*3.8,.568), (.081,.036), 'e8c36b')
        for y in (-2.94, -1.95, 1.95, 2.94):
            p.add((.4+4.69*side,y,.435), (.16,.32,.06), 'efa81d')
    jetty(p,-3.08,.03,2.22,.79)
    jetty(p,-.83,2.49,2.87,.68)
    p.add((-1.98,3.14,.105),(.52,.85,.42),'b68759',True)
    jetty(p,1.08,-2.94,2.5,.65)
    p.add((.16,-3.39,.105),(.48,.35,.42),'bd925e',True)
    # Service hut, pitched roof and landing apron.
    p.add((.45,4.14,.83), (1.68,1.05,.84), 'f0e4cb', True)
    for a in (-1,1):
        p.add((.45,4.14+a*.31,1.33), (1.91,.68,.065),'376074', roll=-a*.34)
        p.add((.45+a*.51,3.60,.91), (.37,.035,.32),'285369')
    p.add((.45,3.60,.74), (.35,.04,.65),'bc5532')
    # Simple beacon at the end of the eastern quay.
    for z,r,h,c in [(.52,.43,.20,'334b58'),(.84,.305,.45,'fff5df'),
                    (1.21,.301,.31,'df4438'),(1.51,.296,.30,'fff5df'),
                    (1.71,.375,.11,'293e4d'),(1.89,.212,.26,'ffd76a'),
                    (2.07,.278,.10,'c73931')]:
        p.add((5.32,.16,z), (r,h), c)
    # Lightweight stands of trees recessed behind the quay.
    for i,(x,y) in enumerate([(-3.6,4.97),(-2.5,5.12),(-1.7,5.32),(2.4,5.2),
                              (3.42,5.06),(4.32,5.34),(-5.44,-1.8),(-5.32,1.47)]):
        p.add((x,y,.79),(.078,.75),'74543e')
        for z,r,h in [(1.19,.405,.45),(1.51,.31,.21),(1.69,.18,.16)]:
            p.add((x,y,z+.08*(i%3)), (r,h), ['45835d','3c7669','659d61'][i%3])
    ferry(world)
