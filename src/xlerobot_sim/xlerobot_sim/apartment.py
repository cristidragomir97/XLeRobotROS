"""Assemble the compact apartment from authored MJCF and attributed RoboCasa props."""
import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def add_apartment(destination, assets_dir):
    destination, assets_dir = Path(destination), Path(assets_dir)
    manifest_path = assets_dir / 'manifest.json'
    if not manifest_path.is_file():
        raise RuntimeError('Prepared RoboCasa assets are missing')
    metadata = json.loads(manifest_path.read_text())
    records = {record['id']: record for record in metadata['assets']}
    tree = ET.parse(destination)
    scene = tree.getroot()
    world = scene.find('worldbody')
    assets = scene.find('asset')

    robot_path = destination.parent / 'robot.xml'
    robot_tree = ET.parse(robot_path)
    robot = robot_tree.getroot()
    robot.find('compiler').set('fusestatic', 'false')
    chassis = robot.find(".//body[@name='chassis']")
    chassis.set('pos', '-2.70 1.55 0.035')
    chassis.set('quat', '.991444861 0 0 -.130526192')  # face through the north passage
    scene.find("worldbody/geom[@name='floor']").set('pos', '0 0 -0.08')
    rgba = scene.find('visual/rgba')
    if rgba is None:
        rgba = ET.SubElement(scene.find('visual'), 'rgba')
    rgba.set('rangefinder', '0 0 0 0')

    local = Path(__file__).resolve().parents[1] / 'worlds/apartment.xml'
    if not local.is_file():
        from ament_index_python.packages import get_package_share_directory
        local = Path(get_package_share_directory('xlerobot_sim')) / 'worlds/apartment.xml'
    source = ET.parse(local).getroot()
    for element in source.find('asset'):
        assets.append(copy.deepcopy(element))
    scene.append(copy.deepcopy(source.find('default')))
    for element in source.find('worldbody'):
        world.append(copy.deepcopy(element))

    def box(name, pos, size, rgba, *, solid=True, body=world):
        return ET.SubElement(body, 'geom', name=name, type='box',
                             pos=' '.join(map(str, pos)), size=' '.join(map(str, size)),
                             rgba=rgba, **{'class': 'apt_solid' if solid else 'apt_visual'})

    def instance(asset_id, name, xy, support_height, *, loose=False):
        record = records[asset_id]
        xml = assets_dir / record['xml']
        model = ET.parse(xml).getroot()
        prefix = name + '_'
        refs = ('name', 'class', 'childclass', 'mesh', 'material', 'texture',
                'site', 'joint', 'body', 'joint1', 'joint2', 'body1', 'body2')
        for element in model.iter():
            for key in refs:
                if key in element.attrib:
                    element.set(key, prefix + element.get(key))
            if 'file' in element.attrib:
                element.set('file', str((xml.parent / element.get('file')).resolve()))
            if element.tag == 'geom':
                category = element.get('class', '')
                if category.endswith('collision'):
                    element.set('contype', '2')
                    element.set('conaffinity', '3')
                    element.set('rgba', '0 0 0 0')
                    element.set('group', '3')
                elif category.endswith(('visual', 'region', 'spawn')):
                    element.set('contype', '0')
                    element.set('conaffinity', '0')
                    element.set('group', '2')
            if element.tag == 'site':
                element.set('rgba', '0 0 0 0')
        for element in model.find('asset'):
            assets.append(element)
        defaults = model.find('default')
        if defaults is not None:
            scene.append(defaults)
        body = model.find(f'.//body[@name="{prefix}object"]')
        body.set('name', name)
        body.set('pos', f'{xy[0]} {xy[1]} {support_height - record["bounds_m"][0][2] + .002}')
        if loose:
            ET.SubElement(body, 'freejoint', name=name + '_free')
        world.append(body)
        return {'name': name, 'asset': asset_id, 'support_height': support_height,
                'position': body.get('pos'), 'loose': loose}

    instances = [
        instance('Refrigerator040', 'apt_fridge', (3.35, 2.37), 0),
        instance('Stove066', 'apt_stove', (2.15, 2.56), 0),
        instance('GlassCup008', 'apt_coffee_cup', (-2.23, -1.30), .47, loose=True),
        instance('GlassCup008', 'apt_dining_cup', (1.52, .12), .72, loose=True),
        instance('HoneyBottle002', 'apt_dining_bottle', (2.12, .12), .72, loose=True),
        instance('GlassCup008', 'apt_kitchen_cup', (3.38, 1.52), .84, loose=True),
        instance('HoneyBottle002', 'apt_workshop_bottle', (3.40, -1.28), .67, loose=True),
    ]

    # Four chairs remain separate solid bodies; seat, back and legs all collide.
    for index, (x, y, yaw) in enumerate([(1.80, 1.03, math.pi),
                                         (1.80, -.73, 0),
                                         (.75, .15, -math.pi / 2),
                                         (2.85, .15, math.pi / 2)]):
        chair = ET.SubElement(world, 'body', name=f'apt_chair_{index}',
                              pos=f'{x} {y} 0',
                              quat=f'{math.cos(yaw / 2)} 0 0 {math.sin(yaw / 2)}')
        box(f'apt_chair_{index}_seat', (0, 0, .425), (.20, .20, .035), '.48 .31 .19 1', body=chair)
        box(f'apt_chair_{index}_back', (0, -.18, .68), (.20, .03, .24), '.48 .31 .19 1', body=chair)
        for leg, (dx, dy) in enumerate([(-.15, -.15), (.15, -.15), (-.15, .15), (.15, .15)]):
            box(f'apt_chair_{index}_leg_{leg}', (dx, dy, .195),
                (.025, .025, .195), '.20 .22 .23 1', body=chair)

    for index in range(10):
        half_height = .10 + (index % 3) * .015
        box(f'apt_book_{index}', (-2.95 + index * .09, -2.58, .745 + half_height),
            (.028, .10, half_height),
            ['.62 .20 .17 1', '.20 .34 .57 1', '.64 .54 .27 1'][index % 3])
    for row in range(4):
        for column in range(8):
            ET.SubElement(world, 'geom', name=f'apt_peg_{row}_{column}', type='sphere',
                          pos=f'3.965 {-2.05 + column * .14} {1.02 + row * .16}',
                          size='.007', rgba='.12 .11 .10 1', **{'class': 'apt_visual'})

    for index, (x, y, top, rgba) in enumerate([
            (-1.88, -1.28, .47, '.80 .17 .13 1'),
            (3.50, -1.55, .698, '.14 .45 .78 1'),
            (3.60, -1.55, .698, '.21 .62 .27 1')]):
        half = (.015, .015, .020)
        body = ET.SubElement(world, 'body', name=f'apt_block_{index}',
                             pos=f'{x} {y} {top + half[2] + .002}')
        ET.SubElement(body, 'freejoint', name=f'apt_block_{index}_free')
        ET.SubElement(body, 'inertial', pos='0 0 0', mass='.035',
                      diaginertia='.00000365 .00000365 .00000263')
        box(f'apt_block_{index}_geom', (0, 0, 0), half, rgba, body=body)

    headlight = scene.find('visual/headlight')
    headlight.set('ambient', '.15 .15 .15')
    headlight.set('diffuse', '.3 .3 .3')
    for light in scene.findall('worldbody/light'):
        if not light.get('name', '').startswith('apt_'):
            light.set('diffuse', '.25 .25 .25')
            light.set('ambient', '.02 .02 .02')
    for light in robot.findall('worldbody/light'):
        light.set('diffuse', '.25 .25 .25')
        light.set('ambient', '.02 .02 .02')
    robot_tree.write(robot_path)
    ET.indent(scene)
    tree.write(destination, encoding='unicode')
    layout = {'world': 'apartment', 'interior_bounds_m': [[-4, -3], [4, 3]],
              'interior_height_m': 2.4, 'entrance_south_x_m': [1.8, 3.0],
              'partition_x_m': -.6, 'partition_y_m': [-.65, .65],
              'north_passage_width_m': 2.35, 'south_passage_width_m': 2.35,
              'spawn_xy_m': [-2.70, 1.55], 'spawn_yaw_deg': -15,
              'areas': {'living': 'southwest', 'kitchen_dining': 'northeast',
                        'workshop': 'southeast', 'parking': 'northwest'},
              'instances': instances, 'assets': metadata}
    (destination.parent / 'world_manifest.json').write_text(json.dumps(layout, indent=2) + '\n')
    return destination
