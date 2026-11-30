XLeRobot apartment world handover
Create a compact furnished apartment in MuJoCo, using the existing world-generation code and reusable assets.
Floor plan
Use an approximately 8 × 6 m interior with a level floor, walls approximately 2.4 m high, and a short central partition. Leave broad passages at both ends of the partition. Target approximately 1.2 m of clear space through openings and between major furniture.

Keep the outer enclosure continuous apart from one apartment entrance. Resolve the two exterior openings shown in the concept drawing when building the model.
Area	Location	Contents
Living room	Southwest	Blue sofa against the outer wall, low coffee table, rug, bookshelf, books, cup, and bottle.
Kitchen and dining	Northeast	Fridge, stove, sink and counter against the outer walls, compact dining table, four chairs, cups, and bottle.
Workshop	Southeast	Desk against the outer wall, pegboard, simple control box with analog gauge, and parts tray.
Robot parking corner	Northwest	Clear floor space beside a wall outlet and a few wall decorations.


Keep central floor space open and place large furniture towards the outer walls. Use the actual furniture dimensions to resolve spacing.
Furniture and props
Reuse the existing attributed fridge, stove, cup, and bottle assets where appropriate. Reuse or adapt the authored sofa, tables, chairs, counter, and bookshelf.

Use approximate tabletop heights of 0.47 m for the coffee table, 0.67 m for the workshop surface, and 0.72 m for the dining table. Keep furniture proportions coherent.

Place loose cups, bottles, and small colored blocks on the tables. Use sensible dimensions and masses. Fixed fixtures and furniture remain static. Loose objects have appropriate collision geometry, inertial properties, and free joints.

Represent tabletops, legs, chair backs, shelves, and protrusions in the collision model. Keep collision geometry simple and consistent with the visible shape. Keep the rug flush with the floor.
Materials and lighting
Use warm wood, pale kitchen cabinets, a blue sofa, a restrained rug pattern, and darker workshop details. Give each area a recognisable visual character.

Add modest detail through books, posters, cabinet fronts, pegboard, and a few plants. Use a mixture of textured and plain surfaces. Keep lighting balanced so pale surfaces retain detail and dark surfaces remain visible.

Reuse materials and textures. Prefer simple authored geometry for walls and furniture and reserve detailed meshes for objects that benefit from them. Preserve asset attribution and licenses.
Scene assembly
Adapt the existing MJCF world and asset-loading code. Keep the apartment layout easy to edit, with stable names for rooms, furniture, and loose props. Position the robot in the northwest parking corner facing diagonally into the apartment.

Keep the floor plan, furniture placement, materials, lighting, and initial prop poses deterministic. Retain the existing world as a selectable scene while introducing the apartment.
World checks
- Confirm dimensions, wall placement, openings, and furniture clearances in the compiled scene.
- Check for unintended intersections, floating furniture, and unstable initial prop placement.
- Confirm collision geometry follows the visible occupied volume.
- Confirm loose props settle and interact physically.
- Inspect the furnished scene from overhead and from the robot camera.
- Keep meshes and textures modest enough for the existing renderer.
Store proof captures, measurements, raw results, and experiment notes in the durable archive outside the source repositories.
