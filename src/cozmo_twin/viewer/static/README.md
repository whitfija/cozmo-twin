model of cozmo not included, provide yourself: `src/cozmo_twin/viewer/static/robot.glb` (gitignored), or `twin serve --model PATH`

- no file: the viewer shows a box with a nose arrow instead
- either one mesh or split into body, head, arms (only one rigid body is used for now)

## blender -> glb

File > Export > glTF 2.0, format **glTF Binary (.glb)**. select only the robot and tick *Limit to > Selected Objects* (no cameras, lights, or the second armature). keep the default **+Y Up**.

you do not need to set the origin, rotate, or scale the model. the viewer:

- turns it to match Blender's front = -Y / +Y Up export (front +Z in the glb)
- puts the middle of its bounding box at the robot origin (robot center, as in `robot.toml`)
- scales its length to `[size] length_mm` in `config/robot.toml`

export it with the lift down and head level, like the robot you measured. the page prints the model's size next to the `robot.toml` size: if width or height are off by more than a few percent, the model's pose or parts differ from the real robot. `?scale=1000` forces a scale (Blender metres to mm).

(for head and lift later, the pivots will need to be at the joints. not needed now.)

---

# RazuProject model

blender proj available via RazuProject, used for testing

## download

```bash
git clone https://codeberg.org/RazuProject/og-cozmo-model.git
```

the clone goes in `static/og-cozmo-model` (gitignored). the viewer does not read it directly: export a glb as above.
