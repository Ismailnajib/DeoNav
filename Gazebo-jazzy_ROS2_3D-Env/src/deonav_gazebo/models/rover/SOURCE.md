# Rover model: source and credit

The meshes and textures in this folder come from the Gazebo Fuel model
**NUS_SEDS_OMNIDIRECTIONAL_GROUND_VEHICLE** (OGV), by Open Robotics (author: Cole Biesemeyer).
The original Fuel files are not part of this repository (download the model from Gazebo Fuel if you want to rebuild the folder).

`tools/make_rover.py` builds this folder from them:

- `meshes/rover_body.dae`: the body with the four axle and servo blocks;
- `meshes/rover_wheel_{fl,fr,bl,br}.dae`: one wheel each, centred on its axle so that it can turn;
- `materials/textures/`: the original textures, unchanged.

The geometry itself is unchanged. The robot description scales it by 2.21, so that the wheel radius is 0.05 m.

Before showing the model in a paper, a video or a public repository, check its licence on its Gazebo Fuel page and
credit it as that licence requires (Fuel models by Open Robotics are usually CC-BY 4.0).
