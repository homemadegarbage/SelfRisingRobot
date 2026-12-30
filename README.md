# SelfRisingRobot

A 2-axis servo self-rising robot named "poco".

The getup motion learned via reinforcement learning in MuJoCo is executed on a physical robot equipped with an M5Atom.

Detailed article (Japanese):

https://homemadegarbage.com/rl13

## Contents

- `3Dmodel/` - 3D-printable models for the physical robot
- `RL/` - MuJoCo model, reinforcement learning environment, and trained PPO model
- `Arduino/` - M5Atom sketch and exported policy network

Please refer to the README in each folder for detailed usage instructions.

## 3D Model

`3Dmodel/` contains the STL files for building the physical robot.

- `footP.stl`
- `arm1P.stl`
- `arm2P.stl`
- `armhornP.stl`

## Reinforcement Learning

`RL/` contains the simulation and trained model.

Main contents:

- MuJoCo model
- Gymnasium environment
- Trained Stable-Baselines3 PPO model
- Playback and evaluation scripts

## Arduino

`Arduino/` contains the M5Atom sketch for controlling the physical robot.

Main contents:

- `robo03.ino`
- `policy_network.h`

`policy_network.h` is the trained policy converted into a C header file, used to execute the getup motion on the M5Atom.
