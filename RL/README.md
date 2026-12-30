# robo1 getup PPO

A trained PPO model for enabling the 2-DOF robot `robo1` in MuJoCo to get up from a fallen pose.

## Files

The following files are required to run this repository:

- `robo1_getup_ppo.zip` - Trained Stable-Baselines3 PPO model
- `robo1_env.py` - Gymnasium/MuJoCo environment
- `robo1.xml` - MuJoCo model definition
- `assets/` - STL meshes referenced by `robo1.xml`
- `play_robo1_policy.py` - Play back the trained model
- `eval_robo1_policy.py` - Evaluate from each fallen pose
- `search_all_getup.py` - Search for candidate getup trajectories for each fallen pose and output `BEST_SEQ` to apply to `getup_reference.py`
- `getup_reference.py` - Target servo angle waypoint sequences for each fallen pose, used to generate teacher data
- `scripted_getup.py` - Play back and inspect the getup trajectories defined in `getup_reference.py` in the MuJoCo viewer
- `pretrain_robo1_from_scripted.py` - Generate observation and teacher-action pairs from `getup_reference.py` trajectories and pretrain the PPO policy
- `train_robo1.py` - Additional training with PPO
- `export_policy_header.py` - Generate a C header for Arduino from the trained model
- `requirements.txt` - Python package dependencies

## Setup

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

## Play

```powershell
python play_robo1_policy.py
```

To play back from a specific initial pose:

```powershell
python play_robo1_policy.py --pose roll_pos
python play_robo1_policy.py --pose roll_neg
python play_robo1_policy.py --pose pitch_pos
python play_robo1_policy.py --pose pitch_neg
```

## Evaluate

```powershell
python eval_robo1_policy.py
```

## Training

Pretrain the initial policy from the getup teacher data defined in `getup_reference.py`.

To re-search for getup trajectories, run the following:

```powershell
python search_all_getup.py
```
Apply the outputted `BEST_SEQ` or `REFERENCE_CANDIDATES` array to
`getup_sequence_for_pose()` in `getup_reference.py`.


Pretrain the initial policy from the teacher data:

```powershell
python pretrain_robo1_from_scripted.py
```

This generates `robo1_getup_ppo.zip`.

Next, continue training with PPO:

```powershell
python train_robo1.py --model-in robo1_getup_ppo.zip --timesteps 200000 --n-envs 6 --model-out robo1_getup_ppo
```

To train with PPO from scratch, omit `--model-in`:

```powershell
python train_robo1.py --timesteps 200000 --n-envs 6 --model-out robo1_getup_ppo
```

## Export for Arduino

Generate `policy_network.h` from the trained model:

```powershell
python export_policy_header.py robo1_getup_ppo.zip -o policy_network.h
```

Place the generated `policy_network.h` in the Arduino sketch folder to use it.

## Notes

- `robo1_getup_ppo.zip` depends on the environment definitions in `robo1.xml` and `robo1_env.py`.
- The MuJoCo model cannot be loaded without the STL files in `assets/`.
- Run commands from the repository root.
