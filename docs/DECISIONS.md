# Decisions

Newest first. Add an entry when a choice would be annoying to rediscover.

## 2026-12-27: Controls first, no custom PCB
The custom flight controller PCB is dropped. It is a common project, it delays all control work until the end, and the goal is controls and autonomy.
What is lost: board layout and hardware bring-up experience. Reopen only if a real need appears that no off-the-shelf board meets.

## 2026-12-27: Drone under 250 g
Transport Canada does not require registration or a pilot certificate under 250 g. Microdrone safety rules still apply.
Replaces the old 5-inch, 750 g target.

## 2026-12-27: Crazyflie as the reference drone
Chosen for simulation now and as the default purchase later. Reasons: about 29 g, safe indoors, open firmware in C, support for custom controllers, and existing simulators, including one from the manufacturer.
Limits: small payload, and stable position hold needs an extra positioning sensor such as the Flow deck.
Seen on 2026-12-27: Crazyflie 2.1+ at 240 USD, Crazyflie 2.1 Brushless at 480 USD and out of stock until mid January at Bitcraze. The radio and Flow deck cost extra. Not a commitment to buy.

## 2026-12-27: MuJoCo for simulation
Installs with pip on Windows, is fast, and has a Crazyflie model under the MIT License.
The model is from `google-deepmind/mujoco_menagerie`, commit 0b8773a. Its actuators are placeholders, see `CLAUDE.md`.

## 2026-12-27: Repo stays in OneDrive
Owner's choice. Protection: venv and large outputs stay outside sync or out of git, and work is committed and pushed every session so GitHub holds a good copy.
