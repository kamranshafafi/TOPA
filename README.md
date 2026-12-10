# TOPA — placement as a constrained optimisation problem

Finds where to put an aerial asset, and at what transmit power, so that every user gets the service
they need despite a physical obstacle between them. Solved as a constrained optimisation rather than
searched, and then evaluated at packet level to check the solution survives a real protocol stack.

## The problem

Place an asset to serve several users with different demands, with a building in the way. Line of
sight to some users is blocked, so the propagation behaviour differs per user and changes as the
asset moves. Minimising power while meeting every user's requirement is a continuous problem with
discontinuous geometry inside it — which is what makes it hard to solve by searching.

## Approach

The obstacle is modelled geometrically, so for any candidate position the solver knows which users
have line of sight and which do not, and applies the corresponding propagation model
(ITU-R 1411 for both line-of-sight and non-line-of-sight conditions).

The placement and the required transmit power are then solved together in GEKKO as a single
constrained optimisation: minimise power subject to each user meeting its own requirement, in full
3D coordinates.

The result is handed to ns-3 and run as an actual network — real protocol stack, real contention,
measured throughput per user — rather than being accepted on the strength of the model that
produced it.

## Results

Each solution is evaluated in ns-3.38 with per-user throughput tracked over the run, so the
model's prediction and the delivered performance can be compared directly. Scenarios vary user
count, user demand and obstacle geometry.

This is the earliest of the placement methods here. [EMTAD](https://github.com/kamranshafafi/EMTAD)
extends it to deciding how many assets are needed;
[VTOPA](https://github.com/kamranshafafi/VTOPA) replaces the hand-specified environment with one
read from satellite imagery; [TAPRA](https://github.com/kamranshafafi/TAPRA) adds moving users and
a repeated decision under a deadline.

## Repository structure

| Folder / file | What it is |
|---|---|
| `Optimization/app.py` | Optimisation engine — GEKKO model, constraints, solution |
| `Optimization/obstacle.py` | Obstacle geometry and line-of-sight determination |
| `Optimization/` data files | User positions, demands and obstacle definitions |
| `ns-3 evaluation/PositioningV13.cc` | Network simulation and throughput measurement |
| `ns-3 evaluation/coords.cc`, `coords.h` | Coordinate handling |
| `ns-3 evaluation/loss_calc.h` | Propagation loss calculation |
| `ns-3 evaluation/` data files | Asset and user position inputs for the simulation |

## Running it

The optimisation side needs Python 3.7+ with NumPy, Shapely and GEKKO. The evaluation side needs
ns-3.38 or later and a C++11 compiler.

```bash
git clone https://github.com/kamranshafafi/TOPA.git
cd TOPA/Optimization
pip install numpy shapely gekko
python app.py
```

For the network evaluation, copy `ns-3 evaluation/` into the ns-3 scratch directory, build, and run
with the positions produced by the optimiser.

## Stack

Python, GEKKO, NumPy, Shapely, ns-3.38, C++.

## Reference

The method is published, peer-reviewed, at *IEEE WF-IoT 2023*
([DOI](https://doi.org/10.1109/WF-IoT58464.2023.10539557)).

## License

MIT — see [LICENSE](LICENSE).
