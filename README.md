# The ambulance that doesn't get stuck

**A traffic control system for a simulated city that clears the way for ambulances, warns drivers before a crash, explains its own decisions, and measures whether it really helps.**

Built with Python, the CARLA 0.9.16 driving simulator and Streamlit.

![Map of the simulated town](docs/map.svg)

*The dashboard's map at the end of a real run. Arrows are vehicles (solid = driving, hollow = standing still), the red cross is the ambulance, numbers are junctions, and dashed circles are places where accidents keep happening.*

## The problem

My first version did what most ambulance-priority projects do: it turned the light green when an ambulance came close.

Then I watched the test runs. Once, the ambulance stood behind a crash for about a minute. Another time, two cars stopped face to face inside a junction and trapped it, **even though its light was green**.

A green light doesn't help when the road is blocked. So the system now also asks: *what is standing in the ambulance's way?*

## Results

Each comparison runs the same starting traffic twice, once with the feature and once without: 5 pairs, about 30 vehicles, 3 minutes per run.

### Ambulance help

| | With | Without |
|---|---|---|
| Ambulance average speed | **24.7 km/h** | 19.8 km/h |
| Ambulance standing still | **2.5 %** of the time | 18.1 % |
| Other vehicles, average speed | 18.5 km/h | 17.9 km/h |

The ambulance was faster in 5 of 5 pairs, by about 25 % on average. One pair had an unusually bad run without the help; leaving that pair out, the gain is about 15 %. Other traffic did not get slower.

### Crash warnings

| | With | Without |
|---|---|---|
| Accidents in 5 runs | **0** | 3 |
| Near misses per run | **5.8** | 8.0 |
| Other vehicles, average speed | 18.4 km/h | 18.3 km/h |

### What these numbers do not prove

- They come from a **simulation**, and 5 pairs is a small sample.
- The crash warnings are promising, not proven. During the ambulance test the warnings were switched on too, and there were still 5 accidents in 10 runs.
- In the ambulance test there were 4 accidents with the help and 1 without. The numbers are too small to tell whether that is chance.
- One run was left out of the ambulance test and repeated, because the simulator had just started and no vehicle moved at all. The rule for this looks only at the *other* vehicles, so it cannot hide a bad ambulance result.

Every run is recorded in `data/run_summary.csv`.

## What it does

| Feature | In simple words |
|---|---|
| **Adaptive lights** | The more vehicles wait on a road, the longer its green light |
| **Ambulance Guardian** | Looks for queues, crashes and blocked junctions in the ambulance's way. The longer the queue, the earlier its light is requested |
| **Crash prediction** | Works out where every vehicle will be in the next moments and tells one driver to slow down |
| **Clearing the road** | Tows vehicles that are stuck after a crash or block a junction |
| **Explanations** | Gives a reason for each green light |
| **Danger spots** | Marks where accidents keep happening |

A real explanation from the dashboard:

> Junction 4: the East-West road got 20 s because 6 vehicles waited there (0 on the other road).

## How it works

```
CARLA simulator
      |   position, speed and direction of every vehicle, 4 times a second
      v
  Detection ---> Ambulance Guardian ---> Traffic lights
      |                                       |
      +--------> Crash prediction ---> Slow-down warnings
      |                                       |
      +--------> Accident handling ---> Towing
                                              |
                                              v
                                Log files ---> Dashboard
```

**Crash prediction** uses physics, not machine learning. For a car closing in from behind, it calculates how hard that car would have to brake. For crossing paths, it follows each vehicle's current turn and checks whether their outlines will overlap.

**Safety rules**

- Crossing roads are never given green at the same time.
- Every change goes through yellow and an all-red pause, even for an ambulance.
- If one part of the program fails, the error is logged and the other parts keep running.

## Try it

You need Windows, [CARLA 0.9.16](https://github.com/carla-simulator/carla/releases) and Python 3.12.

```
py -3.12 -m pip install carla==0.9.16 streamlit pandas
```

Then double-click these files in order:

1. `start_carla.bat` - wait until you can see the town. It expects CARLA in `Downloads\CARLA_0.9.16`; change the path in the file if yours is somewhere else.
2. `start_dashboard.bat` - opens the dashboard in your browser.
3. `start_traffic.bat` - starts a 5-minute run.

To repeat the experiments, double-click `start_comparison.bat`. Each test takes about 35 minutes.

### Options

```
py -3.12 main.py --vehicles 35 --ambulances 1 --duration 300 --steady-time
```

| Option | Meaning |
|---|---|
| `--steady-time` | Prevents jumps in simulation time on a busy computer |
| `--seed 1` | Starts with the same traffic each time |
| `--no-ambulance-help` | Switches the ambulance help off |
| `--no-accident-prevention` | Predicts crashes but warns nobody |
| `--no-signal-control` | Leaves the lights to CARLA |

## Tests

289 automatic tests check the logic without needing the simulator:

```
py -3.12 -m unittest discover -s tests -t . -p "test_*.py"
```

## Limits

- **It is a prototype in simulation**, not a system for real roads.
- **It has no cameras.** CARLA tells it exactly where each vehicle is. A real city would need cameras or other sensors, which make mistakes.
- **Warnings always work here**, because the simulated car obeys. Real drivers may not.
- **The rules are written by hand.** Nothing is learned from data yet.
- **Buses and fire engines are the weak spot.** All 3 accidents in the runs without warnings involved one.
- Owner names and number plates on the dashboard are made up.

## Project structure

```
main.py               starts a run
run_comparison.py     runs the with/without experiments
config.py             all settings in one place
modules/              the system itself
  traffic_signal.py        adaptive lights
  emergency_priority.py    green light for ambulances
  ambulance_guardian.py    what is in the ambulance's way
  collision_predictor.py   crash prediction and warnings
  incident_clearance.py    towing and blocked junctions
  comparison.py            results of the experiments
dashboard/            the web page
tests/                automatic tests
data/                 logs and results
```
