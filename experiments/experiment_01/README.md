# Experiment 1 · How far does HeRo need to see?

**Can one HeRo robot find a room, enter it, complete a lap and leave? How does its chance of success change when its sensors can see farther?**

This is a proposed experiment. Training and scored trials have yet to begin.

## The task

Place one robot at a random clear spot outside the room in Arena 7. Start it facing a random direction. The robot has no map and no coordinates for the entrance. It controls the speed of its left and right wheels.

![Arena 7 from above. The robot starts outside the room. A passage leads through the middle of the upper wall. A proposed lap follows the inner walls and returns to the passage.](arena-7.svg)

A successful run has four steps.

1. Find the opening between the two short walls.
2. Drive through the passage and into the room.
3. Make one full lap, passing all four inside corners in order, clockwise or anticlockwise.
4. Return through the passage and stop fully outside.

**Working assumption.** The diagram shows a lap inside the room. An exterior lap would require a different sequence because the robot would have to leave the room before starting that lap. Confirm the intended route before assigning rewards.

## Why sensor range matters

The entrance passage is 50 cm wide. When HeRo is centred and facing straight down it, each side sensor is about 21.6 cm from the nearest wall. A sensor with a 20 cm range misses both side walls. A 25 cm sensor can detect them. That small change could help the robot distinguish the passage from open space.

The robot also needs to remember what it has done. At the same doorway it might need to start a lap on one visit and leave on the next.

## What we will compare

We will train the robot by rewarding progress through the task. We plan to try two approaches.

- **A · One learned strategy** chooses wheel speeds for the whole mission.
- **B · Separate learned skills** handle finding the entrance, making the lap and leaving. A coordinator chooses which skill to use.

For each approach, try sensor ranges of **25, 50, 100, 150, 200, 250, 300 and 500 mm**. Train a fresh model for each range. Use the same eight sensor directions, robot, arena, training budget and set of unseen starting positions and headings for every comparison.

Use the adjustable ideal sensor for this comparison. Feed the robot distances in the same units at every range, with a separate indication for no detection. This keeps the scale of a reading fixed as the cutoff changes. The 200 mm setting is a comparison point for the nominal HeRo range. The longer ranges are simulated alternatives.

## How we will judge success

The main measure is **the percentage of attempts that finish all four steps in order within the time limit**. Also record collisions, travel distance, completion time for successful runs and training steps. Repeat training with different random seeds to check whether results are consistent.

The simulator can use the true robot position to check progress and score a run. Neither approach gets the map, true position, corner coordinates or completion flags as inputs. Before training, define the time limit, how close the robot must get to each corner and how long it must remain stopped.

## Inspect the arena

From the project root with the environment activated, run

```bash
python testbed/load-robots.py --arena 7 --robots 1 --sensor ideal --range-mm 200
```

This opens the existing stationary testbed at a preset starting point. The randomized starts and learning task are planned work. See the [sensor guide](../../testbed/sensors/README.md) for the available readings.
