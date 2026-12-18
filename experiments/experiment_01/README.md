# Experiment 1 · Can HeRo learn to explore Arena 7?

I’m developing a reinforcement learning algorithm for one simulated HeRo robot to explore Arena 7. This is my first hands-on project with reinforcement learning. I’m curious how far it can get with eight proximity sensors, two wheels and no map.

**If I place HeRo somewhere outside the room, can it learn to find its way in, make a lap and come back out?**

![Arena 7 from above. An example route starts outside, goes through the narrow passage, follows the inside walls and returns through the same passage.](arena-7.svg)

## What I’d like HeRo to learn

1. Explore from different starting positions and directions without getting stuck.
2. Find the opening between the two short walls and drive into the room.
3. Make a full lap around the inside of the room, as shown in the sketch.
4. Find the passage again, leave the room and stop outside.

The sketch shows one possible route. I want HeRo to discover its own way through, so I won’t give it the entrance coordinates or a list of turns.

## How I’ll start

My first goal is simple. Can HeRo learn to turn away from a wall and keep exploring? The robot will choose how fast to turn each wheel, see what happens and receive feedback through a reward. Over many attempts, I’ll see which behaviours that reward encourages.

Then I’ll try the doorway. The sensors might give similar readings at the doorway on two different visits. On the first visit it needs to go in. After a lap it needs to come out. I’m curious whether it will need memory to tell those situations apart.

I’ll borrow ideas from robotics papers, credit the authors and keep notes on what I tried, what went wrong and what helped. I’d like to try teaching the whole task at once and teaching smaller skills separately. If HeRo struggles to find the opening, changing how far its sensors can see is one idea to explore.

## Try the arena

From the project root with the environment activated, run

```bash
python testbed/load-robots.py --arena 7 --robots 1 --sensor hero
```

This opens Arena 7 with one stationary robot and the [HeRo sensor model](../../testbed/sensors/README.md). The arena is ready. I haven’t trained the robot yet.
