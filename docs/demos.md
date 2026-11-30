# Demo videos and semantic maps

Recorded in Isaac Sim and on the real Unitree B2. Back to the [README](../README.md).

All four run in Isaac Sim on the same stack as the robot, sped up as noted.

## The venue room: the full loop

The B2 explores the room, finds the ladders (two standing, two on the floor), inspects each from
several sides with postures and reviews them. Isaac Sim's chase camera, RViz and the NervROS app
side by side, 10 times faster.

https://github.com/user-attachments/assets/e82d1c92-8af8-4260-8329-302a1f20e3fa

## Inspecting a ladder

One ladder close up: the robot walks to free stations round it, faces it, tilts its body to look up
and down and keeps the sharpest frames, 4 times faster.

https://github.com/user-attachments/assets/e7910a5a-80ca-4738-94bc-eec59831b2ab

## The review and the site report

The NervROS app's review of six ladders, four from the venue room in simulation and two
photographed by the real B2: each verdict with its reasons and photos and the site report, then the
real wooden ladder's inspection protocol in nesseler's form with the data read from its tag (a
close-up of the tag added from its print file), 2 times faster.

https://github.com/user-attachments/assets/05dcd793-174c-45e3-a431-cf9f95ceb1a8

## One ladder's report and its export

The NervROS app on one ladder of the simulated site, a step ladder with oil on its lowest step and
paint on a stile: the site report, then the ladder's page. Its AprilTag was read and its label is in
date until 2027-06-30; the review found the contamination, the only defect, with the photos that
show it, and marks what it could not see as uncertain rather than in order. The page goes on to the
inspection form in English, ending in "Repair needed". Then Export, English writes the protocol,
and the video scrolls through its PDF. Real time.

https://github.com/user-attachments/assets/b1c9625e-11ea-4bb9-97f3-a9bff50b6974

## Reviewing a standing ladder

The agent reviews a standing step ladder live: the overview, each height band on two image sets
and closer looks at crops, then a second model. Then a full review of the same ladder: FAIL on two
feet without caps, the site report, and the defect marked on the ladder's matched 3D model, 2 times
faster.

https://github.com/user-attachments/assets/011feff7-0ed5-4f2f-ad04-a30e62e9ff10

## The Entrance: exploration

A large gallery world with 14 ladders and site equipment, explored with five cameras into canopy's
semantic map of the ground floor, 15 times faster.

https://github.com/user-attachments/assets/ad7f9d8b-a7ce-4bd4-8273-2870132083ab

## Exploration: Demo Video

https://github.com/user-attachments/assets/f28d4292-311b-4b85-a8cb-1b8a2a52060c



## Real world mapping example

The real B2's teleoperated bag from the venue (29 Nov, 02:55), replayed offline on a laptop:
FAST-LIO2 and slam_toolbox map the room from the lidar, canopy adds the room and the objects it
places, and SAM 3.1 masks the front camera (ladder, doors, desk, chair, ...), 6 times faster.

https://github.com/user-attachments/assets/448f86e1-be4e-430c-a503-a0ad382ee5c9

## Real world navigation example

The B2's Nav2 run at the venue (29 Nov, 11:03), replayed as recorded: the map slam_toolbox built
live, the nine goals given in RViz, Nav2's plans and the path walked, with canopy's room and
camera coverage on top and SAM 3.1 masks on the front camera beside it, 2 times faster.

https://github.com/user-attachments/assets/85a0e01e-c084-46f4-ab5d-54163126e6e2

## Semantic maps

canopy's map at the end of a run: the occupancy map from the lidar, and every object SAM 3.1
found in the cameras, boxed and named (ladders, doors, desks, radiators, fire extinguishers, ...).

| The Entrance, final run: 11 of its 14 ladders and the site's equipment | The Entrance in the NervROS app's 3D view |
|---|---|
| ![The Entrance's semantic map: the ground floor with the objects found boxed in red](media/semantic_map_entrance.png) | ![The NervROS app showing the Entrance's semantic map in 3D with the ladders and objects labelled](media/entrance_3d_view.jpg) |

![The site_flat world's semantic map, a construction site with 17 ladders explored in full, with the objects found boxed](media/semantic_map_site_flat.png)

site_flat, a construction site with 17 ladders, explored in full.
