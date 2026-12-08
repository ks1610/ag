# Real-World Map

This directory contains the occupancy grid map generated during the robot's mapping process in the real-world environment using the LiDAR sensor and SLAM Toolbox in ROS 2.

The saved map is used by the Nav2 navigation system for robot localization, path planning, and autonomous navigation in the physical environment.

## Saved Map

![Real Map](realmap.png)

## Saving a Map

After completing the mapping process, use the following command to save the occupancy grid map:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/ag/maps/my_map
```

The command generates two files:

- `my_map.yaml`: Map metadata, including resolution, origin, and image information.
- `my_map.pgm`: Occupancy grid map image.

## Map Files

| File | Description |
|---|---|
| `my_map.yaml` | Map metadata used by Nav2 |
| `my_map.pgm` | Occupancy grid image |
| `realmap.png` | Map visualization for documentation |

## Notes

Make sure the SLAM mapping process is running and the `/map` topic is publishing occupancy grid data before saving the map.