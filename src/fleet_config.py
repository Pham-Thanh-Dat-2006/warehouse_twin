"""Shared ten-AGV layout; five parking positions on each warehouse side."""
LEFT_COUNT = 5
FLEET_SIZE = 10
ROBOT_IDS = tuple(range(1,FLEET_SIZE+1))
LEFT_IDS = ROBOT_IDS[:LEFT_COUNT]
RIGHT_IDS = ROBOT_IDS[LEFT_COUNT:]
STARTS = [(10,33),(10,38.2),(10,43.4),(6,35.6),(6,40.8),
          (110,35.6),(110,40.8),(110,46),(114,38.2),(114,43.4)]
