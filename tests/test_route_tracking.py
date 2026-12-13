"""Keep cruise goals outside APF slowdown, preserve turns and station accuracy."""
import unittest
from warehouse_routes import tracking_plan,segment_distance,FLOW_ROBOTS,flow_mission


class Tracking(unittest.TestCase):
    def test_straight_handoff_does_not_brake_or_false_fault(self):
        points,radii,corridors=tracking_plan([(0,0),(12,0)])
        self.assertEqual(points,[(0,0),(3,0),(6,0),(9,0),(12,0)])
        self.assertEqual(radii,[.45,1.,1.,1.,.16])
        for i in range(1,len(points)-1):
            position=(points[i][0]-.95,0)
            self.assertLess(abs(points[i][0]-position[0]),radii[i])
            self.assertGreater(abs(points[i][0]-position[0]),.6)
            self.assertAlmostEqual(segment_distance(position,*corridors[i+1]),0)

    def test_corners_and_stations_remain_precise(self):
        points,radii,corridors=tracking_plan([(0,0),(6,0),(6,6)])
        corner=points.index((6,0))
        self.assertEqual(radii[corner],.45)
        self.assertEqual(radii[-1],.16)
        self.assertEqual(segment_distance((6,.8),*corridors[corner]),.8)
        self.assertLess(segment_distance((5.6,0),*corridors[corner+1]),.75)
        for leg,robots in FLOW_ROBOTS.items():
            for robot in robots:
                for _,route in flow_mission(robot,leg):
                    points,radii,corridors=tracking_plan(route)
                    self.assertEqual(points[-1],route[-1])
                    self.assertEqual(len(points),len(radii))
                    self.assertEqual(len(points),len(corridors))
                    self.assertTrue(all(tuple(p) in points for p in route))

if __name__=='__main__':unittest.main(verbosity=2)
