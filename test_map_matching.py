import base64
import io
import math
import unittest

import numpy as np
from PIL import Image

from map_matching import match_scan, prepare_map


class SavedMapMatchTest(unittest.TestCase):
    def setUp(self):
        # Two identical rooms, each with a column breaking rotational symmetry.
        self.red = np.full((126, 225), 18, dtype=np.uint8)
        for dx in (0, 110):
            self.red[10:100, 10+dx:100+dx] = 40
            self.red[12:98, 12+dx:98+dx] = 177
            self.red[46:56, 72+dx:78+dx] = 40
            self.red[64:69, 43+dx:62+dx] = 40
        self.res = .03
        self.origin = [-1.1, 2.6, .37]
        self.local = [1.5, 1.3, .4]
        self.geometry = {'footprint': [[.12,.12],[.12,-.12],[-.12,-.12],[-.12,.12]],
                         'lidar': {'x': .05,'y': -.01,'yaw_deg': 0,'wheel_masks_deg': []}}
        self.scan = self.raycast()

    def raycast(self):
        x, y, yaw = self.local
        x += .05*math.cos(yaw)+.01*math.sin(yaw)
        y += .05*math.sin(yaw)-.01*math.cos(yaw)
        pts = []
        for angle in range(-75,76,2):
            a = yaw-math.radians(angle)
            for dist in np.arange(.12,3,.005):
                xx = int((x+dist*math.cos(a))/self.res)
                yy = int((y+dist*math.sin(a))/self.res)
                if self.red[yy,xx] == 40:
                    pts.append([angle%360,dist,25])
                    break
        return {'points': pts}

    def grid(self, repeated):
        red = self.red.copy()
        if not repeated:
            red[:,110:] = 18
        png = io.BytesIO()
        Image.fromarray(red[::-1]).convert('RGB').save(png,format='PNG')
        return prepare_map({'width': red.shape[1], 'height': red.shape[0], 'resolution': self.res,
                            'origin': self.origin, 'png': base64.b64encode(png.getvalue()).decode()})

    def expected(self):
        x,y,h = self.local
        tx,ty,a = self.origin
        return [tx+x*math.cos(a)-y*math.sin(a),ty+x*math.sin(a)+y*math.cos(a),h+a]

    def test_global_match_rotated_grid(self):
        result = match_scan(self.grid(False),self.scan,self.geometry)
        self.assertEqual(result['status'],'matched',result)
        self.assertTrue(all(type(component) is float for component in result['pose']), result)
        self.assertLess(math.dist(result['pose'][:2],self.expected()[:2]),.09)
        self.assertLess(abs(result['pose'][2]-self.expected()[2]),.09)

    def test_repeated_rooms_require_seed(self):
        grid = self.grid(True)
        self.assertEqual(match_scan(grid,self.scan,self.geometry)['status'],'ambiguous')
        pose = self.expected()
        seed = [pose[0]+.13,pose[1]-.08,pose[2]+.09]
        self.assertEqual(match_scan(grid,self.scan,self.geometry,seed)['status'],'matched')
        self.assertEqual(match_scan(grid,self.scan,self.geometry,pose,verify=True)['status'],'matched')
        self.assertNotEqual(match_scan(grid,self.scan,self.geometry,[0,0,0],verify=True)['status'],'matched')

    def test_sparse_scan_cannot_verify(self):
        self.assertEqual(match_scan(self.grid(False),{'points':self.scan['points'][:5]},
                                    self.geometry,self.expected(),True)['status'],'insufficient')


if __name__ == '__main__':
    unittest.main()
