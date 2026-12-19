"""Release checks for the catalogue, included measurements and graph entry points."""
import csv
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import mtg
from distributed import replay
try:
    import gtsam_replay
except ImportError:  # GTSAM is optional for the other checks
    gtsam_replay = None


class Release(unittest.TestCase):
    def test_score(self):
        self.assertAlmostEqual(mtg.demo(),6.08662,places=5)

    def test_catalogue(self):
        records=mtg.catalogue()
        self.assertEqual(len(records),25)
        self.assertEqual(sum(int(r['robots']) for r in records.values()),194)
        self.assertEqual(sum(int(r['robots'])*int(r['duration_s']) for r in records.values()),90720)
        for row in records.values():
            self.assertEqual(len(set(row['roster'].split())),int(row['robots']))
            self.assertNotIn('agv102',row['roster'])
        with (ROOT/'catalogue/optitrack.csv').open() as f:
            self.assertEqual(set(records),{r['recording_id'] for r in csv.DictReader(f)})
        with (ROOT/'catalogue/communication.csv').open() as f:
            cases=list(csv.DictReader(f))
            self.assertEqual(len({(r['run'],r['method'],r['mode'],r['profile']) for r in cases}),75)
            self.assertEqual(sum(r['status']=='diverged' for r in cases),18)

    @unittest.skipIf(gtsam_replay is None, "install gtsam (requirements.txt) to check the GTSAM entry points")
    def test_graph_entry_points(self):
        data={'variables':[{'id':[r,0],'init':[i*1.05,0.,0.]} for i,r in enumerate(['a','b'])],
              'robots':['a','b'],'weak_prior_sigma':1000.,'factors':[
                 dict(type='Prior',vars=[['a',0]],kind='gauge',z=[0,0,0],W=(np.eye(3)*10000).tolist(),robust_k=None),
                 dict(type='Between',vars=[['a',0],['b',0]],kind='lidar',z=[1,0,0],
                      W=(np.eye(3)*10000).tolist(),robust_k=None)]}
        self.assertLess(gtsam_replay.check_derivatives(),1e-7)
        with TemporaryDirectory() as tmp:
            src=Path(tmp)/'graph.json'
            src.write_text(json.dumps(data))
            for method in ('admm','gbp','mesa'):
                dest=Path(tmp)/method
                replay(src,method,dest,'C0','S4-10-01')
                obj=json.loads(dest.read_text())
                x,y=(v['pose'][0] for v in obj['variables'])
                self.assertAlmostEqual(y-x,1.,places=3)
