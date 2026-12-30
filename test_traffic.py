import tempfile
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET
from traffic import *

class ControllerTests(unittest.TestCase):
    def test_safety_actions(self):
        self.assertEqual(legal_actions(0),(HOLD,))
        self.assertEqual(legal_actions(9),(HOLD,))
        self.assertEqual(legal_actions(10),(HOLD,SWITCH))
        self.assertEqual(legal_actions(60),(SWITCH,))
    def test_signal_conflicts(self):
        lanes=['E_in_0','N_in_0','W_in_0','S_in_0']
        self.assertEqual(signals(lanes,0),'rGrG')
        self.assertEqual(signals(lanes,1),'GrGr')
        self.assertEqual(signals(lanes,0,'y'),'ryry')
    def test_bin_boundaries(self):
        self.assertEqual([queue_bin(n) for n in [0,1,3,4,8,9]],[0,1,1,2,2,3])
    def test_q_update_and_terminal(self):
        a=QAgent(alpha=.5,gamma=.9)
        s,t=(0,0,0,1),(1,0,1,1)
        a.q[(t,HOLD)]=2; a.q[(t,SWITCH)]=99
        a.update(s,HOLD,-4,t,[HOLD])
        self.assertAlmostEqual(a.value(s,HOLD),-1.1)
        a.update(s,SWITCH,-4,t,[HOLD],terminal=True)
        self.assertEqual(a.value(s,SWITCH),-2)
    def test_queue_policy_respects_safety(self):
        self.assertEqual(policy_action('queue',0,100,0,5,None,0),HOLD)
        self.assertEqual(policy_action('queue',0,100,0,20,None,0),SWITCH)
    def test_seeded_routes(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d)
            p,n=make_routes(folder,'balanced',10,120)
            data=p.read_bytes()
            p2,n2=make_routes(folder,'balanced',10,120)
            self.assertEqual((n,data),(n2,p2.read_bytes()))
            self.assertEqual(n,len(ET.parse(p).findall('vehicle')))
    def test_evaluation_does_not_learn(self):
        a=QAgent();state=(0,1,0,1)
        a.choose(state,(HOLD,SWITCH)); self.assertEqual(a.q,{})

if __name__=='__main__': unittest.main()
